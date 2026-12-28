/**
 * @file    agv_app.c
 * @brief   AGV 顶层统一非阻塞状态机（整合参考组防过冲对正与稳定循迹思想）
 *          - 彻底消除旧版多模块互相锁停导致的“莫名停下”
 *          - 开机 ~0.9s 无感启动（冷上电/复位均可直接运行）
 *          - 小车1模式：CP1 只左转(-90°)扫码 -> CP2 右转(+90°)前后视觉对正 -> 正侧直抓
 */
#include "agv_app.h"
#include "app_config.h"
#include "chassis_drv.h"
#include "line_drv.h"
#include "arm_drv.h"
#include "vision_link.h"
#include "main.h"
#include <math.h>
#include <string.h>

volatile Agv_Status_t g_agv;

static volatile uint8_t s_estop_req;
static uint32_t s_state_at;
static uint8_t  s_cnt_a, s_cnt_b, s_brake_done;
static int32_t  s_cp1_dist_ticks;
static int32_t  s_phase_yaw_ticks, s_turn_wz_acc;

/* CP2 视觉伺服前后对正（参考组 pulse-and-settle + 双速滤波 + 停滞收敛兜底） */
typedef enum {
    AV_IDLE = 0,
    AV_CONT,
    AV_PULSE_ON,
    AV_PAUSE
} AlignVel_t;

static AlignVel_t s_av_phase;
static int8_t     s_av_dir;        /* +1=前进, -1=后退, 0=停 */
static uint32_t   s_av_tick, s_av_stop_rep_ms, s_av_seen_ms, s_av_sweep_ms;
static uint8_t    s_av_stop_rep, s_av_ok_cnt, s_av_sweep_dir;
static int32_t    s_align_ticks;
static float      s_align_est_mm;
static float      s_fdx, s_qdx;
static uint8_t    s_flt_inited;
static uint32_t   s_last_vis_seq, s_stall_at;
static float      s_stall_dx;

/* 映射到 K230 原有 _PROGRESS 状态码，无需重改协议即可在 K230 直观显示当前阶段 */
static uint8_t token_of_state(Agv_State_t st)
{
    switch (st) {
    case ST_BOOT:          return 0x81U; /* HOME / INIT */
    case ST_WAIT_START:    return g_line.online ? 0x87U : 0x86U; /* WAIT 8 BLACK / LINE UART */
    case ST_LEAVE_BOX:     return 0x8CU; /* LAUNCH */
    case ST_TO_CP1:
    case ST_BRAKE_CP1:     return 0x8DU; /* TRACK TO CP1 */
    case ST_CP1_TURN:
    case ST_CP1_SCAN:
    case ST_CP1_HOME:      return 0x8FU; /* ARM WORK */
    case ST_DEPART_CP1:
    case ST_CP1_TO_TURN90:
    case ST_TO_CP2:
    case ST_BRAKE_CP2:     return 0x8EU; /* TRACK TO CP2 */
    case ST_CP2_TURN:
    case ST_CP2_ALIGN:
    case ST_CP2_GRASP:     return 0x8FU; /* ARM WORK */
    case ST_DONE:          return 0x90U; /* HOLD LOAD */
    case ST_ESTOP:         return 0xC1U; /* PA0 STOP */
    default:               return 0x80U;
    }
}

static void enter_state(Agv_State_t next, uint32_t now)
{
    g_agv.state  = next;
    s_state_at   = now;
    s_cnt_a      = 0U;
    s_cnt_b      = 0U;
    s_brake_done = 0U;
    Vision_SetIdleToken(token_of_state(next));
}

static void reset_cp2_align(uint32_t now)
{
    s_av_phase      = AV_IDLE;
    s_av_dir        = 0;
    s_av_tick       = now;
    s_av_stop_rep   = 0U;
    s_av_ok_cnt     = 0U;
    s_av_sweep_dir  = 1U;
    s_av_seen_ms    = now;
    s_av_sweep_ms   = now;
    s_align_ticks   = 0;
    s_align_est_mm  = 0.0f;
    s_fdx = s_qdx   = 0.0f;
    s_flt_inited    = 0U;
    s_last_vis_seq  = g_vision.rx_frames;
    s_stall_at      = 0U;
    s_stall_dx      = 0.0f;
    g_agv.align_mm  = 0;
    g_agv.align_dx_filt = 0;
}

static void align_stop_now(uint32_t now, uint8_t enter_pause)
{
    Chassis_Stop();
    s_av_dir         = 0;
    s_av_tick        = now;
    s_av_stop_rep    = 1U;
    s_av_stop_rep_ms = now;
    s_av_phase       = enter_pause ? AV_PAUSE : AV_IDLE;
}

static void align_update_disp(int16_t cmd_vx)
{
    if (g_chassis.odo_valid) {
        if (g_chassis.enc_fresh) {
            s_align_ticks += g_chassis.last_d_fwd;
            g_agv.align_mm = Chassis_TicksToMm(s_align_ticks);
        }
    } else if (cmd_vx != 0) {
        /* 编码器离线时的速度估算兜底 (~180 mm/s @ 300 permille) */
        s_align_est_mm += ((float)cmd_vx * 0.006f);
        g_agv.align_mm  = (int32_t)s_align_est_mm;
    }
}

static uint8_t service_brake(uint32_t now)
{
    uint32_t dt = (uint32_t)(now - s_state_at);
    uint32_t brake_lim = g_chassis.odo_valid ? TRACK_CP_BRAKE_MAX_MS : 80U;

    if (dt < TRACK_CP_BRAKE_DEAD_MS) {
        Chassis_Stop();
        return 0U;
    }
    if (!s_brake_done && dt < (TRACK_CP_BRAKE_DEAD_MS + brake_lim)) {
        if (g_chassis.odo_valid && g_chassis.enc_fresh && g_chassis.last_d_fwd <= 1) {
            s_brake_done = 1U;
            Chassis_Stop();
        } else {
            int32_t yd = g_chassis.odo_valid ? ((g_chassis.yaw_rate_mms * 24) / 100) : 0;
            if (yd > 140) yd = 140;
            if (yd < -140) yd = -140;
            Chassis_DriveRaw4(TRACK_CP_BRAKE_PWM - yd, TRACK_CP_BRAKE_PWM + yd,
                              TRACK_CP_BRAKE_PWM - yd, TRACK_CP_BRAKE_PWM + yd);
        }
        return 0U;
    }
    s_brake_done = 1U;
    Chassis_Stop();
    return (dt >= (TRACK_CP_BRAKE_DEAD_MS + brake_lim + TRACK_CP_SETTLE_MS)) ? 1U : 0U;
}

static void start_grasp_stage(uint32_t now)
{
    Chassis_Stop();
    Vision_SetMode(0U, 0U, now);
    g_agv.grasp_step = 0U;
    enter_state(ST_CP2_GRASP, now);
}

static void service_cp2_align(uint32_t now)
{
    uint8_t new_vis = (g_vision.rx_frames != s_last_vis_seq) ? 1U : 0U;
    int16_t drive_vx = 0;

    if (new_vis) s_last_vis_seq = g_vision.rx_frames;

    /* 二次停车补发（参考 mission_ctrl.c STOP_REPEAT_MS=60ms，防止驱动板漏掉停轮帧） */
    if (s_av_stop_rep && (uint32_t)(now - s_av_stop_rep_ms) >= 60U) {
        Chassis_Stop();
        s_av_stop_rep = 0U;
    }

    /* 总超时保护：若最近看到过色块且接近中心则直接开抓，否则安全结束 */
    if ((uint32_t)(now - s_state_at) >= CP2_ALIGN_TIMEOUT_MS) {
        if (s_flt_inited && fabsf(s_fdx) <= 65.0f) start_grasp_stage(now);
        else { Chassis_Stop(); Vision_SetMode(0U, 0U, now); enter_state(ST_DONE, now); }
        return;
    }

    if (g_vision.seen) {
        float raw_fwd = (float)((g_agv.pick_side > 0) ? -g_vision.dx : g_vision.dx) * (float)CP2_ALIGN_SIGN;
        float abs_f, abs_q;
        int8_t want_dir;
        uint8_t pulse_mode;

        s_av_seen_ms = now;
        if (new_vis) {
            if (!s_flt_inited) {
                s_fdx = s_qdx = raw_fwd;
                s_flt_inited = 1U;
            } else {
                s_fdx += (raw_fwd - s_fdx) * 0.50f;
                s_qdx += (raw_fwd - s_qdx) * 0.80f;
            }
            g_agv.align_dx_filt = (int16_t)s_fdx;
        }

        abs_f = fabsf(s_fdx);
        abs_q = fabsf(s_qdx);
        want_dir = (s_fdx >= 0.0f) ? 1 : -1;

        /* 1. 正常居中锁定：双速滤波同时进入死区，连续 2 帧即开抓 */
        if (abs_f <= (float)CP2_ALIGN_DEADBAND_PX && abs_q <= (float)(CP2_ALIGN_DEADBAND_PX + 6)) {
            if (s_av_phase == AV_CONT || s_av_phase == AV_PULSE_ON) align_stop_now(now, 0U);
            else Chassis_Stop();
            if (new_vis && s_av_ok_cnt < 5U) s_av_ok_cnt++;
            if (s_av_ok_cnt >= 2U) start_grasp_stage(now);
            align_update_disp(0);
            return;
        }

        /* 2. 撞到前后行程硬限位：若误差 <= 55 px（软夹可抓）则直接开抓 */
        if ((want_dir > 0 && g_agv.align_mm >= CP2_ALIGN_MAX_MM) ||
            (want_dir < 0 && g_agv.align_mm <= -CP2_ALIGN_MAX_MM)) {
            align_stop_now(now, 0U);
            if (abs_f <= 55.0f) start_grasp_stage(now);
            align_update_disp(0);
            return;
        }

        /* 3. 停滞收敛兜底（参考 visual_grasp.c STALL_GRASP_MS）：误差 <= 45 px 且 1.2s 无进展 -> 直接开抓 */
        if (abs_f <= 45.0f) {
            if (s_stall_at == 0U || fabsf(s_fdx - s_stall_dx) > 6.0f) {
                s_stall_at = now;
                s_stall_dx = s_fdx;
            } else if ((uint32_t)(now - s_stall_at) >= 1200U) {
                start_grasp_stage(now);
                return;
            }
        } else {
            s_stall_at = 0U;
        }

        s_av_ok_cnt = 0U;
        pulse_mode = (abs_f <= (float)CP2_ALIGN_PULSE_PX) ? 1U : 0U;

        /* 4. 脉冲防过冲状态机（换向先刹车停顿 160ms，绝不猛甩机械臂） */
        if ((s_av_phase == AV_CONT || s_av_phase == AV_PULSE_ON) && want_dir != s_av_dir) {
            align_stop_now(now, 1U);
        } else if (s_av_phase == AV_IDLE) {
            s_av_dir   = want_dir;
            s_av_tick  = now;
            s_av_phase = pulse_mode ? AV_PULSE_ON : AV_CONT;
        } else if (s_av_phase == AV_CONT) {
            if (pulse_mode) align_stop_now(now, 1U);
        } else if (s_av_phase == AV_PULSE_ON) {
            if ((uint32_t)(now - s_av_tick) >= CP2_ALIGN_JOG_ON_MS) {
                align_stop_now(now, 1U);
            }
        } else if (s_av_phase == AV_PAUSE) {
            if ((uint32_t)(now - s_av_tick) >= CP2_ALIGN_JOG_OFF_MS) {
                s_av_dir   = want_dir;
                s_av_tick  = now;
                s_av_phase = pulse_mode ? AV_PULSE_ON : AV_CONT;
            }
        }

        if (s_av_phase == AV_CONT) {
            int16_t mag = (abs_f > (float)CP2_ALIGN_FAR_PX) ? CP2_ALIGN_FAST_PWM : CP2_ALIGN_MID_PWM;
            drive_vx = (s_av_dir > 0) ? mag : (int16_t)(-mag);
        } else if (s_av_phase == AV_PULSE_ON) {
            drive_vx = (s_av_dir > 0) ? (int16_t)CP2_ALIGN_JOG_PWM : (int16_t)(-CP2_ALIGN_JOG_PWM);
        } else {
            drive_vx = 0;
        }
        LineDrv_AlignStep(drive_vx);
        align_update_disp(drive_vx);
        return;
    }

    /* 未看到目标颜色：短暂静等 400ms 后，在 ±150mm 范围内缓慢前/后扫寻 */
    s_av_ok_cnt = 0U;
    s_stall_at  = 0U;
    s_av_phase  = AV_IDLE;
    s_av_dir    = 0;
    if ((uint32_t)(now - s_av_seen_ms) < 400U) {
        s_av_sweep_ms = now;
        Chassis_Stop();
        return;
    }

    if (s_av_sweep_dir == 1U) {
        if (g_agv.align_mm >= CP2_ALIGN_SWEEP_MM || (uint32_t)(now - s_av_sweep_ms) >= CP2_ALIGN_SWEEP_MS) {
            s_av_sweep_dir = 2U; s_av_sweep_ms = now; drive_vx = 0;
        } else {
            drive_vx = CP2_ALIGN_SWEEP_PWM;
        }
    } else if (s_av_sweep_dir == 2U) {
        if (g_agv.align_mm <= -CP2_ALIGN_SWEEP_MM || (uint32_t)(now - s_av_sweep_ms) >= CP2_ALIGN_SWEEP_MS * 2U) {
            s_av_sweep_dir = 3U; s_av_sweep_ms = now; drive_vx = 0;
        } else {
            drive_vx = -CP2_ALIGN_SWEEP_PWM;
        }
    } else {
        if (g_agv.align_mm >= 0 || (uint32_t)(now - s_av_sweep_ms) >= CP2_ALIGN_SWEEP_MS) {
            s_av_sweep_dir = 1U; s_av_sweep_ms = now; drive_vx = 0;
        } else {
            drive_vx = CP2_ALIGN_SWEEP_PWM;
        }
    }
    LineDrv_AlignStep(drive_vx);
    align_update_disp(drive_vx);
}

static void service_cp2_grasp(uint32_t now)
{
    float pyaw = (float)(g_agv.pick_side * 90);
    Chassis_Stop();

    if (ArmDrv_IsBusy()) return;

    switch (g_agv.grasp_step) {
    case 0U:
        /* 停稳 200ms 并确认夹爪张开 */
        if ((uint32_t)(now - s_state_at) < 200U) return;
        ArmDrv_GripperSet(GRIP_OPEN_DEG, now);
        g_agv.grasp_step = 1U;
        break;
    case 1U:
        /* 越过台面边沿：高悬停 (r=330, z=120) */
        ArmDrv_MoveCyl(pyaw, ARM_PICK_APPROACH_R_MM, ARM_PICK_HOVER_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 2U;
        break;
    case 2U:
        /* 伸至目标物块正上方 (r=385, z=80) */
        ArmDrv_MoveCyl(pyaw, ARM_PICK_RADIUS_MM, ARM_PICK_MID_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 3U;
        break;
    case 3U:
        /* 垂直下降套住物块 (r=385, z=15) */
        ArmDrv_MoveCyl(pyaw, ARM_PICK_RADIUS_MM, ARM_PICK_GRASP_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 4U;
        break;
    case 4U:
        /* 平滑闭爪夹紧 */
        ArmDrv_GripperSet(GRIP_CLOSE_DEG, now);
        g_agv.grasp_step = 5U;
        break;
    case 5U:
        /* 垂直提起脱离白色底座槽 (r=385, z=80) */
        ArmDrv_MoveCyl(pyaw, ARM_PICK_RADIUS_MM, ARM_PICK_MID_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 6U;
        break;
    case 6U:
        /* 收回至安全臂展 */
        ArmDrv_RetractHome(now);
        g_agv.grasp_step = 7U;
        break;
    case 7U:
        /* 底座回正 0° */
        ArmDrv_TurnYaw(0, now);
        g_agv.grasp_step = 8U;
        break;
    default:
        enter_state(ST_DONE, now);
        break;
    }
}

/* ======================== 公共接口 ======================== */
void AgvApp_OnEstopKey(void)
{
    s_estop_req = 1U;
}

void AgvApp_Init(void)
{
    uint32_t now = HAL_GetTick();
    memset((void *)&g_agv, 0, sizeof(g_agv));
    s_estop_req = 0U;
    g_agv.target_color = 1U;
#if (AGV_CAR_MODE == 1U)
    g_agv.scan_side = -1; /* 小车1：CP1 只左转(-90°)扫码 */
    g_agv.pick_side = +1; /* 小车1：CP2 异侧右转(+90°)取料 */
#else
    g_agv.scan_side = +1;
    g_agv.pick_side = -1;
#endif
    Chassis_Init();
    LineDrv_Init();
    ArmDrv_Init();
    Vision_Init();

    ArmDrv_StartBootInit(now);
    enter_state(ST_BOOT, now);
}

void AgvApp_FastPoll(uint32_t now)
{
    if (s_estop_req || HAL_GPIO_ReadPin(KEY_HOME_GPIO_Port, KEY_HOME_Pin) == GPIO_PIN_SET) {
        if (g_agv.state != ST_ESTOP) {
            Chassis_Stop();
            ArmDrv_EmergencyStop();
            Vision_SetMode(0U, 0U, now);
            enter_state(ST_ESTOP, now);
        }
    }
    ArmDrv_Update(now);
    Vision_Update(now);
}

void AgvApp_Step10ms(uint32_t now)
{
    Chassis_Update(now);
    LineDrv_Update(now);

    if (g_agv.state == ST_ESTOP) {
        Chassis_Stop();
        return;
    }

    switch (g_agv.state) {
    case ST_BOOT:
        Chassis_Stop();
        if (g_chassis.config_done && g_arm.ready) {
            enter_state(ST_WAIT_START, now);
        }
        break;

    case ST_WAIT_START:
        Chassis_Stop();
        Vision_SetIdleToken(token_of_state(ST_WAIT_START));
        if (g_line.online && g_line.all_black) {
            if (++s_cnt_a >= TRACK_START_BLACK_FRAMES) {
                LineDrv_ResetPid();
                enter_state(ST_LEAVE_BOX, now);
            }
        } else {
            s_cnt_a = 0U;
        }
        break;

    case ST_LEAVE_BOX: {
        int32_t l = TRACK_LEAVE_BOX_SPEED, r = TRACK_LEAVE_BOX_SPEED;
        if (g_line.is_single_line) s_cnt_a++;
        else                       s_cnt_a = 0U;
        if (s_cnt_a >= 3U || (uint32_t)(now - s_state_at) >= TRACK_LEAVE_BOX_MAX_MS) {
            Chassis_ZeroOdo();
            LineDrv_ResetPid();
            enter_state(ST_TO_CP1, now);
        } else {
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
        }
        break;
    }

    case ST_TO_CP1:
        /* 先见至少 2 帧干净单线再武装 CP1 横杠，防止起步黑框残余误判 */
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (s_cnt_b >= 2U && (uint32_t)(now - s_state_at) >= 120U && g_line.all_black) {
            if (++s_cnt_a >= 2U) {
                s_cp1_dist_ticks = g_chassis.total_dist_ticks;
                Chassis_Stop();
                enter_state(ST_BRAKE_CP1, now);
                break;
            }
        } else {
            s_cnt_a = 0U;
        }
        (void)LineDrv_FollowStep(TRACK_APPROACH_SPEED, 1U);
        break;

    case ST_BRAKE_CP1:
        if (service_brake(now)) {
            ArmDrv_TurnYaw((int16_t)(g_agv.scan_side * 90), now);
            enter_state(ST_CP1_TURN, now);
        }
        break;

    case ST_CP1_TURN:
        Chassis_Stop();
        if (!ArmDrv_IsBusy()) {
            Vision_SetMode(g_agv.scan_side > 0 ? 1U : 2U, 0U, now);
            enter_state(ST_CP1_SCAN, now);
        }
        break;

    case ST_CP1_SCAN:
        Chassis_Stop();
        if (g_vision.seen && g_vision.stable_cnt >= 2U && g_vision.color >= 1U && g_vision.color <= 3U) {
            g_agv.target_color = g_vision.color;
            Vision_SetMode(0U, 0U, now);
            ArmDrv_TurnYaw(0, now);
            enter_state(ST_CP1_HOME, now);
        } else if ((uint32_t)(now - s_state_at) >= QR_SCAN_TIMEOUT_MS) {
            /* 超时不锁死整车：默认回退红色并继续流程 */
            g_agv.target_color = 1U;
            Vision_SetMode(0U, 0U, now);
            ArmDrv_TurnYaw(0, now);
            enter_state(ST_CP1_HOME, now);
        }
        break;

    case ST_CP1_HOME:
        Chassis_Stop();
        if (!ArmDrv_IsBusy()) {
            LineDrv_ResetPid();
            enter_state(ST_DEPART_CP1, now);
        }
        break;

    case ST_DEPART_CP1: {
        int32_t l = TRACK_DEPART_SPEED, r = TRACK_DEPART_SPEED;
        if (g_line.is_single_line) s_cnt_a++;
        else                       s_cnt_a = 0U;
        if (s_cnt_a >= 2U || (uint32_t)(now - s_state_at) >= TRACK_DEPART_MAX_MS) {
            s_phase_yaw_ticks = 0;
            s_turn_wz_acc     = 0;
            LineDrv_ResetPid();
            enter_state(ST_CP1_TO_TURN90, now);
        } else {
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
        }
        break;
    }

    case ST_CP1_TO_TURN90: {
        int32_t wz = LineDrv_FollowStep(TRACK_CRUISE_SPEED, 0U);
        uint8_t turn_done = 0U;
        if (g_chassis.enc_fresh) s_phase_yaw_ticks += g_chassis.last_d_yaw;
        if (g_chassis.stall_ms == 0U && (wz >= 100 || wz <= -100)) {
            s_turn_wz_acc += wz;
        } else if (wz > -50 && wz < 50) {
            if (s_turn_wz_acc > 25)       s_turn_wz_acc -= 25;
            else if (s_turn_wz_acc < -25) s_turn_wz_acc += 25;
            else                          s_turn_wz_acc  = 0;
        }
        if (g_chassis.odo_valid) {
            int32_t ay = (s_phase_yaw_ticks >= 0) ? s_phase_yaw_ticks : -s_phase_yaw_ticks;
            if (ay >= Chassis_MmToTicks(TRACK_TURN90_YAW_MM)) turn_done = 1U;
        } else {
            int32_t aw = (s_turn_wz_acc >= 0) ? s_turn_wz_acc : -s_turn_wz_acc;
            if (aw >= TRACK_TURN90_WZ_ACCUM) turn_done = 1U;
        }
        if (turn_done) {
            enter_state(ST_TO_CP2, now);
        }
        break;
    }

    case ST_TO_CP2:
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (s_cnt_b >= 2U && (uint32_t)(now - s_state_at) >= 150U && g_line.all_black) {
            if (++s_cnt_a >= 2U) {
                if (g_chassis.odo_valid) {
                    Chassis_CalibrateRef(g_chassis.total_dist_ticks - s_cp1_dist_ticks);
                }
                Chassis_Stop();
                enter_state(ST_BRAKE_CP2, now);
                break;
            }
        } else {
            s_cnt_a = 0U;
        }
        (void)LineDrv_FollowStep(TRACK_APPROACH_SPEED, 1U);
        break;

    case ST_BRAKE_CP2:
        if (service_brake(now)) {
            ArmDrv_TurnYaw((int16_t)(g_agv.pick_side * 90), now);
            enter_state(ST_CP2_TURN, now);
        }
        break;

    case ST_CP2_TURN:
        Chassis_Stop();
        if (!ArmDrv_IsBusy()) {
            ArmDrv_GripperSet(GRIP_OPEN_DEG, now);
            Vision_SetMode(g_agv.pick_side > 0 ? 4U : 5U, g_agv.target_color, now);
            reset_cp2_align(now);
            enter_state(ST_CP2_ALIGN, now);
        }
        break;

    case ST_CP2_ALIGN:
        service_cp2_align(now);
        break;

    case ST_CP2_GRASP:
        service_cp2_grasp(now);
        break;

    case ST_DONE:
    default:
        Chassis_Stop();
        break;
    }
}
