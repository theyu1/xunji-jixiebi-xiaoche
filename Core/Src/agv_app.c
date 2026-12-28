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
#include "vl53l0x.h"
#include "main.h"
#include <math.h>
#include <string.h>

volatile Agv_Status_t g_agv;

static volatile uint8_t s_estop_req;
static uint8_t  s_estop_cnt;
static uint32_t s_state_at;
static uint8_t  s_cnt_a, s_cnt_b, s_brake_done;
static int32_t  s_cp1_dist_ticks;
static int32_t  s_phase_dist_ticks, s_phase_yaw_ticks, s_post_event_ticks, s_turn_wz_acc;

/* CP2->CP3 / 中间直道 / CP3.5 / 放料入库 阶段上下文 */
static uint8_t  s_turn90_done, s_ymerge_done, s_cp3_armed;
static uint32_t s_turn90_at, s_ymerge_at, s_center_drive_ms;
static uint8_t  s_exit_stage, s_c35_skip_arc; /* s_exit_stage: 0=弧段, 1=贴边稳态 */
static uint32_t s_exit_arc_at;
static int32_t  s_peel_yaw_ticks;

/* V4e：CP3.5 宽黑事件级过滤器（剔除出口三岔交会处 8 灯误触发） */
static uint8_t  s_c35_ev_active, s_c35_ev_gate_ok, s_c35_ev_normal, s_c35_ev_fb_ok;
static uint8_t  s_c35_ev_blank_ok, s_c35_ev_lead_ok, s_c35_ev_multi, s_c35_ev_odo;
static uint8_t  s_c35_ev_max_act, s_c35_ev_ff_cnt;
static int32_t  s_c35_ev_start_pos;
static uint32_t s_c35_ev_start_ms;
static uint8_t  s_c35_cand, s_c35_cand_normal, s_c35_exit_cnt;
static uint8_t  s_c35_blank, s_c35_blank_odo;
static int32_t  s_c35_blank_pos;
static uint16_t s_c35_clean_ms;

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
    case ST_DEPART_CP2:
    case ST_CP2_TO_CP3:
    case ST_BRAKE_CP3:
    case ST_DEPART_CP3:
    case ST_CENTER_STRAIGHT:
    case ST_BRAKE_CP35:
    case ST_EXIT_TURN:     return 0x91U; /* CENTER ROAD */
    case ST_TO_CP4:
    case ST_BRAKE_CP4:
    case ST_CP4_DROP:      return 0x92U; /* CP4 DROP OFF */
    case ST_DEPART_CP4:
    case ST_TO_PARK:
    case ST_BRAKE_PARK:    return 0x93U; /* TO PARK */
    case ST_DONE:          return 0x90U; /* DONE */
    case ST_ESTOP:         return 0xC1U; /* PA0 STOP */
    default:               return 0x80U;
    }
}

static void cp35_reset(void)
{
    s_c35_ev_active = s_c35_ev_gate_ok = s_c35_ev_normal = s_c35_ev_fb_ok = 0U;
    s_c35_ev_blank_ok = s_c35_ev_lead_ok = s_c35_ev_multi = s_c35_ev_odo = 0U;
    s_c35_ev_max_act = s_c35_ev_ff_cnt = 0U;
    s_c35_ev_start_pos = 0;
    s_c35_ev_start_ms  = 0U;
    s_c35_cand = s_c35_cand_normal = s_c35_exit_cnt = 0U;
    s_c35_blank = s_c35_blank_odo = 0U;
    s_c35_blank_pos = 0;
    s_c35_clean_ms  = 0U;
}

static void enter_state(Agv_State_t next, uint32_t now)
{
    g_agv.state        = next;
    s_state_at         = now;
    s_cnt_a            = 0U;
    s_cnt_b            = 0U;
    s_brake_done       = 0U;
    s_phase_dist_ticks = 0;
    s_phase_yaw_ticks  = 0;
    s_post_event_ticks = 0;
    s_turn_wz_acc      = 0;
    s_turn90_done      = 0U;
    s_ymerge_done      = 0U;
    s_cp3_armed        = 0U;
    s_turn90_at        = now;
    s_ymerge_at        = now;
    if (next == ST_CENTER_STRAIGHT) {
        s_center_drive_ms = 0U;
        g_agv.gate_paused = 0U;
        cp35_reset();
    }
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

static uint8_t service_brake_ms(uint32_t now, uint32_t settle_ms)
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
    return (dt >= (TRACK_CP_BRAKE_DEAD_MS + brake_lim + settle_ms)) ? 1U : 0U;
}

static uint8_t service_brake(uint32_t now)
{
    return service_brake_ms(now, TRACK_CP_SETTLE_MS);
}

static int32_t iabs32(int32_t v)
{
    return (v >= 0) ? v : -v;
}

static uint8_t odo_cal_ok(void)
{
    return (g_chassis.odo_valid && g_chassis.ref_calibrated) ? 1U : 0U;
}

static int8_t get_exit_dir(void)
{
    if (g_agv.exit_dir > 0) return 1;
    if (g_agv.exit_dir < 0) return -1;
#if (AGV_CAR_MODE == 2U)
    return 1;  /* 小车2 默认右切锁线 */
#else
    return -1; /* 小车1 默认左切锁线 */
#endif
}

/* 更新转向积分并判断是否完成 90° 弯（左/右转均可） */
static uint8_t update_turn90_check(int32_t wz)
{
    if (g_chassis.stall_ms == 0U && (wz >= 100 || wz <= -100)) {
        s_turn_wz_acc += wz;
    } else if (wz > -50 && wz < 50) {
        if (s_turn_wz_acc > 25)       s_turn_wz_acc -= 25;
        else if (s_turn_wz_acc < -25) s_turn_wz_acc += 25;
        else                          s_turn_wz_acc  = 0;
    }
    if (g_chassis.odo_valid) {
        if (iabs32(s_phase_yaw_ticks) >= Chassis_MmToTicks(TRACK_TURN90_YAW_MM)) return 1U;
    } else {
        if (iabs32(s_turn_wz_acc) >= TRACK_TURN90_WZ_ACCUM) return 1U;
    }
    return 0U;
}

/* V4e 事件级 CP3.5 判定：返回 1 表示确认到达 CP3.5，并写入 skip_arc_out */
static uint8_t cp35_event_step(uint32_t now, uint8_t *skip_arc_out)
{
    uint8_t use_odo = odo_cal_ok();
    int32_t pos = use_odo ? Chassis_TicksToMm(s_phase_dist_ticks) : (int32_t)s_center_drive_ms;
    uint8_t wide = (g_line.active_cnt >= 7U || g_line.cluster_cnt >= 2U) ? 1U : 0U;
    uint8_t single = g_line.is_single_line;

    if (s_c35_blank && (s_c35_blank_odo != use_odo)) {
        s_c35_blank = 0U;
    }

    if (wide) {
        s_c35_cand = 0U;
        s_c35_exit_cnt = 0U;
        if (!s_c35_ev_active) {
            int32_t n_min = use_odo ? (TRACK_ODO_EXIT_BAR_MIN_MM - 40) : (int32_t)(TRACK_EXIT_BAR_MIN_MS - 150U);
            int32_t f_min = use_odo ? (TRACK_ODO_EXIT_FB_MM - 40)      : (int32_t)(TRACK_EXIT_FB_MS - 150U);
            s_c35_ev_active    = 1U;
            s_c35_ev_odo       = use_odo;
            s_c35_ev_start_pos = pos;
            s_c35_ev_start_ms  = now;
            s_c35_ev_normal    = (pos >= n_min) ? 1U : 0U;
            s_c35_ev_fb_ok     = (pos >= f_min && !s_c35_blank) ? 1U : 0U;
            s_c35_ev_gate_ok   = (s_c35_ev_normal || pos >= f_min) ? 1U : 0U;
            s_c35_ev_blank_ok  = s_c35_blank ? 0U : 1U;
            s_c35_ev_lead_ok   = (s_c35_clean_ms >= 40U) ? 1U : 0U;
            s_c35_ev_multi     = (g_line.cluster_cnt >= 2U) ? 1U : 0U;
            s_c35_ev_max_act   = g_line.active_cnt;
            s_c35_ev_ff_cnt    = g_line.all_black ? 1U : 0U;
        } else {
            if (g_line.cluster_cnt >= 2U) s_c35_ev_multi = 1U;
            if (g_line.active_cnt > s_c35_ev_max_act) s_c35_ev_max_act = g_line.active_cnt;
            if (g_line.all_black && s_c35_ev_ff_cnt < 255U) s_c35_ev_ff_cnt++;
        }
        s_c35_clean_ms = 0U;
        return 0U;
    }

    if (s_c35_ev_active) {
        uint32_t dur = (uint32_t)(now - s_c35_ev_start_ms);
        uint8_t size_ok;
        s_c35_ev_active = 0U;
        if (s_c35_ev_odo && use_odo) {
            int32_t span = pos - s_c35_ev_start_pos;
            size_ok = (span >= 20 && span <= 115) ? 1U : 0U;
        } else {
            size_ok = (dur >= 50U && dur <= 750U) ? 1U : 0U;
        }

        if (s_c35_ev_gate_ok && s_c35_ev_blank_ok && s_c35_ev_lead_ok &&
            !s_c35_ev_multi && s_c35_ev_max_act >= 8U && s_c35_ev_ff_cnt >= 2U &&
            size_ok && single) {
            s_c35_cand        = 1U;
            s_c35_cand_normal = s_c35_ev_normal;
            s_c35_exit_cnt    = 1U;
            return 0U;
        }

        if (s_c35_ev_fb_ok) {
            *skip_arc_out = 1U;
            return 1U;
        }
        s_c35_blank     = 1U;
        s_c35_blank_odo = use_odo;
        s_c35_blank_pos = pos;
        return 0U;
    }

    if (s_c35_cand) {
        if (single) {
            if (++s_c35_exit_cnt >= 2U) {
                s_c35_cand    = 0U;
                *skip_arc_out = s_c35_cand_normal ? 0U : 1U;
                return 1U;
            }
        } else {
            s_c35_cand      = 0U;
            s_c35_exit_cnt  = 0U;
            s_c35_blank     = 1U;
            s_c35_blank_odo = use_odo;
            s_c35_blank_pos = pos;
        }
        return 0U;
    }

    if (single) {
        if (s_c35_clean_ms < 1000U) s_c35_clean_ms += AGV_LOOP_MS;
        if (s_c35_blank) {
            int32_t need = use_odo ? 80 : 250;
            if ((pos - s_c35_blank_pos) >= need) s_c35_blank = 0U;
        }
    } else {
        s_c35_clean_ms = 0U;
    }
    return 0U;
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

    /* 未看到目标颜色：短暂静等 350ms 后，优先向后扫寻 (-200mm，把机械臂遮挡的蓝块立刻带入视野！)再向前扫 */
    s_av_ok_cnt = 0U;
    s_stall_at  = 0U;
    s_av_phase  = AV_IDLE;
    s_av_dir    = 0;
    if ((uint32_t)(now - s_av_seen_ms) < 350U) {
        s_av_sweep_ms = now;
        Chassis_Stop();
        return;
    }

    if (s_av_sweep_dir == 1U) {
        /* 阶段 1：优先后退扫寻（找偏车尾的蓝块/绿块） */
        if (g_agv.align_mm <= -CP2_ALIGN_SWEEP_MM || (uint32_t)(now - s_av_sweep_ms) >= CP2_ALIGN_SWEEP_MS) {
            s_av_sweep_dir = 2U; s_av_sweep_ms = now; drive_vx = 0;
        } else {
            drive_vx = -CP2_ALIGN_SWEEP_PWM;
        }
    } else if (s_av_sweep_dir == 2U) {
        /* 阶段 2：前进扫寻（覆盖偏车头的红块） */
        if (g_agv.align_mm >= CP2_ALIGN_SWEEP_MM || (uint32_t)(now - s_av_sweep_ms) >= CP2_ALIGN_SWEEP_MS * 2U) {
            s_av_sweep_dir = 3U; s_av_sweep_ms = now; drive_vx = 0;
        } else {
            drive_vx = CP2_ALIGN_SWEEP_PWM;
        }
    } else {
        /* 阶段 3：回到中位 */
        if (g_agv.align_mm <= 0 || (uint32_t)(now - s_av_sweep_ms) >= CP2_ALIGN_SWEEP_MS) {
            s_av_sweep_dir = 1U; s_av_sweep_ms = now; drive_vx = 0;
        } else {
            drive_vx = -CP2_ALIGN_SWEEP_PWM;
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
#if AGV_ENABLE_POST_CP2
        LineDrv_ResetPid();
        enter_state(ST_DEPART_CP2, now);
#else
        enter_state(ST_DONE, now);
#endif
        break;
    }
}

static void service_cp4_drop(uint32_t now)
{
    float dyaw = (float)(g_agv.drop_side * 90);
    Chassis_Stop();
    if (ArmDrv_IsBusy()) return;

#if !ARM_DROP_ENABLE
    enter_state(ST_DEPART_CP4, now);
    return;
#else
    switch (g_agv.grasp_step) {
    case 0U:
        /* 底座转向放料侧 (小车1=+90°右转) */
        ArmDrv_TurnYaw((int16_t)(g_agv.drop_side * 90), now);
        g_agv.grasp_step = 1U;
        break;
    case 1U:
        /* 伸至放料台正上方悬停 */
        ArmDrv_MoveCyl(dyaw, ARM_DROP_RADIUS_MM, ARM_DROP_HOVER_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 2U;
        break;
    case 2U:
        /* 降至放料高度 */
        ArmDrv_MoveCyl(dyaw, ARM_DROP_RADIUS_MM, ARM_DROP_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 3U;
        break;
    case 3U:
        /* 张开夹爪平稳放料 */
        ArmDrv_GripperSet(GRIP_OPEN_DEG, now);
        g_agv.grasp_step = 4U;
        break;
    case 4U:
        /* 垂直提起脱离物块 */
        ArmDrv_MoveCyl(dyaw, ARM_DROP_RADIUS_MM, ARM_DROP_HOVER_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 5U;
        break;
    case 5U:
        /* 收回至安全臂展 */
        ArmDrv_RetractHome(now);
        g_agv.grasp_step = 6U;
        break;
    case 6U:
        /* 底座回正 0° */
        ArmDrv_TurnYaw(0, now);
        g_agv.grasp_step = 7U;
        break;
    default:
        LineDrv_ResetPid();
        enter_state(ST_DEPART_CP4, now);
        break;
    }
#endif
}

/* ======================== 公共接口 ======================== */
void AgvApp_OnEstopKey(void)
{
    /* 仅置采样提示，不直接单脉冲锁死，防止电机 EMI 干扰误触发急停 */
    s_estop_req = 1U;
}

void AgvApp_Init(void)
{
    uint32_t now = HAL_GetTick();
    memset((void *)&g_agv, 0, sizeof(g_agv));
    s_estop_req = 0U;
    s_estop_cnt = 0U;
    g_agv.target_color = 1U;
#if (AGV_CAR_MODE == 1U)
    g_agv.scan_side = -1; /* 小车1：CP1 只左转(-90°)扫码 */
    g_agv.pick_side = +1; /* 小车1：CP2 异侧右转(+90°)取料 */
    g_agv.drop_side = +1; /* 小车1：CP4 放料区 1 同侧右转(+90°)放料 */
#else
    g_agv.scan_side = +1;
    g_agv.pick_side = -1;
    g_agv.drop_side = -1;
#endif
    Chassis_Init();
    LineDrv_Init();
    ArmDrv_Init();
    Vision_Init();
    (void)VL53L0X_Init();

    ArmDrv_StartBootInit(now);
    enter_state(ST_BOOT, now);
}

void AgvApp_FastPoll(uint32_t now)
{
    ArmDrv_Update(now);
    Vision_Update(now);
}

void AgvApp_Step10ms(uint32_t now)
{
    /* 物理急停按键 PA0 30ms 防抖：真实按下必定 >=100ms，彻底过滤导线 EMI 尖峰误停！ */
    if (HAL_GPIO_ReadPin(KEY_HOME_GPIO_Port, KEY_HOME_Pin) == GPIO_PIN_SET) {
        if (s_estop_cnt < 10U) s_estop_cnt++;
        if (s_estop_cnt >= 3U && g_agv.state != ST_ESTOP) {
            Chassis_Stop();
            ArmDrv_EmergencyStop();
            Vision_SetMode(0U, 0U, now);
            enter_state(ST_ESTOP, now);
        }
    } else {
        s_estop_cnt = 0U;
        s_estop_req = 0U;
    }

    Chassis_Update(now);
    LineDrv_Update(now);

    if (g_chassis.enc_fresh) {
        if (g_chassis.last_d_fwd > 0) {
            s_phase_dist_ticks += g_chassis.last_d_fwd;
            s_post_event_ticks += g_chassis.last_d_fwd;
        }
        s_phase_yaw_ticks += g_chassis.last_d_yaw;
        if (g_agv.state == ST_EXIT_TURN && s_exit_stage == 0U) {
            s_peel_yaw_ticks += g_chassis.last_d_yaw;
        }
    }

    if (g_agv.state == ST_BOOT || g_agv.state == ST_WAIT_START || g_agv.state == ST_CENTER_STRAIGHT) {
        VL53L0X_Update();
    }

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
        /* 先见至少 2 帧干净单线再武装 CP1 横杠；兼容 7/8 路实心横杠(is_crossbar)彻底杜绝偏心漏 CP1！ */
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (s_cnt_b >= 2U && (uint32_t)(now - s_state_at) >= 50U && g_line.is_crossbar) {
            if (++s_cnt_a >= 2U) {
                s_cp1_dist_ticks = g_chassis.total_dist_ticks;
                Chassis_Stop();
                enter_state(ST_BRAKE_CP1, now);
                break;
            }
            /* 第 1 帧见横杠时稳直前探，防止车头扭偏丢失第 2 帧确认 */
            Chassis_Drive4(320, 320, 320, 320);
            break;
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
        if (update_turn90_check(wz)) {
            enter_state(ST_TO_CP2, now);
        }
        break;
    }

    case ST_TO_CP2:
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (s_cnt_b >= 2U && (uint32_t)(now - s_state_at) >= 120U && g_line.is_crossbar) {
            if (++s_cnt_a >= 2U) {
                if (g_chassis.odo_valid) {
                    Chassis_CalibrateRef(g_chassis.total_dist_ticks - s_cp1_dist_ticks);
                }
                Chassis_Stop();
                enter_state(ST_BRAKE_CP2, now);
                break;
            }
            Chassis_Drive4(320, 320, 320, 320);
            break;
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

    /* ==================== CP2 之后完整地图：走中间直道 -> 放料 -> 终点停车位 ==================== */
    case ST_DEPART_CP2: {
        int32_t l = TRACK_DEPART_SPEED, r = TRACK_DEPART_SPEED;
        if (g_line.is_single_line) s_cnt_a++;
        else                       s_cnt_a = 0U;
        if (s_cnt_a >= 2U || (uint32_t)(now - s_state_at) >= TRACK_DEPART_MAX_MS) {
            int32_t align_comp = Chassis_MmToTicks(g_agv.align_mm);
            LineDrv_ResetPid();
            enter_state(ST_CP2_TO_CP3, now);
            /* 补偿 CP2 视觉对正时的前后偏移（如为抓蓝块倒退 80mm，里程从 -80mm 起算） */
            s_phase_dist_ticks = align_comp;
            g_agv.exit_dir = 0;
        } else {
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
        }
        break;
    }

    case ST_CP2_TO_CP3: {
        uint32_t pms = (uint32_t)(now - s_state_at);
        Line_TrackMode_t mode = LINE_MODE_CENTER;
        int32_t spd = TRACK_CRUISE_SPEED;
        uint8_t appr = 0U;
        uint8_t ready_center = 0U;
        int32_t wz;

        /* 1. 90° 弯与 Y 汇合口期间：前 200ms 居中过可能残留的 CP2 横杠，随后贴自身一侧(小车1左缘/小车2右缘) */
        if (s_cp3_armed) {
            mode = LINE_MODE_CENTER;
            spd  = TRACK_APPROACH_SPEED;
            appr = 1U;
        } else if (pms >= 200U && (!g_chassis.odo_valid || s_phase_dist_ticks >= Chassis_MmToTicks(80))) {
            uint8_t go_left;
            if (g_chassis.odo_valid && iabs32(s_phase_yaw_ticks) >= Chassis_MmToTicks(TRACK_TURN90_YAW_MM / 2)) {
                go_left = (s_phase_yaw_ticks < 0) ? 1U : 0U;
            } else if (iabs32(s_turn_wz_acc) >= (TRACK_TURN90_WZ_ACCUM / 2)) {
                go_left = (s_turn_wz_acc < 0) ? 1U : 0U;
            } else {
                go_left = (AGV_CAR_MODE == 1U) ? 1U : 0U;
            }
            mode = go_left ? LINE_MODE_LEFT_EDGE : LINE_MODE_RIGHT_EDGE;
        }

        wz = LineDrv_FollowStepEx(spd, appr, mode, 0);

        /* 2. 监测 CP2->CP3 90° 弯完成，并锁存实际转向供后续 CP3.5 切锁线使用 */
        if (!s_turn90_done && update_turn90_check(wz)) {
            s_turn90_done = 1U;
            s_turn90_at   = now;
            if (g_chassis.odo_valid) g_agv.exit_dir = (s_phase_yaw_ticks >= 0) ? 1 : -1;
            else                     g_agv.exit_dir = (s_turn_wz_acc >= 0) ? 1 : -1;
        }

        /* 3. 吸收 Y 型汇合口（绝不在 Y 汇合口误停） */
        if (!s_ymerge_done && s_turn90_done) {
            uint8_t ym_arm = odo_cal_ok()
                             ? (s_phase_dist_ticks >= Chassis_MmToTicks(TRACK_ODO_YMERGE_MIN_MM))
                             : (pms >= TRACK_YMERGE_MIN_MS);
            if (ym_arm && (g_line.active_cnt >= 7U || g_line.cluster_cnt >= 2U)) {
                s_ymerge_done      = 1U;
                s_ymerge_at        = now;
                s_post_event_ticks = 0;
            }
        }

        /* 4. 越过 Y 汇合口或达到兜底里程 -> 切回居中慢速武装 CP3 横杠 */
        {
            uint8_t by_ym = 0U, by_dist = 0U;
            if (s_ymerge_done && s_turn90_done) {
                by_ym = odo_cal_ok()
                        ? (s_post_event_ticks >= Chassis_MmToTicks(TRACK_ODO_POST_YMERGE_MM))
                        : ((uint32_t)(now - s_ymerge_at) >= TRACK_POST_YMERGE_MS);
            }
            if (odo_cal_ok()) {
                by_dist = (s_phase_dist_ticks >= Chassis_MmToTicks(TRACK_ODO_CP2_TO_CP3_MM)) ? 1U : 0U;
            } else if (s_turn90_done) {
                by_dist = (pms >= TRACK_CP2_TO_CP3_MIN_MS &&
                           (uint32_t)(now - s_turn90_at) >= TRACK_CP3_POST_TURN_MS) ? 1U : 0U;
            }
            ready_center = (by_ym || by_dist) ? 1U : 0U;
        }

        if (ready_center) {
            if (!s_cp3_armed) {
                if (g_line.is_single_line && ++s_cnt_b >= 2U) {
                    s_cp3_armed = 1U;
                }
            }
            if (s_cp3_armed && g_line.is_crossbar) {
                if (++s_cnt_a >= 2U) {
                    Chassis_Stop();
                    enter_state(ST_BRAKE_CP3, now);
                }
            } else {
                s_cnt_a = 0U;
            }
        }
        break;
    }

    case ST_BRAKE_CP3:
        if (service_brake_ms(now, TRACK_CP3_STOP_MS)) {
            LineDrv_ResetPid();
            enter_state(ST_DEPART_CP3, now);
        }
        break;

    case ST_DEPART_CP3: {
        int32_t l = TRACK_DEPART_SPEED, r = TRACK_DEPART_SPEED;
        if (g_line.is_single_line) s_cnt_a++;
        else                       s_cnt_a = 0U;
        if (s_cnt_a >= 2U || (uint32_t)(now - s_state_at) >= TRACK_DEPART_MAX_MS) {
            LineDrv_ResetPid();
            enter_state(ST_CENTER_STRAIGHT, now);
        } else {
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
        }
        break;
    }

    case ST_CENTER_STRAIGHT: {
        uint8_t in_fork = odo_cal_ok()
                          ? (s_phase_dist_ticks < Chassis_MmToTicks(TRACK_ODO_CP3_FORK_MM))
                          : (s_center_drive_ms < TRACK_CP3_FORK_MS);
        uint8_t slow_now = odo_cal_ok()
                           ? (s_phase_dist_ticks >= Chassis_MmToTicks(TRACK_ODO_EXIT_SLOW_MM))
                           : (s_center_drive_ms >= TRACK_EXIT_SLOW_MS);
        uint8_t skip_arc = 0U;

        /* 1. VL53L0X 闸杆实时避障（已越过三岔口颈部后生效；未接传感器时 online=0 不触发） */
        if (!in_fork && VL53L0X_IsObstacleDetected()) {
            g_agv.gate_paused = 1U;
            Chassis_Stop();
            break;
        } else if (g_agv.gate_paused) {
            g_agv.gate_paused = 0U;
            LineDrv_ResetPid();
            cp35_reset();
        }

        s_center_drive_ms += AGV_LOOP_MS;

        /* 2. 刚离开 CP3 穿过三岔口颈部(前 280mm)遇宽黑/多簇强制保直直穿，稳进中间那条路！ */
        if (in_fork && (g_line.active_cnt >= 7U || g_line.cluster_cnt >= 2U)) {
            int32_t l = TRACK_CENTER_SPEED, r = TRACK_CENTER_SPEED;
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
            break;
        }

        /* 3. V4e 事件级 CP3.5 判定（屏蔽出口三岔交会处 8 灯，精准锁停 CP3.5） */
        if (cp35_event_step(now, &skip_arc)) {
            s_c35_skip_arc = skip_arc;
            Chassis_Stop();
            enter_state(ST_BRAKE_CP35, now);
            break;
        }

        (void)LineDrv_FollowStepEx(slow_now ? TRACK_APPROACH_SPEED : TRACK_CENTER_SPEED,
                                   slow_now, LINE_MODE_CENTER, 0);
        break;
    }

    case ST_BRAKE_CP35:
        if (service_brake_ms(now, TRACK_CP35_STOP_MS)) {
            LineDrv_ResetPid();
            enter_state(ST_EXIT_TURN, now);
            s_exit_stage     = s_c35_skip_arc ? 1U : 0U;
            s_c35_skip_arc   = 0U;
            s_exit_arc_at    = now;
            s_peel_yaw_ticks = 0;
        }
        break;

    case ST_EXIT_TURN: {
        int8_t edir = get_exit_dir(); /* -1=左切进放料区1, +1=右切进放料区2 */
        if (s_exit_stage == 0U) {
            uint32_t ams = (uint32_t)(now - s_exit_arc_at);
            int32_t yaw_abs = iabs32(s_peel_yaw_ticks);
            uint8_t min_ok = odo_cal_ok()
                             ? (yaw_abs >= Chassis_MmToTicks(TRACK_ODO_EXIT_YAW_MIN_MM))
                             : (ams >= TRACK_EXIT_ARC_MIN_MS);
            uint8_t max_ok = odo_cal_ok()
                             ? (yaw_abs >= Chassis_MmToTicks(TRACK_ODO_EXIT_YAW_MAX_MM) || ams >= TRACK_EXIT_ARC_TIMEOUT_MS)
                             : (ams >= TRACK_EXIT_ARC_MAX_MS);
            uint8_t locked = (min_ok && g_line.is_single_line && ((g_line.mask & 0x7EU) != 0U)) ? 1U : 0U;

            if (locked || max_ok) {
                s_exit_stage       = 1U;
                s_phase_dist_ticks = 0;
                s_state_at         = now;
                LineDrv_ResetPid();
            } else {
                int32_t l = (edir > 0) ? TRACK_EXIT_PEEL_FAST : TRACK_EXIT_PEEL_REV;
                int32_t r = (edir > 0) ? TRACK_EXIT_PEEL_REV  : TRACK_EXIT_PEEL_FAST;
                Chassis_Drive4(l, r, l, r);
                break;
            }
        }

        /* 贴边稳态完成放料分支 90° 弯后切居中寻 CP4 横杠 */
        (void)LineDrv_FollowStepEx(TRACK_EXIT_TURN_SPEED, 0U,
                                   (edir > 0) ? LINE_MODE_RIGHT_EDGE : LINE_MODE_LEFT_EDGE,
                                   edir);
        {
            uint8_t settle_ok = odo_cal_ok()
                                ? (s_phase_dist_ticks >= Chassis_MmToTicks(TRACK_ODO_EXIT_SETTLE_MM))
                                : ((uint32_t)(now - s_state_at) >= TRACK_EXIT_SETTLE_MS);
            if (settle_ok && g_line.is_single_line) {
                LineDrv_ResetPid();
                enter_state(ST_TO_CP4, now);
            }
        }
        break;
    }

    case ST_TO_CP4:
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (s_cnt_b >= 2U && (uint32_t)(now - s_state_at) >= 120U && g_line.is_crossbar) {
            if (++s_cnt_a >= 2U) {
                Chassis_Stop();
                enter_state(ST_BRAKE_CP4, now);
                break;
            }
            Chassis_Drive4(320, 320, 320, 320);
            break;
        } else {
            s_cnt_a = 0U;
        }
        (void)LineDrv_FollowStep(TRACK_APPROACH_SPEED, 1U);
        break;

    case ST_BRAKE_CP4:
        if (service_brake(now)) {
            g_agv.grasp_step = 0U;
            enter_state(ST_CP4_DROP, now);
        }
        break;

    case ST_CP4_DROP:
        service_cp4_drop(now);
        break;

    case ST_DEPART_CP4: {
        int32_t l = TRACK_DEPART_SPEED, r = TRACK_DEPART_SPEED;
        if (g_line.is_single_line) s_cnt_a++;
        else                       s_cnt_a = 0U;
        if (s_cnt_a >= 2U || (uint32_t)(now - s_state_at) >= TRACK_DEPART_MAX_MS) {
            LineDrv_ResetPid();
            enter_state(ST_TO_PARK, now);
        } else {
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
        }
        break;
    }

    case ST_TO_PARK: {
        int32_t wz = LineDrv_FollowStep(s_turn90_done ? TRACK_APPROACH_SPEED : TRACK_CRUISE_SPEED,
                                        s_turn90_done);
        if (!s_turn90_done) {
            if (update_turn90_check(wz)) {
                s_turn90_done      = 1U;
                s_turn90_at        = now;
                s_post_event_ticks = 0;
            }
        } else {
            uint8_t park_arm = odo_cal_ok()
                               ? (s_post_event_ticks >= Chassis_MmToTicks(TRACK_ODO_PARK_BAR_MIN_MM))
                               : ((uint32_t)(now - s_turn90_at) >= TRACK_PARK_BAR_MIN_MS);
            if (park_arm && g_line.all_black) {
                if (++s_cnt_a >= 4U) {
                    Chassis_Stop();
                    enter_state(ST_BRAKE_PARK, now);
                }
            } else {
                s_cnt_a = 0U;
            }
        }
        break;
    }

    case ST_BRAKE_PARK:
        if (service_brake_ms(now, 200U)) {
            enter_state(ST_DONE, now);
        }
        break;

    case ST_DONE:
    default:
        Chassis_Stop();
        break;
    }
}
