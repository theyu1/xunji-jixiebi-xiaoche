/**
 * @file    agv_app.c
 * @brief   AGV双车模式任务状态机。CP2先确认工位与跟踪色，再停稳复测和补偿抓取。
 *          CP2的识别、位移或执行条件异常时进入状态99，等待人工处理。
 */
#include "agv_app.h"
#include "app_config.h"
#include "chassis_drv.h"
#include "line_drv.h"
#include "arm_drv.h"
#include "vision_link.h"
#include "esp_link.h"
#include "vl53l0x.h"
#include "main.h"
#include <math.h>
#include <string.h>

volatile Agv_Status_t g_agv;
volatile uint8_t g_agv_mode_cmd;
volatile uint8_t g_agv_start_cmd;

static volatile uint8_t s_estop_req;
static uint8_t  s_estop_cnt;
static uint8_t  s_reset_pending;
static uint32_t s_reset_at;
static uint32_t s_state_at;
static uint8_t  s_cnt_a, s_cnt_b, s_brake_done;
static uint16_t s_sq_ms;
static int32_t  s_cp1_dist_ticks;
static uint8_t  s_cp1_odo_valid;
static int32_t  s_phase_dist_ticks, s_phase_yaw_ticks, s_post_event_ticks, s_turn_wz_acc;

/* CP2->CP3 / 中间直道 / CP3.5 / 放料入库 阶段上下文 */
static uint8_t  s_turn90_done, s_ymerge_done, s_cp3_armed, s_passed_gate, s_mid_fork_cnt;
static uint8_t  s_obs_arm_lifted;
static uint32_t s_turn90_at, s_ymerge_at, s_center_drive_ms, s_cp3_fork_ms;
static uint32_t s_mid_fork_ms, s_post_gate_ms, s_depart_cp3_ms;
static int32_t  s_cp3_align_ms, s_post_gate_ticks;

/* CP2只在停止后采样，直接跟踪目标色块自身；异常均优雅降级完成抓取，绝不误触发状态 99 急停 */
enum { CP2_LOCATE = 1, CP2_OBSERVE, CP2_JOG, CP2_VERIFIED };
enum {
    CP2_NOTE_SLOT = 1, CP2_NOTE_LOST, CP2_NOTE_TIMEOUT, CP2_NOTE_TRAVEL,
    CP2_NOTE_STALL
};

typedef struct {
    uint32_t phase_at, servo_at, frame_seq, last_seen, first_sample;
    int32_t enc_prev[4];
    int32_t move_ticks, path_ticks, jog_start_mm, jog_mm;
    int32_t pitch_sum, pitch, cx_sum, low_cx, high_cx, last_cx;
    int32_t last_err;
    uint32_t jog_ms;
    int8_t dir;
    uint8_t quiet, samples, pitch_cnt, candidate, jogs, stalled, has_cx;
    float yaw, radius;
} Cp2Control;

static Cp2Control cp2;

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

static void enter_state(Agv_State_t next, uint32_t now)
{
    g_agv.state        = next;
    s_state_at         = now;
    s_cnt_a            = 0U;
    s_cnt_b            = 0U;
    s_brake_done       = 0U;
    s_sq_ms            = 0U;
    s_phase_dist_ticks = 0;
    s_phase_yaw_ticks  = 0;
    s_post_event_ticks = 0;
    s_turn_wz_acc      = 0;
    s_turn90_done      = 0U;
    s_ymerge_done      = 0U;
    s_cp3_armed        = 0U;
    s_turn90_at        = now;
    s_ymerge_at        = now;
    if (next == ST_CP2_ALIGN) {
        uint8_t i;
        memset(&cp2, 0, sizeof(cp2));
        for (i = 0U; i < 4U; i++) cp2.enc_prev[i] = g_chassis.enc_total[i];
        cp2.last_seen = cp2.phase_at = now;
        cp2.pitch = CP2_PITCH_DEFAULT_PX;
        cp2.frame_seq = g_vision.rx_frames;
        g_agv.align_mm = 0;
        g_agv.align_dx_filt = 0;
        g_agv.cp2_phase = CP2_LOCATE;
        g_agv.cp2_fault = 0U;
        g_agv.cp2_slot = 0U;
        g_agv.cp2_anchor = g_agv.target_color;
        g_agv.cp2_goal_cx = (int16_t)((g_agv.car_mode == AGV_CAR_2) ? CP2_TARGET_CX_CAR2 : CP2_TARGET_CX_CAR1);
        g_agv.cp2_yaw_x10 = 0;
    }
    if (next == ST_BOOT || next == ST_WAIT_START || next == ST_ESTOP) {
        s_obs_arm_lifted = 0U;
    }
    if (next == ST_DEPART_CP3) {
        s_depart_cp3_ms = 0U;
    }
    if (next == ST_CP2_TO_CP3 || next == ST_BRAKE_CP3) {
        g_agv.gate_paused = 0U;
    }
    if (next == ST_CENTER_STRAIGHT) {
        s_center_drive_ms = 0U;
        s_mid_fork_ms     = now - 1000U;
        s_mid_fork_cnt    = 0U;
        s_post_gate_ms    = now - 1000U;
        s_post_gate_ticks = 0;
        s_passed_gate     = 0U;
        g_agv.gate_paused = 0U;
    }
    Vision_SetIdleToken(token_of_state(next));
}

static void obs_arm_lift_on_stop(uint32_t now)
{
    if (!s_obs_arm_lifted && g_arm.ready && g_agv.state != ST_ESTOP) {
        if (ArmDrv_MoveCyl(0.0f, 266.0f, 140.0f + ARM_OBSTACLE_LIFT_MM,
                           ARM_PICK_VEL_RPM, ARM_PICK_ACC, now)) {
            s_obs_arm_lifted = 1U;
        }
    }
}

static void obs_arm_restore_on_resume(uint32_t now)
{
    if (s_obs_arm_lifted != 0U) {
        s_obs_arm_lifted = 0U;
#if ARM_OBSTACLE_RESTORE_ON_RESUME
        if (g_arm.ready && g_agv.state != ST_ESTOP) {
            (void)ArmDrv_MoveCyl(0.0f, 266.0f, 140.0f,
                                 ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        }
#else
        (void)now;
#endif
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
            int32_t yd = g_chassis.odo_valid ? ((g_chassis.yaw_rate_mms * 36) / 100) : 0;
            if (yd > 180) yd = 180;
            if (yd < -180) yd = -180;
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

/* 压横杠第 1 帧确认期间按偏斜方向微找平，避免车头偏斜锁停 */
static void drive_crossbar_leveling(void)
{
    if (g_line.mask == 0x7FU) {
        Chassis_Drive4(200, 310, 200, 310);
    } else if (g_line.mask == 0xFEU) {
        Chassis_Drive4(310, 200, 310, 200);
    } else {
        int32_t l = 260, r = 260;
        Chassis_StraightHold(&l, &r);
        Chassis_Drive4(l, r, l, r);
    }
}

/* 停站压横杠主动摆正：0x7F(左先压)/0xFE(右先压) 原地微枢转拉齐至 8 路全黑(0xFF)再刹停，最长 180ms 兜底防冲过 */
static uint8_t service_crossbar_square(void)
{
    if (g_line.all_black) {
        if (++s_cnt_a >= 2U) {
            return 1U;
        }
        Chassis_Drive4(200, 200, 200, 200);
        return 0U;
    }
    if (g_line.mask == 0x7FU || g_line.mask == 0xFEU) {
        s_cnt_a = 0U;
        s_sq_ms += AGV_LOOP_MS;
        if (s_sq_ms >= TRACK_CROSSBAR_SQUARE_MS) {
            return 1U;
        }
        if (g_line.mask == 0x7FU) {
            Chassis_Drive4(-100, 340, -100, 340);
        } else {
            Chassis_Drive4(340, -100, 340, -100);
        }
        return 0U;
    }
    if (s_sq_ms >= 30U) {
        /* 连续摆正至少 30ms 后脱离横杠边缘才判压杠刹停，彻底过滤 1~2 帧斜压瞬态毛刺 */
        return 1U;
    }
    s_sq_ms = 0U;
    s_cnt_a = 0U;
    return 0U;
}

/* CP2 短距定距挪车专用固定机械比例尺（不受 CP1->CP2 弯道打滑污染，也不因未标定退化为纯定时） */
static int32_t cp2_ticks_to_mm(int32_t ticks)
{
    return (ticks * TRACK_ODO_REF_MM) / TRACK_ODO_DEFAULT_TICKS;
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
    return (g_agv.car_mode == AGV_CAR_2) ? 1 : -1;
}

static void apply_car_mode(uint8_t mode)
{
    if (mode == AGV_CAR_2) {
        g_agv.car_mode  = AGV_CAR_2;
        g_agv.scan_side = +1; /* CP1 右转 +90°，K230 Mode 1 */
        g_agv.pick_side = -1; /* CP2 左转 -90°，K230 Mode 5 */
        g_agv.drop_side = -1; /* CP4 左转 -90° 放料 */
        g_agv.exit_dir  = +1; /* CP3.5 右切进放料区 2 */
    } else {
        g_agv.car_mode  = AGV_CAR_1;
        g_agv.scan_side = -1; /* CP1 左转 -90°，K230 Mode 2 */
        g_agv.pick_side = +1; /* CP2 右转 +90°，K230 Mode 4 */
        g_agv.drop_side = +1; /* CP4 右转 +90° 放料 */
        g_agv.exit_dir  = -1; /* CP3.5 左切进放料区 1 */
    }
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

static uint8_t cp2_bar_armed(uint32_t now, uint32_t fallback_ms)
{
    if (s_cp1_odo_valid && g_chassis.odo_valid) {
        return ((g_chassis.total_dist_ticks - s_cp1_dist_ticks) >=
                Chassis_MmToTicks(TRACK_ODO_CP2_BAR_MIN_MM)) ? 1U : 0U;
    }
    return ((uint32_t)(now - s_state_at) >= fallback_ms) ? 1U : 0U;
}

static uint8_t cp2_travel_limited(void)
{
    return (iabs32(g_agv.align_mm) >= CP2_MOVE_LIMIT_MM ||
            cp2_ticks_to_mm(cp2.path_ticks) >= CP2_PATH_LIMIT_MM) ? 1U : 0U;
}

/* 更新四轮静止判定与位移累计（纯统计，绝不触发状态 99 急停） */
static void cp2_feedback(uint32_t now)
{
    uint8_t i, quiet = 1U;
    if (!g_chassis.enc_online) {
        if (g_chassis.cmd[0] == 0 && g_chassis.cmd[1] == 0 &&
            g_chassis.cmd[2] == 0 && g_chassis.cmd[3] == 0 &&
            (uint32_t)(now - cp2.phase_at) >= CP2_MOVE_SETTLE_MS) {
            cp2.quiet = 2U;
        } else {
            cp2.quiet = 0U;
        }
        return;
    }
    if (g_chassis.enc_fresh) {
        for (i = 0U; i < 4U; i++) {
            int32_t diff = (int32_t)((uint32_t)g_chassis.enc_total[i] - (uint32_t)cp2.enc_prev[i]);
            cp2.enc_prev[i] = g_chassis.enc_total[i];
            if (diff < -1500 || diff > 1500) {
                continue;
            }
            if (iabs32(diff) > CP2_QUIET_DELTA_TICKS || g_chassis.cmd[i] != 0) quiet = 0U;
        }
        if (!quiet) {
            cp2.quiet = 0U;
            cp2.samples = 0U;
        } else if (cp2.quiet < 3U) {
            cp2.quiet++;
        }
        cp2.move_ticks += g_chassis.last_d_fwd;
        cp2.path_ticks += iabs32(g_chassis.last_d_fwd);
        g_agv.align_mm = cp2_ticks_to_mm(cp2.move_ticks);
    } else if (g_chassis.cmd[0] == 0 && g_chassis.cmd[1] == 0 &&
               g_chassis.cmd[2] == 0 && g_chassis.cmd[3] == 0 &&
               (uint32_t)(now - cp2.phase_at) >= (CP2_MOVE_SETTLE_MS + 300U)) {
        if (cp2.quiet < 2U) cp2.quiet = 2U;
    }
}

static void cp2_observe(uint32_t now)
{
    Chassis_Stop();
    cp2.phase_at = now;
    cp2.samples = 0U;
    cp2.quiet = 0U;
    cp2.frame_seq = g_vision.rx_frames;
    g_agv.cp2_phase = CP2_OBSERVE;
    g_agv.align_dx_filt = 0;
}

static int32_t cp2_reference(void)
{
    return (g_agv.car_mode == AGV_CAR_2) ? CP2_TARGET_CX_CAR2 : CP2_TARGET_CX_CAR1;
}

/* 统一收尾进入抓取：按停稳实测偏差做限幅几何补偿，绝不锁停在状态 99 */
static void cp2_finish_and_grasp(uint32_t now, float offset_mm, uint8_t note)
{
    float r    = (g_agv.car_mode == AGV_CAR_2) ? CP2_PICK_RADIUS_CAR2_MM : CP2_PICK_RADIUS_CAR1_MM;
    float trim = (g_agv.car_mode == AGV_CAR_2) ? CP2_PICK_YAW_OFF_CAR2_DEG : CP2_PICK_YAW_OFF_CAR1_DEG;
    float delta, rad, max_off;

    if (r < ARM_PICK_APPROACH_R_MM) r = ARM_PICK_APPROACH_R_MM;
    max_off = r * tanf(CP2_PICK_MAX_YAW_DEG * (3.14159265f / 180.0f));
    if (offset_mm >  max_off) offset_mm =  max_off;
    if (offset_mm < -max_off) offset_mm = -max_off;

    delta = trim - atan2f(offset_mm, r) * (180.0f / 3.14159265f);
    if (delta >  CP2_PICK_MAX_YAW_DEG) delta =  CP2_PICK_MAX_YAW_DEG;
    if (delta < -CP2_PICK_MAX_YAW_DEG) delta = -CP2_PICK_MAX_YAW_DEG;

    rad = sqrtf(r * r + offset_mm * offset_mm);
    if (rad < ARM_PICK_APPROACH_R_MM) rad = ARM_PICK_APPROACH_R_MM;
    if (rad > 395.0f) rad = 395.0f;

    cp2.yaw           = (float)(g_agv.pick_side * 90) + delta;
    cp2.radius        = rad;
    g_agv.cp2_fault   = note;
    g_agv.cp2_yaw_x10 = (int16_t)(delta * 10.0f + (delta < 0.0f ? -0.5f : 0.5f));
    g_agv.cp2_phase   = CP2_VERIFIED;
    g_agv.grasp_step  = 0U;
    Chassis_Stop();
    Vision_SetMode(0U, 0U, now);
    enter_state(ST_CP2_GRASP, now);
}

/* 直盯目标色块自身：grip_cx 即目标色块正对夹爪时的中心坐标 */
static void cp2_verify(uint32_t now, int32_t cx, uint8_t note)
{
    int32_t pitch   = (cp2.pitch >= CP2_PITCH_MIN_PX && cp2.pitch <= CP2_PITCH_MAX_PX)
                      ? cp2.pitch : (int32_t)CP2_PITCH_DEFAULT_PX;
    int32_t grip_cx = cp2_reference();
    float offset = (float)(CP2_VIS_COMP_SIGN * (grip_cx - cx) * (CP2_SLOTS_SPAN_MM / 2)) / (float)pitch;
    cp2_finish_and_grasp(now, offset, note);
}

/* 定工位并采样单槽像素跨度 pitch（全程盯目标自身，不切换查询颜色） */
static void cp2_locate(uint32_t now, uint8_t fresh)
{
    uint8_t slot = g_vision.slot;
    int32_t pitch = g_vision.dy, cx = g_vision.dx;
    Chassis_Stop();
    if ((uint32_t)(now - s_state_at) >= CP2_SLOT_TIMEOUT_MS) {
        if (cp2.has_cx) {
            cp2.pitch = (cp2.pitch_cnt > 0U) ? (cp2.pitch_sum / cp2.pitch_cnt) : (int32_t)CP2_PITCH_DEFAULT_PX;
            if (cp2.pitch < CP2_PITCH_MIN_PX || cp2.pitch > CP2_PITCH_MAX_PX) cp2.pitch = CP2_PITCH_DEFAULT_PX;
            g_agv.cp2_slot    = (cp2.candidate >= 1U && cp2.candidate <= 3U) ? cp2.candidate : 2U;
            g_agv.cp2_anchor  = g_agv.target_color;
            g_agv.cp2_goal_cx = (int16_t)cp2_reference();
            cp2.servo_at      = now;
            cp2.last_seen     = now;
            cp2_observe(now);
        } else {
            g_agv.cp2_slot = 2U;
            cp2_finish_and_grasp(now, 0.0f, CP2_NOTE_SLOT);
        }
        return;
    }
    if (!fresh) return;
    if ((uint32_t)(now - g_vision.last_rx_ms) > CP2_VIS_FRESH_MS) {
        cp2.samples = 0U;
        cp2.pitch_cnt = 0U;
        cp2.pitch_sum = 0;
        return;
    }
    if (cp2.quiet < 2U || !g_vision.seen || g_vision.req_color != g_agv.target_color ||
        slot < 1U || slot > 3U || cx <= 0 || cx >= CP2_ROI_WIDTH) {
        cp2.samples = 0U;
        cp2.pitch_cnt = 0U;
        cp2.pitch_sum = 0;
        return;
    }
    if (!cp2.samples || slot != cp2.candidate || (uint32_t)(now - cp2.last_seen) > CP2_VIS_FRESH_MS) {
        cp2.samples = 0U;
        cp2.pitch_cnt = 0U;
        cp2.pitch_sum = 0;
        cp2.candidate = slot;
    }
    cp2.last_seen = now;
    cp2.last_cx   = cx;
    cp2.has_cx    = 1U;
    g_agv.align_dx_filt = (int16_t)cx;
    if (pitch >= CP2_PITCH_MIN_PX && pitch <= CP2_PITCH_MAX_PX) {
        cp2.pitch_sum += pitch;
        cp2.pitch_cnt++;
    }
    if (++cp2.samples < CP2_SLOT_CONFIRM_FRAMES) return;

    cp2.pitch = (cp2.pitch_cnt > 0U) ? (cp2.pitch_sum / cp2.pitch_cnt) : (int32_t)CP2_PITCH_DEFAULT_PX;
    if (cp2.pitch < CP2_PITCH_MIN_PX || cp2.pitch > CP2_PITCH_MAX_PX) cp2.pitch = CP2_PITCH_DEFAULT_PX;
    g_agv.cp2_slot    = slot;
    g_agv.cp2_anchor  = g_agv.target_color;
    g_agv.cp2_goal_cx = (int16_t)cp2_reference();
    cp2.servo_at      = now;
    cp2.last_seen     = now;
    cp2_observe(now);
}

static void cp2_drive_jog(void)
{
    int32_t speed = (cp2.jog_mm >= 20) ? CP2_MOVE_FAST_SPEED : CP2_VIS_JOG_SPEED;
    LineDrv_AlignStep((int16_t)(cp2.dir * speed));
}

static void cp2_plan_jog(uint32_t now, int32_t cx)
{
    int32_t err = g_agv.cp2_goal_cx - cx;
    int32_t pitch = (cp2.pitch >= CP2_PITCH_MIN_PX && cp2.pitch <= CP2_PITCH_MAX_PX)
                    ? cp2.pitch : (int32_t)CP2_PITCH_DEFAULT_PX;
    int32_t distance = iabs32(err) * (CP2_SLOTS_SPAN_MM / 2) / pitch;
    if (cp2.jogs) {
        if (iabs32(cp2.last_err) - iabs32(err) < 3) cp2.stalled++;
        else cp2.stalled = 0U;
        if (cp2.stalled >= CP2_MAX_NO_PROGRESS || cp2.jogs >= CP2_MAX_JOGS) {
            cp2_verify(now, cx, CP2_NOTE_STALL);
            return;
        }
    }
    cp2.last_err = err;
    cp2.dir = (int8_t)(g_agv.pick_side * CP2_VIS_COMP_SIGN * (err > 0 ? 1 : -1));
    cp2.jog_mm = (distance * 2) / 3;
    if (cp2.jog_mm < 4) cp2.jog_mm = 4;
    if (cp2.jog_mm > CP2_JOG_MAX_MM) cp2.jog_mm = CP2_JOG_MAX_MM;
    if (iabs32(g_agv.align_mm + cp2.dir * cp2.jog_mm) >= CP2_MOVE_LIMIT_MM ||
        cp2_ticks_to_mm(cp2.path_ticks) + cp2.jog_mm >= CP2_PATH_LIMIT_MM) {
        cp2_verify(now, cx, CP2_NOTE_TRAVEL);
        return;
    }
    cp2.jog_ms = CP2_JOG_MIN_MS + (uint32_t)(cp2.jog_mm - 4) * 5U;
    if (cp2.jog_ms > CP2_JOG_MAX_MS) cp2.jog_ms = CP2_JOG_MAX_MS;
    cp2.jog_start_mm = g_agv.align_mm;
    cp2.phase_at = now;
    cp2.jogs++;
    cp2.quiet = 0U;
    cp2.samples = 0U;
    g_agv.cp2_phase = CP2_JOG;
    cp2_drive_jog();
}

static void service_cp2_align(uint32_t now)
{
    int32_t cx = g_vision.dx, err = g_agv.cp2_goal_cx - cx;
    uint8_t fresh = (g_vision.rx_frames != cp2.frame_seq);
    uint8_t visible = (g_vision.seen && cx > 0 && cx < CP2_ROI_WIDTH &&
                       g_vision.req_color == g_agv.target_color &&
                       (uint32_t)(now - g_vision.last_rx_ms) <= CP2_VIS_FRESH_MS);
    cp2_feedback(now);
    if ((uint32_t)(g_vision.rx_frames - cp2.frame_seq) > 1U) cp2.samples = 0U;
    cp2.frame_seq = g_vision.rx_frames;
    if (g_agv.cp2_phase == CP2_LOCATE) {
        cp2_locate(now, fresh);
        return;
    }
    if ((uint32_t)(now - cp2.servo_at) >= CP2_VIS_TIMEOUT_MS) {
        if (cp2.has_cx) cp2_verify(now, cp2.last_cx, CP2_NOTE_TIMEOUT);
        else            cp2_finish_and_grasp(now, 0.0f, CP2_NOTE_TIMEOUT);
        return;
    }
    if ((uint32_t)(now - cp2.last_seen) >= CP2_VIS_LOST_MS) {
        if (cp2.has_cx) cp2_verify(now, cp2.last_cx, CP2_NOTE_LOST);
        else            cp2_finish_and_grasp(now, 0.0f, CP2_NOTE_LOST);
        return;
    }
    if (g_agv.cp2_phase == CP2_JOG) {
        int32_t moved = cp2.dir * (g_agv.align_mm - cp2.jog_start_mm);
        /* 适配 55mm 单步幅，跳变保护阈值放宽至 150px */
        if (!visible || cp2_travel_limited() || moved >= cp2.jog_mm ||
            (uint32_t)(now - cp2.phase_at) >= cp2.jog_ms ||
            (fresh && (iabs32(err) <= CP2_VIS_DEADBAND_PX || err * cp2.last_err < 0 ||
                       iabs32(err - cp2.last_err) > 150))) {
            cp2_observe(now);
        } else {
            cp2_drive_jog();
        }
        return;
    }
    Chassis_Stop();
    if (!visible || cp2.quiet < 2U || (uint32_t)(now - cp2.phase_at) < CP2_MOVE_SETTLE_MS) {
        cp2.samples = 0U;
        g_agv.align_dx_filt = 0;
        return;
    }
    if (!fresh) return;
    if (cp2.jogs && iabs32(err - cp2.last_err) > 150) {
        cp2.samples = 0U;
        g_agv.align_dx_filt = 0;
        return;
    }
    if ((uint32_t)(now - cp2.last_seen) > CP2_VIS_FRESH_MS ||
        cx - cp2.low_cx > CP2_VIS_SPREAD_PX || cp2.high_cx - cx > CP2_VIS_SPREAD_PX) {
        cp2.samples = 0U;
    }
    cp2.last_seen = now;
    if (!cp2.samples) {
        cp2.first_sample = now;
        cp2.cx_sum = 0;
        cp2.high_cx = cp2.low_cx = cx;
    }
    if (cx < cp2.low_cx) cp2.low_cx = cx;
    if (cx > cp2.high_cx) cp2.high_cx = cx;
    cp2.cx_sum += cx;
    cp2.samples++;
    cx = (cp2.cx_sum + cp2.samples / 2) / cp2.samples;
    cp2.last_cx = cx;
    cp2.has_cx  = 1U;
    g_agv.align_dx_filt = (int16_t)cx;
    if (cp2.samples < CP2_VIS_CONFIRM_FRAMES ||
        (uint32_t)(now - cp2.first_sample) < CP2_VIS_CONFIRM_MS) return;

    if (cp2_travel_limited()) {
        cp2_verify(now, cx, CP2_NOTE_TRAVEL);
        return;
    }
    if (cp2.low_cx >= g_agv.cp2_goal_cx - CP2_VIS_DEADBAND_PX &&
        cp2.high_cx <= g_agv.cp2_goal_cx + CP2_VIS_DEADBAND_PX) {
        cp2_verify(now, cx, 0U);
    } else if (iabs32(g_agv.cp2_goal_cx - cx) > CP2_VIS_DEADBAND_PX) {
        cp2_plan_jog(now, cx);
    } else {
        cp2.samples = 0U;
    }
}

static void service_cp2_grasp(uint32_t now)
{
    float pyaw = cp2.yaw, pick_r = cp2.radius;
    float grasp_z = CP2_PICK_GRASP_Z_MM;
    Chassis_Stop();
    if (ArmDrv_IsBusy()) return;

    if (pick_r < ARM_PICK_APPROACH_R_MM) {
        pick_r = ARM_PICK_APPROACH_R_MM;
    }

    switch (g_agv.grasp_step) {
    case 0U:
        if ((uint32_t)(now - s_state_at) < 120U) return;
        ArmDrv_GripperSet(GRIP_OPEN_DEG, now);
        g_agv.grasp_step = 1U;
        break;
    case 1U:
        (void)ArmDrv_MoveCyl(pyaw, ARM_PICK_APPROACH_R_MM, ARM_PICK_HOVER_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 2U;
        break;
    case 2U:
        (void)ArmDrv_MoveCyl(pyaw, pick_r, ARM_PICK_MID_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 3U;
        break;
    case 3U:
        (void)ArmDrv_MoveCyl(pyaw, pick_r, grasp_z, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 4U;
        break;
    case 4U:
        ArmDrv_GripperSet(GRIP_CLOSE_DEG, now);
        g_agv.grasp_step = 5U;
        break;
    case 5U:
        (void)ArmDrv_MoveCyl(pyaw, pick_r, ARM_PICK_MID_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 6U;
        break;
    case 6U:
        (void)ArmDrv_RetractHome(now);
        g_agv.grasp_step = 7U;
        break;
    case 7U:
        (void)ArmDrv_TurnYaw(0, now);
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
        ArmDrv_TurnYaw((int16_t)(g_agv.drop_side * 90), now);
        g_agv.grasp_step = 1U;
        break;
    case 1U:
        ArmDrv_MoveCyl(dyaw, ARM_DROP_RADIUS_MM, ARM_DROP_HOVER_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 2U;
        break;
    case 2U:
        ArmDrv_MoveCyl(dyaw, ARM_DROP_RADIUS_MM, ARM_DROP_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 3U;
        break;
    case 3U:
        ArmDrv_GripperSet(GRIP_OPEN_DEG, now);
        g_agv.grasp_step = 4U;
        break;
    case 4U:
        ArmDrv_MoveCyl(dyaw, ARM_DROP_RADIUS_MM, ARM_DROP_HOVER_Z_MM, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
        g_agv.grasp_step = 5U;
        break;
    case 5U:
        ArmDrv_RetractHome(now);
        g_agv.grasp_step = 6U;
        break;
    case 6U:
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
uint8_t AgvApp_CanSwitchCarMode(void)
{
    return (g_agv.state == ST_BOOT || g_agv.state == ST_WAIT_START) ? 1U : 0U;
}

uint8_t AgvApp_SetCarMode(uint8_t mode)
{
    if ((mode != AGV_CAR_1 && mode != AGV_CAR_2) || !AgvApp_CanSwitchCarMode()) {
        return 0U;
    }
    apply_car_mode(mode);
    g_agv.mode_selected = 1U;
    g_agv.start_armed   = 0U;
    return 1U;
}

uint8_t AgvApp_ToggleCarMode(void)
{
    return AgvApp_SetCarMode((g_agv.car_mode == AGV_CAR_1) ? (uint8_t)AGV_CAR_2 : (uint8_t)AGV_CAR_1);
}

uint8_t AgvApp_GetCarMode(void)
{
    return g_agv.car_mode;
}

uint8_t AgvApp_RequestStart(void)
{
    if (g_agv.state != ST_WAIT_START || g_agv.mode_selected == 0U) {
        return 0U;
    }
    g_agv.start_armed = 1U;
    return 1U;
}

uint8_t AgvApp_IsStartArmed(void)
{
    return g_agv.start_armed;
}

void AgvApp_OnEstopKey(void)
{
    /* 仅置采样提示，不直接单脉冲锁死，防止电机 EMI 干扰误触发急停 */
    s_estop_req = 1U;
}

void AgvApp_TriggerRemoteEstop(void)
{
    uint32_t now = HAL_GetTick();
    Chassis_Stop();
    ArmDrv_EmergencyStop();
    Vision_SetMode(0U, 0U, now);
    enter_state(ST_ESTOP, now);
}

void AgvApp_TriggerRemoteReset(void)
{
    uint32_t now = HAL_GetTick();
    Chassis_Stop();
    ArmDrv_EmergencyStop();
    Vision_SetMode(0U, 0U, now);
    s_obs_arm_lifted = 0U;
    if (s_reset_pending == 0U) {
        s_reset_pending = 1U;
        s_reset_at      = now;
    }
}

void AgvApp_Init(void)
{
    uint32_t now = HAL_GetTick();
    memset((void *)&g_agv, 0, sizeof(g_agv));
    g_agv_mode_cmd      = 0U;
    g_agv_start_cmd     = 0U;
    s_cp1_odo_valid     = 0U;
    s_obs_arm_lifted    = 0U;
    s_estop_req         = 0U;
    s_estop_cnt         = 0U;
    s_reset_pending     = 0U;
    s_reset_at          = 0U;
    g_agv.target_color  = 1U;
    g_agv.mode_selected = (AGV_WAIT_WEB_START != 0U) ? 0U : 1U;
    g_agv.start_armed   = (AGV_WAIT_WEB_START != 0U) ? 0U : 1U;
    g_agv.esp_rx_cmds   = 0U;
    apply_car_mode((uint8_t)AGV_CAR_MODE);
    Chassis_Init();
    LineDrv_Init();
    ArmDrv_Init();
    Vision_Init();
    (void)VL53L0X_Init();

    ArmDrv_StartBootInit(now);
    enter_state(ST_BOOT, now);
    EspLink_Init();
}

void AgvApp_FastPoll(uint32_t now)
{
    ArmDrv_Update(now);
    Vision_Update(now);
    EspLink_Update(now);
    if (s_reset_pending != 0U && (uint32_t)(now - s_reset_at) >= 50U) {
        Chassis_Stop();
        NVIC_SystemReset();
    }
}

void AgvApp_Step10ms(uint32_t now)
{
    if (s_reset_pending != 0U) {
        Chassis_Stop();
        return;
    }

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
            s_post_gate_ticks  += g_chassis.last_d_fwd;
        }
        s_phase_yaw_ticks += g_chassis.last_d_yaw;
    }

    /* 全程 25Hz 轻量轮询 VL53L0X（单次 <0.3ms），避免跑完 CP1/CP2 停询 30s 后传感器复位卡死，并供网页实时监测 */
    if (g_agv.state != ST_ESTOP) {
        VL53L0X_Update();
    }

    if (g_agv.state == ST_ESTOP) {
        Chassis_Stop();
        return;
    }

    if (g_agv_mode_cmd != 0U) {
        uint8_t req = g_agv_mode_cmd;
        g_agv_mode_cmd = 0U;
        (void)AgvApp_SetCarMode(req);
    }

    if (g_agv_start_cmd != 0U) {
        g_agv_start_cmd = 0U;
        (void)AgvApp_RequestStart();
    }

    switch (g_agv.state) {
    case ST_BOOT:
        Chassis_Stop();
        if (g_chassis.config_done && g_arm.ready) {
            enter_state(ST_WAIT_START, now);
        }
        break;

    case ST_WAIT_START: {
        uint8_t launch_ok = (AGV_WAIT_WEB_START == 0U) ? 1U : g_agv.start_armed;
        Chassis_Stop();
        Vision_SetIdleToken(token_of_state(ST_WAIT_START));
        if (launch_ok && g_line.online && g_line.all_black) {
            if (++s_cnt_a >= TRACK_START_BLACK_FRAMES) {
                LineDrv_ResetPid();
                enter_state(ST_LEAVE_BOX, now);
            }
        } else {
            s_cnt_a = 0U;
        }
        break;
    }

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
        /* 先见至少 2 帧干净单线再武装 CP1 横杠；压杠偏斜(0x7F/0xFE)时先微枢转摆正再刹停 */
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (s_cnt_b >= 2U && (uint32_t)(now - s_state_at) >= 50U && (g_line.is_crossbar || s_sq_ms > 0U)) {
            if (service_crossbar_square()) {
                s_cp1_dist_ticks = g_chassis.total_dist_ticks;
                s_cp1_odo_valid  = g_chassis.odo_valid;
                Chassis_Stop();
                enter_state(ST_BRAKE_CP1, now);
            }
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
        int32_t wz;
        if (!s_turn90_done) {
            wz = LineDrv_FollowStep(TRACK_TURN90_SPEED, 0U);
            if (update_turn90_check(wz)) {
                s_turn90_done = 1U;
                s_turn90_at   = now;
                s_cnt_a       = 0U;
                s_cnt_b       = 0U;
                s_sq_ms       = 0U;
            }
        } else {
            /* 出 90° 弯立即切入慢速高增益进站拉正模式，留足直道距离摆正车身！ */
            if (cp2_bar_armed(now, 400U) && (uint32_t)(now - s_turn90_at) >= 150U &&
                (g_line.is_crossbar || s_sq_ms > 0U)) {
                if (service_crossbar_square()) {
                    if (s_cp1_odo_valid && g_chassis.odo_valid) {
                        Chassis_CalibrateRef(g_chassis.total_dist_ticks - s_cp1_dist_ticks);
                    }
                    Chassis_Stop();
                    enter_state(ST_BRAKE_CP2, now);
                }
                break;
            }
            wz = LineDrv_FollowStep(TRACK_APPROACH_SPEED, 1U);
            if (g_line.is_single_line && iabs32((int32_t)g_line.error) <= 10 && iabs32(wz) <= 180) {
                s_cnt_b++;
            } else {
                s_cnt_b = 0U;
            }
            if (s_cnt_b >= 5U || (uint32_t)(now - s_turn90_at) >= 500U) {
                enter_state(ST_TO_CP2, now);
                break;
            }
        }
        break;
    }

    case ST_TO_CP2:
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (cp2_bar_armed(now, 250U) && s_cnt_b >= 2U &&
            (uint32_t)(now - s_state_at) >= 80U && (g_line.is_crossbar || s_sq_ms > 0U)) {
            if (service_crossbar_square()) {
                if (s_cp1_odo_valid && g_chassis.odo_valid) {
                    Chassis_CalibrateRef(g_chassis.total_dist_ticks - s_cp1_dist_ticks);
                }
                Chassis_Stop();
                enter_state(ST_BRAKE_CP2, now);
            }
            break;
        } else {
            s_cnt_a = 0U;
            s_sq_ms = 0U;
        }
        (void)LineDrv_FollowStep(TRACK_APPROACH_SPEED, 1U);
        break;

	case ST_BRAKE_CP2:
        if (service_brake(now)) {
            (void)ArmDrv_TurnYaw((int16_t)(g_agv.pick_side * 90), now);
            enter_state(ST_CP2_TURN, now);
        }
        break;
		
    case ST_CP2_TURN:
        Chassis_Stop();
        if (!ArmDrv_IsBusy()) {
            ArmDrv_GripperSet(GRIP_OPEN_DEG, now);
            Vision_SetMode(g_agv.pick_side > 0 ? 4U : 5U, g_agv.target_color, now);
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
            int32_t align_comp_mm = g_agv.align_mm;
            int32_t align_comp;
            if (align_comp_mm < -260) align_comp_mm = -260;
            if (align_comp_mm >  260) align_comp_mm =  260;
            align_comp = Chassis_MmToTicks(align_comp_mm);
            LineDrv_ResetPid();
            enter_state(ST_CP2_TO_CP3, now);
            /* 补偿 CP2 视觉对正时的前后偏移（抓后块 align_mm<0 增大屏蔽距离，抓前块 align_mm>0 相应扣减） */
            s_phase_dist_ticks = align_comp;
            s_cp3_align_ms     = -align_comp_mm * 3;
            s_cp3_fork_ms      = now - 1000U;
        } else {
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
        }
        break;
    }

    case ST_CP2_TO_CP3: {
        uint32_t pms = (uint32_t)(now - s_state_at);
        Line_TrackMode_t mode = LINE_MODE_CENTER;
        int32_t spd = TRACK_TURN90_SPEED;
        uint8_t appr = 0U;
        uint8_t ready_center = 0U;
        uint8_t fork_recent, sharp_err;
        int32_t ym_min_ms = (int32_t)TRACK_YMERGE_MIN_MS + s_cp3_align_ms;
        int32_t cp3_min_ms = (int32_t)TRACK_CP2_TO_CP3_MIN_MS + s_cp3_align_ms;
        int32_t wz;

        if (ym_min_ms < 300)   ym_min_ms = 300;
        if (cp3_min_ms < 1500) cp3_min_ms = 1500;

        if (g_line.cluster_cnt >= 2U) {
            s_cp3_fork_ms = now;
        }
        fork_recent = ((uint32_t)(now - s_cp3_fork_ms) < 80U) ? 1U : 0U;
        sharp_err   = (iabs32((int32_t)g_line.error) > 22) ? 1U : 0U;

        /* 若已切回中间直道武装 CP3，开启避障安全兜底（防漏检 CP3 时撞向障碍物） */
        if (s_cp3_armed && VL53L0X_IsObstacleDetected()) {
            g_agv.gate_paused = 1U;
            Chassis_Stop();
            obs_arm_lift_on_stop(now);
            break;
        } else if (g_agv.gate_paused) {
            g_agv.gate_paused = 0U;
            obs_arm_restore_on_resume(now);
            LineDrv_ResetPid();
        }

        /* 若已武装 CP3 横杠且非三岔口瞬态/急弯，走 3 帧确认 + 压杠微找平 */
        if (s_cp3_armed && g_line.is_crossbar && !fork_recent && !sharp_err) {
            if (++s_cnt_a >= TRACK_CP3_CONFIRM_FRAMES) {
                Chassis_Stop();
                enter_state(ST_BRAKE_CP3, now);
            } else {
                drive_crossbar_leveling();
            }
            break;
        }
        s_cnt_a = 0U;

        /* 1. 90° 弯与 Y 汇合口期间：前 200ms 居中过可能残留的 CP2 横杠，随后贴自身一侧(小车1左缘/小车2右缘) */
        if (s_cp3_armed) {
            mode = LINE_MODE_CENTER;
            spd  = TRACK_APPROACH_SPEED;
            appr = 1U;
        } else if (pms >= 200U && (!g_chassis.odo_valid || s_phase_dist_ticks >= Chassis_MmToTicks(80))) {
            mode = (g_agv.car_mode == AGV_CAR_2) ? LINE_MODE_RIGHT_EDGE : LINE_MODE_LEFT_EDGE;
        }

        wz = LineDrv_FollowStepEx(spd, appr, mode, 0);

        /* 2. 监测 CP2->CP3 90° 弯完成（保持 g_agv.exit_dir 严格跟随当前车辆模式不被覆盖） */
        if (!s_turn90_done && update_turn90_check(wz)) {
            s_turn90_done = 1U;
            s_turn90_at   = now;
        }

        /* 3. 吸收 Y 型汇合口（绝不在 Y 汇合口误停） */
        if (!s_ymerge_done && s_turn90_done) {
            uint8_t ym_arm = odo_cal_ok()
                             ? (s_phase_dist_ticks >= Chassis_MmToTicks(TRACK_ODO_YMERGE_MIN_MM))
                             : (pms >= (uint32_t)ym_min_ms);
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
                by_dist = (pms >= (uint32_t)cp3_min_ms &&
                           (uint32_t)(now - s_turn90_at) >= TRACK_CP3_POST_TURN_MS) ? 1U : 0U;
            } else if (pms >= (uint32_t)(cp3_min_ms + 1500)) {
                /* 编码器离线且弯道打滑未触发 s_turn90_done 时的安全兜底，确保绝不永久漏武装 CP3 与避障 */
                by_dist = 1U;
            }
            ready_center = (by_ym || by_dist) ? 1U : 0U;
        }

        if (ready_center && !s_cp3_armed) {
            if (g_line.is_single_line && !fork_recent) {
                if (++s_cnt_b >= 2U) {
                    s_cp3_armed = 1U;
                }
            } else {
                s_cnt_b = 0U;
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
        /* 消除离开 CP3 横杠期间的避障盲区：若闸杆/障碍物就在 CP3 前方立即停等 */
        if (VL53L0X_IsObstacleDetected()) {
            g_agv.gate_paused = 1U;
            Chassis_Stop();
            obs_arm_lift_on_stop(now);
            break;
        } else if (g_agv.gate_paused) {
            g_agv.gate_paused = 0U;
            obs_arm_restore_on_resume(now);
        }
        s_depart_cp3_ms += AGV_LOOP_MS;
        if (g_line.is_single_line) s_cnt_a++;
        else                       s_cnt_a = 0U;
        if (s_cnt_a >= 2U || s_depart_cp3_ms >= TRACK_DEPART_MAX_MS) {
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
        uint8_t obs_armed = ((uint32_t)(now - s_state_at) >= TRACK_GATE_OBS_GUARD_MS) ? 1U : 0U;
        uint8_t bar_gate_ok, post_gate_ok, fork_recent, sharp_err;

        /* 1. VL53L0X 闸杆实时避障：仅 60ms 极短启动窗，刚过 CP3 立即生效，彻底消除原 280mm/800ms 盲区 */
        if (obs_armed && VL53L0X_IsObstacleDetected()) {
            g_agv.gate_paused = 1U;
            Chassis_Stop();
            obs_arm_lift_on_stop(now);
            break;
        } else if (g_agv.gate_paused) {
            g_agv.gate_paused = 0U;
            obs_arm_restore_on_resume(now);
            s_passed_gate     = 1U;
            s_post_gate_ms    = now;
            s_post_gate_ticks = 0;
            s_cnt_a           = 0U;
            s_cnt_b           = 0U;
            LineDrv_ResetPid();
        }

        s_center_drive_ms += AGV_LOOP_MS;

        /* 2. 三岔路口双簇防护窗（连续 2 帧双簇才刷新 250ms 保护窗，避免斜压真 CP3.5 过渡帧自屏蔽） */
        if (g_line.cluster_cnt >= 2U) {
            if (s_mid_fork_cnt < 10U) s_mid_fork_cnt++;
            if (s_mid_fork_cnt >= 2U) {
                s_mid_fork_ms = now;
            }
        } else {
            s_mid_fork_cnt = 0U;
        }
        fork_recent = ((uint32_t)(now - s_mid_fork_ms) < TRACK_MID_FORK_GUARD_MS) ? 1U : 0U;
        sharp_err   = (iabs32((int32_t)g_line.error) > 22) ? 1U : 0U;

        /* 3. 刚离开 CP3 穿过三岔口颈部(前 280mm)遇宽黑/多簇强制保直直穿，稳进中间那条路 */
        if (in_fork && (g_line.active_cnt >= 7U || g_line.cluster_cnt >= 2U)) {
            int32_t l = TRACK_CENTER_SPEED, r = TRACK_CENTER_SPEED;
            s_cnt_a = 0U;
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
            break;
        }

        /* 4. 屏蔽门限 + 过障后短屏蔽 + 连续 3 帧 CP3.5 横杠确认（期间微找平） */
        bar_gate_ok = (odo_cal_ok()
                       ? (s_phase_dist_ticks >= Chassis_MmToTicks(TRACK_ODO_EXIT_BAR_MIN_MM))
                       : (s_center_drive_ms >= TRACK_EXIT_BAR_MIN_MS)) ? 1U : 0U;
        if (s_passed_gate != 0U) {
            post_gate_ok = (odo_cal_ok()
                            ? (s_post_gate_ticks >= Chassis_MmToTicks(TRACK_POST_GATE_GUARD_MM))
                            : ((uint32_t)(now - s_post_gate_ms) >= TRACK_POST_GATE_GUARD_MS)) ? 1U : 0U;
        } else {
            post_gate_ok = 1U;
        }

        if (bar_gate_ok && post_gate_ok && !fork_recent && !sharp_err) {
            if (g_line.is_single_line && s_cnt_b < 5U) {
                s_cnt_b++;
            }
            if (s_cnt_b >= 2U && g_line.is_crossbar) {
                if (++s_cnt_a >= TRACK_CP35_CONFIRM_FRAMES) {
                    Chassis_Stop();
                    enter_state(ST_BRAKE_CP35, now);
                } else {
                    drive_crossbar_leveling();
                }
                break;
            }
            s_cnt_a = 0U;
        } else {
            s_cnt_a = 0U;
            if (fork_recent) {
                s_cnt_b = 0U;
            }
        }

        (void)LineDrv_FollowStepEx(slow_now ? TRACK_APPROACH_SPEED : TRACK_CENTER_SPEED,
                                   slow_now, LINE_MODE_CENTER, 0);
        break;
    }

    case ST_BRAKE_CP35:
        if (service_brake_ms(now, TRACK_CP35_STOP_MS)) {
            LineDrv_ResetPid();
            enter_state(ST_EXIT_TURN, now);
        }
        break;

    case ST_EXIT_TURN: {
        int8_t edir = get_exit_dir(); /* -1=左切进放料区1(wz<0), +1=右切进放料区2(wz>0) */
        int32_t wz;
        uint8_t turn_dir_ok;
        uint8_t turn_exit_ok = 0U;
        uint8_t settle_ok;

        if ((uint32_t)(now - s_state_at) < TRACK_EXIT_BIAS_MS &&
            (g_line.is_crossbar || g_line.active_cnt >= 6U)) {
            /* 离杠初期纯正向温和定向引导：vx(300) > |wz|(220)，内轮始终正转防原地甩尾 */
            int32_t fl, fr, rl, rr;
            wz = (int32_t)edir * TRACK_EXIT_BIAS_WZ;
            Chassis_MecanumMix(TRACK_EXIT_BIAS_VX, wz, &fl, &fr, &rl, &rr);
            Chassis_Drive4(fl, fr, rl, rr);
        } else {
            wz = LineDrv_FollowStepEx(TRACK_EXIT_TURN_SPEED, 0U,
                                      (edir > 0) ? LINE_MODE_RIGHT_EDGE : LINE_MODE_LEFT_EDGE,
                                      edir);
        }

        /* 转向方向一致性约束：确保累计转向极性与 edir 同号，杜绝反向拐入另一工位后误判完成 */
        if (g_chassis.odo_valid) {
            turn_dir_ok = ((edir > 0 && s_phase_yaw_ticks > 0) ||
                           (edir < 0 && s_phase_yaw_ticks < 0)) ? 1U : 0U;
        } else {
            turn_dir_ok = ((edir > 0 && s_turn_wz_acc > 0) ||
                           (edir < 0 && s_turn_wz_acc < 0)) ? 1U : 0U;
        }

        if (!s_turn90_done) {
            if (update_turn90_check(wz) && turn_dir_ok) {
                s_turn90_done = 1U;
                s_turn90_at   = now;
                s_cnt_a       = 0U;
            }
        } else {
            if (g_line.is_single_line && iabs32((int32_t)g_line.error) <= 15) {
                if (s_cnt_a < 10U) s_cnt_a++;
            } else {
                s_cnt_a = 0U;
            }
            if (s_cnt_a >= 5U || (uint32_t)(now - s_turn90_at) >= 250U) {
                turn_exit_ok = 1U;
            }
        }

        settle_ok = (odo_cal_ok()
                     ? (s_phase_dist_ticks >= Chassis_MmToTicks(TRACK_ODO_EXIT_SETTLE_MM))
                     : ((uint32_t)(now - s_state_at) >= TRACK_EXIT_SETTLE_MS)) ? 1U : 0U;

        if (turn_exit_ok || (settle_ok && g_line.is_single_line && turn_dir_ok)) {
            LineDrv_ResetPid();
            enter_state(ST_TO_CP4, now);
        }
        break;
    }

    case ST_TO_CP4:
        if (g_line.is_single_line && s_cnt_b < 5U) s_cnt_b++;
        if (s_cnt_b >= 2U && (uint32_t)(now - s_state_at) >= 120U && (g_line.is_crossbar || s_sq_ms > 0U)) {
            if (service_crossbar_square()) {
                Chassis_Stop();
                enter_state(ST_BRAKE_CP4, now);
            }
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
        int32_t wz = LineDrv_FollowStep(s_turn90_done ? TRACK_APPROACH_SPEED : TRACK_TURN90_SPEED,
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
