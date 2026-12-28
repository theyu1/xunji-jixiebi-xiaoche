/**
  ******************************************************************************
  * @file    line_follow.c
  * @brief   STM32F407 麦轮循迹控制（USART6 电机驱动 + 三轮自标定里程计 + 8路全亮发车）
  *          Layer 1: line_sensor.c  — 等距对称权重、1~6路单线、真单边沿追踪
  *          Layer 2: 执行层          — 平滑分段 PD + 编码器稳速补偿 + 过零死区保护
  *          Layer 3: 里程计拓扑路由层 — 0xFF 起点框边线发车 + 毫米/真实转角状态机 + 每杠停 1s
  ******************************************************************************
  */

#include "line_follow.h"
#include "wheel_trim.h"
#include "yahboom_motor.h"
#include "track_uart.h"
#include "offline.h"
#include "wheel_feedback.h"

volatile uint8_t g_station_wait,g_launch_requalifying;
volatile uint32_t g_launch_requalify_ms;
volatile uint8_t g_cp2_align_active;
volatile int32_t g_cp2_align_mm;
static uint8_t station_release;
static int16_t s_cp2_align_cmd;
static int32_t s_cp2_align_ticks;
static uint8_t s_cp2_align_settling;
static uint32_t s_cp2_align_end_ms;

typedef enum
{
  EXIT_PEEL_ARC = 0,       /* CP3.5 停稳后闭环切锁线：右切或左切由 CP2->CP3 转向决定 */
  EXIT_PEEL_SETTLE         /* 已落入放料分支，贴边稳态完成 90° 弯后切居中寻放料横杠(CP4) */
} Exit_PeelStage_t;

typedef struct
{
  LineSensor_TrackMode_t track_mode;
  int32_t                base_speed;
  int32_t                target_mms;
  int32_t                slew_step;
  uint8_t                approach_align;  /* 1=进杠精密摆正模式(收紧死区±1+强回正，彻底消除停杠车身偏歪) */
  uint8_t                work_speed;
  uint8_t                override_drive;
  int32_t                override_left;
  int32_t                override_right;
  int32_t                override_slew;
  uint8_t                force_straight;
  uint8_t                allow_bar_hold;
  int8_t                 preferred_lost_dir;
} Track_Directive_t;

typedef struct
{
  Track_Status_t     status;
  uint8_t            enabled;

  /* 执行层状态 */
  int32_t            cmd[CHASSIS_MOTOR_COUNT];
  uint8_t            rev_dead_ticks[CHASSIS_MOTOR_COUNT];
  int16_t            last_err;
  int32_t            err_filt_x10;
  int32_t            prev_err_filt_x10;
  int32_t            pid_out;
  int8_t             last_dir;
  uint8_t            was_lost;
  uint32_t           lost_ms;

  /* 普通横杠直行保持 */
  uint8_t            bar_hold_active;
  uint32_t           bar_hold_start_ms;

  /* USART6 三路编码器自标定里程计（M1=FL, M2=RL, M4=RR，跳过故障 M3） */
  uint8_t            odo_inited;
  uint8_t            odo_valid;
  uint8_t            ref_calibrated;     /* 1=已在 CP2 实测 1261mm 完成脉冲标尺自标定 */
  uint8_t            enc_fresh;          /* 1=本 10ms 周期确实收到新 $MAll 帧（防空拍误判车停） */
  uint32_t           last_enc_rx_frames; /* 上次消费的 $MAll 帧序号 */
  uint32_t           last_enc_ms;        /* 上次新 $MAll 到达时刻，用于真实 dt_ms 测速 */
  int32_t            enc_prev[3];
  int8_t             enc_sign[3];
  int32_t            enc_cal_sum[3];
  int32_t            ref_ticks;          /* CP1->CP2 (1261mm) 脉冲标尺 */
  int32_t            total_dist_ticks;
  int32_t            cp_dist_ticks;
  int32_t            phase_dist_ticks;
  int32_t            phase_yaw_ticks;    /* 正=顺时针右转，负=逆时针左转 */
  int32_t            cp1_dist_mark;
  uint8_t            cp1_odo_valid;      /* 记录过 CP1 时里程计是否已就绪，防半段脉冲污染 CP2 标定 */
  int32_t            peel_yaw_ticks;
  int32_t            post_event_dist_ticks;
  int32_t            vel_ticks_200ms;
  int32_t            last_d_fwd;
  int32_t            last_d_yaw;
  int32_t            enc_abs_sum;        /* 新 $MAll 帧三轮脉冲绝对值和（极性未锁前也能可靠判是否堵转！） */
  int32_t            yaw_rate_filt;      /* 按真实 dt_ms 计算的物理轮差角速度 (mm/s, 正=右转) */
  uint8_t            vel_tick_cnt;
  int16_t            vel_trim;

  /* 重载破静摩擦堵转监测与阶梯助力（一动即撤，保护普通 18650 电池组） */
  uint32_t           stall_ms;
  int16_t            stall_boost;

  /* V4e：CP3.5 宽黑事件级过滤（排除三岔路交会处 7/8 灯误触发；取代原方案 B 逐拍状态机） */
  uint8_t            cp35_ev_active;     /* 1=正在一次宽黑/多簇事件中（7/8 灯或 >=2 簇） */
  uint8_t            cp35_ev_gate_ok;    /* 1=事件起点落在普通门或兜底门内（起点锁存，事件中途不翻转） */
  uint8_t            cp35_ev_normal;     /* 1=事件起点满足普通门(1850mm/5000ms)，否则为兜底门(2500mm/7200ms) */
  uint8_t            cp35_ev_fb_ok;      /* 1=事件起点满足兜底门且不在隔离窗内 → 非横杠时仍可兜底停车 */
  uint8_t            cp35_ev_blank_ok;   /* 1=事件起点不在三岔隔离窗内 */
  uint8_t            cp35_ev_lead_ok;    /* 1=事件起点前有 >=40ms 干净单线 */
  uint8_t            cp35_ev_multi;      /* 1=事件期间出现过多簇(>=2 簇) */
  uint8_t            cp35_ev_max_active; /* 事件期间最大亮灯数 */
  uint8_t            cp35_ev_ff_frames;  /* 事件期间 8/8 全亮(0xFF)帧计数 */
  uint8_t            cp35_ev_blank_odo;  /* 1=隔离窗位置以 mm 计，0=以 ms 计（防止里程计在线状态切换混单位） */
  int32_t            cp35_ev_start_pos;  /* 事件起点位置 (mm 或 ms) */
  uint32_t           cp35_ev_start_ms;
  uint8_t            cp35_cand;          /* 1=宽黑事件满足横杠几何，等待后沿连续单线确认 */
  uint8_t            cp35_cand_normal;   /* 1=候选走普通门(skip_arc=0)，0=兜底门(skip_arc=1) */
  uint8_t            cp35_exit_cnt;      /* 事件结束后沿连续单线帧计数 */
  uint8_t            cp35_blank;         /* 1=三岔/非横杠宽黑事件后的隔离窗尚未走完 */
  uint8_t            cp35_blank_odo;     /* 1=隔离窗位置以 mm 计，0=以 ms 计 */
  int32_t            cp35_blank_pos;     /* 隔离窗起点位置（非横杠宽黑事件结束处） */
  uint32_t           cp35_blank_ms;
  uint16_t           cp35_clean_ms;      /* 事件前连续干净单线累计时长 (ms，上限 1000) */
  uint8_t            cp35_confirm;       /* 1=本拍确认 CP3.5（由 cp35_guard_update 置位，route_step 消费） */
  uint8_t            cp35_confirm_skip;  /* 确认时：0=普通触发(走切锁线弧段)，1=兜底触发(跳过弧段) */
  uint16_t           cp35_junction_cnt;  /* 诊断：被剔除的三岔/非横杠宽黑事件累计次数 */
  uint16_t           cp35_bar_cnt;       /* 诊断：识别为横杠的宽黑事件累计次数 */

  /* 路由层状态机 */
  Track_RoutePhase_t phase;
  uint32_t           phase_start_ms;
  uint32_t           last_cp_ms;
  uint8_t            cp_count;
  uint8_t            cp_confirm_cnt;
  uint8_t            arm_allblack_cnt;
  uint8_t            leave_single_cnt;
  int32_t            turn_accum_wz;
  uint8_t            rturn_done;
  uint32_t           rturn_done_ms;
  uint8_t            park_lturn_done;    /* 1=放料区 2 后已完成 90° 左弯进入停车位 2 直道 */
  uint32_t           park_lturn_ms;
  uint8_t            ymerge_passed;      /* 1=已显式吸收 CP2 后的 Y 型汇合口(663mm)，绝不在汇合口停车 */
  uint32_t           ymerge_ms;
  uint32_t           single_line_ms;
  uint8_t            cp3_armed;

  /* 检查点主动点刹 + 原地停稳（普通横杠 1.0 s，中央铝架光电开关模拟 2.0 s） */
  uint8_t            cp_pause_active;
  uint8_t            cp_brake_done;
  uint32_t           cp_pause_start_ms;
  uint32_t           cp_pause_duration_ms;
  Track_RoutePhase_t cp_pause_next_phase;
  uint8_t            depart_straight;
  uint32_t           depart_start_ms;

  /* 中间直道 VL53L0X 实时避障停等（仅 CP3 后~CP4 前有效） + 末岔口右切 + 终点停车位永久停锁 */
  uint8_t            gate_obstacle_flag;
  uint8_t            gate_hold_active;   /* 1=正在因 VL53L0X 测距小于设定值而停等 */
  uint8_t            gate_brake_done;
  uint32_t           gate_hold_start_ms;
  uint32_t           center_drive_ms;    /* 中间直道纯行进计时（避障停等时不累加） */
  Exit_PeelStage_t   exit_peel_stage;
  uint32_t           exit_peel_start_ms;
  uint8_t            dropoff_done;
  uint8_t            park_stop_pending;  /* 1=正在终点停车位 2 横杠执行主动点刹，刹停后进入 FINISHED 锁死 */
  uint8_t            cp35_passed;        /* 1=已到达 CP3.5（红框4/出口节点）并完成停车 */
  uint8_t            cp35_skip_arc;      /* 1=CP3.5 由兜底识别到达，停稳恢复后直接进贴边稳态（跳过切锁线弧段） */
  int8_t             exit_dir;           /* CP2->CP3 实际转向（=CP3.5->CP4 切锁线方向）：+1=右切, -1=左切, 0=未定 */
} Track_Ctx_t;

static Track_Ctx_t s_ctx;

/* Watch 1 展开 g_track_v3。enc_total 按驱动板 M1/M2/M3/M4 顺序，非转速。 */
typedef struct {
  uint8_t fault, fault_mask, mask, cp, link_ok, enc_online;
  uint8_t cp35_passed;
  int8_t  exit_dir;
  uint8_t cp35_blank;            /* 1=三岔隔离窗内（此时新的宽黑事件不认横杠） */
  uint16_t cp35_junction_cnt;    /* 已被剔除的三岔/宽黑事件次数 */
  uint16_t cp35_bar_cnt;         /* 已识别为红框 4 横杠的次数 */
  uint32_t bias_ms, peak_bias_ms;
  int32_t enc_total[4];
} TrackDiagV3_t;
volatile TrackDiagV3_t g_track_v3;
static int8_t s_bias_side;
static uint32_t s_bias_since;

static void cp1_bias_reset(void)
{
  s_bias_side = 0;
  g_track_v3.bias_ms = 0U;
}

/* 只在 CP1 前监视连续、同方向的单线偏离。全亮仍由工作点投票处理。 */
static uint8_t cp1_bias_timeout(const LineSensor_State_t *ls, uint32_t now)
{
  int8_t side;
  if (!ls->is_single_line ||
      (ls->error > -TRACK_CP1_BIAS_ERR && ls->error < TRACK_CP1_BIAS_ERR))
  {
    cp1_bias_reset();
    return 0U;
  }
  side = (ls->error < 0) ? -1 : 1;
  if (s_bias_side != side)
  {
    s_bias_side = side;
    s_bias_since = now;
  }
  g_track_v3.bias_ms = now - s_bias_since;
  if (g_track_v3.bias_ms > g_track_v3.peak_bias_ms)
    g_track_v3.peak_bias_ms = g_track_v3.bias_ms;
  return (g_track_v3.bias_ms >= TRACK_CP1_BIAS_LIMIT_MS) ? 1U : 0U;
}

/* Keil Watch: 保留最近一站离站结果，即使锁停也能区分故障位置。 */
typedef struct {
  uint8_t cp, stage, singles, moved;
  uint32_t elapsed_ms, seq, tx_start, tx_count;
  int16_t peak_cmd;
  uint8_t mask;
} DepartDiag_t;
static volatile DepartDiag_t g_depart;

/* ============================ 辅助数学函数 ============================ */
static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
  if (v > hi)
  {
    return hi;
  }
  if (v < lo)
  {
    return lo;
  }
  return v;
}

static int32_t abs_i32(int32_t v)
{
  return (v >= 0) ? v : -v;
}

static Track_Motion_t motion_from_wz(int32_t wz)
{
  if (wz > 0)
  {
    return TRACK_MOTION_RIGHT;
  }
  if (wz < 0)
  {
    return TRACK_MOTION_LEFT;
  }
  return TRACK_MOTION_STRAIGHT;
}

static int32_t odo_mm_to_ticks(int32_t mm)
{
  return (s_ctx.ref_ticks * mm) / (int32_t)TRACK_ODO_REF_MM;
}

static int32_t odo_ticks_to_mm(int32_t ticks)
{
  if (s_ctx.ref_ticks <= 0)
  {
    return 0;
  }
  return (ticks * (int32_t)TRACK_ODO_REF_MM) / s_ctx.ref_ticks;
}

/* ============================ 三轮自标定里程计与稳速 ============================ */
static void odo_reset_all(void)
{
  const YahboomMotor_Stats_t *mstats = YahboomMotor_GetStats();
  uint32_t now = HAL_GetTick();
  uint32_t i;
  int32_t m1 = 0;
  int32_t m2 = 0;
  int32_t m4 = 0;

  s_ctx.odo_inited            = 0U;
  s_ctx.odo_valid             = 0U;
  s_ctx.ref_calibrated        = 0U;
  s_ctx.enc_fresh             = 0U;
  s_ctx.last_enc_rx_frames    = mstats->rx_frames;
  s_ctx.last_enc_ms           = now;
  s_ctx.ref_ticks             = TRACK_ODO_DEFAULT_REF_TICKS;
  s_ctx.total_dist_ticks      = 0;
  s_ctx.cp_dist_ticks         = 0;
  s_ctx.phase_dist_ticks      = 0;
  s_ctx.phase_yaw_ticks       = 0;
  s_ctx.cp1_dist_mark         = 0;
  s_ctx.cp1_odo_valid         = 0U;
  s_ctx.peel_yaw_ticks        = 0;
  s_ctx.post_event_dist_ticks = 0;
  s_ctx.vel_ticks_200ms       = 0;
  s_ctx.last_d_fwd            = 0;
  s_ctx.last_d_yaw            = 0;
  s_ctx.enc_abs_sum           = 0;
  s_ctx.yaw_rate_filt         = 0;
  s_ctx.vel_tick_cnt          = 0U;
  s_ctx.vel_trim              = 0;
  s_ctx.stall_ms              = 0U;
  s_ctx.stall_boost           = 0;

  for (i = 0U; i < 3U; i++)
  {
    s_ctx.enc_prev[i]    = 0;
    s_ctx.enc_sign[i]    = 0;
    s_ctx.enc_cal_sum[i] = 0;
  }

  if (YahboomMotor_ReadTotalEncoders3(&m1, &m2, &m4) == HAL_OK)
  {
    s_ctx.enc_prev[0] = m1;
    s_ctx.enc_prev[1] = m2;
    s_ctx.enc_prev[2] = m4;
    s_ctx.odo_inited  = 1U;
  }

  s_ctx.status.odo_valid = 0U;
  s_ctx.status.dist_mm   = 0;
  s_ctx.status.ref_ticks = s_ctx.ref_ticks;
  s_ctx.status.vel_trim  = 0;
}

static void odo_zero_origin(void)
{
  /* 在脱离起点框边线瞬间清零原点里程与航向，保留已锁定的编码器极性 */
  s_ctx.total_dist_ticks      = 0;
  s_ctx.cp_dist_ticks         = 0;
  s_ctx.phase_dist_ticks      = 0;
  s_ctx.phase_yaw_ticks       = 0;
  s_ctx.cp1_dist_mark         = 0;
  s_ctx.cp1_odo_valid         = 0U;
  s_ctx.peel_yaw_ticks        = 0;
  s_ctx.post_event_dist_ticks = 0;
  s_ctx.status.dist_mm        = 0;
}

static void odo_update(void)
{
  const YahboomMotor_Stats_t *mstats = YahboomMotor_GetStats();
  uint32_t now = HAL_GetTick();
  int32_t cur[3];
  int32_t raw_d[3];
  int32_t cmd_w[3];
  int32_t d_signed[3];
  int32_t d_left  = 0;
  int32_t d_right = 0;
  int32_t d_fwd   = 0;
  int32_t d_yaw   = 0;
  int32_t dt_ms;
  uint8_t left_cnt = 0U;
  uint8_t right_ok = 0U;
  uint32_t i;

  s_ctx.enc_fresh = 0U;

  if (YahboomMotor_ReadTotalEncoders3(&cur[0], &cur[1], &cur[2]) != HAL_OK)
  {
    s_ctx.odo_valid        = 0U;
    s_ctx.last_d_fwd       = 0;
    s_ctx.last_d_yaw       = 0;
    s_ctx.enc_abs_sum      = 0;
    s_ctx.yaw_rate_filt    = 0;
    s_ctx.stall_ms         = 0U;
    s_ctx.stall_boost      = 0;
    s_ctx.status.odo_valid = 0U;
    return;
  }

  if (s_ctx.odo_inited == 0U)
  {
    s_ctx.enc_prev[0]        = cur[0];
    s_ctx.enc_prev[1]        = cur[1];
    s_ctx.enc_prev[2]        = cur[2];
    s_ctx.last_enc_rx_frames = mstats->rx_frames;
    s_ctx.last_enc_ms        = now;
    s_ctx.odo_inited         = 1U;
    return;
  }

  /* 驱动板 $MAll 上报周期常为 20~40 ms，高于主控 10 ms 节拍：
   * 无新帧的空拍严禁把 last_d_fwd/yaw_rate_filt 误清零（否则会瞬间误切断主动刹车或把角速度算错 4 倍！） */
  if (mstats->rx_frames == s_ctx.last_enc_rx_frames)
  {
    if ((uint32_t)(now - s_ctx.last_enc_ms) >= 120U)
    {
      s_ctx.last_d_fwd    = 0;
      s_ctx.last_d_yaw    = 0;
      s_ctx.enc_abs_sum   = 0;
      s_ctx.yaw_rate_filt = 0;
    }
    return;
  }

  dt_ms                    = clamp_i32((int32_t)(now - s_ctx.last_enc_ms), 10, 200);
  s_ctx.last_enc_rx_frames = mstats->rx_frames;
  s_ctx.last_enc_ms        = now;
  s_ctx.enc_fresh          = 1U;

  cmd_w[0] = s_ctx.cmd[CHASSIS_FL];   /* M1 */
  cmd_w[1] = s_ctx.cmd[CHASSIS_RL];   /* M2 */
  cmd_w[2] = s_ctx.cmd[CHASSIS_RR];   /* M4 */

  for (i = 0U; i < 3U; i++)
  {
    raw_d[i]          = cur[i] - s_ctx.enc_prev[i];
    s_ctx.enc_prev[i] = cur[i];
    d_signed[i]       = 0;

    if (abs_i32(raw_d[i]) > TRACK_ODO_GLITCH_LIMIT)
    {
      raw_d[i] = 0;
    }

    /* 脱离起点框直行最初 ~10 mm 自动锁定每路编码器正转极性 */
    if (s_ctx.enc_sign[i] == 0)
    {
      if (cmd_w[i] > 200)
      {
        s_ctx.enc_cal_sum[i] += raw_d[i];
        if (s_ctx.enc_cal_sum[i] >= TRACK_ODO_CAL_SIGN_TICKS)
        {
          s_ctx.enc_sign[i] = 1;
        }
        else if (s_ctx.enc_cal_sum[i] <= -TRACK_ODO_CAL_SIGN_TICKS)
        {
          s_ctx.enc_sign[i] = -1;
        }
      }
    }

    if (s_ctx.enc_sign[i] != 0)
    {
      d_signed[i] = raw_d[i] * (int32_t)s_ctx.enc_sign[i];
    }
    else if (cmd_w[i] > 200)
    {
      d_signed[i] = abs_i32(raw_d[i]);
    }
  }

  if (s_ctx.enc_sign[0] != 0)
  {
    d_left += d_signed[0];
    left_cnt++;
  }
  if (s_ctx.enc_sign[1] != 0)
  {
    d_left += d_signed[1];
    left_cnt++;
  }
  if (left_cnt == 2U)
  {
    d_left /= 2;
  }

  if (s_ctx.enc_sign[2] != 0)
  {
    d_right  = d_signed[2];
    right_ok = 1U;
  }

  if ((left_cnt > 0U) && (right_ok != 0U))
  {
    s_ctx.odo_valid = 1U;
    d_fwd           = (d_left + d_right) / 2;
    d_yaw           = d_left - d_right;   /* 左快右慢 -> 正值(右转) */
  }
  else
  {
    s_ctx.odo_valid = 0U;
    d_fwd           = (d_signed[0] + d_signed[1] + d_signed[2]) / 3;
    d_yaw           = 0;
  }

  if (d_fwd > 0)
  {
    s_ctx.total_dist_ticks      += d_fwd;
    s_ctx.cp_dist_ticks         += d_fwd;
    s_ctx.phase_dist_ticks      += d_fwd;
    s_ctx.post_event_dist_ticks += d_fwd;
    s_ctx.vel_ticks_200ms       += d_fwd;
  }

  s_ctx.last_d_fwd       = d_fwd;
  s_ctx.last_d_yaw       = d_yaw;
  s_ctx.enc_abs_sum      = abs_i32(raw_d[0]) + abs_i32(raw_d[1]) + abs_i32(raw_d[2]);
  s_ctx.phase_yaw_ticks += d_yaw;

  if ((s_ctx.odo_valid != 0U) && (s_ctx.ref_ticks > 0))
  {
    /* 按真实帧间隔 dt_ms 计算物理轮差角速度 (mm/s)，彻底消除帧频混叠误差 */
    int32_t yaw_mms = (odo_ticks_to_mm(d_yaw * 10) * 100) / dt_ms;
    s_ctx.yaw_rate_filt = (yaw_mms + s_ctx.yaw_rate_filt) / 2;
  }
  else
  {
    s_ctx.yaw_rate_filt = 0;
  }

  if ((s_ctx.phase == TRACK_ROUTE_EXIT_TURN_RIGHT) &&
      (s_ctx.exit_peel_stage == EXIT_PEEL_ARC))
  {
    s_ctx.peel_yaw_ticks += d_yaw;
  }

  s_ctx.status.odo_valid = s_ctx.odo_valid;
  s_ctx.status.dist_mm   = odo_ticks_to_mm(s_ctx.total_dist_ticks);
  s_ctx.status.ref_ticks = s_ctx.ref_ticks;
}

static void odo_update_vel_trim(int32_t target_mms, int32_t eff_err)
{
  s_ctx.vel_tick_cnt++;
  if (s_ctx.vel_tick_cnt < 20U)
  {
    return;
  }
  s_ctx.vel_tick_cnt = 0U;

  /* 200 ms 窗口整除 20/40 ms 上报周期，且仅在 CP2 自标定后、纯直道稳态巡航时微调稳速 */
  if ((s_ctx.odo_valid != 0U) &&
      (s_ctx.ref_calibrated != 0U) &&
      (abs_i32(eff_err) <= 6) &&
      (abs_i32(s_ctx.pid_out) <= 80) &&
      (s_ctx.vel_ticks_200ms > 0) &&
      (target_mms > 0))
  {
    int32_t v_meas_mms = odo_ticks_to_mm(s_ctx.vel_ticks_200ms * 5);
    int32_t v_err      = target_mms - v_meas_mms;
    int32_t step       = clamp_i32(v_err / 16, -12, 12);

    s_ctx.vel_trim = (int16_t)clamp_i32((int32_t)s_ctx.vel_trim + step,
                                        (int32_t)TRACK_VEL_TRIM_MIN,
                                        (int32_t)TRACK_VEL_TRIM_MAX);
  }

  s_ctx.vel_ticks_200ms = 0;
  s_ctx.status.vel_trim = s_ctx.vel_trim;
}

/* ============================ Layer 2: 电机输出与平滑分段 PD ============================ */
static void pid_reset(void)
{
  s_ctx.last_err          = 0;
  s_ctx.err_filt_x10      = 0;
  s_ctx.prev_err_filt_x10 = 0;
  s_ctx.pid_out           = 0;
  s_ctx.yaw_rate_filt     = 0;
}

static int32_t slew_step(int32_t cur, int32_t tgt, int32_t accel_step, int32_t decel_step)
{
  int32_t diff = tgt - cur;
  int32_t step = accel_step;

  /* 非对称斜坡：向 0 收油减速用快斜坡(2x)，减小电流且把入弯内侧轮减速滞后砍半；
   * 远离 0 加速仍用温和斜坡，保护 H 桥起步与反向电流。 */
  if (((cur > 0) && (tgt < cur)) || ((cur < 0) && (tgt > cur)))
  {
    step = decel_step;
  }

  if (((cur > 0) && (tgt < 0) && (cur <= step)) ||
      ((cur < 0) && (tgt > 0) && (-cur <= step)))
  {
    return 0;
  }
  if (diff > step)
  {
    return cur + step;
  }
  if (diff < -step)
  {
    return cur - step;
  }
  return tgt;
}

static int32_t stall_apply_wheel(int32_t cmd_v, int32_t boost)
{
  if ((boost <= 0) || (abs_i32(cmd_v) < 60))
  {
    return cmd_v;
  }
  if (cmd_v > 0)
  {
    return clamp_i32(cmd_v + boost, 0, (int32_t)TRACK_OUTER_MAX_SPEED);
  }
  return clamp_i32(cmd_v - boost, -(int32_t)TRACK_STALL_INNER_LIM, 0);
}

static void stall_assist_update(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
  int32_t max_cmd = abs_i32(fl);

  if (abs_i32(fr) > max_cmd) { max_cmd = abs_i32(fr); }
  if (abs_i32(rl) > max_cmd) { max_cmd = abs_i32(rl); }
  if (abs_i32(rr) > max_cmd) { max_cmd = abs_i32(rr); }

  if ((YahboomMotor_IsEncoderOnline() == 0U) || (max_cmd < (int32_t)TRACK_STALL_CMD_MIN))
  {
    s_ctx.stall_ms    = 0U;
    s_ctx.stall_boost = 0;
    return;
  }

  /* 仅依据真实编码器反馈判断车轮是否转动：一旦转起来立刻撤回助力，避免直道冲车与电池过载 */
  if (s_ctx.enc_fresh != 0U)
  {
    if (s_ctx.enc_abs_sum >= (int32_t)TRACK_STALL_MOVE_THRESH)
    {
      s_ctx.stall_ms    = 0U;
      s_ctx.stall_boost = 0;
      return;
    }
  }

  if (s_ctx.enc_abs_sum <= (int32_t)TRACK_STALL_TICKS_THRESH)
  {
    if (s_ctx.stall_ms < 60000U)
    {
      s_ctx.stall_ms += TRACK_LOOP_MS;
    }

    if (s_ctx.stall_ms >= TRACK_STALL_RELIEF_MS)
    {
      /* 连续物理卡死超 1.5 s：温和泄压至半助力，保护电机与普通 18650 保护板 */
      s_ctx.stall_boost = (int16_t)(TRACK_STALL_BOOST_MAX / 2);
    }
    else if (s_ctx.stall_ms >= TRACK_STALL_DETECT_MS)
    {
      uint32_t over_ms = (uint32_t)(s_ctx.stall_ms - TRACK_STALL_DETECT_MS);
      int32_t steps    = (int32_t)(over_ms / TRACK_STALL_STEP_MS) + 1;
      s_ctx.stall_boost = (int16_t)clamp_i32(steps * (int32_t)TRACK_STALL_BOOST_STEP,
                                             0, (int32_t)TRACK_STALL_BOOST_MAX);
    }
  }
}

static void motor_drive4_ex(int32_t fl, int32_t fr, int32_t rl, int32_t rr, int32_t max_step)
{
  const int32_t lim        = (int32_t)CHASSIS_DUTY_MAX;
  const int32_t decel_step = max_step * (int32_t)TRACK_DECEL_SLEW_MULT;
  int32_t target[CHASSIS_MOTOR_COUNT];
  uint32_t i;

  stall_assist_update(fl, fr, rl, rr);
  if (s_ctx.stall_boost > 0)
  {
    fl = stall_apply_wheel(fl, (int32_t)s_ctx.stall_boost);
    fr = stall_apply_wheel(fr, (int32_t)s_ctx.stall_boost);
    rl = stall_apply_wheel(rl, (int32_t)s_ctx.stall_boost);
    rr = stall_apply_wheel(rr, (int32_t)s_ctx.stall_boost);
  }

  target[CHASSIS_FL] = clamp_i32(fl, -lim, lim);
  target[CHASSIS_FR] = clamp_i32(fr, -lim, lim);
  target[CHASSIS_RL] = clamp_i32(rl, -lim, lim);
  target[CHASSIS_RR] = clamp_i32(rr, -lim, lim);

  for (i = 0U; i < (uint32_t)CHASSIS_MOTOR_COUNT; i++)
  {
    int32_t cur = s_ctx.cmd[i];
    int32_t tgt = target[i];

    if (s_ctx.rev_dead_ticks[i] > 0U)
    {
      s_ctx.rev_dead_ticks[i]--;
      s_ctx.cmd[i] = 0;
      continue;
    }

    s_ctx.cmd[i] = slew_step(cur, tgt, max_step, decel_step);

    if ((s_ctx.cmd[i] == 0) &&
        (((cur > 0) && (tgt < 0)) || ((cur < 0) && (tgt > 0))))
    {
      s_ctx.rev_dead_ticks[i] = (uint8_t)TRACK_REV_DEADTIME_TICKS;
    }
  }

  /* V4 右前轮慢速补偿：只对下发通道 M3(FR) 做“偏置+比例”映射（在 slew 之后叠加），
   * 四轮逻辑指令/斜坡/过零死区保持原样，因此离站、直道、压杠、岔口保直、倒车均自动生效。 */
  {
    int32_t out_fr = WheelTrim_ApplyFR(s_ctx.cmd[CHASSIS_FR]);

    (void)YahboomMotor_SetPwm4(s_ctx.cmd[CHASSIS_FL],
                               out_fr,
                               s_ctx.cmd[CHASSIS_RL],
                               s_ctx.cmd[CHASSIS_RR]);

    s_ctx.status.left_speed  = (int16_t)((s_ctx.cmd[CHASSIS_FL] + s_ctx.cmd[CHASSIS_RL]) / 2);
    s_ctx.status.right_speed = (int16_t)((out_fr + s_ctx.cmd[CHASSIS_RR]) / 2);
  }
}

static void motor_drive4(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
  motor_drive4_ex(fl, fr, rl, rr, (int32_t)TRACK_SPEED_SLEW);
}

static void motor_stop_all(void)
{
  uint32_t i;

  (void)YahboomMotor_StopAll();
  for (i = 0U; i < (uint32_t)CHASSIS_MOTOR_COUNT; i++)
  {
    s_ctx.cmd[i]            = 0;
    s_ctx.rev_dead_ticks[i] = 0U;
  }
  s_ctx.bar_hold_active    = 0U;
  s_ctx.was_lost           = 0U;
  s_ctx.last_dir           = 0;
  s_ctx.vel_ticks_200ms    = 0;
  s_ctx.vel_tick_cnt       = 0U;
  s_ctx.stall_ms           = 0U;
  s_ctx.stall_boost        = 0;
  pid_reset();

  s_ctx.status.left_speed  = 0;
  s_ctx.status.right_speed = 0;
  s_ctx.status.turn        = 0;
  s_ctx.status.motion      = TRACK_MOTION_STOP;
  s_ctx.status.hold_active = 0U;
}

void Track_MecanumMix(int32_t vx, int32_t vy, int32_t wz,
                      int32_t *fl, int32_t *fr,
                      int32_t *rl, int32_t *rr)
{
  *fl = clamp_i32(vx + vy + wz, (int32_t)TRACK_INNER_MIN_SPEED, (int32_t)TRACK_OUTER_MAX_SPEED);
  *fr = clamp_i32(vx - vy - wz, (int32_t)TRACK_INNER_MIN_SPEED, (int32_t)TRACK_OUTER_MAX_SPEED);
  *rl = clamp_i32(vx - vy + wz, (int32_t)TRACK_INNER_MIN_SPEED, (int32_t)TRACK_OUTER_MAX_SPEED);
  *rr = clamp_i32(vx + vy - wz, (int32_t)TRACK_INNER_MIN_SPEED, (int32_t)TRACK_OUTER_MAX_SPEED);
}

static int32_t pid_step(int32_t error, uint8_t approach_align)
{
  int32_t dz        = (approach_align != 0U) ? (int32_t)TRACK_APPROACH_DEADZONE : (int32_t)TRACK_ERROR_DEADZONE;
  int32_t kp_small  = (approach_align != 0U) ? (int32_t)TRACK_APPROACH_KP_SMALL : (int32_t)TRACK_PID_KP_SMALL;
  int32_t abs_err   = abs_i32(error);
  uint8_t in_straight = (abs_err <= (int32_t)TRACK_PID_SOFT_THRESH) ? 1U : 0U;
  int32_t err_filt_n  = (in_straight != 0U) ? (int32_t)TRACK_PID_ERR_FILT_STRAIGHT : (int32_t)TRACK_PID_ERR_FILT_NUM;
  int32_t out_filt_n  = (in_straight != 0U) ? (int32_t)TRACK_PID_OUT_FILT_STRAIGHT : (int32_t)TRACK_PID_OUT_FILT_NUM;
  int32_t kd_use      = (in_straight != 0U) ? (int32_t)TRACK_PID_KD_STRAIGHT : (int32_t)TRACK_PID_KD;
  int32_t eff_err   = 0;
  int32_t abs_eff;
  int32_t soft_span = (int32_t)TRACK_PID_SOFT_THRESH - dz;
  int32_t p_term;
  int32_t d_term;
  int32_t yaw_damp = 0;
  int32_t out;

  if (abs_err > dz)
  {
    eff_err = (error > 0) ? (error - dz) : (error + dz);
  }

  abs_eff = abs_i32(eff_err);
  if (abs_eff <= soft_span)
  {
    p_term = kp_small * eff_err;
  }
  else
  {
    int32_t mag = kp_small * soft_span +
                  (int32_t)TRACK_PID_KP * (abs_eff - soft_span);
    p_term = (eff_err > 0) ? mag : -mag;
  }

  s_ctx.err_filt_x10 = (eff_err * 10 * err_filt_n +
                        s_ctx.err_filt_x10 * ((int32_t)TRACK_PID_ERR_FILT_DEN - err_filt_n)) /
                       (int32_t)TRACK_PID_ERR_FILT_DEN;
  d_term = (kd_use * (s_ctx.err_filt_x10 - s_ctx.prev_err_filt_x10)) / 10;
  s_ctx.prev_err_filt_x10 = s_ctx.err_filt_x10;

  if (s_ctx.odo_valid != 0U)
  {
    /* 大惯量物理航向阻尼（类似电子陀螺阻尼）：
     * 1) 在直道/中偏区(|eff_err|<=18)全程生效，彻底压死 2x 重载车身的左右摆动；
     * 2) 大偏差区仅当车身正在回摆过冲(eff_err 与 yaw_rate_filt 异号)时介入刹摆，绝不阻碍入急弯！ */
    uint8_t returning = (((eff_err > 0) && (s_ctx.yaw_rate_filt < 0)) ||
                         ((eff_err < 0) && (s_ctx.yaw_rate_filt > 0))) ? 1U : 0U;
    if ((abs_eff <= 18) || (returning != 0U))
    {
      yaw_damp = clamp_i32((s_ctx.yaw_rate_filt * (int32_t)TRACK_YAW_DAMP_GAIN) / 100,
                           -(int32_t)TRACK_YAW_DAMP_MAX,
                           (int32_t)TRACK_YAW_DAMP_MAX);
    }
  }

  out = p_term + d_term - yaw_damp;
  s_ctx.pid_out = (out * out_filt_n +
                   s_ctx.pid_out * ((int32_t)TRACK_PID_OUT_FILT_DEN - out_filt_n)) /
                  (int32_t)TRACK_PID_OUT_FILT_DEN;

  return clamp_i32(s_ctx.pid_out, -(int32_t)TRACK_TURN_MAX, (int32_t)TRACK_TURN_MAX);
}

/* ============================ Layer 3: 里程计 + 拓扑路由状态机 ============================ */

/* V4e：CP3.5（红框 4）宽黑事件级鉴别 + 三岔路交会处 8 灯误触发过滤。
 *
 * 旧实现的三处漏洞：
 *   1) bar_arm/fallback 位置门在“确认时刻”（压杠后沿）判定：三岔路 8 灯事件若起点在门外、尾部越过门，
 *      确认时门已成立，于是被当成 CP3.5 停车；
 *   2) 兜底分支 fallback && (cluster_count>=2 || active_count>=7) 见到第一帧 8 灯/双簇就立刻停车，
 *      没有任何横杠几何或前后沿单线确认，三岔路交会处 8 灯必然误触发；
 *   3) 非横杠宽黑事件结束后没有隔离窗，紧随其后的 8 灯碎片会被再次当成横杠。
 *
 * 新实现按“宽黑事件”整体判定（事件 = 首次出现 7/8 灯或 >=2 簇 ~ 重新回到 1~6 路单簇单线）：
 *   - 位置门（普通 1850mm / 兜底 2500mm；编码器离线用 5000/7200ms，均含起点回溯容差）在事件“起点”锁存，
 *     起点早于位置门或仍在三岔隔离窗内的事件，即使尾部越过位置门也一律不认横杠；
 *   - 事件期间跟踪 多簇 / 最大亮灯数 / 8/8 全亮帧数；事件结束须为单线，纵向长度 [20,115]mm（离线 50~750ms）；
 *   - 不满足即判“三岔/非横杠宽黑事件”：不触发，并从结束位置起建立隔离窗
 *     （TRACK_CP35_JUNCTION_BLANK_MM 80mm / 250ms），隔离窗内出现的新宽黑事件仍按非横杠处理；
 *   - 兜底门起点的事件若是非横杠宽黑，则在事件结束时按兜底路径停车（skip_arc=1），
 *     保留“红框 4 漏检后不至于一直直行”的兜底能力，但不再在事件中途见到 8 灯就停。 */
#if TRACK_ENABLE_POST_CP2
static uint8_t cp35_odo_ok(void)
{
  return ((s_ctx.odo_valid != 0U) && (s_ctx.ref_ticks > 0)) ? 1U : 0U;
}

/* CP3.5 位置量：编码器在线即用里程（未自标定也按默认 1261mm 标尺折算），完全离线才退回实际行进计时 */
static int32_t cp35_pos(void)
{
  return (cp35_odo_ok() != 0U) ? odo_ticks_to_mm(s_ctx.phase_dist_ticks)
                               : (int32_t)s_ctx.center_drive_ms;
}

static void cp35_guard_reset(void)
{
  s_ctx.cp35_ev_active     = 0U;
  s_ctx.cp35_ev_gate_ok    = 0U;
  s_ctx.cp35_ev_normal     = 0U;
  s_ctx.cp35_ev_fb_ok      = 0U;
  s_ctx.cp35_ev_blank_ok   = 0U;
  s_ctx.cp35_ev_lead_ok    = 0U;
  s_ctx.cp35_ev_multi      = 0U;
  s_ctx.cp35_ev_max_active = 0U;
  s_ctx.cp35_ev_ff_frames  = 0U;
  s_ctx.cp35_ev_start_pos  = 0;
  s_ctx.cp35_ev_start_ms   = 0U;
  s_ctx.cp35_cand          = 0U;
  s_ctx.cp35_cand_normal   = 0U;
  s_ctx.cp35_exit_cnt      = 0U;
  s_ctx.cp35_blank         = 0U;
  s_ctx.cp35_blank_odo     = 0U;
  s_ctx.cp35_blank_pos     = 0;
  s_ctx.cp35_blank_ms      = 0U;
  s_ctx.cp35_clean_ms      = 0U;
  s_ctx.cp35_confirm       = 0U;
  s_ctx.cp35_confirm_skip  = 0U;
}

static void cp35_guard_update(const LineSensor_State_t *ls, uint32_t now, int32_t pos)
{
  uint8_t  use_odo = cp35_odo_ok();
  uint8_t  wide    = ((ls->cluster_count >= 2U) || (ls->active_count >= 7U) || (ls->all_black != 0U)) ? 1U : 0U;
  uint8_t  single  = ((wide == 0U) && (ls->is_single_line != 0U)) ? 1U : 0U;
  uint16_t lead_ms = s_ctx.cp35_clean_ms;

  s_ctx.cp35_confirm = 0U;

  /* 里程计在线状态若切换，隔离窗旧基准单位失效，直接解除 */
  if ((s_ctx.cp35_blank != 0U) && (s_ctx.cp35_blank_odo != use_odo))
  {
    s_ctx.cp35_blank = 0U;
  }

  if (wide != 0U)
  {
    s_ctx.cp35_clean_ms = 0U;
    s_ctx.cp35_cand     = 0U;
    s_ctx.cp35_exit_cnt = 0U;
    if (s_ctx.cp35_ev_active == 0U)
    {
      uint8_t gate_normal;
      uint8_t gate_fb;
      uint8_t blank_ok;

      if (use_odo != 0U)
      {
        gate_normal = (pos >= (int32_t)(TRACK_ODO_EXIT_BAR_MIN_MM - TRACK_CP35_GATE_BACK_MM)) ? 1U : 0U;
        gate_fb     = (pos >= (int32_t)(TRACK_ODO_EXIT_FALLBACK_MM - TRACK_CP35_GATE_BACK_MM)) ? 1U : 0U;
        blank_ok    = ((s_ctx.cp35_blank == 0U) ||
                       ((pos - s_ctx.cp35_blank_pos) >= (int32_t)TRACK_CP35_JUNCTION_BLANK_MM)) ? 1U : 0U;
      }
      else
      {
        gate_normal = (pos >= ((int32_t)TRACK_EXIT_BAR_MIN_MS - (int32_t)TRACK_CP35_GATE_BACK_MS)) ? 1U : 0U;
        gate_fb     = (pos >= ((int32_t)TRACK_EXIT_FALLBACK_MS - (int32_t)TRACK_CP35_GATE_BACK_MS)) ? 1U : 0U;
        blank_ok    = ((s_ctx.cp35_blank == 0U) ||
                       ((pos - s_ctx.cp35_blank_pos) >= (int32_t)TRACK_CP35_JUNCTION_BLANK_MS)) ? 1U : 0U;
      }

      s_ctx.cp35_ev_active     = 1U;
      s_ctx.cp35_ev_start_pos  = pos;
      s_ctx.cp35_ev_start_ms   = now;
      s_ctx.cp35_ev_gate_ok    = ((gate_normal != 0U) || (gate_fb != 0U)) ? 1U : 0U;
      s_ctx.cp35_ev_normal     = gate_normal;
      s_ctx.cp35_ev_fb_ok      = ((gate_fb != 0U) && (blank_ok != 0U)) ? 1U : 0U;
      s_ctx.cp35_ev_blank_ok   = blank_ok;
      s_ctx.cp35_ev_lead_ok    = (lead_ms >= TRACK_BAR_PRE_CLEAN_MS) ? 1U : 0U;
      s_ctx.cp35_ev_multi      = (ls->cluster_count >= 2U) ? 1U : 0U;
      s_ctx.cp35_ev_max_active = ls->active_count;
      s_ctx.cp35_ev_ff_frames  = (ls->all_black != 0U) ? 1U : 0U;
    }
    else
    {
      if (ls->cluster_count >= 2U)
      {
        s_ctx.cp35_ev_multi = 1U;
      }
      if (ls->active_count > s_ctx.cp35_ev_max_active)
      {
        s_ctx.cp35_ev_max_active = ls->active_count;
      }
      if ((ls->all_black != 0U) && (s_ctx.cp35_ev_ff_frames < 255U))
      {
        s_ctx.cp35_ev_ff_frames++;
      }
    }
    return;
  }

  if (s_ctx.cp35_ev_active != 0U)
  {
    int32_t  span_pos = pos - s_ctx.cp35_ev_start_pos;
    uint32_t span_ms  = (uint32_t)(now - s_ctx.cp35_ev_start_ms);
    uint8_t  size_ok;

    s_ctx.cp35_ev_active = 0U;
    if (use_odo != 0U)
    {
      size_ok = ((span_pos >= TRACK_BAR_SPAN_MIN_MM) &&
                 (span_pos <= TRACK_BAR_SPAN_MAX_MM) &&
                 (span_ms <= TRACK_BAR_SPAN_MAX_MS)) ? 1U : 0U;
    }
    else
    {
      size_ok = ((span_pos >= (int32_t)TRACK_BAR_SPAN_MIN_MS) &&
                 (span_pos <= (int32_t)TRACK_BAR_SPAN_MAX_MS)) ? 1U : 0U;
    }

    if ((s_ctx.cp35_ev_gate_ok != 0U) &&
        (s_ctx.cp35_ev_blank_ok != 0U) &&
        (s_ctx.cp35_ev_lead_ok != 0U) &&
        (s_ctx.cp35_ev_multi == 0U) &&
        (s_ctx.cp35_ev_max_active >= 8U) &&
        (s_ctx.cp35_ev_ff_frames >= TRACK_BAR_ALLBLACK_FRAMES) &&
        (size_ok != 0U) &&
        (single != 0U))
    {
      s_ctx.cp35_cand        = 1U;
      s_ctx.cp35_cand_normal = s_ctx.cp35_ev_normal;
      s_ctx.cp35_exit_cnt    = 1U;
      if (s_ctx.cp35_bar_cnt < 65535U)
      {
        s_ctx.cp35_bar_cnt++;
      }
      return;
    }

    /* 非横杠宽黑事件（三岔路交会处 8 灯 / 7 路毛刺 / 长粘连 / 多簇分岔等） */
    if (s_ctx.cp35_junction_cnt < 65535U)
    {
      s_ctx.cp35_junction_cnt++;
    }
    if (s_ctx.cp35_ev_fb_ok != 0U)
    {
      /* 已越过兜底里程：按兜底路径停车（跳过切弧段），避免红框 4 漏检后一直直行 */
      s_ctx.cp35_confirm      = 1U;
      s_ctx.cp35_confirm_skip = 1U;
      return;
    }
    s_ctx.cp35_blank     = 1U;
    s_ctx.cp35_blank_odo = use_odo;
    s_ctx.cp35_blank_pos = pos;
    s_ctx.cp35_blank_ms  = now;
    return;
  }

  if (s_ctx.cp35_cand != 0U)
  {
    if (single != 0U)
    {
      if (s_ctx.cp35_exit_cnt < 255U)
      {
        s_ctx.cp35_exit_cnt++;
      }
      if (s_ctx.cp35_exit_cnt >= TRACK_BAR_EXIT_FRAMES)
      {
        s_ctx.cp35_cand         = 0U;
        s_ctx.cp35_confirm      = 1U;
        s_ctx.cp35_confirm_skip = (s_ctx.cp35_cand_normal != 0U) ? 0U : 1U;
      }
    }
    else
    {
      /* 后沿不是单线：判非横杠，进入隔离窗 */
      s_ctx.cp35_cand      = 0U;
      s_ctx.cp35_exit_cnt  = 0U;
      s_ctx.cp35_blank     = 1U;
      s_ctx.cp35_blank_odo = use_odo;
      s_ctx.cp35_blank_pos = pos;
      s_ctx.cp35_blank_ms  = now;
      if (s_ctx.cp35_junction_cnt < 65535U)
      {
        s_ctx.cp35_junction_cnt++;
      }
    }
    return;
  }

  if (single != 0U)
  {
    if (s_ctx.cp35_clean_ms < 1000U)
    {
      s_ctx.cp35_clean_ms += (uint16_t)TRACK_LOOP_MS;
    }
    if (s_ctx.cp35_blank != 0U)
    {
      int32_t gap  = pos - s_ctx.cp35_blank_pos;
      int32_t need = (use_odo != 0U) ? (int32_t)TRACK_CP35_JUNCTION_BLANK_MM
                                     : (int32_t)TRACK_CP35_JUNCTION_BLANK_MS;
      if (gap >= need)
      {
        s_ctx.cp35_blank = 0U;
      }
    }
  }
  else
  {
    s_ctx.cp35_clean_ms = 0U;
  }
}
#else
static void cp35_guard_reset(void) {}
#endif /* TRACK_ENABLE_POST_CP2 */

/* TrackUart_Update 和 Track_Update 同在主循环，无中断写入此结构。 */
typedef struct {
  uint32_t last_seq, last_line, first_ff, fork_ms, overflow;
  uint8_t clean, split, after_fork, pending, gap;
} WorkScan_t;
static WorkScan_t s_work;

static void work_reset(void)
{
  WorkScan_t empty = {0};
  s_work = empty;
  s_work.last_seq = TrackUart_GetStats()->rx_frames;
  s_work.overflow = TrackUart_GetStats()->batch_overflows;
  s_ctx.status.work_id = 0U;
  s_ctx.status.work_state = WORK_DISABLED;
}

static void work_missed(uint8_t reason)
{
  WheelFeedback_Trip(100U+reason,0U);
  g_track_v3.fault = reason;
  g_track_v3.fault_mask = s_ctx.status.mask;
  s_ctx.status.work_fault = reason;
  s_ctx.status.work_state = WORK_MISSED;
  s_ctx.status.state = TRACK_STATE_STOPPED;
  motor_stop_all();
}

static void route_enter_phase(Track_RoutePhase_t next_phase, uint32_t now)
{
  work_reset();
  s_ctx.phase                 = next_phase;
  s_ctx.phase_start_ms        = now;
  s_ctx.phase_dist_ticks      = 0;
  s_ctx.phase_yaw_ticks       = 0;
  s_ctx.post_event_dist_ticks = 0;
  s_ctx.vel_ticks_200ms       = 0;
  s_ctx.vel_tick_cnt          = 0U;
  s_ctx.cp_confirm_cnt        = 0U;
  s_ctx.turn_accum_wz         = 0;
  s_ctx.rturn_done            = 0U;
  s_ctx.rturn_done_ms         = 0U;
  s_ctx.park_lturn_done       = 0U;
  s_ctx.park_lturn_ms         = now;
  s_ctx.ymerge_passed         = 0U;
  s_ctx.ymerge_ms             = now;
  s_ctx.single_line_ms        = 0U;
  s_ctx.cp3_armed             = 0U;
  s_ctx.bar_hold_active       = 0U;
  s_ctx.gate_hold_active      = 0U;
  s_ctx.gate_brake_done       = 0U;
  s_ctx.gate_hold_start_ms    = now;
  s_ctx.center_drive_ms       = 0U;
  s_ctx.exit_peel_stage       = EXIT_PEEL_ARC;
  s_ctx.exit_peel_start_ms    = now;
  s_ctx.peel_yaw_ticks        = 0;
  if (next_phase == TRACK_ROUTE_RTURN_TO_CP3)
  {
    s_ctx.exit_dir = 0;      /* 进入 CP2->CP3 阶段时清空旧方向，等本段转弯完成重新锁存 */
  }
  cp35_guard_reset();
}

static void route_trigger_cp_stop(Track_RoutePhase_t next_phase, uint32_t stop_ms, uint32_t now)
{
  if (s_ctx.status.work_id != 0U)
  {
    DepartDiag_t empty = {0};
    g_depart = empty;
    g_depart.cp = s_ctx.status.work_id;
    g_depart.stage = 1U; /* 制动或定时停留 */
  }
  g_station_wait=0U; station_release=0U;
  s_ctx.cp_pause_active      = 1U;
  s_ctx.cp_brake_done        = 0U;
  s_ctx.cp_pause_start_ms    = now;
  s_ctx.cp_pause_duration_ms = stop_ms;
  s_ctx.cp_pause_next_phase  = next_phase;
  s_ctx.cp_confirm_cnt       = 0U;
  s_ctx.depart_straight      = 0U;
  cp35_guard_reset();
  motor_stop_all();
}

#if TRACK_ENABLE_POST_CP2
/* CP3.5（红框4/出口节点）停车触发：
 * 1) 首次到达：work_id=35、cp35_passed=1，按检查点流程停稳 TRACK_CP35_STOP_MS；
 * 2) 停稳后进入 EXIT_TURN_RIGHT，切线方向由 CP2->CP3 实际转向决定（exit_dir 已在 CP2->CP3 转弯完成时锁存）；
 * 3) skip_arc=1 仅用于兜底触发（红框4未被方案B捕获时），停稳后直接进入贴边稳态，不再补做切锁线弧段。 */
static void route_trigger_cp35_stop(uint8_t skip_arc, uint32_t now)
{
  s_ctx.cp35_passed       = 1U;
  s_ctx.cp35_skip_arc     = (skip_arc != 0U) ? 1U : 0U;
  s_ctx.status.work_id    = TRACK_CP35_WORK_ID;
  s_ctx.status.work_state = WORK_BRAKING;
  route_trigger_cp_stop(TRACK_ROUTE_EXIT_TURN_RIGHT, (uint32_t)TRACK_CP35_STOP_MS, now);
}

/* CP3.5->CP4 切锁线方向：优先使用 CP2->CP3 实测转向；若未记录（直达调试等）退回 CAR_ID 默认方向。 */
static int8_t route_exit_dir(void)
{
  if (s_ctx.exit_dir > 0) return 1;
  if (s_ctx.exit_dir < 0) return -1;
#if (TRACK_ROUTE_CAR_ID == 2U)
  return 1;    /* 小车2 默认右切锁线 */
#else
  return -1;   /* 小车1 默认左切锁线 */
#endif
}
#endif /* TRACK_ENABLE_POST_CP2 */

static uint8_t odo_calibrated_ok(void)
{
  return ((s_ctx.odo_valid != 0U) && (s_ctx.ref_calibrated != 0U)) ? 1U : 0U;
}

static void route_handle_cp2(uint32_t now)
{
  /* 仅当过 CP1 与过 CP2 全程编码器均在线时才用实测段标定 ref_ticks，绝不把半段脉冲当 1261mm！ */
  if ((s_ctx.cp1_odo_valid != 0U) && (s_ctx.odo_valid != 0U))
  {
    int32_t seg = s_ctx.total_dist_ticks - s_ctx.cp1_dist_mark;
    if ((seg >= TRACK_ODO_MIN_VALID_REF) && (seg <= TRACK_ODO_MAX_VALID_REF))
    {
      s_ctx.ref_ticks        = seg;
      s_ctx.ref_calibrated   = 1U;
      s_ctx.status.ref_ticks = s_ctx.ref_ticks;
    }
  }
  s_ctx.cp_count = 2U;
  route_trigger_cp_stop(TRACK_ROUTE_RTURN_TO_CP3, (uint32_t)TRACK_CP_STOP_MS, now);
}

/* 左右反转不影响单簇/7 路/全亮。去掉低位 0 后检查是否为连续的 1。 */
static uint8_t work_solid(uint8_t mask)
{
  uint32_t bits = mask;
  if (!bits) return 0U;
  while ((bits & 1U) == 0U) bits >>= 1;
  return ((bits & (bits + 1U)) == 0U) ? 1U : 0U;
}

static void work_reject(void)
{
  if (s_work.pending) s_ctx.status.work_rejects++;
  s_work.pending = 0U;
  s_work.clean = 0U;
}

/* 只在允许的工作直道调用。第一帧 FF 锁存并撤驱动，最多再看两帧。
 * 允许一帧单线/宽线波动，丢线、持续分簇、超时撤销；不等待后沿。 */
static uint8_t work_scan(uint8_t id, uint8_t permit, uint8_t fine,
                         uint32_t now, Track_Directive_t *dir)
{
  const TrackUart_Stats_t *rx = TrackUart_GetStats();
  uint8_t i;
  uint8_t armed;
  s_ctx.status.work_id = id;
  dir->allow_bar_hold = 0U;
  dir->approach_align = 1U;
  dir->work_speed = 1U;
  dir->base_speed = fine ? TRACK_WORK_FINE_SPEED : TRACK_WORK_APPROACH_SPEED;
  dir->target_mms = 0;
  if (rx->batch_overflows != s_work.overflow)
  {
    work_missed(3U);
    return 0U;
  }
  if (s_work.pending && ((now - s_work.first_ff) > TRACK_WORK_VOTE_MS))
  {
    work_reject();
    if ((rx->raw_mask == 0xFFU) && (now - rx->last_frame_ms > TRACK_WORK_VOTE_MS))
    {
      work_missed(3U);
      return 0U;
    }
  }
  if ((now - s_work.last_line) > TRACK_BAR_EDGE_SYNC_MS) s_work.clean = 0U;
  if (s_work.after_fork && (now - s_work.fork_ms >= TRACK_WORK_FORK_GUARD_MS))
    s_work.after_fork = 0U;
  if (s_work.last_seq != rx->rx_frames)
  {
    s_work.last_seq = rx->rx_frames;
    for (i = 0U; i < rx->batch_count; ++i)
    {
      uint8_t m = rx->batch[i];
      uint8_t wide = (m == 0x7FU || m == 0xFEU || m == 0xFFU);
      if (!work_solid(m))
      {
        if (m == 0U || s_work.split)
        {
          work_reject();
          s_work.after_fork = 1U;
          s_work.fork_ms = now;
        }
        else if (s_work.pending)
        {
          if (s_work.gap) work_reject();
          else s_work.gap = 1U;
        }
        s_work.split = 1U;
        continue;
      }
      s_work.split = 0U;
      if (s_work.pending)
      {
        if (m == 0xFFU)
        {
          s_work.pending = 0U;
          s_ctx.status.work_state = WORK_BRAKING;
          return 1U;
        }
        if (s_work.gap) work_reject();
        else s_work.gap = 1U;
      }
      else if (m == 0xFFU && permit && !s_work.after_fork && s_work.clean >= 2U)
      {
        s_work.pending = 1U;
        s_work.gap = 0U;
        s_work.first_ff = now;
      }
      if (!wide)
      {
        s_work.last_line = now;
        if (s_work.clean < 2U) ++s_work.clean;
      }
    }
  }
  armed = (permit && !s_work.after_fork && s_work.clean >= 2U);
  s_ctx.status.work_state = armed ? WORK_ARMED : WORK_APPROACH;
  if (s_work.pending)
  {
    s_ctx.status.work_state = WORK_CAPTURE;
    motor_stop_all();
  }
  else if (armed && (rx->raw_mask == 0x7FU || rx->raw_mask == 0xFEU))
  {
    dir->override_drive = 1U;
    dir->override_left = dir->override_right = TRACK_WORK_CAPTURE_SPEED;
  }
  return 0U;
}

/* 未标定段只使用实际前行脉冲作最低运动检查，不将占位标尺当作毫米。 */
static uint8_t work_moving(uint32_t phase_ms, uint32_t delay_ms)
{
  return (phase_ms >= delay_ms &&
          (!s_ctx.odo_valid || s_ctx.phase_dist_ticks >= TRACK_BAR_MIN_RAW_TICKS));
}

static void route_update_turn_topology(int32_t applied_wz, uint32_t now)
{
#if TRACK_ENABLE_POST_CP2
  uint32_t phase_ms   = (uint32_t)(now - s_ctx.phase_start_ms);
#endif
  uint8_t  not_stalled = (s_ctx.stall_ms == 0U) ? 1U : 0U;

  if (s_ctx.phase == TRACK_ROUTE_START_TO_LTURN)
  {
    uint8_t turn_ok = 0U;

    /* CP1 之前是纠偏阶段，不允许累计转向指令代替实际转角。 */
    if (s_ctx.cp_count == 0U)
    {
      s_ctx.turn_accum_wz = 0;
      return;
    }

    /* V4b：CP1 后的 90° 转弯判定不再限定方向，左转/右转均识别。
     * 仅在车轮真实滚动(未堵转)且转向明确(|wz|>=ACTIVE)时按实际转向符号累计（正=右转，负=左转），
     * |wz|<DECAY 时向 0 衰减；净累计绝对值达到阈值即判“已完成 90° 转弯”。
     * 防止重载弯中短暂卡住被误判为已过弯。 */
    if ((not_stalled != 0U) &&
        (abs_i32(applied_wz) >= (int32_t)TRACK_TURN_ACTIVE_WZ))
    {
      s_ctx.turn_accum_wz += applied_wz;
    }
    else if (abs_i32(applied_wz) < (int32_t)TRACK_TURN_DECAY_WZ)
    {
      if (s_ctx.turn_accum_wz > (int32_t)TRACK_TURN_DECAY_STEP)
      {
        s_ctx.turn_accum_wz -= (int32_t)TRACK_TURN_DECAY_STEP;
      }
      else if (s_ctx.turn_accum_wz < -(int32_t)TRACK_TURN_DECAY_STEP)
      {
        s_ctx.turn_accum_wz += (int32_t)TRACK_TURN_DECAY_STEP;
      }
      else
      {
        s_ctx.turn_accum_wz = 0;
      }
    }

    if (odo_calibrated_ok() != 0U)
    {
      if (abs_i32(s_ctx.phase_yaw_ticks) >= odo_mm_to_ticks(TRACK_ODO_TURN90_YAW_MM))
      {
        turn_ok = 1U;
      }
    }
    else if (abs_i32(s_ctx.turn_accum_wz) >= (int32_t)TRACK_TURN90_ACCUM_THRESH)
    {
      turn_ok = 1U;
    }

    if (turn_ok != 0U)
    {
      route_enter_phase(TRACK_ROUTE_TO_CP2, now);
    }
  }
#if TRACK_ENABLE_POST_CP2
  else if ((s_ctx.phase == TRACK_ROUTE_RTURN_TO_CP3) && (s_ctx.rturn_done == 0U))
  {
    uint8_t rturn_ok = 0U;

    /* V4c：CP2 后的 90° 转弯判定不再限定右转，左转/右转均识别（右转场景镜像赛道也能武装 CP3）。
     * 仅在车轮真实滚动(未堵转)且转向明确(|wz|>=ACTIVE)时按实际转向符号累计（正=右转，负=左转），
     * |wz|<DECAY 时向 0 衰减；净累计绝对值达到阈值即判“已完成 90° 转弯”。 */
    if ((not_stalled != 0U) &&
        (abs_i32(applied_wz) >= (int32_t)TRACK_TURN_ACTIVE_WZ))
    {
      s_ctx.turn_accum_wz += applied_wz;
    }
    else if (abs_i32(applied_wz) < (int32_t)TRACK_TURN_DECAY_WZ)
    {
      if (s_ctx.turn_accum_wz > (int32_t)TRACK_TURN_DECAY_STEP)
      {
        s_ctx.turn_accum_wz -= (int32_t)TRACK_TURN_DECAY_STEP;
      }
      else if (s_ctx.turn_accum_wz < -(int32_t)TRACK_TURN_DECAY_STEP)
      {
        s_ctx.turn_accum_wz += (int32_t)TRACK_TURN_DECAY_STEP;
      }
      else
      {
        s_ctx.turn_accum_wz = 0;
      }
    }

    /* CP2 标定后优先严格相信编码器真实物理转角，未标定时才回退非堵转转向积分 */
    if (odo_calibrated_ok() != 0U)
    {
      if (abs_i32(s_ctx.phase_yaw_ticks) >= odo_mm_to_ticks(TRACK_ODO_TURN90_YAW_MM))
      {
        rturn_ok = 1U;
      }
    }
    else if (abs_i32(s_ctx.turn_accum_wz) >= (int32_t)TRACK_TURN90_ACCUM_THRESH)
    {
      rturn_ok = 1U;
    }

    if (rturn_ok != 0U)
    {
      /* 锁存 CP2->CP3 的实际转弯方向：正=右转，负=左转。
       * 该方向同时作为后面 CP3.5->CP4 的切锁线方向（左切/右切与 CP2->CP3 保持一致）。 */
      if (odo_calibrated_ok() != 0U)
      {
        s_ctx.exit_dir = (s_ctx.phase_yaw_ticks >= 0) ? 1 : -1;
      }
      else
      {
        s_ctx.exit_dir = (s_ctx.turn_accum_wz >= 0) ? 1 : -1;
      }
      s_ctx.rturn_done    = 1U;
      s_ctx.rturn_done_ms = phase_ms;
    }
  }
  else if ((s_ctx.phase == TRACK_ROUTE_TO_PARK) && (s_ctx.park_lturn_done == 0U))
  {
    /* 放料区 2 出发后的 90° 左弯（Car 1 为 90° 右弯）监测，弯后立即切慢速摆正并武装终点停车位横杠！ */
    uint8_t turn_ok = 0U;
#if (TRACK_ROUTE_CAR_ID == 2U)
    if ((not_stalled != 0U) && (applied_wz <= -(int32_t)TRACK_TURN_ACTIVE_WZ))
    {
      s_ctx.turn_accum_wz += -applied_wz;
    }
    else if (applied_wz > -(int32_t)TRACK_TURN_DECAY_WZ)
    {
      s_ctx.turn_accum_wz = (s_ctx.turn_accum_wz > (int32_t)TRACK_TURN_DECAY_STEP)
                            ? (s_ctx.turn_accum_wz - (int32_t)TRACK_TURN_DECAY_STEP) : 0;
    }
    if (odo_calibrated_ok() != 0U)
    {
      if (s_ctx.phase_yaw_ticks <= -odo_mm_to_ticks(TRACK_ODO_TURN90_YAW_MM))
      {
        turn_ok = 1U;
      }
    }
    else if (s_ctx.turn_accum_wz >= (int32_t)TRACK_TURN90_ACCUM_THRESH)
    {
      turn_ok = 1U;
    }
#else
    if ((not_stalled != 0U) && (applied_wz >= (int32_t)TRACK_TURN_ACTIVE_WZ))
    {
      s_ctx.turn_accum_wz += applied_wz;
    }
    else if (applied_wz < (int32_t)TRACK_TURN_DECAY_WZ)
    {
      s_ctx.turn_accum_wz = (s_ctx.turn_accum_wz > (int32_t)TRACK_TURN_DECAY_STEP)
                            ? (s_ctx.turn_accum_wz - (int32_t)TRACK_TURN_DECAY_STEP) : 0;
    }
    if (odo_calibrated_ok() != 0U)
    {
      if (s_ctx.phase_yaw_ticks >= odo_mm_to_ticks(TRACK_ODO_TURN90_YAW_MM))
      {
        turn_ok = 1U;
      }
    }
    else if (s_ctx.turn_accum_wz >= (int32_t)TRACK_TURN90_ACCUM_THRESH)
    {
      turn_ok = 1U;
    }
#endif
    if (turn_ok != 0U)
    {
      s_ctx.park_lturn_done       = 1U;
      s_ctx.park_lturn_ms         = now;
      s_ctx.post_event_dist_ticks = 0;
    }
  }
#endif /* TRACK_ENABLE_POST_CP2 */
}

static void route_step(const LineSensor_State_t *ls, uint32_t now, Track_Directive_t *dir)
{
  uint32_t phase_ms = (uint32_t)(now - s_ctx.phase_start_ms);

  dir->track_mode         = LINE_TRACK_CENTER;
  dir->base_speed         = (int32_t)TRACK_BASE_SPEED;
  dir->target_mms         = (int32_t)TRACK_TARGET_SPEED_MMS;
  dir->slew_step          = (int32_t)TRACK_SPEED_SLEW;
  dir->approach_align     = 0U;
  dir->work_speed         = 0U;
  dir->override_drive     = 0U;
  dir->override_left      = 0;
  dir->override_right     = 0;
  dir->override_slew      = (int32_t)TRACK_SPEED_SLEW;
  dir->force_straight     = 0U;
  dir->allow_bar_hold     = 1U;
  dir->preferred_lost_dir = 0;

#if (TRACK_ROUTE_ENABLE == 0U)
  (void)ls;
  (void)phase_ms;
  return;
#else
  /* CP1~4 一次性离站。计时结束即给起步指令，无须先看到单线。
   * 连续新帧确认离开横杠，期间不重入工作点、普通全亮保持或转向积分。 */
  if (s_ctx.depart_straight)
  {
    const TrackUart_Stats_t *rx = TrackUart_GetStats();
    uint32_t elapsed = now - s_ctx.depart_start_ms;
    int32_t drive;
    g_depart.elapsed_ms = elapsed;
    g_depart.mask = ls->mask;
    g_depart.tx_count = YahboomMotor_GetStats()->tx_frames - g_depart.tx_start;
    if (s_ctx.status.left_speed > g_depart.peak_cmd) g_depart.peak_cmd = s_ctx.status.left_speed;
    if (s_ctx.enc_fresh && s_ctx.last_d_fwd > 1) g_depart.moved = 1U;

    if (g_depart.seq != rx->rx_frames)
    {
      uint8_t j;
      g_depart.seq = rx->rx_frames;
      for (j = 0U; j < rx->batch_count; ++j)
      {
        uint8_t mask = rx->batch[j];
        if (work_solid(mask) && mask != 0xFFU && mask != 0x7FU && mask != 0xFEU)
        {
          if (g_depart.singles < TRACK_DEPART_SINGLE_FRAMES) ++g_depart.singles;
        }
        else g_depart.singles = 0U;
      }
    }
    if (g_depart.singles >= TRACK_DEPART_SINGLE_FRAMES)
    {
      g_depart.stage = 3U;
      s_ctx.depart_straight = 0U;
      s_ctx.bar_hold_active = 0U;
      pid_reset();
    }
    else if (elapsed >= TRACK_DEPART_LIMIT_MS)
    {
      g_depart.stage = 4U;
      work_missed(4U);
      return;
    }
    else
    {
      drive = (!g_depart.moved && elapsed < TRACK_DEPART_START_MS)
              ? TRACK_DEPART_START_SPEED : TRACK_DEPART_ROLL_SPEED;
      dir->override_drive = 1U;
      dir->override_left = dir->override_right = drive;
      dir->allow_bar_hold = 0U;
      return;
    }
  }

  switch (s_ctx.phase)
  {
    case TRACK_ROUTE_LEAVE_START_BOX:
      /* 压着起点框黑边(0xFF)发车后，直行脱离黑边至单线，随即把原点里程与航向清零 */
      dir->allow_bar_hold = 0U;
      if (ls->is_single_line != 0U)
      {
        if (s_ctx.leave_single_cnt < 255U)
        {
          s_ctx.leave_single_cnt++;
        }
      }
      else
      {
        s_ctx.leave_single_cnt = 0U;
      }

      if ((s_ctx.leave_single_cnt >= TRACK_LEAVE_BOX_SINGLE_CNT) ||
          (phase_ms >= TRACK_LEAVE_BOX_MAX_MS))
      {
        odo_zero_origin();
        s_ctx.last_cp_ms    = now - TRACK_CP_COOLDOWN_MS;
        s_ctx.cp_dist_ticks = odo_mm_to_ticks(TRACK_CP_COOLDOWN_MM);
        pid_reset();
#if (TRACK_START_CHECKPOINT == 3U)
        route_enter_phase(TRACK_ROUTE_CENTER_STRAIGHT, now);
#elif (TRACK_START_CHECKPOINT == 2U)
        route_enter_phase(TRACK_ROUTE_RTURN_TO_CP3, now);
#else
        route_enter_phase(TRACK_ROUTE_START_TO_LTURN, now);
#endif
      }
      else
      {
        dir->override_drive = 1U;
        dir->override_left  = (int32_t)TRACK_LEAVE_BOX_SPEED;
        dir->override_right = (int32_t)TRACK_LEAVE_BOX_SPEED;
        dir->override_slew  = (int32_t)TRACK_SPEED_SLEW;
      }
      break;

    case TRACK_ROUTE_START_TO_LTURN:
      if (s_ctx.cp_count == 0U)
      {
        if (phase_ms > TRACK_WORK_CP1_LIMIT_MS) { work_missed(2U); return; }
        if (cp1_bias_timeout(ls, now)) { work_missed(1U); return; }
        if (work_scan(1U, work_moving(phase_ms, 120U), phase_ms >= 120U, now, dir))
        {
          s_ctx.cp_count = 1U;
          s_ctx.cp1_dist_mark = s_ctx.total_dist_ticks;
          s_ctx.cp1_odo_valid = s_ctx.odo_valid;
          route_trigger_cp_stop(TRACK_ROUTE_START_TO_LTURN, TRACK_CP_STOP_MS, now);
        }
      }
      else if (phase_ms > TRACK_WORK_TURN_LIMIT_MS)
      {
        work_missed(2U);
        return;
      }
      break;

    case TRACK_ROUTE_TO_CP2:
      /* 只允许 CP1 后 90° 转弯（左转/右转均可）完成后的取料直道认 CP2，取消计时跳站。 */
      if (phase_ms > TRACK_WORK_CP2_LIMIT_MS) { work_missed(2U); return; }
      if (work_scan(2U, work_moving(phase_ms, 120U),
                    phase_ms >= TRACK_WORK_FINE_DELAY_MS, now, dir))
        route_handle_cp2(now);
      break;

#if TRACK_ENABLE_POST_CP2
    case TRACK_ROUTE_RTURN_TO_CP3:
      /* 过 CP2 后 90° 转弯与汇合口期间贴自身一侧（右转靠右/左转靠左）；越过汇合口切回居中精密摆正，刹停 CP3 横杠 */
      if (s_ctx.cp3_armed != 0U)
      {
        dir->track_mode     = LINE_TRACK_CENTER;
        dir->base_speed     = (int32_t)TRACK_APPROACH_SPEED;
        dir->target_mms     = (int32_t)TRACK_APPROACH_TARGET_MMS;
        dir->approach_align = 1U;
        dir->allow_bar_hold = 0U;
      }
      else if (phase_ms >= 200U)
      {
        /* V4c：左转场景改用左缘（右转或方向未判定时保持原右缘，正常流程行为不变）；
         * 取 90° 阈值的一半即判定转向方向，左弯中段就能切到左缘，避免右缘偏置把左弯走大。 */
        uint8_t turn_left = ((s_ctx.phase_yaw_ticks <= -odo_mm_to_ticks(TRACK_ODO_TURN90_YAW_MM / 2)) ||
                             (s_ctx.turn_accum_wz <= -(int32_t)(TRACK_TURN90_ACCUM_THRESH / 2))) ? 1U : 0U;
        dir->track_mode     = (turn_left != 0U) ? LINE_TRACK_LEFT_EDGE : LINE_TRACK_RIGHT_EDGE;
        dir->allow_bar_hold = 0U;
      }

      if ((s_ctx.ymerge_passed == 0U) && (s_ctx.rturn_done != 0U))
      {
        uint8_t ym_arm = (odo_calibrated_ok() != 0U)
                         ? ((s_ctx.phase_dist_ticks >= odo_mm_to_ticks(TRACK_ODO_YMERGE_MIN_MM)) ? 1U : 0U)
                         : ((phase_ms >= TRACK_YMERGE_MIN_MS) ? 1U : 0U);
        uint8_t ym_now = ((ls->active_count >= 7U) || (ls->cluster_count >= 2U)) ? 1U : 0U;
        if ((ym_arm != 0U) && (ym_now != 0U))
        {
          s_ctx.ymerge_passed         = 1U;
          s_ctx.ymerge_ms             = now;
          s_ctx.post_event_dist_ticks = 0;
          s_ctx.single_line_ms        = 0U;
        }
      }

      /* 越过汇合口 A 后尽早切回居中慢速对正（留足 ~300mm 居中纯单线，让方案 B 门1 100% 满足！）
       * V4c：Y 口分支与里程/时间兜底改为“或”关系：任一满足即可开始对正武装，避免未识别到 Y 口时
       *      CP3 横杠前沿(宽黑/多簇)被误记为 Y 口、把武装计时重置到横杠之后，导致全亮越过不刹停。 */
      {
        uint8_t ready_for_center = 0U;
        uint8_t by_ymerge = 0U;
        uint8_t by_dist   = 0U;

        if ((s_ctx.ymerge_passed != 0U) && (s_ctx.rturn_done != 0U))
        {
          by_ymerge = (odo_calibrated_ok() != 0U)
                      ? ((s_ctx.post_event_dist_ticks >= odo_mm_to_ticks(TRACK_ODO_POST_YMERGE_MM)) ? 1U : 0U)
                      : (((uint32_t)(now - s_ctx.ymerge_ms) >= TRACK_POST_YMERGE_MS) ? 1U : 0U);
        }
        if (odo_calibrated_ok() != 0U)
        {
          /* 标定有效时只按 CP2 起算的物理里程兜底：即使转弯/Y 口漏识别，也能在 CP3 前切回对正并武装 */
          by_dist = (s_ctx.phase_dist_ticks >= odo_mm_to_ticks(TRACK_ODO_CP2_TO_CP3_MM)) ? 1U : 0U;
        }
        else if (s_ctx.rturn_done != 0U)
        {
          by_dist = (((phase_ms >= TRACK_CP2_TO_CP3_MIN_MS) &&
                      ((uint32_t)(phase_ms - s_ctx.rturn_done_ms) >= TRACK_CP3_POST_RTURN_MS)) ? 1U : 0U);
        }
        ready_for_center = ((by_ymerge != 0U) || (by_dist != 0U)) ? 1U : 0U;

        if ((s_ctx.cp3_armed == 0U) && (ready_for_center != 0U))
        {
          if (ls->is_single_line != 0U)
          {
            s_ctx.single_line_ms += TRACK_LOOP_MS;
            if (s_ctx.single_line_ms >= TRACK_CP3_SINGLE_ARM_MS)
            {
              s_ctx.cp3_armed = 1U;
            }
          }
          else
          {
            s_ctx.single_line_ms = 0U;
          }
        }

        if (phase_ms > TRACK_WORK_CP3_LIMIT_MS ||
            (odo_calibrated_ok() && s_ctx.phase_dist_ticks > odo_mm_to_ticks(TRACK_WORK_CP3_LIMIT_MM)))
        {
          work_missed(2U);
          return;
        }
        /* V4c：ready_for_center 成立即允许 work_scan(3) 开始候选计票（不必再等满 100ms 单线武装）；
         * work_scan 自带 连续 2 帧窄单线 clean>=2 + 2 帧 0xFF 计票 + 分岔后 100ms 屏蔽，
         * 即使 CP3 横杠提前出现或武装计时被宽黑打断，8 灯全亮时仍能稳定刹停。 */
        if ((s_ctx.cp3_armed != 0U) || (ready_for_center != 0U))
        {
          uint8_t fine = (!odo_calibrated_ok() ||
               s_ctx.phase_dist_ticks >= odo_mm_to_ticks(TRACK_WORK_CP3_CENTER_MM - TRACK_WORK_PRE_SLOW_MM));
          if (work_scan(3U, 1U, fine, now, dir))
          {
            s_ctx.cp_count = 3U;
            route_trigger_cp_stop(TRACK_ROUTE_CENTER_STRAIGHT, TRACK_CP_STOP_MS, now);
          }
        }
      }
      break;

    case TRACK_ROUTE_CENTER_STRAIGHT:
      /* 仅在 CP3 之后 ~ CP4(放料区2) 之前启用 VL53L0X 避障：
       * 小于设定值(500mm)立刻点刹停等，大于设定值(550mm 或抬杆超量程)继续前进！ */
      dir->track_mode     = LINE_TRACK_CENTER;
      dir->allow_bar_hold = 1U;
      {
        uint8_t in_fork = (odo_calibrated_ok() != 0U)
                          ? ((s_ctx.phase_dist_ticks < odo_mm_to_ticks(TRACK_ODO_CP3_FORK_CLEAR_MM)) ? 1U : 0U)
                          : ((s_ctx.center_drive_ms < TRACK_CP3_FORK_CLEAR_MS) ? 1U : 0U);
        uint8_t slow_now = (odo_calibrated_ok() != 0U)
                           ? ((s_ctx.phase_dist_ticks >= odo_mm_to_ticks(TRACK_ODO_EXIT_SLOW_MM)) ? 1U : 0U)
                           : ((s_ctx.center_drive_ms >= TRACK_EXIT_SLOW_MS) ? 1U : 0U);

        /* 避障实时生效（已越过 CP3 三岔口且仍在红框 4 / CP4 之前） */
        if ((in_fork == 0U) && (s_ctx.gate_obstacle_flag != 0U))
        {
          if (s_ctx.gate_hold_active == 0U)
          {
            s_ctx.gate_hold_active   = 1U;
            s_ctx.gate_brake_done    = 0U;
            s_ctx.gate_hold_start_ms = now;
            motor_stop_all();
          }
          break;
        }
        else if (s_ctx.gate_hold_active != 0U)
        {
          /* 障碍已抬起(距离大于设定值)：清停等标志，立刻恢复直行！ */
          s_ctx.gate_hold_active = 0U;
          s_ctx.gate_brake_done  = 0U;
          pid_reset();
          cp35_guard_reset();
        }

        s_ctx.center_drive_ms += TRACK_LOOP_MS;

        /* 刚离开 CP3 穿过三岔口颈部(前 280mm)时，遇宽黑/多簇强制保直直穿，绝不偏入上下通道 */
        if ((in_fork != 0U) && ((ls->active_count >= 7U) || (ls->cluster_count >= 2U)))
        {
          dir->force_straight = 1U;
          dir->allow_bar_hold = 0U;
          break;
        }

        /* V4e：CP3.5 宽黑事件级判定（排除三岔路交会处 8 灯误触发）。
         * 事件起点锁存位置门/隔离窗/前置单线，事件结束统一确认；cp35_confirm 只由该判定置位。 */
        cp35_guard_update(ls, now, cp35_pos());

        if (slow_now != 0U)
        {
          dir->base_speed     = (int32_t)TRACK_APPROACH_SPEED;
          dir->target_mms     = (int32_t)TRACK_APPROACH_TARGET_MMS;
          dir->approach_align = 1U;
        }
        else
        {
          dir->base_speed = (int32_t)TRACK_CENTER_SPEED;
          dir->target_mms = (int32_t)TRACK_CENTER_TARGET_MMS;
        }

        if (s_ctx.cp35_confirm != 0U)
        {
          /* 确认到达 CP3.5（红框 4）：普通门 skip_arc=0 走切锁线弧段；兜底门 skip_arc=1 直接贴边稳态。 */
          route_trigger_cp35_stop(s_ctx.cp35_confirm_skip, now);
        }
      }
      break;

    case TRACK_ROUTE_EXIT_TURN_RIGHT:
    {
      /* CP3.5 停稳后按 CP2->CP3 的实际转向切锁线进入放料直道：
       * exit_dir=+1：右切锁线（左轮正转 840‰、右轮反转 -400‰，贴右缘）；
       * exit_dir=-1：左切锁线（左轮反转 -400‰、右轮正转 840‰，贴左缘）。
       * 方向不写死为 CAR_ID，使左右镜像赛道都能进入 CP4 判定。 */
      int8_t exit_dir = route_exit_dir();

      /* 兜底到达 CP3.5 时跳过弧段，停稳恢复后直接进入贴边稳态。 */
      if (s_ctx.cp35_skip_arc != 0U)
      {
        s_ctx.exit_peel_stage = EXIT_PEEL_SETTLE;
        s_ctx.cp35_skip_arc   = 0U;
      }

      dir->allow_bar_hold     = 0U;
      dir->preferred_lost_dir = exit_dir;
      if (s_ctx.exit_peel_stage == EXIT_PEEL_ARC)
      {
        uint32_t arc_ms = (uint32_t)(now - s_ctx.exit_peel_start_ms);
        uint8_t min_ok;
        uint8_t max_ok;
        uint8_t locked_branch;
        int32_t yaw_abs = abs_i32(s_ctx.peel_yaw_ticks);

        if (odo_calibrated_ok() != 0U)
        {
          min_ok = (yaw_abs >= odo_mm_to_ticks(TRACK_ODO_EXIT_YAW_MIN_MM)) ? 1U : 0U;
          max_ok = ((yaw_abs >= odo_mm_to_ticks(TRACK_ODO_EXIT_YAW_MAX_MM)) ||
                    (arc_ms >= TRACK_EXIT_TURN_TIMEOUT_MS)) ? 1U : 0U;
        }
        else
        {
          min_ok = (arc_ms >= TRACK_EXIT_TURN_MIN_MS) ? 1U : 0U;
          max_ok = (arc_ms >= TRACK_EXIT_TURN_MAX_MS) ? 1U : 0U;
        }

        locked_branch = ((min_ok != 0U) &&
                         (ls->is_single_line != 0U) &&
                         ((ls->mask & 0x7EU) != 0U)) ? 1U : 0U;

        if ((locked_branch != 0U) || (max_ok != 0U))
        {
          s_ctx.exit_peel_stage  = EXIT_PEEL_SETTLE;
          s_ctx.phase_dist_ticks = 0;
          s_ctx.phase_start_ms   = now;
          pid_reset();
        }
        else
        {
          dir->override_drive = 1U;
          if (exit_dir > 0)
          {
            /* 右切锁线：左轮前进、右轮后退 */
            dir->override_left  = (int32_t)TRACK_EXIT_TURN_L_SPEED;
            dir->override_right = (int32_t)TRACK_EXIT_TURN_R_SPEED;
          }
          else
          {
            /* 左切锁线：左轮后退、右轮前进（与右切镜像） */
            dir->override_left  = (int32_t)TRACK_EXIT_TURN_R_SPEED;
            dir->override_right = (int32_t)TRACK_EXIT_TURN_L_SPEED;
          }
          dir->override_slew = (int32_t)TRACK_EXIT_TURN_SLEW;
          break;
        }
      }

      dir->track_mode = (exit_dir > 0) ? LINE_TRACK_RIGHT_EDGE : LINE_TRACK_LEFT_EDGE;
      dir->base_speed = (int32_t)TRACK_EXIT_TURN_SPEED;
      dir->target_mms = (int32_t)TRACK_CENTER_TARGET_MMS;
      dir->slew_step  = (int32_t)TRACK_EXIT_SETTLE_SLEW;
      {
        uint8_t settle_ok = (odo_calibrated_ok() != 0U)
                            ? ((s_ctx.phase_dist_ticks >= odo_mm_to_ticks(TRACK_ODO_EXIT_SETTLE_MM)) ? 1U : 0U)
                            : ((phase_ms >= TRACK_EXIT_SETTLE_MS) ? 1U : 0U);
        if ((settle_ok != 0U) && (ls->is_single_line != 0U))
        {
          s_ctx.last_cp_ms    = now;
          s_ctx.cp_dist_ticks = odo_mm_to_ticks(TRACK_CP_COOLDOWN_MM);
          route_enter_phase(TRACK_ROUTE_DROPOFF_TO_PARK, now);
        }
      }
    }
      break;

    case TRACK_ROUTE_DROPOFF_TO_PARK:
      /* CP4 触发判定不限定切锁线方向：无论 CP3.5 后走左切锁线还是右切锁线，只要完成贴边稳态
       * 并出现单线进入本阶段，均走同一套 work_scan(4U) 两帧 0xFF 计票，任一方向都可触发 CP4。 */
      if (phase_ms > TRACK_WORK_CP4_LIMIT_MS) { work_missed(2U); return; }
      if (work_scan(4U, work_moving(phase_ms, 150U),
                    phase_ms >= TRACK_WORK_FINE_DELAY_MS, now, dir))
      {
        s_ctx.dropoff_done = 1U;
        s_ctx.cp_count     = 4U;
        route_trigger_cp_stop(TRACK_ROUTE_TO_PARK, (uint32_t)TRACK_CP_STOP_MS, now);
      }
      break;

    case TRACK_ROUTE_TO_PARK:
      /* 放料区 2 起步 -> 90° 左弯 -> 精密摆正 -> 扫到最后停车位 2 横杠/框边立刻点刹并永久停车！ */
      dir->allow_bar_hold = 0U;
      if (s_ctx.park_lturn_done != 0U)
      {
        uint8_t park_arm = (odo_calibrated_ok() != 0U)
                           ? ((s_ctx.post_event_dist_ticks >= odo_mm_to_ticks(TRACK_ODO_PARK_BAR_MIN_MM)) ? 1U : 0U)
                           : (((uint32_t)(now - s_ctx.park_lturn_ms) >= TRACK_PARK_BAR_MIN_MS) ? 1U : 0U);
        dir->base_speed     = (int32_t)TRACK_APPROACH_SPEED;
        dir->target_mms     = (int32_t)TRACK_APPROACH_TARGET_MMS;
        dir->approach_align = 1U;

        if (park_arm != 0U)
        {
          /* 终点停车位框边要求连续 4 帧(40ms) 8 路全黑(0xFF)，杜绝 7 路低头毛刺半路锁停 */
          if (ls->all_black != 0U)
          {
            if (s_ctx.cp_confirm_cnt < 255U)
            {
              s_ctx.cp_confirm_cnt++;
            }
          }
          else
          {
            s_ctx.cp_confirm_cnt = 0U;
          }

          if (s_ctx.cp_confirm_cnt >= TRACK_CP_CONFIRM_FRAMES)
          {
            s_ctx.cp_count          = 5U;
            s_ctx.park_stop_pending = 1U;
            route_trigger_cp_stop(TRACK_ROUTE_FINISHED, 100U, now);
          }
        }
      }
      break;

    case TRACK_ROUTE_FINISHED:
      /* 已精准停在最后停车位 2 横杠上，全程任务完成锁轮待机 */
      motor_stop_all();
      s_ctx.status.state = TRACK_STATE_STOPPED;
      break;
#endif /* TRACK_ENABLE_POST_CP2 */

    default:
      break;
  }
#endif
}

/* ============================ 公共接口实现 ============================ */
void Track_Init(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t i;

  for (i = 0U; i < (uint32_t)CHASSIS_MOTOR_COUNT; i++)
  {
    s_ctx.cmd[i]            = 0;
    s_ctx.rev_dead_ticks[i] = 0U;
  }

  cp1_bias_reset();
  g_track_v3.fault = 0U;
  g_track_v3.fault_mask = 0U;
  g_track_v3.peak_bias_ms = 0U;
  WheelTrim_Reset();
  s_ctx.status.work_fault   = 0U;
  s_ctx.status.work_rejects = 0U;
  s_ctx.enabled             = 0U;
  g_station_wait=station_release=0U;
  g_launch_requalifying=0U;g_launch_requalify_ms=0U;
  g_cp2_align_active=0U;g_cp2_align_mm=0;
  s_cp2_align_cmd=0;s_cp2_align_ticks=0;
  s_cp2_align_settling=0U;s_cp2_align_end_ms=0U;
  s_ctx.last_dir            = 0;
  s_ctx.was_lost            = 0U;
  s_ctx.lost_ms             = 0U;
  s_ctx.bar_hold_active     = 0U;
  s_ctx.bar_hold_start_ms   = now;
  s_ctx.arm_allblack_cnt    = 0U;
  s_ctx.leave_single_cnt    = 0U;
  s_ctx.cp_count            = (uint8_t)TRACK_START_CHECKPOINT;
  s_ctx.last_cp_ms          = now - TRACK_CP_COOLDOWN_MS;
  s_ctx.cp_pause_active      = 0U;
  s_ctx.cp_pause_start_ms    = now;
  s_ctx.cp_pause_duration_ms = (uint32_t)TRACK_CP_STOP_MS;
  s_ctx.cp_pause_next_phase  = TRACK_ROUTE_START_TO_LTURN;
  s_ctx.depart_straight      = 0U;
  s_ctx.depart_start_ms      = now;
  s_ctx.gate_obstacle_flag   = 0U;
  s_ctx.dropoff_done         = 0U;
  s_ctx.park_stop_pending    = 0U;
  s_ctx.cp35_passed          = 0U;
  s_ctx.cp35_skip_arc        = 0U;
  s_ctx.cp35_junction_cnt    = 0U;
  s_ctx.cp35_bar_cnt         = 0U;
  s_ctx.exit_dir             = 0;

  odo_reset_all();
  route_enter_phase(TRACK_ROUTE_ARMING, now);
  pid_reset();

  s_ctx.status.mask             = 0U;
  s_ctx.status.error            = 0;
  s_ctx.status.turn             = 0;
  s_ctx.status.left_speed       = 0;
  s_ctx.status.right_speed      = 0;
  s_ctx.status.motion           = TRACK_MOTION_STOP;
  s_ctx.status.hold_active      = 0U;
  s_ctx.status.state            = TRACK_STATE_WAIT;
  s_ctx.status.lost_ms          = 0U;
  s_ctx.status.link_ok          = 0U;
  s_ctx.status.checkpoint_count = s_ctx.cp_count;
  s_ctx.status.route_phase      = s_ctx.phase;
  s_ctx.status.cp35_passed      = s_ctx.cp35_passed;
  s_ctx.status.exit_dir         = s_ctx.exit_dir;

  (void)YahboomMotor_StopAll();
}

void Track_SetEnabled(uint8_t enable)
{
  if (enable == 0U)
  {
    s_ctx.enabled      = 0U;
    s_ctx.status.state = TRACK_STATE_STOPPED;
    motor_stop_all();
  }
  else
  {
    s_ctx.enabled = 1U;
  }
}

uint8_t Track_ReleaseStation(uint8_t cp)
{
  if(cp!=1U || g_station_wait!=cp || g_wheels.fault || Offline_KeyStop() || !WheelFeedback_Stationary()) return 0U;
  station_release=1U;
  return 1U;
}

uint8_t Track_BeginCp2Align(void)
{
  if(g_station_wait!=2U || g_wheels.fault || Offline_KeyStop() || !WheelFeedback_Stationary()) return 0U;
  g_cp2_align_active=1U;
  s_cp2_align_cmd=0;
  s_cp2_align_settling=0U;
  WheelFeedback_SetAlignMode(1U);
  return 1U;
}

void Track_SetCp2AlignSpeed(int16_t vx_permille)
{
  if(!g_cp2_align_active) { s_cp2_align_cmd=0; return; }
  s_cp2_align_cmd=(int16_t)clamp_i32((int32_t)vx_permille,
                                     -(int32_t)TRACK_CP2_ALIGN_MAX_PWM,
                                     (int32_t)TRACK_CP2_ALIGN_MAX_PWM);
}

void Track_EndCp2Align(void)
{
  if(g_cp2_align_active) {
    s_cp2_align_settling=1U;
    s_cp2_align_end_ms=HAL_GetTick();
  }
  g_cp2_align_active=0U;
  s_cp2_align_cmd=0;
  WheelFeedback_SetAlignMode(0U);
  motor_stop_all();
}

uint8_t Track_IsEnabled(void)
{
  return s_ctx.enabled;
}

void Track_SetGateObstacle(uint8_t detected)
{
  s_ctx.gate_obstacle_flag = (detected != 0U) ? 1U : 0U;
}

void Track_Update(void)
{
  const LineSensor_State_t *ls = LineSensor_GetState();
  uint8_t link_ok = TrackUart_IsOnline();
  uint32_t now = HAL_GetTick();
  Track_Directive_t dir;
  int32_t applied_wz = 0;

  const YahboomMotor_Stats_t *v3_mot = YahboomMotor_GetStats();
  uint32_t v3_i;
  g_track_v3.mask = ls->mask;
  g_track_v3.cp = s_ctx.cp_count;
  g_track_v3.cp35_passed = s_ctx.cp35_passed;
  g_track_v3.cp35_blank = s_ctx.cp35_blank;
  g_track_v3.cp35_junction_cnt = s_ctx.cp35_junction_cnt;
  g_track_v3.cp35_bar_cnt = s_ctx.cp35_bar_cnt;
  g_track_v3.exit_dir = s_ctx.exit_dir;
  g_track_v3.link_ok = link_ok;
  g_track_v3.enc_online = v3_mot->enc_online;
  for (v3_i = 0U; v3_i < 4U; ++v3_i)
    g_track_v3.enc_total[v3_i] = v3_mot->enc_total[v3_i];
  /* 每拍先撤销“直道学习中”诊断标志；仅当本拍走到正常直道追踪路径且满足门控时重新置位 */
  WheelTrim_Adapt(0U, 0);
  if (!link_ok && !s_ctx.status.work_fault) cp1_bias_reset();

  s_ctx.status.mask             = ls->mask;
  s_ctx.status.link_ok          = link_ok;
  s_ctx.status.checkpoint_count = s_ctx.cp_count;
  s_ctx.status.route_phase      = s_ctx.phase;
  s_ctx.status.cp35_passed      = s_ctx.cp35_passed;
  s_ctx.status.exit_dir         = s_ctx.exit_dir;

  if (s_ctx.enabled == 0U)
  {
    s_ctx.status.state = TRACK_STATE_STOPPED;
    return;
  }

  if (g_wheels.fault || Offline_KeyStop()) { motor_stop_all(); s_ctx.status.state=TRACK_STATE_STOPPED; return; }

  if (s_ctx.status.work_fault)
  {
    motor_stop_all();
    s_ctx.status.state = TRACK_STATE_STOPPED;
    return;
  }

  /* 1. 串口循迹链路断开：立即安全停轮 */
  if (link_ok == 0U)
  {
    if(g_wheels.started) WheelFeedback_Trip(4U,0U);
    if (s_ctx.depart_straight)
    {
      g_depart.stage = 5U;
      work_missed(5U);
      return;
    }
    if (s_work.pending) { work_missed(3U); return; }
    s_work.clean = 0U;
    s_ctx.status.state   = TRACK_STATE_NO_LINK;
    s_ctx.status.lost_ms = 0U;
    motor_stop_all();
    return;
  }

  /* 更新 USART6 三轮自标定里程计（直接读后台缓存，零阻塞） */
  odo_update();

  /* 2. 起点框 8 路全亮(0xFF) 发车门控：静止等待 1.5s，确认 8 路全亮 200ms 后发车 */
  if (s_ctx.phase == TRACK_ROUTE_ARMING)
  {
    uint32_t wait_ms = (uint32_t)(now - s_ctx.phase_start_ms);

    motor_stop_all();
    s_ctx.status.state = TRACK_STATE_WAIT;

    if (wait_ms >= TRACK_STARTUP_WAIT_MS)
    {
      if (ls->all_black != 0U && Offline_AllowStart() && WheelFeedback_Quiet())
      {
        if (s_ctx.arm_allblack_cnt < 255U)
        {
          s_ctx.arm_allblack_cnt++;
        }
        if (s_ctx.arm_allblack_cnt >= TRACK_ARM_ALLBLACK_FRAMES)
        {
          /* Fast launch: driver is already configured and streaming fresh quiet $MAll frames.
             Skip redundant second reconfigure/requalify dance while preserving full safety guards. */
          if(!Offline_AllowStart() || Offline_KeyStop() || !WheelFeedback_Quiet())return;
          WheelFeedback_Start(now);
          g_launch_requalifying=0U;
          odo_reset_all();
          s_ctx.leave_single_cnt = 0U;
          route_enter_phase(TRACK_ROUTE_LEAVE_START_BOX, now);
        }
      }
      else
      {
        s_ctx.arm_allblack_cnt = 0U;
      }
    }
    s_ctx.status.route_phase = s_ctx.phase;
    return;
  }

  /* 2.5 检查点/铝架主动反接点刹 + 原地停稳（普通横杠 1.0 s，中央铝架 2.0 s） */
  if (s_ctx.cp_pause_active != 0U)
  {
    uint32_t pause_ms       = (uint32_t)(now - s_ctx.cp_pause_start_ms);
    uint32_t brake_limit_ms = (s_ctx.odo_valid != 0U)
                              ? (uint32_t)TRACK_CP_BRAKE_PULSE_MS
                              : (uint32_t)TRACK_CP_BRAKE_FALLBACK_MS;
    uint32_t total_pause_ms = (uint32_t)TRACK_CP_BRAKE_DEAD_MS + brake_limit_ms + s_ctx.cp_pause_duration_ms;

    if (pause_ms < TRACK_CP_BRAKE_DEAD_MS)
    {
      /* 30 ms 过零消能死区 */
      motor_stop_all();
      s_ctx.status.state = TRACK_STATE_WAIT;
      return;
    }
    else if ((s_ctx.cp_brake_done == 0U) &&
             (pause_ms < (TRACK_CP_BRAKE_DEAD_MS + brake_limit_ms)))
    {
      /* 仅在收到新 $MAll 帧(enc_fresh==1)且实测前进脉冲 <= 1 时立刻切断反接刹车，
       * 绝不被无新帧的 10ms 空拍提前取消刹车，同时也绝不倒车；并叠加物理航向阻尼防甩尾！ */
      if ((s_ctx.odo_valid != 0U) &&
          (s_ctx.enc_fresh != 0U) &&
          (pause_ms >= TRACK_CP_BRAKE_DEAD_MS) &&
          (s_ctx.last_d_fwd <= 1))
      {
        s_ctx.cp_brake_done = 1U;
        motor_stop_all();
      }
      else
      {
        int32_t base_brk = (s_ctx.odo_valid != 0U)
                           ? (int32_t)TRACK_CP_BRAKE_PWM
                           : (int32_t)TRACK_CP_BRAKE_FALLBACK_PWM;
        int32_t yaw_damp = (s_ctx.odo_valid != 0U)
                           ? clamp_i32((s_ctx.yaw_rate_filt * 24) / 100, -160, 160) : 0;
        int32_t bl = base_brk - yaw_damp;
        int32_t br = base_brk + yaw_damp;
        (void)YahboomMotor_SetPwm4(bl, br, bl, br);
        s_ctx.status.left_speed  = (int16_t)bl;
        s_ctx.status.right_speed = (int16_t)br;
      }
      s_ctx.status.state = TRACK_STATE_WAIT;
      return;
    }
    else if (pause_ms < total_pause_ms)
    {
      if (s_ctx.status.work_id) s_ctx.status.work_state = WORK_STOPPED;
      s_ctx.cp_brake_done = 1U;
      motor_stop_all();
      s_ctx.status.state = TRACK_STATE_WAIT;
      return;
    }

    /* Original V4 stop/braking timing is finished. At CP1 and CP2 only,
     * extend the pause until the mission has explicit ownership and all
     * four fresh encoders prove standstill. CP2 may not auto-depart. */
    if (s_ctx.status.work_id==1U || s_ctx.status.work_id==2U) {
      uint8_t cp=s_ctx.status.work_id;
      if(!g_station_wait){
        motor_stop_all();
        s_ctx.status.work_state=WORK_STOPPED;
        s_ctx.status.state=TRACK_STATE_WAIT;
        if(WheelFeedback_Stationary()){
          g_station_wait=cp;
          if(cp==2U){s_cp2_align_ticks=0;g_cp2_align_mm=0;s_cp2_align_settling=0U;}
        }
        else if(pause_ms>total_pause_ms+2500U){
          unsigned i; uint32_t missing=(~g_wheels.motion_mask)&15U;
          for(i=0;i<4U;i++)if(missing&(1U<<i))break;
          if(i<4U)WheelFeedback_Trip(2U,i+1U);
          else WheelFeedback_Trip(7U,0U);
        }
        return;
      }
      /* CP2 visual-servoing chassis alignment: allow bounded low-speed forward/backward
         positioning while the arm stays safely at home height perpendicular to track. */
      if(cp==2U && g_cp2_align_active){
        int32_t cmd=(int32_t)s_cp2_align_cmd;
        if(s_ctx.enc_fresh){
          s_cp2_align_ticks += s_ctx.last_d_fwd;
          g_cp2_align_mm = odo_ticks_to_mm(s_cp2_align_ticks);
        }
        if((cmd>0 && g_cp2_align_mm>=TRACK_CP2_ALIGN_MAX_MM) ||
           (cmd<0 && g_cp2_align_mm<=-TRACK_CP2_ALIGN_MAX_MM)){
          cmd=0;
        }
        s_ctx.status.work_state=WORK_STOPPED;
        if(cmd==0){
          motor_stop_all();
          s_ctx.status.state=TRACK_STATE_WAIT;
        }else if(cmd>0){
          int32_t wz=0,l,r;
          int16_t raw_err=0;
          if(ls->is_single_line && !ls->all_black &&
             LineSensor_SelectError(ls,LINE_TRACK_CENTER,s_ctx.last_err,&raw_err)){
            wz=clamp_i32((int32_t)raw_err*(int32_t)TRACK_CP2_ALIGN_LINE_KP,
                         -(int32_t)TRACK_CP2_ALIGN_LINE_MAX,(int32_t)TRACK_CP2_ALIGN_LINE_MAX);
          }
          l=cmd+wz; r=cmd-wz;
          if(wz==0) WheelTrim_StraightHold(&l,&r,s_ctx.yaw_rate_filt,s_ctx.odo_valid);
          motor_drive4_ex(l,r,l,r,(int32_t)TRACK_SPEED_SLEW);
          s_ctx.status.state=TRACK_STATE_LINE;
          s_ctx.status.turn=(int16_t)wz;
          s_ctx.status.motion=motion_from_wz(wz);
        }else{
          int32_t corr=(s_ctx.odo_valid!=0U)
                       ? clamp_i32((s_ctx.yaw_rate_filt*35)/100,-70,70) : 0;
          int32_t l=cmd-corr, r=cmd+corr;
          motor_drive4_ex(l,r,l,r,(int32_t)TRACK_SPEED_SLEW);
          s_ctx.status.state=TRACK_STATE_LINE;
          s_ctx.status.turn=0;
          s_ctx.status.motion=TRACK_MOTION_STRAIGHT;
        }
        return;
      }
      motor_stop_all();
      s_ctx.status.work_state=WORK_STOPPED;
      s_ctx.status.state=TRACK_STATE_WAIT;
      if(cp==2U && s_cp2_align_settling){
        if(s_ctx.enc_fresh){
          s_cp2_align_ticks += s_ctx.last_d_fwd;
          g_cp2_align_mm = odo_ticks_to_mm(s_cp2_align_ticks);
        }
        if(WheelFeedback_Stationary()) s_cp2_align_settling=0U;
        else if((uint32_t)(now-s_cp2_align_end_ms)>1500U){WheelFeedback_Trip(1U,0U);return;}
        return;
      }
      if(!WheelFeedback_Stationary()){WheelFeedback_Trip(1U,0U);return;}
      if(cp!=1U || !station_release)return;
      g_station_wait=0U; station_release=0U;
      WheelFeedback_NewLeg();
    }
    s_ctx.cp_pause_active = 0U;
    s_ctx.cp_brake_done   = 0U;
    s_ctx.last_cp_ms      = now;
    s_ctx.cp_dist_ticks   = 0;
    route_enter_phase(s_ctx.cp_pause_next_phase, now);

    if (s_ctx.phase == TRACK_ROUTE_FINISHED)
    {
      s_ctx.park_stop_pending = 0U;
      motor_stop_all();
      s_ctx.status.state = TRACK_STATE_STOPPED;
      return;
    }

    if (s_ctx.phase != TRACK_ROUTE_EXIT_TURN_RIGHT)
    {
      g_depart.stage = 2U;
      g_depart.tx_start = YahboomMotor_GetStats()->tx_frames;
      g_depart.seq = TrackUart_GetStats()->rx_frames;
      s_ctx.depart_straight = 1U;
      s_ctx.depart_start_ms = now;
    }
  }

  /* 终点停车位已到达：永久锁停四轮直到复位 */
  if (s_ctx.phase == TRACK_ROUTE_FINISHED)
  {
    motor_stop_all();
    s_ctx.status.state = TRACK_STATE_STOPPED;
    return;
  }

  /* 3. 运行里程计+拓扑状态机 */
  route_step(ls, now, &dir);
  s_ctx.status.checkpoint_count = s_ctx.cp_count;
  s_ctx.status.route_phase      = s_ctx.phase;
  s_ctx.status.cp35_passed      = s_ctx.cp35_passed;
  s_ctx.status.exit_dir         = s_ctx.exit_dir;

  if (s_ctx.cp_pause_active != 0U)
  {
    s_ctx.status.state = TRACK_STATE_WAIT;
    return;
  }

  if (s_ctx.status.work_fault) return;
  if (s_ctx.status.work_state == WORK_CAPTURE)
  {
    s_ctx.status.state = TRACK_STATE_WAIT;
    return;
  }

#if TRACK_ENABLE_POST_CP2
  /* 3.2 中间直道 VL53L0X 实时避障点刹 + 停等（仅 CP3 之后 ~ CP4 之前有效，距离恢复大于设定值立即继续前进！） */
  if (s_ctx.gate_hold_active != 0U)
  {
    uint32_t hold_ms        = (uint32_t)(now - s_ctx.gate_hold_start_ms);
    uint32_t brake_limit_ms = (s_ctx.odo_valid != 0U)
                              ? (uint32_t)TRACK_CP_BRAKE_PULSE_MS
                              : (uint32_t)TRACK_CP_BRAKE_FALLBACK_MS;

    if (hold_ms < TRACK_CP_BRAKE_DEAD_MS)
    {
      motor_stop_all();
    }
    else if ((s_ctx.gate_brake_done == 0U) &&
             (hold_ms < (TRACK_CP_BRAKE_DEAD_MS + brake_limit_ms)))
    {
      if ((s_ctx.odo_valid != 0U) &&
          (s_ctx.enc_fresh != 0U) &&
          (hold_ms >= (TRACK_CP_BRAKE_DEAD_MS + 20U)) &&
          (s_ctx.last_d_fwd <= 1))
      {
        s_ctx.gate_brake_done = 1U;
        motor_stop_all();
      }
      else
      {
        int32_t base_brk = (s_ctx.odo_valid != 0U)
                           ? (int32_t)TRACK_CP_BRAKE_PWM
                           : (int32_t)TRACK_CP_BRAKE_FALLBACK_PWM;
        int32_t yaw_damp = (s_ctx.odo_valid != 0U)
                           ? clamp_i32((s_ctx.yaw_rate_filt * 24) / 100, -160, 160) : 0;
        int32_t bl = base_brk - yaw_damp;
        int32_t br = base_brk + yaw_damp;
        (void)YahboomMotor_SetPwm4(bl, br, bl, br);
        s_ctx.status.left_speed  = (int16_t)bl;
        s_ctx.status.right_speed = (int16_t)br;
      }
    }
    else
    {
      s_ctx.gate_brake_done = 1U;
      motor_stop_all();
    }
    s_ctx.status.state = TRACK_STATE_WAIT;
    return;
  }
#endif /* TRACK_ENABLE_POST_CP2 */

  /* 3.5 路由层直接差速接管（脱离起点框直行 / CP3 闭环转角右转） */
  if (dir.override_drive != 0U)
  {
    int32_t l = dir.override_left;
    int32_t r = dir.override_right;

    /* V4：离站/脱离起点框等左右同速开环直行叠加轮差航向阻尼；转弯差速与工作点捕捉(work_speed)不介入 */
    if ((dir.work_speed == 0U) && (l == r))
    {
      WheelTrim_StraightHold(&l, &r, s_ctx.yaw_rate_filt, s_ctx.odo_valid);
    }
    applied_wz = (l - r) / 2;

    s_ctx.lost_ms            = 0U;
    s_ctx.status.lost_ms     = 0U;
    s_ctx.status.state       = TRACK_STATE_LINE;
    s_ctx.was_lost           = 0U;
    s_ctx.bar_hold_active    = 0U;
    motor_drive4_ex(l, r, l, r, dir.override_slew);
    s_ctx.status.turn        = (int16_t)applied_wz;
    s_ctx.status.motion      = motion_from_wz(applied_wz);
    s_ctx.status.hold_active = 1U;
    return;
  }

  /* 4. 情况 A：全白丢线 -> 有限时长安全寻线（超 2.5 s 自动停轮） */
  if (ls->line_lost != 0U)
  {
    int8_t search_dir;

    s_ctx.lost_ms        += TRACK_LOOP_MS;
    s_ctx.status.lost_ms  = s_ctx.lost_ms;
    s_ctx.status.state    = TRACK_STATE_LOST;
    s_ctx.was_lost        = 1U;
    s_ctx.bar_hold_active = 0U;

    if (s_ctx.lost_ms >= TRACK_LOST_STOP_MS)
    {
      motor_stop_all();
      s_ctx.status.state = TRACK_STATE_LOST;
      return;
    }

    search_dir = (dir.preferred_lost_dir != 0) ? dir.preferred_lost_dir : s_ctx.last_dir;
    if (search_dir > 0)
    {
      int32_t l = (int32_t)TRACK_LOST_OUTER_SPEED;
      int32_t r = -(int32_t)TRACK_LOST_INNER_REV;
      applied_wz = (l - r) / 2;
      motor_drive4(l, r, l, r);
      s_ctx.status.turn        = (int16_t)applied_wz;
      s_ctx.status.motion      = TRACK_MOTION_RIGHT;
      s_ctx.status.hold_active = 1U;
    }
    else if (search_dir < 0)
    {
      int32_t l = -(int32_t)TRACK_LOST_INNER_REV;
      int32_t r = (int32_t)TRACK_LOST_OUTER_SPEED;
      applied_wz = (l - r) / 2;
      motor_drive4(l, r, l, r);
      s_ctx.status.turn        = (int16_t)applied_wz;
      s_ctx.status.motion      = TRACK_MOTION_LEFT;
      s_ctx.status.hold_active = 1U;
    }
    else
    {
      int32_t hl = 450;
      int32_t hr = 450;

      WheelTrim_StraightHold(&hl, &hr, s_ctx.yaw_rate_filt, s_ctx.odo_valid);
      motor_drive4(hl, hr, hl, hr);
      s_ctx.status.turn        = 0;
      s_ctx.status.motion      = TRACK_MOTION_STRAIGHT;
      s_ctx.status.hold_active = 1U;
    }

    route_update_turn_topology(applied_wz, now);
    return;
  }

  /* 5. 情况 B：正常检测到黑线 */
  s_ctx.lost_ms        = 0U;
  s_ctx.status.lost_ms = 0U;
  s_ctx.status.state   = TRACK_STATE_LINE;

  if (dir.force_straight != 0U)
  {
    int32_t hl = (int32_t)TRACK_BAR_HOLD_SPEED;
    int32_t hr = (int32_t)TRACK_BAR_HOLD_SPEED;

    s_ctx.bar_hold_active = 0U;
    WheelTrim_StraightHold(&hl, &hr, s_ctx.yaw_rate_filt, s_ctx.odo_valid);
    motor_drive4(hl, hr, hl, hr);
    s_ctx.status.error       = 0;
    s_ctx.status.turn        = 0;
    s_ctx.status.motion      = TRACK_MOTION_STRAIGHT;
    s_ctx.status.hold_active = 1U;
    return;
  }

  if (dir.allow_bar_hold != 0U)
  {
    if ((s_ctx.bar_hold_active == 0U) && (ls->all_black != 0U))
    {
      s_ctx.bar_hold_active   = 1U;
      s_ctx.bar_hold_start_ms = now;
      pid_reset();
    }
    if (s_ctx.bar_hold_active != 0U)
    {
      if ((ls->active_count <= 6U) ||
          ((uint32_t)(now - s_ctx.bar_hold_start_ms) >= TRACK_BAR_HOLD_MAX_MS))
      {
        s_ctx.bar_hold_active = 0U;
        pid_reset();
      }
      else
      {
        int32_t hl = (int32_t)TRACK_BAR_HOLD_SPEED;
        int32_t hr = (int32_t)TRACK_BAR_HOLD_SPEED;

        WheelTrim_StraightHold(&hl, &hr, s_ctx.yaw_rate_filt, s_ctx.odo_valid);
        motor_drive4(hl, hr, hl, hr);
        s_ctx.status.error       = 0;
        s_ctx.status.turn        = 0;
        s_ctx.status.motion      = TRACK_MOTION_STRAIGHT;
        s_ctx.status.hold_active = 1U;
        return;
      }
    }
  }
  else
  {
    s_ctx.bar_hold_active = 0U;
  }

  /* 5.3 防抖分段 PD + 编码器稳速补偿 */
  {
    int16_t raw_err = 0;
    int32_t eff_err;
    int32_t cruise_base;
    int32_t vx;
    int32_t fl;
    int32_t fr;
    int32_t rl;
    int32_t rr;

    if (LineSensor_SelectError(ls, dir.track_mode, s_ctx.last_err, &raw_err) == 0U)
    {
      return;
    }

    eff_err = clamp_i32((int32_t)raw_err, -35, 35);
    s_ctx.status.error = (int16_t)eff_err;

    if (s_ctx.was_lost != 0U)
    {
      s_ctx.was_lost          = 0U;
      s_ctx.err_filt_x10      = eff_err * 10;
      s_ctx.prev_err_filt_x10 = eff_err * 10;
      s_ctx.pid_out          /= 2;   /* 衰减丢线残留转向，消除扫回轨迹时的反向甩尾 */
    }
    s_ctx.last_err = raw_err;

    if (eff_err > (int32_t)TRACK_ERROR_DEADZONE)
    {
      s_ctx.last_dir = 1;
    }
    else if (eff_err < -(int32_t)TRACK_ERROR_DEADZONE)
    {
      s_ctx.last_dir = -1;
    }

    if (!dir.work_speed) odo_update_vel_trim(dir.target_mms, eff_err);

    applied_wz  = pid_step(eff_err, dir.approach_align);
    /* V4：仅在“居中 + 单线 + 编码器在线 + 无堵转 + 小误差小转向”的直道稳态
     * （含 560/480‰ 巡航直道与 240~300‰ 工作点慢速直道），用滤波后的循迹误差
     * 缓慢学习右前轮残余补偿；弯道/压杠/宽线等门控不满足时冻结，不改动 PD 输出。 */
    {
      uint8_t trim_allow = ((dir.track_mode == LINE_TRACK_CENTER) &&
                            (ls->is_single_line != 0U) &&
                            (s_ctx.odo_valid != 0U) &&
                            (s_ctx.stall_ms == 0U) &&
                            (abs_i32(eff_err) <= (int32_t)WHEEL_TRIM_ADAPT_ERR_GATE) &&
                            (abs_i32(applied_wz) <= (int32_t)WHEEL_TRIM_ADAPT_WZ_GATE)) ? 1U : 0U;

      WheelTrim_Adapt(trim_allow, s_ctx.err_filt_x10);
    }
    /* 进站使用独立开环基准，避免 320 下限及巡航积分把 240 抬高。 */
    cruise_base = dir.work_speed ? dir.base_speed :
                  clamp_i32(dir.base_speed + (int32_t)s_ctx.vel_trim, 320, 740);
    {
      int32_t err_load  = (abs_i32(eff_err) * 100) / 35;
      int32_t wz_load   = (abs_i32(applied_wz) * 100) / (int32_t)TRACK_TURN_MAX;
      int32_t turn_load = (err_load > wz_load) ? err_load : wz_load;
      int32_t slow_load = (turn_load > 25) ? ((turn_load - 25) * 100) / 75 : 0;

      vx = cruise_base - ((int32_t)TRACK_TURN_SLOWDOWN * slow_load) / 100;
      vx = clamp_i32(vx, (int32_t)TRACK_VX_MIN, cruise_base);
    }

    /* 延长纠偏窗口时，CP1 前的普通单线纠偏不令内侧轮反转。 */
    if (s_ctx.phase == TRACK_ROUTE_START_TO_LTURN && s_ctx.cp_count == 0U && ls->is_single_line)
      applied_wz = clamp_i32(applied_wz, -vx, vx);
    Track_MecanumMix(vx, 0, applied_wz, &fl, &fr, &rl, &rr);
    motor_drive4_ex(fl, fr, rl, rr, dir.slew_step);

    s_ctx.status.turn        = (int16_t)applied_wz;
    s_ctx.status.motion      = motion_from_wz(applied_wz);
    s_ctx.status.hold_active = 0U;

    route_update_turn_topology(applied_wz, now);
  }
}

const Track_Status_t *Track_GetStatus(void)
{
  return &s_ctx.status;
}
