#pragma once
#include <Arduino.h>
#include <math.h>
#include <stdint.h>

/* ======================== 1. MCD 坐标系与关节标定（现场 1 分钟对齐区） ======================== */
/* 场地局部坐标系定义：X=0 为起点中心线，Y=0 为通道①中间直道中心线，+X 向右，+Y 向上，θ=0°朝+X、逆时针为正 */
static constexpr int32_t MCD_ORIGIN_X            = 0;     /* MCD 世界坐标 X 偏置 (mm) */
static constexpr int32_t MCD_ORIGIN_Y            = 0;     /* MCD 世界坐标 Y 偏置 (mm) */
static constexpr int32_t MCD_THETA_OFFSET        = 0;     /* MCD 航向角整体偏置 (deg) */
static constexpr int8_t  MCD_X_SIGN              = 1;     /* X 轴方向 (+1 或 -1) */
static constexpr int8_t  MCD_Y_SIGN              = 1;     /* Y 轴方向 (+1 或 -1) */
static constexpr int8_t  MCD_THETA_SIGN          = 1;     /* θ 旋转方向 (+1=逆时针为正, -1=顺时针为正) */
static constexpr uint8_t MCD_SWAP_XY             = 0;     /* 1=交换输出 X 与 Y */

/* 关节初始姿态与方向（用户确认：MCD 初始姿态 Base=0°, Bigarm=90°, Smallarm=0°，底座正值逆时针） */
static constexpr float   MCD_BASE_INIT_DEG       = 0.0f;
static constexpr float   MCD_BASE_SIGN           = -1.0f; /* STM32 +90°=右(CW), -90°=左(CCW) -> 取反使正值逆时针 */
static constexpr float   MCD_BIGARM_INIT_DEG     = 90.0f;
static constexpr float   MCD_BIGARM_SIGN         = -1.0f; /* STM32 low_deg 0°竖直向上、前伸为正 -> 前伸时 MCD 从90°减小 */
static constexpr float   MCD_SMALLARM_INIT_DEG   = 0.0f;
static constexpr float   MCD_SMALLARM_SIGN       = 1.0f;  /* STM32 high_deg 初始90°水平 -> delta=(high_deg-90) */
static constexpr uint8_t MCD_SMALLARM_RELATIVE   = 0;     /* 0=平行四边形绝对角(high-90), 1=相对大臂夹角(high-90-low) */

/* 夹爪 0/1 开关映射 */
static constexpr int32_t MCD_GRIP_CLOSE_THRESH   = 55;    /* grip_deg <= 55° 判为夹紧 */
static constexpr int32_t MCD_GRIP_OPEN_VAL       = 0;
static constexpr int32_t MCD_GRIP_CLOSED_VAL     = 1;

/* 机械臂虚拟平滑插值速度（匹配实车 Emm_V5.0 4.5:1 减速比真实转速） */
static constexpr float   MCD_BASE_SLEW_DPS       = 56.0f; /* 42 rpm / 4.5 = 56 deg/s */
static constexpr float   MCD_ARM_SLEW_DPS        = 40.0f; /* 30 rpm / 4.5 = 40 deg/s */

/* ======================== 2. 通道①场地几何参数（总长 8085mm，与设计说明书一致） ======================== */
static constexpr float   TRK_R                   = 300.0f;
static constexpr float   TRK_ARC90               = 471.2389f; /* pi/2 * 300 */
static constexpr float   TRK_L_START_CP1         = 500.0f;
static constexpr float   TRK_L_CP1_T1            = 250.0f;
static constexpr float   TRK_L_T1_CP2            = 540.0f;    /* CP1->CP2 = 250 + 471.24 + 540 = 1261.24mm */
static constexpr float   TRK_L_CP2_T2            = 260.0f;
static constexpr float   TRK_L_T2_CP3            = 250.0f;
static constexpr float   TRK_L_CENTER            = 2600.0f;   /* 通道① 中间直道 2600mm */
static constexpr float   TRK_L_CP35_T3           = 250.0f;
static constexpr float   TRK_L_T3_CP4            = 260.0f;
static constexpr float   TRK_L_CP4_T4            = 540.0f;
static constexpr float   TRK_L_T4_PARK           = 750.0f;

/* 累计关键里程节点 (mm) */
static constexpr float   S_START                 = 0.0f;
static constexpr float   S_CP1                   = TRK_L_START_CP1;
static constexpr float   S_T1_IN                 = S_CP1 + TRK_L_CP1_T1;
static constexpr float   S_T1_OUT                = S_T1_IN + TRK_ARC90;
static constexpr float   S_CP2                   = S_T1_OUT + TRK_L_T1_CP2;
static constexpr float   S_T2_IN                 = S_CP2 + TRK_L_CP2_T2;
static constexpr float   S_T2_OUT                = S_T2_IN + TRK_ARC90;
static constexpr float   S_CP3                   = S_T2_OUT + TRK_L_T2_CP3;
static constexpr float   S_CP35                  = S_CP3 + TRK_L_CENTER;
static constexpr float   S_T3_IN                 = S_CP35 + TRK_L_CP35_T3;
static constexpr float   S_T3_OUT                = S_T3_IN + TRK_ARC90;
static constexpr float   S_CP4                   = S_T3_OUT + TRK_L_T3_CP4;
static constexpr float   S_T4_IN                 = S_CP4 + TRK_L_CP4_T4;
static constexpr float   S_T4_OUT                = S_T4_IN + TRK_ARC90;
static constexpr float   S_PARK                  = S_T4_OUT + TRK_L_T4_PARK;

/* 28 字节小端报文结构，严格对齐 MCD 外部信号 (7) 顺序 */
struct __attribute__((packed)) McdPacket {
  int32_t base_deg;
  int32_t bigarm_deg;
  int32_t smallarm_deg;
  int32_t gripper;
  int32_t x_mm;
  int32_t y_mm;
  int32_t theta_deg;
};
static_assert(sizeof(McdPacket) == 28, "McdPacket must be 28 bytes");

struct McdTwinInput {
  bool    online;
  int32_t car_mode;
  int32_t state;
  int32_t align_mm;
  int32_t fwd_mm;
  int32_t yaw_deg;
  int32_t low_deg;
  int32_t high_deg;
  int32_t grip_deg;
};

class McdTwinSolver {
public:
  McdPacket pkt = {0, 90, 0, 0, 0, 0, 0};

  void reset() {
    s_mm_       = 0.0f;
    has_odo_    = false;
    prev_fwd_   = 0;
    last_ms_    = 0;
    cur_base_   = 0.0f;
    cur_low_    = 0.0f;
    cur_high_   = 90.0f;
    evalPose(1, 0.0f);
    packAngles(90);
  }

  void update(uint32_t now, const McdTwinInput &in) {
    float dt = (last_ms_ == 0) ? 0.05f : ((float)(now - last_ms_) * 0.001f);
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.25f)  dt = 0.25f;
    last_ms_ = now;

    if (!in.online) {
      has_odo_ = false;
      return;
    }

    int32_t dfwd = 0;
    if (has_odo_) {
      dfwd = in.fwd_mm - prev_fwd_;
      if (dfwd < -400 || dfwd > 400) dfwd = 0; /* 防 STM32 复位瞬间里程跳变 */
    } else {
      has_odo_ = true;
    }
    prev_fwd_ = in.fwd_mm;

    /* 1. 轨道弧长推进 + 站点平滑锚定（消除麦轮打滑累积漂移） */
    int32_t st = in.state;
    if (st == 0 || st == 1) {
      s_mm_ = S_START;
    } else if (st >= 4 && st <= 7) {
      s_mm_ = approach(s_mm_, S_CP1, 180.0f * dt);
    } else if (st == 11 || st == 12) {
      s_mm_ = approach(s_mm_, S_CP2, 180.0f * dt);
    } else if (st == 13 || st == 14) {
      /* CP2 视觉对正与抓取：直接锁定在 S_CP2 + 实测 align_mm */
      s_mm_ = approach(s_mm_, S_CP2 + (float)in.align_mm, 320.0f * dt);
    } else if (st == 17) {
      s_mm_ = approach(s_mm_, S_CP3, 220.0f * dt);
    } else if (st == 20) {
      s_mm_ = approach(s_mm_, S_CP35, 220.0f * dt);
    } else if (st == 23 || st == 24) {
      s_mm_ = approach(s_mm_, S_CP4, 220.0f * dt);
    } else if (st == 27 || st == 28) {
      s_mm_ = approach(s_mm_, S_PARK, 220.0f * dt);
    } else if (st != 99) {
      s_mm_ += (float)dfwd;
    }

    if (s_mm_ < S_START) s_mm_ = S_START;
    if (s_mm_ > S_PARK)  s_mm_ = S_PARK;

    /* 2. 机械臂目标角按实车角速度平滑追随 */
    cur_base_ = approach(cur_base_, (float)in.yaw_deg,  MCD_BASE_SLEW_DPS * dt);
    cur_low_  = approach(cur_low_,  (float)in.low_deg,  MCD_ARM_SLEW_DPS  * dt);
    cur_high_ = approach(cur_high_, (float)in.high_deg, MCD_ARM_SLEW_DPS  * dt);

    evalPose(in.car_mode, s_mm_);
    packAngles(in.grip_deg);
  }

private:
  float    s_mm_     = 0.0f;
  bool     has_odo_  = false;
  int32_t  prev_fwd_ = 0;
  uint32_t last_ms_  = 0;
  float    cur_base_ = 0.0f;
  float    cur_low_  = 0.0f;
  float    cur_high_ = 90.0f;

  static float approach(float cur, float tgt, float max_step) {
    float d = tgt - cur;
    if (d >  max_step) return cur + max_step;
    if (d < -max_step) return cur - max_step;
    return tgt;
  }

  static int32_t roundI32(float v) {
    return (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
  }

  void evalPose(int32_t car_mode, float s) {
    /* 先按小车 1（上方产线）计算局部 (lx, ly, lth) */
    const float y_top = TRK_R + TRK_L_T1_CP2 + TRK_L_CP2_T2 + TRK_R; /* 1400mm */
    const float x_t1  = TRK_L_START_CP1 + TRK_L_CP1_T1;              /* 750mm */
    const float x_v1  = x_t1 + TRK_R;                                /* 1050mm */
    const float x_t2c = x_v1 + TRK_R;                                /* 1350mm */
    const float x_cp3 = x_t2c + TRK_L_T2_CP3;                        /* 1600mm */
    const float x_cp35= x_cp3 + TRK_L_CENTER;                        /* 4200mm */
    const float x_t3c = x_cp35 + TRK_L_CP35_T3;                      /* 4450mm */
    const float x_v2  = x_t3c + TRK_R;                               /* 4750mm */
    const float x_t4c = x_v2 + TRK_R;                                /* 5050mm */

    float lx = 0.0f, ly = y_top, lth = 0.0f;
    if (s <= S_T1_IN) {
      lx = s; ly = y_top; lth = 0.0f;
    } else if (s <= S_T1_OUT) {
      float a = (s - S_T1_IN) / TRK_R; /* 0 -> pi/2, CW */
      lx = x_t1 + TRK_R * sinf(a);
      ly = (y_top - TRK_R) + TRK_R * cosf(a);
      lth = -a * 57.2957795f;
    } else if (s <= S_T2_IN) {
      lx = x_v1;
      ly = (y_top - TRK_R) - (s - S_T1_OUT);
      lth = -90.0f;
    } else if (s <= S_T2_OUT) {
      float a = (s - S_T2_IN) / TRK_R; /* 0 -> pi/2, CCW */
      lx = x_t2c - TRK_R * cosf(a);
      ly = TRK_R - TRK_R * sinf(a);
      lth = -90.0f + a * 57.2957795f;
    } else if (s <= S_T3_IN) {
      lx = x_t2c + (s - S_T2_OUT);
      ly = 0.0f;
      lth = 0.0f;
    } else if (s <= S_T3_OUT) {
      float a = (s - S_T3_IN) / TRK_R; /* 0 -> pi/2, CCW */
      lx = x_t3c + TRK_R * sinf(a);
      ly = TRK_R - TRK_R * cosf(a);
      lth = a * 57.2957795f;
    } else if (s <= S_T4_IN) {
      lx = x_v2;
      ly = TRK_R + (s - S_T3_OUT);
      lth = 90.0f;
    } else if (s <= S_T4_OUT) {
      float a = (s - S_T4_IN) / TRK_R; /* 0 -> pi/2, CW */
      lx = x_t4c - TRK_R * cosf(a);
      ly = (y_top - TRK_R) + TRK_R * cosf(a);
      lth = 90.0f - a * 57.2957795f;
    } else {
      lx = x_t4c + (s - S_T4_OUT);
      ly = y_top;
      lth = 0.0f;
    }

    /* 小车 2（下方产线）关于 Y=0 完全镜像 */
    if (car_mode == 2) {
      ly  = -ly;
      lth = -lth;
    }

    int32_t out_x = MCD_ORIGIN_X + (int32_t)MCD_X_SIGN * roundI32(lx);
    int32_t out_y = MCD_ORIGIN_Y + (int32_t)MCD_Y_SIGN * roundI32(ly);
    if (MCD_SWAP_XY) {
      int32_t tmp = out_x; out_x = out_y; out_y = tmp;
    }
    pkt.x_mm      = out_x;
    pkt.y_mm      = out_y;
    pkt.theta_deg = MCD_THETA_OFFSET + (int32_t)MCD_THETA_SIGN * roundI32(lth);
  }

  void packAngles(int32_t grip_deg) {
    float small_src = (cur_high_ - 90.0f) - (MCD_SMALLARM_RELATIVE ? cur_low_ : 0.0f);
    pkt.base_deg     = roundI32(MCD_BASE_INIT_DEG     + MCD_BASE_SIGN     * cur_base_);
    pkt.bigarm_deg   = roundI32(MCD_BIGARM_INIT_DEG   + MCD_BIGARM_SIGN   * cur_low_);
    pkt.smallarm_deg = roundI32(MCD_SMALLARM_INIT_DEG + MCD_SMALLARM_SIGN * small_src);
    pkt.gripper      = (grip_deg <= MCD_GRIP_CLOSE_THRESH) ? MCD_GRIP_CLOSED_VAL : MCD_GRIP_OPEN_VAL;
  }
};
