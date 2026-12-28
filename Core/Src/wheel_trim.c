/**
  ******************************************************************************
  * @file    wheel_trim.c
  * @brief   V4 右前轮(M3/FR)慢速补偿与直行稳定实现
  ******************************************************************************
  * 设计约束：
  *   - 不改变引脚、CubeMX 外设配置、状态机流程与三轮编码器里程计（M3 编码器仍不参与）；
  *   - 仍只发送开环 $pwm，绝不发送 $spd；
  *   - 补偿后的右前指令仍限制在 ±CHASSIS_DUTY_MAX，保持原 H 桥/18650 安全包络。
  ******************************************************************************
  */

#include "wheel_trim.h"
#include "yahboom_motor.h"   /* CHASSIS_DUTY_MAX */

static int16_t  s_dyn_trim;      /* 自适应残余补偿量 (‰) */
static int32_t  s_adapt_acc;     /* 误差积分累加器 (x10 误差单位 * 10 ms 控制拍) */
static uint16_t s_adapt_steps;   /* 自适应累计调整次数 */

volatile WheelTrim_Diag_t g_wheel_trim;

static int32_t trim_clamp(int32_t v, int32_t lo, int32_t hi)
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

void WheelTrim_Reset(void)
{
  s_dyn_trim    = 0;
  s_adapt_acc   = 0;
  s_adapt_steps = 0U;

  g_wheel_trim.fr_in        = 0;
  g_wheel_trim.fr_out       = 0;
  g_wheel_trim.static_boost = 0;
  g_wheel_trim.dyn_trim     = 0;
  g_wheel_trim.total_boost  = 0;
  g_wheel_trim.hold_corr    = 0;
  g_wheel_trim.adapt_ok     = 0U;
  g_wheel_trim.reserved     = 0U;
  g_wheel_trim.adapt_steps  = 0U;
  g_wheel_trim.adapt_acc    = 0;
}

/* 右前轮(M3/FR)输出映射：在 slew 限幅之后对最终 PWM 指令叠加补偿。
 * 输入/输出均为逻辑指令(‰, ±CHASSIS_DUTY_MAX)；仅改右前这一路，
 * 不参与混控、转向、斜坡与过零死区逻辑，因此原有运行流程完全不变。 */
int32_t WheelTrim_ApplyFR(int32_t fr_cmd)
{
  int32_t mag    = (fr_cmd >= 0) ? fr_cmd : -fr_cmd;
  int32_t out    = fr_cmd;
  int32_t sboost = 0;
  int32_t tboost = 0;

#if (WHEEL_TRIM_FR_ENABLE != 0U)
  if (mag > 0)
  {
    /* 1) 静态前馈：偏置 + 比例，随 |x| 线性增长；|x| < MIN_CMD 时线性淡入避免零位顿挫 */
    sboost = (int32_t)WHEEL_TRIM_FR_OFFSET +
             ((int32_t)WHEEL_TRIM_FR_GAIN_PERMILLE * mag) / 1000;
    if (sboost > (int32_t)WHEEL_TRIM_FR_BOOST_MAX)
    {
      sboost = (int32_t)WHEEL_TRIM_FR_BOOST_MAX;
    }
    if (mag < (int32_t)WHEEL_TRIM_FR_MIN_CMD)
    {
      sboost = (sboost * mag) / (int32_t)WHEEL_TRIM_FR_MIN_CMD;
    }

    /* 2) 叠加直道残余自适应量，总补偿限制在 [0, BOOST_MAX]：只增不减，绝不把右前轮压得更慢 */
    tboost = trim_clamp(sboost + (int32_t)s_dyn_trim, 0, (int32_t)WHEEL_TRIM_FR_BOOST_MAX);

    /* 3) 前进/后退对称补偿，并保持 ±CHASSIS_DUTY_MAX 硬件安全包络 */
    out = (fr_cmd > 0) ? (fr_cmd + tboost) : (fr_cmd - tboost);
    out = trim_clamp(out, -(int32_t)CHASSIS_DUTY_MAX, (int32_t)CHASSIS_DUTY_MAX);
  }
#endif

  g_wheel_trim.fr_in        = (int16_t)fr_cmd;
  g_wheel_trim.fr_out       = (int16_t)out;
  g_wheel_trim.static_boost = (int16_t)sboost;
  g_wheel_trim.dyn_trim     = s_dyn_trim;
  g_wheel_trim.total_boost  = (int16_t)tboost;
  return out;
}

/* 直道残余自适应：每个 10 ms 控制拍在正常循迹路径调用一次。
 * allow=1 表示当前处于“居中单线、编码器在线、小误差小转向”的直道稳态（含 240~300‰ 进站慢速直道）。
 * 残余右偏（线在左侧，err_filt_x10<0）→ 累加器为正 → 增大右前补偿；
 * 残余左偏（err_filt_x10>0）→ 回收补偿，直到直道稳态误差收敛到死区内。
 * 门控不满足时（弯道/压杠/多簇宽线等）只冻结积分不清累加器，避免量化跳变打断收敛。 */
void WheelTrim_Adapt(uint8_t allow, int32_t err_filt_x10)
{
  int32_t acc_limit;
  int32_t step;

  g_wheel_trim.adapt_ok = ((allow != 0U) && (WHEEL_TRIM_ADAPT_ENABLE != 0U)) ? 1U : 0U;
  if (g_wheel_trim.adapt_ok == 0U)
  {
    return;
  }

  acc_limit = (int32_t)WHEEL_TRIM_ADAPT_DIV * (int32_t)WHEEL_TRIM_ADAPT_STEP_MAX;
  s_adapt_acc = trim_clamp(s_adapt_acc - err_filt_x10, -acc_limit, acc_limit);

  step = s_adapt_acc / (int32_t)WHEEL_TRIM_ADAPT_DIV;
  if (step != 0)
  {
    step = trim_clamp(step, -(int32_t)WHEEL_TRIM_ADAPT_STEP_MAX, (int32_t)WHEEL_TRIM_ADAPT_STEP_MAX);
    s_adapt_acc -= step * (int32_t)WHEEL_TRIM_ADAPT_DIV;
    s_dyn_trim = (int16_t)trim_clamp((int32_t)s_dyn_trim + step,
                                     (int32_t)WHEEL_TRIM_FR_DYN_MIN,
                                     (int32_t)WHEEL_TRIM_FR_DYN_MAX);
    if (s_adapt_steps < 65535U)
    {
      s_adapt_steps++;
    }
  }

  g_wheel_trim.dyn_trim    = s_dyn_trim;
  g_wheel_trim.adapt_acc   = s_adapt_acc;
  g_wheel_trim.adapt_steps = s_adapt_steps;
}

/* 开环直行轮差航向阻尼：仅在左右指令同为正且相等的纯直行段调用。
 * yaw_rate_mms = 三轮编码器轮差角速度（正=左快右慢=向右偏），
 * 修正量 corr > 0 时左减右加（向左回正），恰好抵消右偏趋势。 */
void WheelTrim_StraightHold(int32_t *left, int32_t *right, int32_t yaw_rate_mms, uint8_t odo_valid)
{
#if (WHEEL_TRIM_HOLD_ENABLE != 0U)
  int32_t base;
  int32_t corr;
#endif

  g_wheel_trim.hold_corr = 0;
#if (WHEEL_TRIM_HOLD_ENABLE != 0U)
  if ((left == 0) || (right == 0))
  {
    return;
  }
  if ((*left <= 0) || (*right <= 0) || (*left != *right))
  {
    return;
  }
  base = *left;
  if ((base < (int32_t)WHEEL_TRIM_HOLD_MIN_SPEED) || (odo_valid == 0U))
  {
    return;
  }

  corr = (yaw_rate_mms * (int32_t)WHEEL_TRIM_HOLD_GAIN_PERMILLE) / 100;
  corr = trim_clamp(corr, -(int32_t)WHEEL_TRIM_HOLD_MAX, (int32_t)WHEEL_TRIM_HOLD_MAX);
  if (corr == 0)
  {
    return;
  }

  *left  -= corr;
  *right += corr;
  g_wheel_trim.hold_corr = (int16_t)corr;
#else
  (void)left;
  (void)right;
  (void)yaw_rate_mms;
  (void)odo_valid;
#endif
}
