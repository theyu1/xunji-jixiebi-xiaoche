/**
  ******************************************************************************
  * @file    yahboom_motor.c
  * @brief   亚博智能 4 路编码器电机驱动板（USART6: PC6/PC7, 115200 8N1）实现
  *          - 无锁寄存器发送 $mtype/$deadzone/$upload/$pwm，绝不阻塞主循环或与 RX 撞锁
  *          - 中断环形缓冲实时解析 $MAll:m1,m2,m3,m4# 累计编码器脉冲，为三轮里程计提供零阻塞数据源
  ******************************************************************************
  */

#include "yahboom_motor.h"
#include "wheel_feedback.h"
#include "offline.h"
#include <string.h>

#define YB_UART_RING_SIZE   256U
#define YB_UART_RING_MASK   (YB_UART_RING_SIZE - 1U)

typedef enum
{
  YBP_IDLE = 0,
  YBP_H1,      /* M / m */
  YBP_H2,      /* A / a */
  YBP_H3,      /* L / l */
  YBP_H4,      /* L / l */
  YBP_COLON,   /* : */
  YBP_VAL      /* 4 个有符号整数，以 ',' 分隔，'#' 结尾 */
} YbParseState_t;

static volatile uint8_t  s_ring[YB_UART_RING_SIZE];
static volatile uint16_t s_head;
static volatile uint16_t s_tail;
static uint8_t           s_rx_byte;

static YbParseState_t    s_pstate;
static uint8_t           s_val_idx;
static int8_t            s_val_sign;
static uint32_t          s_val_acc;
static uint8_t           s_val_digits;
static int32_t           s_parsed[4];

static YahboomMotor_Stats_t s_stats;
static uint32_t             s_last_rx_ms;
static uint32_t             s_last_upload_cmd_ms;

/* ============================ 无锁发送与格式化 ============================ */
static int16_t clamp_i16(int32_t v, int32_t lo, int32_t hi)
{
  if (v > hi)
  {
    return (int16_t)hi;
  }
  if (v < lo)
  {
    return (int16_t)lo;
  }
  return (int16_t)v;
}

static int16_t speed_to_yb_pwm(int32_t speed_permille, uint8_t invert)
{
  int32_t val;

  if (speed_permille > CHASSIS_DUTY_MAX)
  {
    speed_permille = CHASSIS_DUTY_MAX;
  }
  else if (speed_permille < -CHASSIS_DUTY_MAX)
  {
    speed_permille = -CHASSIS_DUTY_MAX;
  }

  if (invert != 0U)
  {
    speed_permille = -speed_permille;
  }

  val = (speed_permille * (int32_t)YAHBOOM_MOTOR_PWM_HW_MAX) / (int32_t)CHASSIS_DUTY_MAX;
  return clamp_i16(val, -(int32_t)YAHBOOM_MOTOR_PWM_HW_MAX, (int32_t)YAHBOOM_MOTOR_PWM_HW_MAX);
}

static char *append_str(char *dst, const char *src)
{
  while (*src != '\0')
  {
    *dst++ = *src++;
  }
  return dst;
}

static char *append_i32(char *dst, int32_t v)
{
  char tmp[12];
  uint32_t mag;
  uint32_t n = 0U;

  if (v < 0)
  {
    *dst++ = '-';
    mag = (uint32_t)(-v);
  }
  else
  {
    mag = (uint32_t)v;
  }

  if (mag == 0U)
  {
    *dst++ = '0';
    return dst;
  }

  while (mag > 0U)
  {
    tmp[n++] = (char)('0' + (mag % 10U));
    mag /= 10U;
  }
  while (n > 0U)
  {
    *dst++ = tmp[--n];
  }
  return dst;
}

static HAL_StatusTypeDef uart6_send_bytes(const char *buf, uint16_t len)
{
  uint32_t start = HAL_GetTick();
  uint16_t i;

  /* 硬件 TX/RX 物理独立，直接写 DR 彻底消除 HAL_UART_Transmit 持有 Lock 导致的 RX 丢字节 */
  for (i = 0U; i < len; i++)
  {
    while ((USART6->SR & USART_SR_TXE) == 0U)
    {
      if ((uint32_t)(HAL_GetTick() - start) >= 10U)
      {
        return HAL_TIMEOUT;
      }
    }
    USART6->DR = (uint8_t)buf[i];
  }
  s_stats.tx_frames++;
  return HAL_OK;
}

static HAL_StatusTypeDef uart6_send_str(const char *s)
{
  uint16_t len = (uint16_t)strlen(s);
  return uart6_send_bytes(s, len);
}

/* ============================ USART6 接收自愈与 $MAll 解析 ============================ */
static void yb_clear_errors(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_PEFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_OREFLAG(huart);
}

static void yb_arm_rx(void)
{
  if ((huart6.RxState == HAL_UART_STATE_READY) ||
      ((USART6->CR1 & USART_CR1_RXNEIE) == 0U))
  {
    if (huart6.RxState != HAL_UART_STATE_READY)
    {
      (void)HAL_UART_AbortReceive(&huart6);
    }
    yb_clear_errors(&huart6);
    (void)HAL_UART_Receive_IT(&huart6, &s_rx_byte, 1U);
  }
}

static void yb_parser_reset(void)
{
  s_pstate     = YBP_IDLE;
  s_val_idx    = 0U;
  s_val_sign   = 1;
  s_val_acc    = 0U;
  s_val_digits = 0U;
}

static void yb_parser_feed(uint8_t c, uint32_t now_ms)
{
  if (c == (uint8_t)'$')
  {
    yb_parser_reset();
    s_pstate = YBP_H1;
    return;
  }

  switch (s_pstate)
  {
    case YBP_IDLE:
      break;

    case YBP_H1:
      s_pstate = ((c == (uint8_t)'M') || (c == (uint8_t)'m')) ? YBP_H2 : YBP_IDLE;
      break;

    case YBP_H2:
      s_pstate = ((c == (uint8_t)'A') || (c == (uint8_t)'a')) ? YBP_H3 : YBP_IDLE;
      break;

    case YBP_H3:
      s_pstate = ((c == (uint8_t)'L') || (c == (uint8_t)'l')) ? YBP_H4 : YBP_IDLE;
      break;

    case YBP_H4:
      s_pstate = ((c == (uint8_t)'L') || (c == (uint8_t)'l')) ? YBP_COLON : YBP_IDLE;
      break;

    case YBP_COLON:
      if (c == (uint8_t)':')
      {
        s_val_idx    = 0U;
        s_val_sign   = 1;
        s_val_acc    = 0U;
        s_val_digits = 0U;
        s_pstate     = YBP_VAL;
      }
      else
      {
        yb_parser_reset();
      }
      break;

    case YBP_VAL:
      if ((c == (uint8_t)'-') && (s_val_digits == 0U))
      {
        s_val_sign = -1;
      }
      else if ((c == (uint8_t)'+') && (s_val_digits == 0U))
      {
        s_val_sign = 1;
      }
      else if ((c >= (uint8_t)'0') && (c <= (uint8_t)'9'))
      {
        if (s_val_digits < 10U)
        {
          s_val_acc = s_val_acc * 10U + (uint32_t)(c - (uint8_t)'0');
          s_val_digits++;
        }
      }
      else if ((c == (uint8_t)',') || (c == (uint8_t)'#'))
      {
        if (s_val_digits == 0U)
        {
          s_stats.rx_errors++;
          yb_parser_reset();
          break;
        }

        s_parsed[s_val_idx] = (s_val_sign < 0) ? -(int32_t)s_val_acc : (int32_t)s_val_acc;

        if (c == (uint8_t)',')
        {
          if (s_val_idx < 3U)
          {
            s_val_idx++;
            s_val_sign   = 1;
            s_val_acc    = 0U;
            s_val_digits = 0U;
          }
          else
          {
            s_stats.rx_errors++;
            yb_parser_reset();
          }
        }
        else
        {
          if (s_val_idx == 3U)
          {
            s_stats.enc_total[0] = s_parsed[0];
            s_stats.enc_total[1] = s_parsed[1];
            s_stats.enc_total[2] = s_parsed[2];
            s_stats.enc_total[3] = s_parsed[3];
            s_stats.rx_frames++;
            s_last_rx_ms = now_ms;
          }
          else
          {
            s_stats.rx_errors++;
          }
          yb_parser_reset();
        }
      }
      else if ((c != (uint8_t)' ') && (c != (uint8_t)'\r') && (c != (uint8_t)'\n'))
      {
        s_stats.rx_errors++;
        yb_parser_reset();
      }
      break;

    default:
      yb_parser_reset();
      break;
  }
}

static HAL_StatusTypeDef yb_send_config_sequence(void)
{
  char cmd[32];
  char *p;

  /* 1. 设置电机类型 1=520 电机 */
  p = append_str(cmd, "$mtype:");
  p = append_i32(p, (int32_t)YAHBOOM_MOTOR_TYPE);
  p = append_str(p, "#");
  (void)uart6_send_bytes(cmd, (uint16_t)(p - cmd));
  HAL_Delay(10U);

  /* 2. 设置死区 1320（破 2x 载重静摩擦） */
  p = append_str(cmd, "$deadzone:");
  p = append_i32(p, (int32_t)YAHBOOM_MOTOR_DEADZONE);
  p = append_str(p, "#");
  (void)uart6_send_bytes(cmd, (uint16_t)(p - cmd));
  HAL_Delay(10U);

  /* 3. 开启总编码器脉冲主动上报（$MAll:m1,m2,m3,m4#），关闭 10ms 和速度帧以降低带宽占用 */
  (void)uart6_send_str("$upload:1,0,0#");
  HAL_Delay(10U);

  s_last_upload_cmd_ms = HAL_GetTick();
  return YahboomMotor_StopAll();
}

/* ============================ 公共接口实现 ============================ */
HAL_StatusTypeDef YahboomMotor_Init(void)
{
  (void)memset((void *)&s_stats, 0, sizeof(s_stats));
  s_head               = 0U;
  s_tail               = 0U;
  s_last_rx_ms         = 0U;
  s_last_upload_cmd_ms = HAL_GetTick();
  yb_parser_reset();

  /* 快速等待驱动板上电就绪；若晚于主控上电，由主循环非阻塞自动重发 $upload */
  HAL_Delay(150U);

  yb_arm_rx();
  return yb_send_config_sequence();
}

HAL_StatusTypeDef YahboomMotor_Reconfigure(void)
{
  yb_arm_rx();
  return yb_send_config_sequence();
}

void YahboomMotor_OnRxCplt(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    uint16_t next = (uint16_t)((s_head + 1U) & YB_UART_RING_MASK);

    if (next != s_tail)
    {
      s_ring[s_head] = s_rx_byte;
      s_head = next;
    }
    else
    {
      s_stats.rx_overflows++;
    }

    yb_arm_rx();
  }
}

void YahboomMotor_OnError(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    yb_clear_errors(huart);
    (void)HAL_UART_AbortReceive_IT(huart);
    yb_arm_rx();
  }
}

void YahboomMotor_Update(void)
{
  uint32_t now = HAL_GetTick();

  while (s_tail != s_head)
  {
    uint8_t c = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1U) & YB_UART_RING_MASK);
    yb_parser_feed(c, now);
  }

  if ((s_stats.rx_frames > 0U) &&
      ((uint32_t)(now - s_last_rx_ms) <= YAHBOOM_MOTOR_ENC_TIMEOUT_MS))
  {
    s_stats.enc_online = 1U;
  }
  else
  {
    s_stats.enc_online = 0U;
  }

  /* 硬件级自愈：确保 RXNEIE 永不意外关闭，冷上电绝无需按 RST */
  if ((huart6.RxState == HAL_UART_STATE_READY) ||
      ((USART6->CR1 & USART_CR1_RXNEIE) == 0U) ||
      ((USART6->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U))
  {
    yb_clear_errors(&huart6);
    yb_arm_rx();
  }

  /* 编码器尚未上线时周期性重发配置+上报指令（兼容驱动板晚于主控上电） */
  if ((s_stats.enc_online == 0U) &&
      ((uint32_t)(now - s_last_upload_cmd_ms) >= YAHBOOM_MOTOR_UPLOAD_RETRY_MS))
  {
    s_last_upload_cmd_ms = now;
    (void)uart6_send_str("$upload:1,0,0#");
  }
}

HAL_StatusTypeDef YahboomMotor_SetPwm4(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
  int16_t m1;
  int16_t m2;
  int16_t m3;
  int16_t m4;
  char cmd[40];
  char *p;

  /* 亚博驱动板插口顺序：M1=左前(FL), M2=左后(RL), M3=右前(FR), M4=右后(RR) */
  m1 = speed_to_yb_pwm(fl, CHASSIS_FL_INVERT);
  m2 = speed_to_yb_pwm(rl, CHASSIS_RL_INVERT);
  m3 = speed_to_yb_pwm(fr, CHASSIS_FR_INVERT);
  m4 = speed_to_yb_pwm(rr, CHASSIS_RR_INVERT);
  /* Independent command guard; a failed/stale feedback monitor or PA0 can never send drive. */
  if (m1 || m2 || m3 || m4) {
    if (g_wheels.fault || !g_wheels.started || !g_wheels.valid || g_wheels.age_ms>WHEEL_FEEDBACK_FRESH_MS || Offline_KeyStop()) m1=m2=m3=m4=0;
  }

  p = append_str(cmd, "$pwm:");
  p = append_i32(p, (int32_t)m1);
  *p++ = ',';
  p = append_i32(p, (int32_t)m2);
  *p++ = ',';
  p = append_i32(p, (int32_t)m3);
  *p++ = ',';
  p = append_i32(p, (int32_t)m4);
  *p++ = '#';

  {
    int32_t actual[4]; HAL_StatusTypeDef st;
    actual[0]=m1; actual[1]=m2; actual[2]=m3; actual[3]=m4;
    st=uart6_send_bytes(cmd,(uint16_t)(p-cmd));
    if(st==HAL_OK)WheelFeedback_Command(actual,HAL_GetTick());
    else WheelFeedback_Trip(6U,0U);
    return st;
  }
}

HAL_StatusTypeDef YahboomMotor_StopAll(void)
{
  return YahboomMotor_SetPwm4(0, 0, 0, 0);
}

uint8_t YahboomMotor_IsEncoderOnline(void)
{
  return s_stats.enc_online;
}

HAL_StatusTypeDef YahboomMotor_ReadTotalEncoders3(int32_t *m1_fl, int32_t *m2_rl, int32_t *m4_rr)
{
  if ((m1_fl == NULL) || (m2_rl == NULL) || (m4_rr == NULL) || (s_stats.enc_online == 0U))
  {
    return HAL_ERROR;
  }

  *m1_fl = s_stats.enc_total[0];
  *m2_rl = s_stats.enc_total[1];
  *m4_rr = s_stats.enc_total[3];
  return HAL_OK;
}

uint32_t YahboomMotor_LastRxMs(void){return s_last_rx_ms;}
/* While parked only: discard bytes captured before final configuration ended.
   RX interrupt continues, and parser will resynchronize to the next complete frame. */
void YahboomMotor_DiscardRx(void){s_tail=s_head;yb_parser_reset();}

const YahboomMotor_Stats_t *YahboomMotor_GetStats(void)
{
  return &s_stats;
}
