/**
  ******************************************************************************
  * @file    track_uart.c
  * @brief   亚博 8-LP 八路循迹模块 UART4 (PC10/PC11) 中断接收与 $D 帧解析
  ******************************************************************************
  */

#include "track_uart.h"
#include "usart.h"
#include <string.h>

#define TRACK_UART_RX_RING_SIZE   256U
#define TRACK_UART_RX_RING_MASK   (TRACK_UART_RX_RING_SIZE - 1U)
#define TRACK_UART_VAL_MAX_DIGITS 3U

typedef enum
{
  P_IDLE = 0,
  P_TYPE,
  P_AFTER_TYPE,
  P_FIELD_X,
  P_FIELD_NUM,
  P_FIELD_COLON,
  P_VALUE,
  P_DONE
} ParseState_t;

static volatile uint8_t  s_ring[TRACK_UART_RX_RING_SIZE];
static volatile uint16_t s_head;
static volatile uint16_t s_tail;
static uint8_t           s_rx_byte;

static ParseState_t      s_pstate;
static uint8_t           s_field_idx;
static uint16_t          s_val;
static uint8_t           s_val_digits;
static uint8_t           s_parse_mask;
static uint8_t           s_parse_err;

static TrackUart_Stats_t s_stats;
static uint32_t          s_last_cmd_ms;

static void TrackUart_ParserReset(void)
{
  s_pstate     = P_IDLE;
  s_field_idx  = 0U;
  s_val        = 0U;
  s_val_digits = 0U;
  s_parse_mask = 0U;
  s_parse_err  = 0U;
}

static void TrackUart_SendDigitalCmd(void)
{
  static const char cmd[] = TRACK_UART_DIGITAL_CMD;
  uint32_t i;
  uint32_t start = HAL_GetTick();

  /* 直接寄存器发送，彻底消除 HAL_UART_Transmit 持有 Lock 期间与 RX 中断撞锁丢字节 */
  for (i = 0U; i < (uint32_t)(sizeof(cmd) - 1U); i++)
  {
    while ((UART4->SR & USART_SR_TXE) == 0U)
    {
      if ((uint32_t)(HAL_GetTick() - start) >= 20U)
      {
        return;
      }
    }
    UART4->DR = (uint8_t)cmd[i];
  }
  s_stats.cmd_tx_count++;
}

static void TrackUart_ParserFail(void)
{
  s_stats.rx_errors++;
  TrackUart_ParserReset();
}

static void TrackUart_FeedByte(uint8_t c, uint32_t now_ms)
{
  if (c == (uint8_t)'$')
  {
    if ((s_pstate != P_IDLE) && (s_pstate != P_DONE) && (s_parse_err == 0U))
    {
      s_stats.rx_errors++;
    }
    TrackUart_ParserReset();
    s_pstate = P_TYPE;
    return;
  }

  switch (s_pstate)
  {
    case P_IDLE:
      break;

    case P_TYPE:
      if (c == (uint8_t)'D')
      {
        s_pstate = P_AFTER_TYPE;
      }
      else
      {
        TrackUart_ParserReset();
      }
      break;

    case P_AFTER_TYPE:
      if (c == (uint8_t)',')
      {
        s_field_idx  = 0U;
        s_val        = 0U;
        s_val_digits = 0U;
        s_parse_mask = 0U;
        s_pstate     = P_FIELD_X;
      }
      else
      {
        TrackUart_ParserFail();
      }
      break;

    case P_FIELD_X:
      if (c == (uint8_t)'x')
      {
        s_pstate = P_FIELD_NUM;
      }
      else
      {
        TrackUart_ParserFail();
      }
      break;

    case P_FIELD_NUM:
      if (c == (uint8_t)('1' + s_field_idx))
      {
        s_pstate = P_FIELD_COLON;
      }
      else
      {
        TrackUart_ParserFail();
      }
      break;

    case P_FIELD_COLON:
      if (c == (uint8_t)':')
      {
        s_val        = 0U;
        s_val_digits = 0U;
        s_pstate     = P_VALUE;
      }
      else
      {
        TrackUart_ParserFail();
      }
      break;

    case P_VALUE:
      if ((c >= (uint8_t)'0') && (c <= (uint8_t)'9'))
      {
        if (s_val_digits >= TRACK_UART_VAL_MAX_DIGITS)
        {
          TrackUart_ParserFail();
          break;
        }
        s_val = (uint16_t)(s_val * 10U + (uint16_t)(c - (uint8_t)'0'));
        s_val_digits++;
      }
      else if ((c == (uint8_t)',') || (c == (uint8_t)'#'))
      {
        if ((s_val_digits == 0U) || (s_val > 1U))
        {
          TrackUart_ParserFail();
          break;
        }

        if (s_val == (uint16_t)TRACK_UART_BLACK_VALUE)
        {
          s_parse_mask |= (uint8_t)(1U << s_field_idx);
        }

        if (c == (uint8_t)',')
        {
          if (s_field_idx < (TRACK_SENSOR_COUNT - 1U))
          {
            s_field_idx++;
            s_pstate = P_FIELD_X;
          }
          else
          {
            TrackUart_ParserFail();
          }
        }
        else
        {
          if (s_field_idx == (TRACK_SENSOR_COUNT - 1U))
          {
            if (s_stats.batch_count < TRACK_BATCH_CAP)
            {
              s_stats.batch[s_stats.batch_count++] = s_parse_mask;
            }
            else
            {
              s_stats.batch_overflows++;
            }
            s_stats.raw_mask      = s_parse_mask;
            s_stats.rx_frames++;
            s_stats.last_frame_ms = now_ms;
            TrackUart_ParserReset();
          }
          else
          {
            TrackUart_ParserFail();
          }
        }
      }
      else
      {
        TrackUart_ParserFail();
      }
      break;

    case P_DONE:
    default:
      TrackUart_ParserReset();
      break;
  }
}

static void TrackUart_ClearErrors(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_PEFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_OREFLAG(huart);
}

static void TrackUart_ArmRx(void)
{
  if ((huart4.RxState == HAL_UART_STATE_READY) ||
      ((UART4->CR1 & USART_CR1_RXNEIE) == 0U))
  {
    if (huart4.RxState != HAL_UART_STATE_READY)
    {
      (void)HAL_UART_AbortReceive(&huart4);
    }
    TrackUart_ClearErrors(&huart4);
    (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1U);
  }
}

void TrackUart_OnRxCplt(UART_HandleTypeDef *huart)
{
  if (huart->Instance == UART4)
  {
    uint16_t next = (uint16_t)((s_head + 1U) & TRACK_UART_RX_RING_MASK);

    if (next != s_tail)
    {
      s_ring[s_head] = s_rx_byte;
      s_head = next;
    }
    else
    {
      s_stats.rx_overflows++;
    }

    TrackUart_ArmRx();
  }
}

void TrackUart_OnError(UART_HandleTypeDef *huart)
{
  if (huart->Instance == UART4)
  {
    TrackUart_ClearErrors(huart);
    (void)HAL_UART_AbortReceive_IT(huart);
    TrackUart_ArmRx();
  }
}

void TrackUart_Init(void)
{
  (void)memset((void *)&s_stats, 0, sizeof(s_stats));
  s_head = 0U;
  s_tail = 0U;
  TrackUart_ParserReset();

  TrackUart_SendDigitalCmd();
  s_last_cmd_ms = HAL_GetTick();
  TrackUart_ArmRx();
}

void TrackUart_Update(void)
{
  uint32_t now = HAL_GetTick();

  s_stats.batch_count = 0U;
  while (s_tail != s_head)
  {
    uint8_t c = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1U) & TRACK_UART_RX_RING_MASK);
    s_stats.rx_bytes++;
    TrackUart_FeedByte(c, now);
  }

  if (s_stats.rx_frames == 0U)
  {
    s_stats.online = 0U;
  }
  else if ((uint32_t)(now - s_stats.last_frame_ms) <= TRACK_UART_TIMEOUT_MS)
  {
    s_stats.online = 1U;
  }
  else
  {
    s_stats.online = 0U;
  }

  /* 自愈保活：检测 RxState、硬件 RXNEIE 中断使能位及硬件错误标志，彻底杜绝冷上电必须按 RST */
  if ((huart4.RxState == HAL_UART_STATE_READY) ||
      ((UART4->CR1 & USART_CR1_RXNEIE) == 0U) ||
      ((UART4->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U))
  {
    TrackUart_ClearErrors(&huart4);
    TrackUart_ArmRx();
  }

  if ((s_stats.online == 0U) &&
      ((uint32_t)(now - s_last_cmd_ms) >= TRACK_UART_CMD_RETRY_MS))
  {
    s_last_cmd_ms = now;
    TrackUart_SendDigitalCmd();
    /* 防止 HAL_UART_Transmit 持有 Lock 期间撞上接收中断导致 RXNEIE 未重挂 */
    TrackUart_ArmRx();
  }
}

uint8_t TrackUart_GetRawMask(void)
{
  return s_stats.raw_mask;
}

uint8_t TrackUart_IsOnline(void)
{
  return s_stats.online;
}

const TrackUart_Stats_t *TrackUart_GetStats(void)
{
  return &s_stats;
}
