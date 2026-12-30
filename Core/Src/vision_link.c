/**
 * @file    vision_link.c
 * @brief   全非阻塞 K230 视觉双向通信（USART1: PA9/PA10, 115200 8N1, CRC16）
 */
#include "vision_link.h"
#include "usart.h"
#include <string.h>

#define VRX_SIZE 128U
#define VRX_MASK (VRX_SIZE - 1U)

volatile Vision_State_t g_vision;

static volatile uint8_t  s_ring[VRX_SIZE];
static volatile uint8_t  s_head, s_tail;
static uint8_t           s_rx_byte;
static uint8_t           s_frame[16], s_used;
static uint8_t           s_token, s_seq, s_got_seq, s_last_col;
static uint32_t          s_last_tx_ms;

static uint16_t crc16_ccitt(const uint8_t *p, uint32_t n)
{
    uint16_t c = 0xFFFFU;
    uint32_t i;
    while (n--) {
        c ^= (uint16_t)(*p++ << 8);
        for (i = 0U; i < 8U; i++) {
            c = (uint16_t)((c << 1) ^ ((c & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return c;
}

static int16_t read_i16(uint8_t k)
{
    return (int16_t)((uint16_t)s_frame[k] | ((uint16_t)s_frame[k + 1U] << 8));
}

static void uart1_write_nolock(const uint8_t *buf, uint8_t len)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t i;
    for (i = 0U; i < len; i++) {
        while ((USART1->SR & USART_SR_TXE) == 0U) {
            if ((uint32_t)(HAL_GetTick() - t0) >= 3U) return;
        }
        USART1->DR = buf[i];
    }
}

static void rx_clear_err(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
}

static void rx_arm(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (huart1.RxState == HAL_UART_STATE_READY || (USART1->CR1 & USART_CR1_RXNEIE) == 0U) {
        if (huart1.RxState != HAL_UART_STATE_READY) {
            huart1.RxState = HAL_UART_STATE_READY;
        }
        huart1.Lock = HAL_UNLOCKED;
        rx_clear_err(&huart1);
        (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
    }
    if (!primask) __enable_irq();
}

void Vision_Init(void)
{
    memset((void *)&g_vision, 0, sizeof(g_vision));
    s_head = s_tail = 0U;
    s_used = 0U;
    s_token = 1U;
    s_got_seq = 0U;
    s_last_col = 0U;
    s_last_tx_ms = HAL_GetTick() - 200U;
    g_vision.status_token = 0x80U;
    rx_arm();
}

void Vision_SetMode(uint8_t mode, uint8_t color, uint32_t now)
{
    g_vision.mode       = mode;
    g_vision.req_color  = (mode >= 4U) ? color : 0U;
    g_vision.seen       = 0U;
    g_vision.slot       = 0U;
    g_vision.stable_cnt = 0U;
    g_vision.rx_frames  = 0U;
    g_vision.dx         = 0;
    g_vision.dy         = 0;
    g_vision.bw         = 0;
    if (mode) {
        if (++s_token == 0U) s_token = 1U;
    }
    s_got_seq    = 0U;
    s_last_col   = 0U;
    s_used       = 0U;
    s_tail       = s_head;
    s_last_tx_ms = now - 200U; /* 立即下发新模式帧 */
}

void Vision_SetIdleToken(uint8_t status_token)
{
    g_vision.status_token = status_token;
}

void Vision_OnRxCplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uint8_t next = (uint8_t)((s_head + 1U) & VRX_MASK);
        if (next != s_tail) { s_ring[s_head] = s_rx_byte; s_head = next; }
        rx_arm();
    }
}

void Vision_OnRxError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        rx_clear_err(huart);
        (void)HAL_UART_AbortReceive_IT(huart);
        rx_arm();
    }
}

static void accept_frame(uint32_t now)
{
    uint8_t m    = s_frame[2];
    uint8_t c    = s_frame[3];
    uint8_t t    = s_frame[4];
    uint8_t q    = s_frame[5];
    uint8_t st   = s_frame[6];
    int16_t x    = read_i16(7);
    int16_t y    = read_i16(9);
    int16_t z    = read_i16(11);
    uint8_t slot = s_frame[13];

    if (!m || m != g_vision.mode || t != s_token) return;
    /* 同一轮CP2查询只消费正向序号。错色、错槽和漏检不能重用旧坐标。 */
    if (s_got_seq && (q == s_seq || (m >= 4U && (uint8_t)(q - s_seq) >= 128U))) return;
    s_seq = q; s_got_seq = 1U;
    g_vision.last_rx_ms = now;
    g_vision.rx_frames++;

    if (st == 0U || (m >= 4U && (st != 1U || c != g_vision.req_color ||
                                 slot < 1U || slot > 3U))) {
        g_vision.dx = g_vision.dy = g_vision.bw = 0;
        g_vision.seen = 0U;
        g_vision.slot = 0U;
        g_vision.stable_cnt = 0U;
        return;
    }
    if (m >= 4U) {
        g_vision.dx   = x;
        g_vision.dy   = y;
        g_vision.bw   = z;
        g_vision.slot = slot;
        g_vision.seen = (slot >= 1U) ? 1U : 0U;
        if (g_vision.seen) {
            if (g_vision.stable_cnt < 10U) g_vision.stable_cnt++;
        } else {
            g_vision.stable_cnt = 0U;
        }
    } else {
        if (c < 1U || c > 3U) return;
        if (s_last_col != c) { s_last_col = c; g_vision.stable_cnt = 0U; }
        g_vision.color = c;
        g_vision.slot  = 0U;
        g_vision.seen  = 1U;
        if (g_vision.stable_cnt < 10U) g_vision.stable_cnt++;
    }
}

void Vision_Update(uint32_t now)
{
    /* 1. 串口自愈 */
    if (huart1.RxState == HAL_UART_STATE_READY ||
        (USART1->CR1 & USART_CR1_RXNEIE) == 0U) {
        rx_arm();
    }

    /* 2. 解析收到的 AA 55 16字节帧 (含 1B slot + 2B CRC16) */
    while (s_tail != s_head) {
        uint8_t b = s_ring[s_tail];
        s_tail = (uint8_t)((s_tail + 1U) & VRX_MASK);
        if (s_used == 0U && b != 0xAAU) continue;
        if (s_used == 1U && b != 0x55U) { s_used = (b == 0xAAU) ? 1U : 0U; continue; }
        s_frame[s_used++] = b;
        if (s_used == 16U) {
            uint16_t rx_crc = (uint16_t)((uint16_t)s_frame[14] | ((uint16_t)s_frame[15] << 8));
            if (crc16_ccitt(s_frame + 2, 12U) == rx_crc) {
                accept_frame(now);
            }
            s_used = 0U;
        }
    }

    if ((g_vision.seen || g_vision.slot != 0U) && (uint32_t)(now - g_vision.last_rx_ms) > 450U) {
        g_vision.seen = 0U;
        g_vision.slot = 0U;
        g_vision.stable_cnt = 0U;
    }

    /* 3. 每 150 ms 向 K230 下发 7 字节 BB 66 指令/状态帧 */
    if ((uint32_t)(now - s_last_tx_ms) >= 150U) {
        uint8_t pkt[7] = { 0xBBU, 0x66U, 0U, 0U, 0U, 0U, 0U };
        uint16_t c;
        s_last_tx_ms = now;
        pkt[2] = g_vision.mode;
        pkt[3] = (g_vision.mode >= 4U) ? g_vision.req_color : 0U;
        pkt[4] = g_vision.mode ? s_token : g_vision.status_token;
        c = crc16_ccitt(pkt + 2, 3U);
        pkt[5] = (uint8_t)c;
        pkt[6] = (uint8_t)(c >> 8);
        uart1_write_nolock(pkt, sizeof(pkt));
    }
}
