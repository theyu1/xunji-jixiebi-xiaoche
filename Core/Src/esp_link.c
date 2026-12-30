/**
 * @file    esp_link.c
 * @brief   全非阻塞 ESP32-S3 双向通信（USART2: PA2/PA3, 115200 8N1）
 *          - 中断单字节接收写入 128B 环形缓冲 + 临界区 rx_arm() 自愈
 *          - 直接写 USART2->DR 非阻塞轮询发送（4ms 超时保护），绝不与 Receive_IT 抢锁
 *          - 零 HAL_Delay，禁止 printf/snprintf/sscanf 以节约 Flash
 */
#include "esp_link.h"
#include "usart.h"
#include "agv_app.h"
#include "arm_drv.h"
#include "chassis_drv.h"
#include "line_drv.h"
#include "vl53l0x.h"
#include <string.h>

#define ERX_SIZE            128U
#define ERX_MASK            (ERX_SIZE - 1U)
#define ESP_CMD_MAX         32U
#define ESP_STAT_PERIOD_MS  50U

static volatile uint8_t s_ring[ERX_SIZE];
static volatile uint8_t s_head, s_tail;
static uint8_t          s_rx_byte;

static char             s_cmd[ESP_CMD_MAX];
static uint8_t          s_cmd_len;
static uint8_t          s_in_cmd;
static uint8_t          s_report_now;
static uint32_t         s_last_tx_ms;

static char *put_str(char *dst, const char *s)
{
    while (*s) *dst++ = *s++;
    return dst;
}

static char *put_i32(char *dst, int32_t v)
{
    char tmp[12];
    uint32_t mag, n = 0U;
    if (v < 0) {
        *dst++ = '-';
        mag = (uint32_t)(-(v + 1)) + 1U;
    } else {
        mag = (uint32_t)v;
    }
    if (mag == 0U) {
        *dst++ = '0';
        return dst;
    }
    while (mag != 0U) {
        tmp[n++] = (char)('0' + (mag % 10U));
        mag /= 10U;
    }
    while (n != 0U) {
        *dst++ = tmp[--n];
    }
    return dst;
}

static char     s_tx_buf[168];
static uint16_t s_tx_len;
static uint16_t s_tx_pos;

static void uart2_tx_pump(void)
{
    while (s_tx_pos < s_tx_len && (USART2->SR & USART_SR_TXE) != 0U) {
        USART2->DR = (uint8_t)s_tx_buf[s_tx_pos++];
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
    if (huart2.RxState == HAL_UART_STATE_READY || (USART2->CR1 & USART_CR1_RXNEIE) == 0U) {
        if (huart2.RxState != HAL_UART_STATE_READY) {
            huart2.RxState = HAL_UART_STATE_READY;
        }
        huart2.Lock = HAL_UNLOCKED;
        rx_clear_err(&huart2);
        (void)HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
    }
    if (!primask) __enable_irq();
}

static void handle_cmd(const char *cmd)
{
    if (strcmp(cmd, "MODE,1") == 0) {
        g_agv.esp_rx_cmds++;
        (void)AgvApp_SetCarMode((uint8_t)AGV_CAR_1);
        s_report_now = 1U;
    } else if (strcmp(cmd, "MODE,2") == 0) {
        g_agv.esp_rx_cmds++;
        (void)AgvApp_SetCarMode((uint8_t)AGV_CAR_2);
        s_report_now = 1U;
    } else if (strcmp(cmd, "START") == 0) {
        g_agv.esp_rx_cmds++;
        (void)AgvApp_RequestStart();
        s_report_now = 1U;
    } else if (strcmp(cmd, "ESTOP") == 0) {
        g_agv.esp_rx_cmds++;
        AgvApp_TriggerRemoteEstop();
        s_report_now = 1U;
    } else if (strcmp(cmd, "RESET") == 0) {
        g_agv.esp_rx_cmds++;
        AgvApp_TriggerRemoteReset();
        s_report_now = 1U;
    } else if (strcmp(cmd, "PING") == 0) {
        s_report_now = 1U;
    }
}

static void parse_byte(uint8_t c)
{
    if (c == '$') {
        s_in_cmd  = 1U;
        s_cmd_len = 0U;
        return;
    }
    if (!s_in_cmd) return;
    if (c == '\r' || c == '\n') return;

    if (c == '#') {
        s_cmd[s_cmd_len] = '\0';
        s_in_cmd  = 0U;
        s_cmd_len = 0U;
        handle_cmd(s_cmd);
    } else if (s_cmd_len < (ESP_CMD_MAX - 1U)) {
        s_cmd[s_cmd_len++] = (char)c;
    } else {
        s_in_cmd  = 0U;
        s_cmd_len = 0U;
    }
}

static void send_status(void)
{
    char *p;
    if (s_tx_pos < s_tx_len) return;
    p = s_tx_buf;

    p = put_str(p, "$STAT,");
    p = put_i32(p, (int32_t)g_agv.car_mode);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.state);
    *p++ = ',';
    p = put_i32(p, (int32_t)AgvApp_CanSwitchCarMode());
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.target_color);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.gate_paused);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_line.online);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_chassis.enc_online);
    *p++ = ',';
    p = put_i32(p, g_agv.align_mm);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.align_dx_filt);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.mode_selected);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.start_armed);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_agv.esp_rx_cmds);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_vl53l0x.online);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_vl53l0x.dist_mm);
    /* 旧ESP32仍只读取前14项。扩展字段均为有界整数。 */
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_phase);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_fault);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_slot);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_anchor);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_goal_cx);
    *p++ = ',';
    p = put_i32(p, g_agv.cp2_yaw_x10);
    /* 数字孪生扩展字段 21..26 */
    *p++ = ',';
    p = put_i32(p, Chassis_TicksToMm(g_chassis.signed_fwd_ticks));
    *p++ = ',';
    p = put_i32(p, Chassis_TicksToMm(g_chassis.signed_yaw_ticks));
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.yaw_deg);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.low_deg);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.high_deg);
    *p++ = ',';
    p = put_i32(p, (int32_t)g_arm.grip_deg);
    *p++ = '#';
    *p++ = '\n';

    s_tx_len = (uint16_t)(p - s_tx_buf);
    s_tx_pos = 0U;
    uart2_tx_pump();
}

void EspLink_Init(void)
{
    s_head       = 0U;
    s_tail       = 0U;
    s_cmd_len    = 0U;
    s_in_cmd     = 0U;
    s_tx_len     = 0U;
    s_tx_pos     = 0U;
    s_report_now = 1U;
    s_last_tx_ms = HAL_GetTick() - ESP_STAT_PERIOD_MS;
    rx_arm();
}

void EspLink_Update(uint32_t now)
{
    uart2_tx_pump();
    rx_arm();

    while (s_tail != s_head) {
        uint8_t c = s_ring[s_tail];
        s_tail = (uint8_t)((s_tail + 1U) & ERX_MASK);
        parse_byte(c);
    }

    if (s_tx_pos >= s_tx_len &&
        (s_report_now || (uint32_t)(now - s_last_tx_ms) >= ESP_STAT_PERIOD_MS)) {
        s_report_now = 0U;
        s_last_tx_ms = now;
        send_status();
    }
}

void EspLink_OnRxCplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        uint8_t next = (uint8_t)((s_head + 1U) & ERX_MASK);
        if (next != s_tail) {
            s_ring[s_head] = s_rx_byte;
            s_head = next;
        }
        rx_arm();
    }
}

void EspLink_OnRxError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        rx_clear_err(huart);
        (void)HAL_UART_AbortReceive_IT(huart);
        rx_arm();
    }
}
