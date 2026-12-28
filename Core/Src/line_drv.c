/**
 * @file    line_drv.c
 * @brief   全非阻塞 8-LP 八路循迹模块驱动 (UART4: PC10/PC11) + 阻尼双态 PD 循迹
 */
#include "line_drv.h"
#include "chassis_drv.h"
#include "usart.h"
#include <string.h>

#define LRX_SIZE 128U
#define LRX_MASK (LRX_SIZE - 1U)

volatile Line_Sensor_t g_line;

static volatile uint8_t  s_ring[LRX_SIZE];
static volatile uint16_t s_head, s_tail;
static uint8_t           s_rx_byte;
static uint8_t           s_line_buf[64], s_line_len;
static uint32_t          s_last_rx_ms, s_last_cmd_ms;

/* PD 控制内部状态（参考 dipan3：50 ms 滑动趋势微分 + 连续软死区 + 物理角速度阻尼） */
static int32_t  s_err_filt_x10, s_err_hist[5], s_derr_filt, s_pid_out;
static int8_t   s_last_dir;
static uint8_t  s_was_lost;
static uint32_t s_lost_ms;

static const int16_t s_weights[8] = { -35, -25, -15, -5, 5, 15, 25, 35 };

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
    return (v > hi) ? hi : ((v < lo) ? lo : v);
}
static int32_t abs32(int32_t v)
{
    return (v >= 0) ? v : -v;
}

static void uart4_send_cmd(const char *s)
{
    uint32_t t0 = HAL_GetTick();
    while (*s) {
        while ((UART4->SR & USART_SR_TXE) == 0U) {
            if ((uint32_t)(HAL_GetTick() - t0) >= 3U) return;
        }
        UART4->DR = (uint8_t)(*s++);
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
    if (huart4.RxState == HAL_UART_STATE_READY || (UART4->CR1 & USART_CR1_RXNEIE) == 0U) {
        if (huart4.RxState != HAL_UART_STATE_READY) (void)HAL_UART_AbortReceive(&huart4);
        rx_clear_err(&huart4);
        (void)HAL_UART_Receive_IT(&huart4, &s_rx_byte, 1U);
    }
}

/* 解析 8-LP 数字量帧（仅接受 $D 帧，兼容 $D,x1:0,...,x8:0# 及 $D,0,0,1,...#） */
static void decode_frame(const uint8_t *buf, uint8_t len, uint32_t now)
{
    uint8_t mask = 0U, bit = 0U, i;
    if (len < 10U || buf[0] != '$' || buf[1] != 'D') return;
    for (i = 2U; i < len && bit < 8U; i++) {
        uint8_t c = buf[i];
        /* 兼容 "x1:0" 或 ",0" 格式：遇到 '0'/'1' 且前一个字符为 ':' 或 ',' */
        if ((c == '0' || c == '1') && i > 0U && (buf[i - 1U] == ':' || buf[i - 1U] == ',')) {
            uint8_t val = (uint8_t)(c - '0');
            if (val == LINE_BLACK_VAL) mask |= (uint8_t)(1U << bit);
            bit++;
        }
    }
    if (bit != 8U) return;

#if LINE_SENSOR_REVERSE
    {
        uint8_t rev = 0U;
        for (i = 0U; i < 8U; i++) if (mask & (1U << i)) rev |= (uint8_t)(1U << (7U - i));
        mask = rev;
    }
#endif

    {
        uint8_t cnt = 0U, clusters = 0U, in_c = 0U;
        int32_t wsum = 0;
        for (i = 0U; i < 8U; i++) {
            if (mask & (1U << i)) {
                cnt++;
                wsum += s_weights[i];
                if (!in_c) { clusters++; in_c = 1U; }
            } else {
                in_c = 0U;
            }
        }
        g_line.mask           = mask;
        g_line.active_cnt     = cnt;
        g_line.all_black      = (mask == 0xFFU) ? 1U : 0U;
        g_line.line_lost      = (mask == 0x00U) ? 1U : 0U;
        g_line.is_single_line = (clusters == 1U && cnt >= 1U && cnt <= 6U) ? 1U : 0U;
        g_line.error          = (cnt > 0U) ? (int16_t)(wsum / (int32_t)cnt) : 0;
        g_line.rx_frames++;
        s_last_rx_ms          = now;
    }
}

void LineDrv_Init(void)
{
    uint32_t now = HAL_GetTick();
    memset((void *)&g_line, 0, sizeof(g_line));
    s_head = s_tail = 0U;
    s_line_len = 0U;
    s_last_rx_ms = 0U;
    s_last_cmd_ms = now;
    LineDrv_ResetPid();
    rx_arm();
    uart4_send_cmd("$0,0,1#");
}

void LineDrv_OnRxCplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4) {
        uint16_t next = (uint16_t)((s_head + 1U) & LRX_MASK);
        if (next != s_tail) { s_ring[s_head] = s_rx_byte; s_head = next; }
        rx_arm();
    }
}

void LineDrv_OnRxError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4) {
        rx_clear_err(huart);
        (void)HAL_UART_AbortReceive_IT(huart);
        rx_arm();
    }
}

void LineDrv_Update(uint32_t now)
{
    while (s_tail != s_head) {
        uint8_t c = s_ring[s_tail];
        s_tail = (uint16_t)((s_tail + 1U) & LRX_MASK);
        if (c == '$') {
            s_line_len = 0U;
            s_line_buf[s_line_len++] = c;
        } else if (s_line_len > 0U) {
            if (c == '#' || c == '\n') {
                decode_frame(s_line_buf, s_line_len, now);
                s_line_len = 0U;
            } else if (s_line_len < sizeof(s_line_buf)) {
                s_line_buf[s_line_len++] = c;
            } else {
                s_line_len = 0U;
            }
        }
    }

    g_line.online = (g_line.rx_frames > 0U &&
                     (uint32_t)(now - s_last_rx_ms) <= LINE_UART_TIMEOUT_MS) ? 1U : 0U;

    if (huart4.RxState == HAL_UART_STATE_READY ||
        (UART4->CR1 & USART_CR1_RXNEIE) == 0U ||
        (UART4->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U) {
        rx_clear_err(&huart4);
        rx_arm();
    }

    if (!g_line.online && (uint32_t)(now - s_last_cmd_ms) >= 300U) {
        s_last_cmd_ms = now;
        uart4_send_cmd("$0,0,1#");
    }
}

void LineDrv_ResetPid(void)
{
    uint8_t i;
    s_err_filt_x10 = 0;
    s_derr_filt    = 0;
    s_pid_out      = 0;
    s_was_lost     = 0U;
    s_lost_ms      = 0U;
    for (i = 0U; i < 5U; i++) s_err_hist[i] = 0;
}

int32_t LineDrv_FollowStep(int32_t base_speed, uint8_t approach)
{
    int32_t err, abs_e, eff, abs_eff, p_term, d_term, yaw_damp = 0, out, wz, vx;
    int32_t fl, fr, rl, rr;

    if (!g_line.online) {
        Chassis_Stop();
        return 0;
    }

    /* 全白丢线：沿上次偏出方向温和寻线，超 2.5s 停轮等待恢复（绝不永久锁死） */
    if (g_line.line_lost) {
        s_lost_ms += AGV_LOOP_MS;
        s_was_lost = 1U;
        if (s_lost_ms >= TRACK_LOST_STOP_MS) {
            Chassis_Stop();
            return 0;
        }
        if (s_last_dir > 0) {
            Chassis_Drive4(TRACK_LOST_OUTER, TRACK_LOST_INNER, TRACK_LOST_OUTER, TRACK_LOST_INNER);
            return (TRACK_LOST_OUTER - TRACK_LOST_INNER) / 2;
        } else if (s_last_dir < 0) {
            Chassis_Drive4(TRACK_LOST_INNER, TRACK_LOST_OUTER, TRACK_LOST_INNER, TRACK_LOST_OUTER);
            return (TRACK_LOST_INNER - TRACK_LOST_OUTER) / 2;
        } else {
            int32_t l = 420, r = 420;
            Chassis_StraightHold(&l, &r);
            Chassis_Drive4(l, r, l, r);
            return 0;
        }
    }

    s_lost_ms = 0U;
    err = clamp32((int32_t)g_line.error, -35, 35);
    if (s_was_lost) {
        uint8_t hi;
        s_was_lost = 0U;
        s_err_filt_x10 = err * 10;
        for (hi = 0U; hi < 5U; hi++) s_err_hist[hi] = err * 10;
        s_derr_filt = 0;
        s_pid_out /= 2;
    }
    if (err > TRACK_ERR_DEADZONE)       s_last_dir = 1;
    else if (err < -TRACK_ERR_DEADZONE) s_last_dir = -1;

    abs_e = abs32(err);
    eff = (abs_e > TRACK_ERR_DEADZONE)
          ? ((err > 0) ? (err - TRACK_ERR_DEADZONE) : (err + TRACK_ERR_DEADZONE)) : 0;
    abs_eff = abs32(eff);

    {
        uint8_t straight = (abs_e <= TRACK_PID_SOFT_THRESH) ? 1U : 0U;
        int32_t soft_span = TRACK_PID_SOFT_THRESH - TRACK_ERR_DEADZONE;
        int32_t ef_n = straight ? 30 : 55;
        int32_t of_n = straight ? 32 : 68;
        int32_t kd   = straight ? TRACK_PID_KD_STRAIGHT : TRACK_PID_KD_TURN;

        if (abs_eff <= soft_span) {
            p_term = TRACK_PID_KP_SMALL * eff;
        } else {
            int32_t mag = TRACK_PID_KP_SMALL * soft_span + TRACK_PID_KP_LARGE * (abs_eff - soft_span);
            p_term = (eff > 0) ? mag : -mag;
        }

        s_err_filt_x10 = (eff * 10 * ef_n + s_err_filt_x10 * (100 - ef_n)) / 100;
        /* 50ms(5帧) 滑动窗口趋势微分：消除斜着压线过中心时的画龙摆尾 */
        {
            int32_t derr_win = s_err_filt_x10 - s_err_hist[0];
            uint8_t hi;
            for (hi = 0U; hi < 4U; hi++) s_err_hist[hi] = s_err_hist[hi + 1U];
            s_err_hist[4] = s_err_filt_x10;
            s_derr_filt = (s_derr_filt + derr_win) / 2;
            d_term = (kd * s_derr_filt) / 20;
        }

        if (g_chassis.odo_valid) {
            uint8_t returning = ((eff > 0 && g_chassis.yaw_rate_mms < 0) ||
                                 (eff < 0 && g_chassis.yaw_rate_mms > 0)) ? 1U : 0U;
            if (abs_eff <= 18 || returning) {
                yaw_damp = clamp32((g_chassis.yaw_rate_mms * TRACK_YAW_DAMP_GAIN) / 100,
                                   -TRACK_YAW_DAMP_MAX, TRACK_YAW_DAMP_MAX);
            }
        }

        out = p_term + d_term - yaw_damp;
        s_pid_out = (out * of_n + s_pid_out * (100 - of_n)) / 100;
        wz = clamp32(s_pid_out, -TRACK_TURN_MAX, TRACK_TURN_MAX);
    }

    /* 直道稳态轻微自适应学习右前轮补偿 */
    {
        uint8_t allow = (g_line.is_single_line && g_chassis.odo_valid &&
                         g_chassis.stall_ms == 0U && abs_eff <= 12 && abs32(wz) <= 180) ? 1U : 0U;
        Chassis_AdaptFR(allow, s_err_filt_x10);
    }

    {
        int32_t el = (abs_e * 100) / 35;
        int32_t wl = (abs32(wz) * 100) / TRACK_TURN_MAX;
        int32_t tl = (el > wl) ? el : wl;
        int32_t sl = (tl > 25) ? ((tl - 25) * 100) / 75 : 0;
        vx = clamp32(base_speed - (TRACK_TURN_SLOWDOWN * sl) / 100, TRACK_VX_MIN, base_speed);
    }

    if (approach && g_line.is_single_line) {
        wz = clamp32(wz, -vx, vx); /* 进站慢速纠偏不反接内轮 */
    }

    Chassis_MecanumMix(vx, wz, &fl, &fr, &rl, &rr);
    Chassis_Drive4(fl, fr, rl, rr);
    return wz;
}

void LineDrv_AlignStep(int16_t vx_permille)
{
    int32_t cmd = clamp32((int32_t)vx_permille, -380, 380);
    if (cmd == 0) {
        Chassis_Stop();
        return;
    }
    if (cmd > 0) {
        int32_t wz = 0, l, r;
        if (g_line.online && g_line.is_single_line && !g_line.all_black) {
            wz = clamp32((int32_t)g_line.error * CP2_ALIGN_LINE_KP,
                         -CP2_ALIGN_LINE_MAX, CP2_ALIGN_LINE_MAX);
        }
        l = cmd + wz;
        r = cmd - wz;
        if (wz == 0) Chassis_StraightHold(&l, &r);
        Chassis_Drive4(l, r, l, r);
    } else {
        int32_t l = cmd, r = cmd;
        Chassis_StraightHold(&l, &r);
        Chassis_Drive4(l, r, l, r);
    }
}
