/**
 * @file    chassis_drv.c
 * @brief   全非阻塞亚博四路麦轮底盘驱动（USART6: PC6/PC7, 115200 8N1）
 *          - 零 HAL_Delay：开机配置序列通过非阻塞节拍状态机下发
 *          - 编码器短暂掉帧自动容错续接，绝不触发莫名其妙的永久锁停
 */
#include "chassis_drv.h"
#include "usart.h"
#include <string.h>

#define RX_RING_SIZE 256U
#define RX_RING_MASK (RX_RING_SIZE - 1U)

volatile Chassis_State_t g_chassis;

static volatile uint8_t  s_ring[RX_RING_SIZE];
static volatile uint16_t s_head, s_tail;
static uint8_t           s_rx_byte;

/* $MAll:m1,m2,m3,m4# 解析状态机 */
static uint8_t  s_pst, s_vidx, s_vdig;
static int8_t   s_vsgn;
static uint32_t s_vacc;
static int32_t  s_vbuf[4];

static uint32_t s_last_rx_ms, s_last_upload_ms;
static uint8_t  s_cfg_step;
static uint32_t s_cfg_at;
static uint8_t  s_rev_dead[4];

/* 三轮里程计状态 (M1=FL, M2=RL, M4=RR) */
static uint8_t  s_odo_inited;
static uint32_t s_last_enc_seq, s_last_enc_ms;
static int32_t  s_enc_prev[3], s_enc_cal[3];
static int8_t   s_enc_sign[3];

/* 右前轮自适应积分 */
static int32_t  s_fr_acc;

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
    return (v > hi) ? hi : ((v < lo) ? lo : v);
}
static int32_t abs32(int32_t v)
{
    return (v >= 0) ? v : -v;
}

static char *put_str(char *dst, const char *s)
{
    while (*s) *dst++ = *s++;
    return dst;
}
static char *put_i32(char *dst, int32_t v)
{
    char tmp[12];
    uint32_t mag, n = 0U;
    if (v < 0) { *dst++ = '-'; mag = (uint32_t)(-v); }
    else       { mag = (uint32_t)v; }
    if (!mag)  { *dst++ = '0'; return dst; }
    while (mag) { tmp[n++] = (char)('0' + (mag % 10U)); mag /= 10U; }
    while (n)   { *dst++ = tmp[--n]; }
    return dst;
}

/* 直接写硬件 DR，绝不与 HAL_UART_Receive_IT 抢锁，单帧最多 25 字节 (~2 ms，超时保护 4 ms) */
static void uart6_send(const char *buf, uint16_t len)
{
    uint32_t t0 = HAL_GetTick();
    uint16_t i;
    for (i = 0U; i < len; i++) {
        while ((USART6->SR & USART_SR_TXE) == 0U) {
            if ((uint32_t)(HAL_GetTick() - t0) >= 4U) return;
        }
        USART6->DR = (uint8_t)buf[i];
    }
}
static void uart6_send_str(const char *s)
{
    uart6_send(s, (uint16_t)strlen(s));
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
    if (huart6.RxState == HAL_UART_STATE_READY || (USART6->CR1 & USART_CR1_RXNEIE) == 0U) {
        if (huart6.RxState != HAL_UART_STATE_READY) {
            huart6.RxState = HAL_UART_STATE_READY;
        }
        huart6.Lock = HAL_UNLOCKED;
        rx_clear_err(&huart6);
        (void)HAL_UART_Receive_IT(&huart6, &s_rx_byte, 1U);
    }
    if (!primask) __enable_irq();
}

static void parse_reset(void)
{
    s_pst = 0U; s_vidx = 0U; s_vsgn = 1; s_vacc = 0U; s_vdig = 0U;
}
static void parse_byte(uint8_t c, uint32_t now)
{
    if (c == '$') { parse_reset(); s_pst = 1U; return; }
    switch (s_pst) {
    case 1U: s_pst = (c == 'M' || c == 'm') ? 2U : 0U; break;
    case 2U: s_pst = (c == 'A' || c == 'a') ? 3U : 0U; break;
    case 3U: s_pst = (c == 'L' || c == 'l') ? 4U : 0U; break;
    case 4U: s_pst = (c == 'L' || c == 'l') ? 5U : 0U; break;
    case 5U:
        if (c == ':') { s_vidx = 0U; s_vsgn = 1; s_vacc = 0U; s_vdig = 0U; s_pst = 6U; }
        else parse_reset();
        break;
    case 6U:
        if (c == '-' && s_vdig == 0U) s_vsgn = -1;
        else if (c == '+' && s_vdig == 0U) s_vsgn = 1;
        else if (c >= '0' && c <= '9') {
            if (s_vdig < 10U) { s_vacc = s_vacc * 10U + (uint32_t)(c - '0'); s_vdig++; }
        } else if (c == ',' || c == '#') {
            if (s_vdig == 0U) { parse_reset(); break; }
            s_vbuf[s_vidx] = (s_vsgn < 0) ? -(int32_t)s_vacc : (int32_t)s_vacc;
            if (c == ',') {
                if (s_vidx < 3U) { s_vidx++; s_vsgn = 1; s_vacc = 0U; s_vdig = 0U; }
                else parse_reset();
            } else {
                if (s_vidx == 3U) {
                    g_chassis.enc_total[0] = s_vbuf[0];
                    g_chassis.enc_total[1] = s_vbuf[1];
                    g_chassis.enc_total[2] = s_vbuf[2];
                    g_chassis.enc_total[3] = s_vbuf[3];
                    g_chassis.rx_frames++;
                    s_last_rx_ms = now;
                }
                parse_reset();
            }
        } else if (c != ' ' && c != '\r' && c != '\n') {
            parse_reset();
        }
        break;
    default: parse_reset(); break;
    }
}

static int16_t to_hw_pwm(int32_t permille, uint8_t inv)
{
    permille = clamp32(permille, -CHASSIS_DUTY_MAX, CHASSIS_DUTY_MAX);
    if (inv) permille = -permille;
    return (int16_t)clamp32((permille * CHASSIS_PWM_HW_MAX) / CHASSIS_DUTY_MAX,
                            -CHASSIS_PWM_HW_MAX, CHASSIS_PWM_HW_MAX);
}

static int32_t apply_fr_trim(int32_t fr_cmd)
{
#if CHASSIS_FR_TRIM_ENABLE
    int32_t mag = abs32(fr_cmd);
    if (mag > 0) {
        int32_t sb = CHASSIS_FR_TRIM_OFFSET + (CHASSIS_FR_TRIM_GAIN * mag) / 1000;
        if (sb > CHASSIS_FR_TRIM_MAX) sb = CHASSIS_FR_TRIM_MAX;
        if (mag < CHASSIS_FR_TRIM_MIN_CMD) sb = (sb * mag) / CHASSIS_FR_TRIM_MIN_CMD;
        int32_t tb = clamp32(sb + (int32_t)g_chassis.fr_dyn_trim, 0, CHASSIS_FR_TRIM_MAX);
        int32_t out = (fr_cmd > 0) ? (fr_cmd + tb) : (fr_cmd - tb);
        return clamp32(out, -CHASSIS_DUTY_MAX, CHASSIS_DUTY_MAX);
    }
#endif
    return fr_cmd;
}

static void send_pwm_packet(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
    char buf[40];
    char *p = buf;
    /* 亚博驱动板顺序：M1=FL, M2=RL, M3=FR, M4=RR */
    int16_t m1 = to_hw_pwm(fl, CHASSIS_INV_M1_FL);
    int16_t m2 = to_hw_pwm(rl, CHASSIS_INV_M2_RL);
    int16_t m3 = to_hw_pwm(fr, CHASSIS_INV_M3_FR);
    int16_t m4 = to_hw_pwm(rr, CHASSIS_INV_M4_RR);
    p = put_str(p, "$pwm:");
    p = put_i32(p, m1); *p++ = ',';
    p = put_i32(p, m2); *p++ = ',';
    p = put_i32(p, m3); *p++ = ',';
    p = put_i32(p, m4); *p++ = '#';
    uart6_send(buf, (uint16_t)(p - buf));
}

void Chassis_Init(void)
{
    uint32_t now = HAL_GetTick();
    memset((void *)&g_chassis, 0, sizeof(g_chassis));
    g_chassis.ref_ticks = TRACK_ODO_DEFAULT_TICKS;
    s_head = s_tail = 0U;
    s_last_rx_ms = 0U;
    s_last_upload_ms = now;
    s_cfg_step = 0U;
    s_cfg_at = now;
    s_odo_inited = 0U;
    s_fr_acc = 0;
    memset(s_rev_dead, 0, sizeof(s_rev_dead));
    memset(s_enc_sign, 0, sizeof(s_enc_sign));
    memset(s_enc_cal, 0, sizeof(s_enc_cal));
    parse_reset();
    rx_arm();
}

void Chassis_OnRxCplt(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        uint16_t next = (uint16_t)((s_head + 1U) & RX_RING_MASK);
        if (next != s_tail) { s_ring[s_head] = s_rx_byte; s_head = next; }
        rx_arm();
    }
}

void Chassis_OnRxError(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        rx_clear_err(huart);
        (void)HAL_UART_AbortReceive_IT(huart);
        rx_arm();
    }
}

static void service_config(uint32_t now)
{
    char buf[32];
    char *p;
    if (g_chassis.config_done) return;
    /* 开机 80 ms 后开始非阻塞逐条发送配置，每条间隔 20 ms，完全不阻塞主循环 */
    if (s_cfg_step == 0U && (uint32_t)(now - s_cfg_at) < 80U) return;
    if (s_cfg_step > 0U  && (uint32_t)(now - s_cfg_at) < 20U) return;
    s_cfg_at = now;
    switch (s_cfg_step) {
    case 0U:
        p = put_str(buf, "$mtype:"); p = put_i32(p, CHASSIS_MOTOR_TYPE); p = put_str(p, "#");
        uart6_send(buf, (uint16_t)(p - buf));
        s_cfg_step = 1U;
        break;
    case 1U:
        p = put_str(buf, "$deadzone:"); p = put_i32(p, CHASSIS_MOTOR_DEADZONE); p = put_str(p, "#");
        uart6_send(buf, (uint16_t)(p - buf));
        s_cfg_step = 2U;
        break;
    case 2U:
        uart6_send_str("$upload:1,0,0#");
        s_last_upload_ms = now;
        s_cfg_step = 3U;
        break;
    default:
        send_pwm_packet(0, 0, 0, 0);
        g_chassis.config_done = 1U;
        break;
    }
}

static void update_odometry(uint32_t now)
{
    int32_t cur[3], raw_d[3], d_sgn[3], cmd_w[3];
    int32_t d_left = 0, d_right = 0, d_fwd = 0, d_yaw = 0, dt_ms;
    uint8_t lcnt = 0U, rok = 0U, i;

    g_chassis.enc_fresh = 0U;
    if (!g_chassis.enc_online) {
        g_chassis.odo_valid    = 0U;
        g_chassis.last_d_fwd   = 0;
        g_chassis.last_d_yaw   = 0;
        g_chassis.enc_abs_sum  = 0;
        g_chassis.yaw_rate_mms = 0;
        return;
    }

    cur[0] = g_chassis.enc_total[0]; /* M1 FL */
    cur[1] = g_chassis.enc_total[1]; /* M2 RL */
    cur[2] = g_chassis.enc_total[3]; /* M4 RR */

    if (!s_odo_inited) {
        for (i = 0U; i < 3U; i++) s_enc_prev[i] = cur[i];
        s_last_enc_seq = g_chassis.rx_frames;
        s_last_enc_ms  = now;
        s_odo_inited   = 1U;
        return;
    }

    if (g_chassis.rx_frames == s_last_enc_seq) {
        if ((uint32_t)(now - s_last_enc_ms) >= 140U) {
            g_chassis.last_d_fwd   = 0;
            g_chassis.last_d_yaw   = 0;
            g_chassis.enc_abs_sum  = 0;
            g_chassis.yaw_rate_mms = 0;
        }
        return;
    }

    dt_ms = clamp32((int32_t)(now - s_last_enc_ms), 10, 200);
    s_last_enc_seq = g_chassis.rx_frames;
    s_last_enc_ms  = now;
    g_chassis.enc_fresh = 1U;

    cmd_w[0] = g_chassis.cmd[0]; /* FL */
    cmd_w[1] = g_chassis.cmd[2]; /* RL */
    cmd_w[2] = g_chassis.cmd[3]; /* RR */

    for (i = 0U; i < 3U; i++) {
        raw_d[i] = cur[i] - s_enc_prev[i];
        s_enc_prev[i] = cur[i];
        d_sgn[i] = 0;
        if (abs32(raw_d[i]) > 1500) raw_d[i] = 0;
        if (s_enc_sign[i] == 0 && cmd_w[i] > 200) {
            s_enc_cal[i] += raw_d[i];
            if (s_enc_cal[i] >= 25)       s_enc_sign[i] = 1;
            else if (s_enc_cal[i] <= -25) s_enc_sign[i] = -1;
        }
        if (s_enc_sign[i] != 0)    d_sgn[i] = raw_d[i] * (int32_t)s_enc_sign[i];
        else if (cmd_w[i] > 200)   d_sgn[i] = abs32(raw_d[i]);
    }

    if (s_enc_sign[0]) { d_left += d_sgn[0]; lcnt++; }
    if (s_enc_sign[1]) { d_left += d_sgn[1]; lcnt++; }
    if (lcnt == 2U) d_left /= 2;
    if (s_enc_sign[2]) { d_right = d_sgn[2]; rok = 1U; }

    if (lcnt > 0U && rok) {
        g_chassis.odo_valid = 1U;
        d_fwd = (d_left + d_right) / 2;
        d_yaw = d_left - d_right;
    } else {
        g_chassis.odo_valid = 0U;
        d_fwd = (d_sgn[0] + d_sgn[1] + d_sgn[2]) / 3;
        d_yaw = 0;
    }

    if (d_fwd > 0) g_chassis.total_dist_ticks += d_fwd;
    g_chassis.signed_fwd_ticks += d_fwd;
    g_chassis.signed_yaw_ticks += d_yaw;
    g_chassis.last_d_fwd  = d_fwd;
    g_chassis.last_d_yaw  = d_yaw;
    g_chassis.enc_abs_sum = abs32(raw_d[0]) + abs32(raw_d[1]) + abs32(raw_d[2]);

    if (g_chassis.odo_valid && g_chassis.ref_ticks > 0) {
        int32_t ym = (Chassis_TicksToMm(d_yaw * 10) * 100) / dt_ms;
        g_chassis.yaw_rate_mms = (ym + g_chassis.yaw_rate_mms) / 2;
    } else {
        g_chassis.yaw_rate_mms = 0;
    }
}

void Chassis_Update(uint32_t now)
{
    service_config(now);

    while (s_tail != s_head) {
        uint8_t c = s_ring[s_tail];
        s_tail = (uint16_t)((s_tail + 1U) & RX_RING_MASK);
        parse_byte(c, now);
    }

    g_chassis.enc_online = (g_chassis.rx_frames > 0U &&
                            (uint32_t)(now - s_last_rx_ms) <= CHASSIS_ENC_TIMEOUT_MS) ? 1U : 0U;

    /* 自愈：保证 RXNEIE 永不关闭（临界区保护，不与正在收帧的 ISR 抢锁） */
    if (huart6.RxState == HAL_UART_STATE_READY ||
        (USART6->CR1 & USART_CR1_RXNEIE) == 0U) {
        rx_arm();
    }

    /* 若驱动板晚于主控上电，每 500 ms 非阻塞重发 $upload:1,0,0# */
    if (g_chassis.config_done && !g_chassis.enc_online &&
        (uint32_t)(now - s_last_upload_ms) >= 500U) {
        s_last_upload_ms = now;
        uart6_send_str("$upload:1,0,0#");
    }

    update_odometry(now);
}

static int32_t slew_one(int32_t cur, int32_t tgt)
{
    int32_t diff = tgt - cur;
    int32_t step = (((cur > 0 && tgt < cur) || (cur < 0 && tgt > cur))
                    ? CHASSIS_SLEW_DECEL : CHASSIS_SLEW_ACCEL);
    if ((cur > 0 && tgt < 0 && cur <= step) || (cur < 0 && tgt > 0 && -cur <= step))
        return 0;
    if (diff > step)  return cur + step;
    if (diff < -step) return cur - step;
    return tgt;
}

static void stall_update(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
    int32_t mx = abs32(fl);
    if (abs32(fr) > mx) mx = abs32(fr);
    if (abs32(rl) > mx) mx = abs32(rl);
    if (abs32(rr) > mx) mx = abs32(rr);

    if (!g_chassis.enc_online || mx < 160) {
        g_chassis.stall_ms = 0U; g_chassis.stall_boost = 0; return;
    }
    if (g_chassis.enc_fresh && g_chassis.enc_abs_sum >= 6) {
        /* 破静摩擦转起来后平缓撤力，避免瞬间掉回低速再次趴窝 */
        g_chassis.stall_ms = 0U;
        g_chassis.stall_boost = (g_chassis.stall_boost > 25) ? (int16_t)(g_chassis.stall_boost - 25) : 0;
        return;
    }
    if (g_chassis.enc_abs_sum <= 3) {
        if (g_chassis.stall_ms < 60000U) g_chassis.stall_ms += AGV_LOOP_MS;
        if (g_chassis.stall_ms >= 4000U) {
            g_chassis.stall_boost = 120;
        } else if (g_chassis.stall_ms >= 80U) {
            int32_t steps = (int32_t)((g_chassis.stall_ms - 80U) / 40U) + 1;
            g_chassis.stall_boost = (int16_t)clamp32(steps * 50, 0, 260);
        }
    }
}

static int32_t add_boost(int32_t v, int32_t b)
{
    if (b <= 0 || abs32(v) < 60) return v;
    return (v > 0) ? clamp32(v + b, 0, CHASSIS_DUTY_MAX)
                   : clamp32(v - b, -640, 0);
}

void Chassis_Drive4(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
    int32_t tgt[4];
    uint8_t i;
    if (!g_chassis.config_done) return;

    stall_update(fl, fr, rl, rr);
    if (g_chassis.stall_boost > 0) {
        fl = add_boost(fl, g_chassis.stall_boost);
        fr = add_boost(fr, g_chassis.stall_boost);
        rl = add_boost(rl, g_chassis.stall_boost);
        rr = add_boost(rr, g_chassis.stall_boost);
    }

    tgt[0] = clamp32(fl, -CHASSIS_DUTY_MAX, CHASSIS_DUTY_MAX);
    tgt[1] = clamp32(fr, -CHASSIS_DUTY_MAX, CHASSIS_DUTY_MAX);
    tgt[2] = clamp32(rl, -CHASSIS_DUTY_MAX, CHASSIS_DUTY_MAX);
    tgt[3] = clamp32(rr, -CHASSIS_DUTY_MAX, CHASSIS_DUTY_MAX);

    for (i = 0U; i < 4U; i++) {
        int32_t cur = g_chassis.cmd[i];
        if (s_rev_dead[i] > 0U) {
            s_rev_dead[i]--;
            g_chassis.cmd[i] = 0;
            continue;
        }
        g_chassis.cmd[i] = slew_one(cur, tgt[i]);
        if (g_chassis.cmd[i] == 0 &&
            ((cur > 0 && tgt[i] < 0) || (cur < 0 && tgt[i] > 0))) {
            s_rev_dead[i] = CHASSIS_REV_DEAD_TICKS;
        }
    }

    send_pwm_packet(g_chassis.cmd[0],
                    apply_fr_trim(g_chassis.cmd[1]),
                    g_chassis.cmd[2],
                    g_chassis.cmd[3]);
}

void Chassis_DriveRaw4(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
    if (!g_chassis.config_done) return;
    g_chassis.cmd[0] = fl; g_chassis.cmd[1] = fr;
    g_chassis.cmd[2] = rl; g_chassis.cmd[3] = rr;
    /* 刹车直发同样叠加右前轮补偿，消除点刹瞬间左右制动力不对称引起的车尾甩偏 */
    send_pwm_packet(fl, apply_fr_trim(fr), rl, rr);
}

void Chassis_Strafe(int32_t vy)
{
    /* X 型麦轮纯横向平移：FL=+vy, FR=-vy, RL=-vy, RR=+vy */
    Chassis_Drive4(vy, -vy, -vy, vy);
}

void Chassis_Stop(void)
{
    uint8_t i;
    for (i = 0U; i < 4U; i++) { g_chassis.cmd[i] = 0; s_rev_dead[i] = 0U; }
    g_chassis.stall_ms = 0U;
    g_chassis.stall_boost = 0;
    if (g_chassis.config_done) send_pwm_packet(0, 0, 0, 0);
}

void Chassis_MecanumMix(int32_t vx, int32_t wz, int32_t *fl, int32_t *fr, int32_t *rl, int32_t *rr)
{
    *fl = clamp32(vx + wz, TRACK_INNER_MIN, CHASSIS_DUTY_MAX);
    *fr = clamp32(vx - wz, TRACK_INNER_MIN, CHASSIS_DUTY_MAX);
    *rl = clamp32(vx + wz, TRACK_INNER_MIN, CHASSIS_DUTY_MAX);
    *rr = clamp32(vx - wz, TRACK_INNER_MIN, CHASSIS_DUTY_MAX);
}

void Chassis_StraightHold(int32_t *left, int32_t *right)
{
    int32_t corr;
    if (!g_chassis.odo_valid) return;
    corr = clamp32((g_chassis.yaw_rate_mms * 40) / 100, -70, 70);
    *left  -= corr;
    *right += corr;
}

void Chassis_AdaptFR(uint8_t allow, int32_t err_filt_x10)
{
    int32_t step;
    if (!allow) return;
    s_fr_acc = clamp32(s_fr_acc - err_filt_x10, -160, 160);
    step = s_fr_acc / 40;
    if (step != 0) {
        step = clamp32(step, -4, 4);
        s_fr_acc -= step * 40;
        g_chassis.fr_dyn_trim = (int16_t)clamp32((int32_t)g_chassis.fr_dyn_trim + step, -200, 200);
    }
}

void Chassis_ZeroOdo(void)
{
    g_chassis.total_dist_ticks = 0;
}

void Chassis_CalibrateRef(int32_t seg_ticks)
{
    /* 仅接受物理合理区间 (默认 5460 的 ±30%: 3800..7100)，防止中途编码器掉帧污染全局里程标尺 */
    if (seg_ticks >= 3800 && seg_ticks <= 7100) {
        g_chassis.ref_ticks = seg_ticks;
        g_chassis.ref_calibrated = 1U;
    }
}

int32_t Chassis_TicksToMm(int32_t ticks)
{
    return (g_chassis.ref_ticks > 0) ? ((ticks * TRACK_ODO_REF_MM) / g_chassis.ref_ticks) : 0;
}

int32_t Chassis_MmToTicks(int32_t mm)
{
    return (g_chassis.ref_ticks * mm) / TRACK_ODO_REF_MM;
}
