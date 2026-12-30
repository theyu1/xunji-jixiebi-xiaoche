/**
 * @file    arm_drv.c
 * @brief   全非阻塞三轴 Emm_V5.0 闭环步进机械臂 + SG90 夹爪控制
 *          - 彻底移除所有运行期 HAL_Delay 和阻塞式 HAL_UART_Transmit
 *          - USART3 走 16 槽非阻塞发送队列，帧间自动间隔 ARM_TX_GAP_MS (12 ms)
 *          - 底座旋转发单轴立即执行指令 + 先清堵转保护，绝不再出现“转不动 90°”
 */
#include "arm_drv.h"
#include "usart.h"
#include "tim.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define EMM_CKSUM       0x6BU
#define TXQ_CAP         24U
#define TXQ_MAX_BYTES   20U

typedef struct {
    uint8_t len;
    uint8_t data[TXQ_MAX_BYTES];
} ArmTxItem_t;

volatile Arm_State_t g_arm;

static ArmTxItem_t s_txq[TXQ_CAP];
static uint8_t     s_qhead, s_qtail;
static uint32_t    s_last_tx_ms;

static Arm_Joints_t s_cur_j = { 0.0f, 0.0f, 90.0f };
static uint32_t     s_move_done_ms;
static uint8_t      s_move_active;

/* 开机非阻塞初始化小状态机 */
static uint8_t      s_boot_step;
static uint32_t     s_boot_wait_ms;

/* 非阻塞夹爪平滑步进 */
static uint8_t      s_grip_active, s_grip_enabled, s_grip_target;
static uint32_t     s_grip_tick_ms;

/* ======================== USART3 非阻塞发送队列 ======================== */
static void uart3_write_nolock(const uint8_t *buf, uint8_t len)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t i;
    for (i = 0U; i < len; i++) {
        while ((USART3->SR & USART_SR_TXE) == 0U) {
            if ((uint32_t)(HAL_GetTick() - t0) >= 3U) return;
        }
        USART3->DR = buf[i];
    }
}

static void txq_push(const uint8_t *buf, uint8_t len)
{
    uint8_t next = (uint8_t)((s_qhead + 1U) % TXQ_CAP);
    if (len == 0U || len > TXQ_MAX_BYTES || next == s_qtail) return;
    s_txq[s_qhead].len = len;
    memcpy(s_txq[s_qhead].data, buf, len);
    s_qhead = next;
}

static void txq_service(uint32_t now)
{
    if (s_qtail == s_qhead) {
        g_arm.tx_pending = 0U;
        return;
    }
    if ((uint32_t)(now - s_last_tx_ms) < ARM_TX_GAP_MS) {
        g_arm.tx_pending = (uint8_t)((s_qhead + TXQ_CAP - s_qtail) % TXQ_CAP);
        return;
    }
    uart3_write_nolock(s_txq[s_qtail].data, s_txq[s_qtail].len);
    s_qtail = (uint8_t)((s_qtail + 1U) % TXQ_CAP);
    s_last_tx_ms = now;
    g_arm.tx_pending = (uint8_t)((s_qhead + TXQ_CAP - s_qtail) % TXQ_CAP);
}

/* ======================== Emm_V5.0 协议组帧 ======================== */
static void emm_en(uint8_t id, uint8_t en)
{
    uint8_t b[6] = { id, 0xF3U, 0xABU, en ? 1U : 0U, 0U, EMM_CKSUM };
    txq_push(b, sizeof(b));
}
static void emm_clear_clog(uint8_t id)
{
    uint8_t b[4] = { id, 0x0EU, 0x52U, EMM_CKSUM };
    txq_push(b, sizeof(b));
}
static void emm_zero_curpos(uint8_t id)
{
    uint8_t b[4] = { id, 0x0AU, 0x6DU, EMM_CKSUM };
    txq_push(b, sizeof(b));
}
static void emm_origin_params(uint8_t id, uint16_t vel, uint32_t tm, uint16_t sl_ma)
{
    uint8_t b[20];
    b[0]  = id;    b[1]  = 0x4CU; b[2]  = 0xAEU; b[3]  = 0U; /* svF=0 不写Flash */
    b[4]  = 0U;    /* o_mode = EMM_ORIGIN_NEAR */
    b[5]  = 0U;    /* o_dir  = CW */
    b[6]  = (uint8_t)(vel >> 8);  b[7]  = (uint8_t)vel;
    b[8]  = (uint8_t)(tm >> 24);  b[9]  = (uint8_t)(tm >> 16);
    b[10] = (uint8_t)(tm >> 8);   b[11] = (uint8_t)tm;
    b[12] = (uint8_t)(300U >> 8); b[13] = (uint8_t)(300U & 0xFFU);
    b[14] = (uint8_t)(sl_ma >> 8);b[15] = (uint8_t)sl_ma;
    b[16] = 0U;    b[17] = 30U;   /* sl_ms = 30 */
    b[18] = 0U;    /* potF = 0 */
    b[19] = EMM_CKSUM;
    txq_push(b, sizeof(b));
}
static void emm_origin_trigger(uint8_t id, uint8_t sync_flag)
{
    uint8_t b[5] = { id, 0x9AU, 0U, sync_flag ? 1U : 0U, EMM_CKSUM };
    txq_push(b, sizeof(b));
}
static void emm_pos_abs(uint8_t id, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, uint8_t sync_flag)
{
    uint8_t b[13];
    b[0]  = id;    b[1]  = 0xFDU; b[2]  = dir;
    b[3]  = (uint8_t)(vel >> 8);  b[4]  = (uint8_t)vel;
    b[5]  = acc;
    b[6]  = (uint8_t)(clk >> 24); b[7]  = (uint8_t)(clk >> 16);
    b[8]  = (uint8_t)(clk >> 8);  b[9]  = (uint8_t)clk;
    b[10] = 1U;    /* raF = 1 绝对位置 */
    b[11] = sync_flag ? 1U : 0U;
    b[12] = EMM_CKSUM;
    txq_push(b, sizeof(b));
}
static void emm_sync_go(void)
{
    uint8_t b[4] = { 0x00U, 0xFFU, 0x66U, EMM_CKSUM };
    txq_push(b, sizeof(b));
}

/* ======================== 几何逆解与运动学 ======================== */
static uint8_t calc_dir(float signed_deg, uint8_t inv)
{
    uint8_t d = (signed_deg >= 0.0f) ? 0U : 1U;
    return inv ? (d ^ 1U) : d;
}
static uint32_t deg_to_pulses(float deg_abs)
{
    if (deg_abs < 0.0f) deg_abs = -deg_abs;
    return (uint32_t)((deg_abs / 360.0f) * ARM_STEPS_PER_REV * ARM_GEAR_RATIO + 0.5f);
}
static uint8_t valid_joints(Arm_Joints_t j)
{
    return (j.rot_deg  >= ARM_ROT_MIN  && j.rot_deg  <= ARM_ROT_MAX &&
            j.low_deg  >= ARM_LOW_MIN  && j.low_deg  <= ARM_LOW_MAX &&
            j.high_deg >= ARM_HIGH_MIN && j.high_deg <= ARM_HIGH_MAX) ? 1U : 0U;
}
static uint8_t solve_ik_cyl(float yaw_deg, float r_ee, float z_mm, Arm_Joints_t *out)
{
    float rrot = r_ee - ARM_EE_MM;
    float rside, l1_2, l2_2, rs_2, ce, ca, h_rel, low_r;
    if (rrot < 0.0f) return 0U;
    rside = sqrtf(rrot * rrot + z_mm * z_mm);
    if (rside < 1e-3f) return 0U;
    l1_2 = ARM_LOW_MM * ARM_LOW_MM;
    l2_2 = ARM_HIGH_MM * ARM_HIGH_MM;
    rs_2 = rside * rside;
    ce = (l1_2 + l2_2 - rs_2) / (2.0f * ARM_LOW_MM * ARM_HIGH_MM);
    ca = (l1_2 - l2_2 + rs_2) / (2.0f * ARM_LOW_MM * rside);
    if (ce < -1.0f || ce > 1.0f || ca < -1.0f || ca > 1.0f) return 0U;
    h_rel = (float)M_PI - acosf(ce);
    low_r = atan2f(rrot, z_mm) - acosf(ca);
    out->rot_deg  = yaw_deg;
    out->low_deg  = low_r * (180.0f / (float)M_PI);
    out->high_deg = (h_rel + low_r) * (180.0f / (float)M_PI);
    return valid_joints(*out);
}
static uint32_t estimate_ms(Arm_Joints_t from, Arm_Joints_t to, uint16_t rpm)
{
    float d1 = fabsf(to.rot_deg  - from.rot_deg);
    float d2 = fabsf(to.low_deg  - from.low_deg);
    float d3 = fabsf(to.high_deg - from.high_deg);
    float dm = d1;
    if (d2 > dm) dm = d2;
    if (d3 > dm) dm = d3;
    float motor_deg = dm * ARM_GEAR_RATIO;
    uint32_t tx_overhead = (uint32_t)(((s_qhead + TXQ_CAP - s_qtail) % TXQ_CAP) * ARM_TX_GAP_MS);
    if (!rpm) rpm = 30U;
    return tx_overhead + ARM_MOTION_MARGIN_MS + (uint32_t)ceilf(motor_deg * 1000.0f / (6.0f * (float)rpm));
}

static int16_t round_deg_i16(float deg)
{
    return (int16_t)(deg + (deg >= 0.0f ? 0.5f : -0.5f));
}

/* ======================== 夹爪 PWM 硬件输出 ======================== */
static void grip_hw_angle(uint8_t deg)
{
    uint32_t pulse;
    if (deg < 10U)  deg = 10U;
    if (deg > 170U) deg = 170U;
    pulse = 500U + ((uint32_t)deg * 2000U) / 180U;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
    g_arm.grip_deg = deg;
}

/* ======================== 公共接口 ======================== */
void ArmDrv_Init(void)
{
    memset((void *)&g_arm, 0, sizeof(g_arm));
    s_qhead = s_qtail = 0U;
    s_last_tx_ms = HAL_GetTick();
    s_cur_j.rot_deg = 0.0f; s_cur_j.low_deg = 0.0f; s_cur_j.high_deg = 90.0f;
    s_move_active = 0U;
    s_boot_step = 0U;
    s_grip_active = 0U;
    s_grip_enabled = 0U;
    g_arm.grip_deg = GRIP_OPEN_DEG;
    g_arm.low_deg  = 0;
    g_arm.high_deg = 90;
}

void ArmDrv_StartBootInit(uint32_t now)
{
    s_boot_step = 1U;
    s_boot_wait_ms = now + 60U; /* 开机留 60 ms 给驱动板稳定 */
    g_arm.ready = 0U;
    g_arm.busy  = 1U;
}

void ArmDrv_StopHoldGrip(void)
{
    uint8_t b_int[4] = { 0x00U, 0x9CU, 0x48U, EMM_CKSUM };
    uint8_t b_stp[5] = { 0x00U, 0xFEU, 0x98U, 0x00U, EMM_CKSUM };
    s_qhead = s_qtail = 0U;
    s_boot_step = 0U;
    s_move_active = 0U;
    s_grip_active = 0U;
    uart3_write_nolock(b_int, sizeof(b_int));
    uart3_write_nolock(b_stp, sizeof(b_stp));
    g_arm.tx_pending = 0U;
    g_arm.ready = 0U;
    g_arm.busy  = 0U;
}

void ArmDrv_EmergencyStop(void)
{
    ArmDrv_StopHoldGrip();
    ArmDrv_GripperRelax();
}

uint8_t ArmDrv_TurnYaw(int16_t target_yaw_deg, uint32_t now)
{
    Arm_Joints_t tgt = s_cur_j;
    float rot_off;
    if (!g_arm.ready) return 0U;
    tgt.rot_deg = (float)target_yaw_deg;
    if (!valid_joints(tgt)) return 0U;

    /* 关键：纯底座转动先清轴 1 堵转保护，再发单轴立即执行指令(snF=0)，不依赖三轴广播同步！ */
    emm_clear_clog(ARM_ID_ROT);
    rot_off = tgt.rot_deg;
    emm_pos_abs(ARM_ID_ROT,
                calc_dir(rot_off, ARM_INV_ROT),
                ARM_YAW_VEL_RPM,
                ARM_YAW_ACC,
                deg_to_pulses(rot_off),
                0U);

    s_move_done_ms = now + estimate_ms(s_cur_j, tgt, ARM_YAW_VEL_RPM);
    s_cur_j = tgt;
    g_arm.yaw_deg = target_yaw_deg;
    s_move_active = 1U;
    g_arm.busy = 1U;
    return 1U;
}

uint8_t ArmDrv_MoveCyl(float yaw_deg, float r_mm, float z_mm, uint16_t rpm, uint8_t acc, uint32_t now)
{
    Arm_Joints_t tgt;
    if (!g_arm.ready) return 0U;
    if (!solve_ik_cyl(yaw_deg, r_mm, z_mm, &tgt)) return 0U;

    /* 每次抓放前先清大小臂堵转保护，防止 385mm 远伸满力矩后偶发保护锁死 */
    emm_clear_clog(ARM_ID_LOW);
    emm_clear_clog(ARM_ID_HIGH);
    emm_pos_abs(ARM_ID_ROT,  calc_dir(tgt.rot_deg,         ARM_INV_ROT),  rpm, acc, deg_to_pulses(tgt.rot_deg),         1U);
    emm_pos_abs(ARM_ID_LOW,  calc_dir(tgt.low_deg,         ARM_INV_LOW),  rpm, acc, deg_to_pulses(tgt.low_deg),         1U);
    emm_pos_abs(ARM_ID_HIGH, calc_dir(tgt.high_deg - 90.0f,ARM_INV_HIGH), rpm, acc, deg_to_pulses(tgt.high_deg - 90.0f),1U);
    emm_sync_go();

    s_move_done_ms = now + estimate_ms(s_cur_j, tgt, rpm);
    s_cur_j = tgt;
    g_arm.yaw_deg  = (int16_t)(tgt.rot_deg + (tgt.rot_deg >= 0.0f ? 0.5f : -0.5f));
    g_arm.low_deg  = round_deg_i16(tgt.low_deg);
    g_arm.high_deg = round_deg_i16(tgt.high_deg);
    s_move_active = 1U;
    g_arm.busy = 1U;
    return 1U;
}

uint8_t ArmDrv_RetractHome(uint32_t now)
{
    return ArmDrv_MoveCyl(s_cur_j.rot_deg, 266.0f, 140.0f, ARM_PICK_VEL_RPM, ARM_PICK_ACC, now);
}

void ArmDrv_GripperSet(uint8_t target_deg, uint32_t now)
{
    if (!s_grip_enabled) {
        HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
        s_grip_enabled = 1U;
        grip_hw_angle(target_deg);
        s_grip_target  = target_deg;
        s_grip_active  = 1U;
        s_grip_tick_ms = now + GRIP_SETTLE_MS;
        g_arm.busy     = 1U;
        return;
    }
    s_grip_target  = target_deg;
    s_grip_active  = 1U;
    s_grip_tick_ms = now;
    g_arm.busy     = 1U;
}

void ArmDrv_GripperRelax(void)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
    s_grip_enabled = 0U;
    s_grip_active  = 0U;
}

uint8_t ArmDrv_IsBusy(void)
{
    return (s_boot_step != 0U || s_move_active || s_grip_active || s_qhead != s_qtail) ? 1U : 0U;
}

void ArmDrv_Update(uint32_t now)
{
    txq_service(now);

    /* 1. 开机非阻塞初始化序列（解堵 -> 使能 -> 同步单圈就近回零 -> 清零坐标） */
    if (s_boot_step != 0U) {
        if (s_qhead == s_qtail && (int32_t)(now - s_boot_wait_ms) >= 0) {
            switch (s_boot_step) {
            case 1U:
                /* 上电同步复位夹爪至张开位 (90°)，与三轴回零并行执行不增加启动时间 */
                HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
                s_grip_enabled = 1U;
                grip_hw_angle(GRIP_OPEN_DEG);
                s_grip_target  = GRIP_OPEN_DEG;
                s_grip_active  = 0U;

                emm_clear_clog(ARM_ID_ROT);
                emm_clear_clog(ARM_ID_LOW);
                emm_clear_clog(ARM_ID_HIGH);
                emm_en(ARM_ID_ROT, 1U);
                emm_en(ARM_ID_LOW, 1U);
                emm_en(ARM_ID_HIGH, 1U);
                s_boot_wait_ms = now + 100U;
                s_boot_step = 2U;
                break;
            case 2U:
#if ARM_HOME_ENABLE_NEAR
                emm_origin_params(ARM_ID_ROT,  ARM_HOME_VEL_RPM, ARM_HOME_WAIT_MS, 800U);
                emm_origin_params(ARM_ID_LOW,  ARM_HOME_VEL_RPM, ARM_HOME_WAIT_MS, 450U);
                emm_origin_params(ARM_ID_HIGH, ARM_HOME_VEL_RPM, ARM_HOME_WAIT_MS, 600U);
                emm_origin_trigger(ARM_ID_ROT,  1U);
                emm_origin_trigger(ARM_ID_LOW,  1U);
                emm_origin_trigger(ARM_ID_HIGH, 1U);
                emm_sync_go();
                s_boot_wait_ms = now + ARM_HOME_WAIT_MS + 100U;
                s_boot_step = 3U;
#else
                s_boot_step = 3U;
                s_boot_wait_ms = now;
#endif
                break;
            case 3U:
                emm_zero_curpos(ARM_ID_ROT);
                emm_zero_curpos(ARM_ID_LOW);
                emm_zero_curpos(ARM_ID_HIGH);
                s_boot_wait_ms = now + 80U;
                s_boot_step = 4U;
                break;
            default:
                s_cur_j.rot_deg = 0.0f; s_cur_j.low_deg = 0.0f; s_cur_j.high_deg = 90.0f;
                g_arm.yaw_deg  = 0;
                g_arm.low_deg  = 0;
                g_arm.high_deg = 90;
                g_arm.ready    = 1U;
                s_boot_step    = 0U;
                break;
            }
        }
    }

    /* 2. 步进运动到位计时 */
    if (s_move_active && s_qhead == s_qtail && (int32_t)(now - s_move_done_ms) >= 0) {
        s_move_active = 0U;
    }

    /* 3. 夹爪非阻塞平滑步进 */
    if (s_grip_active && (int32_t)(now - s_grip_tick_ms) >= 0) {
        if (g_arm.grip_deg != s_grip_target) {
            uint8_t next = (g_arm.grip_deg > s_grip_target) ? (uint8_t)(g_arm.grip_deg - 1U)
                                                            : (uint8_t)(g_arm.grip_deg + 1U);
            grip_hw_angle(next);
            s_grip_tick_ms = now + ((next == s_grip_target) ? GRIP_SETTLE_MS : GRIP_STEP_MS);
        } else {
            s_grip_active = 0U;
        }
    }

    g_arm.busy = ArmDrv_IsBusy();
}
