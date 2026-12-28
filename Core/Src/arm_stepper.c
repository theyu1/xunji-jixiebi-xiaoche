#include "arm_stepper.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define RAD2DEG(r) ((r) * 180.0f / M_PI)

/* 初始姿态基准角：下臂竖直(0°)、上臂水平(90°)、底座居中(0°)
 * 上电时将机械臂摆到此姿态并调用 Arm_Stepper_ZeroAll()，电机内部计数器即以此为 0 脉冲 */
#define HOME_ROT_DEG    0.0f
#define HOME_LOW_DEG    0.0f
#define HOME_HIGH_DEG   90.0f

static uint32_t deg_to_pulses(float deg_abs, float gear_ratio)
{
    float pulses = (deg_abs / 360.0f) * ARM_STEPS_PER_REV * gear_ratio;
    if (pulses < 0.0f) pulses = -pulses;
    return (uint32_t)(pulses + 0.5f);
}

static uint8_t calc_dir(float signed_deg, uint8_t invert_flag)
{
    uint8_t dir = (signed_deg >= 0.0f) ? EMM_DIR_CW : EMM_DIR_CCW;
    if (invert_flag) {
        dir = (dir == EMM_DIR_CW) ? EMM_DIR_CCW : EMM_DIR_CW;
    }
    return dir;
}

void Arm_Stepper_Init(UART_HandleTypeDef *huart)
{
    Emm_V5_Init(huart);
}

void Arm_Stepper_EnableAll(bool enable)
{
    Emm_V5_En_Control(ARM_ID_ROT,  enable, false);
    HAL_Delay(5);
    Emm_V5_En_Control(ARM_ID_LOW,  enable, false);
    HAL_Delay(5);
    Emm_V5_En_Control(ARM_ID_HIGH, enable, false);
    HAL_Delay(5);
}

void Arm_Stepper_ZeroAll(void)
{
    Emm_V5_Reset_CurPos_To_Zero(ARM_ID_ROT);
    HAL_Delay(10);
    Emm_V5_Reset_CurPos_To_Zero(ARM_ID_LOW);
    HAL_Delay(10);
    Emm_V5_Reset_CurPos_To_Zero(ARM_ID_HIGH);
    HAL_Delay(10);
}

void Arm_Stepper_StopAll(void)
{
    Emm_V5_Stop_Now(EMM_V5_BROADCAST_ADDR, false);
}

void Arm_Stepper_JogSingleDeg(uint8_t motor_id, float delta_deg, uint16_t vel_rpm)
{
    float ratio = 1.0f;
    uint8_t inv = 0;

    if (motor_id == ARM_ID_ROT) {
        ratio = ARM_GEAR_RATIO_ROT;
        inv   = ARM_INVERT_ROT;
    } else if (motor_id == ARM_ID_LOW) {
        ratio = ARM_GEAR_RATIO_LOW;
        inv   = ARM_INVERT_LOW;
    } else if (motor_id == ARM_ID_HIGH) {
        ratio = ARM_GEAR_RATIO_HIGH;
        inv   = ARM_INVERT_HIGH;
    } else {
        return;
    }

    uint8_t dir = calc_dir(delta_deg, inv);
    uint32_t clk = deg_to_pulses(fabsf(delta_deg), ratio);

    /* 单轴相对位置模式，立即执行 (raF=false, snF=false) */
    Emm_V5_Pos_Control(motor_id, dir, vel_rpm, ARM_DEFAULT_ACC, clk, EMM_POS_REL, false);
}

static bool valid_joints(ArmJointsDeg_t j)
{
    return j.rot_deg >= ARM_ROT_MIN_DEG && j.rot_deg <= ARM_ROT_MAX_DEG &&
           j.low_deg >= ARM_LOW_MIN_DEG && j.low_deg <= ARM_LOW_MAX_DEG &&
           j.high_deg >= ARM_HIGH_MIN_DEG && j.high_deg <= ARM_HIGH_MAX_DEG;
}

bool Arm_FK_Solve(ArmJointsDeg_t j, float *x, float *y, float *z)
{
    float a = j.rot_deg * (M_PI/180.0f);
    float b = j.low_deg * (M_PI/180.0f);
    float c = j.high_deg * (M_PI/180.0f);
    float r;
    if (!x || !y || !z || !valid_joints(j)) return false;
    r = ARM_LOW_SHANK_MM*sinf(b) + ARM_HIGH_SHANK_MM*sinf(c) + ARM_EE_OFFSET_MM;
    *x = r*sinf(a);
    *y = r*cosf(a);
    *z = ARM_LOW_SHANK_MM*cosf(b) + ARM_HIGH_SHANK_MM*cosf(c);
    return true;
}

bool Arm_Stepper_MoveJointsSync(ArmJointsDeg_t target, uint16_t vel_rpm, uint8_t acc)
{
    if (!valid_joints(target) || !vel_rpm || Emm_TxFailed()) return false;
    /* 2. 计算相对逻辑零位（HOME_POSE）的绝对偏移角 */
    float rot_offset  = target.rot_deg  - HOME_ROT_DEG;
    float low_offset  = target.low_deg  - HOME_LOW_DEG;
    float high_offset = target.high_deg - HOME_HIGH_DEG;

    /* 3. 逐轴下发绝对位置指令，并将多机同步标志 snF 置 true（暂存不立即动） */
    Emm_V5_Pos_Control(ARM_ID_ROT,
                       calc_dir(rot_offset, ARM_INVERT_ROT),
                       vel_rpm, acc,
                       deg_to_pulses(fabsf(rot_offset), ARM_GEAR_RATIO_ROT),
                       EMM_POS_ABS, true);
    HAL_Delay(3);

    Emm_V5_Pos_Control(ARM_ID_LOW,
                       calc_dir(low_offset, ARM_INVERT_LOW),
                       vel_rpm, acc,
                       deg_to_pulses(fabsf(low_offset), ARM_GEAR_RATIO_LOW),
                       EMM_POS_ABS, true);
    HAL_Delay(3);

    Emm_V5_Pos_Control(ARM_ID_HIGH,
                       calc_dir(high_offset, ARM_INVERT_HIGH),
                       vel_rpm, acc,
                       deg_to_pulses(fabsf(high_offset), ARM_GEAR_RATIO_HIGH),
                       EMM_POS_ABS, true);
    HAL_Delay(3);

    /* 4. 广播同步触发，三轴同时启动 */
    Emm_V5_Synchronous_motion(EMM_V5_BROADCAST_ADDR);
    return !Emm_TxFailed();
}

bool Arm_IK_Solve(float x_mm, float y_mm, float z_mm, ArmJointsDeg_t *out_joints)
{
    if (out_joints == NULL) return false;
    /* atan2 and valid_joints enforce the bounded +/-110 degree yaw. */

    float rrot_ee = sqrtf(x_mm*x_mm+y_mm*y_mm);
    if (rrot_ee < 1e-3f) return false;

    float rrot = rrot_ee - ARM_EE_OFFSET_MM;
    if (rrot < 0.0f) return false;

    float rside = sqrtf(rrot*rrot+z_mm*z_mm);
    if (rside < 1e-3f) return false;

    float low_2   = ARM_LOW_SHANK_MM * ARM_LOW_SHANK_MM;
    float high_2  = ARM_HIGH_SHANK_MM * ARM_HIGH_SHANK_MM;
    float rside_2 = rside * rside;

    /* 余弦定理合法性检查（防止超出臂长导致 acos 返回 NaN） */
    float cos_elbow = (low_2 + high_2 - rside_2) / (2.0f * ARM_LOW_SHANK_MM * ARM_HIGH_SHANK_MM);
    float cos_alpha = (low_2 - high_2 + rside_2) / (2.0f * ARM_LOW_SHANK_MM * rside);
    if (cos_elbow < -1.0f || cos_elbow > 1.0f || cos_alpha < -1.0f || cos_alpha > 1.0f) {
        return false;
    }

    float rot_rad  = atan2f(x_mm, y_mm);
    float high_rel = M_PI - acosf(cos_elbow);

    float low_rad = atan2f(rrot,z_mm) - acosf(cos_alpha);
    float high_abs_rad = high_rel + low_rad;

    out_joints->rot_deg  = RAD2DEG(rot_rad);
    out_joints->low_deg  = RAD2DEG(low_rad);
    out_joints->high_deg = RAD2DEG(high_abs_rad);
    return valid_joints(*out_joints);
}

bool Arm_Stepper_MoveXYZ(float x_mm, float y_mm, float z_mm, uint16_t vel_rpm, uint8_t acc)
{
    ArmJointsDeg_t joints;
    if (!Arm_IK_Solve(x_mm, y_mm, z_mm, &joints)) {
        return false;
    }
    return Arm_Stepper_MoveJointsSync(joints, vel_rpm, acc);
}

void Arm_Stepper_SaveSingleZero(uint8_t motor_id)
{
    Emm_V5_Origin_Set_O(motor_id, true);
    HAL_Delay(50);
}

void Arm_Stepper_SaveRotZero(void)
{
    Arm_Stepper_SaveSingleZero(ARM_ID_ROT);
}

void Arm_Stepper_SaveAllZero(void)
{
    Arm_Stepper_SaveSingleZero(ARM_ID_ROT);
    Arm_Stepper_SaveSingleZero(ARM_ID_LOW);
    Arm_Stepper_SaveSingleZero(ARM_ID_HIGH);
}

void Arm_Stepper_HomeSingleAxis(uint8_t motor_id)
{
    uint8_t  home_dir   = EMM_DIR_CCW;
    uint16_t sl_ma      = 1000;
    float    offset_deg = 0.0f;
    bool     use_near   = false;

    if (motor_id == ARM_ID_HIGH) {
        home_dir   = ARM_HOME_DIR_HIGH;
        sl_ma      = ARM_HOME_SL_MA_HIGH;
        offset_deg = ARM_HOME_OFFSET_HIGH_DEG;
        use_near   = (ARM_HIGH_HOME_USE_NEAR != 0);
    } else if (motor_id == ARM_ID_LOW) {
        home_dir   = ARM_HOME_DIR_LOW;
        sl_ma      = ARM_HOME_SL_MA_LOW;
        offset_deg = ARM_HOME_OFFSET_LOW_DEG;
        use_near   = (ARM_LOW_HOME_USE_NEAR != 0);
    } else if (motor_id == ARM_ID_ROT) {
        home_dir   = ARM_HOME_DIR_ROT;
        sl_ma      = ARM_HOME_SL_MA_ROT;
        offset_deg = ARM_HOME_OFFSET_ROT_DEG;
        use_near   = (ARM_ROT_HOME_USE_NEAR != 0);
    } else {
        return;
    }

    if (use_near) {
        /* 单圈就近回零：零撞击不跳齿（前提：开机前该轴偏离已存零点不超过 ±35°） */
        Emm_V5_Origin_Modify_Params(motor_id,
                                    false,
                                    EMM_ORIGIN_NEAR,
                                    EMM_DIR_CW,
                                    ARM_HOME_VEL_RPM,
                                    ARM_HOME_TIMEOUT_MS,
                                    ARM_HOME_SL_VEL_RPM,
                                    sl_ma,
                                    ARM_HOME_SL_MS,
                                    false);
        HAL_Delay(20);

        Emm_V5_Origin_Trigger_Return(motor_id, EMM_ORIGIN_NEAR, false);
        HAL_Delay(2000);

        Emm_V5_Reset_CurPos_To_Zero(motor_id);
        HAL_Delay(20);
        return;
    }

    /* 1. 写入无限位碰撞回零参数（svF=false 不反复擦写Flash，potF=false 禁止上电乱撞） */
    Emm_V5_Origin_Modify_Params(motor_id,
                                false,
                                EMM_ORIGIN_SENLESS,
                                home_dir,
                                ARM_HOME_VEL_RPM,
                                ARM_HOME_TIMEOUT_MS,
                                ARM_HOME_SL_VEL_RPM,
                                sl_ma,
                                ARM_HOME_SL_MS,
                                false);
    HAL_Delay(20);

    /* 2. 触发多圈无限位碰撞回零（snF=false 单轴立即执行） */
    Emm_V5_Origin_Trigger_Return(motor_id, EMM_ORIGIN_SENLESS, false);

    /* 3. 等待该轴撞到硬限位并自动停稳 */
    HAL_Delay(ARM_HOME_WAIT_MS);

    /* 4. 从硬限位退回到【标准初始姿态】，并将标准初始位设为逻辑零点 */
    if (fabsf(offset_deg) > 0.1f) {
        Arm_Stepper_JogSingleDeg(motor_id, offset_deg, ARM_DEFAULT_VEL_RPM);
        HAL_Delay(2000);
        Emm_V5_Reset_CurPos_To_Zero(motor_id);
        HAL_Delay(20);
    }
}

void Arm_Stepper_HomeAll(void)
{
    /* 确保所有轴先使能 */
    Arm_Stepper_EnableAll(true);
    HAL_Delay(200);

#if (ARM_HIGH_HOME_USE_NEAR && ARM_LOW_HOME_USE_NEAR && ARM_ROT_HOME_USE_NEAR)
    /* 当三轴全部采用单圈就近回零（无碰撞风险）时，使用多机同步标志 snF=true 实现三轴同一瞬间同时回零！ */
    const uint8_t  ids[3]   = { ARM_ID_ROT, ARM_ID_LOW, ARM_ID_HIGH };
    const uint16_t sl_ma[3] = { ARM_HOME_SL_MA_ROT, ARM_HOME_SL_MA_LOW, ARM_HOME_SL_MA_HIGH };

    for (uint8_t i = 0; i < 3; i++) {
        Emm_V5_Origin_Modify_Params(ids[i],
                                    false,
                                    EMM_ORIGIN_NEAR,
                                    EMM_DIR_CW,
                                    ARM_HOME_VEL_RPM,
                                    ARM_HOME_TIMEOUT_MS,
                                    ARM_HOME_SL_VEL_RPM,
                                    sl_ma[i],
                                    ARM_HOME_SL_MS,
                                    false);
        HAL_Delay(15);
    }

    /* 逐轴预置单圈就近回零指令，启用多机同步标志 snF=true（暂存等待广播） */
    for (uint8_t i = 0; i < 3; i++) {
        Emm_V5_Origin_Trigger_Return(ids[i], EMM_ORIGIN_NEAR, true);
        HAL_Delay(10);
    }

    /* 广播同步触发，三轴同一瞬间同时启动回零 */
    Emm_V5_Synchronous_motion(EMM_V5_BROADCAST_ADDR);

    /* 等待三轴全部平稳归位并统一清零逻辑坐标 */
    HAL_Delay(2200);
    Arm_Stepper_ZeroAll();
#else
    /* 若有任意轴开启了无限位碰撞回零，则必须分轴按安全顺序依次回零，严禁同时撞限位导致互相干涉！
     * 顺序：1. 上臂(ID=3) -> 2. 下臂(ID=2) -> 3. 底座(ID=1) */
    Arm_Stepper_HomeSingleAxis(ARM_ID_HIGH);
    Arm_Stepper_HomeSingleAxis(ARM_ID_LOW);
    Arm_Stepper_HomeSingleAxis(ARM_ID_ROT);
#endif
}

static volatile bool     s_standby_req = false;
static volatile uint32_t s_last_key_ms = 0;

void Arm_Stepper_GoHomePose(void)
{
    ArmJointsDeg_t home = {
        .rot_deg  = HOME_ROT_DEG,
        .low_deg  = HOME_LOW_DEG,
        .high_deg = HOME_HIGH_DEG
    };
    Arm_Stepper_MoveJointsSync(home, ARM_DEFAULT_VEL_RPM, ARM_DEFAULT_ACC);
}

void Arm_Key_TriggerStandby(void)
{
    uint32_t now = HAL_GetTick();
    if (now - s_last_key_ms > 200U) { /* 200ms 软件消抖 */
        s_last_key_ms = now;
        s_standby_req = true;
    }
}

bool Arm_Key_IsStandbyRequested(void)
{
    return s_standby_req;
}

void Arm_Key_ClearStandby(void)
{
    s_standby_req = false;
}

bool Arm_DelayCheckStandby(uint32_t ms)
{
    uint32_t start = HAL_GetTick();
    while ((HAL_GetTick() - start) < ms) {
        if (s_standby_req) {
            return true;
        }
    }
    return false;
}
