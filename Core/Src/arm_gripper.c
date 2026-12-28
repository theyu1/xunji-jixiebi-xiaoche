#include "arm_gripper.h"

static TIM_HandleTypeDef *s_grip_htim    = NULL;
static uint32_t           s_grip_channel = TIM_CHANNEL_1;
static float              s_grip_angle   = GRIPPER_HOME_DEG;

static float clampf_grip(float v, float vmin, float vmax)
{
    if (v < vmin) return vmin;
    if (v > vmax) return vmax;
    return v;
}

void Arm_Gripper_Init(TIM_HandleTypeDef *htim, uint32_t channel)
{
    s_grip_htim    = htim;
    s_grip_channel = channel;

    if (s_grip_htim == NULL) {
        return;
    }

    HAL_TIM_PWM_Start(s_grip_htim, s_grip_channel);
    Arm_Gripper_SetAngle(GRIPPER_HOME_DEG);
}

void Arm_Gripper_SetPulseUs(uint16_t pulse_us)
{
    if (s_grip_htim == NULL) {
        return;
    }

    if (pulse_us < GRIPPER_PULSE_MIN_US) pulse_us = GRIPPER_PULSE_MIN_US;
    if (pulse_us > GRIPPER_PULSE_MAX_US) pulse_us = GRIPPER_PULSE_MAX_US;

    /* 按当前 ARR 周期等比换算（当 ARR=19999 时，ccr == pulse_us） */
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(s_grip_htim);
    uint32_t ccr = ((uint32_t)pulse_us * (arr + 1U)) / 20000U /* TIM3: ARR <= 65535 */;
    __HAL_TIM_SET_COMPARE(s_grip_htim, s_grip_channel, ccr);
}

void Arm_Gripper_SetAngle(float angle_deg)
{
    angle_deg = clampf_grip(angle_deg, GRIPPER_MIN_DEG, GRIPPER_MAX_DEG);
    s_grip_angle = angle_deg;

    float pulse = (float)GRIPPER_PULSE_MIN_US +
                  (angle_deg / 180.0f) * (float)(GRIPPER_PULSE_MAX_US - GRIPPER_PULSE_MIN_US);
    Arm_Gripper_SetPulseUs((uint16_t)(pulse + 0.5f));
}

void Arm_Gripper_MoveSmooth(float target_deg, uint16_t step_ms)
{
    target_deg = clampf_grip(target_deg, GRIPPER_MIN_DEG, GRIPPER_MAX_DEG);
    if (step_ms == 0) {
        Arm_Gripper_SetAngle(target_deg);
        return;
    }

    float cur = s_grip_angle;
    float step = (target_deg >= cur) ? 1.0f : -1.0f;

    while ((step > 0.0f && cur < target_deg) || (step < 0.0f && cur > target_deg)) {
        cur += step;
        if ((step > 0.0f && cur > target_deg) || (step < 0.0f && cur < target_deg)) {
            cur = target_deg;
        }
        Arm_Gripper_SetAngle(cur);
        HAL_Delay(step_ms);
    }
}

void Arm_Gripper_Open(void)
{
    Arm_Gripper_SetAngle(GRIPPER_OPEN_DEG);
}

void Arm_Gripper_Close(void)
{
    Arm_Gripper_SetAngle(GRIPPER_CLOSE_DEG);
}

void Arm_Gripper_Relax(void)
{
    if (s_grip_htim == NULL) {
        return;
    }
    __HAL_TIM_SET_COMPARE(s_grip_htim, s_grip_channel, 0U);
}

float Arm_Gripper_GetAngle(void)
{
    return s_grip_angle;
}
