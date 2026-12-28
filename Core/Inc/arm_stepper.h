#ifndef __ARM_STEPPER_H
#define __ARM_STEPPER_H

#include "emm_v5.h"
#include <stdbool.h>

/**
 * @file    arm_stepper.h
 * @brief   三步进机械臂运动控制层（基于 Emm_V5.0 + 20SFFACTORY 平行连杆几何）
 */

/* ===================== 1. 电机总线地址分配（务必先在电机菜单中设置一致） ===================== */
#define ARM_ID_ROT              1   /* 轴1：底座旋转（Yaw） */
#define ARM_ID_LOW              2   /* 轴2：下臂/大臂俯仰 */
#define ARM_ID_HIGH             3   /* 轴3：上臂/小臂俯仰（平行连杆绝对角） */

/* ===================== 2. 细分与机械减速比（按实际硬件修改） ===================== */
#define ARM_MICROSTEPS          16.0f
#define ARM_STEPS_PER_REV       (200.0f * ARM_MICROSTEPS) /* 16细分 = 3200 脉冲/电机圈 */

/* 20SFFACTORY 默认同步带减速比 = 90 / 20 = 4.5；若是直驱请改为 1.0f */
#define ARM_GEAR_RATIO_ROT      4.5f
#define ARM_GEAR_RATIO_LOW      4.5f
#define ARM_GEAR_RATIO_HIGH     4.5f

/* 电机方向反转配置（单轴点动测试时若方向相反，将对应项改为 1） */
#define ARM_INVERT_ROT          1
#define ARM_INVERT_LOW          0
#define ARM_INVERT_HIGH         1

/* ===================== 3. 机械臂几何参数（单位：mm，来自 robotArm_v0.81/config.h） ===================== */
#define ARM_LOW_SHANK_MM        140.0f
#define ARM_HIGH_SHANK_MM       140.0f
#define ARM_EE_OFFSET_MM        126.0f
/* ===================== 4. 安全速度、加速度与关节软限位 ===================== */
#define ARM_DEFAULT_VEL_RPM     150   /* 首次调试务必低速！稳定后再逐步提高 */
#define ARM_DEFAULT_ACC         20    /* 加速度档位 (1~255)，越大越快，建议 10~40 */

/* 相对上电初始姿态（下臂竖直0°、上臂水平90°、底座居中0°）的安全角度范围（单位：度） */
#define ARM_ROT_MIN_DEG         (-110.0f)
#define ARM_ROT_MAX_DEG         ( 110.0f)
#define ARM_LOW_MIN_DEG         (-30.0f)
#define ARM_LOW_MAX_DEG         ( 60.0f)
#define ARM_HIGH_MIN_DEG        ( 35.0f) /* 绝对角：90°为水平，越大越往下压 */
#define ARM_HIGH_MAX_DEG        (145.0f)

/* ===================== 5. 无限位碰撞回零参数（Sensorless Homing） ===================== */
/* 通用碰撞检测参数 */
#define ARM_HOME_VEL_RPM        30      /* 碰撞回零转速 (RPM)，务必低速防撞裂 3D 打印件 */
#define ARM_HOME_TIMEOUT_MS     8000    /* 回零超时保护 (ms) */
#define ARM_HOME_SL_VEL_RPM     300     /* 碰撞判定转速阈值 (RPM) */
#define ARM_HOME_SL_MS          30      /* 碰撞电流持续判定时间 (ms) */
#define ARM_HOME_WAIT_MS        4500    /* 单向串口模式下，等待单轴完成碰撞回零的延时 (ms) */

/* 各轴回零方式独立开关：
 *   1 = 单圈就近回零 (EMM_ORIGIN_NEAR)：零撞击不跳齿，前提是开机前该轴偏离初始位不超过 ±35°
 *   0 = 多圈无限位碰撞回零 (EMM_ORIGIN_SENLESS)：任意角度开机均可回零，绝不错圈 */
#define ARM_HIGH_HOME_USE_NEAR  1
#define ARM_LOW_HOME_USE_NEAR   1
#define ARM_ROT_HOME_USE_NEAR   1

/* 各轴寻找物理硬限位的电机旋转方向 (EMM_DIR_CW 或 EMM_DIR_CCW，单轴实测确认) */
#define ARM_HOME_DIR_HIGH       EMM_DIR_CW  /* 轴3（上臂）往硬限位方向 */
#define ARM_HOME_DIR_LOW        EMM_DIR_CCW  /* 轴2（下臂）往硬限位方向 */
#define ARM_HOME_DIR_ROT        EMM_DIR_CCW  /* 轴1（底座）往硬限位柱方向 */

/* 各轴碰撞检测电流阈值 (mA)
 * 必须满足：正常空载/带臂运行电流 < ARM_HOME_SL_MA_* < 电机菜单中的 Ma_Limit */
#define ARM_HOME_SL_MA_HIGH     600    /* 轴3（上臂）碰撞电流 */
#define ARM_HOME_SL_MA_LOW      450    /* 轴2（下臂）碰撞电流 */
#define ARM_HOME_SL_MA_ROT      800     /* 轴1（底座，无重力，可设小一点） */

/* 撞到硬限位后，退回到【标准初始姿态（底座居中0°、下臂竖直0°、上臂水平90°）】的角度偏移（单位：度）
 * 符号定义与 Stage1 单轴点动一致：
 *   ROT  正=俯视顺时针往右，负=逆时针往左
 *   LOW  正=下臂往前倾，    负=下臂往后仰
 *   HIGH 正=上臂往下压，    负=上臂往上抬
 * 首次调试建议先设为 0.0f，只测撞限位；确认能轻撞即停后，再实测填入退回角度！ */
#define ARM_HOME_OFFSET_HIGH_DEG    27.0f
#define ARM_HOME_OFFSET_LOW_DEG     45.0f
#define ARM_HOME_OFFSET_ROT_DEG     0.0f

typedef struct {
    float rot_deg;   /* 轴1 底座角度 (0° = 朝向 +Y 正前方) */
    float low_deg;   /* 轴2 下臂相对竖直方向角度 (0° = 竖直向上) */
    float high_deg;  /* 轴3 上臂相对竖直方向绝对角 (90° = 水平向前) */
} ArmJointsDeg_t;

/**
 * @brief 初始化三步进机械臂（绑定 UART，如 &huart3）
 */
void Arm_Stepper_Init(UART_HandleTypeDef *huart);

/**
 * @brief 使能 / 失能全部三个步进电机
 */
void Arm_Stepper_EnableAll(bool enable);

/**
 * @brief 将当前物理姿态设为逻辑零位（上电前手动摆到初始位：底座居中、下臂竖直、上臂水平后调用）
 */
void Arm_Stepper_ZeroAll(void);

/**
 * @brief 紧急停止全部三个电机
 */
void Arm_Stepper_StopAll(void);

/**
 * @brief 单轴相对点动（用于阶段一方向与减速比排查）
 * @param motor_id   ARM_ID_ROT / ARM_ID_LOW / ARM_ID_HIGH
 * @param delta_deg  关节端相对转动角度（正/负，单位：度）
 * @param vel_rpm    电机转速 (RPM)
 */
void Arm_Stepper_JogSingleDeg(uint8_t motor_id, float delta_deg, uint16_t vel_rpm);

/**
 * @brief 三轴同步运动到指定关节角（带软限位保护，使用 Emm_V5 多机同步指令）
 */
bool Arm_Stepper_MoveJointsSync(ArmJointsDeg_t target, uint16_t vel_rpm, uint8_t acc);

/**
 * @brief 逆运动学求解：由末端坐标 (x, y, z) [mm] 计算三轴目标角
 * @note  坐标定义与 robotArm_v0.81 一致：初始点 (0, 266, 140)
 * @return true=求解成功在工作空间内，false=超限无解
 */
bool Arm_FK_Solve(ArmJointsDeg_t j, float *x, float *y, float *z);
bool Arm_IK_Solve(float x_mm, float y_mm, float z_mm, ArmJointsDeg_t *out_joints);

/**
 * @brief 笛卡尔空间运动：直接输入目标 (x, y, z) 驱动三轴同步到位
 */
bool Arm_Stepper_MoveXYZ(float x_mm, float y_mm, float z_mm, uint16_t vel_rpm, uint8_t acc);

/**
 * @brief 将指定轴当前所处位置永久保存为单圈零点
 */
void Arm_Stepper_SaveSingleZero(uint8_t motor_id);

/**
 * @brief 将当前底座（轴1）所处位置永久保存为单圈零点
 */
void Arm_Stepper_SaveRotZero(void);

/**
 * @brief 将当前三轴所处姿态（底座居中0°、下臂竖直0°、上臂水平90°）一次性永久保存为三轴单圈零点
 */
void Arm_Stepper_SaveAllZero(void);

/**
 * @brief 单轴回零（按各轴 ARM_*_HOME_USE_NEAR 开关自动选择单圈就近回零或碰撞回零）
 * @param motor_id  ARM_ID_HIGH / ARM_ID_LOW / ARM_ID_ROT
 */
void Arm_Stepper_HomeSingleAxis(uint8_t motor_id);

/* 以下是旧版台架接口。AutoHome 不使用阻塞式 HomeAll 或待机按键。
 * 上电顺序由 offline.c / bench.c 控制。PA0 专用于整车锁停，
 * 停止后不再主动驱动机械臂回到某个姿态。 */
void Arm_Stepper_HomeAll(void);
void Arm_Stepper_GoHomePose(void);
void Arm_Key_TriggerStandby(void);
bool Arm_Key_IsStandbyRequested(void);
void Arm_Key_ClearStandby(void);
bool Arm_DelayCheckStandby(uint32_t ms);

#endif /* __ARM_STEPPER_H */
