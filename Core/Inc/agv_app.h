/**
 * @file    agv_app.h
 * @brief   AGV 顶层统一任务状态机（全地图：起点->CP1扫码->CP2对正抓取->CP3->中间直道->CP3.5切锁线->CP4放料->终点停车位）
 */
#ifndef __AGV_APP_H__
#define __AGV_APP_H__

#include <stdint.h>

typedef enum {
    ST_BOOT = 0,         /* 开机非阻塞配置底盘 + 机械臂回零 + 夹爪上电复位张开 + VL53L0X 初始化 */
    ST_WAIT_START,       /* 等待车头 8 路压起点黑边 (0xFF) */
    ST_LEAVE_BOX,        /* 直行脱离起点黑框 */
    ST_TO_CP1,           /* 循迹驶向 CP1 横杠 */
    ST_BRAKE_CP1,        /* CP1 主动点刹停稳 */
    ST_CP1_TURN,         /* CP1 底座转向扫码侧 (小车1=-90°左转) */
    ST_CP1_SCAN,         /* CP1 等待 K230 扫码锁定颜色 */
    ST_CP1_HOME,         /* CP1 底座回正 0° */
    ST_DEPART_CP1,       /* 离开 CP1 横杠 */
    ST_CP1_TO_TURN90,    /* CP1 -> 过 90° 弯 */
    ST_TO_CP2,           /* 转弯后直道 -> CP2 横杠 (自标定 1261mm 里程标尺) */
    ST_BRAKE_CP2,        /* CP2 主动点刹停稳 */
    ST_CP2_TURN,         /* CP2 底座转向异侧取料 (+90°右转) */
    ST_CP2_ALIGN,        /* CP2 底盘前后视觉对正 (脉冲防过冲 + 停滞兜底) */
    ST_CP2_GRASP,        /* CP2 停稳正侧居中抓取并收回回正 */
    ST_DEPART_CP2,       /* 离开 CP2 区域 */
    ST_CP2_TO_CP3,       /* CP2 -> 90° 弯 -> 过 Y 汇合口 -> 对正 CP3 横杠 */
    ST_BRAKE_CP3,        /* CP3 主动点刹短停 */
    ST_DEPART_CP3,       /* 离开 CP3 横杠 */
    ST_CENTER_STRAIGHT,  /* 中间直道：三岔口保直 + VL53L0X 避障停等 + CP3.5 事件级识别 */
    ST_BRAKE_CP35,       /* CP3.5(红框4/出口节点) 主动点刹短停 */
    ST_EXIT_TURN,        /* CP3.5 切锁线弧段 + 贴边稳态进入放料区直道 */
    ST_TO_CP4,           /* 放料区直道 -> CP4 放料横杠 */
    ST_BRAKE_CP4,        /* CP4 主动点刹停稳 */
    ST_CP4_DROP,         /* CP4 转向伸臂释放物块并收回回正 */
    ST_DEPART_CP4,       /* 离开 CP4 横杠 */
    ST_TO_PARK,          /* 放料区 -> 90° 弯 -> 终点停车位横杠 */
    ST_BRAKE_PARK,       /* 终点停车位主动点刹停稳 */
    ST_DONE,             /* 全程任务完成，永久停车待机 */
    ST_ESTOP = 99        /* PA0 物理急停 */
} Agv_State_t;

typedef struct {
    Agv_State_t state;
    uint8_t     target_color;   /* 1=红, 2=绿, 3=蓝 */
    int8_t      scan_side;      /* -1=左, +1=右 */
    int8_t      pick_side;      /* -1=左, +1=右 */
    int8_t      drop_side;      /* -1=左, +1=右 (与 pick_side 同侧) */
    int8_t      exit_dir;       /* CP3.5->CP4 切锁线方向: -1=左切(小车1), +1=右切(小车2) */
    uint8_t     grasp_step;
    uint8_t     gate_paused;    /* 1=中间直道 VL53L0X 检测到闸杆障碍正在停等 */
    int32_t     align_mm;       /* CP2 当前相对停车点的前后位移 (mm) */
    int16_t     align_dx_filt;  /* CP2 滤波后横向像素偏差 */
} Agv_Status_t;

extern volatile Agv_Status_t g_agv;

void AgvApp_Init(void);
void AgvApp_Step10ms(uint32_t now);
void AgvApp_FastPoll(uint32_t now);
void AgvApp_OnEstopKey(void);

#endif /* __AGV_APP_H__ */
