# AGV 循迹机械臂小车：STM32 + ESP32-S3 + NX MCD TCP 数字孪生完整改动与代码汇总

> 本文档整理了本次对 **STM32F407（Keil MDK ARMCC V5.06）**、**ESP32-S3（PlatformIO Arduino）** 与 **PC 端联调脚本** 的全部改动与完整代码，可直接交由其他 AI 或工程师继续开发、排查与联调。

---

## 一、总体改动概览与编译状态

### 1. 工程路径
- **STM32 工程**：`F:\二级项目源码\AGV_CP2_STLink\AGV_CP2_STLink`（目标 `CP2_TestStop_STLink`）
- **ESP32-S3 工程**：`F:\二级项目源码\AGV_CP1_CP2_V4Native_StartFix2_CP1Diag_Original_Standalone\AGV_CP1_CP2_V4Native_StartFix2_CP1Diag\ESP32`（环境 `esp32-s3`）
- **PC 端测试脚本**：`F:\二级项目源码\AGV_CP2_STLink\tools\mcd_tcp_test_server.py`

### 2. 已完成的四大块工作
1. **V1 稳态底盘 + CP2 直盯目标自身 + 修复 `service_cp4_drop` 链接报错**：
   - 保持 `chassis_drv.c` 为纯开环 PWM（关闭旧 M3 补偿 `CHASSIS_FR_TRIM_ENABLE=0U`）。
   - CP2 由盯左邻块改为直盯目标色块自身中心（小车 1 `CP2_TARGET_CX_CAR1=360`，小车 2 `CP2_TARGET_CX_CAR2=335`），补全 `service_cp4_drop()`。
2. **底盘整体 1.5 倍提速 + 开启 CP2 之后完整赛道**：
   - `CHASSIS_PWM_HW_MAX`: `1250 -> 1850`，弯道/进站/CP2 点动按比例回调；
   - `AGV_ENABLE_POST_CP2 = 1U`，`TRACK_CP3_STOP_MS = TRACK_CP35_STOP_MS = 200U`，`ST_CP2_TO_CP3` 与 `ST_TO_PARK` 过弯段改为 `TRACK_TURN90_SPEED`。
3. **STM32 20 Hz 零阻塞数字孪生遥测（26 字段）**：
   - `chassis_drv` 新增单调累计有符号脉冲 `signed_fwd_ticks` / `signed_yaw_ticks`；
   - `arm_drv` 新增逻辑目标角 `low_deg` / `high_deg`；
   - `esp_link.c` 改为 20 Hz（50 ms）零阻塞逐字节发送缓冲，状态帧扩展至 26 字段。
4. **ESP32-S3 轨道位姿解算 + 28 B 小端 TCP 客户端 + 网页配置 + PC 端测试脚本**：
   - 新增 `mcd_twin.h` 实现通道①（8085 mm）参数化位姿解算、站点平滑锚定、机械臂实车转速平滑插值与 28 字节小端打包；
   - `main.cpp` 接入 `Preferences` 持久化、20 Hz TCP 推送与 2 s 自动重连、`/api/mcd` 与扩展 `/api/status`；
   - `web_ui.h` 新增「NX MCD 数字孪生 (TCP)」实时监视与 IP/端口/开关配置卡片；
   - 新建零依赖 `tools/mcd_tcp_test_server.py`。

### 3. 最新编译与校验结果
- **STM32 Keil (`CP2_TestStop_STLink`)**：`0 Error(s), 0 Warning(s)`，`Program Size: Code=30440 RO-data=656 RW-data=264 ZI-data=3312`（严格 `< 32,768 B`）。
- **ESP32-S3 PlatformIO (`esp32-s3`)**：`[SUCCESS]`，`RAM: 14.9% (48,960 B)`，`Flash: 30.4% (1,017,612 B)`。
- **Python 测试脚本**：`py_compile` 退出码 `0`。

---

## 二、硬件接线与通信协议

### 1. 硬件接线（无需补任何新线）
- **步进电机（USART3）**：保持原单线 `PB10 (TX) -> 电机 RX` + `GND`。数字孪生使用 STM32 下发的逻辑目标角 + ESP32 端按 `4.5:1` 减速比真实转速插值，不读步进电机回传。
- **STM32 ↔ ESP32-S3（USART2, 115200 8N1）**：`PA2 -> GPIO18(RX)`、`PA3 -> GPIO17(TX)`、`GND <-> GND`。
- **ESP32-S3 ↔ PC / NX MCD**：纯 Wi-Fi TCP（ESP32 作 SoftAP `AGV-CTRL` / `12345678`，IP `192.168.4.1`，并作为 TCP Client 主动连接电脑上作为 TCP Server 的 NX MCD，默认 `192.168.4.2:5000`）。

### 2. STM32 -> ESP32 串口状态帧（20 Hz, 26 个整型字段）
格式：`$STAT,f0,f1,...,f25#\n`
- `f0..f19`：原有 20 字段（`car_mode, state, can_switch, target_color, gate_paused, line_online, enc_online, align_mm, align_dx_filt, mode_selected, start_armed, esp_rx_cmds, vl53_online, vl53_mm, cp2_phase, cp2_fault, cp2_slot, cp2_anchor, cp2_goal_cx, cp2_yaw_x10`）
- `f20`：`Chassis_TicksToMm(g_chassis.signed_fwd_ticks)`（单调累计有符号前行里程 mm）
- `f21`：`Chassis_TicksToMm(g_chassis.signed_yaw_ticks)`（单调累计有符号轮差 mm）
- `f22`：`g_arm.yaw_deg`（底座逻辑目标角 deg）
- `f23`：`g_arm.low_deg`（大臂逻辑目标角 deg，`0°`=竖直向上）
- `f24`：`g_arm.high_deg`（小臂逻辑目标角 deg，`90°`=水平向前）
- `f25`：`g_arm.grip_deg`（夹爪当前设定角度 deg）

### 3. ESP32 -> NX MCD TCP 报文（20 Hz, 28 字节小端 `<7i`）
按字节偏移 `0..27` 依次为 7 个 `int32_t`（Little-Endian）：
1. `base_deg`（底座角 deg，初始 `0°`，正值逆时针）
2. `bigarm_deg`（大臂角 deg，初始 `90°`，前伸减小）
3. `smallarm_deg`（小臂角 deg，初始 `0°`）
4. `gripper`（夹爪开关：`0`=张开，`1`=夹紧）
5. `x_mm`（场地世界坐标 X，mm）
6. `y_mm`（场地世界坐标 Y，mm）
7. `theta_deg`（底盘航向角 θ，deg）

---

## 三、STM32 端改动代码

### 3.1 `Core/Inc/chassis_drv.h`（结构体新增字段）
```c
    int32_t  total_dist_ticks; /* 总前行脉冲 */
    int32_t  signed_fwd_ticks; /* 累计有符号前行脉冲（含 CP2 后退与点刹） */
    int32_t  signed_yaw_ticks; /* 累计有符号轮差脉冲 */
    int32_t  ref_ticks;        /* CP1->CP2 1261mm 基准脉冲 */
```

### 3.2 `Core/Src/chassis_drv.c`（`update_odometry()` 追加）
```c
    if (d_fwd > 0) g_chassis.total_dist_ticks += d_fwd;
    g_chassis.signed_fwd_ticks += d_fwd;
    g_chassis.signed_yaw_ticks += d_yaw;
    g_chassis.last_d_fwd  = d_fwd;
```
> 注：`Chassis_ZeroOdo()` 仅清零 `total_dist_ticks`，不清零 `signed_fwd_ticks` / `signed_yaw_ticks`。

### 3.3 `Core/Inc/arm_drv.h`（结构体新增字段）
```c
typedef struct {
    uint8_t  ready;       /* 1=开机使能/回零/清零全部完成 */
    uint8_t  busy;        /* 1=正在执行机械臂或夹爪动作 */
    uint8_t  grip_deg;    /* 当前夹爪设定角度 */
    int16_t  yaw_deg;     /* 当前逻辑底座角度 */
    int16_t  low_deg;     /* 当前逻辑大臂角度 (deg, 0°=竖直向上) */
    int16_t  high_deg;    /* 当前逻辑小臂角度 (deg, 90°=水平向前) */
    uint8_t  tx_pending;  /* 非阻塞发送队列待发条数 */
} Arm_State_t;
```

### 3.4 `Core/Src/arm_drv.c`（关键改动片段）
```c
static int16_t round_deg_i16(float deg)
{
    return (int16_t)(deg + (deg >= 0.0f ? 0.5f : -0.5f));
}

/* ArmDrv_Init() 中追加： */
    g_arm.grip_deg = GRIP_OPEN_DEG;
    g_arm.low_deg  = 0;
    g_arm.high_deg = 90;

/* ArmDrv_MoveCyl() 中更新 g_arm.yaw_deg 处同步更新： */
    g_arm.yaw_deg  = (int16_t)(tgt.rot_deg + (tgt.rot_deg >= 0.0f ? 0.5f : -0.5f));
    g_arm.low_deg  = round_deg_i16(tgt.low_deg);
    g_arm.high_deg = round_deg_i16(tgt.high_deg);

/* ArmDrv_Update() 开机回零完成 default: 分支中同步重置： */
    s_cur_j.rot_deg = 0.0f; s_cur_j.low_deg = 0.0f; s_cur_j.high_deg = 90.0f;
    g_arm.yaw_deg  = 0;
    g_arm.low_deg  = 0;
    g_arm.high_deg = 90;
    g_arm.ready    = 1U;
    s_boot_step    = 0U;
```

### 3.5 `Core/Src/esp_link.c`（完整源码）
```c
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
```

---

## 四、ESP32-S3 端完整代码

### 4.1 `ESP32/src/mcd_twin.h`（新建，完整源码）
```cpp
#pragma once
#include <Arduino.h>
#include <math.h>
#include <stdint.h>

/* ======================== 1. MCD 坐标系与关节标定（现场 1 分钟对齐区） ======================== */
/* 场地局部坐标系定义：X=0 为起点中心线，Y=0 为通道①中间直道中心线，+X 向右，+Y 向上，θ=0°朝+X、逆时针为正 */
static constexpr int32_t MCD_ORIGIN_X            = 0;     /* MCD 世界坐标 X 偏置 (mm) */
static constexpr int32_t MCD_ORIGIN_Y            = 0;     /* MCD 世界坐标 Y 偏置 (mm) */
static constexpr int32_t MCD_THETA_OFFSET        = 0;     /* MCD 航向角整体偏置 (deg) */
static constexpr int8_t  MCD_X_SIGN              = 1;     /* X 轴方向 (+1 或 -1) */
static constexpr int8_t  MCD_Y_SIGN              = 1;     /* Y 轴方向 (+1 或 -1) */
static constexpr int8_t  MCD_THETA_SIGN          = 1;     /* θ 旋转方向 (+1=逆时针为正, -1=顺时针为正) */
static constexpr uint8_t MCD_SWAP_XY             = 0;     /* 1=交换输出 X 与 Y */

/* 关节初始姿态与方向（MCD 初始姿态 Base=0°, Bigarm=90°, Smallarm=0°，底座正值逆时针） */
static constexpr float   MCD_BASE_INIT_DEG       = 0.0f;
static constexpr float   MCD_BASE_SIGN           = -1.0f; /* STM32 +90°=右(CW), -90°=左(CCW) -> 取反使正值逆时针 */
static constexpr float   MCD_BIGARM_INIT_DEG     = 90.0f;
static constexpr float   MCD_BIGARM_SIGN         = -1.0f; /* STM32 low_deg 0°竖直向上、前伸为正 -> 前伸时 MCD 从90°减小 */
static constexpr float   MCD_SMALLARM_INIT_DEG   = 0.0f;
static constexpr float   MCD_SMALLARM_SIGN       = 1.0f;  /* STM32 high_deg 初始90°水平 -> delta=(high_deg-90) */
static constexpr uint8_t MCD_SMALLARM_RELATIVE   = 0;     /* 0=平行四边形绝对角(high-90), 1=相对大臂夹角(high-90-low) */

/* 夹爪 0/1 开关映射 */
static constexpr int32_t MCD_GRIP_CLOSE_THRESH   = 55;    /* grip_deg <= 55° 判为夹紧 */
static constexpr int32_t MCD_GRIP_OPEN_VAL       = 0;
static constexpr int32_t MCD_GRIP_CLOSED_VAL     = 1;

/* 机械臂虚拟平滑插值速度（匹配实车 Emm_V5.0 4.5:1 减速比真实转速） */
static constexpr float   MCD_BASE_SLEW_DPS       = 56.0f; /* 42 rpm / 4.5 = 56 deg/s */
static constexpr float   MCD_ARM_SLEW_DPS        = 40.0f; /* 30 rpm / 4.5 = 40 deg/s */

/* ======================== 2. 通道①场地几何参数（总长 8085mm，与设计说明书一致） ======================== */
static constexpr float   TRK_R                   = 300.0f;
static constexpr float   TRK_ARC90               = 471.2389f; /* pi/2 * 300 */
static constexpr float   TRK_L_START_CP1         = 500.0f;
static constexpr float   TRK_L_CP1_T1            = 250.0f;
static constexpr float   TRK_L_T1_CP2            = 540.0f;    /* CP1->CP2 = 250 + 471.24 + 540 = 1261.24mm */
static constexpr float   TRK_L_CP2_T2            = 260.0f;
static constexpr float   TRK_L_T2_CP3            = 250.0f;
static constexpr float   TRK_L_CENTER            = 2600.0f;   /* 通道① 中间直道 2600mm */
static constexpr float   TRK_L_CP35_T3           = 250.0f;
static constexpr float   TRK_L_T3_CP4            = 260.0f;
static constexpr float   TRK_L_CP4_T4            = 540.0f;
static constexpr float   TRK_L_T4_PARK           = 750.0f;

/* 累计关键里程节点 (mm) */
static constexpr float   S_START                 = 0.0f;
static constexpr float   S_CP1                   = TRK_L_START_CP1;
static constexpr float   S_T1_IN                 = S_CP1 + TRK_L_CP1_T1;
static constexpr float   S_T1_OUT                = S_T1_IN + TRK_ARC90;
static constexpr float   S_CP2                   = S_T1_OUT + TRK_L_T1_CP2;
static constexpr float   S_T2_IN                 = S_CP2 + TRK_L_CP2_T2;
static constexpr float   S_T2_OUT                = S_T2_IN + TRK_ARC90;
static constexpr float   S_CP3                   = S_T2_OUT + TRK_L_T2_CP3;
static constexpr float   S_CP35                  = S_CP3 + TRK_L_CENTER;
static constexpr float   S_T3_IN                 = S_CP35 + TRK_L_CP35_T3;
static constexpr float   S_T3_OUT                = S_T3_IN + TRK_ARC90;
static constexpr float   S_CP4                   = S_T3_OUT + TRK_L_T3_CP4;
static constexpr float   S_T4_IN                 = S_CP4 + TRK_L_CP4_T4;
static constexpr float   S_T4_OUT                = S_T4_IN + TRK_ARC90;
static constexpr float   S_PARK                  = S_T4_OUT + TRK_L_T4_PARK;

/* 28 字节小端报文结构，严格对齐 MCD 外部信号 (7) 顺序 */
struct __attribute__((packed)) McdPacket {
  int32_t base_deg;
  int32_t bigarm_deg;
  int32_t smallarm_deg;
  int32_t gripper;
  int32_t x_mm;
  int32_t y_mm;
  int32_t theta_deg;
};
static_assert(sizeof(McdPacket) == 28, "McdPacket must be 28 bytes");

struct McdTwinInput {
  bool    online;
  int32_t car_mode;
  int32_t state;
  int32_t align_mm;
  int32_t fwd_mm;
  int32_t yaw_deg;
  int32_t low_deg;
  int32_t high_deg;
  int32_t grip_deg;
};

class McdTwinSolver {
public:
  McdPacket pkt = {0, 90, 0, 0, 0, 0, 0};

  void reset() {
    s_mm_       = 0.0f;
    has_odo_    = false;
    prev_fwd_   = 0;
    last_ms_    = 0;
    cur_base_   = 0.0f;
    cur_low_    = 0.0f;
    cur_high_   = 90.0f;
    evalPose(1, 0.0f);
    packAngles(90);
  }

  void update(uint32_t now, const McdTwinInput &in) {
    float dt = (last_ms_ == 0) ? 0.05f : ((float)(now - last_ms_) * 0.001f);
    if (dt < 0.005f) dt = 0.005f;
    if (dt > 0.25f)  dt = 0.25f;
    last_ms_ = now;

    if (!in.online) {
      has_odo_ = false;
      return;
    }

    int32_t dfwd = 0;
    if (has_odo_) {
      dfwd = in.fwd_mm - prev_fwd_;
      if (dfwd < -400 || dfwd > 400) dfwd = 0; /* 防 STM32 复位瞬间里程跳变 */
    } else {
      has_odo_ = true;
    }
    prev_fwd_ = in.fwd_mm;

    /* 1. 轨道弧长推进 + 站点平滑锚定（消除麦轮打滑累积漂移） */
    int32_t st = in.state;
    if (st == 0 || st == 1) {
      s_mm_ = S_START;
    } else if (st >= 4 && st <= 7) {
      s_mm_ = approach(s_mm_, S_CP1, 180.0f * dt);
    } else if (st == 11 || st == 12) {
      s_mm_ = approach(s_mm_, S_CP2, 180.0f * dt);
    } else if (st == 13 || st == 14) {
      /* CP2 视觉对正与抓取：直接锁定在 S_CP2 + 实测 align_mm */
      s_mm_ = approach(s_mm_, S_CP2 + (float)in.align_mm, 320.0f * dt);
    } else if (st == 17) {
      s_mm_ = approach(s_mm_, S_CP3, 220.0f * dt);
    } else if (st == 20) {
      s_mm_ = approach(s_mm_, S_CP35, 220.0f * dt);
    } else if (st == 23 || st == 24) {
      s_mm_ = approach(s_mm_, S_CP4, 220.0f * dt);
    } else if (st == 27 || st == 28) {
      s_mm_ = approach(s_mm_, S_PARK, 220.0f * dt);
    } else if (st != 99) {
      s_mm_ += (float)dfwd;
    }

    if (s_mm_ < S_START) s_mm_ = S_START;
    if (s_mm_ > S_PARK)  s_mm_ = S_PARK;

    /* 2. 机械臂目标角按实车角速度平滑追随 */
    cur_base_ = approach(cur_base_, (float)in.yaw_deg,  MCD_BASE_SLEW_DPS * dt);
    cur_low_  = approach(cur_low_,  (float)in.low_deg,  MCD_ARM_SLEW_DPS  * dt);
    cur_high_ = approach(cur_high_, (float)in.high_deg, MCD_ARM_SLEW_DPS  * dt);

    evalPose(in.car_mode, s_mm_);
    packAngles(in.grip_deg);
  }

private:
  float    s_mm_     = 0.0f;
  bool     has_odo_  = false;
  int32_t  prev_fwd_ = 0;
  uint32_t last_ms_  = 0;
  float    cur_base_ = 0.0f;
  float    cur_low_  = 0.0f;
  float    cur_high_ = 90.0f;

  static float approach(float cur, float tgt, float max_step) {
    float d = tgt - cur;
    if (d >  max_step) return cur + max_step;
    if (d < -max_step) return cur - max_step;
    return tgt;
  }

  static int32_t roundI32(float v) {
    return (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
  }

  void evalPose(int32_t car_mode, float s) {
    /* 先按小车 1（上方产线）计算局部 (lx, ly, lth) */
    const float y_top = TRK_R + TRK_L_T1_CP2 + TRK_L_CP2_T2 + TRK_R; /* 1400mm */
    const float x_t1  = TRK_L_START_CP1 + TRK_L_CP1_T1;              /* 750mm */
    const float x_v1  = x_t1 + TRK_R;                                /* 1050mm */
    const float x_t2c = x_v1 + TRK_R;                                /* 1350mm */
    const float x_cp3 = x_t2c + TRK_L_T2_CP3;                        /* 1600mm */
    const float x_cp35= x_cp3 + TRK_L_CENTER;                        /* 4200mm */
    const float x_t3c = x_cp35 + TRK_L_CP35_T3;                      /* 4450mm */
    const float x_v2  = x_t3c + TRK_R;                               /* 4750mm */
    const float x_t4c = x_v2 + TRK_R;                                /* 5050mm */

    float lx = 0.0f, ly = y_top, lth = 0.0f;
    if (s <= S_T1_IN) {
      lx = s; ly = y_top; lth = 0.0f;
    } else if (s <= S_T1_OUT) {
      float a = (s - S_T1_IN) / TRK_R; /* 0 -> pi/2, CW */
      lx = x_t1 + TRK_R * sinf(a);
      ly = (y_top - TRK_R) + TRK_R * cosf(a);
      lth = -a * 57.2957795f;
    } else if (s <= S_T2_IN) {
      lx = x_v1;
      ly = (y_top - TRK_R) - (s - S_T1_OUT);
      lth = -90.0f;
    } else if (s <= S_T2_OUT) {
      float a = (s - S_T2_IN) / TRK_R; /* 0 -> pi/2, CCW */
      lx = x_t2c - TRK_R * cosf(a);
      ly = TRK_R - TRK_R * sinf(a);
      lth = -90.0f + a * 57.2957795f;
    } else if (s <= S_T3_IN) {
      lx = x_t2c + (s - S_T2_OUT);
      ly = 0.0f;
      lth = 0.0f;
    } else if (s <= S_T3_OUT) {
      float a = (s - S_T3_IN) / TRK_R; /* 0 -> pi/2, CCW */
      lx = x_t3c + TRK_R * sinf(a);
      ly = TRK_R - TRK_R * cosf(a);
      lth = a * 57.2957795f;
    } else if (s <= S_T4_IN) {
      lx = x_v2;
      ly = TRK_R + (s - S_T3_OUT);
      lth = 90.0f;
    } else if (s <= S_T4_OUT) {
      float a = (s - S_T4_IN) / TRK_R; /* 0 -> pi/2, CW */
      lx = x_t4c - TRK_R * cosf(a);
      ly = (y_top - TRK_R) + TRK_R * cosf(a);
      lth = 90.0f - a * 57.2957795f;
    } else {
      lx = x_t4c + (s - S_T4_OUT);
      ly = y_top;
      lth = 0.0f;
    }

    /* 小车 2（下方产线）关于 Y=0 完全镜像 */
    if (car_mode == 2) {
      ly  = -ly;
      lth = -lth;
    }

    int32_t out_x = MCD_ORIGIN_X + (int32_t)MCD_X_SIGN * roundI32(lx);
    int32_t out_y = MCD_ORIGIN_Y + (int32_t)MCD_Y_SIGN * roundI32(ly);
    if (MCD_SWAP_XY) {
      int32_t tmp = out_x; out_x = out_y; out_y = tmp;
    }
    pkt.x_mm      = out_x;
    pkt.y_mm      = out_y;
    pkt.theta_deg = MCD_THETA_OFFSET + (int32_t)MCD_THETA_SIGN * roundI32(lth);
  }

  void packAngles(int32_t grip_deg) {
    float small_src = (cur_high_ - 90.0f) - (MCD_SMALLARM_RELATIVE ? cur_low_ : 0.0f);
    pkt.base_deg     = roundI32(MCD_BASE_INIT_DEG     + MCD_BASE_SIGN     * cur_base_);
    pkt.bigarm_deg   = roundI32(MCD_BIGARM_INIT_DEG   + MCD_BIGARM_SIGN   * cur_low_);
    pkt.smallarm_deg = roundI32(MCD_SMALLARM_INIT_DEG + MCD_SMALLARM_SIGN * small_src);
    pkt.gripper      = (grip_deg <= MCD_GRIP_CLOSE_THRESH) ? MCD_GRIP_CLOSED_VAL : MCD_GRIP_OPEN_VAL;
  }
};
```

### 4.2 `ESP32/src/main.cpp`（完整源码）
```cpp
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <stdlib.h>
#include <string.h>

#include "web_ui.h"
#include "mcd_twin.h"

/* ======================== 硬件与网络参数 ======================== */
static constexpr int      STM32_RX_PIN        = 18;      /* 接 STM32 PA2 (USART2_TX) */
static constexpr int      STM32_TX_PIN        = 17;      /* 接 STM32 PA3 (USART2_RX) */
static constexpr uint32_t STM32_BAUD          = 115200;

static constexpr int      RGB_LED_PIN         = 48;
static constexpr uint16_t RGB_LED_COUNT       = 1;
static constexpr uint8_t  RGB_LED_BRIGHTNESS  = 25;

static constexpr char     AP_SSID[]           = "AGV-CTRL";
static constexpr char     AP_PASS[]           = "12345678";
static const IPAddress    AP_IP(192, 168, 4, 1);
static const IPAddress    AP_MASK(255, 255, 255, 0);

static constexpr uint16_t DNS_PORT            = 53;
static constexpr uint16_t HTTP_PORT           = 80;

static constexpr uint32_t STM32_PING_MS       = 1000UL;
static constexpr uint32_t STM32_OFFLINE_MS    = 1500UL;
static constexpr size_t   RX_BUF_MAX          = 256;

static constexpr uint32_t MCD_STEP_MS         = 50UL;
static constexpr uint32_t MCD_RECONNECT_MS    = 2000UL;
static constexpr int32_t  MCD_CONN_TIMEOUT_MS = 120;

/* ======================== STM32 遥测状态 ======================== */
struct Stm32Status {
  bool     has_rx       = false;
  bool     online       = false;
  uint32_t last_rx_ms   = 0;
  int32_t  car_mode     = 1;
  int32_t  state        = 0;
  int32_t  can_switch   = 0;
  int32_t  target_color = 1;
  int32_t  gate_paused  = 0;
  int32_t  line_online  = 0;
  int32_t  enc_online   = 0;
  int32_t  align_mm      = 0;
  int32_t  align_dx      = 0;
  int32_t  mode_selected = 0;
  int32_t  start_armed   = 0;
  int32_t  rx_cmds       = 0;
  int32_t  vl53_online   = 0;
  int32_t  vl53_mm       = 8190;
  int32_t  cp2_phase     = 0;
  int32_t  cp2_note      = 0;
  int32_t  cp2_slot      = 0;
  int32_t  cp2_anchor    = 0;
  int32_t  cp2_goal_cx   = 0;
  int32_t  cp2_yaw_x10   = 0;
  int32_t  fwd_mm        = 0;
  int32_t  yaw_mm        = 0;
  int32_t  arm_yaw       = 0;
  int32_t  arm_low       = 0;
  int32_t  arm_high      = 90;
  int32_t  arm_grip      = 90;
};

static Stm32Status       g_stm32;
static WebServer         g_server(HTTP_PORT);
static DNSServer         g_dns;
static Preferences       g_prefs;
static WiFiClient        g_mcdClient;
static McdTwinSolver     g_mcdTwin;
static Adafruit_NeoPixel g_rgb(RGB_LED_COUNT, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);

static String            g_mcdIp         = "192.168.4.2";
static uint16_t          g_mcdPort       = 5000;
static bool              g_mcdEnable     = true;
static uint32_t          g_mcdTxCount    = 0;
static uint32_t          s_mcdLastStepMs = 0;
static uint32_t          s_mcdLastConnMs = 0;

static char              s_rx_buf[RX_BUF_MAX];
static size_t            s_rx_len       = 0;
static bool              s_in_frame     = false;
static uint32_t          s_last_ping_ms = 0;
static uint32_t          s_last_led_col = 0xFFFFFFFFUL;

/* ======================== 串口协议解析 ======================== */
static bool parseStatFrame(const char *frame, uint32_t now) {
  if (strncmp(frame, "STAT,", 5) != 0) {
    return false;
  }

  int32_t vals[26];
  int count = 0;
  const char *p = frame + 5;
  while (count < 26) {
    char *end = nullptr;
    long v = strtol(p, &end, 10);
    if (end == p) {
      return false;
    }
    vals[count++] = static_cast<int32_t>(v);
    if (*end == ',') {
      p = end + 1;
    } else if (*end == '\0') {
      break;
    } else {
      return false;
    }
  }
  if (count != 12 && count != 14 && count != 20 && count != 26) {
    return false;
  }

  g_stm32.car_mode      = vals[0];
  g_stm32.state         = vals[1];
  g_stm32.can_switch    = vals[2];
  g_stm32.target_color  = vals[3];
  g_stm32.gate_paused   = vals[4];
  g_stm32.line_online   = vals[5];
  g_stm32.enc_online    = vals[6];
  g_stm32.align_mm      = vals[7];
  g_stm32.align_dx      = vals[8];
  g_stm32.mode_selected = vals[9];
  g_stm32.start_armed   = vals[10];
  g_stm32.rx_cmds       = vals[11];
  if (count >= 14) {
    g_stm32.vl53_online = vals[12];
    g_stm32.vl53_mm     = vals[13];
  }
  if (count >= 20) {
    g_stm32.cp2_phase   = vals[14];
    g_stm32.cp2_note    = vals[15];
    g_stm32.cp2_slot    = vals[16];
    g_stm32.cp2_anchor  = vals[17];
    g_stm32.cp2_goal_cx = vals[18];
    g_stm32.cp2_yaw_x10 = vals[19];
  }
  if (count == 26) {
    g_stm32.fwd_mm      = vals[20];
    g_stm32.yaw_mm      = vals[21];
    g_stm32.arm_yaw     = vals[22];
    g_stm32.arm_low     = vals[23];
    g_stm32.arm_high    = vals[24];
    g_stm32.arm_grip    = vals[25];
  }
  g_stm32.has_rx        = true;
  g_stm32.online        = true;
  g_stm32.last_rx_ms    = now;
  return true;
}

static void pollStm32Uart(uint32_t now) {
  while (Serial1.available() > 0) {
    int ch = Serial1.read();
    if (ch < 0) break;
    char c = static_cast<char>(ch);

    if (c == '$') {
      s_in_frame = true;
      s_rx_len   = 0;
      continue;
    }
    if (!s_in_frame) continue;
    if (c == '\r' || c == '\n') continue;

    if (c == '#') {
      s_rx_buf[s_rx_len] = '\0';
      s_in_frame = false;
      s_rx_len   = 0;
      parseStatFrame(s_rx_buf, now);
    } else if (s_rx_len < (RX_BUF_MAX - 1)) {
      s_rx_buf[s_rx_len++] = c;
    } else {
      s_in_frame = false;
      s_rx_len   = 0;
    }
  }

  if (!g_stm32.has_rx || (now - g_stm32.last_rx_ms) > STM32_OFFLINE_MS) {
    g_stm32.online = false;
  }

  bool needPing = (!g_stm32.has_rx) || ((now - g_stm32.last_rx_ms) > STM32_PING_MS);
  if (needPing && (now - s_last_ping_ms) >= STM32_PING_MS) {
    s_last_ping_ms = now;
    Serial1.print("$PING#\n");
  }
}

/* ======================== NX MCD TCP 客户端（20Hz 28B 小端） ======================== */
static void loadMcdPrefs() {
  g_prefs.begin("mcd", true);
  g_mcdIp     = g_prefs.getString("ip", "192.168.4.2");
  g_mcdPort   = static_cast<uint16_t>(g_prefs.getUShort("port", 5000));
  g_mcdEnable = g_prefs.getBool("en", true);
  g_prefs.end();
  if (g_mcdIp.length() == 0) g_mcdIp = "192.168.4.2";
  if (g_mcdPort == 0) g_mcdPort = 5000;
}

static void saveMcdPrefs() {
  g_prefs.begin("mcd", false);
  g_prefs.putString("ip", g_mcdIp);
  g_prefs.putUShort("port", g_mcdPort);
  g_prefs.putBool("en", g_mcdEnable);
  g_prefs.end();
}

static void serviceMcdTcp(uint32_t now) {
  bool stepDue = ((uint32_t)(now - s_mcdLastStepMs) >= MCD_STEP_MS);
  if (stepDue) {
    s_mcdLastStepMs = now;
    McdTwinInput in;
    in.online   = g_stm32.online;
    in.car_mode = g_stm32.car_mode;
    in.state    = g_stm32.state;
    in.align_mm = g_stm32.align_mm;
    in.fwd_mm   = g_stm32.fwd_mm;
    in.yaw_deg  = g_stm32.arm_yaw;
    in.low_deg  = g_stm32.arm_low;
    in.high_deg = g_stm32.arm_high;
    in.grip_deg = g_stm32.arm_grip;
    g_mcdTwin.update(now, in);
  }

  if (!g_mcdEnable) {
    if (g_mcdClient.connected()) {
      g_mcdClient.stop();
    }
    return;
  }

  if (!g_mcdClient.connected()) {
    if ((uint32_t)(now - s_mcdLastConnMs) >= MCD_RECONNECT_MS) {
      s_mcdLastConnMs = now;
      IPAddress ip;
      bool ok = false;
      if (ip.fromString(g_mcdIp)) {
        ok = g_mcdClient.connect(ip, g_mcdPort, MCD_CONN_TIMEOUT_MS);
      } else {
        ok = g_mcdClient.connect(g_mcdIp.c_str(), g_mcdPort, MCD_CONN_TIMEOUT_MS);
      }
      if (ok) {
        g_mcdClient.setNoDelay(true);
      }
    }
    return;
  }

  while (g_mcdClient.available() > 0) {
    (void)g_mcdClient.read();
  }

  if (stepDue) {
    size_t sent = g_mcdClient.write(
      reinterpret_cast<const uint8_t *>(&g_mcdTwin.pkt),
      sizeof(McdPacket)
    );
    if (sent == sizeof(McdPacket)) {
      g_mcdTxCount++;
    } else {
      g_mcdClient.stop();
    }
  }
}

/* ======================== GPIO48 RGB 状态灯 ======================== */
static void updateRgbLed(uint32_t now) {
  uint32_t target = 0;

  if (!g_stm32.online) {
    target = (((now / 250UL) & 1UL) == 0UL) ? g_rgb.Color(255, 180, 0) : 0;
  } else if (g_stm32.state == 99) {
    target = (((now / 75UL) & 1UL) == 0UL) ? g_rgb.Color(255, 0, 0) : 0;
  } else if (g_stm32.state == 1 && g_stm32.mode_selected == 0) {
    target = (((now / 250UL) & 1UL) == 0UL) ? g_rgb.Color(160, 245, 255) : 0;
  } else if (g_stm32.car_mode == 2) {
    target = g_rgb.Color(0, 255, 0);
  } else {
    target = g_rgb.Color(0, 80, 255);
  }

  if (target != s_last_led_col) {
    s_last_led_col = target;
    g_rgb.setPixelColor(0, target);
    g_rgb.show();
  }
}

/* ======================== HTTP 接口处理 ======================== */
static void handleRoot() {
  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send_P(200, "text/html; charset=utf-8", WEB_UI_HTML);
}

static void handleApiStatus() {
  uint32_t now = millis();
  uint32_t age = g_stm32.has_rx ? (now - g_stm32.last_rx_ms) : 99999UL;

  char json[768];
  snprintf(
    json, sizeof(json),
    "{\"online\":%s,\"car_mode\":%ld,\"state\":%ld,\"can_switch\":%ld,"
    "\"target_color\":%ld,\"gate_paused\":%ld,\"line_online\":%ld,"
    "\"enc_online\":%ld,\"align_mm\":%ld,\"align_dx\":%ld,\"age_ms\":%lu,"
    "\"mode_selected\":%ld,\"start_armed\":%ld,\"rx_cmds\":%ld,"
    "\"vl53_online\":%ld,\"vl53_mm\":%ld,"
    "\"cp2_phase\":%ld,\"cp2_note\":%ld,\"cp2_slot\":%ld,"
    "\"cp2_anchor\":%ld,\"cp2_goal_cx\":%ld,\"cp2_yaw_x10\":%ld,"
    "\"mcd_enable\":%s,\"mcd_conn\":%s,\"mcd_ip\":\"%s\",\"mcd_port\":%u,"
    "\"mcd_tx\":%lu,\"mcd_x\":%ld,\"mcd_y\":%ld,\"mcd_th\":%ld,"
    "\"mcd_b\":%ld,\"mcd_l\":%ld,\"mcd_s\":%ld,\"mcd_g\":%ld}",
    g_stm32.online ? "true" : "false",
    static_cast<long>(g_stm32.car_mode),
    static_cast<long>(g_stm32.state),
    static_cast<long>(g_stm32.can_switch),
    static_cast<long>(g_stm32.target_color),
    static_cast<long>(g_stm32.gate_paused),
    static_cast<long>(g_stm32.line_online),
    static_cast<long>(g_stm32.enc_online),
    static_cast<long>(g_stm32.align_mm),
    static_cast<long>(g_stm32.align_dx),
    static_cast<unsigned long>(age),
    static_cast<long>(g_stm32.mode_selected),
    static_cast<long>(g_stm32.start_armed),
    static_cast<long>(g_stm32.rx_cmds),
    static_cast<long>(g_stm32.vl53_online),
    static_cast<long>(g_stm32.vl53_mm),
    static_cast<long>(g_stm32.cp2_phase),
    static_cast<long>(g_stm32.cp2_note),
    static_cast<long>(g_stm32.cp2_slot),
    static_cast<long>(g_stm32.cp2_anchor),
    static_cast<long>(g_stm32.cp2_goal_cx),
    static_cast<long>(g_stm32.cp2_yaw_x10),
    g_mcdEnable ? "true" : "false",
    g_mcdClient.connected() ? "true" : "false",
    g_mcdIp.c_str(),
    static_cast<unsigned>(g_mcdPort),
    static_cast<unsigned long>(g_mcdTxCount),
    static_cast<long>(g_mcdTwin.pkt.x_mm),
    static_cast<long>(g_mcdTwin.pkt.y_mm),
    static_cast<long>(g_mcdTwin.pkt.theta_deg),
    static_cast<long>(g_mcdTwin.pkt.base_deg),
    static_cast<long>(g_mcdTwin.pkt.bigarm_deg),
    static_cast<long>(g_mcdTwin.pkt.smallarm_deg),
    static_cast<long>(g_mcdTwin.pkt.gripper)
  );

  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send(200, "application/json", json);
}

static void handleApiMcd() {
  bool needReconn = false;
  if (g_server.hasArg("ip")) {
    String ipArg = g_server.arg("ip");
    ipArg.trim();
    if (ipArg.length() >= 7 && ipArg.length() <= 39) {
      if (ipArg != g_mcdIp) {
        g_mcdIp = ipArg;
        needReconn = true;
      }
    }
  }
  if (g_server.hasArg("port")) {
    long p = g_server.arg("port").toInt();
    if (p >= 1 && p <= 65535) {
      uint16_t np = static_cast<uint16_t>(p);
      if (np != g_mcdPort) {
        g_mcdPort = np;
        needReconn = true;
      }
    }
  }
  if (g_server.hasArg("enable")) {
    String enArg = g_server.arg("enable");
    bool newEn = (enArg == "1" || enArg == "true" || enArg == "on");
    if (newEn != g_mcdEnable) {
      g_mcdEnable = newEn;
      needReconn = true;
    }
  }

  saveMcdPrefs();
  if (needReconn || !g_mcdEnable) {
    if (g_mcdClient.connected()) {
      g_mcdClient.stop();
    }
    s_mcdLastConnMs = millis() - MCD_RECONNECT_MS;
  }

  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiMode() {
  if (!g_server.hasArg("car")) {
    g_server.send(400, "application/json", "{\"ok\":false,\"error\":\"missing car\"}");
    return;
  }

  String carArg = g_server.arg("car");
  if (carArg == "1") {
    Serial1.print("$MODE,1#\n");
    g_server.send(200, "application/json", "{\"ok\":true,\"sent\":1}");
  } else if (carArg == "2") {
    Serial1.print("$MODE,2#\n");
    g_server.send(200, "application/json", "{\"ok\":true,\"sent\":2}");
  } else {
    g_server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid car\"}");
  }
}

static void handleApiStart() {
  Serial1.print("$START#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$START#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiEstop() {
  Serial1.print("$ESTOP#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$ESTOP#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiReset() {
  Serial1.print("$RESET#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$RESET#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleNotFound() {
  g_server.sendHeader("Location", "http://192.168.4.1/", true);
  g_server.send(302, "text/plain", "");
}

/* ======================== 初始化与主循环 ======================== */
void setup() {
  Serial.begin(115200);
  Serial1.setRxBufferSize(512);
  Serial1.begin(STM32_BAUD, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);

  loadMcdPrefs();
  g_mcdTwin.reset();

  g_rgb.begin();
  g_rgb.setBrightness(RGB_LED_BRIGHTNESS);
  g_rgb.clear();
  g_rgb.show();

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  WiFi.softAP(AP_SSID, AP_PASS);

  g_dns.start(DNS_PORT, "*", AP_IP);

  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/api/status", HTTP_GET, handleApiStatus);
  g_server.on("/api/mcd", HTTP_POST, handleApiMcd);
  g_server.on("/api/mode", HTTP_POST, handleApiMode);
  g_server.on("/api/start", HTTP_POST, handleApiStart);
  g_server.on("/api/estop", HTTP_POST, handleApiEstop);
  g_server.on("/api/reset", HTTP_POST, handleApiReset);
  g_server.onNotFound(handleNotFound);
  g_server.begin();

  s_last_ping_ms  = millis() - STM32_PING_MS;
  s_mcdLastConnMs = millis() - MCD_RECONNECT_MS;
}

void loop() {
  uint32_t now = millis();
  pollStm32Uart(now);
  serviceMcdTcp(now);
  g_dns.processNextRequest();
  g_server.handleClient();
  updateRgbLed(now);
}
```

### 4.3 `ESP32/src/web_ui.h`（新增 NX MCD 卡片与 JS 逻辑）
```html
  <div class="card">
    <div class="top-row" style="margin-bottom:10px">
      <div class="sec-title" style="margin:0">NX MCD 数字孪生 (TCP)</div>
      <div id="mcdPill" class="pill pill-gray"><span class="dot"></span><span id="mcdState">已关闭</span></div>
    </div>
    <div class="tele-grid">
      <div class="tele-item wide">
        <div class="t-k">底盘位姿 X / Y / θ (mm / deg)</div>
        <div id="valMcdPose" class="t-v">X 0 | Y 0 | θ 0°</div>
      </div>
      <div class="tele-item wide">
        <div class="t-k">机械臂 Base / Big / Small / Grip</div>
        <div id="valMcdArm" class="t-v">B 0° | L 90° | S 0° | G 0</div>
      </div>
    </div>
    <div class="mcd-row">
      <input id="mcdIp" class="mcd-input" type="text" placeholder="MCD 服务端 IP (如 192.168.4.2)">
      <input id="mcdPort" class="mcd-input mcd-port" type="number" min="1" max="65535" placeholder="5000">
    </div>
    <div class="mcd-row">
      <button class="mcd-btn" type="button" onclick="saveMcdCfg()">保存并连接</button>
      <button id="btnMcdToggle" class="mcd-btn sec" type="button" onclick="toggleMcd()">暂停推送</button>
    </div>
  </div>
```

```javascript
function renderMcd(d) {
  if (typeof d.mcd_enable === "undefined") return;
  mcdEnabled = !!d.mcd_enable;
  const pill = document.getElementById("mcdPill");
  const stEl = document.getElementById("mcdState");
  const btnT = document.getElementById("btnMcdToggle");
  if (!mcdEnabled) {
    pill.className = "pill pill-gray";
    stEl.textContent = "已关闭 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn on";
    btnT.textContent = "开启推送";
  } else if (d.mcd_conn) {
    pill.className = "pill pill-on";
    stEl.textContent = "已连接 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn sec";
    btnT.textContent = "暂停推送";
  } else {
    pill.className = "pill pill-off";
    stEl.textContent = "重连中 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn sec";
    btnT.textContent = "暂停推送";
  }
  document.getElementById("valMcdPose").textContent =
    "X " + (d.mcd_x || 0) + " | Y " + (d.mcd_y || 0) + " | θ " + (d.mcd_th || 0) + "°";
  document.getElementById("valMcdArm").textContent =
    "B " + (d.mcd_b || 0) + "° | L " + (d.mcd_l || 90) + "° | S " + (d.mcd_s || 0) + "° | G " + (d.mcd_g || 0);

  const ipEl = document.getElementById("mcdIp");
  const portEl = document.getElementById("mcdPort");
  if (document.activeElement !== ipEl && d.mcd_ip) {
    ipEl.value = d.mcd_ip;
  }
  if (document.activeElement !== portEl && d.mcd_port) {
    portEl.value = String(d.mcd_port);
  }
}

async function saveMcdCfg() {
  const ip = (document.getElementById("mcdIp").value || "").trim();
  const port = (document.getElementById("mcdPort").value || "").trim();
  if (!ip || !port) {
    showToast("请填写 MCD 服务端 IP 与端口");
    return;
  }
  try {
    const q = "ip=" + encodeURIComponent(ip) + "&port=" + encodeURIComponent(port) + "&enable=1";
    const res = await fetch("/api/mcd?" + q, { method: "POST" });
    if (res.ok) {
      showToast("已保存 MCD 配置并触发重连");
      setTimeout(pollStatus, 100);
    } else {
      showToast("保存失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function toggleMcd() {
  const nextEn = mcdEnabled ? "0" : "1";
  try {
    const res = await fetch("/api/mcd?enable=" + nextEn, { method: "POST" });
    if (res.ok) {
      showToast(nextEn === "1" ? "已开启 MCD 推送" : "已暂停 MCD 推送");
      setTimeout(pollStatus, 100);
    } else {
      showToast("操作失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}
```

---

## 五、PC 端本地 TCP 测试脚本

### `tools/mcd_tcp_test_server.py`（完整源码）
```python
#!/usr/bin/env python3
"""
NX MCD TCP 数字孪生本地联调服务端（零第三方依赖）
监听 0.0.0.0:5000，实时接收 ESP32-S3 推送的 28 字节小端报文 (<7i)：
  [Base, Big, Small, Grip, X, Y, Theta]
用法：
  python tools/mcd_tcp_test_server.py [--host 0.0.0.0] [--port 5000]
"""
import argparse
import socket
import struct
import time

PACKET_FMT = "<7i"
PACKET_SIZE = struct.calcsize(PACKET_FMT)  # 28 bytes


def recv_exact(conn: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


def run_server(host: str, port: int) -> None:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(2)
    print(f"[MCD-TEST] Listening on {host}:{port} (expecting {PACKET_SIZE}B little-endian <7i) ...")

    try:
        while True:
            conn, addr = srv.accept()
            print(f"[MCD-TEST] Client connected: {addr[0]}:{addr[1]}")
            frame_cnt = 0
            t0 = time.monotonic()
            try:
                with conn:
                    while True:
                        raw = recv_exact(conn, PACKET_SIZE)
                        if not raw:
                            print(f"[MCD-TEST] Client disconnected: {addr[0]}:{addr[1]} (frames={frame_cnt})")
                            break
                        base_deg, big_deg, small_deg, grip, x_mm, y_mm, theta_deg = struct.unpack(PACKET_FMT, raw)
                        frame_cnt += 1
                        elapsed = time.monotonic() - t0
                        hz = frame_cnt / elapsed if elapsed > 0.2 else 0.0
                        print(
                            f"[{frame_cnt:05d} | {hz:4.1f}Hz] "
                            f"Base={base_deg:+4d}  Big={big_deg:+4d}  Small={small_deg:+4d}  Grip={grip} | "
                            f"X={x_mm:+5d}  Y={y_mm:+5d}  Theta={theta_deg:+4d}"
                        )
            except (ConnectionResetError, OSError) as exc:
                print(f"[MCD-TEST] Connection error: {exc}")
    except KeyboardInterrupt:
        print("\n[MCD-TEST] Stopped by user.")
    finally:
        srv.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="NX MCD 28B TCP test server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5000, help="Bind port (default: 5000)")
    args = parser.parse_args()
    run_server(args.host, args.port)


if __name__ == "__main__":
    main()
```

---

## 六、现场联调步骤（速查）
1. **烧录**：STM32 用 ST-Link 烧录 `CP2_TestStop_STLink`；ESP32-S3 用 PlatformIO 烧录 `esp32-s3`。
2. **连 Wi-Fi**：电脑连接 `AGV-CTRL`（密码 `12345678`），用 `ipconfig` 查电脑 IPv4（通常 `192.168.4.2`）。
3. **先跑 Python 测试脚本**：`python tools/mcd_tcp_test_server.py`，浏览器开 `http://192.168.4.1/`，在 MCD 卡片填电脑 IP 与端口 `5000`，点「保存并连接」，确认终端 20 Hz 打印 7 路数值。
4. **切到 NX MCD**：关掉 Python 脚本释放 5000 端口 → 启动 NX MCD TCP Server（端口 `5000`，Little-Endian，7 × `Int32` 按 `Base, Big, Small, Grip, X, Y, Theta` 映射）。
5. **微调对齐**：若方向/原点有偏差，只改 `ESP32/src/mcd_twin.h` 顶部第 1 节常量并重烧 ESP32，无需动 STM32。
