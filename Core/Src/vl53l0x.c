/**
  ******************************************************************************
  * @file    vl53l0x.c
  * @brief   VL53L0X-V2 I2C1 轻量非阻塞测距驱动（适配 STM32F407 HAL 100Hz 主循环）
  ******************************************************************************
  */

#include "vl53l0x.h"
#include "i2c.h"
#include <string.h>

#define VL53_I2C_TIMEOUT_MS         8U
#define VL53_STALL_TIMEOUT_MS       450U
#define VL53_REG_SYSRANGE_START     0x00U
#define VL53_REG_SYSTEM_SEQ_CFG     0x01U
#define VL53_REG_GPIO_HV_MUX_CFG    0x84U
#define VL53_REG_GPIO_CFG           0x0AU
#define VL53_REG_INT_CLEAR          0x0BU
#define VL53_REG_INT_STATUS         0x13U
#define VL53_REG_RANGE_RESULT       0x1EU
#define VL53_REG_MSRC_CFG           0x60U
#define VL53_REG_SIGNAL_RATE_LIM    0x44U
#define VL53_REG_MODEL_ID           0xC0U

volatile VL53L0X_Status_t g_vl53l0x;

static uint8_t  s_stop_variable;
static uint32_t s_last_poll_ms;
static uint32_t s_last_retry_ms;
static uint32_t s_last_rx_ms;
static uint8_t  s_obs_cnt;
static uint8_t  s_clear_cnt;
static uint8_t  s_need_bus_recover;

/* STM32F4 I2C1 总线 9-SCL 脉冲解锁（防止电机/机械臂 EMI 导致 I2C_SR2_BUSY 永久锁死） */
static void vl53_i2c_short_delay(void)
{
  volatile uint32_t n;
  for (n = 0U; n < 80U; n++)
  {
    __NOP();
  }
}

static void vl53_i2c1_recover(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t i;

  (void)HAL_I2C_DeInit(&hi2c1);

  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode  = GPIO_MODE_OUTPUT_OD;
  gpio.Pull  = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  vl53_i2c_short_delay();

  /* 发 9 个 SCL 时钟释放被从机拉低的 SDA */
  for (i = 0U; i < 9U; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    vl53_i2c_short_delay();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    vl53_i2c_short_delay();
  }

  /* 补发一个 STOP 时序 (SCL=1 时 SDA 0->1) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
  vl53_i2c_short_delay();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  vl53_i2c_short_delay();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  vl53_i2c_short_delay();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  vl53_i2c_short_delay();

  MX_I2C1_Init();
  s_need_bus_recover = 0U;
}

typedef struct
{
  uint8_t reg;
  uint8_t val;
} Vl53RegPair_t;

/* ST 官方 VL53L0X 标准默认调优寄存器序列 */
static const Vl53RegPair_t s_tuning_seq[] =
{
  { 0xFF, 0x01 }, { 0x00, 0x00 }, { 0xFF, 0x00 }, { 0x09, 0x00 },
  { 0x10, 0x00 }, { 0x11, 0x00 }, { 0x24, 0x01 }, { 0x25, 0xFF },
  { 0x75, 0x00 }, { 0xFF, 0x01 }, { 0x4E, 0x2C }, { 0x48, 0x00 },
  { 0x30, 0x20 }, { 0xFF, 0x00 }, { 0x30, 0x09 }, { 0x54, 0x00 },
  { 0x31, 0x04 }, { 0x32, 0x03 }, { 0x40, 0x83 }, { 0x46, 0x25 },
  { 0x60, 0x00 }, { 0x27, 0x00 }, { 0x50, 0x06 }, { 0x51, 0x00 },
  { 0x52, 0x96 }, { 0x56, 0x08 }, { 0x57, 0x30 }, { 0x61, 0x00 },
  { 0x62, 0x00 }, { 0x64, 0x00 }, { 0x65, 0x00 }, { 0x66, 0xA0 },
  { 0xFF, 0x01 }, { 0x22, 0x32 }, { 0x47, 0x14 }, { 0x49, 0xFF },
  { 0x4A, 0x00 }, { 0xFF, 0x00 }, { 0x7A, 0x0A }, { 0x7B, 0x00 },
  { 0x78, 0x21 }, { 0xFF, 0x01 }, { 0x23, 0x34 }, { 0x42, 0x00 },
  { 0x44, 0xFF }, { 0x45, 0x26 }, { 0x46, 0x05 }, { 0x40, 0x40 },
  { 0x0E, 0x06 }, { 0x20, 0x1A }, { 0x43, 0x40 }, { 0xFF, 0x00 },
  { 0x34, 0x03 }, { 0x35, 0x44 }, { 0xFF, 0x01 }, { 0x31, 0x04 },
  { 0x4B, 0x09 }, { 0x4C, 0x05 }, { 0x4D, 0x04 }, { 0xFF, 0x00 },
  { 0x44, 0x00 }, { 0x45, 0x20 }, { 0x47, 0x08 }, { 0x48, 0x28 },
  { 0x67, 0x00 }, { 0x70, 0x04 }, { 0x71, 0x01 }, { 0x72, 0xFE },
  { 0x76, 0x00 }, { 0x77, 0x00 }, { 0xFF, 0x01 }, { 0x0D, 0x01 },
  { 0xFF, 0x00 }, { 0x80, 0x01 }, { 0x01, 0xF8 }, { 0xFF, 0x01 },
  { 0x8E, 0x01 }, { 0x00, 0x01 }, { 0xFF, 0x00 }, { 0x80, 0x00 }
};

static HAL_StatusTypeDef vl53_write8(uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(&hi2c1, VL53L0X_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                           &val, 1U, VL53_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef vl53_write16(uint8_t reg, uint16_t val)
{
  uint8_t buf[2];
  buf[0] = (uint8_t)((val >> 8) & 0xFFU);
  buf[1] = (uint8_t)(val & 0xFFU);
  return HAL_I2C_Mem_Write(&hi2c1, VL53L0X_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                           buf, 2U, VL53_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef vl53_read8(uint8_t reg, uint8_t *val)
{
  return HAL_I2C_Mem_Read(&hi2c1, VL53L0X_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                          val, 1U, VL53_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef vl53_read16(uint8_t reg, uint16_t *val)
{
  uint8_t buf[2];
  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, VL53L0X_I2C_ADDR, reg,
                                          I2C_MEMADD_SIZE_8BIT, buf, 2U,
                                          VL53_I2C_TIMEOUT_MS);
  if (st == HAL_OK)
  {
    *val = (uint16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
  }
  return st;
}

static HAL_StatusTypeDef vl53_single_ref_cal(uint8_t vhv_init_byte)
{
  uint32_t start = HAL_GetTick();
  uint8_t status = 0U;

  if (vl53_write8(VL53_REG_SYSRANGE_START, (uint8_t)(0x01U | vhv_init_byte)) != HAL_OK)
  {
    return HAL_ERROR;
  }

  while ((status & 0x07U) == 0U)
  {
    if (vl53_read8(VL53_REG_INT_STATUS, &status) != HAL_OK)
    {
      return HAL_ERROR;
    }
    if ((uint32_t)(HAL_GetTick() - start) >= 120U)
    {
      return HAL_TIMEOUT;
    }
  }

  if (vl53_write8(VL53_REG_INT_CLEAR, 0x01U) != HAL_OK)
  {
    return HAL_ERROR;
  }
  return vl53_write8(VL53_REG_SYSRANGE_START, 0x00U);
}

static HAL_StatusTypeDef vl53_start_continuous(void)
{
  if (vl53_write8(0x80U, 0x01U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0xFFU, 0x01U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x00U, 0x00U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x91U, s_stop_variable) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x00U, 0x01U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0xFFU, 0x00U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x80U, 0x00U) != HAL_OK) return HAL_ERROR;
  return vl53_write8(VL53_REG_SYSRANGE_START, 0x02U); /* 连续背靠背测距 */
}

static HAL_StatusTypeDef vl53_configure_chip(void)
{
  uint8_t id = 0U;
  uint8_t reg_val = 0U;
  uint32_t i;

  if (s_need_bus_recover != 0U ||
      hi2c1.State != HAL_I2C_STATE_READY ||
      __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET)
  {
    vl53_i2c1_recover();
  }

  if (HAL_I2C_IsDeviceReady(&hi2c1, VL53L0X_I2C_ADDR, 1U, 5U) != HAL_OK)
  {
    if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET)
    {
      s_need_bus_recover = 1U;
    }
    return HAL_ERROR;
  }

  if (vl53_read8(VL53_REG_MODEL_ID, &id) != HAL_OK)
  {
    return HAL_ERROR;
  }
  g_vl53l0x.model_id = id;
  if (id != VL53L0X_MODEL_ID_EXPECT)
  {
    return HAL_ERROR;
  }

  /* 1. 标准 I2C 模式与读取 stop_variable */
  if (vl53_write8(0x88U, 0x00U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x80U, 0x01U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0xFFU, 0x01U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x00U, 0x00U) != HAL_OK) return HAL_ERROR;
  if (vl53_read8(0x91U, &s_stop_variable) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x00U, 0x01U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0xFFU, 0x00U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(0x80U, 0x00U) != HAL_OK) return HAL_ERROR;

  /* 2. 关闭 MSRC/PRE_RANGE 限值检查，设信号速率下限 0.25 MCPS */
  if (vl53_read8(VL53_REG_MSRC_CFG, &reg_val) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(VL53_REG_MSRC_CFG, (uint8_t)(reg_val | 0x12U)) != HAL_OK) return HAL_ERROR;
  if (vl53_write16(VL53_REG_SIGNAL_RATE_LIM, 32U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(VL53_REG_SYSTEM_SEQ_CFG, 0xFFU) != HAL_OK) return HAL_ERROR;

  /* 3. 加载官方标准调优表 */
  for (i = 0U; i < (sizeof(s_tuning_seq) / sizeof(s_tuning_seq[0])); i++)
  {
    if (vl53_write8(s_tuning_seq[i].reg, s_tuning_seq[i].val) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }

  /* 4. 配置数据就绪中断标志（低有效）并清中断 */
  if (vl53_write8(VL53_REG_GPIO_CFG, 0x04U) != HAL_OK) return HAL_ERROR;
  if (vl53_read8(VL53_REG_GPIO_HV_MUX_CFG, &reg_val) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(VL53_REG_GPIO_HV_MUX_CFG, (uint8_t)(reg_val & (uint8_t)(~0x10U))) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(VL53_REG_INT_CLEAR, 0x01U) != HAL_OK) return HAL_ERROR;

  /* 5. VHV 与 Phase 参考自校准（约 30ms，仅初始化执行一次） */
  if (vl53_write8(VL53_REG_SYSTEM_SEQ_CFG, 0x01U) != HAL_OK) return HAL_ERROR;
  if (vl53_single_ref_cal(0x40U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(VL53_REG_SYSTEM_SEQ_CFG, 0x02U) != HAL_OK) return HAL_ERROR;
  if (vl53_single_ref_cal(0x00U) != HAL_OK) return HAL_ERROR;
  if (vl53_write8(VL53_REG_SYSTEM_SEQ_CFG, 0xE8U) != HAL_OK) return HAL_ERROR;

  /* 6. 启动连续测距 */
  return vl53_start_continuous();
}

HAL_StatusTypeDef VL53L0X_Init(void)
{
  (void)memset((void *)&g_vl53l0x, 0, sizeof(g_vl53l0x));
  g_vl53l0x.dist_mm = 8190U;
  g_vl53l0x.filt_mm = 8190U;
  s_stop_variable    = 0U;
  s_obs_cnt          = 0U;
  s_clear_cnt        = 0U;
  s_need_bus_recover = 0U;
  s_last_poll_ms     = HAL_GetTick();
  s_last_retry_ms    = s_last_poll_ms;
  s_last_rx_ms       = s_last_poll_ms;

  if (vl53_configure_chip() == HAL_OK)
  {
    g_vl53l0x.online = 1U;
    s_last_rx_ms     = HAL_GetTick();
    return HAL_OK;
  }

  g_vl53l0x.online = 0U;
  return HAL_ERROR;
}

void VL53L0X_Update(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t int_st = 0U;
  uint16_t raw_mm = 8190U;

  if (g_vl53l0x.online == 0U)
  {
    if ((uint32_t)(now - s_last_retry_ms) >= VL53L0X_RETRY_PERIOD_MS)
    {
      s_last_retry_ms = now;
      if (vl53_configure_chip() == HAL_OK)
      {
        g_vl53l0x.online = 1U;
        g_vl53l0x.err_count = 0U;
        s_obs_cnt        = 0U;
        s_clear_cnt      = 0U;
        s_last_rx_ms     = now;
      }
    }
    return;
  }

  if ((uint32_t)(now - s_last_poll_ms) < VL53L0X_POLL_PERIOD_MS)
  {
    return;
  }
  s_last_poll_ms = now;

  if (vl53_read8(VL53_REG_INT_STATUS, &int_st) != HAL_OK)
  {
    g_vl53l0x.err_count++;
    if (g_vl53l0x.err_count >= 5U)
    {
      g_vl53l0x.online       = 0U;
      g_vl53l0x.valid        = 0U;
      g_vl53l0x.obstacle_hit = 0U;
      g_vl53l0x.dist_mm      = 8190U;
      s_obs_cnt              = 0U;
      s_clear_cnt            = 0U;
      s_need_bus_recover     = 1U;
    }
    return;
  }

  if ((int_st & 0x07U) == 0U)
  {
    /* 看门狗：连续 450ms 未产生任何新测距帧（如电源跌落导致芯片退回待机），强制重初始化 */
    if ((uint32_t)(now - s_last_rx_ms) >= VL53_STALL_TIMEOUT_MS)
    {
      g_vl53l0x.online       = 0U;
      g_vl53l0x.valid        = 0U;
      g_vl53l0x.obstacle_hit = 0U;
      g_vl53l0x.dist_mm      = 8190U;
      g_vl53l0x.filt_mm      = 8190U;
      s_obs_cnt              = 0U;
      s_clear_cnt            = 0U;
      s_last_retry_ms        = now - VL53L0X_RETRY_PERIOD_MS;
    }
    return;
  }

  if (vl53_read16(VL53_REG_RANGE_RESULT, &raw_mm) != HAL_OK)
  {
    g_vl53l0x.err_count++;
    return;
  }
  (void)vl53_write8(VL53_REG_INT_CLEAR, 0x01U);

  g_vl53l0x.err_count = 0U;
  g_vl53l0x.rx_count++;
  s_last_rx_ms        = now;

  if ((raw_mm >= 20U) && (raw_mm <= 1800U))
  {
    g_vl53l0x.valid   = 1U;
    g_vl53l0x.dist_mm = raw_mm;
    if (g_vl53l0x.filt_mm >= 2000U || (raw_mm >= 20U && raw_mm <= VL53L0X_GATE_STOP_MM))
    {
      /* 超量程切入或障碍物已进入停车阈值：立即跟踪原始距离（仍由连续 2 帧防误触） */
      g_vl53l0x.filt_mm = raw_mm;
    }
    else if (raw_mm < g_vl53l0x.filt_mm)
    {
      /* 靠近阶段快响应滤波 (3:1)，消除 1500mm->500mm 阶跃的 200ms+ 滞后 */
      g_vl53l0x.filt_mm = (uint16_t)(((uint32_t)raw_mm * 3U + (uint32_t)g_vl53l0x.filt_mm) / 4U);
    }
    else
    {
      /* 远离/抬杆阶段维持平滑滤波 */
      g_vl53l0x.filt_mm = (uint16_t)(((uint32_t)raw_mm + (uint32_t)g_vl53l0x.filt_mm) / 2U);
    }

    /* 滞回比较：<= STOP_MM 连续 2 帧置 1(停车)；>= RESUME_MM 连续 3 帧清 0(继续前进) */
    if (g_vl53l0x.filt_mm <= VL53L0X_GATE_STOP_MM)
    {
      s_clear_cnt = 0U;
      if (s_obs_cnt < 255U)
      {
        s_obs_cnt++;
      }
      if (s_obs_cnt >= VL53L0X_STOP_CONFIRM)
      {
        g_vl53l0x.obstacle_hit = 1U;
      }
    }
    else if (g_vl53l0x.filt_mm >= VL53L0X_GATE_RESUME_MM)
    {
      s_obs_cnt = 0U;
      if (s_clear_cnt < 255U)
      {
        s_clear_cnt++;
      }
      if (s_clear_cnt >= VL53L0X_RESUME_CONFIRM)
      {
        g_vl53l0x.obstacle_hit = 0U;
      }
    }
  }
  else
  {
    /* 超出量程(8190mm，如闸杆已完全抬起无遮挡)：视为大于设定距离，连续 3 帧恢复前进 */
    g_vl53l0x.valid   = 0U;
    g_vl53l0x.dist_mm = 8190U;
    g_vl53l0x.filt_mm = 8190U;
    s_obs_cnt         = 0U;
    if (s_clear_cnt < 255U)
    {
      s_clear_cnt++;
    }
    if (s_clear_cnt >= VL53L0X_RESUME_CONFIRM)
    {
      g_vl53l0x.obstacle_hit = 0U;
    }
  }
}

uint8_t VL53L0X_IsOnline(void)
{
  return g_vl53l0x.online;
}

uint16_t VL53L0X_GetDistanceMm(void)
{
  return g_vl53l0x.dist_mm;
}

uint8_t VL53L0X_IsObstacleDetected(void)
{
  return ((g_vl53l0x.online != 0U) && (g_vl53l0x.obstacle_hit != 0U)) ? 1U : 0U;
}
