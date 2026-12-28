/**
  ******************************************************************************
  * @file    line_sensor.c
  * @brief   八路循迹传感器统一感知实现（等距权重、簇分解与边沿选择）
  ******************************************************************************
  */

#include "line_sensor.h"
#include "track_uart.h"

/* 物理等距对称权重（相邻探头严格等间距 10，消除旧版 -10/+10 中心双倍跳变） */
static const int16_t s_weight[TRACK_SENSOR_COUNT] =
{
  -35, -25, -15, -5, 5, 15, 25, 35
};

static LineSensor_State_t s_state;
static uint8_t s_cand_mask;
static uint8_t s_stable_mask;
static uint8_t s_cand_count;
static int16_t s_last_valid_err;

static int16_t sensor_abs16(int16_t v)
{
  return (v >= 0) ? v : (int16_t)(-v);
}

static int16_t sensor_range_avg(uint8_t start, uint8_t end)
{
  int32_t sum = 0;
  int32_t cnt = 0;
  uint8_t i;

  if (end >= TRACK_SENSOR_COUNT)
  {
    end = (uint8_t)(TRACK_SENSOR_COUNT - 1U);
  }
  for (i = start; i <= end; i++)
  {
    sum += (int32_t)s_weight[i];
    cnt++;
  }
  if (cnt <= 0)
  {
    return 0;
  }
  return (int16_t)(sum / cnt);
}

static uint8_t sensor_read_raw_mask(void)
{
  uint8_t mask = TrackUart_GetRawMask();

#if TRACK_SENSOR_REVERSE
  {
    uint8_t rev = 0U;
    uint32_t i;
    for (i = 0U; i < TRACK_SENSOR_COUNT; i++)
    {
      if ((mask & (uint8_t)(1U << i)) != 0U)
      {
        rev |= (uint8_t)(1U << (TRACK_SENSOR_COUNT - 1U - i));
      }
    }
    mask = rev;
  }
#endif

  return mask;
}

static void sensor_evaluate(uint8_t mask)
{
  int32_t sum = 0;
  uint8_t count = 0U;
  uint8_t cnum = 0U;
  uint8_t in_run = 0U;
  uint8_t i;

  for (i = 0U; i < (uint8_t)TRACK_SENSOR_COUNT; i++)
  {
    if ((mask & (uint8_t)(1U << i)) != 0U)
    {
      sum += (int32_t)s_weight[i];
      count++;

      if (in_run == 0U)
      {
        if (cnum < LINE_SENSOR_MAX_CLUSTERS)
        {
          s_state.clusters[cnum].start = i;
          s_state.clusters[cnum].end   = i;
          in_run = 1U;
        }
      }
      else
      {
        s_state.clusters[cnum].end = i;
      }
    }
    else if (in_run != 0U)
    {
      uint8_t st = s_state.clusters[cnum].start;
      uint8_t en = s_state.clusters[cnum].end;
      s_state.clusters[cnum].width      = (uint8_t)(en - st + 1U);
      s_state.clusters[cnum].center_err = sensor_range_avg(st, en);
      cnum++;
      in_run = 0U;
    }
  }

  if ((in_run != 0U) && (cnum < LINE_SENSOR_MAX_CLUSTERS))
  {
    uint8_t st = s_state.clusters[cnum].start;
    uint8_t en = s_state.clusters[cnum].end;
    s_state.clusters[cnum].width      = (uint8_t)(en - st + 1U);
    s_state.clusters[cnum].center_err = sensor_range_avg(st, en);
    cnum++;
  }

  s_state.mask               = mask;
  s_state.active_count       = count;
  s_state.cluster_count      = cnum;
  s_state.line_lost          = (count == 0U) ? 1U : 0U;
  s_state.all_black          = (mask == 0xFFU) ? 1U : 0U;
  s_state.is_single_line     = ((cnum == 1U) && (count >= 1U) && (count <= 6U)) ? 1U : 0U;
  s_state.left_outer_black   = ((mask & 0x01U) != 0U) ? 1U : 0U;
  s_state.right_outer_black  = ((mask & 0x80U) != 0U) ? 1U : 0U;
  s_state.is_centered_single = ((s_state.is_single_line != 0U) &&
                                ((mask & 0x81U) == 0U)) ? 1U : 0U;
  /* 真·160mm 横杠必须是单一连续实心黑簇(cnum==1)且覆盖>=7路+左右外侧；
   * 交叉口/汇合口/干扰圆的双簇分岔(如 11101111, cnum==2)直接从感知层剔除，绝不误判为横杠！ */
  s_state.is_crossbar    = ((cnum == 1U) &&
                            (count >= 7U) &&
                            ((mask & 0x03U) != 0U) &&
                            ((mask & 0xC0U) != 0U)) ? 1U : 0U;

  if (count > 0U)
  {
    s_state.error    = (int16_t)(sum / (int32_t)count);
    s_last_valid_err = s_state.error;
  }
  else
  {
    s_state.error = s_last_valid_err;
  }
}

void LineSensor_Init(void)
{
  uint8_t raw = sensor_read_raw_mask();

  s_cand_mask      = raw;
  s_stable_mask    = raw;
  s_cand_count     = LINE_SENSOR_STABLE_SAMPLES;
  s_last_valid_err = 0;

  s_state.raw_mask = raw;
  s_state.link_ok  = TrackUart_IsOnline();
  sensor_evaluate(raw);
}

void LineSensor_Update(void)
{
  uint8_t raw = sensor_read_raw_mask();

  s_state.raw_mask = raw;
  s_state.link_ok  = TrackUart_IsOnline();

  if (raw == s_cand_mask)
  {
    if (s_cand_count < LINE_SENSOR_STABLE_SAMPLES)
    {
      s_cand_count++;
    }
  }
  else
  {
    s_cand_mask  = raw;
    s_cand_count = 1U;
  }

  if (s_cand_count >= LINE_SENSOR_STABLE_SAMPLES)
  {
    s_stable_mask = s_cand_mask;
  }

  sensor_evaluate(s_stable_mask);
}

uint8_t LineSensor_SelectError(const LineSensor_State_t *s,
                               LineSensor_TrackMode_t mode,
                               int16_t prev_err,
                               int16_t *err_out)
{
  uint8_t sel = 0U;
  uint8_t st;
  uint8_t en;
  int16_t err;

  if ((s == NULL) || (err_out == NULL) || (s->cluster_count == 0U))
  {
    return 0U;
  }

  if (s->cluster_count >= 2U)
  {
    if (mode == LINE_TRACK_LEFT_EDGE)
    {
      sel = 0U;
    }
    else if (mode == LINE_TRACK_RIGHT_EDGE)
    {
      sel = (uint8_t)(s->cluster_count - 1U);
    }
    else
    {
      int16_t best_diff = 10000;
      uint8_t i;
      for (i = 0U; i < s->cluster_count; i++)
      {
        int16_t diff = sensor_abs16((int16_t)(s->clusters[i].center_err - prev_err));
        if (diff < best_diff)
        {
          best_diff = diff;
          sel = i;
        }
      }
    }
  }

  st = s->clusters[sel].start;
  en = s->clusters[sel].end;

  if (mode == LINE_TRACK_LEFT_EDGE)
  {
    /* 平滑无突变·真左缘追踪 + 干扰圆切点强力左切（解决 400mm 车身 200mm 前探杆在 180° 左 U 弯外漂进圆）：
     * 1) 7~8 路切点粘连颈部(width>=7)：立刻满舵 -35 压低前速原地左扣，绝不滑进右侧干扰圆！
     * 2) 双簇开口(cluster_count>=2)：已明确看到左侧主 S 弯与右侧干扰圆分离，强制至少 -25 紧跟左簇；
     * 3) 普通单线：单调曲线 st=6:+35, st=5:+25, st=4:+15, st=3:+5, st=2:-5, st=1:-15, st=0:-28, en<=1:-35 */
    if ((s->cluster_count == 1U) && (s->active_count >= 7U))
    {
      err = -35;
    }
    else if ((s->cluster_count == 1U) && (s->active_count == 6U) &&
             (en == (TRACK_SENSOR_COUNT - 1U)) && (st <= 2U))
    {
      /* 右侧干扰圆刚开始亲吻 x8 形成 6 路宽团(如 00111111)时提前 30mm 启动强左扣，抢在车头滑入切点前甩回主线 */
      err = (st <= 1U) ? -35 : -28;
    }
    else if ((st == 0U) && (en <= 1U))
    {
      err = -35;
    }
    else if (st == 0U)
    {
      err = -28;
    }
    else
    {
      err = (int16_t)(s_weight[st] + 10);
      if (err > 35)
      {
        err = 35;
      }
      else if (err < -35)
      {
        err = -35;
      }
    }

    if ((s->cluster_count >= 2U) && (err > -25))
    {
      err = -25;
    }

    *err_out = err;
    return 1U;
  }

  if (mode == LINE_TRACK_RIGHT_EDGE)
  {
    /* 平滑无突变·真右缘追踪（预向内右偏 5~10mm 锁死小车2右侧分支）：
     * 1) 单调曲线：en=1:-35, en=2:-25, en=3:-15, en=4:-5, en=5:+5, en=6:+15, en=7:+30, st>=6:+35；
     * 2) 双簇分岔且最右簇已向右偏出(en>=6)：强制至少 +25 强力右切锁死小车 2 右支
     *    （注：直道汇合口最右簇仍在 en=5 时保持 +5 稳走直线，绝不扯飞到右侧白底！） */
    if ((en == (TRACK_SENSOR_COUNT - 1U)) && (st >= 6U))
    {
      err = 35;
    }
    else if (en == (TRACK_SENSOR_COUNT - 1U))
    {
      err = 30;
    }
    else
    {
      err = (int16_t)(s_weight[en] - 10);
      if (err > 35)
      {
        err = 35;
      }
      else if (err < -35)
      {
        err = -35;
      }
    }

    if ((s->cluster_count >= 2U) && (en >= 6U) && (err < 25))
    {
      err = 25;
    }
    if ((s->cluster_count >= 2U) && (en == (TRACK_SENSOR_COUNT - 1U)))
    {
      err = 35;
    }

    *err_out = err;
    return 1U;
  }

  *err_out = s->clusters[sel].center_err;
  return 1U;
}

const LineSensor_State_t *LineSensor_GetState(void)
{
  return &s_state;
}
