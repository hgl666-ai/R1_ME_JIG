/**
  ******************************************************************************
  * @file    bsp_encoder.h
  * @brief   AS5600 模拟输出 —— 旋转量统计（移植自 M1 治具 U2 的角度法）
  *
  * 原理：
  *   AS5600 的 OUT 引脚是比例输出，一个机械周期内 0 → VDD（对应 ADC 0 → 4095）
  *   然后回绕。所以不能直接取 min/max 判范围，要对相邻两次采样做"展开"：
  *       delta = raw - prev
  *       delta > +2048  → 正转跨过 0 点，delta -= 4096，回绕计数 +1
  *       delta < -2048  → 反转跨过 0 点，delta += 4096，回绕计数 +1
  *   把 delta 累加得到总转角（带符号），再与"电机净步数换算的期望转角"比较，
  *   比值在容差内 → 编码器跟着电机在转、没丢圈、极对数正确。
  *
  * 与 M1 的差异：
  *   1) 采样源不同：M1 是 1ms 周期读单通道；本工程直接用 BSP_ADC 的窗口快照，
  *      每个 10.75ms 统计窗口取一个点（默认 4000Hz 时约 55 counts，远小于 2048）。
  *   2) 本板 U7(LM358) 会把 AS5600 的高端削平，但展开是"望远镜式累加"，
  *      (末值-初值)+4096×回绕次数，中间削平段差值为 0 不影响总账。
  *   3) 不判 RAIL：本板削顶是硬件常态，不是故障。贴边样本只做记录。
  ******************************************************************************
  */
#ifndef __BSP_ENCODER_H
#define __BSP_ENCODER_H

#include "main.h"
#include <stdint.h>

/* 每圈码值：AS5600 模拟输出一个机械周期 = 12 位满量程 */
#define ENC_COUNTS_PER_REV   4096u
/* 回绕判定阈值。
 * 不能用原来的 2048（半圈）：本板 U7 运放把 AS5600 的高端削平，峰值只剩
 * 2100~2600，回绕时差值 = -(峰值) 只有 2100 左右，勉强够 2048；若某个峰值
 * 落到 2048 以下就直接漏判，总转角会错整整一圈。
 * 取 1024（1/4 圈）：实际每窗口最大步进只有 275 counts（20000Hz 时），
 * 离 1024 有 3.7 倍余量，既不会误判也不会漏判。 */
#define ENC_WRAP_HALF        1024u
/* 期望转角的合格容差（百分比）。
 * M1 原值 20（ratio 800~1200）。本板 2026-12-05 实测 6 次：
 *   ratio = 992 992 996 997 995 997   （极差 5，偏差 0.5%）
 * 收到 3 后合格区间 970~1030，距实测端点仍有 22~33 的余量。
 * 注意：样本只来自一台 DUT + 一种磁铁装配，量产前需多测几十块确认分布。 */
#define ENC_TOL_PCT           3u
/* 每圈电机步数（16 微步 × 200 步/圈） */
#define ENC_MOTOR_STEPS_REV  3200u

/* flags 位定义 */
#define ENC_FLAG_VALID   0x01u   /* 采样点数够，统计有效 */
#define ENC_FLAG_RAIL    0x02u   /* 贴边样本过半（仅记录，不参与判定） */
#define ENC_FLAG_ROT_OK  0x04u   /* 累计转角在期望值的容差内 */
#define ENC_FLAG_WRAP    0x08u   /* 期间发生过回绕（正常，转满一圈必然有） */

typedef struct {
    uint16_t samples;      /* 有效采样点数 */
    uint16_t min_raw;
    uint16_t max_raw;
    int32_t  total;        /* 展开后的累计转角（counts，带符号） */
    uint16_t wraps;        /* 回绕次数 */
    uint16_t max_step;     /* 相邻两点最大跳变（毛刺指示） */
    uint16_t ratio;        /* |total| / 期望转角 × 1000 */
    uint8_t  flags;
} ENC_Stats_t;

/** @brief 开始一次采集：清空统计 */
void                ENC_CaptureBegin(void);

/** @brief 送入一个采样点（由调用方按窗口节奏调用） */
void                ENC_CaptureSample(uint16_t raw);

/** @brief 结束采集并判定；net_steps = 本次运动的净步数（正转-反转） */
void                ENC_CaptureEnd(uint32_t net_steps);

/** @brief 取统计结果 */
const ENC_Stats_t  *ENC_GetStats(void);

#endif /* __BSP_ENCODER_H */
