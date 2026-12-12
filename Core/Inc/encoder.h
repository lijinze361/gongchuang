/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   MG513 霍尔编码器驱动（TIM3 = 左轮，TIM4 = 右轮）
  *
  *  计数参数：13 PPR × 4 倍频 × 28 减速比 = 1456 counts / 轮转一圈
  *  轮径 65 mm  →  0.14025 mm / count
  *
  *  用法：Encoder_Init() 之后，每 20ms 调一次 Encoder_Update()，
  *        主循环随时用 Encoder_GetSpeedX() 取速度。
  ******************************************************************************
  */
#ifndef __ENCODER_H
#define __ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ------------------------------------------------
 * 硬件参数（换电机 / 换轮子只改这里）
 * ------------------------------------------------ */
#define ENCODER_PPR              13.0f      /* 编码器线数 */
#define ENCODER_MULT             4.0f       /* 4 倍频 */
#define ENCODER_GEAR             28.0f      /* 减速比 */
#define ENCODER_COUNTS_PER_REV   (ENCODER_PPR * ENCODER_MULT * ENCODER_GEAR)   /* 1456 */

#define ENCODER_WHEEL_DIAM_MM    65.0f      /* 轮径 mm（用游标卡尺实测后改这里）*/
#define ENCODER_WHEEL_CIRC_MM    (3.14159265f * ENCODER_WHEEL_DIAM_MM)         /* 204.2 mm */

/* 标定系数：地面直行一段已知距离后反算，1.0 = 未标定
 * 实测 mm/count ÷ 理论 mm/count = 这个系数
 *
 * 2026-12-12 手推 105cm 标定（无打滑）：7868.5 counts -> 0.13344 mm/count
 *   几何系数 = 0.13344 / 0.14025 = 0.952  （轮径 65mm / 1456 counts 都对）
 *
 * 但电机驱动时轮子打滑：命令 50cm 编码器记 506mm、尺子只有 450mm（打滑 ~11%）
 *   所以最终系数再乘 0.9 做打滑补偿：0.952 x 0.90 = 0.856
 *   如果以后换了轮子/地面，按实测重新反算：calib = 实测mm/(counts x 0.14025) */
#define ENCODER_CALIB            0.8560f

#define ENCODER_MM_PER_COUNT     (ENCODER_WHEEL_CIRC_MM / ENCODER_COUNTS_PER_REV * ENCODER_CALIB)

/* ------------------------------------------------
 * 实测映射（2026-11 现场验证，左 = 从车尾看车头的左边）
 *   TIM4 -> 左轮，读数方向正确
 *   TIM3 -> 右轮，读数方向相反，需取负
 * ------------------------------------------------ */
#define ENCODER_LEFT_SIGN        ( 1)     /* TIM4 */
#define ENCODER_RIGHT_SIGN       (-1)     /* TIM3 */

/* ------------------------------------------------
 * 接口
 * ------------------------------------------------ */

/* 启动 TIM3 / TIM4 的编码器模式。必须在 MX_TIM3_Init() / MX_TIM4_Init() 之后调用 */
void Encoder_Init(void);

/* 每 20ms 调用一次：读 CNT、算增量、算速度、累加里程 */
void Encoder_Update(void);

/* 上一个 20ms 周期的计数增量（带符号） */
int16_t Encoder_GetDeltaL(void);
int16_t Encoder_GetDeltaR(void);

/* 当前速度，单位 mm/s（带符号，前进为正） */
float Encoder_GetSpeedL(void);
float Encoder_GetSpeedR(void);

/* 从 Encoder_Init 起累计的计数值（带符号） */
int32_t Encoder_GetTotalL(void);
int32_t Encoder_GetTotalR(void);

/* 里程清零 */
void Encoder_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H */