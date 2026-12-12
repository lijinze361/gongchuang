/**
  ******************************************************************************
  * @file    motor.h
  * @brief   双路直流电机驱动（AT8236 双 H 桥 / TIM1 四路 PWM）
  *
  *   左轮 = TIM1 CH3 / CH4 -> PE13 / PE14 -> BIN1 / BIN2 -> BO1 / BO2
  *   右轮 = TIM1 CH1 / CH2 -> PE9  / PE11 -> AIN1 / AIN2 -> AO1 / AO2
  ******************************************************************************
  */
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 启动 TIM1 四路 PWM，并把电机置为停止（滑行）。必须在 MX_TIM1_Init() 之后调用。 */
void Motor_Init(void);

/* 设置左右轮速度：-100 ~ +100，正数=前进，负数=后退，0=滑行。超范围自动限幅。 */
void Motor_Set(int16_t left, int16_t right);

/* 滑行停车（H 桥输出全关，靠惯性滑行） */
void Motor_Stop(void);

/* 刹车（H 桥把电机绕组短接） */
void Motor_Brake(void);

/* 调试用：把逻辑速度换算成实际输出的 PWM 值（0~100，已含死区补偿）*/
/* 差速闭环当前的修正量（CCR，调试用）*/
int16_t Motor_GetBal(void);

/* 最近一次输出走的是不是"原地转"档（1=是）：调试行 P= 用 */
uint8_t Motor_IsPivot(void);

/* 最近一次实际写进定时器的 CCR（带符号），排查用 */
int16_t Motor_GetCcrL(void);
int16_t Motor_GetCcrR(void);

int16_t Motor_GetPwm(int16_t speed);

/* 调试用：直接给原始占空比（0~100%），绕开死区补偿和斩波。0 = 退出测试。*/
void    Motor_TestDuty(uint8_t pct);
void    Motor_TestWheel(uint8_t side, uint8_t pct);   /* side: 0=左轮 1=右轮；单轮排查用 */
uint8_t Motor_GetTestDuty(void);
/* 调试：当前学到的起转占空比 0~100%（自适应结果）*/
uint8_t Motor_GetKickPct(void);
/* 把学到的起转值重置回按电压算的初始猜测（觉得起步太猛时用）*/
void    Motor_ResetKick(void);
/* 电池电压估计值（用学到的起转占空比反算，单位 V）*/
float   Motor_GetVbat(void);
/* 测试模式下由 20ms 中断调用，直接输出原始占空比 */
void    Motor_TestUpdate(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */