/**
  ******************************************************************************
  * @file    comm.h
  * @brief   上位机通信协议（USART2，115200，6 字节定长帧）
  *
  *  帧格式：  AA 55 | CMD | D0  D1 (int16 小端) | SUM
  *  SUM = (AA+55+CMD+D0+D1) & 0xFF
  *
  *  一次发送 = 若干个 6 字节帧直接拼在一起（无分隔符）
  ******************************************************************************
  */
#ifndef __COMM_H
#define __COMM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "main.h"     /* 提供 UART_HandleTypeDef */

/* ================= 下行命令字（PC -> MCU） ================= */
#define CMD_RESERVED      0x00u   /* 保留（红蓝方由上位机设置，不再查询） */
#define CMD_STRAIGHT      0x01u   /* 前后误差：正=前进，负=后退（送 PID） */
#define CMD_TURN          0x02u   /* 转向误差：正=右，负=左（送 PID） */
#define CMD_GRAB          0x03u   /* 夹爪：0=开，1=关 */
#define CMD_CAM_ANGLE     0x04u   /* 相机俯角：0=水平，向下为正（-20~100） */
#define CMD_TURN_ANGLE    0x05u   /* 相对转角（一次性）：正=顺时针 */
#define CMD_ANGLE_CALIB   0x06u   /* 绝对角度校准（语义待定，当前忽略） */
#define CMD_STRAIGHT_DIS  0x07u   /* 距离直行：厘米，正=前进，负=后退 */
#define CMD_STOP          0x08u   /* 停车 */

/* ================= 上行命令字（MCU -> PC） ================= */
/* 0x00 就是上位机 Feedback.START：按键发 00,1 启动任务，开机发 00,2 复位。*/
#define FB_START          0x00u   /* 启动/复位：1=启动任务，2=复位 */
#define FB_ANGLE          0x01u   /* 绝对角度 0~360，逆时针增大，50Hz 上报 */
#define FB_RESET          0x02u   /* 单片机复位通报：数据位 0 -> 让上位机也复位任务（新约定）*/
#define FB_STRAIGHT_DONE  0x07u   /* 定距直行完成，数据位填 0 */


/* 启动 USART2 的 DMA + IDLE 接收 */
void Comm_Init(void);

/* 由 main.c 的 HAL_UARTEx_RxEventCallback 调用（huart = 实际收到数据的那个串口）*/
void COMM_RxCallback(UART_HandleTypeDef *huart, uint16_t Size);

/* 主循环调用：处理待发送的上行帧（非阻塞，内部才真正发） */
void Comm_SendTask(void);

/* 接收看门狗：串口出错后自动重新挂上 DMA 接收（主循环每 500ms 调一次即可）*/
void Comm_RxWatchdog(void);

/* ---------- 下行状态读取 ---------- */
int16_t  Comm_GetXpx(void);         /* x 像素差 */
int16_t  Comm_GetYpx(void);         /* y 像素差 */
uint8_t  Comm_GetGrab(void);        /* 0=开 1=关 */
uint32_t Comm_GetGrabSeq(void);     /* 收到 03 的次数（手动 G 命令据此交还控制权）*/
int16_t  Comm_GetCamAngle(void);    /* -20~80，负 = 抬头 */
uint16_t Comm_GetReportMs(void);   /* 调试行周期 ms（RP 命令可改）*/
uint32_t Comm_GetLastRxMs(void);    /* 最后一个有效帧的时间戳 */
uint32_t Comm_GetRxCount(void);     /* 累计收到的有效帧数（调试用）*/
uint8_t  Comm_GetLastCmd(void);      /* 最近收到的命令字（调试用）*/

/* 失联保护用：丢掉旧的视觉误差，避免恢复瞬间用旧值驱动一下 */
void     Comm_ResetVision(void);

/* 调试用：从 FIFO 里取一条收到的命令，返回 false 表示队列空 */
bool     Comm_GetLog(uint8_t *cmd, int16_t *val);
/* 调试口（USART3）输出：非阻塞，直接进发送环形缓冲 */
void     Comm_DebugPut(const char *s, uint16_t n);

/* 主循环调用：处理发送侧 resync 并推动 DMA 发送 */
void     Comm_Flush(void);

/* 由 main.c 的 HAL 回调转发 */
void     Comm_TxComplete(UART_HandleTypeDef *hu);
void     Comm_TxError(UART_HandleTypeDef *hu);

/* 线路质量统计（调试行 ue= / td=）*/
uint32_t Comm_GetUartErr(void);
uint32_t Comm_GetTxDrop(void);
uint32_t Comm_GetLogDrop(void);       /* 因队列满被丢弃的条数 */

/* ---------- 一次性事件（读后自动清除） ---------- */
bool Comm_TakeTurnAngle(int16_t *deg);
bool Comm_TakeMoveCm(int16_t *cm);
bool Comm_TakeStop(void);          /* 收到过 08 停车：读后自动清除 */

/* A 命令：一步动作（先转 deg 度，再走 cm 厘米，速度 mmps）*/



/* ---------- 上行发送 ---------- */
/* 只置标志，由 Comm_SendTask 在主循环里真正发出 */
void Comm_SendStart(uint8_t v);              /* 1 = 启动任务，2 = 复位 */
void Comm_SendReset(void);                   /* 单片机复位通报：连发几次 0x02,0（兼容旧 0x00,2）*/

/* 立即入队发送（非阻塞，DMA 后台完成）*/
void Comm_SendAngle(uint16_t deg);           /* 绝对角度 0~360 */

/* 中断里调用：只置标志，主循环真正发送 */
void Comm_QueueStraightDone(void);
void Comm_QueueMoveCm(int16_t cm);            /* 供 A 命令：转完后自动接着直行 */
int16_t Comm_TakeStepCm(void);               /* 取走待走的厘米数（0 = 没有）*/           /* 定距直行完成回包 */

#ifdef __cplusplus
}
#endif

#endif /* __COMM_H */
