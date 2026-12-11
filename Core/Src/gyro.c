/**
  ******************************************************************************
  * @file    gyro.c
  * @brief   JY61P 六轴姿态传感器驱动（USART6 @ 115200，DMA + IDLE 接收）
  ******************************************************************************
  */
#include "gyro.h"
#include "usart.h"

#define GYRO_RX_BUF_SIZE   128      /* 一次 IDLE 的接收缓冲（一组数据才 33 字节）*/
#define GYRO_PKT_LEN       11       /* 单个数据包长度 */
#define GYRO_OFFLINE_MS    200      /* 超过这个时间没收到角度帧就认为掉线 */

static uint8_t s_rx_buf[GYRO_RX_BUF_SIZE];
static uint8_t s_pkt[GYRO_PKT_LEN];     /* 正在拼装的包 */
static uint8_t s_idx;                   /* 已收字节数，0 表示在等帧头 */

static volatile GYRO_Data s_data;
static volatile float    s_yaw_raw;     /* 未扣偏移的原始航向 */
static float             s_yaw_offset;  /* ZeroYaw 记录的偏移 */

/* 拼小端 int16 */
static int16_t s16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[1] << 8) | (uint16_t)p[0]);
}

/* 校验 + 解码一个完整包 */
static void gyro_decode(const uint8_t *p)
{
    uint32_t i;
    uint8_t  sum = 0;

    for (i = 0; i < GYRO_PKT_LEN - 1; i++)
    {
        sum += p[i];
    }

    if (sum != p[GYRO_PKT_LEN - 1])
    {
        return;                             /* 校验失败，整包丢弃 */
    }

    switch (p[1])
    {
    case 0x51:                              /* 加速度 + 温度 */
        s_data.ax   = s16(&p[2]) / 32768.0f * 16.0f;
        s_data.ay   = s16(&p[4]) / 32768.0f * 16.0f;
        s_data.az   = s16(&p[6]) / 32768.0f * 16.0f;
        s_data.temp = s16(&p[8]) / 100.0f;
        break;

    case 0x52:                              /* 角速度 + 温度 */
        s_data.wx   = s16(&p[2]) / 32768.0f * 2000.0f;
        s_data.wy   = s16(&p[4]) / 32768.0f * 2000.0f;
        s_data.wz   = s16(&p[6]) / 32768.0f * 2000.0f;
        s_data.temp = s16(&p[8]) / 100.0f;
        break;

    case 0x53:                              /* 角度 + 版本号 */
        s_data.roll    = s16(&p[2]) / 32768.0f * 180.0f;
        s_data.pitch   = s16(&p[4]) / 32768.0f * 180.0f;
        s_yaw_raw      = s16(&p[6]) / 32768.0f * 180.0f;
        s_data.yaw     = s_yaw_raw - s_yaw_offset;
        s_data.last_ms = HAL_GetTick();
        s_data.frames++;
        break;

    default:
        break;
    }
}

/* 字节流状态机：任意位置开始都能同步，丢字节后会自动重新找帧头 */
static void gyro_feed_byte(uint8_t b)
{
    if (s_idx == 0)
    {
        if (b == 0x55)
        {
            s_pkt[0] = b;
            s_idx    = 1;
        }
        return;
    }

    if (s_idx == 1)
    {
        if ((b == 0x51) || (b == 0x52) || (b == 0x53))
        {
            s_pkt[1] = b;
            s_idx    = 2;
        }
        else if (b != 0x55)
        {
            s_idx = 0;                      /* 类型字节不对，丢掉重新找帧头 */
        }
        /* b == 0x55 时保持 s_idx = 1，相当于把它当作新的帧头 */
        return;
    }

    s_pkt[s_idx++] = b;

    if (s_idx == GYRO_PKT_LEN)
    {
        gyro_decode(s_pkt);
        s_idx = 0;
    }
}

void GYRO_Init(void)
{
    s_idx        = 0;
    s_yaw_offset = 0.0f;

    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, s_rx_buf, sizeof(s_rx_buf));
}

/* 由 main.c 的 HAL_UARTEx_RxEventCallback 调用 */
void GYRO_RxCallback(uint16_t Size)
{
    uint16_t i;

    for (i = 0; i < Size; i++)
    {
        gyro_feed_byte(s_rx_buf[i]);
    }

    /* DMA 是 NORMAL 模式，收完就停，这里必须重新启动 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart6, s_rx_buf, sizeof(s_rx_buf));
}

/* 接收看门狗：USART6 出错后重新挂上 DMA 接收（否则陀螺仪数据会永久停止）*/
void GYRO_RxWatchdog(void)
{
    if (huart6.RxState == HAL_UART_STATE_BUSY_RX) { return; }

    __HAL_UART_CLEAR_OREFLAG(&huart6);

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, s_rx_buf, (uint16_t)sizeof(s_rx_buf)) != HAL_OK)
    {
        (void)HAL_UART_AbortReceive(&huart6);
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart6, s_rx_buf, (uint16_t)sizeof(s_rx_buf));
    }
}

void GYRO_Get(GYRO_Data *out)
{
    if (out == 0)
    {
        return;
    }

    out->roll    = s_data.roll;
    out->pitch   = s_data.pitch;
    out->yaw     = s_data.yaw;
    out->wx      = s_data.wx;
    out->wy      = s_data.wy;
    out->wz      = s_data.wz;
    out->ax      = s_data.ax;
    out->ay      = s_data.ay;
    out->az      = s_data.az;
    out->temp    = s_data.temp;
    out->last_ms = s_data.last_ms;
    out->frames  = s_data.frames;
}

float GYRO_GetYaw(void)
{
    return s_data.yaw;
}

float GYRO_GetWz(void)
{
    return s_data.wz;
}

void GYRO_ZeroYaw(void)
{
    s_yaw_offset = s_yaw_raw;
    s_data.yaw   = 0.0f;
}

uint32_t GYRO_GetFrames(void)
{
    return s_data.frames;
}

bool GYRO_IsOnline(void)
{
    return (HAL_GetTick() - s_data.last_ms) < GYRO_OFFLINE_MS;
}