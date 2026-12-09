/**
  ******************************************************************************
  * @file    comm.c
  * @brief   上位机通信协议（USART2，115200，6 字节定长帧）
  ******************************************************************************
  */
#include "comm.h"
#include "usart.h"
#include "main.h"
#include <string.h>
#include <stdio.h>   /* sprintf：ASCII 命令回显 */
#include "control.h"   /* Control_SetKpX / Control_SetKpY */
#include "motor.h"     /* Motor_TestDuty / Motor_GetTestDuty */

#define COMM_RX_BUF_SIZE    64      /* DMA 单次接收缓冲 */
#define COMM_PARSE_SIZE     192     /* 解析缓冲（可放 32 帧）*/
#define COMM_FRAME_LEN      6

static uint8_t  s_rx_buf[COMM_RX_BUF_SIZE];     /* USART2 接收缓冲 */
static uint8_t  s_rx_buf3[COMM_RX_BUF_SIZE];    /* USART3 接收缓冲 */

static uint8_t  s_parse_buf[COMM_PARSE_SIZE];
static uint16_t s_parse_len;

/* ---------- 下行状态 ---------- */
static volatile int16_t  s_x_px;
static volatile int16_t  s_y_px;
static volatile uint8_t  s_grab;
static volatile uint8_t  s_cam;
static volatile uint32_t s_last_rx_ms;

/* ---------- 一次性事件 ---------- */
static volatile uint8_t  s_stop_req;         /* 收到 08 停车请求 */
static volatile uint8_t  s_step_new;         /* A 命令：一步动作待执行 */
static volatile int16_t  s_step_deg;         /* 转角（度，正=顺时针）*/
static volatile int16_t  s_step_cm;          /* 距离（cm，正=前进）*/
static volatile int16_t  s_step_spd;         /* 速度（mm/s，0=默认）*/
static volatile uint8_t  s_turn_angle_new;
static volatile int16_t  s_turn_angle;
static volatile uint8_t  s_move_cm_new;
static volatile int16_t  s_move_cm;

/* ---------- 上行待发事件 ---------- */
static volatile uint32_t s_rx_count;
static volatile uint8_t  s_last_cmd;        /* 最近收到的命令字 */

/* ---------- 收到的命令 FIFO（调试用，主循环打出去）---------- */
#define COMM_LOG_SIZE   32u
static volatile uint8_t  s_log_cmd[COMM_LOG_SIZE];
static volatile int16_t  s_log_val[COMM_LOG_SIZE];
static volatile uint8_t  s_log_head;
static volatile uint8_t  s_log_tail;
static volatile uint32_t s_log_drop;
static volatile uint8_t  s_sdone_pending;   /* 直行完成回包待发 */
static volatile uint8_t  s_start_pending;   /* START 待发 */
static volatile uint8_t  s_start_val;       /* START 的值：1=启动，2=复位 */
static volatile uint8_t  s_start_wait_pc;   /* 1 = 等 PC 发第一帧后再发 START */

/* ============================================================
 * 发送一个 6 字节帧（阻塞，只能在主循环调用）
 * ============================================================ */
static void comm_send_frame(uint8_t cmd, int16_t val)
{
    uint8_t f[COMM_FRAME_LEN];
    uint8_t sum = 0;
    uint8_t i;

    f[0] = 0xAA;
    f[1] = 0x55;
    f[2] = cmd;
    f[3] = (uint8_t)((uint16_t)val & 0xFFu);
    f[4] = (uint8_t)(((uint16_t)val >> 8) & 0xFFu);

    for (i = 0; i < 5u; i++)
    {
        sum = (uint8_t)(sum + f[i]);
    }
    f[5] = sum;

    HAL_UART_Transmit(&huart2, f, COMM_FRAME_LEN, 20);   /* 上位机固定接 USART2 */
}

/* ============================================================
 * 命令分发
 * ============================================================ */
static void comm_dispatch(uint8_t cmd, int16_t val)
{
    switch (cmd)
    {
    case CMD_RESERVED:
        break;                      /* 保留，不处理 */

    case CMD_ANGLE_CALIB:
        break;                      /* 语义待定，当前忽略 */

    case CMD_STRAIGHT:
        s_y_px = val;
        break;

    case CMD_TURN:
        s_x_px = val;
        break;

    case CMD_GRAB:
        s_grab = (uint8_t)((val != 0) ? 1u : 0u);
        break;

    case CMD_CAM_ANGLE:
        if (val < 0)       { s_cam = 0u; }
        else if (val > 80) { s_cam = 80u; }
        else               { s_cam = (uint8_t)val; }
        break;

    case CMD_TURN_ANGLE:
        s_turn_angle     = val;
        s_turn_angle_new = 1u;
        break;

    case CMD_STRAIGHT_DIS:
        s_move_cm     = val;
        s_move_cm_new = 1u;
        break;

    case CMD_STOP:
        s_x_px = 0;
        s_y_px = 0;
        /* 停车要把状态机一起停掉（TURN / MOVE 中途也能停），
         * 并丢弃还没执行的一次性命令，否则停车后还会蹦出来执行一次。*/
        s_turn_angle_new = 0u;
        s_move_cm_new    = 0u;
        s_step_new       = 0u;
        s_stop_req       = 1u;
        break;

    default:
        break;
    }

    s_start_wait_pc = 0u;           /* PC 已经开口，欠它的 START 可以发了 */
    s_last_cmd   = cmd;

    /* 入队，供主循环打到调试口 */
    {
        uint8_t nxt = (uint8_t)((s_log_head + 1u) % COMM_LOG_SIZE);
        if (nxt != s_log_tail)
        {
            s_log_cmd[s_log_head] = cmd;
            s_log_val[s_log_head] = val;
            s_log_head = nxt;
        }
        else
        {
            s_log_drop++;
        }
    }

    s_last_rx_ms = HAL_GetTick();
    s_rx_count++;
}

/* ============================================================
 * 字节流解析：滑窗找 AA 55，失败只前移 1 字节
 * ============================================================ */
static void comm_parse(void)
{
    uint16_t i = 0;

    while ((s_parse_len - i) >= COMM_FRAME_LEN)
    {
        uint8_t sum = 0;
        uint8_t k;
        int16_t val;

        if ((s_parse_buf[i] != 0xAAu) || (s_parse_buf[i + 1] != 0x55u))
        {
            i++;
            continue;
        }

        for (k = 0; k < 5u; k++)
        {
            sum = (uint8_t)(sum + s_parse_buf[i + k]);
        }

        if (sum != s_parse_buf[i + 5])
        {
            i++;
            continue;
        }

        val = (int16_t)(((uint16_t)s_parse_buf[i + 4] << 8) | (uint16_t)s_parse_buf[i + 3]);
        comm_dispatch(s_parse_buf[i + 2], val);

        i = (uint16_t)(i + COMM_FRAME_LEN);
    }

    if (i > 0u)
    {
        uint16_t remain = (uint16_t)(s_parse_len - i);
        if (remain > 0u)
        {
            memmove(s_parse_buf, &s_parse_buf[i], remain);
        }
        s_parse_len = remain;
    }
}

/* ============================================================
 * 把收到的字节喂进解析缓冲
 * ============================================================ */
static void comm_feed(const uint8_t *data, uint16_t len)
{
    if (len > COMM_PARSE_SIZE)
    {
        data = &data[len - COMM_PARSE_SIZE];
        len  = COMM_PARSE_SIZE;
        s_parse_len = 0u;
    }

    if ((uint16_t)(s_parse_len + len) > COMM_PARSE_SIZE)
    {
        s_parse_len = 0u;               /* 溢出则丢弃旧数据 */
    }

    memcpy(&s_parse_buf[s_parse_len], data, len);
    s_parse_len = (uint16_t)(s_parse_len + len);

    comm_parse();
}

/* ============================================================
 * 对外接口
 * ============================================================ */
/* ============================================================
 * USART3 上的 ASCII 命令（运行时调参，115200；不用回车，50ms 无新字符即结束）
 *
 *   单字母（兼容原有）：
 *     X<n>     转向灵敏度 kx ×1000        默认 10（16px = 1°）
 *     Y<n>     前进增益   ky ×1000        默认 25
 *     D<n>     原始占空比测试 0~100（上位机停发时才生效）
 *
 *   双字母：
 *     PD<n>    左右已对准死区（像素）      默认 20
 *     PY<n>    前后已对准死区（像素）      默认 20
 *     TK<n>    追踪转向 KP ×1000           默认 400
 *     TD<n>    追踪转向 KD ×1000           默认 40
 *     TW<n>    转向速度上限 ×10            默认 30
 *     TT<n>    停转容差（度）×10           默认 15
 *     （电池电压不用设：程序用学到的起转占空比自动反算，调试行 Vb= 可看）
 *     KR       把学到的起转值重置回按当前电压算的猜测值
 *     A<deg>,<cm>,<mm/s>  一步动作：先转 deg 度，再走 cm 厘米，速度 mm/s
 *                         例：A0,150,1200 = 直行 150cm 满速；A90,0,0 = 右转 90 度
 *     AX       立即停车（等价于二进制 08）
 *     W<amp>,<hz x10>,<ms>  原地摆头：振幅(度)、频率x10、时长ms
 *     SC       打散序列：转45 -> 前进200cm -> 转225 -> 前进50cm -> 转270 -> 前进50cm
 *     H        车头转到"当前位置指向正方形中心"的方位（里程计+陀螺仪），500ms 打印调试
 *                         例：W20,5,3000 = 左右各 20 度，0.5Hz，摇 3 秒
 *
 *   例：PD40   TK500   TW20   pd=40   都可以
 *   每条成功的命令都会回显一行  #TK=400
 * ============================================================ */
#define COMM_CMD_MAX   24u     /* 一条 ASCII 命令最长字符数（A-180,-200,1000 = 15）*/
static char    s_acmd[COMM_CMD_MAX];
static volatile uint8_t s_acmd_len;
static volatile uint32_t s_acmd_ms;      /* 最后一个字符到达时刻 */

/* 命令回显：中断里只存字符串，真正发送交给主循环（中断里不能阻塞发 UART）*/
static char             s_echo[20];
static volatile uint8_t s_echo_len;

static void comm_echo(const char *cmd, int32_t val)
{
    int n = sprintf(s_echo, "#%s=%ld\r\n", cmd, (long)val);

    if (n > 0) { s_echo_len = (uint8_t)n; }
}

uint8_t Comm_GetEcho(char *buf)
{
    uint8_t len = s_echo_len;

    if (len == 0u) { return 0u; }

    memcpy(buf, s_echo, len);
    s_echo_len = 0u;
    return len;
}

/* 解析一行：命令名 1~2 个字母（自动转大写）+ 可选数值 */
static void comm_ascii_line(const char *s, uint8_t n)
{
    uint8_t i     = 0u;
    char    nm[3] = {0, 0, 0};
    uint8_t nl    = 0u;
    int32_t val   = 0;
    int32_t sval[3] = {0, 0, 0};         /* 最多 3 个参数（A 命令：转角,距离,速度）*/
    uint8_t kcnt  = 0u;                 /* 实际解析到的参数个数 */
    uint8_t got   = 0u;

    while ((i < n) && (s[i] == 32)) { i++; }

    while ((i < n) && (nl < 2u))
    {
        char c = s[i];

        if ((c >= 97) && (c <= 122)) { c = (char)(c - 32); }
        if ((c < 65) || (c > 90)) { break; }

        nm[nl++] = c;
        i++;
    }
    if (nl == 0u) { return; }

    /* 最多解析 3 个整数，分隔符可用 = : 空格 , ; */
    {
        uint8_t k;

        for (k = 0u; k < 3u; k++)
        {
            uint8_t ng  = 0u;
            uint8_t dig = 0u;
            int32_t x   = 0;

            while ((i < n) && ((s[i] == 61) || (s[i] == 32) || (s[i] == 58) ||
                               (s[i] == 44) || (s[i] == 59))) { i++; }
            if (i >= n) { break; }

            if (s[i] == 45) { ng = 1u; i++; }

            while ((i < n) && (s[i] >= 48) && (s[i] <= 57) && (dig < 9u))
            {
                x = x * 10 + (int32_t)(s[i] - 48);
                dig++;
                i++;
            }
            if (dig == 0u) { break; }

            sval[kcnt] = (ng != 0u) ? -x : x;
            kcnt++;
        }
    }

    if (kcnt > 0u)
    {
        val = sval[0];
        got = 1u;
    }

    /* ---------- 单字母 ---------- */
    if (nl == 1u)
    {
        /* H：无参数 —— 车头回正到起始朝向（开机时正对场地中心的方向）*/
        if ((nm[0] == 'H') && (got == 0u))
        {
            Control_ReAim();
            comm_echo("H", 0);
            return;
        }

        if (got == 0u) { return; }

        if (nm[0] == 'X')
        {
            Control_SetKpX((float)val / 1000.0f);
            comm_echo("X", val);
        }
        else if (nm[0] == 'Y')
        {
            Control_SetKpY((float)val / 1000.0f);
            comm_echo("Y", val);
        }
        else if (nm[0] == 'D')
        {
            if (val < 0)   { val = 0; }
            if (val > 100) { val = 100; }
            Motor_TestDuty((uint8_t)val);
            comm_echo("D", val);
        }
        else if (nm[0] == 'A')
        {
            /* A<转角>,<距离cm>,<速度mm/s>：一步动作，先转后走 */
            Comm_QueueStep((int16_t)sval[0], (int16_t)sval[1], (int16_t)sval[2]);
            comm_echo("A", val);
        }
        else if (nm[0] == 'W')
        {
            /* W<振幅>,<频率x10>,<时长ms>：原地摆头，把物块摇散 */
            Control_StartWiggle((int16_t)sval[0], (int16_t)sval[1], (int16_t)sval[2]);
            comm_echo("W", val);
        }
        return;
    }

    /* ---------- 双字母 ---------- */


    if ((nm[0] == 'K') && (nm[1] == 'R'))
    {
        Motor_ResetKick();
        comm_echo("KR", 0);
        return;
    }

    if ((nm[0] == 'S') && (nm[1] == 'C'))
    {
        Control_StartScatter();      /* 6 步打散序列，排队执行 */
        comm_echo("SC", 0);
        return;
    }

    if ((nm[0] == 'A') && (nm[1] == 'X'))
    {
        s_stop_req = 1u;             /* 和二进制 08 同一条停车路径 */
        s_step_new = 0u;
        comm_echo("AX", 0);
        return;
    }

    if (got == 0u) { return; }

    if ((nm[0] == 'P') && (nm[1] == 'D'))
    {
        Control_SetPixDead((float)val);
        comm_echo("PD", val);
    }
    else if ((nm[0] == 'P') && (nm[1] == 'Y'))
    {
        Control_SetPixDeadY((float)val);
        comm_echo("PY", val);
    }
    else if ((nm[0] == 'T') && (nm[1] == 'K'))
    {
        Control_SetTrkKp((float)val / 1000.0f);
        comm_echo("TK", val);
    }
    else if ((nm[0] == 'T') && (nm[1] == 'D'))
    {
        Control_SetTrkKd((float)val / 1000.0f);
        comm_echo("TD", val);
    }
    else if ((nm[0] == 'T') && (nm[1] == 'W'))
    {
        Control_SetTrkMaxW((float)val / 10.0f);
        comm_echo("TW", val);
    }
    else if ((nm[0] == 'T') && (nm[1] == 'T'))
    {
        Control_SetTrkTol((float)val / 10.0f);
        comm_echo("TT", val);
    }
    else if ((nm[0] == 'D') && (nm[1] == 'V'))
    {
        Control_SetMoveDecel((float)val);
        comm_echo("DV", val);
    }
    else if ((nm[0] == 'V') && (nm[1] == 'A'))
    {
        Control_SetVRamp((float)val / 10.0f);
        comm_echo("VA", val);
    }
}

static void comm_ascii_feed(const uint8_t *buf, uint16_t len)
{
    uint16_t i;

    for (i = 0u; i < len; i++)
    {
        uint8_t ch = buf[i];

        if ((ch == 13u) || (ch == 10u))
        {
            if (s_acmd_len > 0u)
            {
                comm_ascii_line(s_acmd, s_acmd_len);
                s_acmd_len = 0u;
            }
            continue;
        }

        if ((ch < 32u) || (ch > 126u))
        {
            s_acmd_len = 0u;
            continue;
        }

        if (s_acmd_len < (uint8_t)(COMM_CMD_MAX - 1u))
        {
            s_acmd[s_acmd_len++] = (char)ch;
            s_acmd_ms = HAL_GetTick();
        }
    }
}

void Comm_Init(void)
{
    s_parse_len       = 0u;
    s_x_px            = 0;
    s_y_px            = 0;
    s_grab            = 1u;      /* 上电默认：夹爪关 */
    s_cam             = 30u;     /* 上电默认：相机下俯 30 度 */
    s_last_rx_ms      = HAL_GetTick();
    s_stop_req        = 0u;
    s_turn_angle_new  = 0u;
    s_move_cm_new     = 0u;
    s_rx_count        = 0u;

    /* 上电复位通报：先挂起，等 PC 发第一帧后再发 00,2 */
    s_sdone_pending   = 0u;
    s_start_val       = 2u;
    s_start_pending   = 1u;
    s_start_wait_pc   = 1u;

    /* 两路都开接收：命令可以从 USART2 或 USART3 任意一路进来 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_rx_buf,  sizeof(s_rx_buf));
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_buf3, sizeof(s_rx_buf3));
}

void COMM_RxCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART3)
    {
        comm_ascii_feed(s_rx_buf3, Size);   /* ASCII 增益命令 */
        comm_feed(s_rx_buf3, Size);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_buf3, sizeof(s_rx_buf3));
    }
    else
    {
        comm_feed(s_rx_buf, Size);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_rx_buf, sizeof(s_rx_buf));
    }
}

/* ============================================================
 * 接收看门狗 / 错误恢复
 *   STM32 HAL 在 DMA 接收模式下遇到任何串口错误（溢出 ORE / 帧错误 / 噪声）
 *   都会把接收彻底关掉；如果没人重新挂上，之后就永远收不到数据
 *   （表现为：跑一会儿后发命令没反应，只能按复位）。
 *   这里定期检查 RxState，一旦不是“正在接收”就重新挂上。
 * ============================================================ */
static void comm_rx_rearm(UART_HandleTypeDef *huart, uint8_t *buf, uint16_t len)
{
    if (huart->RxState == HAL_UART_STATE_BUSY_RX) { return; }   /* 正常接收中，不动它 */

    __HAL_UART_CLEAR_OREFLAG(huart);                            /* 清溢出标志 */
    (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, buf, len);
}

void Comm_RxWatchdog(void)
{
    comm_rx_rearm(&huart2, s_rx_buf,  (uint16_t)sizeof(s_rx_buf));
    comm_rx_rearm(&huart3, s_rx_buf3, (uint16_t)sizeof(s_rx_buf3));
}

void Comm_SendTask(void)
{
    /* ASCII 命令：50ms 没有新字符就当一条命令结束（不依赖终端发回车）*/
    if ((s_acmd_len > 0u) && ((HAL_GetTick() - s_acmd_ms) >= 50u))
    {
        uint8_t n = s_acmd_len;
        s_acmd_len = 0u;
        comm_ascii_line(s_acmd, n);
    }

    /* 定距直行完成回包：07, 0 */
    if (s_sdone_pending)
    {
        s_sdone_pending = 0u;
        comm_send_frame(FB_STRAIGHT_DONE, 0);
    }

    /* START：上电复位通报要等 PC 发过第一帧才发（避免开机时丢掉）*/
    if ((s_start_pending != 0u) && (s_start_wait_pc == 0u))
    {
        s_start_pending = 0u;
        comm_send_frame(FB_START, (int16_t)s_start_val);
    }
}

int16_t  Comm_GetXpx(void)        { return s_x_px; }
int16_t  Comm_GetYpx(void)        { return s_y_px; }
uint8_t  Comm_GetGrab(void)       { return s_grab; }
uint8_t  Comm_GetCamAngle(void)   { return s_cam; }
uint32_t Comm_GetLastRxMs(void)   { return s_last_rx_ms; }
uint32_t Comm_GetRxCount(void)    { return s_rx_count; }
uint8_t  Comm_GetLastCmd(void)    { return s_last_cmd; }

bool Comm_GetLog(uint8_t *cmd, int16_t *val)
{
    if (s_log_tail == s_log_head) { return false; }
    if (cmd) { *cmd = s_log_cmd[s_log_tail]; }
    if (val) { *val = s_log_val[s_log_tail]; }
    s_log_tail = (uint8_t)((s_log_tail + 1u) % COMM_LOG_SIZE);
    return true;
}

uint32_t Comm_GetLogDrop(void) { return s_log_drop; }

bool Comm_TakeTurnAngle(int16_t *deg)
{
    if (!s_turn_angle_new) { return false; }
    s_turn_angle_new = 0u;
    if (deg) { *deg = s_turn_angle; }
    return true;
}

bool Comm_TakeMoveCm(int16_t *cm)
{
    if (!s_move_cm_new) { return false; }
    s_move_cm_new = 0u;
    if (cm) { *cm = s_move_cm; }
    return true;
}

/* 08 停车请求：读后自动清除（由 Control_Update 在主控制节拍里消费，
 * 避免在串口中断里直接动状态机 / PWM）*/
void Comm_QueueStep(int16_t deg, int16_t cm, int16_t mmps)
{
    s_step_deg = deg;
    s_step_cm  = cm;
    s_step_spd = mmps;
    s_step_new = 1u;
}

bool Comm_TakeStep(int16_t *deg, int16_t *cm, int16_t *mmps)
{
    if (!s_step_new) { return false; }
    s_step_new = 0u;
    if (deg)  { *deg  = s_step_deg; }
    if (cm)   { *cm   = s_step_cm;  }
    if (mmps) { *mmps = s_step_spd; }
    return true;
}

bool Comm_TakeStop(void)
{
    if (!s_stop_req) { return false; }
    s_stop_req = 0u;
    return true;
}



void Comm_SendStart(uint8_t v)
{
    /* 只置标志，由 Comm_SendTask 在主循环里真正发送。
     * 主动调用时不等 PC 先开口（开机通报才需要等）。*/
    s_start_val     = v;
    s_start_pending = 1u;
    s_start_wait_pc = 0u;
    s_start_wait_pc = 0u;       /* 手动触发（按键）不等 PC */
}

void Comm_QueueStraightDone(void)
{
    s_sdone_pending = 1u;
}

void Comm_SendAngle(uint16_t deg)
{
    comm_send_frame(FB_ANGLE, (int16_t)deg);
}
