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

#define COMM_RX_BUF_SIZE    128     /* DMA 单次接收缓冲（115200 下约 11ms 余量）*/
#define COMM_PARSE_SIZE     192     /* 每路解析缓冲（可放 32 帧）*/
#define COMM_FRAME_LEN      6
#define COMM_ASC_RING       128     /* USART3 ASCII 原始字节环形缓冲 */
#define COMM_TX2_SIZE       192     /* USART2 发送环形缓冲（6 字节帧）*/
#define COMM_TX3_SIZE       384     /* USART3 发送环形缓冲（调试行最长约 130 字节）*/

static uint8_t  s_rx_buf[COMM_RX_BUF_SIZE];     /* USART2 接收缓冲 */
static uint8_t  s_rx_buf3[COMM_RX_BUF_SIZE];    /* USART3 接收缓冲 */

/* 两路各一份解析状态：以前共用一个 buf，两路同时来帧会互相踩 */
typedef struct
{
    uint8_t  buf[COMM_PARSE_SIZE];
    uint16_t len;
} ParseCtx;

static ParseCtx s_par2;
static ParseCtx s_par3;

/* ASCII 原始字节：中断只往环形缓冲塞，解析/执行放主循环（中断里不做 sprintf）*/
static uint8_t  s_asc_ring[COMM_ASC_RING];
static volatile uint16_t s_asc_head;
static volatile uint16_t s_asc_tail;

/* 发送环形缓冲 + DMA：不再阻塞主循环，也不怕上位机慢 */
typedef struct
{
    UART_HandleTypeDef *hu;
    uint8_t  *buf;
    uint16_t  size;
    volatile uint16_t head;      /* 写指针（生产者）*/
    volatile uint16_t tail;      /* 已交给 DMA 的末尾（消费者）*/
    volatile uint16_t inflight;  /* 正在 DMA 的字节数 */
    volatile uint8_t  busy;      /* 1 = DMA 正在发送 */
    volatile uint8_t  resync;    /* 1 = 出错，需要复位指针 */
    volatile uint32_t drop;      /* 缓冲满被丢弃的字节数 */
} TxRing;

static uint8_t s_tx2_buf[COMM_TX2_SIZE];
static uint8_t s_tx3_buf[COMM_TX3_SIZE];
static TxRing  s_tx2 = { &huart2, s_tx2_buf, COMM_TX2_SIZE, 0u, 0u, 0u, 0u, 0u, 0u };
static TxRing  s_tx3 = { &huart3, s_tx3_buf, COMM_TX3_SIZE, 0u, 0u, 0u, 0u, 0u, 0u };

/* 串口错误计数 / ASCII 丢弃计数（调试行打印，确认线路质量）*/
static volatile uint32_t s_uart_err;
static volatile uint32_t s_asc_drop;

/* ---------- 下行状态 ---------- */
static volatile int16_t  s_x_px;
static volatile int16_t  s_y_px;
static volatile uint8_t  s_grab;
static volatile uint32_t s_grab_seq;      /* 每收到一次 03 就 +1：让手动的 G<deg> 交还控制权 */
static volatile int16_t  s_cam;     /* 相机俯角 -20 ~ 80 度（负 = 抬头）*/
static volatile uint32_t s_last_rx_ms;

/* ---------- 一次性事件 ---------- */
static volatile uint8_t  s_stop_req;         /* 收到 08 停车请求 */
static volatile uint8_t  s_turn_angle_new;
static volatile int16_t  s_turn_angle;
static volatile uint8_t  s_move_cm_new;
static volatile int16_t  s_move_cm;
static volatile int16_t  s_step_cm;     /* A 命令：转完之后还要走的厘米数 */
static volatile uint16_t s_report_ms = 500u;   /* 调试行周期（RP 命令可改，50~2000ms）*/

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
static volatile uint8_t  s_log_en = 1u;   /* 1 = 把收到的命令打到调试口（LG0 关掉，省带宽）*/
static volatile uint8_t  s_sdone_pending;   /* 直行完成回包待发 */
static volatile uint8_t  s_start_pending;   /* START 待发 */
static volatile uint8_t  s_start_val;       /* START 的值：1=启动，2=复位 */
static volatile uint8_t  s_start_wait_pc;   /* 1 = 等 PC 发第一帧后再发 START */

/* 开机复位通报：上电后立刻连发几次（新约定 0x02,0 + 旧约定 0x00,2）
 * 不能等"PC 先开口"：独立比赛模式上位机在任务开始前是静默的，
 * 等它开口就会变成"按键启动 -> 上位机开始发帧 -> 我们立刻发复位"，把刚起来的任务打掉。 */
#define COMM_RESET_BURST   5u
#define COMM_RESET_GAP     300u
static uint8_t   s_reset_left;     /* 还剩几帧 */
static uint32_t  s_reset_ms;

/* ============================================================
 * 发送：环形缓冲 + DMA
 *   任何上下文（含中断）都只往 ring 里拷字节，真正的发送由 DMA 后台完成，
 *   所以主循环不会因为“等串口发完”而卡住；上位机慢或掉线也不会丢帧。
 *   缓冲满时丢弃并计数（调试行 td= 可看）。
 * ============================================================ */
static void tx_put(TxRing *t, const uint8_t *d, uint16_t n)
{
    uint16_t head = t->head;
    uint16_t tail = t->tail;
    uint16_t free_cnt;
    uint16_t first;

    /* 环形缓冲固定留一个空位区分“空/满”*/
    free_cnt = (head >= tail) ? (uint16_t)(t->size - 1u - (uint16_t)(head - tail))
                              : (uint16_t)(tail - head - 1u);

    if (n > free_cnt)
    {
        t->drop += n;              /* 放不下就整条丢弃：流里绝不出现半个帧 */
        return;
    }

    first = (uint16_t)(t->size - head);
    if (first > n) { first = n; }

    memcpy(&t->buf[head], d, first);
    if (n > first)
    {
        memcpy(t->buf, &d[first], (size_t)(n - first));
    }

    t->head = (uint16_t)((head + n) % t->size);
}

static void tx_kick(TxRing *t)
{
    uint16_t chunk;
    uint32_t pm;

    /* busy 的“判断 + 置位”必须在临界区里：否则主循环刚置位时，
       上一笔 DMA 的完成中断可能插进来，把 tail 多推一次 */
    pm = __get_PRIMASK();
    __disable_irq();
    if ((t->busy != 0u) || (t->tail == t->head) || (t->resync != 0u))
    {
        __set_PRIMASK(pm);
        return;
    }

    if (t->head > t->tail)
    {
        chunk = (uint16_t)(t->head - t->tail);
    }
    else
    {
        chunk = (uint16_t)(t->size - t->tail);
    }

    t->inflight = chunk;
    t->busy     = 1u;
    __set_PRIMASK(pm);

    if (HAL_UART_Transmit_DMA(t->hu, &t->buf[t->tail], chunk) != HAL_OK)
    {
        pm = __get_PRIMASK();
        __disable_irq();
        t->busy     = 0u;
        t->inflight = 0u;
        __set_PRIMASK(pm);
    }
}

static TxRing *tx_ring_of(UART_HandleTypeDef *hu)
{
    if (hu->Instance == USART2) { return &s_tx2; }
    if (hu->Instance == USART3) { return &s_tx3; }
    return 0;
}

/* DMA 发送完成（由 main.c 的 HAL_UART_TxCpltCallback 转发）*/
void Comm_TxComplete(UART_HandleTypeDef *hu)
{
    TxRing *t = tx_ring_of(hu);
    uint32_t pm;
    uint16_t done;

    if (t == 0) { return; }

    pm = __get_PRIMASK();
    __disable_irq();
    if (t->busy == 0u)
    {
        __set_PRIMASK(pm);
        return;                       /* 陈旧/重复的完成回调：直接忽略 */
    }
    done        = t->inflight;
    t->inflight = 0u;
    t->busy     = 0u;
    t->tail     = (uint16_t)((t->tail + done) % t->size);
    __set_PRIMASK(pm);

    tx_kick(t);
}

/* 串口出错：标记需要复位发送指针（真正复位在主循环做，不在中断里动 HAL）*/
void Comm_TxError(UART_HandleTypeDef *hu)
{
    TxRing *t = tx_ring_of(hu);

    s_uart_err++;

    /* 只有“发送中”出错才需要复位发送指针；
       接收侧的溢出/噪声错误不能把排队的发送数据丢掉 */
    if ((t != 0) && (hu->gState == HAL_UART_STATE_BUSY_TX))
    {
        t->resync = 1u;
    }
}

/* 主循环调用：处理 resync + 推动发送 */
void Comm_Flush(void)
{
    if (s_tx2.resync != 0u)
    {
        (void)HAL_UART_AbortTransmit(&huart2);
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();          /* 先清 busy，再清指针，防陈旧完成中断把 tail 推错 */
            s_tx2.busy = 0u;
            s_tx2.inflight = 0u;
            s_tx2.head = 0u;
            s_tx2.tail = 0u;
            s_tx2.resync = 0u;
            __set_PRIMASK(pm);
        }
    }
    if (s_tx3.resync != 0u)
    {
        (void)HAL_UART_AbortTransmit(&huart3);
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            s_tx3.busy = 0u;
            s_tx3.inflight = 0u;
            s_tx3.head = 0u;
            s_tx3.tail = 0u;
            s_tx3.resync = 0u;
            __set_PRIMASK(pm);
        }
    }

    tx_kick(&s_tx2);
    tx_kick(&s_tx3);
}

/* 调试口输出（非阻塞，直接排队）*/
void Comm_DebugPut(const char *s, uint16_t n)
{
    tx_put(&s_tx3, (const uint8_t *)s, n);
}

uint32_t Comm_GetUartErr(void) { return s_uart_err; }
uint32_t Comm_GetTxDrop(void)  { return s_tx2.drop + s_tx3.drop; }

/* ============================================================
 * 发送一个 6 字节帧（非阻塞：只入队）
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

    tx_put(&s_tx2, f, COMM_FRAME_LEN);   /* 上位机固定接 USART2（DMA 后台发送）*/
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
        /* dy 是像素误差：±1600（Y25 时正好到 40 单位上限 = 700mm/s），再外面只是挡野值 */
        if (val > 1600)       { val = 1600; }
        else if (val < -1600) { val = -1600; }
        s_y_px = val;
        break;

    case CMD_TURN:
        /* dx 是像素误差：±1600（Y25 的量程已放宽，转向也统一到 1600，够了）*/
        if (val > 1600)       { val = 1600; }
        else if (val < -1600) { val = -1600; }
        s_x_px = val;
        break;

    case CMD_GRAB:
        s_grab = (uint8_t)((val != 0) ? 1u : 0u);
        s_grab_seq++;
        break;

    case CMD_CAM_ANGLE:
        if (val < -20)      { s_cam = -20; }   /* 负 = 抬头；0 = 水平（已平移 10 度）；下俯最多 100 */
        else if (val > 100) { s_cam = 100; }
        else               { s_cam = (int16_t)val; }
        break;

    case CMD_TURN_ANGLE:
        if (val > 1080)       { val = 1080; }   /* 3 圈以内 */
        else if (val < -1080) { val = -1080; }
        s_turn_angle     = val;
        s_turn_angle_new = 1u;
        break;

    case CMD_STRAIGHT_DIS:
        if (val > 500)        { val = 500; }    /* 5 米以内 */
        else if (val < -500)  { val = -500; }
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
        s_stop_req       = 1u;
        break;

    default:
        break;
    }

    s_start_wait_pc = 0u;           /* PC 已经开口，欠它的 START 可以发了 */

    s_last_cmd   = cmd;

    /* 入队，供主循环打到调试口（LG0 可关闭，视觉帧率高时省带宽）*/
    if (s_log_en != 0u)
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
 *   每路串口各用一份 ParseCtx，互不干扰
 * ============================================================ */
static void comm_parse(ParseCtx *c)
{
    uint16_t i = 0;

    while ((c->len - i) >= COMM_FRAME_LEN)
    {
        uint8_t sum = 0;
        uint8_t k;
        int16_t val;

        if ((c->buf[i] != 0xAAu) || (c->buf[i + 1] != 0x55u))
        {
            i++;
            continue;
        }

        for (k = 0; k < 5u; k++)
        {
            sum = (uint8_t)(sum + c->buf[i + k]);
        }

        if (sum != c->buf[i + 5])
        {
            i++;                                     /* 校验错：只前移一字节，下一轮重新对齐 */
            continue;
        }

        val = (int16_t)(((uint16_t)c->buf[i + 4] << 8) | (uint16_t)c->buf[i + 3]);

        if (c->buf[i + 2] <= CMD_STOP)              /* 只接受已定义的命令字，其余当噪声丢弃 */
        {
            comm_dispatch(c->buf[i + 2], val);
        }

        i = (uint16_t)(i + COMM_FRAME_LEN);
    }

    if (i > 0u)
    {
        uint16_t remain = (uint16_t)(c->len - i);

        if (remain > 0u)
        {
            memmove(c->buf, &c->buf[i], remain);
        }
        c->len = remain;
    }
}

/* ============================================================
 * 把收到的字节喂进解析缓冲
 * ============================================================ */
static void comm_feed(ParseCtx *c, const uint8_t *data, uint16_t len)
{
    if (len > COMM_PARSE_SIZE)
    {
        data = &data[len - COMM_PARSE_SIZE];
        len  = COMM_PARSE_SIZE;
        c->len = 0u;
    }

    if ((uint16_t)(c->len + len) > COMM_PARSE_SIZE)
    {
        c->len = 0u;                                 /* 溢出则丢弃旧数据 */
    }

    memcpy(&c->buf[c->len], data, len);
    c->len = (uint16_t)(c->len + len);

    comm_parse(c);
}

/* ============================================================
 * 对外接口
 * ============================================================ */
/* ============================================================
 * USART3 上的 ASCII 命令（运行时调参，115200；不用回车，50ms 无新字符即结束）
 *
 *   视觉追踪参数：
 *     X<n>     转向灵敏度 kx ×1000        默认 4（40px = 1°）
 *     Y<n>     前进增益   ky ×1000        默认 25
 *     PD<n>    左右已对准死区（像素）      默认 20
 *     PY<n>    前后已对准死区（像素）      默认 20
 *     TK<n>    追踪转向 KP ×1000           默认 400
 *     TD<n>    追踪转向 KD ×1000           默认 40
 *     TW<n>    转向速度上限 ×10            默认 30
 *     TT<n>    停转容差（度）×10           默认 15
 *     UK<n>    定角转向 KP ×1000          默认 900
 *     UD<n>    定角转向 KD ×1000          默认 70
 *     UW<n>    定角最大转向量 ×10         默认 140
 *     UT<n>    定角到位容差（度）×10      默认 30
 *     MH<n>    直行航向保持 KP ×1000      默认 800
 *     MD<n>    直行航向保持 KD ×1000      默认 50
 *     MW<n>    航向修正上限 ×10           默认 80
 *
 *   电机 / 调试：
 *     A<deg>,<cm>  一步动作：先转 deg 度（正=顺时针），转完再直行 cm 厘米
 *     RP<n>    调试行周期 ms（50~2000）    默认 500
 *     D<n>     原始占空比测试 0~100（上位机停发时才生效，D0 退出）
 *     DL<n>    只驱动左轮占空比 0~100（排查单轮不转）
 *     DR<n>    只驱动右轮占空比 0~100
 *     G<n>     夹爪舵机角度 0~180（找机械限位；上位机发 03 后交还）
 *     C<n>     相机俯角 -20~100（0=水平，负=抬头；上位机发 04 后交还）
 *     KR       把学到的起转值重置回按当前电压算的猜测值
 *     DV<n>    直行末段减速度 mm/s^2       默认 2000
 *     VA<n>    起步斜坡 ×10（单位/拍）      默认 8
 *     AX       立即停车（等价于二进制 08）
 *     LG<n>    1=把收到的命令打到调试口（默认），0=关掉（视觉帧率高时省带宽）
 *
 *   例：PD25   TK500   TW20   pd=25   都可以（大小写不敏感）
 *   每条成功的命令都会回显一行  #TK=400
 * ============================================================ */
#define COMM_CMD_MAX   16u     /* 一条 ASCII 命令最长字符数（PD100 / TK10000 等最多 7 个）*/
static char    s_acmd[COMM_CMD_MAX];
static volatile uint8_t s_acmd_len;
static volatile uint32_t s_acmd_ms;      /* 最后一个字符到达时刻 */

/* 命令回显：中断里只存字符串，真正发送交给主循环（中断里不能阻塞发 UART）*/
static void comm_echo(const char *cmd, int32_t val)
{
    char tmp[24];
    int  n = sprintf(tmp, "#%s=%ld\r\n", cmd, (long)val);

    if (n > 0)
    {
        tx_put(&s_tx3, (const uint8_t *)tmp, (uint16_t)n);   /* 直接排队，DMA 发出去 */
    }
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
        else if (nm[0] == 'G')
        {
            /* G<deg>：夹爪舵机直接打到 0~180 度（找机械限位用）*/
            if (val < 0)   { val = 0; }
            if (val > 180) { val = 180; }
            Control_SetGrabAngle((uint8_t)val);
            comm_echo("G", val);
        }
        else if (nm[0] == 'C')
        {
            /* C<deg>：相机俯角 -20~100 度（0 = 水平，负 = 抬头；上位机发 04 后交还）*/
            if (val < -20) { val = -20; }
            if (val > 100) { val = 100; }
            s_cam = (int16_t)val;
            comm_echo("C", val);
        }
        else if (nm[0] == 'A')
        {
            /* A<deg>,<cm>：一步动作 —— 先转 deg 度，转完自动直行 cm 厘米（cm=0 就只转）
               例：A90,0 = 右转90；A0,50 = 直行50cm；A-90,30 = 左转90再前进30cm */
            int16_t deg = (int16_t)sval[0];
            int16_t cm  = (kcnt >= 2u) ? (int16_t)sval[1] : (int16_t)0;

            s_turn_angle     = deg;
            s_turn_angle_new = (uint8_t)((deg != 0) ? 1u : 0u);
            s_step_cm        = cm;

            if (deg == 0)                 /* 不用转，直接走 */
            {
                s_move_cm     = cm;
                s_move_cm_new = 1u;
                s_step_cm     = 0;
            }

            comm_echo("A", deg);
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

    if ((nm[0] == 'A') && (nm[1] == 'X'))
    {
        s_turn_angle_new = 0u;       /* 和 08 一样：丢弃还没执行的一次性命令 */
        s_move_cm_new    = 0u;
        s_stop_req = 1u;             /* 和二进制 08 同一条停车路径 */
        comm_echo("AX", 0);
        return;
    }

    if (got == 0u) { return; }

    if ((nm[0] == 'L') && (nm[1] == 'G'))
    {
        s_log_en = (val != 0) ? 1u : 0u;
        if (s_log_en == 0u)
        {
            s_log_head = 0u;                 /* 关掉时清空积压 */
            s_log_tail = 0u;
        }
        comm_echo("LG", (int32_t)s_log_en);
    }
    else if ((nm[0] == 'P') && (nm[1] == 'D'))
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
    else if ((nm[0] == 'R') && (nm[1] == 'P'))
    {
        /* RP<n>：调试行周期 ms，50~2000 */
        if (val < 50)   { val = 50; }
        if (val > 2000) { val = 2000; }
        s_report_ms = (uint16_t)val;
        comm_echo("RP", val);
    }
    else if ((nm[0] == 'M') && (nm[1] == 'H'))
    {
        Control_SetHoldKp((float)val / 1000.0f);
        comm_echo("MH", val);
    }
    else if ((nm[0] == 'M') && (nm[1] == 'D'))
    {
        Control_SetHoldKd((float)val / 1000.0f);
        comm_echo("MD", val);
    }
    else if ((nm[0] == 'M') && (nm[1] == 'W'))
    {
        Control_SetHoldMaxW((float)val / 10.0f);
        comm_echo("MW", val);
    }
    else if ((nm[0] == 'U') && (nm[1] == 'K'))
    {
        Control_SetTurnKp((float)val / 1000.0f);
        comm_echo("UK", val);
    }
    else if ((nm[0] == 'U') && (nm[1] == 'D'))
    {
        Control_SetTurnKd((float)val / 1000.0f);
        comm_echo("UD", val);
    }
    else if ((nm[0] == 'U') && (nm[1] == 'W'))
    {
        Control_SetTurnMaxW((float)val / 10.0f);
        comm_echo("UW", val);
    }
    else if ((nm[0] == 'U') && (nm[1] == 'T'))
    {
        Control_SetTurnTol((float)val / 10.0f);
        comm_echo("UT", val);
    }
    else if ((nm[0] == 'D') && (nm[1] == 'L'))
    {
        /* DL<n>：只驱动左轮 n% 占空比（排查单轮不转）*/
        if (val < 0)   { val = 0; }
        if (val > 100) { val = 100; }
        Motor_TestWheel(0u, (uint8_t)val);
        comm_echo("DL", val);
    }
    else if ((nm[0] == 'D') && (nm[1] == 'R'))
    {
        /* DR<n>：只驱动右轮 n% 占空比 */
        if (val < 0)   { val = 0; }
        if (val > 100) { val = 100; }
        Motor_TestWheel(1u, (uint8_t)val);
        comm_echo("DR", val);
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

/* 中断里调用：只把原始字节塞进环形缓冲（不做格式化、不执行命令）*/
static void comm_ascii_push(const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    uint16_t h = s_asc_head;

    for (i = 0u; i < len; i++)
    {
        uint16_t nxt = (uint16_t)((h + 1u) % COMM_ASC_RING);

        if (nxt == s_asc_tail)
        {
            s_asc_drop++;
            break;
        }
        s_asc_ring[h] = buf[i];
        h = nxt;
    }

    s_asc_head = h;
}

/* 主循环调用：把环形缓冲里的字节拼成命令行（回车/换行 或 50ms 空闲即结束）*/
static void comm_ascii_drain(void)
{
    while (s_asc_tail != s_asc_head)
    {
        uint8_t ch = s_asc_ring[s_asc_tail];

        s_asc_tail = (uint16_t)((s_asc_tail + 1u) % COMM_ASC_RING);

        if ((ch == 13u) || (ch == 10u))
        {
            if (s_acmd_len > 0u)
            {
                char    tmp[COMM_CMD_MAX];
                uint8_t n = s_acmd_len;

                memcpy(tmp, s_acmd, n);
                s_acmd_len = 0u;
                comm_ascii_line(tmp, n);
            }
            continue;
        }

        if ((ch < 32u) || (ch > 126u))
        {
            s_acmd_len = 0u;                 /* 非可打印字符：丢弃半截命令 */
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
    s_par2.len        = 0u;
    s_par3.len        = 0u;
    s_asc_head        = 0u;
    s_asc_tail        = 0u;
    s_acmd_len        = 0u;
    s_x_px            = 0;
    s_y_px            = 0;
    s_grab            = 1u;      /* 上电默认：夹爪关 */
    s_cam             = 30u;     /* 上电默认：相机下俯 30 度 */
    s_last_rx_ms      = HAL_GetTick();
    s_stop_req        = 0u;
    s_turn_angle_new  = 0u;
    s_move_cm_new     = 0u;
    s_rx_count        = 0u;

    /* 上电复位通报：立刻连发 0x02,0（旧版上位机认 0x00,2）*/
    s_sdone_pending   = 0u;
    s_start_pending   = 0u;
    s_start_wait_pc   = 0u;
    Comm_SendReset();

    /* 两路都开接收：命令可以从 USART2 或 USART3 任意一路进来 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_rx_buf,  sizeof(s_rx_buf));
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_buf3, sizeof(s_rx_buf3));
}

void COMM_RxCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART3)
    {
        comm_ascii_push(s_rx_buf3, Size);   /* 只存字节，解析在主循环 */
        comm_feed(&s_par3, s_rx_buf3, Size);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_buf3, sizeof(s_rx_buf3));
    }
    else
    {
        comm_feed(&s_par2, s_rx_buf, Size);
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

    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, buf, len) != HAL_OK)
    {
        /* DMA stream 可能还没释放：先 abort 再重挂一次 */
        (void)HAL_UART_AbortReceive(huart);
        (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, buf, len);
    }
}

void Comm_RxWatchdog(void)
{
    comm_rx_rearm(&huart2, s_rx_buf,  (uint16_t)sizeof(s_rx_buf));
    comm_rx_rearm(&huart3, s_rx_buf3, (uint16_t)sizeof(s_rx_buf3));
}

void Comm_SendTask(void)
{
    /* 1) 把 ASCII 环形缓冲里的字节拼成命令行（回车/换行 或 50ms 空闲即结束）*/
    comm_ascii_drain();
    if ((s_acmd_len > 0u) && ((HAL_GetTick() - s_acmd_ms) >= 50u))
    {
        char    tmp[COMM_CMD_MAX];
        uint8_t n = s_acmd_len;

        memcpy(tmp, s_acmd, n);
        s_acmd_len = 0u;
        comm_ascii_line(tmp, n);
    }

    /* 2a) 开机复位通报：0x02,0（新约定，让上位机复位任务）+ 0x00,2（兼容旧版），发几次防丢。
       放在 START 之前：万一同一拍两者都待发，上位机是先清场再启动，而不是反过来。*/
    if ((s_reset_left > 0u) && ((HAL_GetTick() - s_reset_ms) >= COMM_RESET_GAP))
    {
        s_reset_ms = HAL_GetTick();
        s_reset_left--;
        comm_send_frame(FB_RESET, 0);
        comm_send_frame(FB_START, 2);
    }

    /* 2b) 待发的上行帧（标志由 TIM2 中断置位，读-清必须在临界区里）*/
    {
        uint32_t pm    = __get_PRIMASK();
        uint8_t  do_sd = 0u;
        uint8_t  do_st = 0u;
        uint8_t  sv    = 0u;

        __disable_irq();
        if (s_sdone_pending != 0u)
        {
            s_sdone_pending = 0u;
            do_sd = 1u;
        }
        if ((s_start_pending != 0u) && (s_start_wait_pc == 0u))
        {
            s_start_pending = 0u;
            sv    = s_start_val;
            do_st = 1u;
        }
        __set_PRIMASK(pm);

        if (do_sd != 0u) { comm_send_frame(FB_STRAIGHT_DONE, 0); }
        if (do_st != 0u) { comm_send_frame(FB_START, (int16_t)sv); }
    }


    /* 3) 推动 DMA 发送（不在任何地方阻塞等发完）*/
    Comm_Flush();
}
/* 失联保护时丢掉旧的视觉误差：不然通信刚恢复的那一拍会拿旧值驱动一次 */
void Comm_ResetVision(void)
{
    s_x_px = 0;
    s_y_px = 0;
}

int16_t  Comm_GetXpx(void)        { return s_x_px; }
int16_t  Comm_GetYpx(void)        { return s_y_px; }
uint8_t  Comm_GetGrab(void)       { return s_grab; }
uint32_t Comm_GetGrabSeq(void)    { return s_grab_seq; }
int16_t  Comm_GetCamAngle(void)   { return s_cam; }
uint16_t Comm_GetReportMs(void)   { return s_report_ms; }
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
    uint32_t pm = __get_PRIMASK();
    bool ok;

    __disable_irq();                       /* 与 USART 中断互斥，避免刚置位就被清掉 */
    ok = (s_turn_angle_new != 0u);
    if (ok)
    {
        s_turn_angle_new = 0u;
        if (deg) { *deg = s_turn_angle; }
    }
    __set_PRIMASK(pm);

    return ok;
}

bool Comm_TakeMoveCm(int16_t *cm)
{
    uint32_t pm = __get_PRIMASK();
    bool ok;

    __disable_irq();
    ok = (s_move_cm_new != 0u);
    if (ok)
    {
        s_move_cm_new = 0u;
        if (cm) { *cm = s_move_cm; }
    }
    __set_PRIMASK(pm);

    return ok;
}

/* 08 停车请求：读后自动清除（由 Control_Update 在主控制节拍里消费，
 * 避免在串口中断里直接动状态机 / PWM）*/
bool Comm_TakeStop(void)
{
    uint32_t pm = __get_PRIMASK();
    bool ok;

    __disable_irq();
    ok = (s_stop_req != 0u);
    if (ok) { s_stop_req = 0u; }
    __set_PRIMASK(pm);

    return ok;
}



void Comm_SendStart(uint8_t v)
{
    /* 只置标志，由 Comm_SendTask 在主循环里真正发送 */
    s_start_val     = v;
    s_start_pending = 1u;
    s_start_wait_pc = 0u;

    /* 用户已经按开始：把还没发完的开机复位通报撤销，
       否则上位机会先收到开始、紧接着又收到复位（车不动）。
       但至少要发出去过 1 帧，否则上位机还保留上一轮状态。*/
    if (s_reset_left < (uint8_t)COMM_RESET_BURST)
    {
        s_reset_left = 0u;
    }
}

void Comm_SendReset(void)
{
    /* 只置计数，由 Comm_SendTask 在主循环里发；第一帧立即发出 */
    s_reset_left = (uint8_t)COMM_RESET_BURST;
    s_reset_ms   = HAL_GetTick() - COMM_RESET_GAP;
}

void Comm_QueueMoveCm(int16_t cm)
{
    s_move_cm     = cm;
    s_move_cm_new = 1u;
}

int16_t Comm_TakeStepCm(void)
{
    int16_t v = s_step_cm;

    s_step_cm = 0;
    return v;
}

void Comm_QueueStraightDone(void)
{
    s_sdone_pending = 1u;
}

void Comm_SendAngle(uint16_t deg)
{
    comm_send_frame(FB_ANGLE, (int16_t)deg);
}
