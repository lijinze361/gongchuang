/**
  ******************************************************************************
  * @file    control.c
  * @brief   底盘控制：视觉追踪 / 定角转向 / 盲走距离
  *
  *  Control_Update() 必须在 TIM2 的 20ms 中断里调用。
  ******************************************************************************
  */
#include "control.h"
#include "comm.h"
#include "encoder.h"
#include "motor.h"
#include "gyro.h"
#include "tim.h"
#include "main.h"
#include <math.h>

/* 控制状态 */
typedef enum
{
    CTRL_IDLE = 0,
    CTRL_TRACK,
    CTRL_TURN,
    CTRL_MOVE,
    CTRL_WIGGLE
} CtrlState;

static CtrlState s_state;

/* 调试观察结构体（供 Live Watch 读取）*/
volatile DBG_Type    g_dbg;
static volatile float s_v_out;      /* 上一次实际输出的前进分量 */
static float s_v_ramp;              /* 斜坡后的前进量，避免 0 -> 满速的阶跃 */
static uint8_t s_stop_ramp;         /* 1 = 正在斜坡停车（08），减到 0 才断输出 */
static volatile float s_w_out;      /* 上一次实际输出的转向分量 */

/* 定角转向 */
static float   s_turn_target;       /* 本命令要转的总角度（正 = 右转），不再折算成最短路径 */
static float   s_turn_acc;          /* 已经实际转过的角度（物理右转为正）*/
static float   s_turn_last_yaw;     /* 上一拍的航向，用来逐拍累计转角 */
static uint8_t s_turn_active;
static uint8_t s_brake_cnt;         /* 到位后剩余刹车拍数 */

/* 盲走距离 */
static int32_t s_move_start;
static int32_t s_move_target;
static uint8_t s_move_active;

/* 一次性动作的安全计时（TURN / MOVE 兜底）*/
static uint32_t s_oneshot_ms;      /* 进入 TURN / MOVE 的时刻 */
static uint32_t s_oneshot_limit_ms;/* 本次动作的时间上限（大角度转向按命令加长）*/
static int32_t  s_move_last_enc;   /* MOVE 堵转检测用 */

/* 串口 A 命令：一步动作（先转，再走）*/
static uint8_t s_step_move_next;              /* 1 = 转向完成后接着走 */
static int32_t s_step_target;                 /* 待走的编码器计数 */
static float   s_move_speed = (float)CTRL_MOVE_SPEED;   /* MOVE 用的逻辑速度（A 命令可改）*/
static float   s_move_decel = CTRL_MOVE_DECEL_MMPS2;   /* 直行末段减速（DV 命令可改）*/
static float   s_v_ramp_step = CTRL_V_RAMP_STEP;      /* 起步斜坡（VA 命令可改）*/

/* 摆头（W 命令）：原地正弦左右摇 */
static volatile uint8_t  s_wig_req;    /* 串口请求开始摆头 */
static volatile int16_t  s_wig_amp10;  /* 振幅 x10（度）*/
static volatile int16_t  s_wig_hz10;   /* 频率 x10（Hz）*/
static volatile int16_t  s_wig_dur_ms; /* 时长 ms */
static float    s_wig_amp;             /* 实际振幅（度）*/
static float    s_wig_hz;              /* 实际频率（Hz）*/
static uint32_t s_wig_dur;             /* 实际时长 ms */
static uint32_t s_wig_ms;              /* 起始时刻 */
static float    s_wig_base;            /* 摆头中心航向 */

/* 打散程序 */
static volatile uint8_t s_scat_req;    /* 串口请求开始打散 */
static volatile uint8_t s_reaim_req;   /* 串口请求车头回正到起始航向 */

/* 里程计（死推算）：以开机位置为原点、开机朝向为 +Y 轴
 *   x = 右为正（mm），y = 前为正（mm）
 *   psi = 物理航向（右转为正，度）= yaw / CTRL_YAW_DIR */
static float   s_odo_x;
static float   s_odo_y;
static float   s_odo_psi;
static uint8_t s_odo_init;
static uint8_t s_scat_active;          /* 1 = 打散程序正在跑 */
static uint8_t s_scat_idx;             /* 当前第几步 */
static uint32_t s_move_last_ms;

/* 舵机：只在值变化时写 CCR */
static uint8_t  s_cam_last;
static uint8_t  s_grab_last;
static uint32_t s_grab_ms;        /* 开始关夹爪的时刻 */
static uint8_t  s_grab_relaxed;   /* 1 = 已停信号（舵机自由）*/

/* 视觉追踪增益（运行时可改）*/
static float s_kp_x = CTRL_KP_X;
static float s_kp_y = CTRL_KP_Y;

/* 上电后是否已经把当前朝向记为 0 度 */
static uint8_t s_yaw_zeroed;

/* 视觉 -> 陀螺仪闭环转向（运行时可串口调整）*/
static float    s_trk_yaw_tgt;      /* 目标航向角（每次收到视觉帧时更新）*/      /* 目标航向角（每次收到视觉帧时更新）*/
static uint32_t s_trk_rx_cnt;       /* 上一帧的接收计数，用来判断有没有新的视觉帧 */
static uint8_t  s_trk_tgt_ok;       /* 1 = 已经拿到过视觉帧 */
static CtrlState s_prev_state;      /* 上一拍的状态，用来检测"刚进入 TRACK" */

/* 可运行时调整的参数（默认值来自 control.h，串口 ASCII 修改）*/
static float s_pix_dead  = CTRL_PIX_DEAD;      /* PD：已对准死区 px */
static float s_pix_dead_y = CTRL_PIX_DEAD_Y;   /* PY：前后死区 px */
static float s_trk_kp    = CTRL_TRK_KP;        /* TK：角度误差 -> 转向量 */
static float s_trk_kd    = CTRL_TRK_KD;        /* TD：角速度阻尼 */
static float s_trk_maxw  = CTRL_TRK_MAX_W;     /* TW：转向速度上限 */
static float s_trk_tol   = CTRL_TRK_TOL_DEG;   /* TT：停转容差（度）*/

/* 速度环积分项（左右各一个）*/
static float s_spd_i_l;
static float s_spd_i_r;
static float s_tgt_l;               /* 上一拍的目标，用来检测方向翻转 */
static float s_tgt_r;

/* ============================================================
 * 工具函数
 * ============================================================ */
static int16_t clamp_i16(float v, int16_t lo, int16_t hi)
{
    if (v > (float)hi) { return hi; }
    if (v < (float)lo) { return lo; }
    return (int16_t)v;
}

/* 角度归一化到 -180 ~ +180
 * 用 fmodf 而不是 while 减法：输入一旦是大数（比如串口把 kx 设成天文数字），
 * while 版会循环几百万次，float 精度不够时甚至减不动 -> 死循环卡死控制中断。*/
static float wrap180(float a)
{
    if (!((a > -1.0e9f) && (a < 1.0e9f))) { return 0.0f; }   /* NaN / inf 兜底 */

    a = fmodf(a, 360.0f);                                   /* -> (-360, 360) */

    if (a >   180.0f) { a -= 360.0f; }
    if (a <  -180.0f) { a += 360.0f; }
    return a;
}

/* 左右轮平均累计计数 */
static int32_t enc_avg(void)
{
    return (Encoder_GetTotalL() + Encoder_GetTotalR()) / 2;
}

/* ============================================================
 * 舵机更新（只在变化时写，避免每 20ms 重复写）
 * ============================================================ */
static void servo_update(void)
{
    uint8_t cam  = Comm_GetCamAngle();
    uint8_t grab = Comm_GetGrab();

    if (cam != s_cam_last)
    {
        s_cam_last = cam;

        uint32_t ccr = (uint32_t)SERVO_CAM_CCR_0DEG
                     + ((uint32_t)cam * ((uint32_t)SERVO_CAM_CCR_80DEG - (uint32_t)SERVO_CAM_CCR_0DEG)) / 80u;
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, ccr);
        g_dbg.cam_ccr = (uint16_t)ccr;
    }

    if (grab != s_grab_last)
    {
        uint32_t gccr;

        s_grab_last    = grab;
        s_grab_relaxed = 0u;

        if (grab != 0u)
        {
            s_grab_ms = HAL_GetTick();          /* 关：先全力夹 */
            gccr      = (uint32_t)SERVO_GRAB_CLOSE_CCR;
        }
        else
        {
            gccr = (uint32_t)SERVO_GRAB_OPEN_CCR;
        }

        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, gccr);
        g_dbg.grab_ccr = (uint16_t)gccr;
    }

    /* 关满 GRIP_CLOSE_HOLD_MS 后停信号：舵机松，零扭矩零发热，避免堵转 */
    if ((s_grab_last != 0u) && (s_grab_relaxed == 0u) &&
        ((HAL_GetTick() - s_grab_ms) >= GRIP_CLOSE_HOLD_MS))
    {
        s_grab_relaxed = 1u;
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, 0u);
        g_dbg.grab_ccr = 0u;
    }
}

/* ============================================================
 * 刷新调试结构体（供 Live Watch 观察）
 * ============================================================ */
static void dbg_update(void)
{
    g_dbg.x_px    = Comm_GetXpx();
    g_dbg.y_px    = Comm_GetYpx();
    g_dbg.grab    = Comm_GetGrab();
    g_dbg.cam     = Comm_GetCamAngle();

    g_dbg.v       = s_v_out;
    g_dbg.w       = s_w_out;
    g_dbg.state   = (uint8_t)s_state;

    g_dbg.spd_l   = Encoder_GetSpeedL();
    g_dbg.spd_r   = Encoder_GetSpeedR();
    g_dbg.total_l = Encoder_GetTotalL();
    g_dbg.total_r = Encoder_GetTotalR();
    g_dbg.yaw     = GYRO_GetYaw();

    g_dbg.rx_cnt  = Comm_GetRxCount();
}

/* ============================================================
 * 对外接口
 * ============================================================ */
void Control_Init(void)
{
    s_state        = CTRL_IDLE;
    s_turn_active  = 0u;
    s_move_active  = 0u;
    s_cam_last     = 0xFFu;
    s_grab_last    = 0xFFu;
    s_grab_relaxed = 0u;
    s_grab_ms      = 0u;

    /* 上电不在这里写 CCR：保持 0xFF，让第 1 次 servo_update 按上位机默认值写
       （默认：夹爪关、相机下俯 30 度，见 Comm_Init）*/
    g_dbg.cam_ccr  = 0u;
    g_dbg.grab_ccr = 0u;
}

/* kx / ky 必须限幅：串口能发任意数字，不钳住会让目标角变成天文数字 */
void Control_SetKpX(float kp)
{
    if (kp < 0.0f)  { kp = 0.0f; }
    if (kp > 0.10f) { kp = 0.10f; }
    s_kp_x = kp;
}

void Control_SetKpY(float kp)
{
    if (kp < 0.0f)  { kp = 0.0f; }
    if (kp > 0.20f) { kp = 0.20f; }
    s_kp_y = kp;
}

/* ---- 运行时可调参数（串口 ASCII 命令，见 comm.c） ---- */
void Control_SetPixDead(float v)
{
    if (v < 5.0f)   { v = 5.0f; }
    if (v > 300.0f) { v = 300.0f; }
    s_pix_dead = v;
}

void Control_SetPixDeadY(float v)
{
    if (v < 5.0f)   { v = 5.0f; }
    if (v > 300.0f) { v = 300.0f; }
    s_pix_dead_y = v;
}

void Control_SetTrkKp(float v)
{
    if (v < 0.0f) { v = 0.0f; }
    if (v > 5.0f) { v = 5.0f; }
    s_trk_kp = v;
}

void Control_SetTrkKd(float v)
{
    if (v < 0.0f) { v = 0.0f; }
    if (v > 2.0f) { v = 2.0f; }
    s_trk_kd = v;
}

void Control_SetTrkMaxW(float v)
{
    if (v < 0.5f)  { v = 0.5f; }
    if (v > 10.0f) { v = 10.0f; }
    s_trk_maxw = v;
}

void Control_SetTrkTol(float v)
{
    if (v < 0.2f)  { v = 0.2f; }
    if (v > 10.0f) { v = 10.0f; }
    s_trk_tol = v;
}

void Control_GetKp(float *kp_x, float *kp_y)
{
    if (kp_x) { *kp_x = s_kp_x; }
    if (kp_y) { *kp_y = s_kp_y; }
}

/* 开始摆头：只置标志，真正切换状态在 20ms 控制节拍里做 */
void Control_StartWiggle(int16_t amp_x10, int16_t hz_x10, int16_t dur_ms)
{
    s_wig_amp10  = amp_x10;
    s_wig_hz10   = hz_x10;
    s_wig_dur_ms = dur_ms;
    s_wig_req    = 1u;
}

void Control_Stop(void)
{
    Motor_Stop();
    s_state       = CTRL_IDLE;
    s_turn_active    = 0u;
    s_move_active    = 0u;
    s_step_move_next = 0u;
    s_wig_req        = 0u;
    s_stop_ramp      = 0u;      /* 防止斜坡停车残留把车又推一下 */
    s_scat_active    = 0u;
    s_scat_req       = 0u;
    s_reaim_req      = 0u;
    s_spd_i_l     = 0.0f;
    s_spd_i_r     = 0.0f;
    s_v_ramp      = 0.0f;
}

/* ============================================================
 * 速度环：单轮 PI
 *   target: 逻辑速度 -100~100
 *   meas  : 编码器实测 mm/s
 *   返回  : 修正后的逻辑速度 -100~100
 * ============================================================ */
static float speed_pi(float target, float meas, float *integ)
{
#if SPD_LOOP_EN
    float err;
    float out;

    if (fabsf(target) < SPD_MIN_UNIT)
    {
        *integ = 0.0f;                      /* 目标接近 0 时清积分 */
        return target;
    }

    err = target * SPD_MMPS_PER_UNIT - meas;

    /* 抗积分饱和：输出已经顶到限幅、且误差还在往同方向推时，停止积分 */
    out = target + SPD_KP * err + *integ;
    if (!(((out >= 100.0f) && (err > 0.0f)) || ((out <= -100.0f) && (err < 0.0f))))
    {
        *integ += err * SPD_KI;
        if (*integ >  SPD_I_MAX) { *integ =  SPD_I_MAX; }
        if (*integ < -SPD_I_MAX) { *integ = -SPD_I_MAX; }
    }

    out = target + SPD_KP * err + *integ;

    if (out >  100.0f) { out =  100.0f; }
    if (out < -100.0f) { out = -100.0f; }
    return out;
#else
    (void)meas;
    (void)integ;
    return target;
#endif
}

void Control_SetWheelSpeed(float left, float right)
{
    float l;
    float r;

    /* 目标方向翻转时清掉积分：否则积分要好几秒才能从一头爬到另一头，
       转向来回切时会长时间跟不上指令 */
    if ((left  * s_tgt_l) < 0.0f) { s_spd_i_l = 0.0f; }
    if ((right * s_tgt_r) < 0.0f) { s_spd_i_r = 0.0f; }
    s_tgt_l = left;
    s_tgt_r = right;

    /* 记录目标速度，供串口观察 */
    g_dbg.tgt_l = left  * SPD_TRIM_L * SPD_MMPS_PER_UNIT;
    g_dbg.tgt_r = right * SPD_TRIM_R * SPD_MMPS_PER_UNIT;

    l = speed_pi(left  * SPD_TRIM_L, Encoder_GetSpeedL(), &s_spd_i_l);
    r = speed_pi(right * SPD_TRIM_R, Encoder_GetSpeedR(), &s_spd_i_r);

    Motor_Set(clamp_i16(l, -100, 100), clamp_i16(r, -100, 100));
}

/* 前进分量斜坡：起步时目标每拍最多涨 CTRL_V_RAMP_STEP，避免从静止一步
   跳到满速把前轮卸载（后退时车头抬起）。减速和停车不拖，立即跟随目标。 */
static float ramp_v(float tgt)
{
    if ((tgt * s_v_ramp) < 0.0f)
    {
        s_v_ramp = 0.0f;                /* 换向：先回 0，下一拍再往反方向加速 */
        return s_v_ramp;
    }

    if (fabsf(tgt) > fabsf(s_v_ramp))
    {
        float d = tgt - s_v_ramp;

        if (d >  s_v_ramp_step) { d =  s_v_ramp_step; }
        if (d < -s_v_ramp_step) { d = -s_v_ramp_step; }
        s_v_ramp += d;
    }
    else
    {
        s_v_ramp = tgt;
    }
    return s_v_ramp;
}

/* 斜坡停车：把轮速目标按 CTRL_V_STOP_STEP 逐拍减到 0 */
static float ramp_down(float v)
{
    if (v >  CTRL_V_STOP_STEP) { return v - CTRL_V_STOP_STEP; }
    if (v < -CTRL_V_STOP_STEP) { return v + CTRL_V_STOP_STEP; }
    return 0.0f;
}


/* ============================================================
 * 一步动作：转 deg 度 -> 走 cm 厘米（速度 mmps）
 * 返回 1 = 已进入 TURN 或 MOVE；0 = 这一步啥也没做
 * ============================================================ */
static uint8_t step_start(int16_t sd, int16_t sc, int16_t ss)
{
    if (ss > 1)
    {
        if (ss < 60) { ss = 60; }          /* 低于物理下限按 60mm/s，否则会被截断成 0 */
        s_move_speed = (float)ss / SPD_MMPS_PER_UNIT;
        if (s_move_speed >  100.0f) { s_move_speed =  100.0f; }
        if (s_move_speed <   1.0f) { s_move_speed =   1.0f; }
    }
    else
    {
        s_move_speed = (float)CTRL_MOVE_SPEED;
    }

    s_step_target    = (int32_t)(((float)sc * CTRL_CM_TO_MM) / ENCODER_MM_PER_COUNT);
    s_step_move_next = (sc != 0) ? 1u : 0u;

    s_turn_active = 0u;
    s_move_active = 0u;

    if (sd != 0)
    {
        s_turn_target      = (float)sd;
        s_turn_acc         = 0.0f;
        s_turn_last_yaw    = GYRO_GetYaw();
        s_brake_cnt        = CTRL_TURN_BRAKE_TICKS;
        s_turn_active      = 1u;
        s_state            = CTRL_TURN;
        s_oneshot_ms       = HAL_GetTick();
        s_oneshot_limit_ms = CTRL_ONESHOT_TIMEOUT_MS +
                             (uint32_t)(fabsf(s_turn_target) * CTRL_TURN_MS_PER_DEG);
        return 1u;
    }

    if (s_step_move_next != 0u)
    {
        s_step_move_next   = 0u;               /* 用掉就清 */
        s_move_target      = s_step_target;
        s_move_start       = enc_avg();
        s_brake_cnt        = CTRL_TURN_BRAKE_TICKS;
        s_move_active      = 1u;
        s_state            = CTRL_MOVE;
        s_oneshot_ms       = HAL_GetTick();
        s_oneshot_limit_ms = CTRL_ONESHOT_TIMEOUT_MS;
        s_move_last_enc    = enc_avg();
        s_move_last_ms     = HAL_GetTick();
        return 1u;
    }

    return 0u;
}

/* ============================================================
 * 打散程序（盲动作序列，PA0 按键 / SC 命令触发）
 *   1. 右转 38°，再满速前进 2.5 米
 *   2. 右转 225°
 *   3. 前进 50cm
 *   4. 右转 270°
 *   5. 前进 50cm
 * 正角度 = 顺时针（右）；一趟全走完约 12 秒
 * ============================================================ */
typedef struct
{
    int16_t deg;     /* 转角（度）*/
    int16_t cm;      /* 距离（cm）*/
    int16_t mmps;    /* 速度（mm/s），<=1 用默认 */
} ScatStep;

static const ScatStep s_scat_seq[] =
{
    {  38, 250, 1200 },      /* 1. 右转 38° 后直接满速前进 2.5 米 */
    { 225,   0,    0 },      /* 2. 右转 225° */
    {   0,  50, 1200 },      /* 3. 前进 50cm */
    { 270,   0,    0 },      /* 4. 右转 270° */
    {   0,  50, 1200 }       /* 5. 前进 50cm */
};
#define SCAT_N   ((uint8_t)(sizeof(s_scat_seq) / sizeof(s_scat_seq[0])))

void Control_SetMoveDecel(float mmps2)
{
    if (mmps2 < 200.0f)  { mmps2 = 200.0f; }
    if (mmps2 > 6000.0f) { mmps2 = 6000.0f; }
    s_move_decel = mmps2;
}

void Control_SetVRamp(float step)
{
    if (step < 0.2f) { step = 0.2f; }
    if (step > 5.0f) { step = 5.0f; }
    s_v_ramp_step = step;
}

/* 车头回正：转到开机时的朝向（yaw = 0，即正对场地中心的方向）*/
void Control_ReAim(void)
{
    s_reaim_req = 1u;
}

void Control_StartScatter(void)
{
    /* 正在打散时再按不重来，避免一次误触把序列打断重跑 */
    if (s_scat_active == 0u)
    {
        s_scat_req = 1u;
    }
}

/* 打散：启动下一步；返回 1 = 已启动新动作 */
static uint8_t scatter_advance(void)
{
    if (s_scat_active == 0u) { return 0u; }

    s_scat_idx++;
    if (s_scat_idx >= SCAT_N)
    {
        s_scat_active = 0u;                /* 整段打完 */
        Comm_SendStart(1u);                /* 通知上位机：打散完成，可以开始任务（协议里的 FB_START=1）*/
        return 0u;
    }

    (void)step_start(s_scat_seq[s_scat_idx].deg,
                     s_scat_seq[s_scat_idx].cm,
                     s_scat_seq[s_scat_idx].mmps);
    return 1u;
}

/* ============================================================
 * 20ms 周期调用
 * ============================================================ */
void Control_Update(void)
{
    int16_t tmp;
    float   yaw_now;

    /* ---------- ⓿ 收到若干帧陀螺仪数据后，把当前朝向记为 0 度 ---------- */
    if ((s_yaw_zeroed == 0u) && (GYRO_GetFrames() > 10u))
    {
        s_yaw_zeroed = 1u;
        GYRO_ZeroYaw();
    }

    /* 当前航向角 */
    yaw_now = GYRO_GetYaw();

    /* ---------- 里程计：编码器位移 + 陀螺仪航向，死推算位置 ---------- */
    {
        float psi = (float)yaw_now / (float)CTRL_YAW_DIR;   /* 物理航向：右转为正 */

        if (s_odo_init == 0u)
        {
            s_odo_psi  = psi;
            s_odo_init = 1u;
        }
        else
        {
            float dl   = (float)Encoder_GetDeltaL() * ENCODER_MM_PER_COUNT;
            float dr   = (float)Encoder_GetDeltaR() * ENCODER_MM_PER_COUNT;
            float ds   = (dl + dr) * 0.5f;                 /* 车体中心位移 mm */
            float dp   = wrap180(psi - s_odo_psi);
            float mid  = (s_odo_psi + dp * 0.5f) * 0.017453293f;   /* 中点航向（弧度）*/

            s_odo_x  += ds * sinf(mid);
            s_odo_y  += ds * cosf(mid);
            s_odo_psi = psi;
        }

        g_dbg.pos_x = s_odo_x;
        g_dbg.pos_y = s_odo_y;
    }

    /* 刚进入 TRACK（从 TURN / MOVE / IDLE 回来）：丢掉旧目标，等新的视觉帧再转 */
    if ((s_state == CTRL_TRACK) && (s_prev_state != CTRL_TRACK))
    {
        s_trk_tgt_ok = 0u;
    }
    s_prev_state = s_state;

    /* ---------- 08 停车：任何状态都立刻停（含 TURN / MOVE 中途）----------
       在串口中断里只置标志，这里在主控制节拍里真正执行，避免抢 PWM。
       前进中直接断输出会有一个扭矩阶跃，车头会弹起来，所以先在下面几拍里
       把轮速目标减到 0（CTRL_V_STOP_STEP），再真正停车。*/
    if (Comm_TakeStop())
    {
        /* 斜坡停车的起点用编码器实测速度，而不是上一拍命令值：
           车已经停着时 s_tgt 可能是旧值，照它减速会让静止的车窜一下。*/
        float ml = Encoder_GetSpeedL() / (SPD_MMPS_PER_UNIT * SPD_TRIM_L);
        float mr = Encoder_GetSpeedR() / (SPD_MMPS_PER_UNIT * SPD_TRIM_R);

        /* 不再丢弃停车之后到达的转向 / 直行：comm.c 收到 08 时已经清过一次队列，
           留在这里的只可能是这次停车之后才发来的新命令，应当执行。*/
        s_turn_active = 0u;
        s_move_active = 0u;
        s_state       = CTRL_IDLE;

        if ((fabsf(ml) < 0.3f) && (fabsf(mr) < 0.3f))
        {
            Control_Stop();              /* 本来就没在动：直接停 */
        }
        else
        {
            s_tgt_l     = ml;
            s_tgt_r     = mr;
            s_stop_ramp = 1u;            /* 下一拍开始斜坡减到 0 */
        }

        s_v_out = 0.0f;
        s_w_out = 0.0f;
        dbg_update();
        return;
    }

    /* ---------- 斜坡停车进行中 ---------- */
    if (s_stop_ramp != 0u)
    {
        float l = ramp_down(s_tgt_l);
        float r = ramp_down(s_tgt_r);

        if ((l == 0.0f) && (r == 0.0f))
        {
            Control_Stop();              /* 减到 0：断输出并清状态/积分 */
            s_stop_ramp = 0u;
        }
        else
        {
            Control_SetWheelSpeed(l, r);
        }

        s_v_out = l;
        s_w_out = 0.0f;
        dbg_update();
        return;
    }

    g_dbg.turn_err = 0.0f;      /* 非 TURN 状态时清零，TURN 分支里会覆盖 */

    /* ---------- 串口一步动作 A<转角>,<距离cm>,<速度mm/s>：先转，后走 ---------- */
    {
        int16_t sd = 0;
        int16_t sc = 0;
        int16_t ss = 0;

        if (Comm_TakeStep(&sd, &sc, &ss))
        {
            s_scat_active = 0u;        /* 手动 A 命令打断打散程序 */
            (void)step_start(sd, sc, ss);
        }
    }

    /* ---------- 串口回正 H：车头转回起始朝向（正对中心）---------- */
    if (s_reaim_req != 0u)
    {
        s_reaim_req   = 0u;
        s_scat_active = 0u;              /* 回正优先，打断打散程序 */
        s_scat_req    = 0u;
        s_wig_req     = 0u;

        /* 目标：从【当前位置】指向正方形中心（不是开机朝向）
         *   psi = 当前物理航向（右转为正）
         *   brg = 当前位置到中心的方位角（以开机朝向为 0，右转为正）
         *   deg = brg - psi  （正 = 顺时针）
         * 位置用的是里程计（编码器+陀螺仪死推算），打滑时会偏乐观 */
        {
            float psi = (float)yaw_now / (float)CTRL_YAW_DIR;
            float brg = atan2f(0.0f - s_odo_x,
                               CTRL_FIELD_CENTER_MM - s_odo_y) * 57.29578f;
            float deg = wrap180(brg - psi);

            (void)step_start((int16_t)deg, 0, 0);
        }
    }

    /* ---------- 串口打散 SC：按 s_scat_seq 顺序执行 6 步 ---------- */
    if (s_scat_req != 0u)
    {
        s_scat_req    = 0u;
        s_scat_active = 1u;
        s_scat_idx    = 0u;
        (void)step_start(s_scat_seq[0].deg, s_scat_seq[0].cm, s_scat_seq[0].mmps);
    }

    /* ---------- 串口摆头 W<振幅>,<频率x10>,<时长ms> ---------- */
    /* 正在转向 / 直行时先排队，等它们做完再摆（方便 A 和 W 连着发）*/
    if ((s_wig_req != 0u) && (s_state != CTRL_TURN) && (s_state != CTRL_MOVE))
    {
        s_wig_req = 0u;

        s_wig_amp = ((s_wig_amp10  > 0) ? (float)s_wig_amp10  : 200.0f) / 10.0f;   /* 默认 20 度 */
        s_wig_hz  = ((s_wig_hz10   > 0) ? (float)s_wig_hz10   :   5.0f) / 10.0f;   /* 默认 0.5 Hz */
        s_wig_dur = ((s_wig_dur_ms > 0) ? (uint32_t)s_wig_dur_ms : 3000u);        /* 默认 3 秒 */

        if (s_wig_amp <   3.0f) { s_wig_amp =   3.0f; }
        if (s_wig_amp >  60.0f) { s_wig_amp =  60.0f; }
        if (s_wig_hz  <   0.1f) { s_wig_hz  =   0.1f; }
        if (s_wig_hz  >   3.0f) { s_wig_hz  =   3.0f; }
        if (s_wig_dur <  500u)  { s_wig_dur =  500u; }
        if (s_wig_dur > 10000u) { s_wig_dur = 10000u; }

        s_wig_base       = GYRO_GetYaw();
        s_wig_ms         = HAL_GetTick();
        s_turn_active    = 0u;
        s_move_active    = 0u;
        s_step_move_next = 0u;
        s_state          = CTRL_WIGGLE;
    }

    /* ---------- ① 失联保护 ----------
       只在 TRACK 生效：TURN / MOVE 是一次性命令，执行期间上位机不会发东西，
       若也按超时处理会把转向/直行在中途打断。 */
    if ((s_state != CTRL_TURN) && (s_state != CTRL_MOVE) && (s_state != CTRL_WIGGLE) &&
        (Comm_GetRxCount() > 0u) &&      /* 香橙派一帧都没发过：纯串口调试，不判失联 */
        ((HAL_GetTick() - Comm_GetLastRxMs()) > CTRL_RX_TIMEOUT_MS))
    {
        Motor_Stop();
        s_state       = CTRL_IDLE;
        s_turn_active = 0u;
        s_move_active = 0u;
        (void)Comm_TakeTurnAngle(&tmp);      /* 丢掉挂起的一次性命令 */
        (void)Comm_TakeMoveCm(&tmp);

        s_v_out = 0.0f;
        s_w_out = 0.0f;
        dbg_update();
        return;
    }

    if (s_state == CTRL_IDLE)
    {
        s_state = CTRL_TRACK;                /* 数据恢复 -> 回到追踪 */
    }

    /* ---------- ② 一次性命令触发（MOVE 优先于 TURN） ---------- */
    if ((s_move_active == 0u) && Comm_TakeMoveCm(&tmp))
    {
        s_turn_active = 0u;
        s_move_active = 1u;
        s_move_speed  = (float)CTRL_MOVE_SPEED;      /* 07 命令用默认速度 */
        s_move_target = (int32_t)(((float)tmp * CTRL_CM_TO_MM) / ENCODER_MM_PER_COUNT);
        s_move_start  = enc_avg();
        s_brake_cnt   = CTRL_TURN_BRAKE_TICKS;       /* 到位先刹车 */
        s_state       = CTRL_MOVE;

        s_oneshot_ms       = HAL_GetTick();
        s_oneshot_limit_ms = CTRL_ONESHOT_TIMEOUT_MS;
        s_move_last_enc = enc_avg();
        s_move_last_ms  = HAL_GetTick();
    }
    else if ((s_turn_active == 0u) && Comm_TakeTurnAngle(&tmp))
    {
        s_move_active = 0u;
        s_turn_active = 1u;
        /* 正 = 右转（顺时针）*/
        s_turn_target    = (float)tmp;
        s_turn_acc       = 0.0f;
        s_turn_last_yaw  = GYRO_GetYaw();
        s_brake_cnt      = CTRL_TURN_BRAKE_TICKS;
        s_state          = CTRL_TURN;

        s_oneshot_ms       = HAL_GetTick();
        s_oneshot_limit_ms = CTRL_ONESHOT_TIMEOUT_MS +
                             (uint32_t)(fabsf(s_turn_target) * CTRL_TURN_MS_PER_DEG);
    }

    /* ---------- 一次性动作的安全兜底 ----------
       TURN / MOVE 靠自身条件退出，一旦陀螺仪掉线 / 轮子堵转就永远退不出，
       车会原地一直转或一直往前顶。这里加时间上限 + 掉线/堵转检测。*/
    if ((s_state == CTRL_TURN) || (s_state == CTRL_MOVE))
    {
        uint8_t abort = 0u;

        if ((HAL_GetTick() - s_oneshot_ms) > s_oneshot_limit_ms)
        {
            abort = 1u;                                  /* 超时 */
        }

        if ((s_state == CTRL_TURN) && (!GYRO_IsOnline()))
        {
            abort = 1u;                                  /* 陀螺仪掉线：yaw 冻结，误差永远不会收敛 */
        }

        if (s_state == CTRL_MOVE)
        {
            int32_t e = enc_avg();

            if (e != s_move_last_enc)
            {
                s_move_last_enc = e;
                s_move_last_ms  = HAL_GetTick();
            }
            else if ((HAL_GetTick() - s_move_last_ms) > CTRL_MOVE_STALL_MS)
            {
                abort = 1u;                              /* 编码器不涨：堵转 / 编码器坏 */
            }
        }

        if (abort != 0u)
        {
            Motor_Stop();
            (void)Comm_TakeTurnAngle(&tmp);
            (void)Comm_TakeMoveCm(&tmp);
            s_turn_active = 0u;
            s_move_active = 0u;
            s_state       = CTRL_TRACK;
            s_v_out       = 0.0f;
            s_w_out       = 0.0f;
            dbg_update();
            return;
        }
    }

    /* ---------- ③ 按状态执行 ---------- */
    switch (s_state)
    {
    /* ===== 定角转向 ===== */
    case CTRL_TURN:
    {
        /* 逐拍累计实际转过的角度（20ms 一拍，单拍远小于 180°，wrap180 只用来处理 yaw 在 ±180 折返）。
           err 现在是"还差多少度"，正 = 还要继续顺时针。*/
        float dyaw = wrap180(yaw_now - s_turn_last_yaw);
        float err;

        s_turn_last_yaw = yaw_now;
        s_turn_acc += CTRL_YAW_DIR * dyaw;
        err = s_turn_target - s_turn_acc;

        g_dbg.turn_err = err;                 /* 供串口观察 */
        g_dbg.turn_tgt = s_turn_target;

        if (fabsf(err) < CTRL_TURN_TOL_DEG)
        {
            /* 到位：先刹车几拍把惯性吃掉，再回 TRACK */
            if (s_brake_cnt > 0u)
            {
                s_brake_cnt--;
                Motor_Brake();
            }
            else
            {
                Motor_Stop();
                s_turn_active = 0u;

                if (s_step_move_next != 0u)
                {
                    /* A 命令：转完接着走 */
                    s_step_move_next   = 0u;
                    s_move_target      = s_step_target;
                    s_move_start       = enc_avg();
                    s_brake_cnt        = CTRL_TURN_BRAKE_TICKS;
                    s_move_active      = 1u;
                    s_state            = CTRL_MOVE;
                    s_oneshot_ms       = HAL_GetTick();
                    s_oneshot_limit_ms = CTRL_ONESHOT_TIMEOUT_MS;
                    s_move_last_enc    = enc_avg();
                    s_move_last_ms     = HAL_GetTick();
                }
                else if (scatter_advance() == 0u)
                {
                    s_state = CTRL_TRACK;
                }
            }
            s_v_out = 0.0f;
            s_w_out = 0.0f;
        }
        else
        {
            float turn = err;                     /* 统一到"物理右转为正" */
            float w;

            s_brake_cnt = CTRL_TURN_BRAKE_TICKS; /* 没到位就重置刹车计数 */

            /* PD：比例项 + 角速度阻尼（抑制过冲）*/
            float rate = CTRL_YAW_DIR * GYRO_GetWz();   /* 物理右转为正 */
            w = (CTRL_TURN_KP * turn) - (CTRL_TURN_KD * rate);

            if (w >  CTRL_TURN_MAX_W) { w =  CTRL_TURN_MAX_W; }
            if (w < -CTRL_TURN_MAX_W) { w = -CTRL_TURN_MAX_W; }

            /* 正 = 右转 -> 左轮前进、右轮后退 */
            Control_SetWheelSpeed(w, -w);
            s_v_out = 0.0f;
            s_w_out = w;
        }
        break;
    }

    /* ===== 盲走距离 ===== */
    case CTRL_MOVE:
    {
        int32_t done = enc_avg() - s_move_start;
        int32_t ad   = (done < 0) ? -done : done;
        int32_t at   = (s_move_target < 0) ? -s_move_target : s_move_target;

        if (ad >= at)
        {
            /* 到点：如果减速曲线已经把它降到低速，就直接松输出（不点头）；
             * 只有还在高速（曲线没跟上）才刹几拍兜底。*/
            if ((s_brake_cnt > 0u) &&
                ((fabsf(Encoder_GetSpeedL()) > 300.0f) ||
                 (fabsf(Encoder_GetSpeedR()) > 300.0f)))
            {
                s_brake_cnt--;
                Motor_Brake();
            }
            else
            {
                Motor_Stop();
                Comm_QueueStraightDone();      /* 通知上位机：定距直行完成 */
                s_move_active    = 0u;
                s_step_move_next = 0u;

                if (scatter_advance() == 0u)
                {
                    s_state = CTRL_TRACK;
                }
            }
        }
        else
        {
            /* 末段按 v = sqrt(2*a*s) 限速：保证到达目标点时速度已经是 0，
             * 不会"数到目标就断输出、靠惯性滑过去"导致距离偏长。*/
            int32_t rem = at - ad;
            float   sp  = (s_move_target >= 0) ? s_move_speed : -s_move_speed;

            if (rem > 0)
            {
                float rem_mm = (float)rem * ENCODER_MM_PER_COUNT;
                float v_cap  = sqrtf(2.0f * s_move_decel * rem_mm) / SPD_MMPS_PER_UNIT;

                if (fabsf(sp) > v_cap)
                {
                    sp = (sp > 0.0f) ? v_cap : -v_cap;
                }
            }

            sp = ramp_v(sp);            /* 加速斜坡（减速是立即跟随的）*/
            Control_SetWheelSpeed(sp, sp);
            s_v_out = sp;
            s_w_out = 0.0f;
        }
        break;
    }

    /* ===== 摆头（W 命令）：原地左右摇，把物块摇散 ===== */
    case CTRL_WIGGLE:
    {
        uint32_t t = HAL_GetTick() - s_wig_ms;
        float    w = 0.0f;

        if (t >= s_wig_dur)
        {
            Motor_Stop();
            s_state = CTRL_TRACK;
            s_v_out = 0.0f;
            s_w_out = 0.0f;
            break;
        }

        /* 目标航向 = 中心 + 振幅*sin(2*pi*f*t)；陀螺仪掉线就不动 */
        if (GYRO_IsOnline())
        {
            float phase = 6.28318531f * s_wig_hz * ((float)t / 1000.0f);
            float tgt   = s_wig_base + (CTRL_YAW_DIR * s_wig_amp * sinf(phase));
            float turn  = CTRL_YAW_DIR * wrap180(tgt - yaw_now);
            float rate  = CTRL_YAW_DIR * GYRO_GetWz();

            if (fabsf(turn) >= CTRL_TURN_TOL_DEG)
            {
                w = (CTRL_TURN_KP * turn) - (CTRL_TURN_KD * rate);

                if (w >  CTRL_TURN_MAX_W) { w =  CTRL_TURN_MAX_W; }
                if (w < -CTRL_TURN_MAX_W) { w = -CTRL_TURN_MAX_W; }
            }
        }

        Control_SetWheelSpeed(w, -w);      /* 原地转，不前进 */
        s_v_out = 0.0f;
        s_w_out = w;
        break;
    }

    /* ===== 视觉追踪（默认） ===== */
    case CTRL_TRACK:
    default:
    {
        float dx = (float)Comm_GetXpx();     /* 转向误差：正 = 目标在右 */
        float dy = (float)Comm_GetYpx();     /* 前后误差：正 = 前进 */
        uint32_t rx = Comm_GetRxCount();

        float v = s_kp_y * dy;
        float w = 0.0f;

        /* ---- ① 收到新的视觉帧：把像素误差换算成"目标航向角" ---- */
        if (rx != s_trk_rx_cnt)
        {
            s_trk_rx_cnt = rx;
            s_trk_tgt_ok = 1u;

            if (fabsf(dx) < s_pix_dead)
            {
                s_trk_yaw_tgt = yaw_now;                 /* 已经对准：锁住当前朝向 */
            }
            else
            {
                s_trk_yaw_tgt = yaw_now
                              + (CTRL_YAW_DIR * dx * s_kp_x * CTRL_PX2DEG_K);
            }
        }

        /* ---- ② 陀螺仪闭环（50Hz）：精确转到目标角，误差够了就停 ---- */
        if (s_trk_tgt_ok != 0u)
        {
            float err  = wrap180(s_trk_yaw_tgt - yaw_now);
            float turn = CTRL_YAW_DIR * err;              /* 统一到"物理右转为正" */
            float rate = CTRL_YAW_DIR * GYRO_GetWz();

            g_dbg.turn_err = err;

            if (fabsf(turn) >= s_trk_tol)
            {
                w = (s_trk_kp * turn) - (s_trk_kd * rate);

                if (w >  s_trk_maxw) { w =  s_trk_maxw; }
                if (w < -s_trk_maxw) { w = -s_trk_maxw; }
            }
        }

        /* ---- ③ 前进分量 ---- */
        if (fabsf(dy) < s_pix_dead_y) { v = 0.0f; }
        if (v >  CTRL_V_MAX) { v =  CTRL_V_MAX; }
        if (v < -CTRL_V_MAX) { v = -CTRL_V_MAX; }
        v = ramp_v(v);

        Control_SetWheelSpeed(v + w, v - w);

        s_v_out = v;
        s_w_out = w;
        break;
    }
    }

    /* ---------- ④ 舵机 ---------- */
    servo_update();

    /* ---------- ⑤ 刷新调试结构体 ---------- */
    dbg_update();
}