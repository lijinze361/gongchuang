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
    CTRL_MOVE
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
static uint8_t s_move_braking;      /* 1 = 已经进入末段刹车（锁定，不回头再加速）*/
static float   s_move_yaw0;        /* 直行起点航向（陀螺仪保持用）*/

/* 一次性动作的安全计时（TURN / MOVE 兜底）*/
static uint32_t s_oneshot_ms;      /* 进入 TURN / MOVE 的时刻 */
static uint32_t s_oneshot_limit_ms;/* 本次动作的时间上限（大角度转向按命令加长）*/
static int32_t  s_move_last_l;     /* MOVE 堵转检测：左轮计数 */
static int32_t  s_move_last_r;     /* MOVE 堵转检测：右轮计数 */

/* 直行参数（DV / VA 命令可调）*/
static float   s_move_speed = (float)CTRL_MOVE_SPEED;   /* 本次直行巡航速度（单位）*/
static float   s_move_ramp  = CTRL_V_RAMP_STEP;          /* 本次直行起步斜坡（单位/拍）*/
static float   s_move_decel = CTRL_MOVE_DECEL_MMPS2;   /* 直行末段减速（DV 命令可改）*/
static float   s_v_ramp_step = CTRL_V_RAMP_STEP;      /* 起步斜坡（VA 命令可改）*/
static uint32_t s_move_last_ms;

/* 舵机：只在值变化时写 CCR */
static int16_t  s_cam_last;
static uint8_t  s_grab_last;
static uint32_t s_grab_ms;        /* 开始关夹爪的时刻 */
static uint8_t  s_grab_relaxed;   /* 1 = 已停信号（舵机自由）*/
static volatile uint16_t s_grab_manual;     /* 串口 G<deg> 指定的夹爪 CCR */
static volatile uint8_t  s_grab_manual_en;  /* 1 = 手动角度优先，上位机发 03 后交还 */
static volatile uint32_t s_grab_seq_seen;  /* 进入手动模式时看到的 03 计数 */
static uint32_t          s_grab_auto_seq;   /* 自动模式已执行的 03 计数：关闭状态下再发关闭也要再夹一次 */

/* 视觉追踪增益（运行时可改）*/
static float s_kp_x = CTRL_KP_X;
static float s_kp_y = CTRL_KP_Y;

/* 上电后是否已经把当前朝向记为 0 度 */
static uint8_t s_yaw_zeroed;

/* 视觉 -> 陀螺仪闭环转向（运行时可串口调整）*/
static float    s_trk_yaw_tgt;      /* 目标航向角（每次收到视觉帧时更新）*/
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

/* 定角转向（05）运行时可调参数：UK/UD/UW/UT */
static float s_turn_kp   = CTRL_TURN_KP;
static float s_turn_kd   = CTRL_TURN_KD;
static float s_turn_maxw = CTRL_TURN_MAX_W;
static float s_turn_tol  = CTRL_TURN_TOL_DEG;

/* 直行航向保持（MH/MD/MW 运行时调）*/
static float s_hold_kp   = CTRL_MOVE_HOLD_KP;
static float s_hold_kd   = CTRL_MOVE_HOLD_KD;
static float s_hold_maxw = CTRL_MOVE_HOLD_MAXW;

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

/* 把 (前进 sp, 转向 w) 混合成左右轮速。
   直接写 sp+w / sp-w 会在满量程（100）时被 apply_deadzone 钳死，差速完全失效；
   这里按比例缩放，保证 max(|左|,|右|) = |sp|，比值（也就是差速）保住。*/
static void drive_mixed(float sp, float w)
{
    float l  = sp + w;
    float r  = sp - w;
    float mx = fabsf(sp);
    float m  = fabsf(l);

    if (fabsf(r) > m) { m = fabsf(r); }

    if ((mx > 0.01f) && (m > mx))
    {
        float k = mx / m;

        l *= k;
        r *= k;
    }

    Control_SetWheelSpeed(l, r);
}

/* ============================================================
 * 舵机更新（只在变化时写，避免每 20ms 重复写）
 * ============================================================ */
static void servo_update(void)
{
    int16_t cam  = Comm_GetCamAngle();
    uint8_t grab = Comm_GetGrab();

    if (cam != s_cam_last)
    {
        s_cam_last = cam;

        /* ① 量程映射：上位机 0~78 度 -> 实际 0~84 度（线性放大，四舍五入）*/
        int32_t cam_act = (int32_t)cam;

        if (cam_act > 0)
        {
            cam_act = ((cam_act * CTRL_CAM_OUT_MAX) + (CTRL_CAM_IN_MAX / 2)) / CTRL_CAM_IN_MAX;
        }
        else if (cam_act < 0)
        {
            cam_act = -((((-cam_act) * CTRL_CAM_OUT_MAX) + (CTRL_CAM_IN_MAX / 2)) / CTRL_CAM_IN_MAX);
        }

        if (cam_act > CTRL_CAM_OUT_MAX) { cam_act = CTRL_CAM_OUT_MAX; }   /* 不超过机械行程 */
        if (cam_act < -20)              { cam_act = -20; }

        /* ② 有符号插值：cam<0 时向下减，1 度 ≈ 7.75us；再钳到舵机安全脉宽 */
        int32_t ccr = (int32_t)SERVO_CAM_CCR_0DEG
                    + (cam_act * ((int32_t)SERVO_CAM_CCR_80DEG - (int32_t)SERVO_CAM_CCR_0DEG)) / 80;

        if (ccr < 500)  { ccr = 500; }
        if (ccr > 2500) { ccr = 2500; }

        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, (uint32_t)ccr);
        g_dbg.cam_ccr = (uint16_t)ccr;
    }

    /* 手动角度优先（串口 G<deg>）：只要上位机再发一帧 03 就交还自动逻辑 */
    if (s_grab_manual_en != 0u)
    {
        if (Comm_GetGrabSeq() != s_grab_seq_seen)
        {
            s_grab_manual_en = 0u;
        }
        else
        {
            __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, s_grab_manual);
            g_dbg.grab_ccr = s_grab_manual;
            return;                     /* 手动模式：不跑下面的自动开关/松劲逻辑 */
        }
    }

    /* 每收到一帧 03 都重新执行一次动作：
       关闭状态下再发关闭 = 再紧一次（先松劲的舵机重新给满扭矩，能把物块吃得更深），
       所以用序号判断，不能只看 grab 的值有没有变。*/
    if ((grab != s_grab_last) || (Comm_GetGrabSeq() != s_grab_auto_seq))
    {
        uint32_t gccr;

        s_grab_auto_seq = Comm_GetGrabSeq();
        s_grab_last     = grab;
        s_grab_relaxed  = 0u;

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

    g_dbg.hold_w  = (s_state == CTRL_MOVE) ? (int16_t)(s_w_out * 10.0f) : 0;
    g_dbg.wz10    = (int16_t)(GYRO_GetWz() * 10.0f);
    g_dbg.bal_ccr = Motor_GetBal();
    g_dbg.pivot   = Motor_IsPivot();
    g_dbg.ccr_l   = Motor_GetCcrL();
    g_dbg.ccr_r   = Motor_GetCcrR();

    g_dbg.spd_l   = Encoder_GetSpeedL();
    g_dbg.spd_r   = Encoder_GetSpeedR();
    g_dbg.total_l = Encoder_GetTotalL();
    g_dbg.total_r = Encoder_GetTotalR();

    /* 直行进度：走 encoder 平均值，方便对着实际尺子看 */
    if (s_move_active != 0u)
    {
        g_dbg.move_done_mm = (int32_t)((float)(enc_avg() - s_move_start) * ENCODER_MM_PER_COUNT);
        g_dbg.move_tgt_mm  = (int32_t)((float)s_move_target * ENCODER_MM_PER_COUNT);
    }
    else
    {
        g_dbg.move_done_mm = 0;
        g_dbg.move_tgt_mm  = 0;
    }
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
    s_cam_last     = 0x7FFF;   /* 保证第一次一定写 CCR */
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

/* 串口 G<deg>：把夹爪舵机直接打到指定角度（0~180），用来找机械限位。
 * 只置变量，真正的 CCR 由 20ms 节拍的 servo_update 写，避免和中断抢外设。*/
void Control_SetGrabAngle(uint8_t deg)
{
    uint32_t ccr;

    if (deg > 180u) { deg = 180u; }

    /* 舵机：500us = 0 度，2500us = 180 度（CCR 单位就是 us）*/
    ccr = 500u + ((uint32_t)deg * 2000u) / 180u;

    s_grab_manual    = (uint16_t)ccr;
    s_grab_seq_seen  = Comm_GetGrabSeq();    /* 之后只要来一帧 03 就交还 */
    s_grab_manual_en = 1u;
}

/* 立即停车：断输出、清状态与积分（08 / AX 走这里）*/
void Control_Stop(void)
{
    Motor_Stop();
    s_state       = CTRL_IDLE;
    s_turn_active = 0u;
    s_move_active = 0u;
    s_stop_ramp   = 0u;      /* 防止斜坡停车残留把车又推一下 */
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
static float ramp_v(float tgt, float step)
{
    if ((tgt * s_v_ramp) < 0.0f)
    {
        s_v_ramp = 0.0f;                /* 换向：先回 0，下一拍再往反方向加速 */
        return s_v_ramp;
    }

    if (fabsf(tgt) > fabsf(s_v_ramp))
    {
        float d = tgt - s_v_ramp;

        if (d >  step) { d =  step; }
        if (d < -step) { d = -step; }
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


void Control_SetTurnKp(float v)
{
    if (v < 0.0f) { v = 0.0f; }
    if (v > 5.0f) { v = 5.0f; }
    s_turn_kp = v;
}

void Control_SetTurnKd(float v)
{
    if (v < 0.0f) { v = 0.0f; }
    if (v > 0.5f) { v = 0.5f; }
    s_turn_kd = v;
}

void Control_SetTurnMaxW(float v)
{
    if (v < 1.0f)  { v = 1.0f; }
    if (v > 20.0f) { v = 20.0f; }
    s_turn_maxw = v;
}

void Control_SetTurnTol(float v)
{
    if (v < 0.5f)  { v = 0.5f; }
    if (v > 10.0f) { v = 10.0f; }
    s_turn_tol = v;
}

void Control_SetHoldKp(float v)
{
    if (v < 0.0f) { v = 0.0f; }
    if (v > 5.0f) { v = 5.0f; }
    s_hold_kp = v;
}

void Control_SetHoldKd(float v)
{
    if (v < 0.0f) { v = 0.0f; }
    if (v > 0.5f) { v = 0.5f; }
    s_hold_kd = v;
}

void Control_SetHoldMaxW(float v)
{
    if (v < 0.5f)  { v = 0.5f; }
    if (v > 20.0f) { v = 20.0f; }
    s_hold_maxw = v;
}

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

/* 定距直行：距离越短，巡航速度与起步斜坡越小（短距离不允许满速冲）
 *   15cm 以下：v_max = sqrt(2*a*d*0.8^2)，即“本段内留 20% 余量能停住”
 *   起步斜坡：约 0.35s 到达巡航速度，短距离也不会一脚油门 */
static void move_set_limits(void)
{
    float total_mm = fabsf((float)s_move_target) * ENCODER_MM_PER_COUNT;

    if (total_mm < 150.0f)
    {
        float vmax_mmps = sqrtf(2.0f * s_move_decel * total_mm * 0.64f);

        if (vmax_mmps > 1050.0f) { vmax_mmps = 1050.0f; }
        if (vmax_mmps < 150.0f)  { vmax_mmps = 150.0f; }

        s_move_speed = vmax_mmps / SPD_MMPS_PER_UNIT;

        s_move_ramp  = s_move_speed / 17.5f;      /* 0.35s 到速 */
        if (s_move_ramp < 0.3f) { s_move_ramp = 0.3f; }
    }
    else
    {
        s_move_speed = (float)CTRL_MOVE_SPEED;
        s_move_ramp  = s_v_ramp_step;
    }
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

    /* 刚进入 TRACK（从 TURN / MOVE / IDLE 回来）：丢掉旧目标，等新的视觉帧再转 */
    if ((s_state == CTRL_TRACK) && (s_prev_state != CTRL_TRACK))
    {
        s_trk_tgt_ok = 0u;
    }
    s_prev_state = s_state;

    /* 舵机每个节拍都更新：它和底盘状态机无关，
       放在后面会被“失联保护 / 斜坡停车”的提前 return 跳过 */
    servo_update();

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

    /* ---------- ① 失联保护 ----------
       只在 TRACK 生效：TURN / MOVE 是一次性命令，执行期间上位机不会发东西，
       若也按超时处理会把转向/直行在中途打断。 */
    if ((s_state != CTRL_TURN) && (s_state != CTRL_MOVE) &&
        (Comm_GetRxCount() > 0u) &&      /* 香橙派一帧都没发过：纯串口调试，不判失联 */
        ((HAL_GetTick() - Comm_GetLastRxMs()) > CTRL_RX_TIMEOUT_MS))
    {
        Motor_Stop();
        s_state       = CTRL_IDLE;
        s_turn_active = 0u;
        s_move_active = 0u;
        (void)Comm_TakeTurnAngle(&tmp);      /* 丢掉挂起的一次性命令 */
        (void)Comm_TakeMoveCm(&tmp);
        Comm_ResetVision();                  /* 丢掉旧误差，恢复后不会先冲一下 */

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
        s_move_target = (int32_t)(((float)tmp * CTRL_CM_TO_MM) / ENCODER_MM_PER_COUNT);
        move_set_limits();                           /* 按距离决定巡航速度与起步斜坡 */
        s_move_start  = enc_avg();
        s_move_yaw0   = GYRO_GetYaw();               /* 记住直行起点航向 */
        s_move_braking = 0u;                         /* 取消末段刹车锁 */
        s_brake_cnt   = CTRL_MOVE_BRAKE_MAX_TICKS;   /* 刹车最多用这么久 */
        s_state       = CTRL_MOVE;

        s_oneshot_ms       = HAL_GetTick();
        s_oneshot_limit_ms = CTRL_ONESHOT_TIMEOUT_MS;
        s_move_last_l   = Encoder_GetTotalL();
        s_move_last_r   = Encoder_GetTotalR();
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
            int32_t el = Encoder_GetTotalL();
            int32_t er = Encoder_GetTotalR();

            /* 两轮分别看：用平均值时，只要有一轮在转就永远发现不了另一轮卡死，
               会变成「原地打转十几秒」（左轮线松时就是这样）。*/
            if ((el != s_move_last_l) && (er != s_move_last_r))
            {
                s_move_last_l  = el;
                s_move_last_r  = er;
                s_move_last_ms = HAL_GetTick();
            }
            else if ((HAL_GetTick() - s_move_last_ms) > CTRL_MOVE_STALL_MS)
            {
                abort = 1u;                              /* 有一轮编码器不涨：堵转 / 线松 / 驱动器坏 */
            }
        }

        if (abort != 0u)
        {
            Motor_Stop();
            (void)Comm_TakeTurnAngle(&tmp);
            (void)Comm_TakeMoveCm(&tmp);
            (void)Comm_TakeStepCm();          /* A 命令的遗留距离也丢掉 */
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

        /* 转过头（err 符号反了）就停，不再往回修正 —— 避免来回摆动 */
        uint8_t passed = 0u;
        if ((s_turn_target > 0.0f) && (err < 0.0f)) { passed = 1u; }
        if ((s_turn_target < 0.0f) && (err > 0.0f)) { passed = 1u; }

        if ((fabsf(err) < s_turn_tol) || (passed != 0u))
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

                {
                    /* A<deg>,<cm> 命令：转向完成后再补一段直行 */
                    int16_t step_cm = Comm_TakeStepCm();

                    if (step_cm != 0)
                    {
                        Comm_QueueMoveCm(step_cm);
                    }
                }

                s_state = CTRL_TRACK;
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
            w = (s_turn_kp * turn) - (s_turn_kd * rate);

            if (w >  s_turn_maxw) { w =  s_turn_maxw; }
            if (w < -s_turn_maxw) { w = -s_turn_maxw; }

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

        float v_now = fabsf(Encoder_GetSpeedL());
        float v_r   = fabsf(Encoder_GetSpeedR());
        if (v_r > v_now) { v_now = v_r; }

        /* 提前刹车：驱动是开口环（duty 直给），低速跟不上 v=sqrt(2as) 的限速曲线，
           到点再刹会多滚出去一段。这里按实测制动减速度预测刹停距离，进到这段就开刹。*/
        if ((s_move_braking == 0u) && (ad < at))
        {
            /* 刹停距离实测拟合：低速接近线性，高速二次项变大
               390mm/s -> 26mm（10cm 准），800mm/s -> 67mm（50cm 不冲过头）*/
            float stop_mm = (v_now * CTRL_MOVE_BRAKE_K1) + (v_now * v_now * CTRL_MOVE_BRAKE_K2);
            float rem_mm  = (float)(at - ad) * ENCODER_MM_PER_COUNT;

            if (stop_mm < 2.0f) { stop_mm = 2.0f; }

            if (rem_mm <= stop_mm) { s_move_braking = 1u; }
        }

        if ((s_move_braking != 0u) || (ad >= at))
        {
            /* 刹到低速才松输出：只刹几拍然后自由滑行会多走 5~10cm */
            if ((s_brake_cnt > 0u) && (v_now > CTRL_MOVE_BRAKE_STOP_MMPS))
            {
                s_brake_cnt--;
                Motor_Brake();
            }
            else
            {
                Motor_Stop();
                Comm_QueueStraightDone();      /* 通知上位机：定距直行完成 */
                s_move_active  = 0u;
                s_move_braking = 0u;
                s_state        = CTRL_TRACK;
            }

            s_v_out = 0.0f;
            s_w_out = 0.0f;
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

            sp = ramp_v(sp, s_move_ramp);   /* 加速斜坡（减速立即跟随）*/

            /* 陀螺仪定角：直行期间航向不该变，偏了多少就差分修多少（正 = 往右修）*/
            if (GYRO_IsOnline() && ((HAL_GetTick() - s_oneshot_ms) > CTRL_MOVE_HOLD_DELAY_MS))
            {
                float h_err = CTRL_YAW_DIR * wrap180(s_move_yaw0 - yaw_now);
                float rate  = CTRL_YAW_DIR * GYRO_GetWz();            /* 正 = 正在右转 */
                float w_hold = (s_hold_kp * h_err) - (s_hold_kd * rate);

                if (w_hold >  s_hold_maxw) { w_hold =  s_hold_maxw; }
                if (w_hold < -s_hold_maxw) { w_hold = -s_hold_maxw; }

                drive_mixed(sp, w_hold);      /* 满速时按比例缩放，差速才保得住 */
                s_w_out = w_hold;
            }
            else
            {
                Control_SetWheelSpeed(sp, sp);
                s_w_out = 0.0f;
            }

            s_v_out = sp;
        }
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

            if ((fabsf(turn) >= s_trk_tol) && GYRO_IsOnline())
            {
                /* 陀螺仪掉线时 yaw 冻结，误差永远不收敛，车会一直转 -> 直接不转 */
                w = (s_trk_kp * turn) - (s_trk_kd * rate);

                if (w >  s_trk_maxw) { w =  s_trk_maxw; }
                if (w < -s_trk_maxw) { w = -s_trk_maxw; }
            }
        }

        /* ---- ③ 前进分量 ---- */
        if (fabsf(dy) < s_pix_dead_y) { v = 0.0f; }
        if (v >  CTRL_V_MAX) { v =  CTRL_V_MAX; }
        if (v < -CTRL_V_MAX) { v = -CTRL_V_MAX; }
        v = ramp_v(v, s_v_ramp_step);

        Control_SetWheelSpeed(v + w, v - w);

        s_v_out = v;
        s_w_out = w;
        break;
    }
    }


    /* ---------- ⑤ 刷新调试结构体 ---------- */
    dbg_update();
}