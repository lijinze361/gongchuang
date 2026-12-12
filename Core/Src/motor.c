/**
  ******************************************************************************
  * @file    motor.c
  * @brief   双路直流电机驱动（AT8236 双 H 桥 / TIM1 四路 PWM）
  ******************************************************************************
  */
#include "motor.h"
#include "tim.h"
#include "encoder.h"   /* Encoder_GetSpeedL / Encoder_GetSpeedR（起转踢一脚要用）*/
#include <math.h>     /* fabsf：差速闭环用 */

/* ============================================================
 * 方向定义 —— 实测结论，换电机 / 换线时只改这里
 *
 * 右轮：AIN1(PE9) 出 PWM = 倒转，所以正转用 AIN2(PE11/CH2)
 * 左轮：BIN1(PE13) 出 PWM = 正转，所以正转用 CH3
 *       反转用 BIN2(PE14/CH4) —— 左右轮都支持正反转
 *       （早期 PE14 没接通，旧注释写的是"左轮只能正转"，现已不成立）
 * ============================================================ */
#define RIGHT_FWD_CH   TIM_CHANNEL_2   /* PE11 / AIN2 */
#define RIGHT_REV_CH   TIM_CHANNEL_1   /* PE9  / AIN1 */
#define LEFT_FWD_CH    TIM_CHANNEL_3   /* PE13 / BIN1 */
#define LEFT_REV_CH    TIM_CHANNEL_4   /* PE14 / BIN2 */

/* TIM1: PSC=8-1（21MHz 计数）, ARR=1050-1，所以 CCR = 1050 就是 100% 占空比 */
#define MOTOR_DUTY_MAX   1050

/* ============================================================
 * 电压标定（11.8V 实测，串口 D 命令逐档扫描）
 *   从静止：58% 才起转（静摩擦），一起转就直接到 ~105mm/s
 *   转动中：56% 能维持（52mm/s），55% 会慢慢停下
 *   => 死区本质是电机端需要的固定电压，与电池电压成反比：
 *        维持 6.67V，起转 6.95V
 *      占空比 = 需要电压 / 电池电压
 *   接了电池 ADC 之后，把 MOTOR_VBAT_NOM 换成 Batt_GetVolts() 即可。
 * ============================================================ */
#define MOTOR_VBAT_NOM     11.5f   /* 起转占空比的初始猜测值（3S 电池常用区间中值）*/
#define MOTOR_DZ_VOLT       6.67f  /* 维持死区电压 */
#define MOTOR_KICK_VOLT     6.95f  /* 起转踢一脚的电压（克服静摩擦）*/
#define MOTOR_KICK_MMPS     15.0f  /* 实测速度低于它就认为轮子没转，踢一脚 */
#define MOTOR_KICK_STEP      8    /* 踹了还没动就加大 8 CCR（约 0.76% 占空比）*/
#define MOTOR_KICK_MAX     800    /* 学习上限（76% 占空比），防止无限加大 */

/* 起步柔和：下发 CCR 每拍最多涨/降多少（20ms 一拍）
 *   1050 / 60 = 17 拍 ≈ 350ms 从 0 到满；降得比升快得多，不影响刹车（刹车走 Motor_Brake）*/
#define MOTOR_SLEW_UP       60       /* 同向（直行）：柔和起步，防打滑 */
#define MOTOR_SLEW_UP_TURN 1050      /* 反向（原地转）：不限幅（=满量程），恢复 94d1e23 那份干脆的转向手感 */
#define MOTOR_SLEW_DOWN    200

/* 左右平衡：用两轮测速差做积分修正（左加右减），抑制跑偏
 *   KI 单位 CCR/(mm/s·拍)，MAX 是修正上限（150 ≈ 14% 占空比）*/
#define MOTOR_BAL_KI       0.08f     /* 环路增益 = KI x (2 x 0.85mm/s per CCR) ≈ 0.14；超过 0.25 会 5Hz 自激 */
#define MOTOR_BAL_MAX      80       /* 修正上限：太大就变成 bang-bang，车身会来回晃 */
#define MOTOR_STALL_TICKS   15u   /* 连续 15 拍（300ms）没转才加大一档，避免换向时误加 */
#define MOTOR_DZ_RATIO      (MOTOR_DZ_VOLT / MOTOR_KICK_VOLT)   /* 6.67/6.95 = 0.96 */

/* 运行时电池电压的初始猜测：没有 ADC，也不用手设 ——
 * 程序用编码器学到的起转占空比反算（见 Motor_GetVbat），调试行 Vb= 可看。*/
static float s_vbat = MOTOR_VBAT_NOM;

/**
  * @brief  驱动单个电机
  * @param  fwd_ch  正转用的通道
  * @param  rev_ch  反转用的通道
  * @param  speed   带符号速度 -100 ~ +100
  * @note   0 时两路都写 0 -> H 桥两个输入都是低 -> 滑行（coast）
  */
static void motor_drive(uint32_t fwd_ch, uint32_t rev_ch, int16_t speed)
{
    if (speed > MOTOR_DUTY_MAX)
    {
        speed = MOTOR_DUTY_MAX;
    }
    else if (speed < -MOTOR_DUTY_MAX)
    {
        speed = -MOTOR_DUTY_MAX;
    }

    if (speed > 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, fwd_ch, (uint32_t)speed);
        __HAL_TIM_SET_COMPARE(&htim1, rev_ch, 0);
    }
    else if (speed < 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, fwd_ch, 0);
        __HAL_TIM_SET_COMPARE(&htim1, rev_ch, (uint32_t)(-speed));
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim1, fwd_ch, 0);
        __HAL_TIM_SET_COMPARE(&htim1, rev_ch, 0);
    }
}

/* 把 -100~+100 的逻辑速度映射到 dz~1050 的实际 CCR，跳过死区（dz 由轮子决定）*/
static int16_t apply_deadzone(int16_t v, int16_t dz)
{
    if (v == 0)
    {
        return 0;                                   /* 0 就是不转 */
    }

    int16_t dir = (v > 0) ? 1 : -1;
    int16_t mag = (v > 0) ? v : -v;                 /* 1 ~ 100 */

    if (mag > 100)
    {
        mag = 100;
    }

    return (int16_t)(dir * (dz + mag * (MOTOR_DUTY_MAX - dz) / 100));
}

/* 维持死区 = 学到的起转值 × (6.67 / 6.95)。
 * 维持和起转本质都是电机端电压，随电池同比例变化，
 * 所以学会了起转值就等于同时知道了死区，不需要测电池电压。*/ 
static int16_t deadzone_ccr(int16_t kick)
{
    return (int16_t)((float)kick * MOTOR_DZ_RATIO);
}

/* 电池电压 -> 起转踢一脚的 CCR */
static int16_t kick_ccr(void)
{
    float v = s_vbat;

    if (v < 8.0f)  { v = 8.0f; }
    if (v > 16.0f) { v = 16.0f; }

    return (int16_t)(((float)MOTOR_DUTY_MAX * MOTOR_KICK_VOLT) / v);
}

/* 自适应起转：每个轮子一份状态 */
typedef struct
{
    int16_t kick;    /* 学到的起转 CCR */
    uint8_t stall;   /* 连续卡住的拍数 */
} WheelAdj;

static WheelAdj s_adj_l;
static WheelAdj s_adj_r;

/* 单轮输出：
 *   轮子在转   -> 按维持死区连续给（连续、不抖）
 *   轮子没转   -> 用学到的值踹一脚；300ms 还不动就加大一档，直到编码器看到它转
 *   学到的值只往上长：电池只会掉压，掉压就需要更大的占空比。
 *   开机用 MOTOR_VBAT_NOM 做初始猜测，填偏了最多多踹两脚。
 *   电池电压 = MOTOR_KICK_VOLT * MOTOR_DUTY_MAX / 学到的值（见 Motor_GetVbat）*/
static int16_t wheel_out(int16_t cmd, float meas, WheelAdj *a, int16_t kick_use)
{
    if (cmd == 0)
    {
        a->stall = 0u;
        return 0;
    }

    if ((meas < MOTOR_KICK_MMPS) && (meas > -MOTOR_KICK_MMPS))
    {
        /* 轮子没转：用学到的起转值踹一脚（这是 10:46 那份实测数据对应的原逻辑）
           转起来以后走下面 apply_deadzone 的正常映射；300ms 还不动就 +8 继续学。*/
        if (a->stall < 255u) { (a->stall)++; }

        if ((a->stall > MOTOR_STALL_TICKS) && (a->kick < MOTOR_KICK_MAX))
        {
            a->kick = (int16_t)(a->kick + MOTOR_KICK_STEP);
        }

        return (cmd > 0) ? kick_use : (int16_t)(-kick_use);
    }

    a->stall = 0u;                    /* 转起来了，记住学到的起转值 */
    return apply_deadzone(cmd, deadzone_ccr(kick_use));
}

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    s_adj_l.kick = kick_ccr();   /* 初始猜测，之后靠编码器自己校准 */
    s_adj_r.kick = kick_ccr();

    Motor_Stop();   /* 上电保持停止，避免松开复位就窜出去 */
}

/* 上一拍实际下发的 CCR（带符号），用于上升/下降速率限幅 */
static int16_t s_out_l;
static int16_t s_out_r;
static float   s_bal;          /* 差速闭环修正量（CCR，左加右减）*/
static float   s_scale = 7.0f;  /* 自适应比例：mm/s per 单位（中高速段慢慢学）*/
static uint8_t s_pivot;         /* 1 = 本次输出走的是"原地转"档（调试 P= 用）*/

/* 让 CCR 平滑地靠近目标：升得慢（起步柔和），降得快（不拖）*/
static int16_t slew_ccr(int16_t cur, int16_t want, int16_t up)
{
    int16_t diff;
    int16_t lim;
    int16_t ac;
    int16_t aw;

    if ((cur != 0) && (want != 0) && ((cur > 0) != (want > 0)))
    {
        return 0;                   /* 换向：先归零再反向 */
    }

    /* 按"占空比绝对值变大/变小"判断加速还是减速：
       直接看带符号差值会让"反转起步"被按减速限幅、"反转减速"被按起步限幅。*/
    ac  = (cur  < 0) ? (int16_t)(-cur)  : cur;
    aw  = (want < 0) ? (int16_t)(-want) : want;
    lim = (aw > ac) ? up : (int16_t)MOTOR_SLEW_DOWN;

    diff = (int16_t)(want - cur);

    if (diff >  lim) { diff =  lim; }
    if (diff < -lim) { diff = -lim; }

    return (int16_t)(cur + diff);
}

void Motor_Set(int16_t left, int16_t right)
{
    /* 同向（直行）vs 反向（原地转）要区别对待：
       - 同向：两轮共用一个起转值（取大的），起步才对称；斜坡用柔档防打滑；
       - 反向：各用各的起转值（用大的会过驱其中一侧，原地转起步就歪），斜坡用快档，
               否则 0->600 CCR 要 200ms，转向起步发木、减速滞后 -> 转过头。*/
    /* 只有"两轮都在给量且方向相反"才走原地转档；一侧为 0（边走边转）按直行档处理 */
    int16_t kick_l;
    int16_t kick_r;
    int16_t up;
    int16_t want_l;
    int16_t want_r;
    int16_t new_l;
    int16_t new_r;
    uint8_t pivot = (uint8_t)(((left != 0) && (right != 0) && ((left > 0) != (right > 0))) ? 1u : 0u);

    if (pivot == 0u)              /* 直行档 */
    {
        int16_t kick = (s_adj_l.kick > s_adj_r.kick) ? s_adj_l.kick : s_adj_r.kick;

        kick_l = kick;
        kick_r = kick;
        up     = MOTOR_SLEW_UP;
    }
    else
    {
        kick_l = s_adj_l.kick;
        kick_r = s_adj_r.kick;
        up     = MOTOR_SLEW_UP_TURN;
    }

    want_l = wheel_out(left,  Encoder_GetSpeedL(), &s_adj_l, kick_l);
    want_r = wheel_out(right, Encoder_GetSpeedR(), &s_adj_r, kick_r);

    /* ===== 差速速度闭环 =====
       把实测的"左右速度差"锁到"指令差速"上：
         - 指令相等（直行）   -> 目标差 0，两轮速度被拉平（打滑 / 电机差异全修掉）
         - 指令不等（转向/航向修正）-> 按指令比例保持差速，只修额外的打滑偏差
       比例 s_scale = 平均实测速度 / 平均指令，自适应（不同占空比下斜率不同）。*/
    if ((left != 0) && (right != 0) && ((left > 0) == (right > 0)))
    {
        float avg_cmd = 0.5f * ((float)left + (float)right);
        float avg_spd = 0.5f * (Encoder_GetSpeedL() + Encoder_GetSpeedR());

        /* 中高速段才采信比例，低速（起步/打滑）噪声大 */
        if ((fabsf(avg_spd) > 120.0f) && (fabsf(avg_cmd) > 5.0f))
        {
            float k = avg_spd / avg_cmd;

            if (k < 1.0f)  { k = 1.0f; }
            if (k > 25.0f) { k = 25.0f; }   /* 短距离工况 k≈18，钳 12 会算错期望差速 */

            s_scale = (0.98f * s_scale) + (0.02f * k);   /* 慢学：瞬态时不要被噪声带偏 */
        }

        {
            float exp_diff = s_scale * (float)((int32_t)right - (int32_t)left);
            float act_diff = Encoder_GetSpeedR() - Encoder_GetSpeedL();
            float err      = act_diff - exp_diff;        /* >0: 右轮比期望快 */

            s_bal += MOTOR_BAL_KI * err;

            if (s_bal >  (float)MOTOR_BAL_MAX) { s_bal =  (float)MOTOR_BAL_MAX; }
            if (s_bal < -(float)MOTOR_BAL_MAX) { s_bal = -(float)MOTOR_BAL_MAX; }

            want_l = (int16_t)(want_l + (int16_t)s_bal);
            want_r = (int16_t)(want_r - (int16_t)s_bal);
        }
    }
    else
    {
        s_bal = 0.0f;                                /* 原地转 / 停止：不做差速闭环 */
    }

    if (want_l >  MOTOR_DUTY_MAX) { want_l =  MOTOR_DUTY_MAX; }
    if (want_l < -MOTOR_DUTY_MAX) { want_l = -MOTOR_DUTY_MAX; }
    if (want_r >  MOTOR_DUTY_MAX) { want_r =  MOTOR_DUTY_MAX; }
    if (want_r < -MOTOR_DUTY_MAX) { want_r = -MOTOR_DUTY_MAX; }

    new_l = slew_ccr(s_out_l, want_l, up);
    new_r = slew_ccr(s_out_r, want_r, up);

    /* 输出还在爬坡（被限幅）时不算堵转，否则起转值会被越学越大 */
    if (new_l != want_l) { s_adj_l.stall = 0u; }
    if (new_r != want_r) { s_adj_r.stall = 0u; }

    s_pivot = pivot;
    s_out_l = new_l;
    s_out_r = new_r;

    motor_drive(LEFT_FWD_CH,  LEFT_REV_CH,  new_l);
    motor_drive(RIGHT_FWD_CH, RIGHT_REV_CH, new_r);
}

void Motor_Stop(void)
{
    /* 立即断输出：超时/堵转分支只调用一次，若走斜坡还会残留驱动力。
       正常减速走 Control_SetWheelSpeed 的斜坡，不受影响。*/
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0u);

    s_out_l = 0;
    s_out_r = 0;
    s_bal   = 0.0f;
}

void Motor_Brake(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, MOTOR_DUTY_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, MOTOR_DUTY_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, MOTOR_DUTY_MAX);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, MOTOR_DUTY_MAX);

    /* 刹车是直接写寄存器的，斜坡状态要一起归零，否则下一拍 Motor_Stop 会先"补"一段旧占空比 */
    s_out_l = 0;
    s_out_r = 0;
    s_bal   = 0.0f;
}

int16_t Motor_GetCcrL(void) { return s_out_l; }
int16_t Motor_GetCcrR(void) { return s_out_r; }

uint8_t Motor_IsPivot(void)
{
    return s_pivot;
}

int16_t Motor_GetBal(void)
{
    return (int16_t)s_bal;
}

int16_t Motor_GetPwm(int16_t speed)
{
    return apply_deadzone(speed, deadzone_ccr(kick_ccr()));
}

/* ============================================================
 * 调试用：原始占空比测试（绕开死区补偿和斩波）
 *   串口发 D45 -> 两轮都正转 45% 占空比，用来实测起转占空比和对应速度
 *   串口发 D0  -> 退出测试，恢复正常控制
 *   Motor_TestUpdate() 由 TIM2 的 20ms 中断调用（替代 Control_Update）
 * ============================================================ */
static volatile uint8_t s_test_pct  = 0u;   /* 0 = 不在测试模式 */
static volatile uint8_t s_test_mask = 3u;   /* bit0 = 左轮，bit1 = 右轮（单轮排查用）*/

/* 调试：当前学到的起转占空比（0~100%，取两轮较大值）*/
uint8_t Motor_GetKickPct(void)
{
    int16_t k = (s_adj_l.kick > s_adj_r.kick) ? s_adj_l.kick : s_adj_r.kick;

    return (uint8_t)(((int32_t)k * 100) / MOTOR_DUTY_MAX);
}
/* 电池电压（不测，用学到的起转占空比反算）：
 *   kick = MOTOR_KICK_VOLT / vbat * MOTOR_DUTY_MAX  =>  vbat = MOTOR_KICK_VOLT * MOTOR_DUTY_MAX / kick
 * 学到的值越高说明电压越低。还没学过时返回初始猜测。*/
float Motor_GetVbat(void)
{
    int16_t k = (s_adj_l.kick > s_adj_r.kick) ? s_adj_l.kick : s_adj_r.kick;

    if (k < 100) { return s_vbat; }

    return (MOTOR_KICK_VOLT * (float)MOTOR_DUTY_MAX) / (float)k;
}

/* 重置学到的起转值，回到按当前电池电压算出来的初始猜测 */
void Motor_ResetKick(void)
{
    s_adj_l.kick  = kick_ccr();
    s_adj_l.stall = 0u;
    s_adj_r.kick  = kick_ccr();
    s_adj_r.stall = 0u;
}

void Motor_TestDuty(uint8_t pct)
{
    if (pct > 100u) { pct = 100u; }
    s_test_mask = 3u;               /* D 命令：两轮一起 */
    s_test_pct  = pct;
    /* D0 时这里不直接写 PWM：本函数可能在串口中断里被调用，
       下一个 20ms 控制节拍会走正常状态机，自然把输出接管回来。*/
}

void Motor_TestWheel(uint8_t side, uint8_t pct)
{
    if (pct > 100u) { pct = 100u; }

    s_test_mask = (uint8_t)(((side == 0u) ? 1u : 2u));   /* 0=左轮 1=右轮 */
    s_test_pct  = pct;
}

uint8_t Motor_GetTestDuty(void)
{
    return s_test_pct;
}

void Motor_TestUpdate(void)
{
    int16_t ccr;

    if (s_test_pct == 0u) { return; }

    ccr = (int16_t)(((uint16_t)s_test_pct * (uint16_t)MOTOR_DUTY_MAX) / 100u);

    /* 按 mask 决定给哪一侧：排查「某个轮子不转」时只驱动它 */
    s_out_l = ((s_test_mask & 1u) != 0u) ? ccr : 0;
    s_out_r = ((s_test_mask & 2u) != 0u) ? ccr : 0;

    motor_drive(LEFT_FWD_CH,  LEFT_REV_CH,  s_out_l);
    motor_drive(RIGHT_FWD_CH, RIGHT_REV_CH, s_out_r);   /* 同步斜坡状态，退出测试时不会先跳一下 */
}
