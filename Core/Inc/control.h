/**
  ******************************************************************************
  * @file    control.h
  * @brief   底盘控制：视觉追踪 / 定角转向 / 盲走距离
  *
  *  所有参数集中在下面，现场调整只改这里。
  ******************************************************************************
  */
#ifndef __CONTROL_H
#define __CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ================= 视觉追踪参数 ================= */
/* 上位机发来的 01 / 02 已经是"误差"（0 = 已对准目标点），下位机直接乘增益。
   01：前后误差，正 = 前进，负 = 后退
   02：转向误差，正 = 右，负 = 左 */
#define CTRL_KP_X          (0.004f)   /* 像素->角度灵敏度（实测 X4 不摆，X8 满速来回甩）*/
#define CTRL_KP_Y          (0.025f)   /* 前后误差 -> 前进量（01 满量程 ±320px）*/
#define CTRL_PIX_DEAD      (20.0f)    /* 已经对准的判定（20px ≈ 1.25°）：和香橙派 align_px=20 保持一致 */
#define CTRL_PIX_DEAD_Y    (20.0f)    /* 前后方向的死区（px），单独可调，防止前后反复走 */

#define CTRL_V_MAX         (40.0f)    /* 前进/后退量限幅：40 单位 = 700mm/s（Y25 时 dy=1600px 到顶）*/
#define CTRL_V_RAMP_STEP   (2.0f)     /* 起步时前进量每 20ms 最多增加多少（单位/拍）：
                                        2.0 = 1750mm/s^2，0 -> 满速约 0.6s / 31cm；串口 VA<n> 可调，
                                        调大到 3~4 起步更猛但车头容易翘 */
#define CTRL_V_STOP_STEP   (4.0f)     /* 08 停车时轮速目标每 20ms 最多减多少（单位/拍）：
                                         4.0 = 3500mm/s^2，满速(100 单位)刹停约 0.5s / 26cm */

/* ---------- 视觉 -> 陀螺仪闭环转向 ----------
 * 视觉（10Hz）只负责给出"目标航向角"，实际转多少、什么时候停交给陀螺仪闭环（50Hz），
 * 所以转向精度不再受视觉帧率限制，也不会因为轮子死区只能"全速甩"。*/
#define CTRL_PX2DEG_K      (6.25f)    /* 角度(deg) = 像素 × kx × 6.25；kx=0.004 时 40px = 1° */
#define CTRL_TRK_KP        (0.40f)    /* 角度误差(度) -> 转向量（沿用定角转向 KP）*/
#define CTRL_TRK_KD        (0.04f)    /* 角速度阻尼，抑制过冲（沿用定角转向 KD）*/
#define CTRL_TRK_MAX_W     (9.3f)     /* 追踪转向速度上限：9.3 单位 ≈ 125°/s（斜率 0.0065 单位/px 时 dx≈1430px 到顶）*/
#define CTRL_TRK_TOL_DEG   (1.5f)     /* 角度误差小于它就不再转 */

#define CTRL_RX_TIMEOUT_MS (500u)     /* TRACK 模式下 0.5 秒没收到帧就停车 */

/* 一次性动作的安全上限（防止陀螺仪掉线 / 轮子堵转时一直跑）*/
#define CTRL_ONESHOT_TIMEOUT_MS (10000u)   /* TURN / MOVE 最长执行 10 秒 */
#define CTRL_MOVE_STALL_MS      (1000u)    /* MOVE 时编码器 1 秒不涨 -> 判定堵转 */

/* ================= 定角转向（TURN_ANGLE） ================= */
/* 车顺时针（右转）时 yaw 是增大(+1)还是减小(-1)：实测是减小 → -1 */
#define CTRL_YAW_DIR       (-1)

#define CTRL_TURN_KP       (0.9f)     /* 角度误差(度) -> 转向量（配合 KD 用；串口 UK 可调）*/
#define CTRL_TURN_KD       (0.07f)    /* 角速度阻尼，越大越不容易过冲（串口 UD 可调）*/
#define CTRL_TURN_TOL_DEG  (3.0f)     /* 误差小于它算完成（角度允许一点误差，换取更快；串口 UT 可调）*/
#define CTRL_TURN_MAX_W    (18.0f)    /* 转动速度上限：18 ≈ 235°/s（串口 UW 可调，200 以上受 20ms 周期限制）*/
#define CTRL_TURN_BRAKE_TICKS (4u)    /* 到位后刹车拍数（4 × 20ms = 80ms）*/
#define CTRL_TURN_MS_PER_DEG (40.0f)  /* 满速约 75°/s，1 度 ≈ 40ms，用来放宽多圈转角的超时 */

/* ================= 盲走距离（MOVE_CM） ================= */
#define CTRL_MOVE_SPEED    (80)       /* 定距直行速度：80 约 92% 占空比，留 20 单位差速余量（满 duty 会打滑）*/
#define CTRL_CM_TO_MM      (10.0f)    /* 协议单位：1 = 1cm -> 10mm */
#define CTRL_MOVE_DECEL_MMPS2 (2000.0f)  /* 直行末段减速能力 mm/s^2：按 v=sqrt(2as) 限速（串口 DV 可改）*/
#define CTRL_MOVE_BRAKE_K1      (0.05f)      /* 短接制动刹停距离 = K1*v + K2*v^2（实测拟合）*/
#define CTRL_MOVE_BRAKE_K2      (4.7e-5f)    /* 390mm/s -> 26mm，800mm/s -> 71mm（标定改小 10%，二次项同步放大）*/
#define CTRL_MOVE_BRAKE_STOP_MMPS (40.0f)  /* 刹到这个速度就松输出 */
#define CTRL_MOVE_BRAKE_MAX_TICKS (25u)    /* 最多刹 25 拍（500ms），防止死锁 */

/* 直行航向保持（陀螺仪）：直行时航向应不变，偏了用左右差速拉回来 */
#define CTRL_MOVE_HOLD_KP      (0.50f)  /* 每度航向误差给多少转向单位（MH 可调）*/
#define CTRL_MOVE_HOLD_KD      (0.25f)  /* 角速度阻尼（度/秒 -> 单位），压高频摆动（MD 可调）*/
#define CTRL_MOVE_HOLD_MAXW    (4.0f)   /* 修正量上限（MW 可调；太大 = 猛打差速 -> 车身晃）*/
#define CTRL_MOVE_HOLD_DELAY_MS (100u)  /* 起步后这么久才允许航向修正，避开起步打滑瞬态 */
                                         /* 调小=减速更缓更远、不点头；调大=停得急、可能点头 */

/* ================= 速度环（编码器闭环，消除左右轮速度差） ================= */
#define SPD_LOOP_EN        (1)        /* 1 = 启用；0 = 纯开环（对比调试用）*/
#define SPD_MMPS_PER_UNIT  (17.5f)    /* 逻辑速度 1 单位 ≈ 多少 mm/s（实测 20 -> 350）*/
#define SPD_MIN_UNIT       (5.0f)     /* 目标绝对值小于它不闭环（直接开环给最低速），避免 PI 追不到目标来回抖 */
#define SPD_KP             (0.05f)    /* 速度误差(mm/s) -> 逻辑单位 */
#define SPD_KI             (0.002f)   /* 积分系数（每 20ms 累加一次，原 0.001）*/
#define SPD_I_MAX          (6.0f)     /* 积分限幅（原 20，太大导致反向要几秒才恢复）*/

/* ---------- 左右轮地面速度微调（补偿轮径 / 机械差异）----------
 * 1.000 = 不补偿。
 * 如果车向右偏（左轮走得更远），把 SPD_TRIM_L 调小（例如 0.996）；
 * 如果车向左偏，把 SPD_TRIM_R 调小。
 * 标定方法见注释末尾的公式。 */
#define SPD_TRIM_L         (1.000f)
#define SPD_TRIM_R         (1.000f)

/* ================= 舵机 CCR（已实测标定） ================= */
/* 舵机 PWM: 500 .. 2500 对应 0..180 度（1us 一步）*/
#define SERVO_CAM_CCR_0DEG    (1252u)   /* 指令 0 度 = 水平（整体平移 10 度后的新零点）*/ 
#define SERVO_CAM_CCR_80DEG   (1872u)  /* 参考点：与 0 度一起构成 7.75us/度（80 度 = 87 度旧编号）*/

/* 相机俯角量程映射：上位机指令 0~78 度 线性放大到 实际 0~84 度 */
#define CTRL_CAM_IN_MAX       (78)     /* 上位机（香橙派）指令量程 */
#define CTRL_CAM_OUT_MAX      (84)     /* 实际舵机角度量程（按比例放大）*/
#define SERVO_GRAB_OPEN_CCR   (1022u)  /* 夹爪开：47 度（实测张开限位，1 度 = 11.1us）*/
#define SERVO_GRAB_CLOSE_CCR  (555u)  /* 夹爪关紧（= 手动 G5，实测最紧位置）*/

/* 关夹爪后全力保持多久，之后停信号让舵机自由（避免长时间堵转发烫）*/
#define GRIP_CLOSE_HOLD_MS    (300u)

/* ================= 调试观察结构体 =================
 * 全部集中在一个全局 volatile 结构体里，方便调试器 Live Watch。
 * 在 VS Code 的"监视"面板加表达式  g_dbg  即可一屏看全部。 */
typedef struct
{
    int16_t  x_px;        /* PC 发来的横向像素差 */
    int16_t  y_px;        /* PC 发来的纵向像素差 */
    uint8_t  grab;        /* 0 = 开，1 = 关 */
    int8_t   cam;         /* -20 ~ 80 度（负 = 抬头）*/

    float    v;           /* 实际前进分量 -100 ~ 100 */
    float    w;           /* 实际转向分量 */
    uint8_t  state;       /* 0=IDLE 1=TRACK 2=TURN 3=MOVE */

    float    tgt_l;       /* 左轮目标速度 mm/s（速度环设定值）*/
    float    tgt_r;       /* 右轮目标速度 mm/s */

    float    spd_l;       /* 左轮速度 mm/s */
    float    spd_r;       /* 右轮速度 mm/s */
    int32_t  total_l;     /* 左轮累计计数 */
    int32_t  total_r;     /* 右轮累计计数 */
    float    yaw;         /* 航向角（度）*/
    float    turn_err;    /* 定角转向的剩余误差（度），只在 st=2 时有效 */
    float    turn_tgt;    /* 定角转向的目标航向（度）*/

    int32_t  move_done_mm;/* 本次直行已走 mm（MOVE 期间有效）*/
    int32_t  move_tgt_mm; /* 本次直行目标 mm */
    int16_t  hold_w;      /* 直行航向修正量 x10（H= 调试字段）*/
    int16_t  wz10;        /* 角速度 x10（Rz= 调试字段，度/秒）*/
    int16_t  bal_ccr;     /* 差速闭环修正量（CCR，B= 调试字段）*/
    uint8_t  pivot;       /* 1 = 当前走原地转档（P= 调试字段）*/
    int16_t  ccr_l;       /* 左轮实际 CCR（CL= 调试字段）*/
    int16_t  ccr_r;       /* 右轮实际 CCR（CR= 调试字段）*/

    uint16_t cam_ccr;     /* 相机舵机当前 CCR（us）*/
    uint16_t grab_ccr;    /* 夹爪舵机当前 CCR（us）*/

    uint32_t rx_cnt;      /* 累计收到的有效帧数 */
} DBG_Type;

extern volatile DBG_Type g_dbg;

void Control_Init(void);

/* 必须在 TIM2 的 20ms 中断里调用 */
void Control_Update(void);


/* 定角转向运行时可调（串口 UK/UD/UW/UT）*/
void Control_SetTurnKp(float v);
void Control_SetTurnKd(float v);
void Control_SetTurnMaxW(float v);
void Control_SetTurnTol(float v);

/* 直行航向保持（陀螺仪）*/
void Control_SetHoldKp(float v);
void Control_SetHoldKd(float v);
void Control_SetHoldMaxW(float v);

/* 串口 G<deg>：手动把夹爪舵机打到指定角度（0~180），用于找机械限位 */
void Control_SetGrabAngle(uint8_t deg);

/* 立即停车并回到 IDLE */
void Control_Stop(void);


/* ---- 盲动作参数运行时调整（USART3 ASCII）----
 *   DV<n>   直行末段减速 mm/s^2（200~6000），越大停得越急越准
 *   VA<n>   起步斜坡 x10（0.2~5.0 单位/拍），越大起步越猛 */
void Control_SetMoveDecel(float mmps2);
void Control_SetVRamp(float step);

/* 速度环入口：输入两轮逻辑速度 -100~100，内部闭环后写 PWM。
   主循环 / 中断里都可以调；耗时约 3us */
void Control_SetWheelSpeed(float left, float right);

/* 运行时调视觉增益（默认值来自 CTRL_KP_X / CTRL_KP_Y）*/
void Control_SetKpX(float kp);
void Control_SetKpY(float kp);
void Control_GetKp(float *kp_x, float *kp_y);

/* ---- 运行时可调参数（USART3 ASCII 命令） ----
 *   PD<px>      已对准死区（像素）
 *   TK<n/1000>  角度误差 -> 转向量（比例）
 *   TD<n/1000>  角速度阻尼
 *   TW<n/10>    转向速度上限
 *   TT<n/10>    停转容差（度）*/
void Control_SetPixDead(float v);
void Control_SetPixDeadY(float v);
void Control_SetTrkKp(float v);
void Control_SetTrkKd(float v);
void Control_SetTrkMaxW(float v);
void Control_SetTrkTol(float v);

#ifdef __cplusplus
}
#endif

#endif /* __CONTROL_H */
