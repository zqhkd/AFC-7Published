/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCTestCorrObs.h
 * 描    述 ： AFC-7 M33 速率稳定层函数正确性观察值基础设施（轻量、常开、GDB 直读）
 *           —— 仅增加观测逻辑，不修改任何业务数据流。
 * 版    本 ： V1.00.261030
 *
 * 【使用契约】
 *   1. 总开关 AFC7_DIAG_CORRECTNESS_OBS：不定义即整体被预处理器移除，零开销。
 *   2. obs_corr[] 为 volatile 全局数组，防编译器优化删除；稳定运行后经 GDB 读取，
 *      把「enum 编号 + 物理含义」交给 AI 即可判定函数正确性。
 *   3. 索引用「自然数组编号」enum：0 起为各观察点编号，末尾 OBS_IDX_COUNT 为数组大小，
 *      后续新增观察点只需在 OBS_IDX_COUNT 之前追加一行，obs_corr[] 自动扩容。
 *****************************************************************************/
#ifndef __AFC_TEST_CORR_OBS_H__
#define __AFC_TEST_CORR_OBS_H__

#include <stdint.h>

/* =========================================================================
 * 正确性观察总开关：定义 AFC7_DIAG_CORRECTNESS_OBS 启用整组正确性观测。
 * 稳定飞行版本注释掉下面一行即可整体零足迹（obs_corr / s_flyTrace /
 * s_rateCtrlObs 符号随之消失，所有写入被预处理器移除）。
 * ========================================================================= */
#define AFC7_DIAG_CORRECTNESS_OBS

/* =========================================================================
 * 静态台架方向测试临时开关：AFC7_FLYALG_DIRECTION_TEST
 *   定义后速率环 ki 强制置 0（I 项恒 0），纯 P/D 判方向。台架被固定转不动，
 *   I 项必然饱和（ITERM→400/320），会污染「四路同步/各轴差速」判据。
 *   仅用于无桨/拔信号线的台架方向测试，测完注释本宏即可；AFCRateStabLayer.c 里的
 *   #ifdef/#else/#endif 结构保留，复测时取消本宏注释即可重新生效。
 *   生产固件不定义本宏 = 零影响。
 * ========================================================================= */
/* #define AFC7_FLYALG_DIRECTION_TEST */   /* 方向测试 A~E 已全通过，已关闭（复测时取消注释） */

/* =========================================================================
 * 分模块子开关：在总开关开启前提下，注释掉某行即单独关闭该模块的观测写入。
 *   - obs_corr[] 数组容量（OBS_IDX_COUNT）不变，被关闭模块对应的 slot 恒为 0；
 *   - s_flyTrace 属于 AFC7_OBS_FLY_TRACE，单独关闭即连同 ≈28KB 缓冲一起移除；
 *   - s_rateCtrlObs 为速率层「原始」观测数组，仅随总开关整体开关，不做子模块拆分
 *     （RateCtrlObsRecord 会读它，避免子开关互相耦合）。
 * ========================================================================= */
#define AFC7_OBS_IMU_ARB        /* IMU 读取/双余度仲裁/滤波 NaN 计数 (LOOP_CNT/42688/20602/ARB_*/FILTER_NAN) */
#define AFC7_OBS_BARO           /* 气压计 DPS310 读取计数 (READ_OK/READ_FAIL/STALL) */
#define AFC7_OBS_RATE_LOOP      /* 角速率回路：PID 三项 + 三通道指令/反馈 + axisOutNorm + 运行/门控计数 */
#define AFC7_OBS_MIXER          /* 混控回路：motorOutNorm[0..11] */
#define AFC7_OBS_ATT_LOOP       /* 姿态角回路：姿态反馈(roll/pitch/yaw) + 目标姿态 */
#define AFC7_OBS_RC_PROC        /* 遥控指令处理：四通道标校后 us */
#define AFC7_OBS_FLYMODE_ARM    /* 飞行模式/解锁/电机安控/基准推力 */
#define AFC7_OBS_FLY_TRACE      /* 飞行算法时间历程缓冲 s_flyTrace[512]（≈28KB） */
#define AFC7_OBS_MODE_TRACE     /* 联调仲裁时间历程缓冲 s_modeTrace[1024]（10Hz，≈12KB） */

#ifdef AFC7_DIAG_CORRECTNESS_OBS

/* ======================= 正确性观察值索引（自然数组编号） ======================= */
typedef enum {
    OBS_IDX_LOOP_CNT = 0,       /* 速率稳定层循环计数        : 验证 2kHz 调度频率 */
    OBS_IDX_42688_READ_OK,      /* ICM42688 读成功计数 : 应随环数递增 */
    OBS_IDX_42688_READ_FAIL,    /* ICM42688 读失败计数 : 应恒为 0 */
    OBS_IDX_20602_READ_OK,      /* ICM20602 读成功计数 */
    OBS_IDX_20602_READ_FAIL,    /* ICM20602 读失败计数 : 应恒为 0 */
    OBS_IDX_ARB_RESULT,         /* 仲裁结果            : 期望 FUSED=0 */
    OBS_IDX_ARB_HOLD_CNT,       /* 仲裁 HOLD 累计      : 应小，>10 触发硬件错误 */
    OBS_IDX_CALIB_PHASE,        /* 标校阶段            : 期望 ARMED */
    OBS_IDX_IMU_FAULT_MASK,     /* 惯组故障掩码        : 应恒为 0 */
    OBS_IDX_42688_STALL_CNT,    /* 42688 原始数据停滞  : 相邻帧 SPI 字节全同，应≈0 */
    OBS_IDX_20602_STALL_CNT,    /* 20602 原始数据停滞  : 应≈0 */
    OBS_IDX_DPS310_READ_OK,     /* DPS310 读成功计数  : 20Hz 时约 20/s 递增 */
    OBS_IDX_DPS310_READ_FAIL,   /* DPS310 读失败计数  : 应恒为 0 */
    OBS_IDX_DPS310_STALL_CNT,   /* DPS310 原始数据停滞: 相邻帧 6 字节全同，应≈0 */
    OBS_IDX_ARB_GYRO_DIV,       /* 仲裁双路陀螺分歧平方距离 (rad/s)²（IEEE-754 float 位模式） */
    OBS_IDX_ARB_ACC_DIV,        /* 仲裁双路加计分歧平方距离 (m/s²)²（IEEE-754 float 位模式） */
    OBS_IDX_ARB_SELECTED_SRC,   /* 仲裁锁定源 0/1/2（0=融合 1=主42688 2=备20602） */
    OBS_IDX_ARB_FAULT_CNT,      /* 仲裁连续分歧帧计数（达 faultConfirmCount 进入锁定） */
    OBS_IDX_ARB_STABLE_CNT,     /* 仲裁连续一致帧计数（达 faultReentryCount 重融合） */
    OBS_IDX_42688_FILTER_NAN_CNT, /* 42688 滤波输出 NaN/Inf 计数 : 应恒为 0 (滤波系数发散) */
    OBS_IDX_20602_FILTER_NAN_CNT, /* 20602 滤波输出 NaN/Inf 计数 : 应恒为 0 */
    /* -- 角速度闭环（AfcRateStabLayerRun）正确性观察点：float 值按 IEEE-754 位模式存 uint32 -- */
    OBS_IDX_RATE_RUN_CNT,       /* 速率环调用计数        : 应随 2kHz 环数递增（= s_rateCtrlObs[4]） */
    OBS_IDX_RATE_GATED_CNT,     /* 速率环门控分支计数    : 解锁前持续增长，解锁后停止（= s_rateCtrlObs[6]） */
    OBS_IDX_RATE_PTERM_R,       /* P 项 Roll  (float 位模式) */
    OBS_IDX_RATE_PTERM_P,       /* P 项 Pitch */
    OBS_IDX_RATE_PTERM_Y,       /* P 项 Yaw */
    OBS_IDX_RATE_ITERM_R,       /* I 项 Roll */
    OBS_IDX_RATE_ITERM_P,
    OBS_IDX_RATE_ITERM_Y,
    OBS_IDX_RATE_DTERM_R,       /* D 项 Roll */
    OBS_IDX_RATE_DTERM_P,
    OBS_IDX_RATE_DTERM_Y,
    OBS_IDX_RATE_AXIS_R,        /* 三轴控制量 axisOutNorm Roll */
    OBS_IDX_RATE_AXIS_P,
    OBS_IDX_RATE_AXIS_Y,
    OBS_IDX_RATE_MOTOR0,        /* 混控输出 motorOutNorm[0..11] */
    OBS_IDX_RATE_MOTOR1,
    OBS_IDX_RATE_MOTOR2,
    OBS_IDX_RATE_MOTOR3,
    OBS_IDX_RATE_MOTOR4,
    OBS_IDX_RATE_MOTOR5,
    OBS_IDX_RATE_MOTOR6,
    OBS_IDX_RATE_MOTOR7,
    OBS_IDX_RATE_MOTOR8,
    OBS_IDX_RATE_MOTOR9,
    OBS_IDX_RATE_MOTOR10,
    OBS_IDX_RATE_MOTOR11,
    OBS_IDX_RATE_CMD_R,         /* 期望角速率 rateSpDegS Roll */
    OBS_IDX_RATE_CMD_P,
    OBS_IDX_RATE_CMD_Y,
    OBS_IDX_RATE_GYRO_R,        /* 反馈角速率 gyroMeasDegS Roll */
    OBS_IDX_RATE_GYRO_P,
    OBS_IDX_RATE_GYRO_Y,
    /* -- 飞行算法全链路（RC → 运动控制层 → 速率层）观测：RC 输入 + 运动控制层中间量，
     *    由 50Hz 慢环（AfcMotionCtrlLayerStepSlow）更新；速率层半链（三通道指令/PID/混控/电机）
     *    由 2kHz ISR 更新（见 OBS_IDX_RATE_*）。float 值按 IEEE-754 位模式存 uint32 -- */
    OBS_IDX_RC_ROLL_US,        /* 遥控 Roll 杆（标校后 canonical us：中位1500/满杆1000~2000） */
    OBS_IDX_RC_PITCH_US,       /* 遥控 Pitch 杆（canonical us） */
    OBS_IDX_RC_THROTTLE_US,    /* 遥控油门杆（canonical us） */
    OBS_IDX_RC_YAW_US,         /* 遥控 Yaw 杆（canonical us） */
    OBS_IDX_MC_ATT_ROLL,       /* 姿态反馈 rollDeg（float 位模式，FRD 右滚为正） */
    OBS_IDX_MC_ATT_PITCH,      /* 姿态反馈 pitchDeg（抬头为正） */
    OBS_IDX_MC_ATT_YAW,        /* 姿态反馈 yawDeg（右转为正） */
    OBS_IDX_MC_TGT_ROLL,       /* 目标姿态 targetAttDeg[0]（float 位模式，慢环按模式解算） */
    OBS_IDX_MC_TGT_PITCH,      /* 目标姿态 targetAttDeg[1] */
    OBS_IDX_MC_TGT_YAW,        /* 目标姿态 targetAttDeg[2]（= 目标航向 targetYawDeg） */
    OBS_IDX_MC_THRUST,         /* 基准推力 thrustSpNorm（float 位模式，[0,1]） */
    OBS_IDX_MC_FLYMODE,        /* 当前飞行模式 u8FlyMode（EAfc7FlyMode） */
    OBS_IDX_MC_ARMED,          /* 解锁状态 bArmed（0/1） */
    OBS_IDX_MC_MOTOR_SAFE,     /* 电机安控 bMotorSafe（0=电调断电/1=上电，CH5 SG） */
    /* -- 联调仲裁观测（A35+QGC ↔ RC 控制权，50Hz 慢环更新） -- */
    OBS_IDX_RC_SE_US,          /* CH6 SE 模式开关（canonical us：<1300低/1300~1700中/>1700高） */
    OBS_IDX_RC_SB_US,          /* CH7 SB 任务阶段开关（canonical us） */
    OBS_IDX_RC_SC_US,          /* CH8 SC 返航开关（canonical us） */
    OBS_IDX_NAVCMD_FLYMODE,    /* QGC 下发 u8FlyCtrlMode（0xFF=NONE） */
    OBS_IDX_NAVCMD_ARMCMD,     /* QGC 下发 u8ArmCmd（0/1/2） */
    OBS_IDX_NAVCMD_SEQ,        /* QGC 指令流水号 u32CmdSeq */
    OBS_IDX_RC_LINK_STATE,     /* RC 链路状态：0=从未连接 1=在位有效 2=失控 3=丢帧停滞 */
    OBS_IDX_RC_SE_NOTINIT,     /* CH6 SE 开机未回低档锁存：0=已见低档 1=未初始化 */
    OBS_IDX_COUNT               /* ← 数组大小（勿删，置于末尾） */
} EObsIdx_t;

/* 正确性观察值数组（定义于 AFCTask.c，仅此一份；volatile 防优化删除） */
extern volatile uint32_t obs_corr[OBS_IDX_COUNT];

/* =========================================================================
 * 驱动级排故场景观测（按测试场景单列）：
 * 每个排故场景一个独立开关 + 一个独立 volatile 数组，GDB 一个 Watch 看全该场景。
 * 场景开关仅在总开关 AFC7_DIAG_CORRECTNESS_OBS 开启时生效；注释某场景开关=单独关闭
 * 该场景，注释总开关=连同控制观测 obs_corr 与全部场景一并整体零足迹移除。
 * ========================================================================= */
#define AFC7_OBS_SCEN_RC_UART    /* RC UART 风暴排故：ISR进入/IDLE/PE/FE/ORE/字节累计 */
#define AFC7_OBS_SCEN_GPS_UART   /* GPS UART6 排故：ISR进入/字节累计 */
#define AFC7_OBS_SCEN_MTF02      /* 光流 UART4 排故：ISR进入/字节/有效帧/校验错误 */
#define AFC7_OBS_SCEN_MOTOR      /* 电机/DShot 排故：落盘次数/初始化失败/已发帧 */
#define AFC7_OBS_SCEN_CLK        /* 时钟配置排故：SPI/TIM 时钟源与频率快照 */
#define AFC7_OBS_SCEN_SENSCAP    /* SensCap 调度停摆：间隔峰值/停摆次数 */
#define AFC7_OBS_SCEN_ARM        /* 解锁链路诊断：四轴标校后/手势/预检/推力位模式 */
#define AFC7_OBS_SCEN_MIDLOOP    /* 中环状态：地面/解锁/着陆/指令序号/飞行模式 */

#ifdef AFC7_OBS_SCEN_RC_UART
extern volatile uint32_t g_rcIsrCnt;       /* ISR 进入次数（正常 ~100/s，风暴则上万） */
extern volatile uint32_t g_rcIdleCnt;      /* IDLE 检测次数（正常 ≈ 帧率 ~100/s） */
extern volatile uint32_t g_rcErrPe;        /* 校验错误 PE 累计 */
extern volatile uint32_t g_rcErrFe;        /* 帧错误 FE 累计 */
extern volatile uint32_t g_rcErrOre;       /* 溢出 ORE 累计 */
extern volatile uint32_t g_rcByteCnt;      /* DMA 累计接收字节数 */
extern volatile uint8_t  g_RcDbgRaw[64];   /* 最近一帧原始字节 */
extern volatile uint16_t g_RcDbgRawLen;    /* 最近一帧字节数 */
#endif
#ifdef AFC7_OBS_SCEN_GPS_UART
extern volatile uint32_t g_gpsIsrCnt;      /* USART6 IDLE 中断进入次数 */
extern volatile uint32_t g_gpsByteCnt;     /* DMA 累计接收字节数 */
extern volatile uint8_t  g_GpsDbgRaw[128]; /* 最近一次突发前 128 字节原始 NMEA */
extern volatile uint16_t g_GpsDbgRawLen;   /* 最近一次突发字节数 */
#endif
#ifdef AFC7_OBS_SCEN_MTF02
extern volatile uint32_t g_mtf02IsrCnt;    /* UART4 IDLE 中断进入次数 */
extern volatile uint32_t g_mtf02ByteCnt;   /* DMA 累计接收字节数 */
extern volatile uint32_t g_mtf02FrameCnt;  /* 有效帧累计 */
extern volatile uint32_t g_mtf02ChkErrCnt; /* 校验/溢出错误累计 */
extern volatile uint8_t  g_mtf02DbgRaw[64]; /* 最近一帧原始字节 */
extern volatile uint16_t g_mtf02DbgRawLen;  /* 最近一帧字节数 */
#endif
#ifdef AFC7_OBS_SCEN_MOTOR
extern volatile uint32_t g_motorSendCnt;   /* setMotorVal 落盘次数 */
extern volatile uint32_t g_initMotorFailCnt; /* initMotor 失败累计 */
extern volatile uint32_t g_dshotIrqCnt;    /* DShot 已发帧计数 */
#endif
#ifdef AFC7_OBS_SCEN_CLK
extern volatile uint32_t obs_clk[11];      /* 时钟源/频率快照（详见 AFCTask.c ClkObsRecord） */
#endif
#ifdef AFC7_OBS_SCEN_SENSCAP
extern volatile uint32_t g_sensCapMaxGapUs; /* SensCap 调度间隔峰值 us */
extern volatile uint32_t g_sensCapStallCnt; /* 停摆次数 */
#endif
#ifdef AFC7_OBS_SCEN_ARM
extern volatile uint32_t s_armDiagObs[9];  /* 解锁链路诊断（详见 AFCMotionCtrlLayer.c） */
#endif
#ifdef AFC7_OBS_SCEN_MIDLOOP
extern volatile uint32_t s_midLoopObs[8];  /* 中环状态（详见 AFCMotionCtrlLayer.c） */
#endif

#ifdef AFC7_OBS_FLY_TRACE
/* ===================== 飞行算法全链路时间历程缓冲（50Hz 降采样） =====================
 * 目的：中断停止时 obs_corr 只有单时刻快照，本缓冲补「时间历程」以判动态方向/瞬态。
 *   - 线性缓冲 + 解锁上升沿清零：一次解锁 = 一个测试窗口，s_flyTraceW 满 LEN 后停止覆盖；
 *   - 写方：2kHz 速率层 ISR 每 AFC7_FLY_TRACE_DIV 拍写一拍（40 → 名义 50Hz，20ms/样本）；
 *   - 读方：GDB 直读 `p s_flyTraceW`（已写样本数）、`p s_flyTrace[0]@s_flyTraceW`（时间序历史）。
 *   - 体积：LEN × sizeof(TFlyTraceSample) = 512 × 56B ≈ 28KB（仅 AFC7_OBS_FLY_TRACE 开启时占用）。 */
#define AFC7_FLY_TRACE_LEN   512U
#define AFC7_FLY_TRACE_DIV   40U
typedef struct {
    float rateSpDegS[3];    /* 三通道指令（期望角速率 deg/s） */
    float gyroMeasDegS[3];  /* 反馈角速率（deg/s，晃动姿态测试的扰动输入） */
    float axisOutNorm[3];   /* 混控指令（三轴控制量 [-0.5,0.5]） */
    float motorOutNorm[4];  /* 电机转速指令 M1~M4（归一化油门 [0,1]） */
    float thrustSpNorm;     /* 基准推力 [0,1] */
} TFlyTraceSample;
extern volatile TFlyTraceSample s_flyTrace[AFC7_FLY_TRACE_LEN];
extern volatile uint32_t        s_flyTraceW;   /* 已写样本数（解锁沿清零，满 LEN 停止） */
#endif /* AFC7_OBS_FLY_TRACE */

#ifdef AFC7_OBS_MODE_TRACE
/* ===================== 联调仲裁时间历程缓冲（10Hz 降采样） =====================
 * 目的：联调仲裁（RC↔QGC 控制权）是离散稳态，单时刻快照只能看一个状态；本缓冲记录
 *   「一次上电 = 一个窗口」内控制权状态的时间演变，供「一次性多操作」场景判定
 *   （仿 s_flyTrace，但记仲裁状态而非速率/混控）。
 *   - 线性缓冲 + 上电清零（AfcMotionCtrlLayerInit 后从 0 起），满 LEN 停止覆盖；
 *   - 写方：50Hz 慢环每 AFC7_MODE_TRACE_DIV(=5) 拍写一拍 → 10Hz，0.1s/样本；
 *   - 读方：GDB 直读 `p s_modeTraceW`（已写样本数）、`p s_modeTrace[0]@s_modeTraceW`（时间序）。
 *   - 体积：LEN × sizeof(TModeTraceSample) = 1024 × 12B ≈ 12KB。 */
#define AFC7_MODE_TRACE_LEN   1024U   /* 样本数（10Hz × 1024 = 102.4s 窗口） */
#define AFC7_MODE_TRACE_DIV   5U      /* 50Hz 慢环每 5 拍写一拍 → 10Hz */
typedef struct {
    uint8_t  u8FlyMode;      /* 仲裁后当前模式 EAfc7FlyMode */
    uint8_t  u8RcLinkState;  /* 0=从未连接 1=在位有效 2=失控 3=丢帧停滞 */
    uint8_t  u8SeNotInit;    /* CH6 SE 开机未回低档锁存 0/1 */
    uint8_t  u8Armed;        /* 解锁态 0/1 */
    uint8_t  u8NavCmdMode;   /* QGC 下发 u8FlyCtrlMode（0xFF=NONE） */
    uint8_t  u8Reserved;     /* 补齐 12B */
    uint16_t seUs, sbUs, scUs; /* CH6/7/8 开关档 canonical us */
} TModeTraceSample;   /* 12B */
extern volatile TModeTraceSample s_modeTrace[AFC7_MODE_TRACE_LEN];
extern volatile uint32_t         s_modeTraceW;   /* 已写样本数（上电清零，满 LEN 停止） */
#endif /* AFC7_OBS_MODE_TRACE */

#endif /* AFC7_DIAG_CORRECTNESS_OBS */

#endif /* __AFC_TEST_CORR_OBS_H__ */
