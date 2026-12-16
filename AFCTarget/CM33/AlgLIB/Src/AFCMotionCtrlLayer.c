/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCMotionCtrlLayer.c
 * 描    述 ： AFC-7 M33 运动控制层实现（BF 姿态角 P + AFC-6 位置/定高串级 + 状态机）
 * 版    本 ： V1.00.261102
 *
 * 算法组合（详见 AFC7DesignReport.md §6.4）：
 *   - 姿态估计：加速度计 + 陀螺互补滤波（FRD 系，输出 deg）
 *   - 姿态环：Betaflight Angle P（角度误差 → 期望角速率 deg/s，含 ±180° 航向环绕）
 *   - 定高串级：AFC-6 alt_control 同源（位置→速度 sqrt 平滑 → 速度 PID → 加速度 PI → 油门，
 *               含倾角油门补偿 angle_boost）
 *   - 水平位置/速度环：AFC-6 位置 P → 速度 → 倾角（GPS/光流未接入前目标倾角归零）
 *   - 飞行状态机：地面检测 / 解锁 / 着陆判断
 *
 * 单位铁律：deg / deg/s / m / m/s / m/s² / 推力 [0,1]。
 * 线程铁律：本模块仅运行于 FreeRTOS 任务上下文，绝不进入 2kHz ISR，绝不调用 HAL_Delay。
 *****************************************************************************/
#include "AFCMotionCtrlLayer.h"
#include "AFCRateStabCmd.h"
#include "Afc6CfEstimator.h"    /* 首飞互补滤波估计器（统一导航状态唯一生产者） */
#include "AFCArming.h"         /* 解锁/上锁仲裁（唯一解锁状态真源） */
#include "MemsImuCalib.h"      /* MemsImuCalibGetPhase —— 解锁门控：陀螺标校须 ARMING 收敛 */
#include "AFCRcCom.h"          /* g_bUsedOfRc / g_bRcFailsafe —— RC 失控时模式分派回退安全默认 */
#include <math.h>
#include <string.h>

#define GRAVITY_MSS  9.80665f
#ifndef RAD_TO_DEG
#define RAD_TO_DEG   57.295779513f   /* AFCGlobalDef.h 亦定义，此处 #ifndef 防重定义警告 */
#endif
#define DEG_TO_RAD   0.01745329252f

static inline float ClampFloat(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* 航向角误差环绕至 [-180, +180] deg */
static inline float Wrap180(float angDeg) {
    while (angDeg >  180.0f) angDeg -= 360.0f;
    while (angDeg < -180.0f) angDeg += 360.0f;
    return angDeg;
}

/* ============================ 本地参数与状态实例 ============================ */
static TAfcMotionCtrlParam s_param;
static TAfcMotionCtrlState s_state;
static bool             s_initialized = false;
static bool             s_rcArmPending = false;   /* RC 外八字解锁请求锁存（跨陀螺标校窗口保持） */

/* 上电水平静置检查（对齐 AFC-6 level_space_check / System_Init_Status）：
 * 加计模长≈g（无振动/自由落体）+ 水平分量小（小倾角）+ 静止（|ω|<0.1rad/s），
 * 连续 AFC7_LEVEL_INIT_STEPS 拍判初始化完成，作为解锁门控条件之一。 */
static uint16_t s_levelReadyCount = 0;
#define AFC7_LEVEL_INIT_STEPS  130U   /* 50Hz 下 130 拍 ≈ 2.6s（AFC-6 同款阈值） */
#define AFC7_ARM_MAX_TILT_RAD  0.35f  /* 解锁初始倾角上限 ≈20° */

/* GDB 观测数组 (0:runCnt 1:ground 2:armed 3:landComplete 4:navCmdSeq 5:armCmd 6:flyMode 7:rcArmPending) */
volatile uint32_t s_midLoopObs[8] = { 0 };

/* ============================ 姿态/高度估计已下沉至统一估计器 ============================
 * 原 AttitudeEstimate（陀螺+加计姿态 CF）与 AltitudeEstimate（气压+加计高度 CF）
 * 已迁移到 AlgLIB/Src/Afc6CfEstimator.c（IAfcNavEstimator 实现），本模块不再做任何
 * 融合估计，只消费估计器输出的统一导航状态 TNavStateBus。详见决策 3（估计器/控制器解耦）。
 * ============================================================================ */

/* ============================ 插槽 2 实现：Betaflight 姿态环（纯 P） ============================ */
static void BfAttitudeAngleCtrl_Step(const float eulerSpDeg[3], const float eulerMeasDeg[3],
                                     float yawRateFeedforwardDegS,
                                     const float angleKp[3], const float maxRateDegS[3],
                                     float rateSpOutDegS[3])
{
    /* Roll & Pitch 角度误差 -> 期望角速度 (deg/s) */
    for (int i = 0; i < 2; ++i) {
        float angErr = eulerSpDeg[i] - eulerMeasDeg[i];
        rateSpOutDegS[i] = ClampFloat(angleKp[i] * angErr, -maxRateDegS[i], maxRateDegS[i]);
    }
    /* Yaw 航向角误差（含 ±180° 环绕处理）+ 偏航角速度前馈 */
    float yawErr = Wrap180(eulerSpDeg[2] - eulerMeasDeg[2]);
    rateSpOutDegS[2] = ClampFloat(angleKp[2] * yawErr + yawRateFeedforwardDegS,
                                  -maxRateDegS[2], maxRateDegS[2]);
}

/* ============================ 插槽 2 实现：AFC-6 定高串级（sqrt 平滑 + 速度前馈） ============================ */
/* 返回归一化油门增量（相对 hoverThrottle 的修正量，[-1,1] 内）。 */
static float AltitudeCascadeStep(float altErrorM, float velZMps, float accZUp, float dt)
{
    /* 1. 位置环：sqrt 非线性距离-速度平滑（AFC-6/ArduPilot 同源，抑制大误差时的速度突变） */
    float velTarget;
    float linearDistance = s_param.accelMaxMss / (2.0f * s_param.altPosKp * s_param.altPosKp);
    if (altErrorM > 2.0f * linearDistance) {
        velTarget = sqrtf(2.0f * s_param.accelMaxMss * (altErrorM - linearDistance));
    } else if (altErrorM < -2.0f * linearDistance) {
        velTarget = -sqrtf(2.0f * s_param.accelMaxMss * (-altErrorM - linearDistance));
    } else {
        velTarget = s_param.altPosKp * altErrorM;
    }
    velTarget = ClampFloat(velTarget, -s_param.velMaxMps, s_param.velMaxMps);

    /* 2. 速度环 PID：速度误差 → 期望加速度（含速度前馈） */
    float velError = velTarget - velZMps;
    s_state.velZInteg += s_param.altVelKi * velError * dt;
    s_state.velZInteg  = ClampFloat(s_state.velZInteg, -1.0f, 1.0f);
    float accelTarget = s_param.altVelKp * velError + s_state.velZInteg
                      - s_param.altVelKd * accZUp;   /* 微分基于实测垂直加速度（抑制超调） */

    /* 3. 加速度环 PI：加速度误差 → 油门增量 */
    float accelError = accelTarget - accZUp;
    s_state.accZInteg += s_param.altAccKi * accelError * dt;
    s_state.accZInteg  = ClampFloat(s_state.accZInteg, -0.5f, 0.5f);
    float throttleDelta = s_param.altAccKp * accelError + s_state.accZInteg;

    return ClampFloat(throttleDelta, -0.5f, 0.5f);
}

/* ============================ 倾角油门补偿 angle_boost ============================ */
static inline float AngleBoost(float rollDeg, float pitchDeg)
{
    float cosRoll  = cosf(rollDeg  * DEG_TO_RAD);
    float cosPitch = cosf(pitchDeg * DEG_TO_RAD);
    float denom = cosRoll * cosPitch;
    return (denom > 0.25f) ? (1.0f / denom) : 4.0f;   /* 防除零/过大补偿 */
}

/* ============================ 初始化 ============================ */
void AfcMotionCtrlLayerInit(void)
{
    /* 安全缺省参数（实飞前按机架整定，可经 SHM 分区 7 覆盖） */
    s_param.angleKp[0] = 4.5f; s_param.angleKp[1] = 4.5f; s_param.angleKp[2] = 4.0f;
    s_param.maxRateDegS[0] = 180.0f; s_param.maxRateDegS[1] = 180.0f; s_param.maxRateDegS[2] = 120.0f;

    s_param.altPosKp  = 0.5f;
    s_param.altVelKp  = 1.2f;
    s_param.altVelKi  = 0.2f;
    s_param.altVelKd  = 0.1f;
    s_param.altAccKp  = 0.6f;
    s_param.altAccKi  = 0.3f;
    s_param.accelMaxMss = 1.5f;
    s_param.velMaxMps   = 2.0f;

    s_param.posKp     = 0.5f;
    s_param.velKp     = 5.0f;    /* deg/(m/s) */
    s_param.maxTiltDeg = 25.0f;

    s_param.gyroTrust = 0.98f;
    s_param.hoverThrottle = 0.45f;
    s_param.landAltThreshM = 0.3f;
    s_param.landVelThreshMps = 0.2f;
    s_param.groundAccelTolMss = 1.0f;

    memset(&s_state, 0, sizeof(s_state));
    s_state.u8FlyMode     = AFC7_FLYMODE_STABILIZE;   /* 缺省自稳（RC 未就绪时安全默认） */
    s_state.bLandComplete = true;   /* 上电即地面怠速态 */
    s_state.targetYawDeg  = 0.0f;
    s_state.targetAltM    = 0.0f;
    AfcArmingInit();                /* 解锁状态真源：上电强制未解锁 */
    s_rcArmPending = false;         /* RC 解锁锁存复位（与解锁态同生命周期，上电强制清除） */
    g_Afc6CfEstimator.init();       /* 首飞互补滤波估计器初始化 */
    s_initialized = true;
}

/* ============================ 解锁/上锁边沿副作用 ============================ */
static void ProcessArmEvent(EAfcArmEvt evt)
{
    if (evt == AFC_ARM_EVT_ARMED) {
        /* 解锁瞬间：导航解算重置 + 锁定当前高度/航向为悬停目标 + 复位积分
         * （对齐 AFC-6 Armed_Enable_Done：先重置再锁定，估计器从当前水平姿态快速重收敛） */
        g_Afc6CfEstimator.reset();            /* 导航解算重置：航向/水平速度位置死算、CF 状态清零 */
        Afc6CfEstimatorSetFastGround(false);  /* 切正常模式：慢增益抗振动（对齐 dcm_fast_ground_gains=false） */
        s_state.bLandComplete = false;
        s_state.targetAltM    = s_state.altM;
        s_state.targetYawDeg  = s_state.yawDeg;
        s_state.velZInteg     = 0.0f;
        s_state.accZInteg     = 0.0f;
    } else if (evt == AFC_ARM_EVT_DISARMED) {
        Afc6CfEstimatorSetFastGround(true);   /* 回到地面快速收敛模式（对齐 dcm_fast_ground_gains=true） */
        s_state.bLandComplete = true;
        s_state.velZInteg     = 0.0f;
        s_state.accZInteg     = 0.0f;
    }
}

/* ============================ 地面/着陆检测 ============================ */
static void GroundLandDetect(float accNorm)
{
    /* 地面检测：加速度模长接近 g（无振动） */
    bool ground = (fabsf(accNorm - GRAVITY_MSS) < s_param.groundAccelTolMss);
    s_state.bGround = ground;

    /* 着陆判断：已解锁、贴近地面、垂直速度小 → 判定着陆完成；再次离地则清除 */
    if (s_state.bArmed && !s_state.bLandComplete) {
        if (ground && s_state.altM < s_param.landAltThreshM &&
            fabsf(s_state.velZMps) < s_param.landVelThreshMps) {
            s_state.bLandComplete = true;
        }
    } else if (s_state.bArmed && s_state.bLandComplete && !ground) {
        s_state.bLandComplete = false;
    }
}

/* ============================ 速率稳定层指令发布（快慢环共用，关中断原子） ============================ */
static void PublishRateStabCmd(void)
{
    AfcRateStabCmdSet(s_state.rateSpDegS, s_state.thrustSpNorm,
                       s_state.bArmed, s_state.bLandComplete, s_state.bMotorSafe);
}

/* ============================ RC 杆量 / 模式分派 / 解锁手势 ============================ */
/* RC 通道值 (us) → 归一化 [-1,+1]（中位 1500 → 0，满杆 ±500 → ±1） */
static inline float RcNorm(uint16_t us)
{
    float n = ((float)(int32_t)us - (float)AFC7_RC_MID_US)
            / (float)(AFC7_RC_MID_US - AFC7_RC_MIN_US);
    if (n > 1.0f) n = 1.0f;
    if (n < -1.0f) n = -1.0f;
    return n;
}

/* QGC 下发的飞行模式覆盖（u8FlyCtrlMode），AFC7_FLYMODE_NONE=未下发，退回 RC 开关分派。
 * 由 50Hz 慢环从 navCmd 更新，250Hz 快环只读（模式为人手切换速率，50Hz 刷新足够）。 */
static uint8_t s_qgcFlyMode = AFC7_FLYMODE_NONE;

/* 飞行模式分派（参考 PX4 主模式三档 + AFC-6 手动/定高/航点 + Betaflight 优先级）：
 *   1. QGC u8FlyCtrlMode 优先（非 NONE 且合法时直接采用）；
 *   2. RC 未就绪/失控 → 回退自稳 STABILIZE（手动，安全默认）；
 *   3. CH8(SC) 高 → 返航/降落 RTL（最高优先安全覆盖）；
 *   4. CH6(SE) 高=航点 → 依 CH7(SB) 任务阶段细分：低=地面 / 中=起飞 / 高=航点(POS_HOLD)；
 *   5. CH6(SE) 中=定高 ALT_HOLD；
 *   6. CH6(SE) 低=自稳 STABILIZE（手动，三开关初始低端即此档）。 */
static uint8_t ResolveFlyMode(const uint16_t rcChUs[16])
{
    /* 1. QGC 优先 */
    if (s_qgcFlyMode != AFC7_FLYMODE_NONE && s_qgcFlyMode < AFC7_FLYMODE_COUNT) {
        return s_qgcFlyMode;
    }
    /* 2. RC 未就绪/失控：回退自稳（手动，安全默认），杜绝 RC 无信号时误判成危险模式 */
    if (!g_bUsedOfRc || g_bRcFailsafe) {
        return AFC7_FLYMODE_STABILIZE;
    }
    /* 3. CH8(SC) 高 = 返航（最高优先） */
    if (rcChUs[AFC7_RC_CH_RTL_SC] > AFC7_RC_MODE_HIGH_US) {
        return AFC7_FLYMODE_RTL;
    }
    /* 4. CH6(SE) 主模式三档 */
    uint16_t se = rcChUs[AFC7_RC_CH_FLYMODE_SE];
    if (se > AFC7_RC_MODE_HIGH_US) {
        /* 高=航点 → CH7(SB) 任务阶段细分：低=地面 / 中=起飞 / 高=航点 */
        uint16_t sb = rcChUs[AFC7_RC_CH_MISSION_SB];
        if (sb < AFC7_RC_MODE_LOW_US)  return AFC7_FLYMODE_GROUND;   /* 低=地面 */
        if (sb < AFC7_RC_MODE_HIGH_US) return AFC7_FLYMODE_TAKEOFF;  /* 中=起飞 */
        return AFC7_FLYMODE_POS_HOLD;                                /* 高=航点 */
    }
    /* 5. 中=定高 */
    if (se > AFC7_RC_MODE_LOW_US) {
        return AFC7_FLYMODE_ALT_HOLD;
    }
    /* 6. 低=自稳（手动，初始位置） */
    return AFC7_FLYMODE_STABILIZE;
}

/* 外八字解锁手势持续检测（50Hz 慢环每拍累计时长，达到 AFC7_RC_ARM_HOLD_MS 才生效）。
 * 上锁沿袭 AFC-6：不设内八字手势，见 AutoDisarmCheck + 已着陆时外八字 toggle。
 * 【关键】返回「保持的上升沿」而非电平：对齐 AFC-6 Motors_Armed_Check 的 armed_rc_status
 *   锁存 + arming_counter2 延迟复位——外八字只在「手势从无到有」瞬间触发一次，杜绝外八字
 *   保持期间「解锁↔上锁」来回振荡导致估计器被反复 reset（融合导航姿态乱）。 */
static uint16_t s_armGestureTick = 0;
static bool    s_armGestureHeldPrev = false;

__attribute__((noinline))   /* -O2 下防止被内联进 StepSlow，保持独立符号供 GDB 断点 */
static bool UpdateRcArmGesture(const uint16_t rcChUs[16], uint32_t dtMs)
{
    /* 外八字（双杆向下外八字）= roll 高位(>HIGH) + pitch/油门/方向 低位(<LOW) */
    bool armGesture = (rcChUs[AFC7_RC_CH_ROLL]     > AFC7_RC_ARM_STICK_HIGH_US) &&
                      (rcChUs[AFC7_RC_CH_PITCH]    < AFC7_RC_ARM_STICK_LOW_US)  &&
                      (rcChUs[AFC7_RC_CH_THROTTLE] < AFC7_RC_ARM_STICK_LOW_US)  &&
                      (rcChUs[AFC7_RC_CH_YAW]      < AFC7_RC_ARM_STICK_LOW_US);

    s_armGestureTick = armGesture ? (uint16_t)(s_armGestureTick + dtMs) : 0U;
    bool held = (s_armGestureTick >= AFC7_RC_ARM_HOLD_MS);
    bool edge = held && !s_armGestureHeldPrev;   /* 上升沿：仅在「未保持→保持」瞬间为 true */
    s_armGestureHeldPrev = held;
    return edge;
}

/* AFC-6 Auto_Armed_Check 同源：自动上锁检测（50Hz 慢环，仅已解锁时生效）。
 *   ① 翻转/大倾角保护：|ax|>7 或 |ay|>7 或 az>0（FRD 系水平 az≈-g，>0 即倒扣）持续 N 拍；
 *   ② 油门低位关机：推力≈0 且 RC 油门归零 持续 N 拍（落地后自动上锁）。 */
#define AFC7_AUTODISARM_FLIP_ACC_MSS    7.0f    /* 翻转加计阈值 (m/s^2) */
#define AFC7_AUTODISARM_FLIP_STEPS      30U     /* 翻转持续拍数（50Hz 下 600ms） */
#define AFC7_AUTODISARM_THR_LOW_STEPS   50U     /* 油门低位持续拍数（50Hz 下 1s） */
#define AFC7_AUTODISARM_THROTTLE_LOW_US 1200U   /* RC 油门归零阈值 */
#define AFC7_AUTODISARM_THRUST_LOW      0.05f   /* 推力低位阈值 [0,1] */

static uint16_t s_flipProtectCount = 0;
static uint16_t s_thrLowCount      = 0;

static bool AutoDisarmCheck(const TImuData *imu, const uint16_t rcChUs[16], float thrustSpNorm)
{
    if (!s_state.bArmed) {
        s_flipProtectCount = 0;
        s_thrLowCount = 0;
        return false;
    }

    /* ① 翻转/大倾角保护 */
    bool flipped = (fabsf(imu->fAcc[0]) > AFC7_AUTODISARM_FLIP_ACC_MSS) ||
                   (fabsf(imu->fAcc[1]) > AFC7_AUTODISARM_FLIP_ACC_MSS) ||
                   (imu->fAcc[2] > 0.0f);
    if (flipped) {
        if (++s_flipProtectCount >= AFC7_AUTODISARM_FLIP_STEPS) {
            s_flipProtectCount = 0;
            return true;
        }
    } else {
        s_flipProtectCount = 0;
    }

    /* ② 油门低位关机（落地后自动上锁） */
    bool thrLow = (thrustSpNorm <= AFC7_AUTODISARM_THRUST_LOW) &&
                  (rcChUs[AFC7_RC_CH_THROTTLE] < AFC7_AUTODISARM_THROTTLE_LOW_US);
    if (thrLow) {
        if (++s_thrLowCount >= AFC7_AUTODISARM_THR_LOW_STEPS) {
            s_thrLowCount = 0;
            return true;
        }
    } else {
        s_thrLowCount = 0;
    }

    return false;
}

/* ============================ 250Hz 快环：姿态角控制环 ============================ */
void AfcMotionCtrlLayerStepFast(const TNavStateBus *navState, const uint16_t rcChUs[16])
{
    if (!s_initialized || navState == NULL) return;

    /* 1. 缓存估计器输出的融合姿态（rad → deg，控制器铁律用 deg） */
    s_state.rollDeg  = navState->fEulerRad[0] * RAD_TO_DEG;
    s_state.pitchDeg = navState->fEulerRad[1] * RAD_TO_DEG;
    s_state.yawDeg   = navState->fEulerRad[2] * RAD_TO_DEG;

    /* 2. 模式分派（CH6/7/8 三段开关，QGC 优先）+ 电机安控 CH5 */
    s_state.u8FlyMode  = ResolveFlyMode(rcChUs);
    s_state.bMotorSafe = (rcChUs[AFC7_RC_CH_MOTOR_SAFE] >= AFC7_RC_MODE_LOW_US);  /* SG 非向下=上电 */

    /* 3. 按模式生成期望角速率 rateSpDegS */
    float rateSpDegS[3] = { 0.0f, 0.0f, 0.0f };
    if (s_state.bArmed && !s_state.bLandComplete) {
        if (s_state.u8FlyMode == AFC7_FLYMODE_ACRO) {
            /* 手动角速率：RC 杆量 → 角速率，旁路姿态环（对齐 Betaflight ACRO） */
            rateSpDegS[0] =  RcNorm(rcChUs[AFC7_RC_CH_ROLL])  * s_param.maxRateDegS[0];  /* 右杆右 → 右滚 */
            rateSpDegS[1] = -RcNorm(rcChUs[AFC7_RC_CH_PITCH]) * s_param.maxRateDegS[1];  /* 右杆前 → 低头 */
            rateSpDegS[2] =  RcNorm(rcChUs[AFC7_RC_CH_YAW])   * s_param.maxRateDegS[2];  /* 左杆右 → 右转 */
        } else {
            /* 自稳/定高/定点/全自主：BF Angle P（目标姿态 roll/pitch 由慢环按模式设定） */
            float eulerMeasDeg[3] = { s_state.rollDeg, s_state.pitchDeg, s_state.yawDeg };
            float yawRateFfDegS = 0.0f;
            if (s_state.u8FlyMode == AFC7_FLYMODE_STABILIZE) {
                /* 自稳：yaw 杆量 → 角速率前馈（roll/pitch 目标姿态由慢环从 RC 杆量解算） */
                yawRateFfDegS = RcNorm(rcChUs[AFC7_RC_CH_YAW]) * s_param.maxRateDegS[2];
            }
            BfAttitudeAngleCtrl_Step(s_state.targetAttDeg, eulerMeasDeg, yawRateFfDegS,
                                     s_param.angleKp, s_param.maxRateDegS, rateSpDegS);
        }
    }
    s_state.rateSpDegS[0] = rateSpDegS[0];
    s_state.rateSpDegS[1] = rateSpDegS[1];
    s_state.rateSpDegS[2] = rateSpDegS[2];

    /* 4. 关中断原子下发速率稳定层指令（同核无锁桥，不走 SHM） */
    PublishRateStabCmd();
}

/* ============================ 50Hz 慢环：位置/速度/定高环 + 状态机 ============================ */
static uint8_t s_prevFlyMode = AFC7_FLYMODE_STABILIZE;   /* 前一拍模式（进入定高/定点时重锁目标高度/航向） */

void AfcMotionCtrlLayerStepSlow(const TNavStateBus *navState, const TNavControlCmdStru *navCmd,
                            const TImuData *imu, const uint16_t rcChUs[16], bool bRcFailsafe,
                            float dtSec)
{
    if (!s_initialized || navState == NULL || imu == NULL) return;

    /* 1. 缓存估计器输出的高度/垂直速度（NED 向下为正 → 控制器向上为正） */
    s_state.altM    = -navState->fPosNed[2];
    s_state.velZMps = -navState->fVelNed[2];

    /* 1.5 垂直加速度（加速度环反馈：原始比力，非融合） */
    float accZUp = -(imu->fAcc[2] + GRAVITY_MSS);   /* 比力 f_z=a_z-g（z 向下为正），向上加速度 = -(f_z+g)，静置=0 */
    s_state.accZMss = accZUp;

    /* 2. 加速度模长（地面检测判据） */
    float accNorm = sqrtf(imu->fAcc[0] * imu->fAcc[0]
                        + imu->fAcc[1] * imu->fAcc[1]
                        + imu->fAcc[2] * imu->fAcc[2]);

    /* 3. 更新 QGC 模式覆盖 + 模式分派 + 电机安控（与快环一致） */
    if (navCmd != NULL && navCmd->u32CmdSeq != 0U) {
        /* 仅收到过有效指令（u32CmdSeq != 0）才接受 QGC 模式覆盖；
         * 上电 SHM 零值 u8FlyCtrlMode=0(ACRO) 会被误当 QGC 指令，须用流水号判别。 */
        s_qgcFlyMode = navCmd->u8FlyCtrlMode;
    }
    s_state.u8FlyMode  = ResolveFlyMode(rcChUs);
    s_state.bMotorSafe = (rcChUs[AFC7_RC_CH_MOTOR_SAFE] >= AFC7_RC_MODE_LOW_US);  /* SG 非向下=上电 */

    /* 4. A35 高层目标解析（仅 OFFBOARD 全自主模式消费位置/航向前馈；POS_HOLD 锁定当前位置） */
    if (navCmd != NULL && s_state.u8FlyMode == AFC7_FLYMODE_OFFBOARD) {
        s_state.targetPosNed[0] = navCmd->vTargetPosNed.x;
        s_state.targetPosNed[1] = navCmd->vTargetPosNed.y;
        s_state.targetPosNed[2] = navCmd->vTargetPosNed.z;
        s_state.targetYawDeg = navCmd->fTargetYawRad * RAD_TO_DEG;
    }

    /* 4.5 上电水平静置检查（对齐 AFC-6 level_space_check / System_Init_Status）：
     * 加计模长≈g（无振动/自由落体）+ 水平分量小（小倾角）+ 静止（|ω|<0.1rad/s），
     * 连续 AFC7_LEVEL_INIT_STEPS 拍判初始化完成，作为解锁门控条件之一。 */
    if (!s_state.bSystemInit) {
        bool level = (fabsf(accNorm - GRAVITY_MSS) < 1.0f) &&
                     (fabsf(imu->fAcc[0]) < 3.0f) && (fabsf(imu->fAcc[1]) < 3.0f) &&
                     (fabsf(imu->fGyro[0]) < 0.1f) && (fabsf(imu->fGyro[1]) < 0.1f) && (fabsf(imu->fGyro[2]) < 0.1f);
        if (level) {
            if (++s_levelReadyCount >= AFC7_LEVEL_INIT_STEPS) {
                s_state.bSystemInit = true;
            }
        } else {
            s_levelReadyCount = 0;
        }
    }

    /* 5. 解锁/上锁仲裁（唯一真源 AFCArming，三源：QGC + RC 手势 + 失控）+ 边沿副作用 + 地面/着陆检测 */
    {
        uint8_t armCmd = (navCmd != NULL) ? navCmd->u8ArmCmd : AFC7_ARMCMD_NONE;
        uint32_t dtMs = (uint32_t)(dtSec * 1000.0f);

        /* 外八字解锁手势（上升沿）；自动上锁（AFC-6 Auto_Armed_Check）；上锁不设独立内八字手势，
         * 而是「已解锁且已着陆时再打外八字」toggle（对齐 AFC-6 Motors_Armed_Check）。
         * 用上升沿而非电平：外八字保持期间不会反复 toggle，杜绝解锁↔上锁振荡。
         * 【RC 解锁锁存】手势是瞬态上升沿，但陀螺标校需数百 ms 才收敛放行，故把
         *  「外八字解锁请求」锁存到解锁成功（或任一上锁源）为止，跨标校窗口保持，
         *  对标 QGC 侧 ARM 在 SHM 分区5 的电平（ARM 保持到 DISARM）。 */
        bool bArmGestureEdge = UpdateRcArmGesture(rcChUs, dtMs);
        if (bArmGestureEdge) {
            s_rcArmPending = !s_state.bArmed;   /* 未解锁→锁存解锁请求；已解锁→toggle 上锁并清锁存 */
        }
        bool bAutoDisarm = AutoDisarmCheck(imu, rcChUs, s_state.thrustSpNorm);  /* 用上一拍推力，1 帧延迟可忽略 */
        bool bRcArmReq    = s_rcArmPending;
        bool bRcDisarmReq = bAutoDisarm || (bArmGestureEdge && s_state.bArmed && s_state.bLandComplete);

        /* 统一标校请求：必须在预检屏蔽 ARM 之前用原始 armCmd/锁存判定，否则标校永远不触发。
         * 任一解锁源（QGC ARM / RC 锁存）触发陀螺标校；任一上锁源（失控/QGC DISARM/自动上锁）复位标校。
         * 写入共享请求 → SensCap 1kHz 任务经 MemsImuCalibStateMachineStep 消费推进。 */
        {
            uint8_t calibArmReq = AFC7_ARMCMD_NONE;
            if (bRcFailsafe || (armCmd == AFC7_ARMCMD_DISARM) || bRcDisarmReq) {
                calibArmReq = AFC7_ARMCMD_DISARM;
            } else if ((armCmd == AFC7_ARMCMD_ARM) || s_rcArmPending) {
                calibArmReq = AFC7_ARMCMD_ARM;
            }
            MemsImuCalibSetArmRequest(calibArmReq);
        }

        /* 解锁前检查（对齐 AFC-6 Armed_Enable_Done + PX4/Betaflight pre-arm）：
         * ① 上电水平静置检查完成（bSystemInit）；② 陀螺标校收敛（ARMED）；
         * ③ 初始倾角 < 20°。任一不满足则屏蔽 ARM（QGC ARM 与 RC 手势），DISARM 仍放行。 */
        bool bPreArmOk = s_state.bSystemInit &&
                         (MemsImuCalibGetPhase() == MEMS_CALIB_PHASE_ARMED) &&
                         (fabsf(navState->fEulerRad[0]) < AFC7_ARM_MAX_TILT_RAD) &&
                         (fabsf(navState->fEulerRad[1]) < AFC7_ARM_MAX_TILT_RAD);
        if (!bPreArmOk) {
            if (armCmd == AFC7_ARMCMD_ARM) armCmd = AFC7_ARMCMD_NONE;
            bRcArmReq = false;   /* 预检未过：暂不放行 RC 解锁（锁存保持，标校继续推进） */
        }

        EAfcArmEvt armEvt = AfcArmingUpdate(armCmd, bRcArmReq, bRcDisarmReq, bRcFailsafe);
        s_state.bArmed = AfcArmingIsArmed();                          /* 镜像到运动控制层状态 */
        ProcessArmEvent(armEvt);
        GroundLandDetect(accNorm);

        /* 解锁成功或上锁 → 清 RC 锁存（解锁请求已消费 / 上锁取消待解锁） */
        if (armEvt == AFC_ARM_EVT_ARMED || armEvt == AFC_ARM_EVT_DISARMED) {
            s_rcArmPending = false;
        }
    }

    /* 6. 模式切换副作用：进入定高/定点/全自主（含从手动切来）时重锁当前高度/航向/水平位置，防止目标跳变 */
    if (s_state.u8FlyMode >= AFC7_FLYMODE_ALT_HOLD && s_prevFlyMode < AFC7_FLYMODE_ALT_HOLD) {
        s_state.targetAltM  = s_state.altM;
        s_state.targetYawDeg = s_state.yawDeg;
    }
    if (s_state.u8FlyMode >= AFC7_FLYMODE_POS_HOLD && s_prevFlyMode < AFC7_FLYMODE_POS_HOLD) {
        s_state.targetPosNed[0] = navState->fPosNed[0];   /* POS_HOLD 锁定当前位置 */
        s_state.targetPosNed[1] = navState->fPosNed[1];
    }
    s_prevFlyMode = s_state.u8FlyMode;

    /* 7. 目标姿态解算（roll/pitch 按模式；yaw 用目标航向） */
    if (s_state.u8FlyMode == AFC7_FLYMODE_STABILIZE) {
        /* 自稳：roll/pitch 杆量 → 目标姿态角（杆量最大对应 maxTiltDeg） */
        s_state.targetAttDeg[0] =  RcNorm(rcChUs[AFC7_RC_CH_ROLL])  * s_param.maxTiltDeg;
        s_state.targetAttDeg[1] = -RcNorm(rcChUs[AFC7_RC_CH_PITCH]) * s_param.maxTiltDeg;
    } else if (s_state.u8FlyMode == AFC7_FLYMODE_POS_HOLD || s_state.u8FlyMode == AFC7_FLYMODE_OFFBOARD) {
        /* 定点/全自主：水平位置环（位置 P → 速度）→ 水平速度环（速度 → NED 倾角）→ 机体 roll/pitch */
        if (navState->u8XyPosValid != 0U && navState->u8XyVelValid != 0U) {
            float velTgtN = ClampFloat(s_param.posKp * (s_state.targetPosNed[0] - navState->fPosNed[0]), -s_param.velMaxMps, s_param.velMaxMps);
            float velTgtE = ClampFloat(s_param.posKp * (s_state.targetPosNed[1] - navState->fPosNed[1]), -s_param.velMaxMps, s_param.velMaxMps);
            float tiltN = ClampFloat(s_param.velKp * (velTgtN - navState->fVelNed[0]), -s_param.maxTiltDeg, s_param.maxTiltDeg);
            float tiltE = ClampFloat(s_param.velKp * (velTgtE - navState->fVelNed[1]), -s_param.maxTiltDeg, s_param.maxTiltDeg);
            float sY = sinf(navState->fEulerRad[2]);
            float cY = cosf(navState->fEulerRad[2]);
            s_state.targetAttDeg[0] = -tiltN * sY + tiltE * cY;          /* roll（右倾为正） */
            s_state.targetAttDeg[1] = -(tiltN * cY + tiltE * sY);        /* pitch（抬头为正） */
        } else {
            s_state.targetAttDeg[0] = 0.0f;   /* GPS/光流未就绪：水平目标倾角归零 */
            s_state.targetAttDeg[1] = 0.0f;
        }
    } else {
        /* ACRO / ALT_HOLD：水平目标倾角归零（ACRO 走杆量直通角速率，不消费本字段） */
        s_state.targetAttDeg[0] = 0.0f;
        s_state.targetAttDeg[1] = 0.0f;
    }
    s_state.targetAttDeg[2] = s_state.targetYawDeg;

    /* 8. 按模式解算基准推力 thrustSpNorm */
    float thrustSpNorm = 0.0f;
    if (s_state.bArmed && !s_state.bLandComplete) {
        if (s_state.u8FlyMode == AFC7_FLYMODE_ACRO || s_state.u8FlyMode == AFC7_FLYMODE_STABILIZE) {
            /* 手动推力：油门杆直通 [0,1]（油门最低=0，最高=1） */
            thrustSpNorm = 0.5f * (RcNorm(rcChUs[AFC7_RC_CH_THROTTLE]) + 1.0f);
            thrustSpNorm = ClampFloat(thrustSpNorm, 0.0f, 1.0f);
        } else {
            /* 定高/定点/全自主：AFC-6 定高串级（水平环待 GPS 融合后接） */
            float altError = s_state.targetAltM - s_state.altM;
            float throttleDelta = AltitudeCascadeStep(altError, s_state.velZMps, accZUp, dtSec);
            thrustSpNorm = s_param.hoverThrottle * AngleBoost(s_state.rollDeg, s_state.pitchDeg)
                         + throttleDelta;
            thrustSpNorm = ClampFloat(thrustSpNorm, 0.0f, 1.0f);
        }
    }
    s_state.thrustSpNorm = thrustSpNorm;

    /* 9. 关中断原子下发速率稳定层指令（同核无锁桥，不走 SHM） */
    PublishRateStabCmd();

    /* 10. 观测 */
    s_midLoopObs[0]++;
    s_midLoopObs[1] = s_state.bGround ? 1U : 0U;
    s_midLoopObs[2] = s_state.bArmed ? 1U : 0U;
    s_midLoopObs[3] = s_state.bLandComplete ? 1U : 0U;
    s_midLoopObs[4] = (navCmd != NULL) ? navCmd->u32CmdSeq : 0U;
    s_midLoopObs[5] = (navCmd != NULL) ? navCmd->u8ArmCmd : 0U;
    s_midLoopObs[6] = s_state.u8FlyMode;   /* 观测当前飞行模式 */
    s_midLoopObs[7] = s_rcArmPending ? 1U : 0U;   /* 观测 RC 解锁锁存（外八字请求是否已锁存） */
}

void AfcMotionCtrlLayerGetState(TAfcMotionCtrlState *out)
{
    if (out == NULL) return;
    *out = s_state;
}

void AfcMotionCtrlLayerUpdateParam(const TAfcMotionCtrlParam *newParam)
{
    if (newParam == NULL) return;
    s_param = *newParam;
    Afc6CfEstimatorSetGyroTrust(s_param.gyroTrust);   /* 同步 CF 互补滤波信任度 */
}
