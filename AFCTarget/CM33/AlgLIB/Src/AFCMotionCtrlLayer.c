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
#include <math.h>
#include <string.h>

#define GRAVITY_MSS  9.80665f
#define RAD_TO_DEG   57.295779513f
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

/* GDB 观测数组 (0:runCnt 1:ground 2:armed 3:landComplete 4:navCmdSeq 5:armCmd) */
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
    s_state.bLandComplete = true;   /* 上电即地面怠速态 */
    s_state.targetYawDeg  = 0.0f;
    s_state.targetAltM    = 0.0f;
    AfcArmingInit();                /* 解锁状态真源：上电强制未解锁 */
    g_Afc6CfEstimator.init();       /* 首飞互补滤波估计器初始化 */
    s_initialized = true;
}

/* ============================ 解锁/上锁边沿副作用 ============================ */
static void ProcessArmEvent(EAfcArmEvt evt)
{
    if (evt == AFC_ARM_EVT_ARMED) {
        /* 解锁瞬间：锁定当前高度/航向为悬停目标，复位积分（AFC-6 init_takeoff 语义） */
        s_state.bLandComplete = false;
        s_state.targetAltM    = s_state.altM;
        s_state.targetYawDeg  = s_state.yawDeg;
        s_state.velZInteg     = 0.0f;
        s_state.accZInteg     = 0.0f;
    } else if (evt == AFC_ARM_EVT_DISARMED) {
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
                       s_state.bArmed, s_state.bLandComplete);
}

/* ============================ 250Hz 快环：姿态角控制环 ============================ */
void AfcMotionCtrlLayerStepFast(const TNavStateBus *navState)
{
    if (!s_initialized || navState == NULL) return;

    /* 1. 缓存估计器输出的融合姿态（rad → deg，控制器铁律用 deg） */
    s_state.rollDeg  = navState->fEulerRad[0] * RAD_TO_DEG;
    s_state.pitchDeg = navState->fEulerRad[1] * RAD_TO_DEG;
    s_state.yawDeg   = navState->fEulerRad[2] * RAD_TO_DEG;

    /* 2. 姿态环：目标姿态（慢环设定）→ 期望角速率 rateSpDegS */
    float rateSpDegS[3] = { 0.0f, 0.0f, 0.0f };
    if (s_state.bArmed && !s_state.bLandComplete) {
        float eulerMeasDeg[3] = { s_state.rollDeg, s_state.pitchDeg, s_state.yawDeg };
        BfAttitudeAngleCtrl_Step(s_state.targetAttDeg, eulerMeasDeg, 0.0f,
                                 s_param.angleKp, s_param.maxRateDegS, rateSpDegS);
    }
    s_state.rateSpDegS[0] = rateSpDegS[0];
    s_state.rateSpDegS[1] = rateSpDegS[1];
    s_state.rateSpDegS[2] = rateSpDegS[2];

    /* 3. 关中断原子下发速率稳定层指令（同核无锁桥，不走 SHM） */
    PublishRateStabCmd();
}

/* ============================ 50Hz 慢环：位置/速度/定高环 + 状态机 ============================ */
void AfcMotionCtrlLayerStepSlow(const TNavStateBus *navState, const TNavControlCmdStru *navCmd,
                            const TImuData *imu, float dtSec)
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

    /* 3. 目标指令解析（A35 高层目标 → 运动控制层设定值） */
    if (navCmd != NULL) {
        if (navCmd->u8ArmCmd != AFC7_ARMCMD_NONE) {
            s_state.targetPosNed[0] = navCmd->vTargetPosNed.x;
            s_state.targetPosNed[1] = navCmd->vTargetPosNed.y;
            s_state.targetPosNed[2] = navCmd->vTargetPosNed.z;
            s_state.targetYawDeg = navCmd->fTargetYawRad * RAD_TO_DEG;
        }
    }

    /* 4. 解锁/上锁仲裁（唯一真源 AFCArming）+ 边沿副作用 + 地面/着陆检测 */
    {
        uint8_t    armCmd = (navCmd != NULL) ? navCmd->u8ArmCmd : AFC7_ARMCMD_NONE;
        EAfcArmEvt armEvt = AfcArmingUpdate(armCmd, false, false);   /* RC 解锁源/失控未接线，恒 false */
        s_state.bArmed = AfcArmingIsArmed();                          /* 镜像到运动控制层状态 */
        ProcessArmEvent(armEvt);
        GroundLandDetect(accNorm);
    }

    /* 5. 目标姿态解算：水平位置/速度环（位置 P → 速度 → 倾角）。
     *    本阶段无 GPS/光流位置反馈，目标倾角归零（平飞/定高自稳），yaw 用目标航向。 */
    s_state.targetAttDeg[0] = 0.0f;
    s_state.targetAttDeg[1] = 0.0f;
    s_state.targetAttDeg[2] = s_state.targetYawDeg;

    /* 6. 定高串级：高度误差 → 基准推力 */
    float thrustSpNorm = 0.0f;
    if (s_state.bArmed && !s_state.bLandComplete) {
        float altError = s_state.targetAltM - s_state.altM;
        float throttleDelta = AltitudeCascadeStep(altError, s_state.velZMps, accZUp, dtSec);
        thrustSpNorm = s_param.hoverThrottle * AngleBoost(s_state.rollDeg, s_state.pitchDeg)
                     + throttleDelta;
        thrustSpNorm = ClampFloat(thrustSpNorm, 0.0f, 1.0f);
    }
    s_state.thrustSpNorm = thrustSpNorm;

    /* 7. 关中断原子下发速率稳定层指令（同核无锁桥，不走 SHM） */
    PublishRateStabCmd();

    /* 8. 观测 */
    s_midLoopObs[0]++;
    s_midLoopObs[1] = s_state.bGround ? 1U : 0U;
    s_midLoopObs[2] = s_state.bArmed ? 1U : 0U;
    s_midLoopObs[3] = s_state.bLandComplete ? 1U : 0U;
    s_midLoopObs[4] = (navCmd != NULL) ? navCmd->u32CmdSeq : 0U;
    s_midLoopObs[5] = (navCmd != NULL) ? navCmd->u8ArmCmd : 0U;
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
