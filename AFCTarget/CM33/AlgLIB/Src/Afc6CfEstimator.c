/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： Afc6CfEstimator.c
 * 描    述 ： AFC-7 首飞互补滤波估计器实现（实现 IAfcNavEstimator 虚表）
 *           —— 姿态：陀螺积分 + 加速度计反解互补（FRD，rad）
 *           —— 航向：陀螺积分 + 磁力计倾斜补偿互补（磁矢量模长门控，异常退回陀螺）
 *           —— 水平速度：机体比力 → NED 水平加速度死算 + GPS 速度互补（NED，m/s）
 *           —— 水平位置：融合速度积分死算 + GPS 位置互补（NED，m，相对 Home）
 *           —— 高度/垂速：气压微分 + 加速度积分互补（NED，m / m/s）
 * 版    本 ： V1.03.261119
 *
 * 算法来源：自 AFCMotionCtrlLayer.c 的 AttitudeEstimate / AltitudeEstimate 原样
 *           迁移（行为零回归），仅单位由 deg 改为 rad（估计器内部铁律）。
 * 线程铁律：本模块仅运行于 FreeRTOS 任务上下文，绝不进入 2kHz ISR。
 *****************************************************************************/
#include "Afc6CfEstimator.h"
#include <math.h>
#include <string.h>

#define GRAVITY_MSS   9.80665f
/* 加计模长门控（"总场"判据的加计等价）：模长≈g 时反解姿态才可信 */
#define ACC_NORM_MIN_GATE   8.0f     /* 加计模长下限（m/s²，低于视为失重/自由落体，加计不可信） */
#define ACC_NORM_MAX_GATE   12.0f    /* 加计模长上限（m/s²，高于视为剧烈振动/冲击，加计不可信） */
#define PI_F          3.14159265358979f
#define DEG_TO_RAD    0.017453292519943295f
#define RAD_TO_DEG    57.29577951308232f

/* 磁力计磁航向门控阈值（地球磁场总强度 0.25~0.65 Gauss，装机后按实测量标定）
 * 门控四重：总场上下限 + 水平分量上下限。
 * 总场上限 MAG_MAX_GAUSS 于 V2.08.261227 磁标定补偿（MemsMagCalib）落地后恢复——
 *   标定后硬磁偏置已修正（总场 ~0.5G）通过，未标定硬磁偏置（~1.39G）被拒退回纯陀螺。 */
#define MAG_MIN_GAUSS         0.20f   /* 总场下限（Gauss，低于视为无场/断线） */
#define MAG_MAX_GAUSS         0.70f   /* 总场上限（Gauss，超限视为未标定硬磁偏置/异常） */
#define MAG_MAX_HORIZ_GAUSS   0.60f   /* 水平磁分量上限（Gauss，地磁水平≤~0.6，超限视为水平硬磁干扰） */
#define MAG_MIN_HORIZ_GAUSS   0.05f   /* 水平磁分量下限（避免近磁极/大倾角航向无意义） */
#define MAG_MAX_AGE_US       200000U  /* 磁力计量测最大有效年龄（200ms，50Hz 到达容忍丢帧） */

/* GPS 速度互补门控阈值（水平速度 = 机体比力死算 + GPS 速度互补） */
#define GPS_VEL_TRUST        0.90f    /* GPS 速度互补信任度（10Hz 到达，比 250Hz 姿态环更信任 GPS） */
#define GPS_VEL_MAX_AGE_US   500000U  /* GPS 速度量测最大有效年龄（500ms，10Hz 到达容忍丢帧） */
#define GPS_POS_TRUST        0.95f    /* GPS 位置互补信任度（10Hz，位置漂移慢，比速度更信任 GPS） */
#define GPS_POS_MAX_AGE_US   1000000U /* GPS 位置量测最大有效年龄（1s，10Hz 到达容忍丢帧） */

/* ============================ 内部状态 ============================ */
static float s_gyroTrust = 0.98f;          /* 互补滤波信任度（缺省 0.98，与运动控制层参数同步） */
static bool  s_bFastGround = true;         /* 地面快速收敛模式（对齐 AFC-6 dcm_fast_ground_gains，上电缺省 true） */
#define AFC6_CF_FAST_GROUND_GYRO_TRUST  0.5f   /* 地面快速模式下的有效信任度（加计校正权重加大） */

static TNavImuPacket s_imu;                /* 最新 IMU 包（姿态 CF 数据源 + 高度 CF 的加速度源） */
static bool   s_hasImu    = false;
static uint64_t s_lastImuUs = 0U;

static float s_rollRad  = 0.0f;            /* 姿态角（rad，FRD 右手） */
static float s_pitchRad = 0.0f;
static float s_yawRad   = 0.0f;

static float s_altM     = 0.0f;            /* 高度（m，向上为正） */
static float s_velZMps  = 0.0f;            /* 垂直速度（m/s，向上为正） */
static float s_prevBaroAltM = 0.0f;        /* 上帧气压高度（baroVel 微分基准） */
static uint64_t s_lastBaroUs = 0U;         /* 上帧气压量测采样时刻 */
static bool   s_hasBaro  = false;

static float s_magBody[3] = {0.0f, 0.0f, 0.0f}; /* 最新磁力计读数 (Gauss, 机体 FRD) */
static uint64_t s_lastMagUs = 0U;               /* 上帧磁力计量测采样时刻 */
static bool   s_hasMag    = false;              /* 是否收到过磁力计量测 */
static bool   s_magUpdated = false;             /* 自上次 step 后是否有新磁力计量测 */

static float s_velNorthMps = 0.0f;              /* NED 北向速度 (m/s) */
static float s_velEastMps  = 0.0f;              /* NED 东向速度 (m/s) */
static float s_gpsVelNed[3] = {0.0f, 0.0f, 0.0f}; /* 最新 GPS 速度 (NED, m/s) */
static uint64_t s_lastGpsVelUs = 0U;            /* 上帧 GPS 速度量测采样时刻 */
static bool   s_hasGpsVel     = false;          /* 是否收到过 GPS 速度量测 */
static bool   s_gpsVelUpdated = false;          /* 自上次 step 后是否有新 GPS 速度量测 */
static bool   s_gpsVelWasFresh = false;         /* 上一拍 GPS 速度是否新鲜（断连重捕获快照判据） */

static float s_posNorthM = 0.0f;                /* NED 北向位置 (m, 相对 Home) */
static float s_posEastM  = 0.0f;                /* NED 东向位置 (m) */
static float s_gpsPosNed[3] = {0.0f, 0.0f, 0.0f}; /* 最新 GPS 位置 (NED, m) */
static uint64_t s_lastGpsPosUs = 0U;            /* 上帧 GPS 位置量测采样时刻 */
static bool   s_hasGpsPos     = false;          /* 是否收到过 GPS 位置量测 */
static bool   s_gpsPosUpdated = false;          /* 自上次 step 后是否有新 GPS 位置量测 */
static bool   s_gpsPosWasFresh = false;         /* 上一拍 GPS 位置是否新鲜（断连重捕获快照判据） */

/* ============================ 工具 ============================ */
static inline float ClampFloat(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* 角度环绕到 [-PI, +PI] rad */
static inline float WrapPi(float angRad) {
    while (angRad >  PI_F) angRad -= 2.0f * PI_F;
    while (angRad < -PI_F) angRad += 2.0f * PI_F;
    return angRad;
}

/* 欧拉角(roll,pitch,yaw, rad, FRD) → 姿态四元数 [w,x,y,z]（机体→NED，ZYX 序列，与 PX4 一致） */
static void EulerToQuat(float roll, float pitch, float yaw, float q[4])
{
    float cr = cosf(roll  * 0.5f), sr = sinf(roll  * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw   * 0.5f), sy = sinf(yaw   * 0.5f);

    q[0] = cr * cp * cy + sr * sp * sy;   /* w */
    q[1] = sr * cp * cy - cr * sp * sy;   /* x */
    q[2] = cr * sp * cy + sr * cp * sy;   /* y */
    q[3] = cr * cp * sy - sr * sp * cy;   /* z */
}

/* 磁力计倾斜补偿求磁航向（rad，0=磁北，右转为正，[-PI,PI]）
 * 输入：机体磁场 (Gauss, FRD) + 当前 roll/pitch (rad, FRD 右手)
 * 输出：磁航向 rad；磁矢量模长或水平分量异常时返回 0 且 *pValid=false。
 * 公式推导：机体→NED 先滚转再俯仰旋转（R = Ry(θ)·Rx(φ)），取水平面北/东分量，
 *          航向 = atan2(-东分量, 北分量)，与 yaw 右手定则一致（0=磁北，东为正）。 */
static float MagTiltCompensatedHeading(const float mag[3], float roll, float pitch, bool *pValid)
{
    float mx = mag[0], my = mag[1], mz = mag[2];

    /* 门控：总场上下限 + 水平分量上下限（磁标定补偿落地后恢复总场上限，防未标定硬磁偏置） */
    float len = sqrtf(mx * mx + my * my + mz * mz);

    float cr = cosf(roll),  sr = sinf(roll);
    float cp = cosf(pitch), sp = sinf(pitch);

    float magNorth = mx * cp + my * sr * sp + mz * cr * sp;  /* 水平面北向分量（体轴水平投影） */
    float magEast  = my * cr - mz * sr;                      /* 水平面东向分量 */

    float horizLen = sqrtf(magNorth * magNorth + magEast * magEast);
    bool valid = (len >= MAG_MIN_GAUSS)                /* 总场下限：防断线/无场 */
              && (len <= MAG_MAX_GAUSS)                /* 总场上限：防未标定硬磁偏置/异常 */
              && (horizLen >= MAG_MIN_HORIZ_GAUSS)     /* 水平分量下限：防近磁极 */
              && (horizLen <= MAG_MAX_HORIZ_GAUSS);    /* 水平分量上限：防水平硬磁干扰 */
    if (pValid != NULL) *pValid = valid;

    if (!valid) return 0.0f;
    return atan2f(-magEast, magNorth);
}

/* ============================ 虚表实现 ============================ */
static void CfInit(void)
{
    s_gyroTrust = 0.98f;
    s_bFastGround = true;   /* 上电进入地面快速收敛模式 */
    memset(&s_imu, 0, sizeof(s_imu));
    s_hasImu    = false;
    s_lastImuUs = 0U;
    s_rollRad   = 0.0f;
    s_pitchRad  = 0.0f;
    s_yawRad    = 0.0f;
    s_altM      = 0.0f;
    s_velZMps   = 0.0f;
    s_prevBaroAltM = 0.0f;
    s_lastBaroUs = 0U;
    s_hasBaro   = false;
    memset(s_magBody, 0, sizeof(s_magBody));
    s_lastMagUs  = 0U;
    s_hasMag     = false;
    s_magUpdated = false;
    s_velNorthMps  = 0.0f;
    s_velEastMps   = 0.0f;
    memset(s_gpsVelNed, 0, sizeof(s_gpsVelNed));
    s_lastGpsVelUs  = 0U;
    s_hasGpsVel     = false;
    s_gpsVelUpdated = false;
    s_gpsVelWasFresh = false;
    s_posNorthM   = 0.0f;
    s_posEastM    = 0.0f;
    memset(s_gpsPosNed, 0, sizeof(s_gpsPosNed));
    s_lastGpsPosUs  = 0U;
    s_hasGpsPos     = false;
    s_gpsPosUpdated = false;
    s_gpsPosWasFresh = false;
}

static void CfReset(void)
{
    s_rollRad   = 0.0f;
    s_pitchRad  = 0.0f;
    /* 航向 s_yawRad 不在此清零：航向为磁北绝对参考，解锁时保持连续、与目标航向锁定一致，
     * 否则 reset 清航向 + 目标锁旧值 → 解锁瞬间大偏航误差 → 偏航环饱和（已修） */
    s_altM      = 0.0f;
    s_velZMps   = 0.0f;
    s_prevBaroAltM = 0.0f;
    s_lastImuUs = 0U;
    s_lastBaroUs = 0U;
    s_hasBaro   = false;
    memset(s_magBody, 0, sizeof(s_magBody));
    s_lastMagUs  = 0U;
    s_hasMag     = false;
    s_magUpdated = false;
    s_velNorthMps  = 0.0f;
    s_velEastMps   = 0.0f;
    memset(s_gpsVelNed, 0, sizeof(s_gpsVelNed));
    s_lastGpsVelUs  = 0U;
    s_hasGpsVel     = false;
    s_gpsVelUpdated = false;
    s_gpsVelWasFresh = false;
    s_posNorthM   = 0.0f;
    s_posEastM    = 0.0f;
    memset(s_gpsPosNed, 0, sizeof(s_gpsPosNed));
    s_lastGpsPosUs  = 0U;
    s_hasGpsPos     = false;
    s_gpsPosUpdated = false;
    s_gpsPosWasFresh = false;
}

/* 投递 IMU 包：仅缓存最新一帧，不做滤波（滤波在 step 内统一执行） */
static bool CfPushImu(const TNavImuPacket *pImu)
{
    if (pImu == NULL) return false;
    s_imu = *pImu;
    s_hasImu = true;
    return true;
}

/* 投递量测包：气压高度 → 触发高度/垂速互补滤波（50Hz 到达率）；
 *            磁力计 → 缓存最新读数，磁航向互补在 step 内用当前 roll/pitch 倾斜补偿；
 *            其余类型首飞 CF 不消费 */
static bool CfPushMeas(const TNavMeasPacket *pMeas)
{
    if (pMeas == NULL) return false;

    if (pMeas->u8Type == MEAS_BARO_ALT && pMeas->u8Dim >= 1 && s_hasImu) {
        float baroAltM = pMeas->fVal[0];

        /* dt：气压量测采样时刻差（保护异常） */
        float dt = (s_hasBaro)
                 ? (float)(pMeas->u64TimestampSampleUs - s_lastBaroUs) * 1e-6f
                 : 0.02f;
        if (dt <= 0.0f || dt > 0.5f) dt = 0.02f;
        s_lastBaroUs = pMeas->u64TimestampSampleUs;
        s_hasBaro    = true;

        /* 垂直加速度（NED 向上为正）：比力 f_z = a_z - g（z 向下为正），a_z_up = -(f_z + g) */
        float accZUp = -(s_imu.fAccMss[2] + GRAVITY_MSS);

        /* 气压高度微分作为低频基准，加速度积分作为高频响应（与 AltitudeEstimate 同源） */
        float baroVel = (baroAltM - s_prevBaroAltM) / dt;
        s_prevBaroAltM = baroAltM;

        float k = s_bFastGround ? AFC6_CF_FAST_GROUND_GYRO_TRUST : s_gyroTrust;
        s_velZMps = k * (s_velZMps + accZUp * dt) + (1.0f - k) * baroVel;
        s_altM   += s_velZMps * dt;
        s_altM   += (baroAltM - s_altM) * 0.05f;   /* 缓慢拉回气压绝对高度，消除积分漂移 */
    }

    /* 磁力计量测：缓存最新读数（Gauss, 机体 FRD），磁航向倾斜补偿+互补在 step 内执行 */
    if (pMeas->u8Type == MEAS_MAG_BODY && pMeas->u8Dim >= 3) {
        s_magBody[0] = pMeas->fVal[0];
        s_magBody[1] = pMeas->fVal[1];
        s_magBody[2] = pMeas->fVal[2];
        s_lastMagUs  = pMeas->u64TimestampSampleUs;
        s_hasMag     = true;
        s_magUpdated = true;
    }
    /* GPS 速度量测：缓存最新 NED 速度 (m/s)，水平速度死算+互补在 step 内执行。
     * 注：垂直速度保持气压+加计（GPS vz 对垂向更噪），故仅缓存不消费 vz。 */
    if (pMeas->u8Type == MEAS_GPS_VEL_NED && pMeas->u8Dim >= 3) {
        s_gpsVelNed[0] = pMeas->fVal[0];
        s_gpsVelNed[1] = pMeas->fVal[1];
        s_gpsVelNed[2] = pMeas->fVal[2];
        s_lastGpsVelUs  = pMeas->u64TimestampSampleUs;
        s_hasGpsVel     = true;
        s_gpsVelUpdated = true;
    }
    /* GPS 位置量测：缓存最新 NED 位置 (m, 相对 Home)，水平位置死算+互补在 step 内执行。
     * 注：垂直位置保持气压（GPS down 与气压相对基准不一致，故仅缓存不消费 down）。 */
    if (pMeas->u8Type == MEAS_GPS_POS_NED && pMeas->u8Dim >= 3) {
        s_gpsPosNed[0] = pMeas->fVal[0];
        s_gpsPosNed[1] = pMeas->fVal[1];
        s_gpsPosNed[2] = pMeas->fVal[2];
        s_lastGpsPosUs  = pMeas->u64TimestampSampleUs;
        s_hasGpsPos     = true;
        s_gpsPosUpdated = true;
    }
    /* MEAS_FLOW_* / MEAS_RANGE_*：首飞 CF 基线不消费（后续批次接入） */
    return true;
}

/* 执行姿态互补滤波并输出统一状态总线（250Hz 调度） */
static void CfStep(uint64_t nowUs, TNavStateBus *pOutState)
{
    if (pOutState == NULL) return;

    memset(pOutState, 0, sizeof(*pOutState));
    pOutState->u64TimestampUs = nowUs;

    if (!s_hasImu) {
        /* 尚无 IMU：输出零状态 + 全无效标志，控制器据此回退安全输出 */
        return;
    }

    /* dt：IMU 采样时刻差（保护异常） */
    float dt = (s_lastImuUs != 0U)
             ? (float)(s_imu.u64TimestampUs - s_lastImuUs) * 1e-6f
             : 0.004f;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.004f;
    s_lastImuUs = s_imu.u64TimestampUs;

    /* 陀螺角速率（rad/s，FRD 右手） */
    float gx = s_imu.fGyroRadS[0];
    float gy = s_imu.fGyroRadS[1];
    float gz = s_imu.fGyroRadS[2];

    /* 加速度计反解 roll/pitch（rad，静置有效，机动时由陀螺主导） */
    float ax = s_imu.fAccMss[0];
    float ay = s_imu.fAccMss[1];
    float az = s_imu.fAccMss[2];
    float accRollRad  = atan2f(-ay, -az);
    float accPitchRad = atan2f( ax, sqrtf(ay * ay + az * az));

    /* 加计模长门控：模长≈g 时反解姿态才可信（自由落体/剧烈振动时退回纯陀螺积分） */
    float accNorm  = sqrtf(ax * ax + ay * ay + az * az);
    bool  accValid = (accNorm >= ACC_NORM_MIN_GATE) && (accNorm <= ACC_NORM_MAX_GATE);

    /* 陀螺积分 + 加速度计互补 */
    float k = s_bFastGround ? AFC6_CF_FAST_GROUND_GYRO_TRUST : s_gyroTrust;
    if (accValid) {
        s_rollRad  = k * (s_rollRad  + gx * dt) + (1.0f - k) * accRollRad;
        s_pitchRad = k * (s_pitchRad + gy * dt) + (1.0f - k) * accPitchRad;
    } else {
        /* 加计不可信：短期纯陀螺积分（roll/pitch 短期漂移小，长期由磁/气压/GPS 兜底） */
        s_rollRad  = s_rollRad  + gx * dt;
        s_pitchRad = s_pitchRad + gy * dt;
    }
    /* 航向：陀螺积分 + 磁力计倾斜补偿互补（模长门控 + 新鲜度门控，异常退回纯陀螺） */
    s_yawRad = WrapPi(s_yawRad + gz * dt);
    if (s_magUpdated && s_hasMag) {
        s_magUpdated = false;
        bool magValid = false;
        float magHeading = MagTiltCompensatedHeading(s_magBody, s_rollRad, s_pitchRad, &magValid);
        bool magFresh = (s_lastMagUs <= nowUs) && ((nowUs - s_lastMagUs) <= MAG_MAX_AGE_US);
        if (magValid && magFresh) {
            float err = WrapPi(magHeading - s_yawRad);
            s_yawRad = WrapPi(s_yawRad + (1.0f - k) * err);
        }
    }

    /* 水平速度：机体比力 → NED 水平加速度死算（250Hz 积分）+ GPS 速度互补校正（10Hz） */
    bool gpsVelFresh = false;   /* GPS 速度是否新鲜（供 u8XyVelValid 与重捕获快照判据） */
    {
        float cy = cosf(s_yawRad),   sy = sinf(s_yawRad);
        float cp = cosf(s_pitchRad), sp = sinf(s_pitchRad);
        float cr = cosf(s_rollRad),  sr = sinf(s_rollRad);

        /* DCM R_nb = Rz(ψ)Ry(θ)Rx(φ) 的北/东两行；比力水平分量即水平真加速度（重力无水平分量） */
        float aNorth = (cy * cp)                * ax
                     + (cy * sp * sr - sy * cr) * ay
                     + (cy * sp * cr + sy * sr) * az;
        float aEast  = (sy * cp)                * ax
                     + (sy * sp * sr + cy * cr) * ay
                     + (sy * sp * cr - cy * sr) * az;
        s_velNorthMps += aNorth * dt;
        s_velEastMps  += aEast  * dt;

        gpsVelFresh = s_hasGpsVel && (s_lastGpsVelUs <= nowUs)
                   && ((nowUs - s_lastGpsVelUs) <= GPS_VEL_MAX_AGE_US);
        if (s_gpsVelUpdated) {
            s_gpsVelUpdated = false;
            if (gpsVelFresh) {
                if (s_gpsVelWasFresh) {
                    /* 连续有效：互补校正，GPS 缓慢拉回死算漂移 */
                    float g = GPS_VEL_TRUST;
                    s_velNorthMps = g * s_velNorthMps + (1.0f - g) * s_gpsVelNed[0];
                    s_velEastMps  = g * s_velEastMps  + (1.0f - g) * s_gpsVelNed[1];
                } else {
                    /* 断连重捕获：直接快照 GPS，消除死算累积漂移 */
                    s_velNorthMps = s_gpsVelNed[0];
                    s_velEastMps  = s_gpsVelNed[1];
                }
            }
        }
        s_gpsVelWasFresh = gpsVelFresh;
    }

    /* 水平位置：融合速度积分死算（250Hz）+ GPS 位置互补校正（10Hz，相对 Home） */
    bool gpsPosFresh = false;
    {
        s_posNorthM += s_velNorthMps * dt;
        s_posEastM  += s_velEastMps  * dt;

        gpsPosFresh = s_hasGpsPos && (s_lastGpsPosUs <= nowUs)
                   && ((nowUs - s_lastGpsPosUs) <= GPS_POS_MAX_AGE_US);
        if (s_gpsPosUpdated) {
            s_gpsPosUpdated = false;
            if (gpsPosFresh) {
                if (s_gpsPosWasFresh) {
                    /* 连续有效：互补校正，GPS 缓慢拉回死算漂移 */
                    float g = GPS_POS_TRUST;
                    s_posNorthM = g * s_posNorthM + (1.0f - g) * s_gpsPosNed[0];
                    s_posEastM  = g * s_posEastM  + (1.0f - g) * s_gpsPosNed[1];
                } else {
                    /* 断连重捕获：直接快照 GPS，消除死算累积漂移 */
                    s_posNorthM = s_gpsPosNed[0];
                    s_posEastM  = s_gpsPosNed[1];
                }
            }
        }
        s_gpsPosWasFresh = gpsPosFresh;
    }

    /* 输出姿态 */
    pOutState->fEulerRad[0] = s_rollRad;
    pOutState->fEulerRad[1] = s_pitchRad;
    pOutState->fEulerRad[2] = s_yawRad;
    EulerToQuat(s_rollRad, s_pitchRad, s_yawRad, pOutState->fQuatNb);

    /* 输出高度/垂直速度（NED 向下为正：fPosNed[2]=-altM，fVelNed[2]=-velZMps） */
    pOutState->fPosNed[0] = s_posNorthM;
    pOutState->fPosNed[1] = s_posEastM;
    pOutState->fPosNed[2] = -s_altM;
    pOutState->fVelNed[0] = s_velNorthMps;
    pOutState->fVelNed[1] = s_velEastMps;
    pOutState->fVelNed[2] = -s_velZMps;

    /* 陀螺零偏：CF 不做零偏估计，恒 0（零偏由标定/ESKF 承担） */
    pOutState->fGyroBiasRadS[0] = 0.0f;
    pOutState->fGyroBiasRadS[1] = 0.0f;
    pOutState->fGyroBiasRadS[2] = 0.0f;

    /* 分级健康度：姿态/航向/高度恒有效；水平速度/位置按 GPS 量测新鲜度置位 */
    pOutState->u8AttValid   = 1U;
    pOutState->u8YawValid   = 1U;   /* 陀螺积分航向；磁力计有效时互补校正，异常退回陀螺（长期仍漂移） */
    pOutState->u8AltValid   = s_hasBaro ? 1U : 0U;
    pOutState->u8XyVelValid = gpsVelFresh ? 1U : 0U;
    pOutState->u8XyPosValid = gpsPosFresh ? 1U : 0U;
}

/* ============================ 估计器实例 ============================ */
const IAfcNavEstimator g_Afc6CfEstimator = {
    .name     = "Afc6Cf",
    .init     = CfInit,
    .reset    = CfReset,
    .pushImu  = CfPushImu,
    .pushMeas = CfPushMeas,
    .step     = CfStep,
};

/* CF 专属：互补滤波信任度（与运动控制层参数共享） */
void Afc6CfEstimatorSetGyroTrust(float gyroTrust)
{
    if (gyroTrust > 0.0f && gyroTrust <= 1.0f) {
        s_gyroTrust = gyroTrust;
    }
}

/* CF 专属：地面快速收敛模式（对齐 AFC-6 dcm_fast_ground_gains） */
void Afc6CfEstimatorSetFastGround(bool bFast)
{
    s_bFastGround = bFast;
}
