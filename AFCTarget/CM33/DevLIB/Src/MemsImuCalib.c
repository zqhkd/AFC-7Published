/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MemsImuCalib.c
 * 描    述 ： AFC-7 MEMS 惯导标定补偿与陀螺动态零偏工具库实现
 *           —— 纯数学计算与状态机，无动态内存分配，无硬件 / SHM 依赖。
 * 版    本 ： V7.01.261007
 *****************************************************************************/
#include "MemsImuCalib.h"
#include <string.h>   /* memset / memcpy */

/* ======================= 内部常量 ======================= */
#define MEMS_CALIB_AXIS_COUNT  3U

/** @brief 判断 3×3 补偿矩阵是否为单位阵（单位阵时补偿退化为纯减法，跳过矩阵乘加） */
static inline bool MemsIsIdentityScale3x3(const float scale[9])
{
    return (scale[0] == 1.0f && scale[1] == 0.0f && scale[2] == 0.0f &&
            scale[3] == 0.0f && scale[4] == 1.0f && scale[5] == 0.0f &&
            scale[6] == 0.0f && scale[7] == 0.0f && scale[8] == 1.0f);
}

/* ======================= 模块级补偿上下文（双路独立实例） ======================= */
/* 两路 IMU 各自持有独立补偿上下文，实现“同一通用函数双实例化”。
 * 状态仅存于本文件内的静态数组（.bss 上电零初始化），对外经指针传递；
 * 通用函数 MemsCompensate3Axis / MemsGyroDynamicBiasUpdate 本身不含任何全局状态。 */
static MemsImuCompCtx s_ctx[MEMS_IMU_COUNT];

/* 飞行阶段：调度任务（1kHz）写、极速中断（2kHz）读，故标记 volatile */
static volatile EMemsCalibPhase s_phase = PHASE_STANDBY;
static uint32_t s_armingStepCount = 0U;   /* ARMING 阶段步数计数 (1kHz 调度，超时判失败) */

/* 统一解锁/上锁请求（供标校状态机消费）：由运动控制层 50Hz 慢环经 MemsImuCalibSetArmRequest
 * 写入，本模块 1kHz 调度读。与 s_phase 同跨任务共享，volatile 保证可见性。 */
static volatile uint8_t s_armRequest = AFC7_ARMCMD_NONE;

/* ======================= 内部辅助 ======================= */

/** @brief 重置单路陀螺零偏窗口 + 锁存零偏（进入 ARMING / 上锁退回时调用） */
static void MemsImuCalibResetGyro(MemsImuCompCtx *pCtx)
{
    memset(&pCtx->gyroCalib, 0, sizeof(pCtx->gyroCalib));
    pCtx->gyroCalib.targetSamples = MEMS_CALIB_GYRO_WINDOW_SAMPLES;
    pCtx->gyroCalib.varianceTol   = pCtx->varTol;   /* 逐器件阈值 (SHM 下发或内部缺省) */

    /* 锁存的动态零偏一并清零，待下一次收敛后重新锁存 */
    pCtx->gyroBias[0] = 0.0f;
    pCtx->gyroBias[1] = 0.0f;
    pCtx->gyroBias[2] = 0.0f;
}

/* ======================= Level 1：通用三轴补偿 ======================= */

void MemsCompensate3Axis(const float raw[3], const float bias[3],
                         const float scale[9], float out[3])
{
    uint8_t i, j;

    if ((raw == NULL) || (out == NULL)) {
        return;
    }

    if (scale == NULL) {
        /* 单位阵：out[i] = raw[i] - bias[i]（bias NULL 视为 0，即陀螺 scale=1.0 的退化） */
        for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
            float b = (bias != NULL) ? bias[i] : 0.0f;
            out[i] = raw[i] - b;
        }
        return;
    }

    /* 3×3 行主序矩阵补偿：out = M · (raw - bias)，修正轴间交叉耦合/非正交 */
    for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
        float acc = 0.0f;
        for (j = 0U; j < MEMS_CALIB_AXIS_COUNT; j++) {
            float d = raw[j] - ((bias != NULL) ? bias[j] : 0.0f);
            acc += scale[i * MEMS_CALIB_AXIS_COUNT + j] * d;
        }
        out[i] = acc;
    }
}

/* ======================= Level 1：陀螺动态零偏（滑动窗口方差） ======================= */

void MemsGyroDynamicBiasUpdate(MemsGyroBiasCalibState *pState, const float gyro[3])
{
    uint8_t i;
    float  n;
    float  mean;
    float  var;
    float  maxVar;

    if ((pState == NULL) || (gyro == NULL)) {
        return;
    }
    if (pState->bComplete || pState->bFault) {
        return;   /* 已收敛或已判故障，冻结窗口 */
    }
    if (pState->targetSamples == 0U) {
        return;   /* 非法窗口，防除零 */
    }

    /* 在线累加：sum / sumSq 支撑 E[x] 与 E[x²] 的在线方差 */
    pState->sampleCount++;
    for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
        pState->sum[i]   += gyro[i];
        pState->sumSq[i] += gyro[i] * gyro[i];
    }

    if (pState->sampleCount < pState->targetSamples) {
        return;   /* 样本不足，继续累积 */
    }

    /* 窗口满：在线方差 var = E[x²] - E[x]²，取三轴最大者判定静止 */
    n = (float)pState->targetSamples;
    maxVar = 0.0f;
    for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
        mean = pState->sum[i] / n;
        var  = (pState->sumSq[i] / n) - (mean * mean);
        if (var < 0.0f) {
            var = 0.0f;   /* 浮点截断导致的负方差钳零 */
        }
        if (var > maxVar) {
            maxVar = var;
        }
    }

    if (maxVar <= pState->varianceTol) {
        /* 静止收敛：先写零偏，再置完成标志（跨任务读侧见标志即保证零偏已就绪） */
        for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
            pState->bias[i] = pState->sum[i] / n;
        }
        /* 零偏量级门控：静止但锁存零偏绝对值超限 → 器件异常，判故障而非照常锁存 */
        bool bBiasSane = true;
        for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
            if ((pState->bias[i] > MEMS_CALIB_GYRO_BIAS_MAX_RAD_S) ||
                (pState->bias[i] < -MEMS_CALIB_GYRO_BIAS_MAX_RAD_S)) {
                bBiasSane = false;
                break;
            }
        }
        if (bBiasSane) {
            pState->bComplete = true;
        } else {
            for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
                pState->bias[i] = 0.0f;
            }
            pState->bFault = true;   /* 静止但零偏量级异常：判定该器件陀螺异常 */
        }
    } else {
        /* 超差（未静止）：窗口重置重来，等待真正静止 */
        pState->sampleCount = 0U;
        for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
            pState->sum[i]   = 0.0f;
            pState->sumSq[i] = 0.0f;
            pState->bias[i]  = 0.0f;
        }
        pState->resetCount++;
        if (pState->resetCount > MEMS_CALIB_GYRO_MAX_RESET) {
            pState->bFault = true;   /* 反复超差：判定该器件陀螺零偏标定失败 */
        }
    }
}

/* ======================= Level 2/3：补偿上下文 + 状态机 ======================= */

void MemsImuCalibInit(void)
{
    uint8_t id;

    for (id = 0U; id < MEMS_IMU_COUNT; id++) {
        MemsImuCompCtx *pCtx = &s_ctx[id];
        memset(pCtx, 0, sizeof(*pCtx));

        /* 加计/陀螺 3×3 矩阵缺省单位阵，零偏缺省 0（标定参数下发前等价当前行为） */
        pCtx->accScale[0] = 1.0f;
        pCtx->accScale[4] = 1.0f;
        pCtx->accScale[8] = 1.0f;
        pCtx->gyroScale[0] = 1.0f;
        pCtx->gyroScale[4] = 1.0f;
        pCtx->gyroScale[8] = 1.0f;
        pCtx->bAccScaleIdentity  = true;   /* 缺省单位阵 */
        pCtx->bGyroScaleIdentity = true;

        pCtx->gyroCalib.targetSamples = MEMS_CALIB_GYRO_WINDOW_SAMPLES;
        pCtx->gyroCalib.varianceTol   = MEMS_CALIB_GYRO_VAR_TOL;
        pCtx->varTol                  = MEMS_CALIB_GYRO_VAR_TOL;   /* 逐器件可配置收敛阈值 (SHM 下发前缺省) */
    }

    s_phase = PHASE_STANDBY;
    s_armRequest = AFC7_ARMCMD_NONE;
}

void MemsImuCalibSetCalib(EMemsImuId id, const TImuCalib *pCalib)
{
    uint8_t i;

    if ((id >= MEMS_IMU_COUNT) || (pCalib == NULL)) {
        return;
    }

    for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
        s_ctx[id].accBias[i] = pCalib->fAccBias[i];
    }
    memcpy(s_ctx[id].accScale, pCalib->fAccScale, sizeof(s_ctx[id].accScale));
    memcpy(s_ctx[id].gyroScale, pCalib->fGyroScale, sizeof(s_ctx[id].gyroScale));
    memcpy(s_ctx[id].gyroStaticBias, pCalib->fGyroBias, sizeof(s_ctx[id].gyroStaticBias));
    s_ctx[id].bAccScaleIdentity  = MemsIsIdentityScale3x3(s_ctx[id].accScale);
    s_ctx[id].bGyroScaleIdentity = MemsIsIdentityScale3x3(s_ctx[id].gyroScale);
    if (pCalib->fGyroVarTol > 0.0f) {
        s_ctx[id].varTol = pCalib->fGyroVarTol;   /* 0 视为未配置，沿用缺省 */
    }

    /* fGyroBias 作为静态零偏第一轨：ARMED 前（起飞前窗口）生效；ARMED 后切换动态零偏 */
}

EMemsCalibPhase MemsImuCalibGetPhase(void)
{
    return s_phase;
}

void MemsImuCalibSetArmRequest(uint8_t u8ArmReq)
{
    s_armRequest = u8ArmReq;
}

void MemsImuCalibStateMachineStep(void)
{
    uint8_t id;

    switch (s_phase) {
        case PHASE_STANDBY:
            if (s_armRequest == AFC7_ARMCMD_ARM) {
                /* 收到解锁请求：进入拦截态，重置两路陀螺零偏窗口，开始高频采样 */
                for (id = 0U; id < MEMS_IMU_COUNT; id++) {
                    MemsImuCalibResetGyro(&s_ctx[id]);
                }
                s_armingStepCount = 0U;
                s_phase = PHASE_ARMING;
            }
            break;

        case PHASE_ARMING:
            s_armingStepCount++;
            if (MemsImuCalibIsGyroReady()) {
                /* 在场 IMU 的陀螺零偏均收敛：锁存动态零偏，放行解锁 */
                for (id = 0U; id < MEMS_IMU_COUNT; id++) {
                    s_ctx[id].gyroBias[0] = s_ctx[id].gyroCalib.bias[0];
                    s_ctx[id].gyroBias[1] = s_ctx[id].gyroCalib.bias[1];
                    s_ctx[id].gyroBias[2] = s_ctx[id].gyroCalib.bias[2];
                }
                s_phase = PHASE_ARMED;
            } else if (s_armRequest == AFC7_ARMCMD_DISARM) {
                /* 拦截途中撤回解锁请求：退回待机 */
                for (id = 0U; id < MEMS_IMU_COUNT; id++) {
                    MemsImuCalibResetGyro(&s_ctx[id]);
                }
                s_phase = PHASE_STANDBY;
            } else if ((s_armingStepCount > MEMS_CALIB_ARMING_TIMEOUT_STEPS) ||
                       MemsImuCalibIsGyroFault()) {
                /* 陀螺零偏标定失败 (窗口重置超限或全局超时)：进入故障态，挂起主控待处理 */
                s_phase = PHASE_FAULT;
            }
            break;

        case PHASE_ARMED:
            if (s_armRequest == AFC7_ARMCMD_DISARM) {
                /* 上锁：退回待机，重置窗口供下次解锁再校零 */
                for (id = 0U; id < MEMS_IMU_COUNT; id++) {
                    MemsImuCalibResetGyro(&s_ctx[id]);
                }
                s_phase = PHASE_STANDBY;
            }
            break;

        case PHASE_FAULT:
            if (s_armRequest == AFC7_ARMCMD_DISARM) {
                /* 标定失败仅能上锁复位退出，等待用户处理 */
                for (id = 0U; id < MEMS_IMU_COUNT; id++) {
                    MemsImuCalibResetGyro(&s_ctx[id]);
                }
                s_armingStepCount = 0U;
                s_phase = PHASE_STANDBY;
            }
            break;

        default:
            s_phase = PHASE_STANDBY;
            break;
    }
}

bool MemsImuCalibIsGyroReady(void)
{
    uint8_t id;
    bool    anyActive = false;

    /* 仅要求“在场”IMU（补偿环被调用过的）零偏收敛；
     * 单惯导调试（ICM20602 未启用）时只校验主惯导，不阻塞解锁。 */
    for (id = 0U; id < MEMS_IMU_COUNT; id++) {
        if (s_ctx[id].bActive) {
            anyActive = true;
            if (!s_ctx[id].gyroCalib.bComplete) {
                return false;
            }
        }
    }
    return anyActive;
}

bool MemsImuCalibIsGyroFault(void)
{
    uint8_t id;

    for (id = 0U; id < MEMS_IMU_COUNT; id++) {
        if (s_ctx[id].bActive && s_ctx[id].gyroCalib.bFault) {
            return true;
        }
    }
    return false;
}

uint8_t MemsImuCalibGetFaultMask(void)
{
    uint8_t id;
    uint8_t mask = 0U;

    for (id = 0U; id < MEMS_IMU_COUNT; id++) {
        if (s_ctx[id].bActive && s_ctx[id].gyroCalib.bFault) {
            mask |= (uint8_t)(1U << id);   /* bit0=ICM42688, bit1=ICM20602 */
        }
    }
    return mask;
}

void MemsImuCalibCompensate(EMemsImuId id, const TImuData *pRaw, TImuData *pOut)
{
    MemsImuCompCtx *pCtx;
    EMemsCalibPhase phase;
    float gyro[3];
    float acc[3];
    float corrGyro[3];
    float corrAcc[3];
    uint8_t i;

    if ((id >= MEMS_IMU_COUNT) || (pRaw == NULL) || (pOut == NULL)) {
        return;
    }

    pCtx = &s_ctx[id];
    pCtx->bActive = true;

    /* 先安全提取 packed 成员到本地对齐数组，规避 -Waddress-of-packed-member */
    for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
        gyro[i] = pRaw->fGyro[i];
        acc[i]  = pRaw->fAcc[i];
    }

    phase = s_phase;

    /* 加计补偿：始终走 SHM 静态零偏 + 3×3 补偿矩阵（单位阵时退化减法快路径） */
    MemsCompensate3Axis(acc, pCtx->accBias, (pCtx->bAccScaleIdentity) ? NULL : pCtx->accScale, corrAcc);

    /* 解锁拦截态：高频喂入原始陀螺，持续计算动态零偏（输出暂不扣零偏） */
    if (phase == PHASE_ARMING) {
        MemsGyroDynamicBiasUpdate(&pCtx->gyroCalib, gyro);
    }

    /* 陀螺补偿：scale 走 SHM 静态 3×3 矩阵（缺省单位阵）。
     * 零偏选择：ARMED 用动态锁存零偏（第二轨）；STANDBY/ARMING（起飞前窗口）用
     * SHM 静态零偏 gyroStaticBias（A35 标定第一轨）。 */
#ifdef AFC7_GYRO_SCALE_MATRIX
    MemsCompensate3Axis(gyro,
                        (phase == PHASE_ARMED) ? pCtx->gyroBias : pCtx->gyroStaticBias,
                        (pCtx->bGyroScaleIdentity) ? NULL : pCtx->gyroScale,
                        corrGyro);
#endif
    /* 陀螺仅减零偏（betaflight/pixhawk 同源），不校 3×3 交叉耦合，省矩阵乘加开销 */
    MemsCompensate3Axis(gyro,
                        (phase == PHASE_ARMED) ? pCtx->gyroBias : pCtx->gyroStaticBias,
                        NULL,
                        corrGyro);

    /* 逐元素写回 packed 结构体（避免取址引发非对齐指针告警） */
    pOut->u64TimeSampleUs = pRaw->u64TimeSampleUs;
    for (i = 0U; i < MEMS_CALIB_AXIS_COUNT; i++) {
        pOut->fGyro[i] = corrGyro[i];
        pOut->fAcc[i]  = corrAcc[i];
    }
    pOut->fTemp = pRaw->fTemp;
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
