/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MemsImuPro.c
 * 描    述 ： AFC-7 MEMS 惯导信号滤波与双余度仲裁算法工具库实现 (FPU 极速寄存器优化版)
 *            —— 纯数学计算与状态机，无动态内存分配，无硬件/ SHM 依赖。
 * 版    本 ： V7.04.261018
 *****************************************************************************/

/* 【核心加速 1】：对纯数学滤波与仲裁模块开启局部 O2 优化，
 * 强制编译器将 Biquad 滤波器和向量运算保留在 M33 硬件 FPU 寄存器 (s0-s31) 中，
 * 彻底消除 Debug(-O0) 模式下每行代码读写外部非缓存 DDR 栈的巨额开销！ */
#pragma GCC optimize ("O2")

#include "MemsImuPro.h"
#include "AFCTestPerfObs.h"   /* perf_stats / PERF_START / PERF_END 埋点基础设施 */
#include "AFCTestCorrObs.h"        /* obs_corr 正确性观察值 (滤波 NaN/Inf 计数) */
#include <string.h>          /* memcpy */

#ifdef ARBITRATE_ETC_TEST_TIME_STUB
#include "stm32mp2xx.h"      /* DWT->CYCCNT (仅埋点测试期需要) */
#endif

/* ================= M33 高频数据区 ================= */
#if defined(__GNUC__)
#define AFC_M33_FAST_BSS \
    __attribute__((section(".m33_fast_bss"), aligned(8), used))
#else
#define AFC_M33_FAST_BSS
#endif

/* ======================= 内部滤波状态 ======================= */
/* 强制 4 字节对齐，确保硬件 FPU VLDR/VSTR 单指令直达 */
/* PT2滤波器状态：放入M33低延迟片上RAM */
// static MemsBiquadState
//     s_lpf[MEMS_IMU_COUNT][MEMS_SENSOR_TYPE_COUNT][MEMS_AXIS_COUNT]
//     AFC_M33_FAST_BSS;

// /* 滤波器类型：与滤波状态放在同一高速数据区 */
// static EMemsFilterType s_filterType
//     AFC_M33_FAST_BSS;

static MemsBiquadState s_lpf[MEMS_IMU_COUNT][MEMS_SENSOR_TYPE_COUNT][MEMS_AXIS_COUNT];

/* 滤波器类型：与滤波状态放在同一高速数据区 */
static EMemsFilterType s_filterType;

/* ======================= 内部仲裁状态 ======================= */
typedef struct {
    MemsArbitrationConfig cfg;          /* 分歧容差 + 双滞回确认参数 */
    float     gyroTolSq;                /* 预计算的陀螺分歧容差平方 (消灭每帧 sqrtf) */
    float     accTolSq;                 /* 预计算的加计分歧容差平方 (消灭每帧 sqrtf) */
    float     refGyro[3];               /* 4字节对齐的健康基准（分歧/锁定期冻结，融合态滚动） */
    float     refAcc[3];                /* 4字节对齐的健康基准 */
    bool      lastValid;                /* 基准是否已初始化（首帧分歧安全回退融合） */
    uint8_t   faultCount;               /* 连续分歧帧计数（进入单源锁定的滞回） */
    uint8_t   stableCount;              /* 连续一致帧计数（退出单源锁定的滞回） */
    uint8_t   selectedSource;           /* 0=融合态, 1=锁定主惯导, 2=锁定备惯导 */
} MemsArbitratorState;

static MemsArbitratorState s_arb __attribute__((aligned(4)));

/* 仲裁内部观测快照（把仲裁已计算的分歧判据传出，供正确性观察；仅记录，不重算） */
static MemsArbObs s_arbObs = {0.0f, 0.0f, 0U, 0U, 0U};

/* 4字节对齐的本地影子结构，用于一次性批量读写 packed 的 TImuData，消灭 LDRB/STRB 字节拆分 */
typedef struct __attribute__((aligned(4))) {
    float    fGyro[3];
    float    fAcc[3];
    float    fTemp;
    uint64_t u64TimeSampleUs;
} AlignedImu_t;

/* ======================= 内部极速内联数学原语 ======================= */

/** @brief 硬件 FPU 单指令开方 (VSQRT.F32，仅 14 cycles，仅在故障分支使用) */
__attribute__((always_inline)) static inline float MemsFastSqrtf(float x)
{
    if (x <= 0.0f) {
        return 0.0f;
    }
#if defined(__VFP_FP__) && !defined(__SOFTFP__)
    float res;
    __asm volatile ("vsqrt.f32 %0, %1" : "=t"(res) : "t"(x));
    return res;
#else
    return sqrtf(x);
#endif
}

/** @brief 三轴向量欧氏距离的平方（纯乘加，5 cycles，零开方开销） */
__attribute__((always_inline)) static inline float MemsVectorDiffSq(const float a[3], const float b[3])
{
    float dx = a[0] - b[0];
    float dy = a[1] - b[1];
    float dz = a[2] - b[2];
    return (dx * dx) + (dy * dy) + (dz * dz);
}

/** @brief 从 packed 的 TImuData 快速提取到 4 字节对齐的寄存器/结构中 */
__attribute__((always_inline)) static inline void MemsLoadAlignedImu(const TImuData *src, AlignedImu_t *dst)
{
    /* 利用 memcpy 让编译器在 O2 下生成最优的对齐/非对齐硬件字加载指令 (LDR) */
    memcpy(dst->fGyro, src->fGyro, 3U * sizeof(float));
    memcpy(dst->fAcc,  src->fAcc,  3U * sizeof(float));
    memcpy(&dst->fTemp, &src->fTemp, sizeof(float));
    dst->u64TimeSampleUs = src->u64TimeSampleUs;
}

/** @brief 将 4 字节对齐的计算结果一次性写回 packed 的 TImuData */
__attribute__((always_inline)) static inline void MemsStoreAlignedImu(const AlignedImu_t *src, TImuData *dst)
{
    memcpy(dst->fGyro, src->fGyro, 3U * sizeof(float));
    memcpy(dst->fAcc,  src->fAcc,  3U * sizeof(float));
    memcpy(&dst->fTemp, &src->fTemp, sizeof(float));
    dst->u64TimeSampleUs = src->u64TimeSampleUs;
}

/** @brief 仲裁状态复位（同时预计算阈值平方） */
static void MemsArbitratorReset(const MemsArbitrationConfig *config)
{
    if (config != NULL) {
        s_arb.cfg = *config;
        /* 防御：重入滞回未配置（0）时沿用确认帧数，保证双滞回对称、语义完整 */
        if (s_arb.cfg.faultReentryCount == 0U) {
            s_arb.cfg.faultReentryCount = s_arb.cfg.faultConfirmCount;
        }
    } else {
        s_arb.cfg.gyroDivergenceTol = MEMS_ARB_DEFAULT_GYRO_TOL_RAD_S;
        s_arb.cfg.accDivergenceTol  = MEMS_ARB_DEFAULT_ACC_TOL_M_S2;
        s_arb.cfg.faultConfirmCount = MEMS_ARB_DEFAULT_CONFIRM_COUNT;
        s_arb.cfg.faultReentryCount = MEMS_ARB_DEFAULT_REENTRY_COUNT;
    }

    s_arb.gyroTolSq     = s_arb.cfg.gyroDivergenceTol * s_arb.cfg.gyroDivergenceTol;
    s_arb.accTolSq      = s_arb.cfg.accDivergenceTol  * s_arb.cfg.accDivergenceTol;
    s_arb.lastValid     = false;
    s_arb.faultCount    = 0U;
    s_arb.stableCount   = 0U;
    s_arb.selectedSource = 0U;
}

/* ======================= 公共 API：滤波 ======================= */

bool MemsLowPassFilterInit(EMemsFilterType filterType, float sampleFreq42688Hz,  float sampleFreq20602Hz, float cutoffFreqHz)
{
     if ((sampleFreq42688Hz <= 0.0f) || (sampleFreq20602Hz <= 0.0f)) {
        return false;
    }

    s_filterType = filterType;

    /* 各惯组独立采样频率（按枚举顺序 MEMS_IMU_42688 / MEMS_IMU_20602 一一对应）：
     * 主惯导 ICM42688 = 2kHz，备惯导 ICM20602 = 1kHz，与速率稳定层中断分频读取策略一致。 */
    const float sampleFreqHz[MEMS_IMU_COUNT] = { sampleFreq42688Hz, sampleFreq20602Hz };

    for (uint8_t imu = 0U; imu < MEMS_IMU_COUNT; imu++) {
        for (uint8_t type = 0U; type < MEMS_SENSOR_TYPE_COUNT; type++) {
            for (uint8_t axis = 0U; axis < MEMS_AXIS_COUNT; axis++) {
                MemsBiquadSetCutoff(&s_lpf[imu][type][axis], sampleFreqHz[imu], cutoffFreqHz);
            }
        }
    }

    MemsArbitratorReset(NULL);
    return true;
}

float MemsLowPassFilter(EMemsImuId imuId,
                        EMemsSensorType sensorType,
                        EMemsAxis axis,
                        float rawFloatVal)
{
    if ((imuId >= MEMS_IMU_COUNT) ||
        (sensorType >= MEMS_SENSOR_TYPE_COUNT) ||
        (axis >= MEMS_AXIS_COUNT)) {
        return rawFloatVal;
    }

    if (s_filterType == MEMS_FILTER_TYPE_PT2) {
        return MemsBiquadApply(&s_lpf[imuId][sensorType][axis], rawFloatVal);
    }
    return rawFloatVal;
}

void MemsLowPassFilter6Axis(EMemsImuId imuId, const float gyroIn[3], const float accIn[3], float gyroOut[3], float accOut[3])
{
    if ((gyroIn == NULL) ||
        (accIn == NULL) ||
        (gyroOut == NULL) ||
        (accOut == NULL)) {
        return;
    }

    if ((unsigned)imuId >= MEMS_IMU_COUNT ||
        s_filterType != MEMS_FILTER_TYPE_PT2) {

        for (uint32_t i = 0U; i < 3U; i++) {
            gyroOut[i] = gyroIn[i];
            accOut[i]  = accIn[i];
        }

        return;
    }

    MemsBiquadState *gyroF =
        &s_lpf[imuId][MEMS_SENSOR_GYRO][0];

    MemsBiquadState *accF =
        &s_lpf[imuId][MEMS_SENSOR_ACC][0];

    gyroOut[0] = MemsBiquadApply(&gyroF[0], gyroIn[0]);
    gyroOut[1] = MemsBiquadApply(&gyroF[1], gyroIn[1]);
    gyroOut[2] = MemsBiquadApply(&gyroF[2], gyroIn[2]);

    accOut[0] = MemsBiquadApply(&accF[0], accIn[0]);
    accOut[1] = MemsBiquadApply(&accF[1], accIn[1]);
    accOut[2] = MemsBiquadApply(&accF[2], accIn[2]);

#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    /* 滤波输出 NaN/Inf 检测：Biquad 系数发散时输出非有限值，应恒为 0 (仅观测，不改业务流) */
    {
        bool isNonFinite = false;
        for (uint32_t i = 0U; i < 3U; i++) {
            if (!isfinite(gyroOut[i]) || !isfinite(accOut[i])) {
                isNonFinite = true;
                break;
            }
        }
        if (isNonFinite) {
            obs_corr[(imuId == MEMS_IMU_42688) ? OBS_IDX_42688_FILTER_NAN_CNT
                                                : OBS_IDX_20602_FILTER_NAN_CNT]++;
        }
    }
#endif
}

/* ======================= 公共 API：双余度仲裁 ======================= */

void MemsArbitrationInit(const MemsArbitrationConfig *config)
{
    MemsArbitratorReset(config);
}

/* ======================= 仲裁内部辅助（引用文件级 s_arb） ======================= */

/* 健康基准更新为指定源（仅融合态滚动、选源切换时调用；分歧/锁定期不调用以冻结基准） */
static inline void MemsArbUpdateRef(const AlignedImu_t *src)
{
    memcpy(s_arb.refGyro, src->fGyro, sizeof(s_arb.refGyro));
    memcpy(s_arb.refAcc,  src->fAcc,  sizeof(s_arb.refAcc));
}

/* 输出锁定源（SELECTED 态：分歧或一致未达重入阈值时仍输出该源，杜绝主备抖动） */
static inline void MemsArbSelectSource(const AlignedImu_t *imu1,
                                       const AlignedImu_t *imu2,
                                       TImuData *outputData)
{
    const AlignedImu_t *sel = (s_arb.selectedSource == 1U) ? imu1 : imu2;
    MemsStoreAlignedImu(sel, outputData);
}

/* 双路均值融合 + 输出 + 基准滚动 + 复位滞回计数（FUSED 态与重融合复用，返回 void，PERF_END 由调用方负责） */
static inline void MemsArbFuse(const AlignedImu_t *imu1,
                               const AlignedImu_t *imu2,
                               AlignedImu_t *fused,
                               TImuData *outputData)
{
    for (int i = 0; i < 3; i++) {
        fused->fGyro[i] = 0.5f * (imu1->fGyro[i] + imu2->fGyro[i]);
        fused->fAcc[i]  = 0.5f * (imu1->fAcc[i]  + imu2->fAcc[i]);
    }
    fused->fTemp = 0.5f * (imu1->fTemp + imu2->fTemp);
    fused->u64TimeSampleUs = (imu1->u64TimeSampleUs >= imu2->u64TimeSampleUs)
                           ? imu1->u64TimeSampleUs : imu2->u64TimeSampleUs;
    MemsStoreAlignedImu(fused, outputData);
    MemsArbUpdateRef(fused);
    s_arb.lastValid      = true;
    s_arb.faultCount     = 0U;
    s_arb.stableCount    = 0U;
    s_arb.selectedSource = 0U;
}

EMemsArbitrationResult MemsDataArbitrate(const TImuData *imu1Data,
                                         const TImuData *imu2Data,
                                         TImuData *outputData)
{
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_START();
#endif
    if (outputData == NULL) {
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
        return MEMS_ARB_HOLD;
    }

    if ((imu1Data == NULL) && (imu2Data == NULL)) {
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
        return MEMS_ARB_HOLD;
    }

    /* 仅单路有效：透传 + 基准切到该源 + 复位状态机回融合态 */
    if (imu1Data == NULL) {
        AlignedImu_t a2;
        MemsLoadAlignedImu(imu2Data, &a2);
        MemsStoreAlignedImu(&a2, outputData);
        MemsArbUpdateRef(&a2);
        s_arb.lastValid      = true;
        s_arb.faultCount     = 0U;
        s_arb.stableCount    = 0U;
        s_arb.selectedSource = 0U;
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
        return MEMS_ARB_BACKUP;
    }

    if (imu2Data == NULL) {
        AlignedImu_t a1;
        MemsLoadAlignedImu(imu1Data, &a1);
        MemsStoreAlignedImu(&a1, outputData);
        MemsArbUpdateRef(&a1);
        s_arb.lastValid      = true;
        s_arb.faultCount     = 0U;
        s_arb.stableCount    = 0U;
        s_arb.selectedSource = 0U;
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
        return MEMS_ARB_PRIMARY;
    }

    /* 1. 一次性将双路 IMU 提取到 4 字节对齐的寄存器结构中（消除字节级 DDR 访问） */
    AlignedImu_t imu1, imu2, fused;
    MemsLoadAlignedImu(imu1Data, &imu1);
    MemsLoadAlignedImu(imu2Data, &imu2);

    /* 2. 双路分歧度量：平方距离与预计算容差平方比较（常态帧零 sqrtf） */
    const float gyroDivSq = MemsVectorDiffSq(imu1.fGyro, imu2.fGyro);
    const float accDivSq  = MemsVectorDiffSq(imu1.fAcc,  imu2.fAcc);
    s_arbObs.gyroDivSq = gyroDivSq;   /* 观测传出：仅记录仲裁已算好的分歧判据 */
    s_arbObs.accDivSq   = accDivSq;
    const bool  agree     = (gyroDivSq <= s_arb.gyroTolSq) && (accDivSq <= s_arb.accTolSq);

    if (s_arb.selectedSource == 0U) {
        /* ============ 融合态（FUSED / PENDING） ============ */
        if (agree || !s_arb.lastValid) {
            /* 一致（或基准未初始化，首帧分歧安全回退）：均值融合 + 基准滚动 */
            MemsArbFuse(&imu1, &imu2, &fused, outputData);
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
            PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
            return MEMS_ARB_FUSED;
        }

        /* 分歧：进入确认期。基准冻结，输出 HOLD（不写 output，保持上一好值） */
        s_arb.faultCount++;
        if (s_arb.faultCount >= s_arb.cfg.faultConfirmCount) {
            /* 达到确认帧数：对【冻结的】基准比较，选更近者为健康源并锁定 */
            const float dev1 = MemsFastSqrtf(MemsVectorDiffSq(imu1.fGyro, s_arb.refGyro))
                             + MemsFastSqrtf(MemsVectorDiffSq(imu1.fAcc,  s_arb.refAcc));
            const float dev2 = MemsFastSqrtf(MemsVectorDiffSq(imu2.fGyro, s_arb.refGyro))
                             + MemsFastSqrtf(MemsVectorDiffSq(imu2.fAcc,  s_arb.refAcc));

            if (dev1 <= dev2) {
                MemsStoreAlignedImu(&imu1, outputData);
                MemsArbUpdateRef(&imu1);
                s_arb.selectedSource = 1U;
            } else {
                MemsStoreAlignedImu(&imu2, outputData);
                MemsArbUpdateRef(&imu2);
                s_arb.selectedSource = 2U;
            }
            s_arb.lastValid  = true;
            s_arb.faultCount = 0U;
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
            PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
            return (s_arb.selectedSource == 1U) ? MEMS_ARB_PRIMARY : MEMS_ARB_BACKUP;
        }

        /* 未达确认：HOLD，不写 output */
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
        return MEMS_ARB_HOLD;
    }

    /* ============ 锁定态（SELECTED） ============ */
    if (agree) {
        s_arb.stableCount++;
        if (s_arb.stableCount >= s_arb.cfg.faultReentryCount) {
            /* 连续一致达重入阈值：重融合 + 基准滚动 + 复位状态 */
            MemsArbFuse(&imu1, &imu2, &fused, outputData);
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
            PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
            return MEMS_ARB_FUSED;
        }
    } else {
        s_arb.stableCount = 0U;   /* 分歧打断连续一致计数，重融合须重新连续计 */
    }
    /* 分歧、或一致未达重入阈值：仍锁定选中源，不抖 */
    MemsArbSelectSource(&imu1, &imu2, outputData);
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_END(PERF_IDX_MEMSDATAARBITRATE);
#endif
    return (s_arb.selectedSource == 1U) ? MEMS_ARB_PRIMARY : MEMS_ARB_BACKUP;
}

/* 读取仲裁内部观测：把仲裁已计算的分歧判据传出，供运行后 AI 判定正确性 */
void MemsArbitrateGetObs(MemsArbObs *out)
{
    if (out == NULL) {
        return;
    }
    out->gyroDivSq      = s_arbObs.gyroDivSq;
    out->accDivSq       = s_arbObs.accDivSq;
    out->selectedSource = s_arb.selectedSource;
    out->faultCount     = s_arb.faultCount;
    out->stableCount    = s_arb.stableCount;
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/