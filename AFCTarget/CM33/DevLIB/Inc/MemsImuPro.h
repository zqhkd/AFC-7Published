/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MemsImuPro.h
 * 描    述 ： AFC-7 MEMS 惯导信号滤波与双余度仲裁算法工具库
 *           —— 纯数学计算与状态机，不调用任何 SPI/I2C 硬件接口，
 *           —— 不接触共享内存 SHM 推入操作。
 * 版    本 ： V7.03.260907
 *
 * 【算法渊源】
 *   主体滤波器严格复刻 AFC-6 成熟量产算法 LPF_2P（标准二阶双极点低通，
 *   Biquad / PT2，双线性变换 + Butterworth 阻尼 cos(pi/4)=0.7071）。
 *   该滤波器在 AFC-6 实机上已充分闭环飞行验证，相位/衰减特性一致。
 *
 * 【架构扩展性（参考 Betaflight 模块化思想）】
 *   1) EMemsFilterType 预留 PT1 / PT2 / NOTCH 类型标识，本次仅实现 PT2；
 *   2) MemsLowPassFilter() 内部以 switch 分发，为未来一阶/动态陷波预留
 *      插槽，接入时只需补齐对应 case，无需改动驱动层调用点。
 *****************************************************************************/
#ifndef __MEMS_IMU_PRO_H__
#define __MEMS_IMU_PRO_H__

#include <stdint.h>
#include <stdbool.h>
#include <math.h>           /* tanf / sqrtf / isfinite —— 纯数学，无硬件依赖 */

#include "AFCSHMTypes.h"    /* TImuData —— 仅作数据载体，不涉及 SHM 推入 */

/* ======================= 物理常量 ======================= */

#define MEMS_PI  3.14159265358979323846f   /**< 圆周率 (float) */

/* ======================= 枚举：通道标识 ======================= */

/** @brief IMU 身份标识（双余度） */
typedef enum {
    MEMS_IMU_42688 = 0,     /**< 主惯导 ICM42688 */
    MEMS_IMU_20602,         /**< 备惯导 ICM20602 */
    MEMS_IMU_COUNT          /**< 惯组总数 = 2（哨兵） */
} EMemsImuId;

/** @brief 传感器类型（滤波通道分组，温度不滤波） */
typedef enum {
    MEMS_SENSOR_ACC  = 0,   /**< 加速度计 */
    MEMS_SENSOR_GYRO = 1,   /**< 陀螺仪 */
    MEMS_SENSOR_TYPE_COUNT  /**< 类型总数 = 2（哨兵） */
} EMemsSensorType;

/** @brief 三轴标识 */
typedef enum {
    MEMS_AXIS_X = 0,        /**< X 轴 */
    MEMS_AXIS_Y = 1,        /**< Y 轴 */
    MEMS_AXIS_Z = 2,        /**< Z 轴 */
    MEMS_AXIS_COUNT         /**< 轴总数 = 3（哨兵） */
} EMemsAxis;

/** @brief 滤波器类型标识（Betaflight 模块化预留） */
typedef enum {
    MEMS_FILTER_TYPE_NONE   = 0,   /**< 直通，不过滤 */
    MEMS_FILTER_TYPE_PT1    = 1,   /**< 一阶低通（预留插槽，未实现） */
    MEMS_FILTER_TYPE_PT2    = 2,   /**< 二阶双极点低通（本版实现，AFC-6 同源） */
    MEMS_FILTER_TYPE_NOTCH  = 3    /**< 动态陷波（预留插槽，未实现） */
} EMemsFilterType;

/* ======================= 二阶低通（Biquad / PT2）状态 ======================= */

/** @brief 单通道二阶低通滤波器状态（Direct-Form II Transposed，AFC-6 同构）
 *
 * 差分方程（分母系数已取负号，故 apply 中直接相减）：
 *   d0 = x[n] - a1*d1 - a2*d2
 *   y[n] = b0*d0 + b1*d1 + b2*d2
 */
typedef struct {
    float cutoffHz;         /**< 当前截止频率 (Hz)，0 表示直通 */
    float b0;               /**< 分子系数 b0 */
    float b1;               /**< 分子系数 b1 */
    float b2;               /**< 分子系数 b2 */
    float a1;               /**< 分母系数 a1（已取负号） */
    float a2;               /**< 分母系数 a2（已取负号） */
    float d1;               /**< 延迟单元 z^-1（前一拍中间量） */
    float d2;               /**< 延迟单元 z^-2（前两拍中间量） */
} MemsBiquadState;

/* ======================= 双余度仲裁配置与结果 ======================= */

/** @brief 双余度仲裁结果（供上层故障可观测） */
typedef enum {
    MEMS_ARB_FUSED   = 0,   /**< 双余度一致，输出为融合均值 */
    MEMS_ARB_PRIMARY = 1,   /**< 仅主惯导有效 */
    MEMS_ARB_BACKUP  = 2,   /**< 仅备惯导有效 */
    MEMS_ARB_HOLD    = 3    /**< 双余度均异常，保持上次输出 */
} EMemsArbitrationResult;

/** @brief 双余度仲裁参数（分歧容差 + 双滞回确认） */
typedef struct {
    float   gyroDivergenceTol;  /**< 陀螺三轴欧氏分歧容差 (rad/s) */
    float   accDivergenceTol;   /**< 加计三轴欧氏分歧容差 (m/s^2) */
    uint8_t faultConfirmCount;  /**< 连续分歧确认帧数（进入单源锁定的滞回，防单帧抖动误切换） */
    uint8_t faultReentryCount;  /**< 连续一致确认帧数（退出单源锁定重融合的滞回，防主备抖动） */
} MemsArbitrationConfig;

/* 仲裁参数缺省值（可在 MemsArbitrationInit 覆盖） */
#define MEMS_ARB_DEFAULT_GYRO_TOL_RAD_S   0.5f    /**< 陀螺分歧容差 0.5 rad/s */
#define MEMS_ARB_DEFAULT_ACC_TOL_M_S2     1.0f    /**< 加计分歧容差 1.0 m/s^2 */
#define MEMS_ARB_DEFAULT_CONFIRM_COUNT    8U      /**< 8 帧连续分歧才确认故障（进入选源） */
#define MEMS_ARB_DEFAULT_REENTRY_COUNT    8U      /**< 8 帧连续一致才重融合（退出选源） */

/* ======================= 内联数学核心 ======================= */

/** @brief 二阶低通系数计算（严格复刻 AFC-6 LPF2P_set_cutoff_frequency）
 *
 * @param pF            滤波器状态指针
 * @param sampleFreqHz  采样频率 (Hz)，即 MemsLowPassFilter 的调用速率
 * @param cutoffFreqHz  截止频率 (Hz)，<= 0 时配置为直通
 *
 * @note 采用双线性变换 + 二阶 Butterworth（阻尼 cos(pi/4) = 1/sqrt(2)）。
 *       与 AFC-6 的差异仅在于系数由调用者传入、且重配时清零延迟单元以
 *       抑制换频冲击。
 */
static inline void MemsBiquadSetCutoff(MemsBiquadState *pF,
                                       float sampleFreqHz,
                                       float cutoffFreqHz)
{
    /* Butterworth 二阶阻尼系数 = cos(pi/4) = 1/sqrt(2)，与 AFC-6 的
     * cosf(PI/4.0f) 完全等价，预编译为常量省去一次 cosf 调用 */
    const float damping = 0.7071067811865476f;

    pF->cutoffHz = cutoffFreqHz;

    if (cutoffFreqHz <= 0.0f) {
        /* 截止频率非法或显式直通：b0=1，其余清零 */
        pF->b0 = 1.0f;
        pF->b1 = 0.0f;
        pF->b2 = 0.0f;
        pF->a1 = 0.0f;
        pF->a2 = 0.0f;
        pF->d1 = 0.0f;
        pF->d2 = 0.0f;
        return;
    }

    {
        float fr  = sampleFreqHz / cutoffFreqHz;
        float ohm = tanf(MEMS_PI / fr);
        float c   = 1.0f + 2.0f * damping * ohm + ohm * ohm;

        pF->b0 = ohm * ohm / c;
        pF->b1 = 2.0f * pF->b0;
        pF->b2 = pF->b0;
        pF->a1 = 2.0f * (ohm * ohm - 1.0f) / c;
        pF->a2 = (1.0f - 2.0f * damping * ohm + ohm * ohm) / c;

        /* 重配清零延迟单元，避免换频瞬间的阶跃冲击 */
        pF->d1 = 0.0f;
        pF->d2 = 0.0f;
    }
}

/** @brief 二阶低通滤波执行（严格复刻 AFC-6 LPF2P_apply）
 *
 * @param pF     滤波器状态指针
 * @param sample 当前输入样本（原始 ADC 计数或物理量均可，线性滤波）
 * @return 滤波后的输出样本
 *
 * @note 保留 AFC-6 的 NaN/Inf 防护：延迟中间量一旦非有限即回退为原始样本，
 *       防止系数或输入异常导致状态永久污染。
 */
static inline float MemsBiquadApply(MemsBiquadState *pF, float sample)
{
    float d0 = sample - pF->a1 * pF->d1 - pF->a2 * pF->d2;

    if (!isfinite(d0)) {
        d0 = sample;
    }

    float output = pF->b0 * d0 + pF->b1 * pF->d1 + pF->b2 * pF->d2;

    pF->d2 = pF->d1;
    pF->d1 = d0;

    return output;
}

/* ======================= 公共 API ======================= */

/** @brief 初始化双惯组 12 个独立二阶低通滤波器（各惯组独立采样频率 + 统一截止频率）
 *
 * 12 = 2 IMU × 6 通道（陀螺 X/Y/Z + 加计 X/Y/Z，温度不滤波）。
 * 同时复位双余度仲裁状态机（使用缺省仲裁参数）。
 *
 * 各惯组采样频率与其实际读取/滤波调用速率一致：
 *   ICM42688（主惯导）低通滤波采样频率 2kHz；
 *   ICM20602（备惯导）低通滤波采样频率 1kHz。
 *
 * @param filterType        滤波器类型，本版仅 MEMS_FILTER_TYPE_PT2 生效
 * @param sampleFreq42688Hz ICM42688 采样频率 (Hz)，即该惯导 ReadData / MemsLowPassFilter 的调用速率
 * @param sampleFreq20602Hz ICM20602 采样频率 (Hz)，即该惯导 ReadData / MemsLowPassFilter 的调用速率
 * @param cutoffFreqHz      统一截止频率 (Hz)
 * @return true 参数合法并完成初始化；false 参数非法（任一采样频率 <= 0）
 */
bool MemsLowPassFilterInit(EMemsFilterType filterType,
                           float sampleFreq42688Hz,
                           float sampleFreq20602Hz,
                           float cutoffFreqHz);

/** @brief 单轴滤波执行（4kHz 硬实时中断内调用，需极简高效）
 *
 * @param imuId        IMU 身份（MEMS_IMU_42688 / MEMS_IMU_20602）
 * @param sensorType   传感器类型（MEMS_SENSOR_ACC / MEMS_SENSOR_GYRO）
 * @param axis         轴（MEMS_AXIS_X/Y/Z）
 * @param rawFloatVal  输入原始样本（建议为 ADC 原始计数，滤波后再乘 Scale）
 * @return 滤波后的样本；通道越界时安全直通返回原值
 */
float MemsLowPassFilter(EMemsImuId imuId,
                        EMemsSensorType sensorType,
                        EMemsAxis axis,
                        float rawFloatVal);

/** @brief 双余度仲裁参数配置（可选，缺省参数已够用）
 *
 * @param config 分歧容差与滞回确认参数，NULL 时复位为缺省值
 */
void MemsArbitrationInit(const MemsArbitrationConfig *config);

/** @brief 双余度数据融合与容错仲裁（三态确定性状态机，收敛语义）
 *
 * 状态：FUSED（融合）/ PENDING（分歧确认）/ SELECTED（单源锁定），以 selectedSource 区分。
 *
 * 融合规则（按帧执行）：
 *  1) 融合态且两惯导分歧均在容差内 —— 均值融合，基准滚动（MEMS_ARB_FUSED）；
 *  2) 融合态且分歧超差 —— 进入 PENDING：基准冻结，输出保持上一好值（MEMS_ARB_HOLD），
 *     连续分歧达 faultConfirmCount 帧后对【冻结】基准比较选更近者为健康源并锁定（PRIMARY/BACKUP）；
 *  3) 锁定态且分歧（或一致未达 faultReentryCount）—— 继续输出锁定源，不抖动（PRIMARY/BACKUP）；
 *  4) 锁定态且连续一致达 faultReentryCount —— 重融合，基准滚动，回到 FUSED；
 *  5) 仅一路有效（另一路 NULL）—— 单独输出该路并复位状态机；
 *  6) 双路均无效 / 输出指针非法 —— 保持上次输出（MEMS_ARB_HOLD）。
 *
 * @param imu1Data   主惯导样本（可为 NULL）
 * @param imu2Data   备惯导样本（可为 NULL）
 * @param outputData 融合/仲裁输出（非 NULL）
 * @return 本次仲裁结果（EMemsArbitrationResult）
 */
EMemsArbitrationResult MemsDataArbitrate(const TImuData *imu1Data,
                                         const TImuData *imu2Data,
                                         TImuData *outputData);

/* ======================= 仲裁内部观测（供正确性观察/AI 分析） ======================= */

/** @brief 仲裁内部观测快照 —— 把仲裁已计算的分歧判据直接传出（非侵入，不重算） */
typedef struct {
    float    gyroDivSq;      /**< 双路陀螺分歧平方距离 (rad/s)^2 */
    float    accDivSq;       /**< 双路加计分歧平方距离 (m/s^2)^2 */
    uint8_t  selectedSource; /**< 当前锁定源：0=融合 1=主惯导(42688) 2=备惯导(20602) */
    uint8_t  faultCount;     /**< 连续分歧帧计数（达 faultConfirmCount 进入锁定） */
    uint8_t  stableCount;    /**< 连续一致帧计数（达 faultReentryCount 重融合） */
} MemsArbObs;

/** @brief 读取仲裁内部观测（把仲裁已算好的判据传出，供运行后 AI 判定正确性） */
void MemsArbitrateGetObs(MemsArbObs *out);

/**
 * @brief 对单路IMU的三轴陀螺仪和三轴加速度执行PT2滤波
 *
 * 输入为原始ADC计数转换后的float。
 * 输出仍为滤波后的计数域数值，不进行物理单位换算。
 *
 * 每次调用更新六个滤波器状态各一次。
 */
void MemsLowPassFilter6Axis( EMemsImuId imuId,  const float gyroIn[3], const float accIn[3],  float gyroOut[3], float accOut[3]);

#endif /* __MEMS_IMU_PRO_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/