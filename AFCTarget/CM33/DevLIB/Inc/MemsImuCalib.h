/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MemsImuCalib.h
 * 描    述 ： AFC-7 MEMS 惯导标定补偿与陀螺动态零偏工具库
 *           —— 纯数学计算与状态机，不调用任何 SPI/I2C 硬件接口，
 *           —— 不接触共享内存 SHM 推入操作（标定参数由调用方显式传入）。
 * 版    本 ： V7.01.261007
 *
 * 【分层】 1) 通用三轴补偿 MemsCompensate3Axis（3×3 矩阵，可独立复用）；
 *          2) 陀螺动态零偏 MemsGyroDynamicBiasUpdate（状态经指针传入，可双实例化）；
 *          3) 补偿上下文 + 飞行阶段状态机（待机 / 解锁拦截 / 解锁完成）。
 *
 * 【坐标契约】零偏 / 标度矩阵均定义于机体系（前右下），与安装对齐矩阵 R 正交：
 *          R 处理“安装方向”，Bias/Scale 处理“器件零偏 / 标度 / 轴间非正交”。
 *****************************************************************************/
#ifndef __MEMS_IMU_CALIB_H__
#define __MEMS_IMU_CALIB_H__

#include <stdint.h>
#include <stdbool.h>

#include "AFCSHMTypes.h"   /* TImuData —— 数据载体 */
#include "MemsImuPro.h"    /* EMemsImuId —— 复用 IMU 身份枚举，不重定义 */

/* ======================= 陀螺动态零偏缺省参数 ======================= */
#define MEMS_CALIB_GYRO_WINDOW_SAMPLES  500U       /**< 目标样本数 (500 点 @2kHz ≈ 250ms) */
#define MEMS_CALIB_GYRO_VAR_TOL         0.0025f    /**< 静止方差阈值 (rad/s)^2，即 0.05 rad/s 的方差 */
#define MEMS_CALIB_GYRO_BIAS_MAX_RAD_S  0.20f      /**< 锁存零偏量级上限 (rad/s ≈ 11.5°/s)，超限判定器件异常 */
#define MEMS_CALIB_GYRO_MAX_RESET       8U         /**< 窗口重置次数上限，超限判定该器件陀螺零偏标定失败 */
#define MEMS_CALIB_ARMING_TIMEOUT_STEPS 3000U      /**< ARMING 阶段超时步数 (1kHz 调度 ≈ 3s)，兜底判失败 */

/* 陀螺标校矩阵开关：betaflight/pixhawk 陀螺仅减零偏、不做 3×3 交叉耦合矩阵（轴间非正交可忽略）。
 * 缺省关闭（仅减零偏，省矩阵乘加开销）。如需轴间非正交校正，取消注释开启。 */
// #define AFC7_GYRO_SCALE_MATRIX

/* ======================= Level 1：通用纯函数 ======================= */

/** @brief 三轴数据补偿：out = (raw - bias) · scale
 *
 *  矩阵形式：out[i] = Σ_j (raw[j] - bias[j]) · scale[i*3 + j]
 *  @param raw   原始三轴数据（必填，物理量）
 *  @param bias  三轴零偏（可为 NULL，视为 0）
 *  @param scale 3×3 行主序补偿矩阵（可为 NULL，视为单位阵 → out = raw - bias）
 *  @param out   补偿后输出（必填）
 *
 *  @note 不访问任何全局变量；scale 对齐 SHM `fGyroScale[9]`/`fAccScale[9]`（含轴间交叉耦合）；
 *        传 NULL 时退化为单位阵（等价 scale=1.0）。
 */
void MemsCompensate3Axis(const float raw[3], const float bias[3],
                         const float scale[9], float out[3]);

/** @brief 陀螺动态零偏滑动窗口状态（独立实例化，IMU1/IMU2 各持一份）
 *
 *  严禁以局部 static / 全局变量保存状态——状态必须经本结构体指针传入，
 *  以保证同一函数可被两个 IMU 独立实例化调用。
 */
typedef struct {
    uint32_t targetSamples;   /**< 目标样本数，缺省 MEMS_CALIB_GYRO_WINDOW_SAMPLES */
    float    varianceTol;     /**< 静止方差阈值 (rad/s)^2，缺省 MEMS_CALIB_GYRO_VAR_TOL */
    uint32_t sampleCount;     /**< 当前窗口已累积样本 */
    float    sum[3];          /**< 三轴累加和 */
    float    sumSq[3];        /**< 三轴平方和（在线方差 E[x²]-E[x]²） */
    uint32_t resetCount;      /**< 窗口因未静止被重置的次数 (超 MEMS_CALIB_GYRO_MAX_RESET 判故障) */
    bool     bFault;          /**< 陀螺零偏标定失败标志 (置位后窗口冻结) */
    bool     bComplete;       /**< 计算完成标志（先写 bias 再置位） */
    float    bias[3];         /**< 动态零偏输出 (rad/s) */
} MemsGyroBiasCalibState;

/** @brief 喂入原始陀螺样本，静止窗口收敛后输出均值零偏并置 bComplete
 *
 *  @param pState 状态结构体指针（累计样本 / 累加和 / 完成标志均存于此）
 *  @param gyro   当前帧三轴原始角速度 (rad/s，未扣零偏)
 *
 *  @note 样本不足继续累积；窗口满后按在线方差判定静止，超差即窗口重置重来。
 */
void MemsGyroDynamicBiasUpdate(MemsGyroBiasCalibState *pState, const float gyro[3]);

/* ======================= Level 2/3：补偿上下文 + 飞行阶段状态机 ======================= */

/** @brief 飞行阶段（标定补偿时机控制） */
typedef enum {
    PHASE_STANDBY = 0,  /**< 上电待机：仅加计补偿，陀螺零偏=0 */
    PHASE_ARMING,       /**< 解锁拦截：高频采陀螺零偏，挂起主控 */
    PHASE_ARMED,        /**< 解锁完成：全量补偿 */
    PHASE_FAULT         /**< 陀螺零偏标定失败：挂起主控，等待上锁复位 */
} EMemsCalibPhase;

/** @brief 单路 IMU 补偿上下文（独立实例化） */
typedef struct {
    bool     bActive;       /**< 本路 IMU 是否被补偿环调用（硬件在场） */
    bool     bAccScaleIdentity;  /**< 加计 3×3 矩阵是否单位阵（标定下发前恒 true，走减法快路径） */
    bool     bGyroScaleIdentity; /**< 陀螺 3×3 矩阵是否单位阵 */
    float    accBias[3];    /**< 加计零偏 (SHM 静态) */
    float    accScale[9];   /**< 加计 3×3 补偿矩阵 (SHM 静态) */
    float    gyroScale[9];  /**< 陀螺 3×3 补偿矩阵 (SHM 静态，缺省单位阵) */
    float    varTol;        /**< 陀螺零偏收敛方差阈值 (SHM 静态，0 表示沿用缺省) */
    float    gyroBias[3];   /**< 陀螺动态零偏 (状态机产出，ARMED 生效) */
    float    gyroStaticBias[3]; /**< 陀螺静态零偏 (SHM fGyroBias，起飞前窗口生效) */
    MemsGyroBiasCalibState gyroCalib;  /**< 陀螺零偏窗口状态 */
} MemsImuCompCtx;

/** @brief 初始化双路补偿上下文 + 状态机（回到 STANDBY，加计矩阵缺省单位阵） */
void MemsImuCalibInit(void);

/** @brief 按惯组载入 SHM 静态标定参数（加计零偏 + 加计/陀螺 3×3 矩阵 + 陀螺静态零偏 fGyroBias）
 *
 *  陀螺静态零偏 fGyroBias 用于 M33 启动后至解锁（起飞前）窗口；解锁完成（ARMED）后
 *  自动切换为状态机锁存的动态零偏（第二轨），静态零偏仅作起飞前补偿。
 *
 *  @param id     IMU 身份（MEMS_IMU_42688 / MEMS_IMU_20602），每惯组独立一份
 *  @param pCalib 指向该惯组的标定参数 (TImuCalib)
 */
void MemsImuCalibSetCalib(EMemsImuId id, const TImuCalib *pCalib);

/** @brief 查询当前飞行阶段 */
EMemsCalibPhase MemsImuCalibGetPhase(void);

/** @brief 写入统一解锁/上锁请求（由运动控制层 50Hz 慢环调用，汇总 QGC/RC/失控三源）
 *
 *  @param u8ArmReq AFC7_ARMCMD_NONE / ARM / DISARM。
 *  解耦标校触发与单一 QGC 源：纯 RC 解锁（外八字手势）同样能触发陀螺标校，
 *  避免「标校要求已解锁、解锁又要求已标校」的死锁。
 */
void MemsImuCalibSetArmRequest(uint8_t u8ArmReq);

/** @brief 状态机推进（由调度任务按 1kHz 调用，消费 MemsImuCalibSetArmRequest 写入的请求）
 *
 *  转移：
 *    STANDBY --(ARM)--> ARMING（重置两路陀螺零偏窗口）
 *    ARMING  --(两路零偏收敛)--> ARMED（锁存动态零偏）
 *    ARMING/ARMED --(DISARM)--> STANDBY（重置窗口，供下次解锁再校零）
 */
void MemsImuCalibStateMachineStep(void);

/** @brief 所有在场 IMU 的陀螺零偏是否均已收敛（供解锁放行门禁） */
bool MemsImuCalibIsGyroReady(void);

/** @brief 是否有在场 IMU 陀螺零偏标定失败（窗口重置超限） */
bool MemsImuCalibIsGyroFault(void);

/** @brief 陀螺零偏故障掩码 (bit0=ICM42688, bit1=ICM20602)，供上报 A35 */
uint8_t MemsImuCalibGetFaultMask(void);

/** @brief 按当前阶段对单路 IMU 做补偿（2kHz 中断内调用，内部喂陀螺零偏窗口）
 *
 *  @param id   IMU 身份（MEMS_IMU_42688 / MEMS_IMU_20602）
 *  @param pRaw 原始（已滤波换算）物理值指针
 *  @param pOut 补偿后输出指针
 */
void MemsImuCalibCompensate(EMemsImuId id, const TImuData *pRaw, TImuData *pOut);

#endif /* __MEMS_IMU_CALIB_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
