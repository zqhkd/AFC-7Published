/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCNavIf.h
 * 描    述 ： AFC-7 统一导航估计接口（多源融合框架核心契约）
 *           —— IMU 数据包 / 量测包 / 状态总线 / 估计器虚表
 * 版    本 ： V1.00.261118
 *
 * 设计目标（开放式多源融合）：
 *   - 传感器适配器只产出统一量测包 TNavMeasPacket，不碰估计器本体；
 *   - 估计器（首飞 CF / 后续 ESKF / 未来 VIO 辅助）统一实现 IAfcNavEstimator
 *     虚表，只负责回答「飞行器当前处于什么状态」，不负责控制；
 *   - 控制器只消费统一状态 TNavStateBus，不直接融合原始传感器数据；
 *   - 未来加 RTK / VIO / 视觉，只新增 EMeasType 类型 + 一个适配器，零改动估计器接口。
 *
 * 依赖铁律：本头文件零 HAL / FreeRTOS / SHM 依赖，可在 SIL（Simulink C Caller）
 *           中同源复刻；仅依赖 stdint.h / stdbool.h。
 *
 * 单位与坐标系铁律（详见各字段注释）：
 *   - 机体 FRD：前 X+ / 右 Y+ / 下 Z+，右手系；
 *   - 角速度 / 零偏：rad/s；比力：m/s²（[0,0,-g] 水平静置，非重力补偿）；
 *   - 姿态四元数 fQuatNb：机体→NED，顺序 [w,x,y,z]（与 PX4 一致）；
 *   - 欧拉角：rad（估计器内部），边界转 deg 供控制/遥测；
 *   - 位置/速度：NED（相对 Home），m / m/s。
 *****************************************************************************/
#ifndef __AFC_NAV_IF_H__
#define __AFC_NAV_IF_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 本头文件自包含的编译期静态断言（不依赖 AFCSHMTypes.h 的 AFC_STATIC_ASSERT） */
#ifdef __cplusplus
    #define AFC_NAV_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
    #define AFC_NAV_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

/* =========================================================================
 * 1. 量测类型枚举
 *    传感器适配器按此分类产出量测包；ESKF 按类型索引量测模型 h(x)/H(x)。
 *    枚举值沿用现有 GPS_OK_FIX_* 大写常量风格。
 * ========================================================================= */
typedef enum {
    MEAS_MAG_BODY      = 0,   /* 3轴磁场 fVal[0..2] (Gauss, 机体 FRD)；磁航向校正 */
    MEAS_BARO_ALT      = 1,   /* 气压相对高度 fVal[0] (m)；高度/垂速校正 */
    MEAS_GPS_POS_NED   = 2,   /* 相对 Home NED 位置 fVal[0..2] (m)；水平位置校正 */
    MEAS_GPS_VEL_NED   = 3,   /* NED 速度 fVal[0..2] (m/s)；水平/垂向速度校正 */
    MEAS_FLOW_VEL_BODY = 4,   /* 光流机体水平速度 fVal[0..1] (m/s, 机体 FRD)；水平速度校正 */
    MEAS_RANGE_DIST    = 5,   /* 测距 fVal[0] (m, 机体下向)；对地高度校正 */
    MEAS_A35_EXT_POSE  = 6,   /* 预留 A35 视觉/雷达位姿 fVal[0..2]位置(m,NED)+fVal[3..5]姿态(rad) */
    MEAS_TYPE_COUNT
} EMeasType;

/* =========================================================================
 * 2. IMU 数据包（决策1：首飞速率 + 预留增量）
 *    - 首飞 CF：u8DeltaValid=0，只用 fGyroRadS / fAccMss / u32DtUs；
 *    - ESKF：u8DeltaValid=1，优先用 fDeltaAngleRad / fDeltaVelocityMps；
 *    - 未来 2kHz ISR 累加四拍增量时，只置 u8DeltaValid=1，本接口零改动。
 *    ⚠ fDeltaVelocityMps 是「比力在积分区间的速度增量」，非重力补偿后的 NED 速度变化。
 * ========================================================================= */
typedef struct {
    uint64_t u64TimestampUs;          /* 采样时刻（单调微秒，非接收时刻） */
    uint32_t u32DtUs;                 /* 积分时间间隔 (us) */
    float    fGyroRadS[3];            /* 角速度 (rad/s, 机体 FRD 右手) */
    float    fAccMss[3];              /* 比力 (m/s², 机体 FRD，非重力补偿) */
    float    fDeltaAngleRad[3];       /* 角增量 (rad)，ESKF 预积分 */
    float    fDeltaVelocityMps[3];    /* 比力速度增量 (m/s)，ESKF 预积分 */
    uint8_t  u8DeltaValid;            /* 增量字段有效标志 (0=只用速率) */
    uint8_t  u8Reserved[3];           /* 补齐 */
} TNavImuPacket;                      /* 64B (8 字节对齐) */

/* =========================================================================
 * 3. 量测包（六维 + 双时间戳）
 *    - 传感器适配器统一产出本结构，投递到 SPSC RingBuffer；
 *    - fStdDev 是「噪声标准差 σ」，ESKF 构造 R = diag(σ²)；
 *    - u8Dim 显式声明有效维度，避免 6 维数组里无效值被误读。
 * ========================================================================= */
typedef struct {
    uint64_t u64TimestampSampleUs;  /* 传感器实际测量时刻（单调微秒） */
    uint64_t u64TimestampReceiveUs; /* M33 收到数据时刻（单调微秒） */
    uint8_t  u8Type;                /* EMeasType 枚举值（定宽 uint8_t） */
    uint8_t  u8Dim;                 /* 有效维度 1~6 */
    uint8_t  u8Reserved[2];         /* 补齐 */
    float    fVal[6];               /* 量测值（单位/坐标系按 u8Type 定义） */
    float    fStdDev[6];            /* 量测噪声标准差（非方差；ESKF 平方后构造 R） */
} TNavMeasPacket;                   /* 72B (8 字节对齐) */

/* =========================================================================
 * 4. 统一导航状态总线
 *    - 估计器唯一输出；控制器与 SHM 上行只消费本结构；
 *    - 分级健康度供 Simulink 模式逻辑与失效保护使用。
 * ========================================================================= */
typedef struct {
    uint64_t u64TimestampUs;        /* 状态对应时刻（单调微秒） */
    float    fQuatNb[4];            /* 姿态四元数 [w,x,y,z]，机体→NED（与 PX4 一致） */
    float    fEulerRad[3];          /* [roll,pitch,yaw] rad，FRD 右手：右滚/抬头/右转为正 */
    float    fGyroBiasRadS[3];      /* 陀螺零偏 (rad/s, 机体 FRD) */
    float    fPosNed[3];            /* NED 位置 (m, 相对 Home) */
    float    fVelNed[3];            /* NED 速度 (m/s) */
    uint8_t  u8AttValid;            /* 姿态有效 */
    uint8_t  u8YawValid;            /* 航向有效 */
    uint8_t  u8AltValid;            /* 高度有效 */
    uint8_t  u8XyVelValid;          /* 水平速度有效 */
    uint8_t  u8XyPosValid;          /* 水平位置有效 */
    uint8_t  u8Reserved[3];         /* 补齐 */
} TNavStateBus;                     /* 80B (8 字节对齐) */

/* =========================================================================
 * 5. 估计器虚表（不绑定 250Hz）
 *    - CF 由调度器每 4ms 调一次 step；ESKF 自行决定内部协方差降频（可配置，
 *      不把 83Hz 写死进接口）；
 *    - pushImu / pushMeas 只投递数据、不在中断里做全量滤波，
 *      实际滤波统一在 step 内由调度上下文执行。
 * ========================================================================= */
typedef struct {
    const char *name;                                  /* 估计器名（观测/日志用） */
    void (*init)(void);                                /* 一次性初始化 */
    void (*reset)(void);                               /* 复位状态（起飞/重捕获） */
    bool (*pushImu)(const TNavImuPacket *pImu);        /* 投递 IMU 包（仅入队，不计算） */
    bool (*pushMeas)(const TNavMeasPacket *pMeas);     /* 投递量测包（仅入队，异步） */
    void (*step)(uint64_t nowUs, TNavStateBus *pOutState); /* 执行滤波，输出状态总线 */
} IAfcNavEstimator;

/* =========================================================================
 * 编译期尺寸硬约束（自然对齐下应恰为 8 的倍数；任何意外 padding 立即编译失败）
 * ========================================================================= */
AFC_NAV_STATIC_ASSERT(sizeof(TNavImuPacket)  == 64, "TNavImuPacket must be 64B");
AFC_NAV_STATIC_ASSERT(sizeof(TNavMeasPacket) == 72, "TNavMeasPacket must be 72B");
AFC_NAV_STATIC_ASSERT(sizeof(TNavStateBus)   == 80, "TNavStateBus must be 80B");

#ifdef __cplusplus
}
#endif

#endif /* __AFC_NAV_IF_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
