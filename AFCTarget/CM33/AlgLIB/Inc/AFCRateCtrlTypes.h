/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCRateCtrlTypes.h
 * 描    述 ： AFC-7 角速度闭环控制 — 统一接口数据类型（纯 C99，无 HAL 依赖）
 * 版    本 ： V1.00.261026
 *
 * 约定：
 *   1. 全部为固定尺寸结构体，可重入、无动态内存、无全局积分器、无隐藏静态状态。
 *   2. 主计算类型 float。
 *   3. 输入/输出/参数/状态四类结构严格分离。
 *   4. 单位与符号约定在本文件内逐字段注释。
 *
 * 坐标系与单位（与 Common/AFCSHMTypes.h 一致）：
 *   - 机体系 = FRD（前 +X / 右 +Y / 下 +Z），右手系。
 *   - 角速度 rate：rad/s；力矩 moment：由调用者约定（N·m 或归一化），
 *     本算法对力矩「量纲中性」——只要输入/输出/参数采用同一量纲即可。
 *****************************************************************************/
#ifndef __AFC_RATE_CTRL_TYPES_H__
#define __AFC_RATE_CTRL_TYPES_H__

#include <stdint.h>
#include "AFCControlConfig.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 状态码 ============================ */
/* 控制律/分配器统一状态位（bit 语义，可叠加） */
#define AFC_RATE_STATUS_OK              0x00000000U  /* 无异常 */
#define AFC_RATE_STATUS_NOT_INIT        0x00000001U  /* 未初始化 */
#define AFC_RATE_STATUS_NON_FINITE_IN   0x00000002U  /* 输入含 NaN/Inf */
#define AFC_RATE_STATUS_DT_INVALID      0x00000004U  /* dt 越界 */
#define AFC_RATE_STATUS_MEAS_FAULT      0x00000008U  /* 角速度反馈不可信（仲裁 HOLD） */
#define AFC_RATE_STATUS_OUT_SATURATED   0x00000010U  /* 控制器输出触限 */
#define AFC_RATE_STATUS_ALLOC_SATURATED 0x00000020U  /* 分配器通道触限 */
#define AFC_RATE_STATUS_NOT_VALIDATED   0x00000040U  /* 参数未经验证，禁止真实输出 */
#define AFC_RATE_STATUS_RESET           0x00000100U  /* 刚完成 Reset，首帧内部态已重置 */
#define AFC_RATE_STATUS_HOLD_LAST       0x00000200U  /* 输入故障，保持上次输出 */

/* 输入 flags 位定义（调用者置位） */
#define AFC_RATE_INPUT_MEAS_VALID       0x00000001U  /* 角速度反馈有效（仲裁非 HOLD） */
#define AFC_RATE_INPUT_ARMED            0x00000002U  /* 已解锁（ARMED） */
#define AFC_RATE_INPUT_HOLD             0x00000004U  /* 请求保持输出（故障降级） */

/* ============================ 控制律统一接口 ============================ */
/* 控制律输入：设定值 + 反馈 + 分配器残差回注 */
typedef struct {
    float    rateSpRadS[3];      /* 角速度设定值 [rad/s]，机体系 FRD */
    float    rateMeasRadS[3];    /* 角速度测量值 [rad/s]，机体系 FRD */
    float    dtSec;              /* 本步积分步长 [s] */
    float    allocatorResidual[3]; /* 分配器残差（已实现力矩 - 请求力矩），用于抗饱和 */
    uint32_t flags;              /* 见 AFC_RATE_INPUT_* 位定义 */
} TAfcRateCtrlInput;

/* 控制律输出：三轴力矩指令（归一化，待分配） */
typedef struct {
    float    momentCmdNorm[3];   /* 力矩指令，量纲与参数一致（缺省归一化），FRD */
    uint32_t status;             /* 见 AFC_RATE_STATUS_* */
} TAfcRateCtrlOutput;

/* ============================ PID 参数（单轴） ============================ */
/* 符号约定：
 *   e = sp - meas [rad/s]
 *   u = Kp*e + I + (D 项) + Kff*sp
 *   I 项经 Ki 积分 + 抗饱和回退 + 积分限幅
 *   D 项 = -Kd * d(meas)/dt（测量微分，经一阶低通，避免设定值阶跃微分冲击）
 * 量纲（力矩单位记作 [M]）：
 *   Kp [M/(rad/s)]，Ki [M/rad]，Kd [M/(rad/s^2)]，Kff [M/(rad/s)]，
 *   Kaw [1/s]（抗饱和增益，残差以 [M] 计，Kaw*residual*dt 得 [M]）
 */
typedef struct {
    float kp;      /* 比例增益 [M/(rad/s)] */
    float ki;      /* 积分增益 [M/rad] */
    float kd;      /* 微分增益 [M/(rad/s^2)]，作用于测量微分 */
    float kff;     /* 设定值前馈 [M/(rad/s)] */
    float tauD;    /* 微分低通时间常数 [s]，>0；0 表示不滤波（直接用有限差分） */
    float kaw;     /* 抗饱和回退增益 [1/s] */
    float integMin;/* 积分下限 [M] */
    float integMax;/* 积分上限 [M] */
    float outMin;  /* 输出下限 [M] */
    float outMax;  /* 输出上限 [M] */
} TAfcRatePidAxisParam;

/* ============================ PID 状态（单轴） ============================ */
typedef struct {
    float integ;       /* 积分状态 [M] */
    float derivFilter; /* 微分低通滤波状态 [rad/s^2] */
    float measPrev;    /* 上一帧测量值 [rad/s]，用于有限差分 */
} TAfcRatePidAxisState;

/* ============================ PID 配置 ============================ */
typedef struct {
    uint32_t              version;         /* 参数结构版本（AFC_RATE_CTRL_API_VERSION） */
    TAfcRatePidAxisParam  axis[3];         /* 0=Roll 1=Pitch 2=Yaw，机体系 FRD */
    float                 dtNominalSec;    /* 标称步长 [s]（2kHz = 5e-4） */
    float                 dtTolerance;     /* dt 相对偏差容忍（0.30 = ±30%） */
    uint32_t              reserved;        /* 预留，恒 0 */
} TAfcRatePidConfig;

/* ============================ PID 整体状态 ============================ */
typedef struct {
    uint32_t            version;           /* 与配置 version 校验一致 */
    TAfcRatePidAxisState axis[3];
    float               holdOut[3];        /* 故障保持输出快照 [M]，供 HOLD_LAST */
    uint8_t             isInitialized;     /* Init 成功标志 */
    uint8_t             isMeasInit;        /* 微分/测量初值已建立 */
    uint8_t             reserved[2];
} TAfcRatePidState;

/* ============================ 控制分配器 ============================ */
/* 分配器输入：力矩 + 总推力（归一化域，量纲中性） */
typedef struct {
    float    momentCmd[3];    /* 三轴力矩指令 [M]，FRD（Roll/Pitch/Yaw） */
    float    thrustCmd;       /* 总推力指令 [T]（与力矩不同量纲，由效能矩阵统合） */
    uint32_t flags;           /* 保留，恒 0 */
} TAfcAllocInput;

/* 分配器输出：每电机归一化指令 + 饱和/残差反馈 */
typedef struct {
    float    motorCmdNorm[AFC_ACT_MAX_MOTORS]; /* 每电机归一化指令 [0,1] */
    float    residual[3];     /* 已实现力矩 - 请求力矩 [M]（供 PID 抗饱和） */
    float    thrustResidual;  /* 已实现推力 - 请求推力 [T] */
    uint8_t  motorSaturated[AFC_ACT_MAX_MOTORS]; /* 每电机是否触限 */
    uint32_t status;          /* AFC_RATE_STATUS_* */
} TAfcAllocOutput;

/* 控制效能矩阵（分配器核心，可配置，缺省全零=无效）：
 *   motor[i] = mix[i][0]*thrust + mix[i][1]*roll + mix[i][2]*pitch + mix[i][3]*yaw
 * 行 i = 电机序号；列 0/1/2/3 = 推力/Roll/Pitch/Yaw。
 * mix 同时携带量纲：把 [T] 与 [M] 统合到电机归一化无量纲。 */
typedef struct {
    float mix[AFC_ACT_MAX_MOTORS][4];
} TAfcAllocMixMatrix;

/* 分配器配置 */
typedef struct {
    uint32_t          version;       /* 参数结构版本 */
    uint8_t           motorCount;    /* 实际电机数（四旋翼=4，<=AFC_ACT_MAX_MOTORS） */
    uint8_t           reserved[3];
    TAfcAllocMixMatrix effMatrix;    /* 控制效能矩阵（列：thrust/Roll/Pitch/Yaw） */
    float             motorMin;      /* 每电机归一化下限（缺省 0.0） */
    float             motorMax;      /* 每电机归一化上限（缺省 1.0） */
    float             motorOffset;   /* 全体平移（怠速/悬停基线，加在混控后、限幅前，缺省 0.0） */
    float             mixThrustGain; /* 总推力整体增益（缺省 1.0） */
    float             momentScale;   /* 力矩整体缩放（去饱和，缺省 1.0） */
} TAfcAllocConfig;

/* 分配器状态 */
typedef struct {
    uint32_t version;
    float    mixInv[4][AFC_ACT_MAX_MOTORS]; /* 效能矩阵伪逆（残差回算），4x8 */
    uint8_t  matrixValid;   /* effMatrix 满秩可逆（quad）标志 */
    uint8_t  isInitialized;
    uint8_t  reserved[2];
} TAfcAllocState;

/* ============================ 控制律抽象接口（未来可替换 LQR/ADRC/INDI） ============================ */
typedef enum {
    AFC_RATE_CTRL_IMPL_NONE = 0,   /* 未选择实现 */
    AFC_RATE_CTRL_IMPL_PID  = 1,   /* 三轴独立 PID（本阶段唯一真实实现） */
    AFC_RATE_CTRL_IMPL_LQR  = 2,   /* 预留：LQR（未实现） */
    AFC_RATE_CTRL_IMPL_ADRC = 3,   /* 预留：ADRC（未实现） */
    AFC_RATE_CTRL_IMPL_GEN  = 4    /* 预留：Simulink/AI 生成适配器 */
} EAfcRateCtrlImpl;

/* 控制律方法表（显式上下文，适配 Simulink 生成代码的 Init/Step） */
typedef struct TAfcRateCtrlIfc TAfcRateCtrlIfc;
struct TAfcRateCtrlIfc {
    EAfcRateCtrlImpl impl;
    /* 参数指针：指向具体实现的参数结构体；PID 实现指向 TAfcRatePidConfig */
    const void *param;
    /* 状态指针：指向具体实现的状态结构体；PID 实现指向 TAfcRatePidState */
    void *state;
    /* 方法：全部显式传上下文，禁止内部访问 TIM12/HAL/SHM */
    uint32_t (*init)(TAfcRateCtrlIfc *self, const void *param, void *state);
    uint32_t (*reset)(TAfcRateCtrlIfc *self);
    uint32_t (*step)(TAfcRateCtrlIfc *self, const TAfcRateCtrlInput *in, TAfcRateCtrlOutput *out);
};

#ifdef __cplusplus
}
#endif

#endif /* __AFC_RATE_CTRL_TYPES_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
