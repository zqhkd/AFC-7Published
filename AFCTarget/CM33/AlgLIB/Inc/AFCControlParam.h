/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 文 件 名 ： AFCControlParam.h
 * 描    述 ： AFC-7 M33 控制律参数契约（唯一真源，M33 专用）
 *           —— 速率稳定层角速率 PID（Betaflight 语义）+ 混控矩阵 + 运动控制层姿态/定高，
 *              汇聚为 SHM 分区 7（algCmdPart）float 参数区 TAfcCtrlParamShm。
 * 版    本 ： V1.00.261103
 *
 * 单    位 ： 角 deg / 角速率 deg/s / 位置 m / 速度 m/s / 加速度 m/s² /
 *           推力归一化 [0.0f, 1.0f] / 三轴控制量归一化 [-0.5f, 0.5f]。
 *
 * 归    属 ： 本头仅 M33 使用（A35 不 include）。MBD 二次开发改控制算法 → 更新本头
 *           → 只重编 M33；由 MBD 工具链从本头生成「参数描述表」（AFCControlParamDesc.c），
 *           M33 启动经 SHM 分区 12 交给 A35，A35 按偏移寻址分区 7 字节缓冲实现在线调参。
 *
 * 铁    律 ：
 *   - 本文件是控制参数结构的【唯一定义】，增删/调序字段时必须同步更新
 *     M33 侧参数描述表（AFCControlParamDesc.c 的 offsetof + 默认值），禁止另建平行参数表。
 *   - 结构体总尺寸不得超过 Common/AFCControlParamDesc.h 的 AFC_CTRL_PARAM_FLOAT_MAX。
 *   - 2kHz 速率稳定层只读 M33 本地副本，绝不直读 SHM；SHM 读与版本检测在 50Hz 运动控制层完成。
 *****************************************************************************/
#ifndef __AFC_CONTROL_PARAM_H__
#define __AFC_CONTROL_PARAM_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 最大支持输出通道数（对齐 AFC7_MOTOR_NUM_MAX=12：8 电机 + 4 舵机）。
 * 混控表 12 行，仅 u8Motor∈[1,8]（M1~M8 电机）通道参与混控，舵机/未使用置 0。 */
#define AFC_MAX_MOTORS  12U

/* 混控权重表项（QGC/PX4 标准，列序 throttle/roll/pitch/yaw） */
typedef struct {
    float throttle;
    float roll;
    float pitch;
    float yaw;
} TMotorMixRule;

/* ============================ 速率稳定层角速率 PID 参数 ============================ */
/* Betaflight 语义（P/I/D，deg/s + 内部缩放 BF_P/I/D_TERM_SCALE） */
typedef struct {
    float kp[3];           /* 比例增益 Roll/Pitch/Yaw */
    float ki[3];           /* 积分增益 */
    float kd[3];           /* 微分增益 */
    float kff[3];          /* 设定值前馈增益（第一版默认 0） */
    float itermWindup;     /* 积分抗饱和回卷百分比（限幅 = % × pidSumLimit） */
    float pidSumLimit[3];  /* PID 总和限幅 R/P/Yaw */
    float dtermCutoffHz;   /* D 项一阶低通截止频率 */
    float idleThrottle;    /* 怠速油门（归一化） */
    float yawDirection;    /* 偏航方向符号（+1 正常 / -1 反桨） */
    TMotorMixRule mixTable[AFC_MAX_MOTORS]; /* 混控矩阵（4 电机 × T/R/P/Y，QGC/PX4 标准） */
} TAfcRateStabParam;

/* ============================ 运动控制层运动制导参数 ============================ */
/* 姿态环（BF 极简 Angle P）+ 位置/定高串级（AFC-6） */
typedef struct {
    float angleKp[3];          /* 姿态环 P 增益 Roll/Pitch/Yaw */
    float maxRateDegS[3];      /* 最大角速率限幅 */
    float altPosKp;            /* 定高位置环 P */
    float altVelKp;            /* 定高速度环 P */
    float altVelKi;            /* 定高速度环 I */
    float altVelKd;            /* 定高速度环 D */
    float altAccKp;            /* 定高加速度环 P */
    float altAccKi;            /* 定高加速度环 I */
    float accelMaxMss;         /* Z 轴最大加速度（sqrt 平滑用） */
    float velMaxMps;           /* 最大垂直速度 */
    float posKp;               /* 水平位置环 P */
    float velKp;               /* 水平速度环 P (deg/(m/s)) */
    float maxTiltDeg;          /* 最大倾角限幅 */
    float gyroTrust;           /* 互补滤波陀螺信任系数 [0,1] */
    float hoverThrottle;       /* 悬停油门基准（归一化） */
    float landAltThreshM;      /* 着陆判定高度阈值 */
    float landVelThreshMps;    /* 着陆判定垂直速度阈值 */
    float groundAccelTolMss;   /* 地面检测加速度容差 */
} TAfcMotionCtrlParam;

/* ============================ SHM 分区 7 载荷（float 参数区） ============================ */
/* A35 → M33 在线控制参数（仅 float 参数，纯 MBD 再生区）。
 * 说明：版本号 / 空中调参门控等框架元数据已迁出本结构，改由分区 7 载荷的
 *       固定元数据区承载（见 Common/AFCControlParamDesc.h TSvmCtrlParamMeta，
 *       偏移 AFC_CTRL_PARAM_META_OFFSET），故 MBD 增删 float 字段不会挪动元数据偏移。 */
typedef struct {
    TAfcRateStabParam rateStab;           /* 速率稳定层角速率 PID + 混控矩阵 */
    TAfcMotionCtrlParam    motionCtrl;            /* 运动控制层姿态环 + 位置/定高 */
} TAfcCtrlParamShm;

#ifdef __cplusplus
}
#endif

#endif /* __AFC_CONTROL_PARAM_H__ */
