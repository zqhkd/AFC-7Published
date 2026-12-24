/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCMotionCtrlLayer.h
 * 描    述 ： AFC-7 M33 运动控制层模块化接口
 *           —— 姿态角控制环 250Hz + 位置/速度/定高环 50Hz 双频 FreeRTOS 任务
 * 版    本 ： V1.00.261102
 *
 * 职责边界：运行于 FreeRTOS 软实时线程域，承接 A35 高层目标（位置/速度/航向），
 *           完成「姿态估计 + 姿态环（250Hz）+ 位置/定高串级 + 飞行状态机（50Hz）」，
 *           最终经 AFCRateStabCmd 无锁原子桥下发 rateSpDegS/thrustSpNorm/
 *           bArmedEnable/bLandComplete 给 2kHz 速率稳定层。
 *
 * 频率拆分依据（对齐 PX4/ArduPilot 多旋翼）：
 *   - 姿态角控制环 250Hz（4ms，PX4 mc_att_control 250Hz / ArduPilot 400Hz）——承载
 *     姿态估计（加速度计+陀螺互补滤波）与姿态环（BF 极简 Angle P），带宽高。
 *   - 位置/速度/定高环 50Hz（20ms，PX4 mc_pos_control 50Hz）——承载定高串级
 *     （AFC-6）、水平位置/速度、飞行状态机（解锁/着陆），带宽低、依赖慢速传感器。
 *
 * 单位铁律：角度统一 deg，角速率统一 deg/s，位置 m，速度 m/s，加速度 m/s²，
 *           推力归一化 [0.0f, 1.0f]。
 *
 * 模块化铁律：本模块即「插槽 2 运动控制层接口 IAfcMotionCtrlLayer」的当前实现
 *           （BF 角度环 + AFC-6 位置/定高串级），未来替换 ADRC / LQR / SO(3) /
 *           Simulink 生成代码时只需新增实现并切换，不触碰速率稳定层调用点。
 *****************************************************************************/
#ifndef __AFC_MOTION_CTRL_LAYER_H__
#define __AFC_MOTION_CTRL_LAYER_H__

#include <stdint.h>
#include <stdbool.h>
#include "AFCSHMTypes.h"      /* TImuData / TNavControlCmdStru */
#include "AFCControlParam.h"  /* TAfcMotionCtrlParam（Common/ 唯一真源） */
#include "AFCNavIf.h"         /* TNavStateBus（统一导航状态，估计器输出） */

#ifdef __cplusplus
extern "C" {
#endif

/* 运动控制层运行状态（供观测、SHM 分区 2 上行、快慢环之间交换）
 * 字段归属：rollDeg/pitchDeg/yawDeg/rateSpDegS 由 250Hz 快环写；其余由 50Hz 慢环写；
 *           AfcMotionCtrlLayerGetState 只读。 */
typedef struct {
    float rollDeg;
    float pitchDeg;
    float yawDeg;
    float rateSpDegS[3];     /* 期望角速率（快环计算，慢环读取后发布） */
    float thrustSpNorm;      /* 基准推力（慢环计算，快环读取后发布） */
    float targetAttDeg[3];   /* 目标姿态角 roll/pitch/yaw（慢环计算，快环读取） */
    float altM;              /* 气压高度估计 (m) */
    float velZMps;           /* 垂直速度估计 (m/s，向上为正) */
    float accZMss;           /* 垂直加速度 (m/s²，向上为正) */
    float velZInteg;         /* 垂直速度环积分 */
    float accZInteg;         /* 垂直加速度环积分 */
    float targetAltM;        /* 目标高度 (m) */
    float targetYawDeg;      /* 目标航向 (deg) */
    float targetPosNed[3];   /* 目标位置 (NED, m) */
    uint8_t u8FlyMode;       /* 当前飞行模式 EAfc7FlyMode（快环按 RC 模式开关解析） */
    bool  bSystemInit;       /* 上电水平静置检查完成（AFC-6 System_Init_Status，解锁门控条件之一） */
    bool  bArmed;            /* 解锁使能 */
    bool  bLandComplete;     /* 着陆完成（地面怠速态） */
    bool  bGround;           /* 地面检测 */
    bool  bMotorSafe;        /* 电机安控开关（CH5 SG 向上=电调上电，向下=断电） */
    bool  bParamReady;       /* 参数已就绪 */
} TAfcMotionCtrlState;

/* 一次性初始化：装载安全缺省参数 + 复位估计/积分状态（MainLoopTask 内、任务启动前） */
void AfcMotionCtrlLayerInit(void);

/* 250Hz 快环单步（姿态角控制环，FreeRTOS 任务上下文，周期 4ms）：
 *   按 u8FlyMode 分派（Acro=RC 杆量直通角速率；其余=BF Angle P）→ rateSpDegS，
 *   经 AfcRateStabCmdSet 发布。姿态估计已下沉到统一估计器（IAfcNavEstimator），
 *   本函数只消费 TNavStateBus + 本机 RC 通道（rcChUs，us 值，长度 16）。 */
void AfcMotionCtrlLayerStepFast(const TNavStateBus *navState, const uint16_t rcChUs[16]);

/* 50Hz 慢环单步（位置/速度/定高环 + 飞行状态机，FreeRTOS 任务上下文，周期 20ms）：
 *   按 u8FlyMode 分派目标姿态解算与推力（Acro/Stabilize=油门杆直通；AltHold/PosHold=定高串级）
 *   + 解锁仲裁（QGC + RC 外八字/内八字手势 + 失控）→ thrustSpNorm + 解锁/着陆标志，
 *   经 AfcRateStabCmdSet 发布。高度/垂直速度来自 navState；imu 仅用于加速度环反馈与地面检测。 */
void AfcMotionCtrlLayerStepSlow(const TNavStateBus *navState, const TNavControlCmdStru *navCmd,
                            const TImuData *imu, const uint16_t rcChUs[16], bool bRcFailsafe,
                            float dtSec);

/* 读取运动控制层观测状态（后台任务上下文） */
void AfcMotionCtrlLayerGetState(TAfcMotionCtrlState *out);

/* CH6 SE 开机未回低档（RC 已连接但模式开关尚未初始化，供 QGC 告警与观测） */
bool AfcMotionCtrlLayerGetRcSeNotInit(void);

/* 在线参数更新（由运动控制层任务在检测到 SHM 分区 7 参数版本变化后调用） */
void AfcMotionCtrlLayerUpdateParam(const TAfcMotionCtrlParam *newParam);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_MOTION_CTRL_LAYER_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
