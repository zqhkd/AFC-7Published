/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCRateStabLayer.h
 * 描    述 ： AFC-7 2kHz 速率稳定层模块化接口与 Betaflight 算法集成
 * 版    本 ： V1.00.261102
 *
 * 职责边界：TIM12 2kHz 裸中断内「读同核指令 → Betaflight 速率 PID → 标准 X
 *           混控（推力平移去饱和）→ 安全门控 → 执行机构输出」全链粘合层。
 *
 * 单位铁律：角速率统一 deg/s (°/s)，推力归一化 [0.0f, 1.0f]，三轴控制量
 *           归一化 [-0.5, 0.5]（Betaflight PID Sum / 1000 缩放）。
 *
 * 模块化铁律：控制律（插槽 3 IAfcRateCtrl）与混控（插槽 4 IAfcMixer）经函数
 *           指针隔离，未来替换 PX4 PID / ADRC / 滑模 / WLS / 固定翼混控时
 *           只需新增实现并切换指针，不触碰 ISR 调用点。
 *****************************************************************************/
#ifndef __AFC_RATE_STAB_LAYER_H__
#define __AFC_RATE_STAB_LAYER_H__

#include <stdint.h>
#include <stdbool.h>
#include "MemsImuPro.h"       /* EMemsArbitrationResult */
#include "AFCRateStabCmd.h"  /* TAfcRateStabCmd */
#include "AFCControlParam.h"  /* TMotorMixRule / TAfcRateStabParam / AFC_MAX_MOTORS（Common/ 唯一真源） */

#ifdef __cplusplus
extern "C" {
#endif

#define AFC_RAD_TO_DEG  57.295779513f

/* 3. 速率稳定层黑匣子日志与遥测观测快照（供上行写入 SHM 分区 4/8） */
typedef struct {
    float rateSpDegS[3];
    float gyroMeasDegS[3];
    float pTerm[3];
    float iTerm[3];
    float dTerm[3];
    float axisOutNorm[3];
    float motorOutNorm[AFC_MAX_MOTORS];
} TAfcRateStabLogSnap;

/* 4. 模块化算法插槽函数指针定义（支持未来替换其它控制律或分配器） */
typedef void (*PfnRateStabReset)(void);
typedef void (*PfnRateStabStep)(const float rateSpDegS[3], const float gyroMeasDegS[3],
                                float dt, const TAfcRateStabParam *param,
                                float axisOutNorm[3], TAfcRateStabLogSnap *logSnap);
typedef void (*PfnMixerStep)(float thrustNorm, const float axisOutNorm[3],
                             const TAfcRateStabParam *param, float motorOutNorm[AFC_MAX_MOTORS]);

/* 外部调用 API */
void AfcRateStabLayerInit(void);
void AfcRateStabLayerRun(EMemsArbitrationResult arbResult, const TImuData *arbImu,
                        const TAfcRateStabCmd *cmd);
void AfcRateStabLayerUpdateParam(const TAfcRateStabParam *newParam); /* 供运动控制层任务更新参数 */
void AfcRateStabLayerGetLogSnap(TAfcRateStabLogSnap *outSnap);       /* 供黑匣子存盘读取 */

#ifdef __cplusplus
}
#endif

#endif /* __AFC_RATE_STAB_LAYER_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
