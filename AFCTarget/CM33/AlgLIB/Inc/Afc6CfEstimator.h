/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： Afc6CfEstimator.h
 * 描    述 ： AFC-7 首飞互补滤波估计器（实现 IAfcNavEstimator）
 *           —— 加速度计+陀螺姿态互补滤波 + 磁力计倾斜补偿磁航向互补
 *           —— 机体比力死算 + GPS 速度互补（水平 NED 速度）
 *           —— 融合速度积分死算 + GPS 位置互补（水平 NED 位置）
 *           —— 气压+加速度高度/垂速互补滤波
 * 版    本 ： V1.03.261119
 *
 * 定位：首飞基线估计器。后续升级 ESKF（Eskf15Estimator）时，只替换
 *       g_Afc6CfEstimator 实例，控制器（AFCMotionCtrlLayer）零改动。
 * 线程：本模块的 step/pushImu/pushMeas 均在 FreeRTOS 调度上下文调用，绝不进 2kHz ISR。
 *****************************************************************************/
#ifndef __AFC6_CF_ESTIMATOR_H__
#define __AFC6_CF_ESTIMATOR_H__

#include "AFCNavIf.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 首飞互补滤波估计器实例（实现 IAfcNavEstimator 虚表） */
extern const IAfcNavEstimator g_Afc6CfEstimator;

/* CF 专属：互补滤波信任度 gyroTrust（与运动控制层参数共享，
 * 由 AfcMotionCtrlLayerUpdateParam 同步调用；缺省 0.98f） */
void Afc6CfEstimatorSetGyroTrust(float gyroTrust);

/* CF 专属：地面快速收敛模式（对齐 AFC-6 dcm_fast_ground_gains）。
 * true=地面态：降低信任度（加计校正权重加大，姿态/高度快速收敛）；
 * false=正常态：恢复参数 gyroTrust（慢增益抗振动）。上电缺省 true，解锁切 false。 */
void Afc6CfEstimatorSetFastGround(bool bFast);

#ifdef __cplusplus
}
#endif

#endif /* __AFC6_CF_ESTIMATOR_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
