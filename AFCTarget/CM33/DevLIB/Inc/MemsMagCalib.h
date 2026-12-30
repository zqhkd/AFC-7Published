/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 文 件 名 ： MemsMagCalib.h
 * 描    述 ： AFC-7 磁力计标定补偿工具库（对齐 MemsImuCalib 风格）
 *           —— 纯数学计算，无硬件 / SHM 依赖，不访问全局外设。
 *             磁标定参数（fMagBias / fMagScale）由调用方从 SHM 分区9 载入后
 *             经 MemsMagCalibSetCalib 注入；MemsMagCalibApply 在磁数据「进导航」前
 *             做 out = M · (raw - bias) 补偿（机体系 μT 域）。
 *
 * 分层：驱动层（IST8310.c 读原始 + 对齐 + 推 SHM 原始）与标定补偿层（本模块）
 *       严格分离；SHM 分区3 磁数据保持原始，供 A35 反复再标。
 *****************************************************************************/
#ifndef __MEMS_MAG_CALIB_H__
#define __MEMS_MAG_CALIB_H__

#include <stdint.h>
#include <stdbool.h>

#include "AFCSHMTypes.h"   /* TMagCalib —— 标定参数载体 */

/** @brief 初始化磁标定上下文（缺省零偏 0 + 单位阵，等价未补偿） */
void MemsMagCalibInit(void);

/** @brief 载入磁标定参数（来自 SHM 分区9 calibParams.sIST8310）
 *
 *  @param pCalib 指向磁标定参数 (TMagCalib)，可为 NULL（视为无操作）
 */
void MemsMagCalibSetCalib(const TMagCalib *pCalib);

/** @brief 对原始磁矢量做补偿：out = M · (raw - bias)（机体系 μT 域）
 *
 *  复用 MemsImuCalib 的通用三轴补偿 MemsCompensate3Axis；
 *  fMagScale 为对角阵（A35 标定输出）。
 *
 *  @param raw  原始三轴磁矢量（机体系 μT）
 *  @param out  补偿后输出（机体系 μT）
 */
void MemsMagCalibApply(const float raw[3], float out[3]);

#endif /* __MEMS_MAG_CALIB_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
