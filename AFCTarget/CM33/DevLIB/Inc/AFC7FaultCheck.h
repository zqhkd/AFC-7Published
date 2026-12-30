/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 文 件 名 ： AFC7FaultCheck.h
 * 描    述 ： AFC-7 M33 侧硬故障检测（底层阈值判断 + 边沿触发故障上报）
 *           —— 只做确定性单器件/单通道阈值判断，复杂分析归 A35。
 * 版    本 ： V1.00.261227
 *****************************************************************************/
#ifndef __AFC7_FAULT_CHECK_H__
#define __AFC7_FAULT_CHECK_H__

#include <stdint.h>
#include <stdbool.h>
#include "AFCSHMHealth.h"   /* AFC_FAULT_* 故障码 */
#include "AFCSHMTypes.h"    /* TImuData / TBaroData */
#include "AFCShmCommon.h"   /* shmWriteGlobalFault（AFC7_FaultEdge 内联调用） */

/* ======================= 越界阈值（硬界，可装机后标定微调） ======================= */
/* 加计（m/s²）：正常飞行 ~1~3g（≈10~30），全量程 ±8g；超硬界判饱和/异常 */
#define AFC7_FAULT_ACC_CH_MAX     30.0f   /* 单通道硬界 ≈3g */
#define AFC7_FAULT_ACC_NORM_MAX   35.0f   /* 合成值硬界 ≈3.5g */
/* 磁力计（Gauss，标定后）：总场/水平分量越界 */
#define AFC7_FAULT_MAG_NORM_MIN   0.20f
#define AFC7_FAULT_MAG_NORM_MAX   0.70f
#define AFC7_FAULT_MAG_HORIZ_MIN  0.05f
#define AFC7_FAULT_MAG_HORIZ_MAX  0.60f
/* 气压计（hPa / ℃） */
#define AFC7_FAULT_BARO_PRESS_MIN 300.0f
#define AFC7_FAULT_BARO_PRESS_MAX 1100.0f
#define AFC7_FAULT_BARO_TEMP_MIN  -40.0f
#define AFC7_FAULT_BARO_TEMP_MAX  85.0f
/* GPS 精度（HDOP / HAcc mm / 卫星数）——放宽到「3D Lock 即算健康」，
 * 仅极端差才判故障（室内/地面测试 HDOP 可到 10~20） */
#define AFC7_FAULT_GPS_HDOP_MAX   20.0f
#define AFC7_FAULT_GPS_HACC_MAX   20000U
#define AFC7_FAULT_GPS_NUMSV_MIN  4U
/* RC 通道（us） */
#define AFC7_FAULT_RC_US_MIN      800U
#define AFC7_FAULT_RC_US_MAX      2200U

/* ======================= 稳态传感器故障位图 =======================
 * bit=1 该传感器当前处于故障态（越界/异常），随每次检测刷新；供 M33 上行
 * `TM33StatusStru.u32SensorFaultMask`，A35 据此算 SYS_STATUS health = present & ~fault。
 * 位图由引用计数维护（多个检查点共享同一传感器位时，任一故障即置位、全部恢复才清位）。 */
extern volatile uint32_t g_sensorFaultMask;
static inline uint32_t AFC7_FaultCheckGetMask(void) { return g_sensorFaultMask; }

/* ======================= 边沿触发故障上报（实现于 .c，引用计数维护位图） =======================
 * 仅当故障从"无→有"（上升沿）时上报一次，恢复正常后解锁，避免高频刷屏淹没分区13 环形队列。
 * latch 为调用方静态 bool（每检查点独立）。sensorBit：该故障对应的 AFC7_SENSOR_BIT_*，
 * 非 0 时对该传感器位做引用计数（多个检查点共享同位时，任一故障置位、全恢复清位）。 */
void AFC7_FaultEdge(uint32_t code, uint32_t sensorBit, bool faultNow, bool *pLatch, const char *szMsg);

/* ======================= 硬故障检测入口 ======================= */
void AFC7_FaultCheckAccel(const TImuData *pImu, uint8_t seg);       /* 加计单通道/合成值越界，seg=AFC_FAULT_SEG_IMU1/IMU2 */
void AFC7_FaultCheckMag(const float magGauss[3]);                   /* 磁力计总场/水平越界（输入已标定补偿 Gauss） */
void AFC7_FaultCheckBaro(const TBaroData *pBaro);                   /* 气压计压力/温度越界 */
void AFC7_FaultCheckGps(float hdop, uint32_t hAccMm, uint8_t numSv); /* GPS 精度/卫星数 */
void AFC7_FaultCheckRc(uint8_t ch, uint16_t us);                    /* RC 单通道越界（ch 0-based） */
void AFC7_FaultCheckFreshness(const TImuData *pArbImu);             /* 周期调用（~1Hz）：惯导/磁/气压/RC 数据新鲜度 → 无数据/失联 */

#endif /* __AFC7_FAULT_CHECK_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
