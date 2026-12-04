/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCNavAdapters.h
 * 描    述 ： AFC-7 传感器量测适配器（驱动原始数据 → TNavMeasPacket → 导航路由）
 *           —— 气压计 / 磁力计 / GPS 各自封装为统一量测包，投递到 SPSC 路由
 * 版    本 ： V1.01.261119
 *
 * 设计目标（开放式多源融合）：传感器适配器只负责「原始量测 → 统一量测包」，
 *   不碰估计器本体；未来加 RTK / 光流 / VIO 只新增一个适配器函数。
 *
 * 单位铁律：气压高度 m；磁场 Gauss（IST8310 原始 uT ÷100）；GPS 速度 NED m/s；
 *           GPS 位置 NED m（WGS84 经 GpsLlhToNed 相对 Home 转换）。
 *****************************************************************************/
#ifndef __AFC_NAV_ADAPTERS_H__
#define __AFC_NAV_ADAPTERS_H__

#ifdef __cplusplus
extern "C" {
#endif

/* 气压计适配器：DPS310_GetLastData() → MEAS_BARO_ALT → 路由（20Hz 调用） */
void AFCNavAdapterPushBaro(void);

/* 磁力计适配器：IST8310_GetLastData() → MEAS_MAG_BODY → 路由（50Hz 调用） */
void AFCNavAdapterPushMag(void);

/* GPS 适配器：GPS NED 速度 → MEAS_GPS_VEL_NED → 路由（10Hz 调用）；
 * Home 点有效时另发 GPS 位置 → MEAS_GPS_POS_NED → 路由（WGS84→NED 相对 Home）。 */
void AFCNavAdapterPushGps(void);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_NAV_ADAPTERS_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
