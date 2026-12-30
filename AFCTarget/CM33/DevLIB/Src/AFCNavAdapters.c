/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCNavAdapters.c
 * 描    述 ： AFC-7 传感器量测适配器实现（驱动 → TNavMeasPacket → 路由）
 * 版    本 ： V1.01.261119
 *
 * 噪声标准差 fStdDev 为理论初值（装机后按实测量测噪声标定），首飞 CF 不消费，
 * 仅 ESKF 阶段用于构造量测噪声协方差 R = diag(σ²)。
 *****************************************************************************/
#include "AFCNavAdapters.h"
#include "AFCNavRouter.h"
#include "DPS310.h"
#include "IST8310.h"
#include "AFCGpsCom.h"      /* g_bUsedOfGps / g_sGpsInf */
#include "MemsMagCalib.h"   /* 磁标定补偿（进导航前 μT 域） */
#include "AFC7FaultCheck.h" /* AFC7_FaultCheckMag/Baro/Gps —— 硬故障检测 */
#include <string.h>

extern uint64_t GetM33StampTimeUs(void);   /* 定义于 AFCTask.c (DWT 硬时标) */

#define UT_TO_GAUSS  0.01f   /* 1 Gauss = 100 uT，磁力计原始 uT → Gauss */

void AFCNavAdapterPushBaro(void)
{
    if (!g_bUsedOfDPS310) return;

    const TBaroData *pBaro = DPS310_GetLastData();
    if (pBaro == NULL) return;

    /* 硬故障检测：气压计压力/温度越界（边沿触发上报） */
    AFC7_FaultCheckBaro(pBaro);

    TNavMeasPacket meas;
    memset(&meas, 0, sizeof(meas));
    meas.u64TimestampSampleUs  = pBaro->u64TimeSampleUs;
    meas.u64TimestampReceiveUs = pBaro->u64TimeSampleUs;   /* 驱动读完即盖时标，采样≈接收 */
    meas.u8Type = MEAS_BARO_ALT;
    meas.u8Dim  = 1U;
    meas.fVal[0]    = pBaro->fBarHeight;   /* 气压相对高度 (m) */
    meas.fStdDev[0] = 2.0f;                /* 气压高度噪声 σ ≈ 2m（初值待标定） */

    AFCNavRouterPushMeas(&meas);
}

void AFCNavAdapterPushMag(void)
{
    if (!g_bUsedOfIST8310) return;

    const TMagData *pMag = IST8310_GetLastData();
    if (pMag == NULL) return;

    TNavMeasPacket meas;
    memset(&meas, 0, sizeof(meas));
    meas.u64TimestampSampleUs  = pMag->u64TimeSampleUs;
    meas.u64TimestampReceiveUs = pMag->u64TimeSampleUs;
    meas.u8Type = MEAS_MAG_BODY;
    meas.u8Dim  = 3U;

    /* 磁标定补偿：机体系 μT 域内 out = M·(raw-bias)，再 μT→Gauss。
     * SHM 分区3 磁数据保持原始，补偿只加在「进导航」这一环。 */
    float magRaw[3] = { pMag->fMag.x, pMag->fMag.y, pMag->fMag.z };
    float magCal[3];
    MemsMagCalibApply(magRaw, magCal);
    meas.fVal[0] = magCal[0] * UT_TO_GAUSS;   /* uT → Gauss */
    meas.fVal[1] = magCal[1] * UT_TO_GAUSS;
    meas.fVal[2] = magCal[2] * UT_TO_GAUSS;

    /* 硬故障检测：磁力计总场/水平分量越界（标定后 Gauss，边沿触发上报） */
    AFC7_FaultCheckMag(&meas.fVal[0]);
    meas.fStdDev[0] = 0.03f;   /* 磁场噪声 σ ≈ 0.03 Gauss（初值待标定） */
    meas.fStdDev[1] = 0.03f;
    meas.fStdDev[2] = 0.03f;

    AFCNavRouterPushMeas(&meas);
}

void AFCNavAdapterPushGps(void)
{
    if (!g_bUsedOfGps) return;
    if (g_sGpsInf.status < GPS_OK_FIX_3D) return;   /* 无有效定位，不上报速度量测 */

    TNavMeasPacket meas;
    memset(&meas, 0, sizeof(meas));
    uint64_t nowUs = GetM33StampTimeUs();
    meas.u64TimestampSampleUs  = nowUs;   /* 精确 PPS 时标对齐留待 GPS 接入后补 */
    meas.u64TimestampReceiveUs = nowUs;
    meas.u8Type = MEAS_GPS_VEL_NED;
    meas.u8Dim  = 3U;
    meas.fVal[0] = g_sGpsInf.vx;   /* NED 北向速度 (m/s) */
    meas.fVal[1] = g_sGpsInf.vy;   /* NED 东向速度 (m/s) */
    meas.fVal[2] = g_sGpsInf.vz;   /* NED 地向速度 (m/s) */
    meas.fStdDev[0] = 0.3f;        /* GPS 速度噪声 σ ≈ 0.3 m/s（初值待标定） */
    meas.fStdDev[1] = 0.3f;
    meas.fStdDev[2] = 0.5f;

    AFCNavRouterPushMeas(&meas);

    /* GPS 位置量测（MEAS_GPS_POS_NED）：Home 点有效时 WGS84→NED 转换，水平位置校正 */
    if (GpsHasHomePosition()) {
        float north, east, down;
        GpsLlhToNed(g_sGpsInf.latitude, g_sGpsInf.longitude, g_sGpsInf.alt,
                    &north, &east, &down);

        memset(&meas, 0, sizeof(meas));
        meas.u64TimestampSampleUs  = nowUs;
        meas.u64TimestampReceiveUs = nowUs;
        meas.u8Type = MEAS_GPS_POS_NED;
        meas.u8Dim  = 3U;
        meas.fVal[0] = north;
        meas.fVal[1] = east;
        meas.fVal[2] = down;
        /* 位置噪声 σ：用 GPS 水平/垂直精度 (mm→m)，未知则兜底 3m/5m */
        meas.fStdDev[0] = (g_sGpsInf.hAcc > 0U) ? (float)g_sGpsInf.hAcc * 0.001f : 3.0f;
        meas.fStdDev[1] = (g_sGpsInf.hAcc > 0U) ? (float)g_sGpsInf.hAcc * 0.001f : 3.0f;
        meas.fStdDev[2] = (g_sGpsInf.vAcc > 0U) ? (float)g_sGpsInf.vAcc * 0.001f : 5.0f;

        AFCNavRouterPushMeas(&meas);
    }
}
