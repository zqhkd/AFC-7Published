/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 文 件 名 ： AFC7FaultCheck.c
 * 描    述 ： AFC-7 M33 侧硬故障检测实现（底层阈值判断 + 边沿触发故障上报）
 *           —— 各检查点独立 latch，上升沿经 shmWriteGlobalFault 上报一次；
 *             并同步维护稳态传感器故障位图 g_sensorFaultMask。
 * 版    本 ： V1.00.261227
 *****************************************************************************/
#include "AFC7FaultCheck.h"
#include "AFCSHMTypes.h"   /* TImuData / TBaroData */
#include "AFCShmCommon.h"  /* shmWriteGlobalFault */
#include "IST8310.h"       /* IST8310_GetLastData */
#include "DPS310.h"        /* DPS310_GetLastData */
#include "AFCRcCom.h"      /* g_rcFrameCnt */
#include "AFCGpsCom.h"     /* g_gpsFrameCnt */
#include "MTF02.h"         /* g_mtf02FrameCnt */
#include <math.h>          /* fabsf / sqrtf */

extern uint64_t GetM33StampTimeUs(void);   /* 定义于 AFCTask.c（DWT 硬时标） */

/* 稳态传感器故障位图（bit=AFC7_SENSOR_BIT_*，1=当前故障态） */
volatile uint32_t g_sensorFaultMask = 0U;

/* 每传感器位一个引用计数：多个检查点共享同位时，任一故障置位、全恢复清位。
 * 位图可到 bit16（RC_RECEIVER 0x10000），故计数数组按 bit 位号开 32 项。 */
static uint8_t s_faultCount[32] = { 0U };

static inline uint8_t s_SensorBitIndex(uint32_t bit)
{
    uint8_t idx = 0U;
    while ((bit & 1U) == 0U) { bit >>= 1; idx++; }
    return idx;
}

/* 边沿触发故障上报 + 传感器位引用计数 */
void AFC7_FaultEdge(uint32_t code, uint32_t sensorBit, bool faultNow, bool *pLatch, const char *szMsg)
{
    if (faultNow && !(*pLatch)) {
        shmWriteGlobalFault(code, szMsg);
        *pLatch = true;
        if (sensorBit != 0U) {
            const uint8_t idx = s_SensorBitIndex(sensorBit);
            s_faultCount[idx]++;
            g_sensorFaultMask |= sensorBit;
        }
    } else if (!faultNow && (*pLatch)) {
        *pLatch = false;
        if (sensorBit != 0U) {
            const uint8_t idx = s_SensorBitIndex(sensorBit);
            if (s_faultCount[idx] > 0U) { s_faultCount[idx]--; }
            if (s_faultCount[idx] == 0U) { g_sensorFaultMask &= ~sensorBit; }
        }
    }
}

/* ---- 加计越界（单通道 + 合成值），按惯组独立 latch，共用 3D_ACCEL 位 ---- */
void AFC7_FaultCheckAccel(const TImuData *pImu, uint8_t seg)
{
    if (pImu == NULL) {
        return;
    }
    static bool s_latchCh[4] = { false, false, false, false };   /* 索引 1/2 对应 IMU1/IMU2 */
    static bool s_latchNorm[4] = { false, false, false, false };

    const float ax = pImu->fAcc[0], ay = pImu->fAcc[1], az = pImu->fAcc[2];
    const float normSq = ax * ax + ay * ay + az * az;

    const bool chFault = (fabsf(ax) > AFC7_FAULT_ACC_CH_MAX) ||
                         (fabsf(ay) > AFC7_FAULT_ACC_CH_MAX) ||
                         (fabsf(az) > AFC7_FAULT_ACC_CH_MAX);
    const bool normFault = (normSq > (AFC7_FAULT_ACC_NORM_MAX * AFC7_FAULT_ACC_NORM_MAX));

    uint8_t idx = (seg == AFC_FAULT_SEG_IMU2) ? 2U : 1U;
    /* 单通道/合成值共用 3D_ACCEL 位，引用计数保证任一越界置位、全恢复才清位 */
    AFC7_FaultEdge(AFC_FAULT(seg, 0, AFC_FAULT_TYPE_CH_OVERRANGE),   AFC7_SENSOR_BIT_3D_ACCEL, chFault,   &s_latchCh[idx],   "加计单通道越界");
    AFC7_FaultEdge(AFC_FAULT(seg, 0, AFC_FAULT_TYPE_NORM_OVERRANGE), AFC7_SENSOR_BIT_3D_ACCEL, normFault, &s_latchNorm[idx], "加计合成值越界");
}

/* ---- 磁力计越界（输入已标定补偿后的 Gauss 三轴） ---- */
void AFC7_FaultCheckMag(const float magGauss[3])
{
    static bool s_latchNorm = false;
    static bool s_latchHoriz = false;

    const float mx = magGauss[0], my = magGauss[1], mz = magGauss[2];
    const float len = sqrtf(mx * mx + my * my + mz * mz);
    const float horiz = sqrtf(mx * mx + my * my);

    const bool normFault  = (len < AFC7_FAULT_MAG_NORM_MIN) || (len > AFC7_FAULT_MAG_NORM_MAX);
    const bool horizFault = (horiz < AFC7_FAULT_MAG_HORIZ_MIN) || (horiz > AFC7_FAULT_MAG_HORIZ_MAX);

    /* 总场/水平共用 3D_MAG 位，引用计数保证任一越界置位、全恢复才清位 */
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_MAG, 0, AFC_FAULT_TYPE_NORM_OVERRANGE), AFC7_SENSOR_BIT_3D_MAG, normFault,  &s_latchNorm,  "磁力计总场越界");
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_MAG, 0, AFC_FAULT_TYPE_NORM_OVERRANGE), AFC7_SENSOR_BIT_3D_MAG, horizFault, &s_latchHoriz, "磁力计水平分量越界");
}

/* ---- 气压计越界（压力/温度） ---- */
void AFC7_FaultCheckBaro(const TBaroData *pBaro)
{
    if (pBaro == NULL) {
        return;
    }
    static bool s_latchPress = false;
    static bool s_latchTemp = false;

    /* 压力/温度分别判 + 分别报，便于定位具体原因 */
    const bool pressFault = (pBaro->fPress < AFC7_FAULT_BARO_PRESS_MIN) ||
                            (pBaro->fPress > AFC7_FAULT_BARO_PRESS_MAX);
    const bool tempFault = (pBaro->fTemp < AFC7_FAULT_BARO_TEMP_MIN) ||
                           (pBaro->fTemp > AFC7_FAULT_BARO_TEMP_MAX);
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_BARO, 0, AFC_FAULT_TYPE_CH_OVERRANGE), AFC7_SENSOR_BIT_ABS_PRESSURE, pressFault, &s_latchPress, "气压计压力越界");
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_BARO, 0, AFC_FAULT_TYPE_CH_OVERRANGE), AFC7_SENSOR_BIT_ABS_PRESSURE, tempFault,  &s_latchTemp,  "气压计温度越界");
}

/* ---- GPS 卫星数少/精度低（警告，不置 SYS_STATUS 故障位；"GPS 错误"仅指无帧/中断） ---- */
void AFC7_FaultCheckGps(float hdop, uint32_t hAccMm, uint8_t numSv)
{
    static bool s_latch = false;

    const bool fault = (hdop > AFC7_FAULT_GPS_HDOP_MAX) ||
                       (hAccMm > AFC7_FAULT_GPS_HACC_MAX) ||
                       (numSv < AFC7_FAULT_GPS_NUMSV_MIN);
    /* sensorBit=0：卫星数少/精度低是「提示」，不清 health；真正"GPS 错误"走无帧检测（AFC7_FaultCheckFreshness） */
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_GPS, 0, AFC_FAULT_TYPE_CH_OVERRANGE), 0U, fault, &s_latch, "GPS 卫星数少/精度偏低");
}

/* ---- RC 通道越界（逐通道，通道号入故障码 [23:16]） ---- */
void AFC7_FaultCheckRc(uint8_t ch, uint16_t us)
{
    static bool s_latch[16] = { false };

    const bool fault = (us != 0U) && ((us < AFC7_FAULT_RC_US_MIN) || (us > AFC7_FAULT_RC_US_MAX));
    if (ch < 16U) {
        /* RC 非 SYS_STATUS 传感器位（0x80 撞 MAVLink Vision Position），只报 STATUSTEXT，不置位图 */
        AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_RC, ch + 1U, AFC_FAULT_TYPE_CH_OVERRANGE),
                       0U, fault, &s_latch[ch], "RC 通道越界");
    }
}

/* ---- 数据新鲜度检查（周期 ~1Hz 调用）：无数据/失联 = 时间戳/帧计数 2s 不更新 ---- */
void AFC7_FaultCheckFreshness(const TImuData *pArbImu)
{
    const uint64_t nowUs = GetM33StampTimeUs();
    const uint64_t STALE_US = 2000000ULL;   /* 2s 无更新 → 失联 */

    /* 惯导（仲裁结果时间戳） */
    static uint64_t s_lastImuTs = 0U, s_lastImuSeenUs = 0U;
    static bool s_latchImu = false;
    bool imuFault = false;
    if (pArbImu != NULL && pArbImu->u64TimeSampleUs != 0U) {
        if (pArbImu->u64TimeSampleUs != s_lastImuTs) {
            s_lastImuTs = pArbImu->u64TimeSampleUs;
            s_lastImuSeenUs = nowUs;
        }
        imuFault = (nowUs - s_lastImuSeenUs) > STALE_US;
    }
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_IMU1, 0, AFC_FAULT_TYPE_NO_DATA),
                   AFC7_SENSOR_BIT_3D_GYRO, imuFault, &s_latchImu, "惯导无数据/停滞");

    /* 磁力计（最后样本时间戳） */
    static uint64_t s_lastMagTs = 0U, s_lastMagSeenUs = 0U;
    static bool s_latchMag = false;
    const TMagData *pMag = IST8310_GetLastData();
    bool magFault = false;
    if (pMag != NULL && pMag->u64TimeSampleUs != 0U) {
        if (pMag->u64TimeSampleUs != s_lastMagTs) {
            s_lastMagTs = pMag->u64TimeSampleUs;
            s_lastMagSeenUs = nowUs;
        }
        magFault = (nowUs - s_lastMagSeenUs) > STALE_US;
    } else {
        magFault = true;   /* 无有效样本 */
    }
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_MAG, 0, AFC_FAULT_TYPE_NO_DATA),
                   AFC7_SENSOR_BIT_3D_MAG, magFault, &s_latchMag, "磁力计无数据");

    /* 气压计（最后样本时间戳） */
    static uint64_t s_lastBaroTs = 0U, s_lastBaroSeenUs = 0U;
    static bool s_latchBaro = false;
    const TBaroData *pBaro = DPS310_GetLastData();
    bool baroFault = false;
    if (pBaro != NULL && pBaro->u64TimeSampleUs != 0U) {
        if (pBaro->u64TimeSampleUs != s_lastBaroTs) {
            s_lastBaroTs = pBaro->u64TimeSampleUs;
            s_lastBaroSeenUs = nowUs;
        }
        baroFault = (nowUs - s_lastBaroSeenUs) > STALE_US;
    } else {
        baroFault = true;
    }
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_BARO, 0, AFC_FAULT_TYPE_NO_DATA),
                   AFC7_SENSOR_BIT_ABS_PRESSURE, baroFault, &s_latchBaro, "气压计无数据");

    /* GPS（逐帧帧计数）：彻底无帧（未插/损坏）→ 无数据/失联 */
    static uint16_t s_lastGpsFrame = 0U;
    static uint64_t s_lastGpsSeenUs = 0U;
    static bool s_latchGps = false;
    if (g_gpsFrameCnt != s_lastGpsFrame) {
        s_lastGpsFrame = g_gpsFrameCnt;
        s_lastGpsSeenUs = nowUs;
    }
    const bool gpsFault = (nowUs - s_lastGpsSeenUs) > STALE_US;
    /* GPS 无帧/中断 = 真"错误"（清 health 位） */
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_GPS, 0, AFC_FAULT_TYPE_NO_DATA),
                   AFC7_SENSOR_BIT_GPS, gpsFault, &s_latchGps, "GPS 无帧/未检测到模块");

    if (!gpsFault) {
        /* GPS 无法定位（有帧但无 3D 定位，含 0 星）：这是「待定位」而非硬件故障，sensorBit=0 不清
         * SYS_STATUS health 位，仅 STATUSTEXT 提示；定位状态由 GPS_RAW_INT 的 fix_type 上行。 */
        static bool s_latchNoFix = false;
        const bool noFix = (g_sGpsInf.status < GPS_OK_FIX_3D);
        AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_GPS, 0, AFC_FAULT_TYPE_CH_OVERRANGE),
                       0U, noFix, &s_latchNoFix, "GPS 待定位（卫星数不足/无 3D 定位）");

        /* GPS 精度低（有 3D 定位但 HDOP/HAcc 差）→ 仅提示，不清 health 位 */
        if (!noFix) {
            AFC7_FaultCheckGps(g_sGpsInf.hdop, g_sGpsInf.hAcc, g_sGpsInf.num_sats);
        }
    }

    /* 遥控接收机（有效帧计数） */
    static uint16_t s_lastRcFrame = 0U;
    static uint64_t s_lastRcSeenUs = 0U;
    static bool s_latchRc = false;
    if (g_rcFrameCnt != s_lastRcFrame) {
        s_lastRcFrame = g_rcFrameCnt;
        s_lastRcSeenUs = nowUs;
    }
    const bool rcTimeout = (nowUs - s_lastRcSeenUs) > STALE_US;
    /* 帧超时（接收机断线 / CRSF 无帧）→ 回灌统一失控标志，供 u8FailsafeStatus 上行 */
    if (rcTimeout) {
        g_bRcFailsafe = true;
    }
    /* RC 健康位 = 无超时 且 无失控：发射机关机（SBUS flags → g_bRcFailsafe）与断线（超时）都清位 */
    const bool rcFault = rcTimeout || g_bRcFailsafe;
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_RC, 0, AFC_FAULT_TYPE_NO_DATA),
                   AFC7_SENSOR_BIT_RC, rcFault, &s_latchRc, "遥控接收机失联/失控");

    /* 光流/测距（有效帧计数）：未连接 → 无帧故障（在位已由帧计数判定，此处清 health） */
    static uint32_t s_lastMtf02Frame = 0U;
    static uint64_t s_lastMtf02SeenUs = 0U;
    static bool s_latchMtf02 = false;
    if (g_mtf02FrameCnt != s_lastMtf02Frame) {
        s_lastMtf02Frame = g_mtf02FrameCnt;
        s_lastMtf02SeenUs = nowUs;
    }
    const bool mtf02Fault = (nowUs - s_lastMtf02SeenUs) > STALE_US;
    AFC7_FaultEdge(AFC_FAULT(AFC_FAULT_SEG_OPTFLOW, 0, AFC_FAULT_TYPE_NO_DATA),
                   AFC7_SENSOR_BIT_OPTICAL_FLOW, mtf02Fault, &s_latchMtf02, "光流/测距 MTF02 无帧");
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
