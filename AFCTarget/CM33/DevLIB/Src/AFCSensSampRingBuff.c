/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCSensSampRingBuff.c
 * 描    述 ：AFC-7 多速率传感器采样与 SHM 上行总线源文件
 *           统一走 Common/ 权威契约 + gp_AFC7ShmMap 唯一锚点 + 无锁 API。
 * 版    本 ：V7.02.260903
 *
 * 【重构要点】:
 *   1. 废除 0x0A080000 / 0x38002000 硬地址，全部经 gp_AFC7ShmMap 寻址；
 *   2. 废除 TA35ToM33CtrlCmd / TA35ToM33PerceptionData 遗留结构体；
 *   3. 上行一律 SHMWriteData，下行一律 SHMReadData，杜绝 memcpy 直写 SHM。
 *****************************************************************************/
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "stm32mp2xx.h"
#include "AFCSensSampRingBuff.h"
#include "AFCSHMComm.h"      // gp_AFC7ShmMap / SHMWriteData / SHMReadData
#include "M33RingBuff.h"        // 本地环形缓冲 (仅 M33 私有 SRAM)
#include "AFCTestPerfObs.h"      // DWT CYCCNT 周期埋点 (仅 ARBITRATE_ETC_TEST_TIME_STUB 开启时生效)
#include "AFCGlobalVar.h"
#include "AFCGpsCom.h"      // g_bUsedOfGps (GPS 驱动可用标志，供 ReadAndPush 门控)
#include "AFCRcCom.h"       // g_bRcFailsafe (统一失控标志，供 SBusRC_ReadAndPush 上行)

extern uint64_t GetM33StampTimeUs(void);   // 定义于 AFCTask.c (DWT 硬时标)

/* ---- 采样基准周期：1ms 硬实时卡点 (us) ---- */
uint32_t g_iMinSamplePeriod = 1000U;

volatile ESystemRunMode g_eCurrentRunMode = RUN_MODE_FLIGHT;

/* ---- 慢速传感器上行周期（1ms 基拍整数倍，单位 ms）----
 * 仅 GPS 与 RC_SBUS 仍走 ReadAndPush 周期上行；IMU/磁力计/气压计/空速计已迁移独立
 * 驱动、不经本表（磁力计 50Hz、气压计 20Hz 等分频直接在 AFCTask.c 内按 tick 取模）。 */
#define SENSOR_GPS_UPLOAD_PERIOD_MS       100U   /* GPS 10Hz 上行 */
#define SENSOR_RC_SBUS_UPLOAD_PERIOD_MS    20U   /* RC 50Hz 上行 */

/* ---- 传感器通道配置 ---- */
typedef struct {
    ESensorID      eSensorId;
    const char*    szName;
    size_t         uDataSize;          /* = sizeof(TImuData) 等，与 Common 契约一致 */
    volatile void* pShmPayloadAddr;    /* 编译期绑定到 gp_AFC7ShmMap 对应分区 payload */
    M33RingBuff_t     sLocalRing;         /* M33 私有本地环形缓冲 (仅 SRAM，绝不碰 SHM) */
} TSensorChan;

static TSensorChan s_astSensorChan[SENSOR_TYPE_COUNT];

/* ---- 每通道本地对象环形缓冲的静态存储池 ----
 * 容量 32 (2 的幂次方)，槽宽须覆盖最大对象 TGpsData (现 88B，8 字节对齐)。 */
#define SENSOR_RING_CAPACITY   32U
#define SENSOR_RING_SLOT_BYTES 88U
AFC_STATIC_ASSERT(sizeof(TGpsData) <= SENSOR_RING_SLOT_BYTES, "TGpsData exceeds local ring slot width");
static uint8_t s_astSensorStorage[SENSOR_TYPE_COUNT][SENSOR_RING_CAPACITY * SENSOR_RING_SLOT_BYTES];

/* ---- 分区3 各传感器子通道 payload 地址 (经 gp_AFC7ShmMap 强类型寻址) ----
 * payload 紧邻各子通道 TEnvelopeHeader 之后，SHMWriteData 会自动定位其帧头。 */
#define SHM_IMU_PAYLOAD       ((volatile void*)&gp_AFC7ShmMap->sensPart.sICM42688.data)
#define SHM_IMU2_PAYLOAD      ((volatile void*)&gp_AFC7ShmMap->sensPart.sICM20602.data)
#define SHM_BARO_PAYLOAD      ((volatile void*)&gp_AFC7ShmMap->sensPart.sDPS310.data)
#define SHM_MAG_PAYLOAD       ((volatile void*)&gp_AFC7ShmMap->sensPart.sIST8310.data)
#define SHM_GPS_PAYLOAD       ((volatile void*)&gp_AFC7ShmMap->sensPart.sGps.data)
#define SHM_AIRSPEED_PAYLOAD  ((volatile void*)&gp_AFC7ShmMap->sensPart.sMS5525.data)
#define SHM_RC_PAYLOAD        ((volatile void*)&gp_AFC7ShmMap->rcPart.data)

/* ---- 由中断异步维护的全局设备变量 ---- */
static TGpsData       s_stGpsGlobal;      /* 由 GPS UART 解析中断维护 */
static TRcData        s_stRcSbusGlobal;   /* 由 SBUS 解析中断维护 */

/* ==========================================================================
 * 统一上行封装：无锁写 SHM 单帧快照 + 本地环形缓冲入队
 *   帧布局与 Common 契约同构，u64TimeSampleUs 恒居结构体首位。
 * ========================================================================== */
static void SensorPushFrame(ESensorID eId, const void* pFrame, uint64_t u64QueryUs)
{
    TSensorChan* pChan = &s_astSensorChan[eId];

    SHMWriteData(pChan->pShmPayloadAddr, pFrame, pChan->uDataSize, u64QueryUs);
    M33RingBuff_Push(&pChan->sLocalRing, pFrame);
}

/* 本地环形缓冲单帧入队（供外部驱动如 ICM42688.c 在 SHM 上行后回灌），
 * 仅写 M33 私有本地环形缓冲，不碰 SHM。 */
void AFCSensorRingBuff_EnqueueFrame(ESensorID eId, const void* pFrame)
{
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_START();
#endif
    if (eId >= SENSOR_TYPE_COUNT || pFrame == NULL) {
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_RINGBUFF_ENQUEUEFRAME);
#endif
        return;
    }
    TSensorChan* pChan = &s_astSensorChan[eId];
    M33RingBuff_Push(&pChan->sLocalRing, pFrame);
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_END(PERF_IDX_RINGBUFF_ENQUEUEFRAME);
#endif
}

void InitAFCSensorRingBuff(ESystemRunMode eMode)
{
    g_eCurrentRunMode = eMode;

    static const char* const szNames[SENSOR_TYPE_COUNT] = {
        "ICM42688", "ICM20602", "DPS310", "IST8310", "GPS", "MS5525", "RC_SBUS"
    };
    static const size_t auDataSize[SENSOR_TYPE_COUNT] = {
        sizeof(TImuData), sizeof(TImuData), sizeof(TBaroData),
        sizeof(TMagData), sizeof(TGpsData), sizeof(TAirspeedData), sizeof(TRcData)
    };

    /* SHM payload 地址须运行时绑定 (gp_AFC7ShmMap 为链接期常量，非编译期常量) */
    volatile void* apPayload[SENSOR_TYPE_COUNT];
    apPayload[SENSOR_IMU_ICM42688] = SHM_IMU_PAYLOAD;
    apPayload[SENSOR_IMU_ICM20602] = SHM_IMU2_PAYLOAD;
    apPayload[SENSOR_BARO_DPS310]  = SHM_BARO_PAYLOAD;
    apPayload[SENSOR_MAG_IST8310]  = SHM_MAG_PAYLOAD;
    apPayload[SENSOR_GPS]          = SHM_GPS_PAYLOAD;
    apPayload[SENSOR_AIRSPEED]     = SHM_AIRSPEED_PAYLOAD;
    apPayload[SENSOR_RC_SBUS]      = SHM_RC_PAYLOAD;

    for (int i = 0; i < SENSOR_TYPE_COUNT; i++) {
        s_astSensorChan[i].eSensorId       = (ESensorID)i;
        s_astSensorChan[i].szName          = szNames[i];
        s_astSensorChan[i].uDataSize       = auDataSize[i];
        s_astSensorChan[i].pShmPayloadAddr = apPayload[i];
        M33RingBuff_Init(&s_astSensorChan[i].sLocalRing,
                         s_astSensorStorage[i],
                         (uint32_t)auDataSize[i],
                         SENSOR_RING_CAPACITY);
    }
}

/* ==========================================================================
 * 各传感器 ReadAndPush：周期判定 + 采集 + 盖时标 + 上行
 *   (IMU/磁力计已迁移为独立驱动，此处仅保留 GPS 与 SBUS 慢速通道)
 * ========================================================================== */
void FemtMesGPS_ReadAndPush(uint32_t u32CurrentTick, uint64_t u64QueryUs)
{
    if (!g_bUsedOfGps) return;   /* GPS 未使能 (initGps 未调用)：不上行零帧 */

    if ((u32CurrentTick % SENSOR_GPS_UPLOAD_PERIOD_MS) != 0) return;

    TGpsData gps;
    __disable_irq();
    gps = s_stGpsGlobal;      /* 结构体整体赋值：中断安全快照 */
    __enable_irq();

    /* u64TimeSampleUs 已由 GPS 解析路径经 EvaluateGpsTimeValidity 完成 PPS 时标对齐，此处不再覆盖 */
    SensorPushFrame(SENSOR_GPS, &gps, u64QueryUs);
}

void SBusRC_ReadAndPush(uint32_t u32CurrentTick, uint64_t u64QueryUs)
{
    if ((u32CurrentTick % SENSOR_RC_SBUS_UPLOAD_PERIOD_MS) != 0) return;

    TRcData rc;
    __disable_irq();
    rc = s_stRcSbusGlobal;
    __enable_irq();

    rc.u64TimeSampleUs = u64QueryUs;
    /* 统一失控标志：SHM 的 u8FailsafeStatus = g_bRcFailsafe（帧内 flags | 帧超时）。
     * CRSF 0x16 无 flags 字节，其失控由 AFC7_FaultCheckFreshness 的帧超时置 g_bRcFailsafe，
     * 此处据此覆盖，确保 A35/QGC 读到的失控标志覆盖 SBUS/CRSF/FPort 三种协议。 */
    rc.u8FailsafeStatus = g_bRcFailsafe ? 1U : 0U;
    SensorPushFrame(SENSOR_RC_SBUS, &rc, u64QueryUs);   /* 上行原始 us（QGC 标校页采集原始 min/trim/max） */
}

/* ==========================================================================
 * 算法层异步时标对齐提取：从本地环形缓冲回溯取最贴合目标时刻的一帧
 *   帧布局与 Common 契约同构，u64TimeSampleUs 恒居帧首。
 * ========================================================================== */
bool GetSensorIdData(ESensorID eId, uint64_t u64TargetTimeUs, uint8_t* pOutData)
{
    if (eId >= SENSOR_TYPE_COUNT || pOutData == NULL) return false;

    TSensorChan* pChan = &s_astSensorChan[eId];
    __attribute__((aligned(8))) uint8_t tempFrame[SENSOR_RING_SLOT_BYTES];
    bool matchFound = false;

    __disable_irq();
    while (M33RingBuff_Pop(&pChan->sLocalRing, tempFrame)) {
        uint64_t frameTimeUs = *(const uint64_t*)tempFrame;

        if (frameTimeUs >= u64TargetTimeUs) {
            for (uint32_t i = 0; i < pChan->uDataSize; i++) {
                pOutData[i] = tempFrame[i];
            }
            matchFound = true;
            break;
        }
        /* 时标早于目标时刻的旧帧直接弹出丢弃 (覆盖式历史，保证算法拿到最新鲜样本) */
    }
    __enable_irq();
    return matchFound;
}

/* ==========================================================================
 * 导航控制指令下行 (分区5)：SHMReadData + LatchFlag 一致性快照
 * ========================================================================== */
bool GetNavControlCmdFromShm(TNavControlCmdStru* pOutCmd)
{
    if (pOutCmd == NULL) return false;

    TEnvelopeHeader hdr;
    return SHMReadData(&hdr,
                       (void*)pOutCmd,
                       (volatile void*)&gp_AFC7ShmMap->navCmdPart.navCmd,
                       sizeof(TNavControlCmdStru));
}

/* GPS 解析中断回写全局快照：ISR 单写者直写，读者 (FemtMesGPS_ReadAndPush) 临界区防读撕裂 */
void AFCSensorRingBuff_SetGpsData(const TGpsData* pGps)
{
    if (pGps == NULL) return;
    s_stGpsGlobal = *pGps;
}

/* 遥控解析中断回写全局快照：USART3 ISR 单写者直写，读者 (SBusRC_ReadAndPush) 临界区防读撕裂 */
void AFCSensorRingBuff_SetRcData(const TRcData* pRc)
{
    if (pRc == NULL) return;
    s_stRcSbusGlobal = *pRc;
}

/* ==========================================================================
 * GPS 绝对时间与 PPS 硬件脉冲的时空对齐状态机
 *   M33 EXTI 捕获 PPS 锁存本地时标，串口解析出 UTC 后判定配对有效性。
 * ========================================================================== */
void EvaluateGpsTimeValidity(TGpsData *pGpsData, uint32_t currentUtcMs)
{
    pGpsData->u32GpsUtcTimeMs = currentUtcMs;

    if (g_bGPSPpsCaptured) {
        uint64_t currentM33Time = GetM33StampTimeUs();

        if ((currentM33Time - g_iGPSPpsStampTimeUs) < 200000ULL) {
            pGpsData->u64TimeSampleUs = g_iGPSPpsStampTimeUs;
            pGpsData->u8TimeValidFlag = 2;   /* UTC + PPS 联合对齐有效 */
        } else {
            pGpsData->u64TimeSampleUs = currentM33Time;
            pGpsData->u8TimeValidFlag = 1;   /* 仅 UTC 有效 */
        }
        g_bGPSPpsCaptured = false;
    } else {
        pGpsData->u64TimeSampleUs = GetM33StampTimeUs();
        pGpsData->u8TimeValidFlag = 1;
    }
}