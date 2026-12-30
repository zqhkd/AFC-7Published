/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCGpsCom.c
 * 描    述 ：AFC-7 GPS通用平台 — 主模块
 *            (DMA ISR + 协议调度 + 配置管理 + Home点 + 卫星订阅 + 工具函数)
 * 版    本 ：V7.01.260806
 * 官    网 ：www.acecreator.com
 * 淘    宝 ：acecreator.taobao.com
 * 公 众 号 ：飞行控制与仿真
*****************************************************************************/
#include "AFCGpsCom.h"
#include "AFCGlobalVar.h"
#include "AFCSensSampRingBuff.h"
#include "M33RingBuff.h"
#include "ACGCommonAPI.h"
#include "AFCSHMComm.h"   /* gp_AFC7ShmMap / SHMWriteData（卫星星空图逐星上行） */

#include <string.h>
#include <math.h>
#include "usart.h"
#include "AFCTestCorrObs.h"   /* 排故场景观测开关 AFC7_OBS_SCEN_GPS_UART */

/* =========================================================================
 * 编译时配置: GPS解析模式选择
 * ========================================================================= */
#define GPS_PARSE_MODE_ISR      0   // ISR中解析 (AFC-5/6验证, 默认)
#define GPS_PARSE_MODE_DEFERRED 1   // 延后到任务解析 (实验性)
#define GPS_PARSE_MODE          GPS_PARSE_MODE_ISR

/* =========================================================================
 * 内部常量
 * ========================================================================= */
#define GPS_DEV_M10    11
#define GPS_DEV_NANO   21
#define GpsCom_MAX_Rx_SIZE   1024  // DMA接收缓冲区大小 (UBX NAV-PVT ~100B；NMEA 含 GSV 突发~700B，1.5x 裕量取 1024)

/* =========================================================================
 * 全局变量
 * ========================================================================= */
uint8_t  g_iGpsDev;                          // GPS设备类型
uint8_t  g_sGpsComRxBuf[GpsCom_MAX_Rx_SIZE]; // DMA接收缓冲区
bool     g_bUsedOfGps      = false;   // GPS 驱动可用标志 (initGps 后置 true；访问点据此门控)
bool     g_bGpsUpdateFlg   = false;          // 数据更新标志
bool     g_bGpsPpsSignal    = false;          // PPS秒脉冲
volatile uint16_t g_gpsFrameCnt = 0;         // 本 boot 有效帧累计（逐帧更新，硬故障"无帧"检测用）

GpsInf   g_sGpsInf;                          // 内部GPS导航信息
#ifdef AFC7_OBS_SCEN_GPS_UART
volatile uint32_t g_gpsIsrCnt = 0;           // 诊断：USART6 IDLE 中断进入次数 (GDB 直读，判定 RX 是否有数据)
volatile uint32_t g_gpsByteCnt = 0;          // 诊断：DMA 累计接收字节数
volatile uint8_t  g_GpsDbgRaw[128] = {0};    // 诊断：最近一次 IDLE 突发的前 128 字节原始 NMEA (GDB/Live Watch 直读，判字节是否刷新)
volatile uint16_t g_GpsDbgRawLen = 0;        // 诊断：最近一次突发的字节数
#endif
static M33RingBuff_t g_GpsRingBuf;              // 静态无锁RingBuffer (替代AFC-6 malloc)
#define GPS_RINGBUF_CAPACITY 1024U              // 字节流环形缓冲容量 (必须是 2 的幂次方)
static uint8_t s_GpsRingStorage[GPS_RINGBUF_CAPACITY]; // 静态字节流存储池

// GPS配置与状态
static TGpsConfig   s_GpsConfig;             // 当前GPS配置
static TGpsStatistics s_GpsStats;            // 统计信息
static EGpsProtocol s_DetectedProtocol = GPS_PROTO_AUTO;

// 上电自动配置状态 (GpsService 周期服务驱动)
static bool     s_bAutoConfigSent = false;   // 是否已下发过自动配置
static uint32_t s_u32GpsInitMs = 0;          // initGps 时刻的 M33 毫秒时标

// Home点
static bool   s_bHasHome = false;
static double s_dHomeLat = 0.0;
static double s_dHomeLon = 0.0;
static float  s_fHomeAlt = 0.0f;

// 卫星信息订阅
static bool     s_bSatReportEnabled = false;
static uint16_t s_u16SatReportIntervalMs = 2000;
static uint32_t s_u32LastSatReportMs = 0;
TGpsSatData s_SatData;   /* 跨文件共享：卫星订阅缓存，AFCGpsUblox.c / AFCGpsNmea.c 直接写入 (局部 extern 引用) */

// 时间基准
static uint32_t s_u32LastNavMessageMs = 0;

/* =========================================================================
 * 内部函数声明
 * ========================================================================= */
static void GpsParseTask(void);
static void GpsCheckTimeout(void);
static bool GpsApplyConfigToModule(const TGpsConfig* pCfg);
static void GpsDefaultConfig(TGpsConfig* pCfg);

/* =========================================================================
 * 外部协议驱动注册 (定义在AFCGpsUblox.c / AFCGpsNmea.c)
 * ========================================================================= */
extern const TGpsProtocolDriver g_UbloxDriver;
extern const TGpsProtocolDriver g_NmeaDriver;

static const TGpsProtocolDriver* s_pActiveDriver = NULL;

/* =========================================================================
 * Weak函数钩子 (用户可覆盖)
 * ========================================================================= */
__weak void GpsInf2ModelVar(void) { }
__weak void GpsPpsSignal2ModelVar(void) { }

/* =========================================================================
 * 协议自动检测
 * ========================================================================= */
EGpsProtocol GpsDetectProtocol(uint8_t firstByte)
{
    if (firstByte == UBX_PREAMBLE1) {
        return GPS_PROTO_UBX;
    }
    if (firstByte == NMEA_PREAMBLE) {
        return GPS_PROTO_NMEA;
    }
    return GPS_PROTO_AUTO;
}

/* =========================================================================
 * GPS数据超时检测
 * ========================================================================= */
static void GpsCheckTimeout(void)
{
    uint32_t nowMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);

    if (g_sGpsInf.eCommState == GPS_COMM_STATE_RECEIVING) {
        if ((nowMs - s_u32LastNavMessageMs) > GPS_TIMEOUT_MS) {
            g_sGpsInf.eCommState = GPS_COMM_STATE_LOST;
            g_sGpsInf.status = NO_GPS;
            g_sGpsInf.num_sats = 0;
            s_GpsStats.u32Timeouts++;
        }
    }
}

/* =========================================================================
 * GPS 周期服务 (10Hz 传感器采集任务上下文调用，禁止在 ISR 中调用)
 *   —— 上电自动配置：u8AutoConfig=1 时，模块上电稳定 (~2s) 后下发一次配置。
 *      M10 出厂默认输出 NMEA，必须下发 CFG-VALSET 使其切换到 UBX NAV-PVT，
 *      否则 UBX 驱动收不到任何帧 (GPS 永远 NO_FIX)。
 * ========================================================================= */
void GpsService(void)
{
    if (!g_bUsedOfGps) {
        return;   /* GPS 未使能 (initGps 未调用)：上电自动配置不执行 */
    }

    uint32_t nowMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);   /* 统一用 M33 单调微秒时标 */

    if (!s_bAutoConfigSent && s_GpsConfig.u8AutoConfig) {
        if ((nowMs - s_u32GpsInitMs) >= 2000U) {
            s_bAutoConfigSent = true;
            GpsApplyConfigToModule(&s_GpsConfig);
        }
    }
}

/* =========================================================================
 * GpsInf → TGpsData 映射 (内部结构体 → SHM 分区3 sGps 载荷，88B 契约)
 * ========================================================================= */
static void GpsInfToShmGpsData(const GpsInf* pInf, TGpsData* pData)
{
    if (!pInf || !pData) return;

    memset(pData, 0, sizeof(*pData));
    pData->dGpsLon          = pInf->longitude;
    pData->dGpsLat          = pInf->latitude;
    pData->fGpsAlt          = pInf->alt;
    pData->fGeoidSep        = pInf->fGeoidSep;
    pData->fVNED.x          = pInf->vx;
    pData->fVNED.y          = pInf->vy;
    pData->fVNED.z          = pInf->vz;
    pData->fGroundSpeed     = pInf->ground_speed;
    pData->fGroundCourse    = pInf->ground_course_cd;
    pData->fHeadDeg         = pInf->ground_course_cd;   /* 航向角暂以航迹角代偿，磁航向融合后替换 */
    pData->fTemp            = pInf->fTemp;
    pData->u16Hdop          = (uint16_t)(pInf->hdop * 100.0f);
    pData->u16Vdop          = (uint16_t)(pInf->vdop * 100.0f);
    pData->u16Pdop          = (uint16_t)(pInf->pdop * 100.0f);
    pData->u32HAcc          = pInf->hAcc;
    pData->u32VAcc          = pInf->vAcc;
    pData->u32SAcc          = pInf->sAcc;
    pData->iFixStatus       = (uint8_t)pInf->status;
    pData->u8NumSatellites  = pInf->num_sats;
    /* u32GpsUtcTimeMs / u64TimeSampleUs / u8TimeValidFlag 由 EvaluateGpsTimeValidity 统一填充 */
}

/* GPS 解析出新帧后：映射 → PPS 时标对齐 → 回写传感器总线全局快照 (SHM 上行前级) */
static void GpsPushToSensorBus(void)
{
    TGpsData tgps;
    GpsInfToShmGpsData(&g_sGpsInf, &tgps);
    EvaluateGpsTimeValidity(&tgps, g_sGpsInf.gps_time * 1000U);
    AFCSensorRingBuff_SetGpsData(&tgps);
}

/* 单字节解析 + 新数据账务：UBX (GpsParseTask) 与 NMEA (直解析) 共用，保证 NMEA 也置更新标志并推 SHM */
static void GpsProcessByte(uint8_t byte)
{
    if (s_pActiveDriver && s_pActiveDriver->parseFrame) {
        if (s_pActiveDriver->parseFrame(byte)) {
            g_bGpsUpdateFlg = true;
            s_u32LastNavMessageMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);
            s_GpsStats.u32ValidFrames++;
            s_GpsStats.u32TotalFrames++;

            if (g_sGpsInf.status >= GPS_OK_FIX_3D) {
                g_sGpsInf.eCommState = GPS_COMM_STATE_RECEIVING;
            }
            s_GpsStats.u32LastFixTimestampMs = s_u32LastNavMessageMs;

            GpsInf2ModelVar();
            GpsPushToSensorBus();
        }
    } else {
        s_GpsStats.u32TotalFrames++;
    }
}

/* =========================================================================
 * 第一部分: 三大公开接口
 * ========================================================================= */

/**
 * @brief 初始化GPS模块
 */
void initGps(uint8_t iGpsDev)
{
    g_bGpsUpdateFlg = false;
    g_bUsedOfGps    = true;

    // 初始化静态RingBuffer (字节流: elementSize=1, capacity=1024)
    M33RingBuff_Init(&g_GpsRingBuf, s_GpsRingStorage, 1U, GPS_RINGBUF_CAPACITY);

    // 设备类型选择
    if (iGpsDev == 0) {
        g_iGpsDev = GPS_DEV_M10;
        s_pActiveDriver = &g_UbloxDriver;
        s_DetectedProtocol = GPS_PROTO_UBX;
    } else {
        g_iGpsDev = GPS_DEV_NANO;
        s_pActiveDriver = &g_NmeaDriver;
        s_DetectedProtocol = GPS_PROTO_NMEA;
    }

    // 加载默认配置
    GpsDefaultConfig(&s_GpsConfig);

    // 记录初始化时标，供 GpsService 上电自动配置的延时判断 (模块上电约 1~2s 稳定)
    s_bAutoConfigSent = false;
    s_u32GpsInitMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);

    // 初始化GpsInf
    memset(&g_sGpsInf, 0, sizeof(GpsInf));
    g_sGpsInf.eCommState = GPS_COMM_STATE_UNKNOWN;

    // 初始化统计
    GpsResetStatistics();

    // 初始化Home点
    s_bHasHome = false;

    // 初始化卫星信息
    memset(&s_SatData, 0, sizeof(TGpsSatData));
    s_bSatReportEnabled = false;

    // 启动 DMA 前先清空接收器：清除「使能接收器 → 启动 DMA」窗口内积累的 ORE/RXNE 与残留字节，
    // 否则 HAL_UART_Receive_DMA 一旦使能 EIE 就会立刻触发一次 ORE 干扰中断（打断首次 IDLE 检测）。
    __HAL_UART_CLEAR_FLAG(&GpsCom, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(&GpsCom, UART_RXDATA_FLUSH_REQUEST);

    // 初始化DMA串口接收 (直接使用 HAL UART DMA，替代老 InitComDMA 封装)
    HAL_UART_Receive_DMA(&GpsCom, g_sGpsComRxBuf, GpsCom_MAX_Rx_SIZE);

    // 使能 IDLE 空闲中断：一帧接收完成后由 USART6_IRQHandler → ProGpsComRcvIRQ 触发解析
    __HAL_UART_ENABLE_IT(&GpsCom, UART_IT_IDLE);

    // 调用协议特定初始化
    if (s_pActiveDriver && s_pActiveDriver->init) {
        s_pActiveDriver->init();
    }

    g_sGpsInf.eCommState = GPS_COMM_STATE_DETECTING;
}

/**
 * @brief 获取GPS导航信息 (通道索引 0~25)
 */
double getGpsData(uint8_t iChannel)
{
    double fVal = 0.0;

    switch (iChannel) {
        // ===== AFC-6兼容通道 (0~12) =====
        case  0: fVal = (double)g_sGpsInf.gps_time;              break;
        case  1: fVal = g_sGpsInf.longitude;                     break;
        case  2: fVal = g_sGpsInf.latitude;                      break;
        case  3: fVal = (double)g_sGpsInf.alt;                   break;
        case  4: fVal = (double)g_sGpsInf.vx;                    break;
        case  5: fVal = (double)g_sGpsInf.vy;                    break;
        case  6: fVal = (double)g_sGpsInf.vz;                    break;
        case  7: fVal = (double)g_sGpsInf.ground_speed;          break;
        case  8: fVal = (double)g_sGpsInf.ground_course_cd;      break;
        case  9:
            if (g_iGpsDev == GPS_DEV_M10) fVal = (double)g_sGpsInf.status;
            else                          fVal = (double)g_sGpsInf.gpssta;
            break;
        case 10: fVal = (double)g_sGpsInf.num_sats;              break;
        case 11: fVal = (double)g_sGpsInf.hdop;                  break;
        case 12: fVal = (double)g_sRealTimeCount.fcsM33Time;     break;

        // ===== AFC-7新增通道 (13~25) =====
        case 13: fVal = (double)g_sGpsInf.pdop;                  break;
        case 14: fVal = (double)g_sGpsInf.vdop;                  break;
        case 15: fVal = (double)g_sGpsInf.hAcc * 0.001;          break;
        case 16: fVal = (double)g_sGpsInf.vAcc * 0.001;          break;
        case 17: fVal = (double)g_sGpsInf.fGeoidSep;             break;
        case 18: fVal = (double)g_sGpsInf.ground_course_cd;      break;
        case 19: fVal = (double)g_sGpsInf.fHeadMot;              break;
        case 20: fVal = (double)g_sGpsInf.u16GpsWeek;            break;
        case 21: fVal = (double)g_sGpsInf.u32GpsTowMs;           break;
        case 22: fVal = (double)(g_sGpsInf.gps_time * 1000U);    break;
        case 23: fVal = (double)g_sGpsInf.u16NavIntervalMs;      break;
        case 24: fVal = (double)g_sGpsInf.fTemp;                 break;
        case 25: fVal = (double)g_sGpsInf.eCommState;            break;
        default: fVal = 0.0;                                     break;
    }
    return fVal;
}

/**
 * @brief MP2 HPDMA3 手动停止 UART RX DMA（替代 HAL_UART_AbortReceive）
 * @note  HAL_UART_AbortReceive → HAL_DMA_Abort 在 HPDMA3 上会「挂起+死等 SUSPF」，
 *        而 SUSPF 在 IDLE 中断场景下不置位 → 死锁，故不能用 HAL_DMA_Abort。
 *        改用 HAL_DMA_DeInit + HAL_DMA_Init 完整重建通道（含 linked-list 与
 *        缓冲区地址），规避死等的同时保证每次 restart 缓冲区地址正确。
 */
static void GpsUartAbortRxManual(void)
{
    /* 1. 关闭接收相关中断（PEIE/RXNEIE/EIE/RXFTIE） */
    CLEAR_BIT(GpsCom.Instance->CR1, (USART_CR1_PEIE | USART_CR1_RXNEIE_RXFNEIE));
    CLEAR_BIT(GpsCom.Instance->CR3, (USART_CR3_EIE | USART_CR3_RXFTIE));

    /* 2. 关闭 UART RX DMA 请求 */
    if (READ_BIT(GpsCom.Instance->CR3, USART_CR3_DMAR) != 0U) {
        CLEAR_BIT(GpsCom.Instance->CR3, USART_CR3_DMAR);
    }

    /* 3. 用 HAL 标准 DeInit+Init 完整复位 DMA 通道（重建 linked-list 与缓冲区地址）。
       裸 __HAL_DMA_DISABLE 只停通道、不清 LLI，反复 abort/restart 后 HPDMA3 会写错
       目标地址 → g_sGpsComRxBuf 不再被更新（表现为 IDLE 中断还在、缓冲区却冻结）。 */
    if (GpsCom.hdmarx != NULL) {
        GpsCom.hdmarx->XferAbortCallback = NULL;
        HAL_DMA_DeInit(GpsCom.hdmarx);
        HAL_DMA_Init(GpsCom.hdmarx);
    }

    /* 4. 复位接收计数 + 清错误标志 + 刷 RX FIFO + 复位 UART 状态 */
    GpsCom.RxXferCount = 0U;
    __HAL_UART_CLEAR_FLAG(&GpsCom, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(&GpsCom, UART_RXDATA_FLUSH_REQUEST);
    GpsCom.RxState = HAL_UART_STATE_READY;
    GpsCom.ReceptionType = HAL_UART_RECEPTION_STANDARD;
}

/* 解析已收到的 len 字节 NMEA/UBX 数据 + 重启 DMA 接收。
 * IDLE 帧边界 与 DMA 缓冲满(收满 GpsCom_MAX_Rx_SIZE 字节) 两种场景共用。 */
static void GpsParseReceived(uint32_t len)
{
    if (len == 0U) {
        return;
    }

    g_gpsFrameCnt++;   /* 逐帧更新：硬故障"无帧"检测的帧新鲜度信号 */

    /* DMA 写 → CPU 读：读前 Invalidate，强制从 DDR 取 HPDMA3 写入的最新字节（DCache 一致性） */
    AFC_DcacheInvalidateRange((uint32_t)g_sGpsComRxBuf, (uint32_t)g_sGpsComRxBuf + GpsCom_MAX_Rx_SIZE);

#ifdef AFC7_OBS_SCEN_GPS_UART
    g_gpsByteCnt += len;   /* 诊断：累计 DMA 收到的字节数 */

    /* 诊断：快照本次突发的前 128 字节，供 GDB/Live Watch 直读原始 NMEA（判字节是否刷新） */
    uint16_t _dbgLen = (len < 128U) ? (uint16_t)len : 128U;
    for (uint16_t _i = 0; _i < _dbgLen; _i++) { g_GpsDbgRaw[_i] = g_sGpsComRxBuf[_i]; }
    g_GpsDbgRawLen = _dbgLen;
#endif

    /* MP2 HPDMA3: HAL_UART_AbortReceive→HAL_DMA_Abort 会死等 SUSPF，改用手动 DMA 复位 */
    GpsUartAbortRxManual();

    if (g_bUsedOfGps) {
        // ★ 数据写入RingBuffer
        M33RingBuff_WriteBlock(&g_GpsRingBuf, g_sGpsComRxBuf, len);

#if GPS_PARSE_MODE == GPS_PARSE_MODE_ISR
        // ★ ISR中解析 (AFC-5/6验证架构)
        if (g_iGpsDev == GPS_DEV_NANO) {
            // NMEA: 逐字节解析 + 账务（与 UBX 共用 GpsProcessByte）
            for (uint32_t i = 0; i < len; i++) {
                GpsProcessByte(g_sGpsComRxBuf[i]);
            }
        } else {
            // UBX: 从RingBuffer逐字节消费解析
            GpsParseTask();
        }
#endif
        // 重启DMA接收
        HAL_UART_Receive_DMA(&GpsCom, g_sGpsComRxBuf, GpsCom_MAX_Rx_SIZE);
    }

    __HAL_UART_DISABLE_IT(&GpsCom, UART_IT_ERR);
    __HAL_UART_DISABLE_IT(&GpsCom, UART_IT_PE);
}

/**
 * @brief GPS串口DMA空闲中断处理函数
 *        处理DMA接收完成→RingBuffer写入→帧解析→DMA重启
 */
void ProGpsComRcvIRQ(void)
{
    uint32_t isrflags = READ_REG(GpsCom.Instance->ISR);
    uint32_t cr1its   = READ_REG(GpsCom.Instance->CR1);
    bool bClearOverFlag = true;

#ifdef AFC7_OBS_SCEN_GPS_UART
    g_gpsIsrCnt++;   /* 诊断：每次进入 USART6 中断计数 */
#endif

    /* 1. 未初始化保护（热复位遗留中断）：关中断源防风暴，不碰 DMA */
    if ((GpsCom.hdmarx == NULL) || (!g_bUsedOfGps)) {
        __HAL_UART_DISABLE_IT(&GpsCom, UART_IT_IDLE);
        __HAL_UART_DISABLE_IT(&GpsCom, UART_IT_ERR);
        __HAL_UART_DISABLE_IT(&GpsCom, UART_IT_PE);
        __HAL_UART_CLEAR_IDLEFLAG(&GpsCom);
        __HAL_UART_CLEAR_OREFLAG(&GpsCom);
        return;
    }

    /* 2. DMA 缓冲满恢复：HAL 的 UART_DMAReceiveCplt 在缓冲收满时把 RxState 复位成 READY。
       这是合法接收（整缓冲 = GpsCom_MAX_Rx_SIZE 字节），按完整缓冲解析后重启 DMA，绝不关 IDLEIE。 */
    if (GpsCom.RxState != HAL_UART_STATE_BUSY_RX) {
        __HAL_UART_CLEAR_IDLEFLAG(&GpsCom);
        __HAL_UART_CLEAR_OREFLAG(&GpsCom);
        GpsParseReceived(GpsCom_MAX_Rx_SIZE);
        return;
    }

    /* 3. 正常 IDLE 帧检测 + 解析 */
    if (((isrflags & USART_ISR_IDLE) != RESET) &&
        ((cr1its & USART_CR1_IDLEIE) != RESET) &&
        ((isrflags & USART_ISR_ORE) != USART_ISR_ORE)) {

        __HAL_UART_CLEAR_IDLEFLAG(&GpsCom);
        uint32_t _len_dmarev = GpsCom_MAX_Rx_SIZE - __HAL_DMA_GET_COUNTER(GpsCom.hdmarx);

        if (_len_dmarev) {
            GpsParseReceived(_len_dmarev);
            bClearOverFlag = false;
        }
    }

    /* 4. ORE 溢出恢复 */
    if (bClearOverFlag) {
        READ_REG(GpsCom.Instance->ISR);
        READ_REG(GpsCom.Instance->RDR);
        __HAL_UART_CLEAR_OREFLAG(&GpsCom);
        s_GpsStats.u32FrameDrops++;
    }
}

/* =========================================================================
 * GPS解析任务 (RingBuffer排空)
 * 在ISR解析模式下由ProGpsComRcvIRQ调用
 * 在延后解析模式下由FemtMesGPS_ReadAndPush调用
 * ========================================================================= */
static void GpsParseTask(void)
{
    char byte;
    while (M33RingBuff_ReadBlock(&g_GpsRingBuf, &byte, 1) == 1) {
        GpsProcessByte((uint8_t)byte);
    }

    // 超时检测
    GpsCheckTimeout();
}

/* =========================================================================
 * 第二部分: 地面站GPS配置接口
 * ========================================================================= */

static void GpsDefaultConfig(TGpsConfig* pCfg)
{
    memset(pCfg, 0, sizeof(TGpsConfig));
    pCfg->u8Provider        = (g_iGpsDev == GPS_DEV_M10) ? GPS_PROTO_UBX : GPS_PROTO_NMEA;
    pCfg->u8AutoConfig      = 1;
    pCfg->u8UpdateRateHz    = GPS_DEFAULT_UPDATE_RATE_HZ;
    pCfg->u8DynModel        = GPS_DEFAULT_DYN_MODEL;
    pCfg->u32BaudRate       = GPS_DEFAULT_BAUDRATE;
    pCfg->u8ConstellationMask = CONSTELLATION_DEFAULT;
    pCfg->u8UtcStandard     = 0;  // Auto
}

static bool GpsApplyConfigToModule(const TGpsConfig* pCfg)
{
    if (!s_pActiveDriver || !s_pActiveDriver->sendConfig) {
        return false;
    }
    return s_pActiveDriver->sendConfig(pCfg);
}

bool GpsGetConfig(TGpsConfig* pCfg)
{
    if (!pCfg) return false;
    memcpy(pCfg, &s_GpsConfig, sizeof(TGpsConfig));
    return true;
}

bool GpsSetConfig(const TGpsConfig* pCfg)
{
    if (!pCfg) return false;

    // 参数合法性校验
    if (pCfg->u8UpdateRateHz < 1 || pCfg->u8UpdateRateHz > 20) return false;
    if (pCfg->u8DynModel > GPS_DYN_AIRBORNE_4G) return false;

    // 保存配置
    memcpy(&s_GpsConfig, pCfg, sizeof(TGpsConfig));

    // 应用到GPS模块
    return GpsApplyConfigToModule(pCfg);
}

bool GpsSendConfigCommand(const char* szCmd)
{
    if (!szCmd || strlen(szCmd) == 0) return false;

    // 通过UART直接发送命令字符串到GPS模块
    uint16_t len = (uint16_t)strlen(szCmd);
    if (HAL_UART_Transmit(&GpsCom, (uint8_t*)szCmd, len, 100) != HAL_OK) {
        return false;
    }
    // 发送CR+LF (NMEA命令需要)
    uint8_t crlf[] = "\r\n";
    HAL_UART_Transmit(&GpsCom, crlf, 2, 100);
    return true;
}

bool GpsRestartModule(void)
{
    if (!s_pActiveDriver || !s_pActiveDriver->reset) {
        return false;   /* NMEA 无标准软件复位命令，或驱动未就绪 */
    }

    /* UBX: 发送 CFG-RST 受控软件复位；AFC-7 板无 GPS_nRST 引脚，仅软件复位一轨 */
    if (s_pActiveDriver->reset()) {
        HAL_Delay(1000);   /* 等待复位完成 */
        g_sGpsInf.eCommState = GPS_COMM_STATE_DETECTING;
        return true;
    }
    return false;
}

bool GpsGetStatusSummary(TGpsStatusSummary* pSummary)
{
    if (!pSummary) return false;

    memset(pSummary, 0, sizeof(TGpsStatusSummary));
    pSummary->u8FixStatus    = (uint8_t)g_sGpsInf.status;
    pSummary->u8NumSats      = g_sGpsInf.num_sats;
    pSummary->u8VisibleSats  = s_SatData.u8NumSats;
    pSummary->u8GpsCommState = (uint8_t)g_sGpsInf.eCommState;
    pSummary->u16Pdop        = (uint16_t)(g_sGpsInf.pdop * 100.0f);
    pSummary->u16Hdop        = (uint16_t)(g_sGpsInf.hdop * 100.0f);
    pSummary->u16Vdop        = (uint16_t)(g_sGpsInf.vdop * 100.0f);
    pSummary->u32HAcc        = g_sGpsInf.hAcc;
    pSummary->u32VAcc        = g_sGpsInf.vAcc;

    if (s_u32LastNavMessageMs > 0) {
        uint32_t nowMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);
        pSummary->u32LastFixMsAgo = nowMs - s_u32LastNavMessageMs;
    }
    pSummary->fDataRateHz   = (g_sGpsInf.u16NavIntervalMs > 0)
                              ? (1000.0f / (float)g_sGpsInf.u16NavIntervalMs)
                              : 0.0f;
    pSummary->u8Protocol    = (uint8_t)s_DetectedProtocol;

    return true;
}

uint8_t GpsGetCommunicationState(void)
{
    return (uint8_t)g_sGpsInf.eCommState;
}

/* =========================================================================
 * 第四部分: Home点管理
 * ========================================================================= */

bool GpsSetCurrentAsHome(void)
{
    if (g_sGpsInf.status < GPS_OK_FIX_3D) {
        return false;  // 无有效定位, 不能设Home
    }

    s_dHomeLat = g_sGpsInf.latitude;
    s_dHomeLon = g_sGpsInf.longitude;
    s_fHomeAlt = g_sGpsInf.alt;
    s_bHasHome = true;

    return true;
}

bool GpsSetHomePosition(double lat, double lon, float alt)
{
    if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
        return false;  // 坐标合法性校验
    }

    s_dHomeLat = lat;
    s_dHomeLon = lon;
    s_fHomeAlt = alt;
    s_bHasHome = true;

    return true;
}

void GpsClearHomePosition(void)
{
    s_bHasHome = false;
    s_dHomeLat = 0.0;
    s_dHomeLon = 0.0;
    s_fHomeAlt = 0.0f;
}

bool GpsHasHomePosition(void)
{
    return s_bHasHome;
}

bool GpsGetHomePosition(double* lat, double* lon, float* alt)
{
    if (!s_bHasHome) return false;
    if (lat) *lat = s_dHomeLat;
    if (lon) *lon = s_dHomeLon;
    if (alt) *alt = s_fHomeAlt;
    return true;
}

/* =========================================================================
 * 第五部分: 卫星信息按需订阅
 * ========================================================================= */

bool GpsEnableSatelliteReport(uint16_t intervalMs)
{
    if (intervalMs < 500 || intervalMs > 10000) return false;

    s_u16SatReportIntervalMs = intervalMs;
    s_u32LastSatReportMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);
    s_bSatReportEnabled = true;

    /* 使能前清帧：sGpsSat 复用分区3 旧内存，残留奇数 FrameSeq 会使 seqlock 永久失败 */
    SHMFrameClear((volatile void *)&gp_AFC7ShmMap->sensPart.sGpsSat.data,
                  sizeof(TGpsSatDataShm));

    // 通知协议驱动使能卫星信息输出
    if (s_pActiveDriver && s_pActiveDriver->enableSatelliteOutput) {
        s_pActiveDriver->enableSatelliteOutput(true);
    }

    return true;
}

bool GpsDisableSatelliteReport(void)
{
    s_bSatReportEnabled = false;

    // 通知协议驱动禁用卫星信息输出 (节省GPS串口带宽)
    if (s_pActiveDriver && s_pActiveDriver->enableSatelliteOutput) {
        s_pActiveDriver->enableSatelliteOutput(false);
    }

    return true;
}

bool GpsGetSatelliteInfo(TGpsSatData* pSatData)
{
    if (!pSatData) return false;
    memcpy(pSatData, &s_SatData, sizeof(TGpsSatData));
    return true;
}

bool GpsIsSatelliteReportActive(void)
{
    return s_bSatReportEnabled;
}

/* =========================================================================
 * 卫星星空图上行服务：按需使能时以 s_u16SatReportIntervalMs 周期推送逐星数据
 *   到 SHM 分区3 sGpsSat (对齐 MAVLink GPS_STATUS 20 颗上限，TGpsSatDataShm)。
 *   默认关闭 (飞行零开销)；由 A35 经分区9 IPC 指令使能/禁用。
 *   s_SatData (M33 内部 32 颗) → 截前 AFC7_GPS_SAT_MAX 颗 → 无锁写 SHM。
 * ========================================================================= */
void GpsSatelliteReportService(void)
{
    if (!s_bSatReportEnabled) return;

    uint32_t nowMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);
    if ((nowMs - s_u32LastSatReportMs) < s_u16SatReportIntervalMs) return;
    s_u32LastSatReportMs = nowMs;

    TGpsSatDataShm shm;
    memset(&shm, 0, sizeof(shm));
    shm.u64TimeSampleUs = (uint64_t)g_sRealTimeCount.fcsM33Time_us;

    uint8_t n = s_SatData.u8NumSats;
    if (n > AFC7_GPS_SAT_MAX) n = AFC7_GPS_SAT_MAX;
    shm.u8NumSats = n;

    for (uint8_t i = 0; i < n; i++) {
        shm.aSats[i].u8GnssId = s_SatData.aSats[i].u8GnssId;
        shm.aSats[i].u8SvId   = s_SatData.aSats[i].u8SvId;
        shm.aSats[i].u8Cno    = s_SatData.aSats[i].u8Cno;
        shm.aSats[i].i8Elev   = s_SatData.aSats[i].i8Elev;
        shm.aSats[i].i16Azim  = s_SatData.aSats[i].i16Azim;
        /* u-blox NAV-SAT flags bit3 = 用于导航解算 → MAVLink satellite_used */
        shm.aSats[i].u8Used   = (s_SatData.aSats[i].u8Flags & 0x08U) ? 1U : 0U;
    }

    SHMWriteData((volatile void *)&gp_AFC7ShmMap->sensPart.sGpsSat.data,
                 &shm, sizeof(shm), shm.u64TimeSampleUs);
}

/* =========================================================================
 * 第六部分: 导航工具函数 (借鉴Betaflight GPS_calc_longitude_scaling等)
 * ========================================================================= */

// 地球半径 (m)
#define EARTH_RADIUS_M  6371000.0
#define RAD_TO_DEG_F    (180.0 / M_PI)
#define DEG_TO_RAD_F    (M_PI / 180.0)

float GpsGetDistanceToHome(void)
{
    if (!s_bHasHome || g_sGpsInf.status < GPS_OK_FIX_3D) {
        return -1.0f;
    }
    return GpsCalculateDistance(s_dHomeLat, s_dHomeLon,
                                 g_sGpsInf.latitude, g_sGpsInf.longitude);
}

float GpsGetBearingToHome(void)
{
    if (!s_bHasHome || g_sGpsInf.status < GPS_OK_FIX_3D) {
        return -1.0f;
    }
    return GpsCalculateBearing(s_dHomeLat, s_dHomeLon,
                                g_sGpsInf.latitude, g_sGpsInf.longitude);
}

float GpsCalculateDistance(double lat1, double lon1, double lat2, double lon2)
{
    double dLat = (lat2 - lat1) * DEG_TO_RAD_F;
    double dLon = (lon2 - lon1) * DEG_TO_RAD_F;
    double rLat1 = lat1 * DEG_TO_RAD_F;
    double rLat2 = lat2 * DEG_TO_RAD_F;

    // Haversine公式
    double a = sin(dLat * 0.5) * sin(dLat * 0.5) +
               cos(rLat1) * cos(rLat2) *
               sin(dLon * 0.5) * sin(dLon * 0.5);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));

    return (float)(EARTH_RADIUS_M * c);
}

float GpsCalculateBearing(double lat1, double lon1, double lat2, double lon2)
{
    double rLat1 = lat1 * DEG_TO_RAD_F;
    double rLat2 = lat2 * DEG_TO_RAD_F;
    double dLon = (lon2 - lon1) * DEG_TO_RAD_F;

    double y = sin(dLon) * cos(rLat2);
    double x = cos(rLat1) * sin(rLat2) -
               sin(rLat1) * cos(rLat2) * cos(dLon);

    float bearing = (float)(atan2(y, x) * RAD_TO_DEG_F);
    if (bearing < 0.0f) bearing += 360.0f;

    return bearing;
}

void GpsLlhToNed(double lat, double lon, float alt,
                 float* north, float* east, float* down)
{
    if (!s_bHasHome) {
        if (north) *north = 0.0f;
        if (east)  *east  = 0.0f;
        if (down)  *down  = 0.0f;
        return;
    }

    double dLat = (lat - s_dHomeLat) * DEG_TO_RAD_F;
    double dLon = (lon - s_dHomeLon) * DEG_TO_RAD_F;
    double cosLat = cos(s_dHomeLat * DEG_TO_RAD_F);

    if (north) *north = (float)(dLat * EARTH_RADIUS_M);
    if (east)  *east  = (float)(dLon * EARTH_RADIUS_M * cosLat);
    if (down)  *down  = -(alt - s_fHomeAlt);  // NED: D轴向下为正, 故高度差取负
}

float GpsGetLongitudeScale(void)
{
    return (float)cos(g_sGpsInf.latitude * DEG_TO_RAD_F);
}

bool GpsIsDataFresh(uint32_t maxAgeMs)
{
    if (s_u32LastNavMessageMs == 0) return false;
    uint32_t nowMs = (uint32_t)(g_sRealTimeCount.fcsM33Time_us / 1000ULL);
    return ((nowMs - s_u32LastNavMessageMs) <= maxAgeMs);
}

/* =========================================================================
 * 第七部分: 统计与诊断
 * ========================================================================= */

bool GpsGetStatistics(TGpsStatistics* pStats)
{
    if (!pStats) return false;
    memcpy(pStats, &s_GpsStats, sizeof(TGpsStatistics));
    return true;
}

void GpsResetStatistics(void)
{
    memset(&s_GpsStats, 0, sizeof(TGpsStatistics));
}

void GpsOnChecksumError(void)
{
    s_GpsStats.u32ChecksumErrors++;
}

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/