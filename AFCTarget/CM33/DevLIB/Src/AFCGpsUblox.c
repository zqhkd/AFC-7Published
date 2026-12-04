/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCGpsUblox.c
 * 描    述 ：AFC-7 GPS — UBX协议解析引擎
 *            移植自AFC-6 AFCGpsCom.c + 借鉴Betaflight gpsNewFrameUBLOX()
 *            增强: payload上界校验 + CLSMSG多消息分发 + CFG-VALSET配置构造
 * 版    本 ：V7.01.260806
 * 官    网 ：www.acecreator.com
 * 淘    宝 ：acecreator.taobao.com
 * 公 众 号 ：飞行控制与仿真
*****************************************************************************/
#include "AFCGpsCom.h"
#include "AFCGlobalVar.h"
#include <string.h>
#include <math.h>
#include "usart.h"

/* =========================================================================
 * UBX帧解析状态机 (9态, 借鉴Betaflight)
 * ========================================================================= */
typedef enum {
    UBX_PARSE_SYNC1        = 0,
    UBX_PARSE_SYNC2        = 1,
    UBX_PARSE_CLASS        = 2,
    UBX_PARSE_ID           = 3,
    UBX_PARSE_LENGTH_LSB   = 4,
    UBX_PARSE_LENGTH_MSB   = 5,
    UBX_PARSE_PAYLOAD      = 6,
    UBX_PARSE_CHK_A        = 7,
    UBX_PARSE_CHK_B        = 8,
} UbxParseState;

/* =========================================================================
 * UBX消息结构体 (packed, 与协议规范一致)
 * ========================================================================= */
#pragma pack(push, 1)

typedef struct {
    uint32_t iTOW;          // GPS msToW
    int32_t  lon;           // 经度 (1e-7 deg)
    int32_t  lat;           // 纬度 (1e-7 deg)
    int32_t  height;        // 椭球高 (mm)
    int32_t  hMSL;          // 海平面高 (mm)
    uint32_t hAcc;          // 水平精度 (mm)
    uint32_t vAcc;          // 垂直精度 (mm)
} UbxNavPosllh;

typedef struct {
    uint32_t iTOW;
    uint16_t gDOP;          // Geometric DOP (*100)
    uint16_t pDOP;          // Position DOP (*100)
    uint16_t tDOP;          // Time DOP (*100)
    uint16_t vDOP;          // Vertical DOP (*100)
    uint16_t hDOP;          // Horizontal DOP (*100)
    uint16_t nDOP;
    uint16_t eDOP;
} UbxNavDop;

typedef struct {
    uint32_t iTOW;
    uint16_t year;
    uint8_t  month, day, hour, min, sec;
    uint8_t  valid;         // Date/Time validity flags
    uint32_t tAcc;          // Time accuracy (ns)
    int32_t  nano;          // Fraction of second (ns)
    uint8_t  fixType;       // 0=NoFix, 2=2D, 3=3D
    uint8_t  flags;         // fixStatus flags
    uint8_t  flags2;
    uint8_t  numSV;         // Number of satellites used
    int32_t  lon;           // 经度 (1e-7 deg)
    int32_t  lat;           // 纬度 (1e-7 deg)
    int32_t  height;        // 椭球高 (mm)
    int32_t  hMSL;          // 海平面高 (mm)
    uint32_t hAcc;          // 水平精度 (mm)
    uint32_t vAcc;          // 垂直精度 (mm)
    int32_t  velN;          // NED北向速度 (mm/s)
    int32_t  velE;          // NED东向速度 (mm/s)
    int32_t  velD;          // NED地向速度 (mm/s)
    int32_t  gSpeed;        // 地面速度2D (mm/s)
    int32_t  headMot;       // 运动方向角 (1e-5 deg)
    uint32_t sAcc;          // 速度精度 (mm/s)
    uint32_t headAcc;       // 航向精度 (1e-5 deg)
    uint16_t pDOP;          // Position DOP (*100)
    uint8_t  flags3;
    uint8_t  reserved0[5];
    int32_t  headVeh;       // 载具方向角 (1e-5 deg)
    int16_t  magDec;        // 磁偏角 (1e-2 deg)
    uint16_t magAcc;        // 磁偏角精度 (1e-2 deg)
} UbxNavPvt;

typedef struct {
    uint32_t iTOW;
    int32_t  velN;          // mm/s
    int32_t  velE;          // mm/s
    int32_t  velD;          // mm/s
    uint32_t speed3D;       // cm/s
    uint32_t speed2D;       // cm/s
    int32_t  heading2D;     // 1e-5 deg
    uint32_t sAcc;          // mm/s
    uint32_t headingAcc;    // 1e-5 deg
} UbxNavVelned;

typedef struct {
    uint8_t  gnssId;
    uint8_t  svId;
    uint8_t  cno;           // dBHz
    int8_t   elev;          // deg
    int16_t  azim;          // deg
    int16_t  prRes;         // 0.1m
    uint32_t flags;         // quality + health + usage
} UbxNavSatSv;

typedef struct {
    uint32_t iTOW;
    uint8_t  version;
    uint8_t  numSvs;
    uint8_t  reserved[2];
    UbxNavSatSv svs[GPS_MAX_SATELLITES];  // 按实际numSvs读取
} UbxNavSat;

typedef struct {
    uint32_t iTOW;
    uint8_t  numCh;
    uint8_t  globalFlags;
    uint16_t reserved;
} UbxNavSvinfoHdr;

typedef struct {
    char     swVersion[30];
    char     hwVersion[10];
    char     extension[30];  // 仅取前30字节, 完整extension可达300
} UbxMonVer;

typedef struct {
    uint8_t  clsId;
    uint8_t  msgId;
} UbxAck;

#pragma pack(pop)

/* =========================================================================
 * UBX解析器静态状态变量
 * ========================================================================= */
static UbxParseState s_UbxState = UBX_PARSE_SYNC1;
static uint8_t  s_UbxClass;
static uint8_t  s_UbxId;
static uint16_t s_UbxPayloadLen;
static uint16_t s_UbxPayloadCnt;
static uint8_t  s_UbxCkA, s_UbxCkB;

// Payload缓冲区 (最大支持UBX_MAX_PAYLOAD_SANITY字节)
static uint8_t  s_UbxPayload[UBX_MAX_PAYLOAD_SANITY];

// 数据就绪标志
static bool s_bNewPosition = false;
static bool s_bNewSpeed    = false;

// 卫星信息缓存
static uint8_t    s_UbxNavSatNumSvs = 0;

/* =========================================================================
 * 内部函数声明
 * ========================================================================= */
static void UbxParseNavPvt(const UbxNavPvt* pPvt);
static void UbxParseNavDop(const UbxNavDop* pDop);
static void UbxParseNavSat(const uint8_t* pData, uint16_t len);
static void UbxParseMonVer(const UbxMonVer* pMonVer);
static void UbxHandleAck(const UbxAck* pAck);
static bool UbxDispatchMessage(void);
static void UbxSendMessage(uint8_t msgClass, uint8_t msgId,
                           const uint8_t* pPayload, uint16_t payloadLen);

/* =========================================================================
 * 协议检测
 * ========================================================================= */
static bool UbxDetect(uint8_t firstByte)
{
    return (firstByte == UBX_PREAMBLE1);
}

/* =========================================================================
 * 协议初始化
 * ========================================================================= */
static void UbxInit(void)
{
    s_UbxState = UBX_PARSE_SYNC1;
    s_UbxPayloadCnt = 0;
    s_UbxPayloadLen = 0;
    s_bNewPosition = false;
    s_bNewSpeed    = false;
}

/* =========================================================================
 * 逐字节UBX帧解析 (AFC-6成熟架构 + Betaflight增强)
 * ========================================================================= */
static bool UbxParseFrame(uint8_t data)
{
    bool bNewNavData = false;

    switch (s_UbxState) {

    case UBX_PARSE_SYNC1:
        if (data == UBX_PREAMBLE1) {
            s_UbxState = UBX_PARSE_SYNC2;
        }
        break;

    case UBX_PARSE_SYNC2:
        if (data == UBX_PREAMBLE2) {
            s_UbxState = UBX_PARSE_CLASS;
        } else if (data == UBX_PREAMBLE1) {
            // 可能是两个连续的PREAMBLE1 (智能恢复)
            s_UbxState = UBX_PARSE_SYNC2;
        } else {
            s_UbxState = UBX_PARSE_SYNC1;
        }
        break;

    case UBX_PARSE_CLASS:
        s_UbxCkA = data;
        s_UbxCkB = data;
        s_UbxClass = data;
        s_UbxState = UBX_PARSE_ID;
        break;

    case UBX_PARSE_ID:
        s_UbxCkB += (s_UbxCkA += data);
        s_UbxId = data;
        s_UbxState = UBX_PARSE_LENGTH_LSB;
        break;

    case UBX_PARSE_LENGTH_LSB:
        s_UbxCkB += (s_UbxCkA += data);
        s_UbxPayloadLen = data;
        s_UbxState = UBX_PARSE_LENGTH_MSB;
        break;

    case UBX_PARSE_LENGTH_MSB:
        s_UbxCkB += (s_UbxCkA += data);
        s_UbxPayloadLen |= ((uint16_t)data << 8);

        // ★ 增强: payload上界校验 (AFC-6仅检查>120)
        if (s_UbxPayloadLen > UBX_MAX_PAYLOAD_SANITY) {
            s_UbxState = (data == UBX_PREAMBLE1) ? UBX_PARSE_SYNC2 : UBX_PARSE_SYNC1;
            break;
        }
        if (s_UbxPayloadLen == 0) {
            s_UbxState = UBX_PARSE_CHK_A;  // 无payload消息
        } else {
            s_UbxPayloadCnt = 0;
            s_UbxState = UBX_PARSE_PAYLOAD;
        }
        break;

    case UBX_PARSE_PAYLOAD:
        s_UbxCkB += (s_UbxCkA += data);
        if (s_UbxPayloadCnt < UBX_MAX_PAYLOAD_SANITY) {
            s_UbxPayload[s_UbxPayloadCnt] = data;
        }
        if (++s_UbxPayloadCnt >= s_UbxPayloadLen) {
            s_UbxState = UBX_PARSE_CHK_A;
        }
        break;

    case UBX_PARSE_CHK_A:
        if (s_UbxCkA == data) {
            s_UbxState = UBX_PARSE_CHK_B;
        } else {
            // ★ 智能恢复: 失败字节可能是新帧头
            s_UbxState = (data == UBX_PREAMBLE1) ? UBX_PARSE_SYNC2 : UBX_PARSE_SYNC1;
        }
        break;

    case UBX_PARSE_CHK_B:
        if (s_UbxCkB == data) {
            // ★ 校验通过 → 消息分发
            bNewNavData = UbxDispatchMessage();
        }
        // 无论成功失败，准备下一帧
        s_UbxState = UBX_PARSE_SYNC1;
        break;

    default:
        s_UbxState = UBX_PARSE_SYNC1;
        break;
    }

    return bNewNavData;
}

/* =========================================================================
 * CLSMSG消息分发 (借鉴Betaflight)
 * ========================================================================= */
static bool UbxDispatchMessage(void)
{
    bool bHasNewData = false;
    uint16_t clsMsg = UBX_CLSMSG(s_UbxClass, s_UbxId);

    switch (clsMsg) {

    case UBX_CLSMSG(UBX_CLASS_NAV, UBX_ID_NAV_PVT):
        // ★ 核心导航解算消息 (AFC-6唯一处理的消息, Betaflight首选)
        if (s_UbxPayloadLen >= UBX_NAV_PVT_PAYLOAD_LEN) {
            UbxParseNavPvt((const UbxNavPvt*)s_UbxPayload);
            s_bNewPosition = true;
            s_bNewSpeed    = true;
        }
        break;

    case UBX_CLSMSG(UBX_CLASS_NAV, UBX_ID_NAV_POSLLH):
        // 位置消息 (旧版模块兼容)
        if (s_UbxPayloadLen >= sizeof(UbxNavPosllh)) {
            const UbxNavPosllh* pPos = (const UbxNavPosllh*)s_UbxPayload;
            g_sGpsInf.longitude = (double)pPos->lon * 1e-7;
            g_sGpsInf.latitude  = (double)pPos->lat * 1e-7;
            g_sGpsInf.alt       = (float)pPos->hMSL * 0.001f;
            g_sGpsInf.hAcc      = pPos->hAcc;
            g_sGpsInf.vAcc      = pPos->vAcc;
            s_bNewPosition = true;
        }
        break;

    case UBX_CLSMSG(UBX_CLASS_NAV, UBX_ID_NAV_DOP):
        // DOP精度因子
        if (s_UbxPayloadLen >= sizeof(UbxNavDop)) {
            UbxParseNavDop((const UbxNavDop*)s_UbxPayload);
        }
        break;

    case UBX_CLSMSG(UBX_CLASS_NAV, UBX_ID_NAV_VELNED):
        // 速度消息
        if (s_UbxPayloadLen >= sizeof(UbxNavVelned)) {
            const UbxNavVelned* pVel = (const UbxNavVelned*)s_UbxPayload;
            g_sGpsInf.vx            = (float)pVel->velN * 0.001f;
            g_sGpsInf.vy            = (float)pVel->velE * 0.001f;
            g_sGpsInf.vz            = (float)pVel->velD * 0.001f;
            g_sGpsInf.ground_speed  = (float)pVel->speed2D * 0.01f;
            g_sGpsInf.ground_course_cd = (float)(pVel->heading2D / 100000.0);
            g_sGpsInf.sAcc          = pVel->sAcc;
            s_bNewSpeed = true;
        }
        break;

    case UBX_CLSMSG(UBX_CLASS_NAV, UBX_ID_NAV_SAT):
        // 卫星信息 (M8/M10, 32颗)
        UbxParseNavSat(s_UbxPayload, s_UbxPayloadLen);
        break;

    case UBX_CLSMSG(UBX_CLASS_NAV, UBX_ID_NAV_SVINFO):
        // 卫星信息 (M7及以下, 16通道) — 暂不实现, 预留
        break;

    case UBX_CLSMSG(UBX_CLASS_MON, UBX_ID_MON_VER):
        // 硬件版本
        if (s_UbxPayloadLen >= sizeof(UbxMonVer)) {
            UbxParseMonVer((const UbxMonVer*)s_UbxPayload);
        }
        break;

    case UBX_CLSMSG(UBX_CLASS_ACK, UBX_ID_ACK_ACK):
        // ACK确认
        if (s_UbxPayloadLen >= sizeof(UbxAck)) {
            UbxHandleAck((const UbxAck*)s_UbxPayload);
        }
        break;

    case UBX_CLSMSG(UBX_CLASS_ACK, UBX_ID_ACK_NAK):
        // NAK
        break;

    default:
        // 未处理的消息类型, 静默忽略
        break;
    }

    // ★ 借鉴Betaflight: 位置+速度同时刷新才返回true
    if (s_bNewPosition && s_bNewSpeed) {
        s_bNewPosition = false;
        s_bNewSpeed    = false;
        bHasNewData    = true;
    }

    return bHasNewData;
}

/* =========================================================================
 * UBX NAV-PVT解析 (移植自AFC-6 unPackUBloxInf + 扩展)
 * ========================================================================= */
static void UbxParseNavPvt(const UbxNavPvt* pPvt)
{
    if (!pPvt) return;

    // ===== AFC-6 兼容字段 =====
    // UTC时间 (北京时间 = UTC + 8小时)
    g_sGpsInf.gps_time = (uint32_t)(pPvt->hour * 3600 + pPvt->min * 60 + pPvt->sec);

    // 定位类型 (移植自AFC-6实测修正)
    if (pPvt->fixType == UBX_FIX_NONE) {
        g_sGpsInf.status = NO_FIX;
    } else if (pPvt->fixType == UBX_FIX_2D) {
        g_sGpsInf.status = GPS_OK_FIX_2D;
    } else if (pPvt->fixType >= UBX_FIX_3D) {
        g_sGpsInf.status = GPS_OK_FIX_3D;

        // RTK 载波相位解算状态：NAV-PVT flags2 位域 bit6~7 = carrSoln
        //   0=无载波相位, 1=浮点解(分米级), 2=固定解(厘米级)
        //   修正 AFC-6 整字节比较(==0x83/0x43)的脆弱性：diffSoln/carrValid 下位 bit 变化即失配
        uint8_t carrSoln = (pPvt->flags2 >> 6) & 0x03U;
        if (carrSoln == 2U) {
            g_sGpsInf.status = GPS_OK_FIX_3D_RTK;   // RTK固定解 厘米级
        } else if (carrSoln == 1U) {
            g_sGpsInf.status = GPS_OK_FIX_3D_DGPS;   // RTK浮点解 分米级
        }
    }

    // 卫星数量
    g_sGpsInf.num_sats = pPvt->numSV;

    // 经纬度 (1e-7 deg → double)
    g_sGpsInf.longitude = (double)pPvt->lon * 1e-7;
    g_sGpsInf.latitude  = (double)pPvt->lat * 1e-7;

    // 高度 (mm → m)
    g_sGpsInf.alt        = (float)pPvt->hMSL * 0.001f;
    g_sGpsInf.fGeoidSep  = (float)(pPvt->height - pPvt->hMSL) * 0.001f;

    // NED速度 (mm/s → m/s)
    g_sGpsInf.vx = (float)pPvt->velN * 0.001f;
    g_sGpsInf.vy = (float)pPvt->velE * 0.001f;
    g_sGpsInf.vz = (float)pPvt->velD * 0.001f;

    // 地面速度与航迹角
    g_sGpsInf.ground_speed     = (float)pPvt->gSpeed * 0.001f;
    g_sGpsInf.ground_course_cd = (float)(pPvt->headMot / 100000.0);
    g_sGpsInf.fHeadMot         = g_sGpsInf.ground_course_cd;

    // DOP (从NAV-PVT直接获取, 不依赖NAV-DOP消息)
    g_sGpsInf.hdop = (float)pPvt->pDOP * 0.01f;  // 注: NAV-PVT提供pDOP, hDOP需从NAV-DOP获取
    g_sGpsInf.pdop = g_sGpsInf.hdop;  // 近似
    g_sGpsInf.vdop = 0.0f;            // NAV-PVT不提供vDOP

    // ===== AFC-7 新增字段 =====
    g_sGpsInf.hAcc = pPvt->hAcc;
    g_sGpsInf.vAcc = pPvt->vAcc;
    g_sGpsInf.sAcc = pPvt->sAcc;

    // GPS时间 (完整)
    g_sGpsInf.u32GpsTowMs = pPvt->iTOW;  // 周内毫秒
    g_sGpsInf.time_week_ms = pPvt->iTOW;

    // GPS周数 (NAV-PVT不提供, 从RMC或辅助信息获取)
    // 注: 可通过UBX-NAV-SOL获取, NAV-PVT的year/month/day可换算

    // 导航间隔
    // 由FemtMesGPS_ReadAndPush中通过帧间时差计算

    g_sGpsInf.have_vertical_velocity = 1;
    /* 注：PPS 秒脉冲不在此伪造 —— 由 EXTI2_14 硬件中断锁存 g_bGPSPpsCaptured/g_iGPSPpsStampTimeUs，
     *     经 EvaluateGpsTimeValidity 统一对齐，见 AFCSensSampRingBuff.c */
}

/* =========================================================================
 * UBX NAV-DOP解析
 * ========================================================================= */
static void UbxParseNavDop(const UbxNavDop* pDop)
{
    if (!pDop) return;
    g_sGpsInf.pdop = (float)pDop->pDOP * 0.01f;
    g_sGpsInf.hdop = (float)pDop->hDOP * 0.01f;
    g_sGpsInf.vdop = (float)pDop->vDOP * 0.01f;
}

/* =========================================================================
 * UBX NAV-SAT解析 (卫星信息)
 * ========================================================================= */
static void UbxParseNavSat(const uint8_t* pData, uint16_t len)
{
    if (!pData || len < 8) return;

    UbxNavSat* pSat = (UbxNavSat*)pData;
    uint8_t numSvs = pSat->numSvs;
    if (numSvs > GPS_MAX_SATELLITES) numSvs = GPS_MAX_SATELLITES;

    // 计算实际有效长度: 头部8字节 + numSvs * 12字节
    uint16_t expectedLen = 8 + (uint16_t)numSvs * 12;
    if (len < expectedLen) {
        // 实际数据不足, 按可用数据取
        numSvs = (uint8_t)((len - 8) / 12);
    }

    s_UbxNavSatNumSvs = numSvs;

    // 填充卫星信息
    TGpsSatData satData;
    memset(&satData, 0, sizeof(TGpsSatData));
    satData.u8NumSats = numSvs;

    for (uint8_t i = 0; i < numSvs; i++) {
        satData.aSats[i].u8GnssId = pSat->svs[i].gnssId;
        satData.aSats[i].u8SvId   = pSat->svs[i].svId;
        satData.aSats[i].u8Cno    = pSat->svs[i].cno;
        satData.aSats[i].i8Elev   = pSat->svs[i].elev;
        satData.aSats[i].i16Azim  = pSat->svs[i].azim;
        satData.aSats[i].u8Flags  = (uint8_t)(pSat->svs[i].flags & 0xFF);
    }

    // 通过AFCGpsCom的写入接口更新卫星信息
    // (由GpsGetSatelliteInfo查询时返回)
    extern TGpsSatData s_SatData;
    memcpy(&s_SatData, &satData, sizeof(TGpsSatData));
}

/* =========================================================================
 * UBX MON-VER解析 (硬件版本 → M10/M9/M8检测)
 * ========================================================================= */
static void UbxParseMonVer(const UbxMonVer* pMonVer)
{
    if (!pMonVer) return;

    // 解析硬件版本号 (如 "000A0000" = M10, "00190000" = M9, "00080000" = M8)
    // 参考Betaflight ubloxParseVersion()
    uint32_t hwVer = 0;
    for (int i = 0; i < 8 && pMonVer->hwVersion[i]; i++) {
        char c = pMonVer->hwVersion[i];
        hwVer <<= 4;
        if (c >= '0' && c <= '9')      hwVer += (c - '0');
        else if (c >= 'a' && c <= 'f') hwVer += (c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') hwVer += (c - 'A' + 10);
    }

    // 版本鉴别 (参考Betaflight ubloxVersionMap)
    if      (hwVer >= 0x000A0000) { /* M10 */ }
    else if (hwVer >= 0x00190000) { /* M9  */ }
    else if (hwVer >= 0x00080000) { /* M8  */ }
    else if (hwVer >= 0x00070000) { /* M7  */ }
    // else: M6/M5 or unknown
}

/* =========================================================================
 * UBX ACK处理
 * ========================================================================= */
static void UbxHandleAck(const UbxAck* pAck)
{
    if (!pAck) return;
    // ACK ID映射到具体的配置命令, 确认配置是否成功
    (void)pAck;  // 当前版本简化处理
}

/* =========================================================================
 * UBX消息发送 (借鉴Betaflight ubloxSendMessage)
 * ========================================================================= */
static void UbxSendMessage(uint8_t msgClass, uint8_t msgId,
                           const uint8_t* pPayload, uint16_t payloadLen)
{
    /* 整帧一次性构造到单缓冲，一次 HAL_UART_Transmit 发出。
     * 替代原逐字节多次调用（~270 次/次配置 → 15 次/次配置），
     * 消除最高优先级任务里的长忙等（~23ms → ~2ms）。 */
    uint8_t frame[8 + 64];   /* 6 帧头 + payload(≤64) + 2 校验，CFG 命令足够 */
    uint16_t pos = 0;
    uint8_t  ckA = 0, ckB = 0;

    frame[pos++] = UBX_PREAMBLE1;
    frame[pos++] = UBX_PREAMBLE2;

    frame[pos] = msgClass; ckA += frame[pos]; ckB += ckA; pos++;
    frame[pos] = msgId;    ckA += frame[pos]; ckB += ckA; pos++;

    frame[pos] = (uint8_t)(payloadLen & 0xFF);        ckA += frame[pos]; ckB += ckA; pos++;
    frame[pos] = (uint8_t)((payloadLen >> 8) & 0xFF); ckA += frame[pos]; ckB += ckA; pos++;

    if (pPayload && payloadLen > 0) {
        for (uint16_t i = 0; i < payloadLen; i++) {
            frame[pos] = pPayload[i];
            ckA += frame[pos]; ckB += ckA;
            pos++;
        }
    }

    frame[pos++] = ckA;
    frame[pos++] = ckB;

    HAL_UART_Transmit(&GpsCom, frame, pos, 100);
}

/* =========================================================================
 * UBX CFG-VALSET 配置发送 (M9/M10模块)
 * ========================================================================= */
static bool UbxSendCfgValset(uint32_t key, const uint8_t* pValue, uint8_t valueLen)
{
    if (!pValue || valueLen == 0 || valueLen > 8) return false;

    // CFG-VALSET payload: version(1) + layer(1) + reserved(2) + key(4) + value(≤8) = ≤16B
    uint8_t payload[16];
    uint16_t pos = 0;

    payload[pos++] = 0x00;   // version=0 (no transaction)
    payload[pos++] = UBX_VAL_LAYER_RAM;  // layer=RAM (不持久化)

    // reserved
    payload[pos++] = 0x00;
    payload[pos++] = 0x00;

    // Key (Little Endian)
    payload[pos++] = (uint8_t)(key & 0xFF);
    payload[pos++] = (uint8_t)((key >> 8) & 0xFF);
    payload[pos++] = (uint8_t)((key >> 16) & 0xFF);
    payload[pos++] = (uint8_t)((key >> 24) & 0xFF);

    // Value
    for (uint8_t i = 0; i < valueLen; i++) {
        payload[pos++] = pValue[i];
    }

    UbxSendMessage(UBX_CLASS_CFG, UBX_ID_CFG_VALSET, payload, pos);
    return true;
}

/* =========================================================================
 * GPS配置应用到模块 (UBX CFG序列)
 * ========================================================================= */
static bool UbxSendConfig(const TGpsConfig* pCfg)
{
    if (!pCfg) return false;

    uint8_t valBuf[8];

    // 1. 设置测量频率 (CFG-RATE-MEAS)
    uint16_t measRateMs = 1000 / pCfg->u8UpdateRateHz;
    valBuf[0] = (uint8_t)(measRateMs & 0xFF);
    valBuf[1] = (uint8_t)((measRateMs >> 8) & 0xFF);
    UbxSendCfgValset(UBX_KEY_CFG_RATE_MEAS, valBuf, 2);

    // 2. 设置导航输出频率 (CFG-RATE-NAV)
    valBuf[0] = 1; valBuf[1] = 0;  // 1 navigation solution per measurement
    UbxSendCfgValset(UBX_KEY_CFG_RATE_NAV, valBuf, 2);

    // 3. 设置动态模型 (CFG-NAVSPG-DYNMODEL)
    valBuf[0] = pCfg->u8DynModel;
    UbxSendCfgValset(UBX_KEY_CFG_NAVSPG_DYNMODEL, valBuf, 1);

    // 4. 使能NAV-PVT消息输出 (CFG-MSGOUT-UBX-NAV-PVT-UART1)
    valBuf[0] = 1;  // 1=每次导航解算输出
    UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_UBX_NAV_PVT_UART1, valBuf, 1);

    // 5. 禁用NMEA输出 (节省带宽)
    valBuf[0] = 0;
    UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_NMEA_ID_GGA_UART1, valBuf, 1);
    UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_NMEA_ID_RMC_UART1, valBuf, 1);
    UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_NMEA_ID_VTG_UART1, valBuf, 1);
    UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_NMEA_ID_GSV_UART1, valBuf, 1);
    UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_NMEA_ID_GSA_UART1, valBuf, 1);
    UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_NMEA_ID_GLL_UART1, valBuf, 1);

    // 6. 星座使能 —— 暂禁用：M10 星座使能应走按频段的 CFG-SIGNAL-xxx-Lx-ENA 系列 key
    //    （如 GPS-L1CA-ENA=0x10310001），而不是这里的"总开关"key（GPS_ENA=0x1031001F 等），
    //    用错会导致星座配置被搞乱、GPS 搜不到星(NO_FIX)。出厂默认星座配置即可用。
    // valBuf[0] = (pCfg->u8ConstellationMask & CONSTELLATION_GPS)     ? 1 : 0;
    // UbxSendCfgValset(UBX_KEY_CFG_SIGNAL_GPS_ENA,  valBuf, 1);
    // valBuf[0] = (pCfg->u8ConstellationMask & CONSTELLATION_SBAS)    ? 1 : 0;
    // UbxSendCfgValset(UBX_KEY_CFG_SIGNAL_SBAS_ENA, valBuf, 1);
    // valBuf[0] = (pCfg->u8ConstellationMask & CONSTELLATION_GALILEO) ? 1 : 0;
    // UbxSendCfgValset(UBX_KEY_CFG_SIGNAL_GAL_ENA,  valBuf, 1);
    // valBuf[0] = (pCfg->u8ConstellationMask & CONSTELLATION_BEIDOU)  ? 1 : 0;
    // UbxSendCfgValset(UBX_KEY_CFG_SIGNAL_BDS_ENA,  valBuf, 1);
    // valBuf[0] = (pCfg->u8ConstellationMask & CONSTELLATION_GLONASS) ? 1 : 0;
    // UbxSendCfgValset(UBX_KEY_CFG_SIGNAL_GLO_ENA,  valBuf, 1);

    return true;
}

/* =========================================================================
 * 卫星输出控制
 * ========================================================================= */
static bool UbxEnableSatelliteOutput(bool bEnable)
{
    uint8_t valBuf[1];
    valBuf[0] = bEnable ? 1 : 0;
    return UbxSendCfgValset(UBX_KEY_CFG_MSGOUT_UBX_NAV_SAT_UART1, valBuf, 1);
}

/* =========================================================================
 * UBX 模块复位 (CFG-RST 受控软件复位)
 * ========================================================================= */
static bool UbxReset(void)
{
    uint8_t payload[4];
    payload[0] = 0x00;   // navBbrMask LSB (0x0000 = 热启动，保留星历/历书)
    payload[1] = 0x00;   // navBbrMask MSB
    payload[2] = 0x01;   // resetMode: 0x01 = 受控软件复位 (等效断电重启)
    payload[3] = 0x00;   // reserved
    UbxSendMessage(UBX_CLASS_CFG, UBX_ID_CFG_RST, payload, sizeof(payload));
    return true;
}

/* =========================================================================
 * 协议驱动注册
 * ========================================================================= */
const TGpsProtocolDriver g_UbloxDriver = {
    .eProtocol              = GPS_PROTO_UBX,
    .szName                 = "u-blox UBX",
    .detect                 = UbxDetect,
    .parseFrame             = UbxParseFrame,
    .init                   = UbxInit,
    .sendConfig             = UbxSendConfig,
    .enableSatelliteOutput  = UbxEnableSatelliteOutput,
    .reset                  = UbxReset,
};

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/