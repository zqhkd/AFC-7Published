/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCGpsNmea.c
 * 描    述 ：AFC-7 GPS — NMEA0183协议解析引擎
 *            移植融合AFC-6 FemtMesGps.c + 借鉴Betaflight gpsNewFrameNMEA()
 *            核心改进: 逐字符状态机(零buffer延迟) + XOR校验和验证 + 整数坐标转换
 * 版    本 ：V7.01.260806
 * 官    网 ：www.acecreator.com
 * 淘    宝 ：acecreator.taobao.com
 * 公 众 号 ：飞行控制与仿真
*****************************************************************************/
#include "AFCGpsCom.h"
#include "AFCGlobalVar.h"
#include <string.h>
#include <math.h>
#include <ctype.h>
#include "usart.h"

/* =========================================================================
 * NMEA语句类型
 * ========================================================================= */
#define NMEA_FRAME_GGA    1
#define NMEA_FRAME_RMC    2
#define NMEA_FRAME_GSV    3
#define NMEA_FRAME_GSA    4
#define NMEA_FRAME_VTG    5
#define NMEA_FRAME_HDV    6   // Femtomes $GNDHV (ECEF速度)

/* =========================================================================
 * NMEA解析器状态变量
 * ========================================================================= */
static char     s_NmeaField[NMEA_MAX_FIELD_LEN];
static uint8_t  s_NmeaFieldIdx;      // 当前字段内字符偏移
static uint8_t  s_NmeaParamIdx;      // 当前字段索引 (第几个逗号)
static uint8_t  s_NmeaParity;        // XOR校验和累加器
static uint8_t  s_NmeaFrameType;     // 当前语句类型
static bool     s_bInChecksum;       // 是否已进入校验和模式

// NMEA解析中间数据
typedef struct {
    int32_t   latitude;          // 纬度 (1e-7 deg)
    int32_t   longitude;         // 经度 (1e-7 deg)
    uint8_t   numSat;            // 卫星数
    int32_t   altitudeCm;        // 高度 (cm)
    uint16_t  speed;             // 速度 (cm/s)
    uint16_t  groundCourse;      // 航迹角 (deg*10)
    uint16_t  pdop;              // pDOP (*100)
    uint16_t  hdop;              // hDOP (*100)
    uint16_t  vdop;              // vDOP (*100)
    uint32_t  time;              // UTC时间 (hhmmss.ss)
    uint32_t  date;              // UTC日期 (ddmmyy)
    uint8_t   fixQuality;        // $GGA质量指示符
    int16_t   geoidSepCm;        // 大地水准面差距 (cm)
    // Femtomes ECEF速度 ($GNDHV)
    int32_t   ecefVx;            // ECEF X速度 (cm/s)
    int32_t   ecefVy;            // ECEF Y速度 (cm/s)
    int32_t   ecefVz;            // ECEF Z速度 (cm/s)
} NmeaData;

static NmeaData s_NmeaData;
static bool     s_bNmeaGotGGA = false;
static bool     s_bNmeaGotSpeed = false;

// 卫星信息
static uint8_t  s_GsvMsgNum = 0;
static uint8_t  s_GsvMsgIdx = 0;
static uint8_t  s_GsvSatCount = 0;

/* =========================================================================
 * 内部函数声明
 * ========================================================================= */
static bool     NmeaDetect(uint8_t firstByte);
static void     NmeaInit(void);
static bool     NmeaParseFrame(uint8_t byte);
static void     NmeaParseField(uint8_t frameType, uint8_t paramIdx, const char* field);
static bool     NmeaWriteGpsSolution(uint8_t frameType);
static bool     NmeaSendConfig(const TGpsConfig* pCfg);
static bool     NmeaEnableSatellite(bool bEnable);

/* =========================================================================
 * 校验和函数: 解析*后的两个十六进制字符, 返回校验和值
 * ========================================================================= */
static uint8_t NmeaParseChecksum(const char* hexStr)
{
    uint8_t val = 0;
    for (int i = 0; i < 2 && hexStr[i]; i++) {
        char c = hexStr[i];
        val <<= 4;
        if (c >= '0' && c <= '9')       val += (c - '0');
        else if (c >= 'A' && c <= 'F')  val += (c - 'A' + 10);
        else if (c >= 'a' && c <= 'f')  val += (c - 'a' + 10);
    }
    return val;
}

/* =========================================================================
 * 整数坐标转换: NMEA ddmm.mmmm → 1e-7度 (借鉴Betaflight GPS_coord_to_degrees)
 * ========================================================================= */
static int32_t NmeaCoordToDegrees(const char* coordStr)
{
    if (!coordStr || strlen(coordStr) < 4) return 0;

    const char* p = coordStr;
    const char* dot = NULL;
    uint8_t deg = 0, min = 0;
    uint16_t fracMin = 0;  // fractional minutes * 10000
    uint8_t fracDigits = 0;

    // 查找小数点
    for (const char* s = coordStr; *s; s++) {
        if (*s == '.') { dot = s; break; }
    }

    if (!dot) return 0;

    // 度数: 小数点前2位以上
    uint8_t degDigits = (uint8_t)((dot - coordStr) - 2);  // 总位数 - 2位分钟
    p = coordStr;
    for (uint8_t i = 0; i < degDigits && *p; i++) {
        deg = deg * 10 + (*p - '0');
        p++;
    }

    // 分钟整数部分: 小数点前最后2位
    min = (uint8_t)((dot[-2] - '0') * 10 + (dot[-1] - '0'));

    // 分钟小数部分: 最多4位 (fracMin = 分的小数 ×10000)
    p = dot + 1;
    uint16_t mult = 1000;   // 首位是"十分位"，×10000 尺度下应 ×1000
    for (uint8_t i = 0; i < 4 && *p && isdigit((unsigned char)*p); i++, p++) {
        fracMin += (*p - '0') * mult;
        mult /= 10;
        fracDigits++;
    }

    // 结果: degrees * 1e7 + (minutes + fractional/10000) * 1e7/60
    //     = degrees * 1e7 + (minutes * 1e7 + fractional * 1000) / 60
    uint32_t result = (uint32_t)deg * 10000000UL;
    result += ((uint32_t)min * 10000000UL + (uint32_t)fracMin * 1000UL) / 60UL;

    return (int32_t)result;
}

/* =========================================================================
 * 整数提取: 字符串→整数 (借鉴Betaflight grab_fields, 无浮点)
 *   mult: 0=整数, 1=保留1位小数(×10), 2=保留2位小数(×100)
 * ========================================================================= */
static int32_t NmeaGrabFields(const char* src, uint8_t mult)
{
    if (!src || !*src) return 0;

    int32_t tmp = 0;
    bool isNeg = false;
    uint8_t decimals = 0;

    for (uint8_t i = 0; src[i]; i++) {
        if (i == 0 && src[0] == '-') {
            isNeg = true;
            continue;
        }
        if (src[i] == '.') {
            // 小数点后保留mult位
            for (uint8_t j = 1; j <= mult && src[i + j]; j++) {
                if (isdigit((unsigned char)src[i + j])) {
                    tmp = tmp * 10 + (src[i + j] - '0');
                    decimals++;
                }
            }
            break;
        }
        if (isdigit((unsigned char)src[i])) {
            tmp = tmp * 10 + (src[i] - '0');
        }
        if (i >= 15) return 0;  // 溢出保护
    }

    // 补足缺失的小数位
    while (decimals < mult) {
        tmp *= 10;
        decimals++;
    }

    return isNeg ? -tmp : tmp;
}

/* =========================================================================
 * 协议检测
 * ========================================================================= */
static bool NmeaDetect(uint8_t firstByte)
{
    return (firstByte == NMEA_PREAMBLE);
}

/* =========================================================================
 * 协议初始化
 * ========================================================================= */
static void NmeaInit(void)
{
    s_NmeaFieldIdx    = 0;
    s_NmeaParamIdx    = 0;
    s_NmeaParity      = 0;
    s_NmeaFrameType   = NMEA_FRAME_NONE;  // 未识别语句，用"$"时重置
    s_bInChecksum      = false;
    s_bNmeaGotGGA     = false;
    s_bNmeaGotSpeed   = false;
    memset(&s_NmeaData, 0, sizeof(NmeaData));
    memset(s_NmeaField, 0, sizeof(s_NmeaField));
}

/* =========================================================================
 * 逐字符NMEA帧解析 (借鉴Betaflight gpsNewFrameNMEA)
 *   核心改进 vs AFC-6:
 *     - 单字节到达即处理, 无strstr()全buffer扫描
 *     - 逐字符XOR累加, *hh时验证校验和
 *     - 字段结束即时解析, 无需存储整条语句
 * ========================================================================= */
static bool NmeaParseFrame(uint8_t byte)
{
    bool bNewNavData = false;
    char c = (char)byte;

    switch (c) {

    case NMEA_PREAMBLE:   // '$'
        // ★ 语句开始: 重置所有状态
        s_NmeaFieldIdx   = 0;
        s_NmeaParamIdx   = 0;
        s_NmeaParity     = 0;
        s_bInChecksum    = false;
        s_NmeaFrameType  = NMEA_FRAME_NONE;  // 临时值, param0时确定
        memset(s_NmeaField, 0, sizeof(s_NmeaField));
        break;

    case NMEA_SEPARATOR:  // ','
    case NMEA_CHECKSUM_MARKER:  // '*'
        // ★ 字段结束
        s_NmeaField[s_NmeaFieldIdx] = '\0';

        if (s_NmeaParamIdx == 0) {
            // 第0字段: 语句标识符 (如 "GNGGA", "GPRMC", "GNVTG", "GNDHV")
            s_NmeaFrameType = NMEA_FRAME_NONE;  // 重置为无效
            uint8_t talkerLen = (uint8_t)strlen(s_NmeaField);

            if (talkerLen >= 5) {
                // 跳过2字符的Talker ID (GP/GN/GL/GA/GB), 匹配后3字符语句类型
                const char* suffix = &s_NmeaField[talkerLen - 3];

                if      (strncmp(suffix, "GGA", 3) == 0) s_NmeaFrameType = NMEA_FRAME_GGA;
                else if (strncmp(suffix, "RMC", 3) == 0) s_NmeaFrameType = NMEA_FRAME_RMC;
                else if (strncmp(suffix, "GSV", 3) == 0) s_NmeaFrameType = NMEA_FRAME_GSV;
                else if (strncmp(suffix, "GSA", 3) == 0) s_NmeaFrameType = NMEA_FRAME_GSA;
                else if (strncmp(suffix, "VTG", 3) == 0) s_NmeaFrameType = NMEA_FRAME_VTG;
                else if (strncmp(suffix, "HDV", 3) == 0) s_NmeaFrameType = NMEA_FRAME_HDV;
                // else: 不认识的语句, 静默忽略
            }
        }

        // ★ 解析当前字段数据
        NmeaParseField(s_NmeaFrameType, s_NmeaParamIdx, s_NmeaField);

        // 字段计数器前进
        s_NmeaParamIdx++;
        s_NmeaFieldIdx = 0;

        // 遇到'*' → 进入校验和模式
        if (c == NMEA_CHECKSUM_MARKER) {
            s_bInChecksum = true;
        } else {
            // ★ 逗号字符也参与XOR (NMEA0183规范)
            s_NmeaParity ^= (uint8_t)c;
        }
        break;

    case NMEA_TERMINATOR_CR:
    case NMEA_TERMINATOR_LF:
        // ★ 语句结束
        if (s_bInChecksum) {
            // 验证校验和
            uint8_t expectedChecksum = NmeaParseChecksum(s_NmeaField);
            if (expectedChecksum == s_NmeaParity) {
                // ★ 校验和通过 → 写入有效数据
                bNewNavData = NmeaWriteGpsSolution(s_NmeaFrameType);
            } else {
                GpsOnChecksumError();   // 校验和失败 → 计数诊断 (AFC-6无此检查)
            }
        }
        // 重置校验和模式
        s_bInChecksum = false;
        break;

    default:
        // ★ 普通字符
        if (s_NmeaFieldIdx < (NMEA_MAX_FIELD_LEN - 1)) {
            s_NmeaField[s_NmeaFieldIdx++] = c;
        }
        // 非校验和模式下, 字符参与XOR累加
        if (!s_bInChecksum) {
            s_NmeaParity ^= (uint8_t)c;
        }
        break;
    }

    return bNewNavData;
}

/* =========================================================================
 * NMEA字段解析: 根据语句类型和字段索引分发
 *   借鉴Betaflight parseFieldNmea() 的switch模式
 * ========================================================================= */
static void NmeaParseField(uint8_t frameType, uint8_t paramIdx, const char* field)
{
    switch (frameType) {

    case NMEA_FRAME_GGA:
        switch (paramIdx) {
        case 1:  // UTC时间 hhmmss.ss
            s_NmeaData.time = (uint32_t)NmeaGrabFields(field, 2);
            break;
        case 2:  // 纬度 ddmm.mmmm
            s_NmeaData.latitude = NmeaCoordToDegrees(field);
            break;
        case 3:  // N/S
            if (field[0] == 'S') s_NmeaData.latitude = -s_NmeaData.latitude;
            break;
        case 4:  // 经度 dddmm.mmmm
            s_NmeaData.longitude = NmeaCoordToDegrees(field);
            break;
        case 5:  // E/W
            if (field[0] == 'W') s_NmeaData.longitude = -s_NmeaData.longitude;
            break;
        case 6:  // GPS质量指示符; 0=无效, 1=单点, 2=伪距差分, 4=RTK固定, 5=RTK浮点
            s_NmeaData.fixQuality = (uint8_t)NmeaGrabFields(field, 0);
            break;
        case 7:  // 使用中的卫星数量
            s_NmeaData.numSat = (uint8_t)NmeaGrabFields(field, 0);
            break;
        case 8:  // HDOP
            s_NmeaData.hdop = (uint16_t)NmeaGrabFields(field, 2);
            break;
        case 9:  // 天线高度 (MSL, m)
            s_NmeaData.altitudeCm = NmeaGrabFields(field, 1) * 10;  // m→cm
            break;
        case 11: // 大地水准面差距 (m)
            s_NmeaData.geoidSepCm = (int16_t)NmeaGrabFields(field, 1) * 10;
            break;
        }
        break;

    case NMEA_FRAME_RMC:
        switch (paramIdx) {
        case 1:  // UTC时间
            s_NmeaData.time = (uint32_t)NmeaGrabFields(field, 2);
            break;
        case 2:  // 定位状态 A=有效 V=无效
            break;
        case 7:  // 地面速度 (节)
            // 节→cm/s: knots * 5144 / 100 (整数运算, 借鉴Betaflight)
            s_NmeaData.speed = (uint16_t)((NmeaGrabFields(field, 1) * 5144L) / 1000L);
            break;
        case 8:  // 航迹角 (deg)
            s_NmeaData.groundCourse = (uint16_t)NmeaGrabFields(field, 1);  // deg*10
            break;
        case 9:  // UTC日期 ddmmyy
            s_NmeaData.date = (uint32_t)NmeaGrabFields(field, 0);
            break;
        }
        break;

    case NMEA_FRAME_VTG:
        switch (paramIdx) {
        case 1:  // 真北航迹角 (deg)
            s_NmeaData.groundCourse = (uint16_t)NmeaGrabFields(field, 1);
            break;
        case 7:  // 地面速度 (km/h)
            // km/h → cm/s: 字段为 km/h×10, 故 * (100000/3600)/10 = * 25 / 9
            s_NmeaData.speed = (uint16_t)((NmeaGrabFields(field, 1) * 25L) / 9L);
            break;
        }
        break;

    case NMEA_FRAME_GSA:
        switch (paramIdx) {
        case 15:  // PDOP
            s_NmeaData.pdop = (uint16_t)NmeaGrabFields(field, 2);
            break;
        case 16:  // HDOP
            s_NmeaData.hdop = (uint16_t)NmeaGrabFields(field, 2);
            break;
        case 17:  // VDOP
            s_NmeaData.vdop = (uint16_t)NmeaGrabFields(field, 2);
            break;
        }
        break;

    case NMEA_FRAME_GSV:
        // GSV解析为卫星信息
        switch (paramIdx) {
        case 1:  // 消息总数
            s_GsvMsgNum = (uint8_t)NmeaGrabFields(field, 0);
            break;
        case 2:  // 当前消息编号
            s_GsvMsgIdx = (uint8_t)NmeaGrabFields(field, 0);
            break;
        case 3:  // 可见卫星总数
            s_GsvSatCount = (uint8_t)NmeaGrabFields(field, 0);
            break;
        }
        // 卫星条目从第4个字段开始, 每4个字段一组 (PRN, 仰角, 方位角, SNR)
        if (paramIdx >= 4) {
            uint8_t satIdxInMsg = (paramIdx - 4) / 4;   // 本条消息中的卫星序号0~3
            uint8_t satGlobalIdx = satIdxInMsg + (s_GsvMsgIdx - 1) * 4;  // 全局序号0~15
            uint8_t satParam = (paramIdx - 4) % 4;      // 该卫星的参数序号

            if (satGlobalIdx < GPS_MAX_SATELLITES) {
                extern TGpsSatData s_SatData;
                switch (satParam) {
                case 0:  // PRN
                    s_SatData.aSats[satGlobalIdx].u8SvId = (uint8_t)NmeaGrabFields(field, 0);
                    break;
                case 1:  // 仰角
                    s_SatData.aSats[satGlobalIdx].i8Elev = (int8_t)NmeaGrabFields(field, 0);
                    break;
                case 2:  // 方位角
                    s_SatData.aSats[satGlobalIdx].i16Azim = (int16_t)NmeaGrabFields(field, 0);
                    break;
                case 3:  // SNR (CNO)
                    s_SatData.aSats[satGlobalIdx].u8Cno = (uint8_t)NmeaGrabFields(field, 0);
                    break;
                }
            }
        }
        break;

    case NMEA_FRAME_HDV:   // Femtomes $GNDHV — ECEF速度
        switch (paramIdx) {
        case 3:  // ECEF X速度 (m/s)
            s_NmeaData.ecefVx = NmeaGrabFields(field, 2);  // cm/s (*100)
            break;
        case 4:  // ECEF Y速度 (m/s)
            s_NmeaData.ecefVy = NmeaGrabFields(field, 2);
            break;
        case 5:  // ECEF Z速度 (m/s)
            s_NmeaData.ecefVz = NmeaGrabFields(field, 2);
            break;
        }
        break;
    }
}

/* =========================================================================
 * NMEA解析数据写入GpsInf (校验和通过后调用)
 * ========================================================================= */
static bool NmeaWriteGpsSolution(uint8_t frameType)
{
    bool bHasNewData = false;

    switch (frameType) {

    case NMEA_FRAME_GGA:
        // ★ 经纬度 (1e-7 deg int→double)
        g_sGpsInf.longitude = (double)s_NmeaData.longitude * 1e-7;
        g_sGpsInf.latitude  = (double)s_NmeaData.latitude  * 1e-7;
        g_sGpsInf.alt       = (float)s_NmeaData.altitudeCm * 0.01f;
        g_sGpsInf.num_sats  = s_NmeaData.numSat;
        g_sGpsInf.hdop      = (float)s_NmeaData.hdop * 0.01f;
        g_sGpsInf.gpssta    = s_NmeaData.fixQuality;
        g_sGpsInf.fGeoidSep = (float)s_NmeaData.geoidSepCm * 0.01f;

        // UTC时间 (从hhmmss.ss提取秒数)
        uint32_t rawTime = s_NmeaData.time;
        uint8_t hours   = (uint8_t)((rawTime / 1000000) % 100);
        uint8_t minutes = (uint8_t)((rawTime / 10000) % 100);
        uint8_t seconds = (uint8_t)((rawTime / 100) % 100);
        g_sGpsInf.gps_time = (uint32_t)(hours * 3600 + minutes * 60 + seconds);

        // ★ 定位状态: 使用$GGA真实quality值映射 (修正AFC-6硬编码RTK)
        switch (s_NmeaData.fixQuality) {
        case 0: g_sGpsInf.status = NO_FIX;              break;
        case 1: g_sGpsInf.status = GPS_OK_FIX_3D;       break;  // 单点
        case 2: g_sGpsInf.status = GPS_OK_FIX_3D_DGPS;  break;  // 伪距差分
        case 4: g_sGpsInf.status = GPS_OK_FIX_3D_RTK;   break;  // RTK固定解 (厘米级)
        case 5: g_sGpsInf.status = GPS_OK_FIX_3D_DGPS;  break;  // RTK浮点解 (分米级)
        default: break;
        }
        s_bNmeaGotGGA = true;
        break;

    case NMEA_FRAME_RMC:
    case NMEA_FRAME_VTG:
        // 地面速度与航迹角
        g_sGpsInf.ground_speed     = (float)s_NmeaData.speed * 0.01f;
        g_sGpsInf.ground_course_cd = (float)s_NmeaData.groundCourse * 0.1f;
        s_bNmeaGotSpeed = true;
        break;

    case NMEA_FRAME_GSA:
        // DOP值
        g_sGpsInf.pdop = (float)s_NmeaData.pdop * 0.01f;
        g_sGpsInf.hdop = (float)s_NmeaData.hdop * 0.01f;
        g_sGpsInf.vdop = (float)s_NmeaData.vdop * 0.01f;
        break;

    case NMEA_FRAME_GSV:
        // 卫星信息: GSV结束时更新可见卫星总数
        // GSV是最后一条消息时, 更新卫星数据
        if (s_GsvMsgIdx == s_GsvMsgNum) {
            extern TGpsSatData s_SatData;
            s_SatData.u8NumSats = s_GsvSatCount;
        }
        break;

    case NMEA_FRAME_HDV:
        // Femtomes ECEF速度 → NED速度 (近似)
        // 注: 完整转换需要知道当前经纬度的旋转矩阵, 这里做简化近似
        // ECEF→NED通常需要: R_neu_to_ecef = f(lat,lon)
        // 简化: 对于北半球中纬度, ECEF Z近似=-D, X近似=E, Y近似=N
        // 精确转换留给用户Simulink模型
        g_sGpsInf.vx = (float)s_NmeaData.ecefVy * 0.01f;  // ECEF Y ≈ N
        g_sGpsInf.vy = (float)s_NmeaData.ecefVx * 0.01f;  // ECEF X ≈ E
        g_sGpsInf.vz = (float)(-s_NmeaData.ecefVz) * 0.01f; // ECEF Z ↑ → NED D ↓
        g_sGpsInf.have_vertical_velocity = 1;

        // 从ECEF速度计算地面速率的近似
        float vn = g_sGpsInf.vx;
        float ve = g_sGpsInf.vy;
        g_sGpsInf.ground_speed = sqrtf(vn * vn + ve * ve);
        g_sGpsInf.ground_course_cd = atan2f(ve, vn) * (180.0f / (float)M_PI);
        if (g_sGpsInf.ground_course_cd < 0.0f) {
            g_sGpsInf.ground_course_cd += 360.0f;
        }
        s_bNmeaGotSpeed = true;
        break;
    }

    // ★ 借鉴Betaflight: GGA+RMC/VTG均获取后才返回true
    if (s_bNmeaGotGGA && s_bNmeaGotSpeed) {
        s_bNmeaGotGGA   = false;
        s_bNmeaGotSpeed = false;
        bHasNewData     = true;
    }

    return bHasNewData;
}

/* =========================================================================
 * NMEA配置发送 (通过PUBX等命令字符串)
 * ========================================================================= */
static bool NmeaSendConfig(const TGpsConfig* pCfg)
{
    if (!pCfg) return false;

    // 如果用户定义了自定义NMEA命令字符串, 逐条发送
    if (strlen(pCfg->szNmeaCustomCmd) > 0) {
        // 通过AFCGpsCom.c的GpsSendConfigCommand发送
        extern bool GpsSendConfigCommand(const char*);
        return GpsSendConfigCommand(pCfg->szNmeaCustomCmd);
    }

    // 如果没有自定义命令, 发送标准PUBX配置
    // 注: 不同NMEA模块(PUBX/MTK/SiRF)命令格式不同, 需要用户按模块类型配置
    return true;
}

/* =========================================================================
 * 卫星输出控制 (NMEA无需额外发送命令, GSV由模块自动输出)
 * ========================================================================= */
static bool NmeaEnableSatellite(bool bEnable)
{
    // NMEA的GSV语句由模块自动输出, 无法通过命令关闭
    // 但可控制是否在M33侧解析GSV (在GpsParseTask中判断)
    (void)bEnable;
    return true;
}

/* =========================================================================
 * NMEA 模块复位：NMEA0183 无标准软件复位命令，交由上层自定义命令或硬件复位
 * ========================================================================= */
static bool NmeaReset(void)
{
    return false;
}

/* =========================================================================
 * 协议驱动注册
 * ========================================================================= */
const TGpsProtocolDriver g_NmeaDriver = {
    .eProtocol              = GPS_PROTO_NMEA,
    .szName                 = "NMEA0183",
    .detect                 = NmeaDetect,
    .parseFrame             = NmeaParseFrame,
    .init                   = NmeaInit,
    .sendConfig             = NmeaSendConfig,
    .enableSatelliteOutput  = NmeaEnableSatellite,
    .reset                  = NmeaReset,
};

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/