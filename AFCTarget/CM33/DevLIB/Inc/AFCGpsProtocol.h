/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCGpsProtocol.h
 * 描    述 ：AFC-7 GPS通用平台 — 协议层数据结构、枚举、接口定义
 * 版    本 ：V7.01.260806
 * 官    网 ：www.acecreator.com
 * 淘    宝 ：acecreator.taobao.com
 * 公 众 号 ：飞行控制与仿真
*****************************************************************************/
#ifndef __AFC_GPS_PROTOCOL_H__
#define __AFC_GPS_PROTOCOL_H__

#include <stdint.h>
#include <stdbool.h>
#include "AFCGlobalDef.h"

/* =========================================================================
 * 1. GPS协议类型枚举
 * ========================================================================= */
typedef enum {
    GPS_PROTO_AUTO  = 0,    // 自动检测
    GPS_PROTO_NMEA  = 1,    // NMEA0183
    GPS_PROTO_UBX   = 2,    // u-blox UBX binary
} EGpsProtocol;

/* =========================================================================
 * 2. GPS定位状态枚举 (与AFC-6 AFCGpsCom.h兼容)
 * ========================================================================= */
typedef enum {
    NO_GPS              = 0,    // No GPS connected/detected
    NO_FIX              = 1,    // Receiving valid GPS messages but no lock
    GPS_OK_FIX_2D       = 2,    // Receiving valid messages and 2D lock
    GPS_OK_FIX_3D       = 3,    // Receiving valid messages and 3D lock
    GPS_OK_FIX_3D_DGPS  = 4,    // 3D lock with differential improvements (RTK Float)
    GPS_OK_FIX_3D_RTK   = 5,    // 3D lock with RTK Fixed (centimeter-level)
} GPS_Status;

/* =========================================================================
 * 3. GPS通信状态枚举
 * ========================================================================= */
typedef enum {
    GPS_COMM_STATE_UNKNOWN   = 0,    // 未知/未初始化
    GPS_COMM_STATE_DETECTING = 1,    // 搜星 / 协议检测 / 配置中
    GPS_COMM_STATE_RECEIVING = 2,    // 正常接收并定位
    GPS_COMM_STATE_LOST      = 3,    // 丢星 / 通信超时
} EGpsCommState;

/* =========================================================================
 * 4. GPS动态模型枚举 (UBX CFG-NAVSPG-DYNMODEL)
 * ========================================================================= */
typedef enum {
    GPS_DYN_PORTABLE    = 0,    // 便携模式
    GPS_DYN_STATIONARY  = 2,    // 静止模式
    GPS_DYN_PEDESTRIAN  = 3,    // 行人模式
    GPS_DYN_AUTOMOTIVE  = 4,    // 车载模式
    GPS_DYN_AT_SEA      = 5,    // 海上模式
    GPS_DYN_AIRBORNE_1G = 6,    // 机载1G (<2g加速度)
    GPS_DYN_AIRBORNE_2G = 7,    // 机载2G (<4g加速度)
    GPS_DYN_AIRBORNE_4G = 8,    // 机载4G (<8g加速度) ★ AFC-7推荐
} EGpsDynModel;

/* =========================================================================
 * 5. GPS配置参数组 (持久化存储)
 * ========================================================================= */
typedef struct {
    uint8_t  u8Provider;          // EGpsProtocol: 0=Auto, 1=NMEA, 2=UBX
    uint8_t  u8AutoConfig;        // 0=手动, 1=上电自动配置
    uint8_t  u8UpdateRateHz;      // 输出频率: 1/2/5/10/20
    uint8_t  u8DynModel;          // EGpsDynModel: 0=便携, 8=机载4G
    uint32_t u32BaudRate;         // 波特率: 9600/19200/38400/57600/115200/230400/460800/921600
    uint8_t  u8ConstellationMask; // bit0=GPS, bit1=SBAS, bit2=Galileo, bit3=BeiDou, bit4=GLONASS
    uint8_t  u8UtcStandard;       // 0=Auto, 3=USNO(GPS), 5=EU(Galileo), 6=SU(GLONASS), 7=NTSC(BeiDou)
    uint8_t  u8Reserved[2];
    char     szNmeaCustomCmd[64]; // NMEA自定义配置字符串 (e.g. "$PUBX,41,...")
} TGpsConfig;

/* =========================================================================
 * 6. 卫星信息数据结构
 * ========================================================================= */
#define GPS_MAX_SATELLITES  32    // M8/M10最多支持32颗

typedef struct {
    uint8_t  u8GnssId;      // 星座ID: 0=GPS, 1=SBAS, 2=Galileo, 3=BeiDou, 5=QZSS, 6=GLONASS
    uint8_t  u8SvId;        // 卫星编号 (PRN)
    uint8_t  u8Cno;         // 载噪比 (dBHz, 0~55); 0=未跟踪
    int8_t   i8Elev;        // 仰角 (deg, -90~90)
    int16_t  i16Azim;       // 方位角 (deg, 0~359)
    uint8_t  u8Flags;       // bit0~2=信号质量指示器, bit3=用于导航解算, bits5~4=健康标志
    uint8_t  u8Reserved;
} TGpsSatInfo;               // 12 bytes per satellite

typedef struct {
    uint8_t      u8NumSats;   // 当前可见卫星总数
    uint8_t      u8Reserved[3];
    TGpsSatInfo  aSats[GPS_MAX_SATELLITES];  // 384 bytes
} TGpsSatData;                // 388 bytes total

/* =========================================================================
 * 7. GPS运行状态摘要 (供地面站查询)
 * ========================================================================= */
typedef struct {
    uint8_t  u8FixStatus;        // GPS_Status
    uint8_t  u8NumSats;          // 参与解算卫星数
    uint8_t  u8VisibleSats;      // 可见卫星数 (≥解算卫星数)
    uint8_t  u8GpsCommState;     // EGpsCommState
    uint16_t u16Pdop;            // PDOP *100
    uint16_t u16Hdop;            // HDOP *100
    uint16_t u16Vdop;            // VDOP *100
    uint32_t u32HAcc;            // 水平精度 (mm)
    uint32_t u32VAcc;            // 垂直精度 (mm)
    uint32_t u32LastFixMsAgo;    // 距上次3D定位时间 (ms), 用于判断数据新鲜度
    float    fDataRateHz;        // 实际数据更新频率 (Hz)
    uint8_t  u8Protocol;         // EGpsProtocol: 当前检测到的协议
    uint8_t  u8Reserved[3];
} TGpsStatusSummary;             // 36 bytes

/* =========================================================================
 * 8. GPS内部解析状态结构体 (保持与AFC-6 GpsInf兼容的同时扩展)
 *   注：跨核 GPS 数据统一收敛到 Common/AFCSHMTypes.h 的 TGpsData（SHM 契约，88B），
 *       原 TGpsFullData（内部"总线数据"漂移副本）已删除，消除双源漂移。
 * ========================================================================= */
typedef struct {
    // AFC-6兼容字段
    uint32_t    gps_time;           // GPS时间 (秒, 当日)
    uint8_t     num_sats;           // 卫星数量
    GPS_Status  status;             // 定位状态
    uint32_t    time_week_ms;       // GPS时间 (GPS周内毫秒)
    uint16_t    time_week;          // GPS周数
    double      latitude;           // 纬度 (deg)
    double      longitude;          // 经度 (deg)
    float       ground_speed;       // 地面速度 (m/s)
    float       alt;                // 海拔高度 (m)
    float       ground_course_cd;   // 地面航迹角 (deg)
    float       hdop;               // 水平精度因子
    uint8_t     gpssta;             // GPS质量指示符 (NMEA $GGA第6段)
    float       vx;                 // NED北向速度 (m/s)
    float       vy;                 // NED东向速度 (m/s)
    float       vz;                 // NED地向速度 (m/s)
    uint8_t     have_vertical_velocity;
    uint32_t    last_gps_time_ms;   // 最后GPS时标的系统时间

    // AFC-7新增字段
    float       pdop;               // Position DOP
    float       vdop;               // Vertical DOP
    uint32_t    hAcc;               // 水平精度 (mm)
    uint32_t    vAcc;               // 垂直精度 (mm)
    uint32_t    sAcc;               // 速度精度 (mm/s)
    float       fGeoidSep;          // 大地水准面差距 (m)
    float       fHeadMot;           // 载具运动方向角 (deg)
    uint32_t    u32GpsTowMs;        // GPS周内毫秒
    uint16_t    u16GpsWeek;         // GPS周数
    uint16_t    u16NavIntervalMs;   // 导航解算间隔 (ms)
    float       fTemp;              // GPS器件温度 (°C)
    EGpsCommState eCommState;       // GPS通信状态
} GpsInf;                           // 内部使用, 最终映射到TGpsData

/* =========================================================================
 * 10. GPS统计与诊断信息
 * ========================================================================= */
typedef struct {
    uint32_t u32TotalFrames;        // 总接收帧数
    uint32_t u32ValidFrames;        // 校验通过的帧数
    uint32_t u32ChecksumErrors;     // 校验和错误计数
    uint32_t u32FrameDrops;         // 帧丢弃计数
    uint32_t u32RingBufOverflows;   // RingBuffer溢出次数
    uint32_t u32Timeouts;           // 通信超时次数
    uint32_t u32ConfigRetries;      // 配置重试次数
    uint32_t u32LastFixTimestampMs;  // 最后一次定位时标 (ms)
} TGpsStatistics;

/* =========================================================================
 * 11. 协议驱动抽象接口
 * ========================================================================= */
typedef struct TGpsProtocolDriver {
    EGpsProtocol eProtocol;
    const char*  szName;                                    // 协议名称
    bool (*detect)(uint8_t firstByte);                      // 特征字节检测
    bool (*parseFrame)(uint8_t byte);                       // 逐字节帧解析(返true=新数据就绪)
    void (*init)(void);                                     // 协议特定初始化
    bool (*sendConfig)(const TGpsConfig* pCfg);             // 发送配置到GPS模块
    bool (*enableSatelliteOutput)(bool bEnable);            // 使能/禁用卫星信息输出
    bool (*reset)(void);                                    // 模块软件复位 (UBX CFG-RST / NMEA 无标准命令)
} TGpsProtocolDriver;

/* =========================================================================
 * 12. A35↔M33 跨核GPS命令编码表
 * ========================================================================= */
typedef enum {
    // ---- GPS配置 (0x40-0x4F) ----
    CMD_GPS_GET_CONFIG       = 0x40,  // A35→M33: 读取GPS配置
    CMD_GPS_SET_CONFIG       = 0x41,  // A35→M33: 设置GPS配置
    CMD_GPS_GET_STATUS       = 0x42,  // A35→M33: 获取GPS运行状态摘要
    CMD_GPS_RESTART_MODULE   = 0x43,  // A35→M33: 热重启GPS模块
    CMD_GPS_SEND_RAW         = 0x44,  // A35→M33: 发送原始配置字符串

    // ---- Home点操作 (0x50-0x53) ----
    CMD_GPS_SET_HOME         = 0x50,  // A35→M33: 设置Home点
    CMD_GPS_CLEAR_HOME       = 0x51,  // A35→M33: 清除Home点
    CMD_GPS_GET_HOME         = 0x52,  // A35→M33: 查询Home点坐标

    // ---- 卫星信息订阅 (0x60-0x61) ----
    CMD_GPS_SAT_SUBSCRIBE    = 0x60,  // A35→M33: 开启/关闭卫星信息上报

    // ---- 响应码 (bit7=1) ----
    RSP_GPS_CONFIG           = 0xC0,  // M33→A35: GET_CONFIG响应
    RSP_GPS_CONFIG_ACK       = 0xC1,  // M33→A35: SET_CONFIG响应
    RSP_GPS_STATUS           = 0xC2,  // M33→A35: GET_STATUS响应
    RSP_GPS_RESTART_ACK      = 0xC3,  // M33→A35: RESTART响应
    RSP_GPS_HOME_ACK         = 0xD0,  // M33→A35: SET/CLEAR_HOME响应
    RSP_GPS_HOME_DATA        = 0xD2,  // M33→A35: GET_HOME响应
    RSP_GPS_SAT_DATA         = 0xE0,  // M33→A35: 卫星信息定时上报
} EGpsIpcCmd;

/* =========================================================================
 * 13. 跨核命令帧格式 (通过共享内存传输)
 * ========================================================================= */
#pragma pack(push, 4)
typedef struct {
    uint8_t  u8Cmd;          // EGpsIpcCmd命令码
    uint8_t  u8Result;       // 仅响应: 0=成功, 1=超时, 2=NAK, 3=参数错误, 4=忙
    uint16_t u16Seq;         // 命令序列号, 匹配请求-响应
    uint32_t u32PayloadLen;  // payload字节数
    // payload数据紧跟其后 (变长)
} TGpsIpcFrame;
#pragma pack(pop)

/* =========================================================================
 * 14. UBX协议常量
 * ========================================================================= */
// UBX消息帧定界符
#define UBX_PREAMBLE1   0xB5
#define UBX_PREAMBLE2   0x62

// UBX消息类 (Class)
#define UBX_CLASS_NAV   0x01    // Navigation results
#define UBX_CLASS_ACK   0x05    // Ack/Nak messages
#define UBX_CLASS_CFG   0x06    // Configuration messages
#define UBX_CLASS_MON   0x0A    // Monitoring messages

// UBX消息ID
#define UBX_ID_ACK_NAK     0x00
#define UBX_ID_ACK_ACK     0x01
#define UBX_ID_NAV_POSLLH  0x02
#define UBX_ID_NAV_STATUS  0x03
#define UBX_ID_NAV_DOP     0x04
#define UBX_ID_NAV_SOL     0x06
#define UBX_ID_NAV_PVT     0x07
#define UBX_ID_NAV_VELNED  0x12
#define UBX_ID_NAV_SVINFO  0x30
#define UBX_ID_NAV_SAT     0x35
#define UBX_ID_CFG_PRT     0x00
#define UBX_ID_CFG_MSG     0x01
#define UBX_ID_CFG_RST     0x04
#define UBX_ID_CFG_RATE    0x08
#define UBX_ID_CFG_VALSET  0x8A
#define UBX_ID_CFG_VALGET  0x8B
#define UBX_ID_CFG_VALDEL  0x8C
#define UBX_ID_MON_VER     0x04

// CLSMSG宏: 将class+id组合为16位便于switch分发
#define UBX_CLSMSG(cls, msg)  (((uint16_t)(cls) << 8) | (msg))

// UBX NAV-PVT payload最小长度 (不含校验和)
#define UBX_NAV_PVT_PAYLOAD_LEN   92
// UBX最大合理payload (超过则视为损坏数据)
#define UBX_MAX_PAYLOAD_SANITY    776

// UBX CFG-VALSET 关键配置Key
#define UBX_KEY_CFG_RATE_MEAS      0x30210001
#define UBX_KEY_CFG_RATE_NAV       0x30210002
#define UBX_KEY_CFG_NAVSPG_DYNMODEL 0x20110021
#define UBX_KEY_CFG_NAVSPG_FIXMODE 0x20110011
#define UBX_KEY_CFG_NAVSPG_UTCSTANDARD 0x2011001C
#define UBX_KEY_CFG_SIGNAL_GPS_ENA  0x1031001F
#define UBX_KEY_CFG_SIGNAL_SBAS_ENA 0x10310020
#define UBX_KEY_CFG_SIGNAL_GAL_ENA  0x10310021
#define UBX_KEY_CFG_SIGNAL_BDS_ENA  0x10310022
#define UBX_KEY_CFG_SIGNAL_GLO_ENA  0x10310025
#define UBX_KEY_CFG_SIGNAL_QZSS_ENA 0x10310024
#define UBX_KEY_CFG_MSGOUT_UBX_NAV_PVT_UART1 0x20910007
#define UBX_KEY_CFG_MSGOUT_UBX_NAV_SAT_UART1 0x20910016
#define UBX_KEY_CFG_MSGOUT_UBX_NAV_DOP_UART1 0x20910039
#define UBX_KEY_CFG_MSGOUT_NMEA_ID_GGA_UART1  0x209100BB
#define UBX_KEY_CFG_MSGOUT_NMEA_ID_RMC_UART1  0x209100AC
#define UBX_KEY_CFG_MSGOUT_NMEA_ID_VTG_UART1  0x209100B1
#define UBX_KEY_CFG_MSGOUT_NMEA_ID_GSV_UART1  0x209100C5
#define UBX_KEY_CFG_MSGOUT_NMEA_ID_GSA_UART1  0x209100C0
#define UBX_KEY_CFG_MSGOUT_NMEA_ID_GLL_UART1  0x209100CA

// UBX CFG-VALSET层定义
#define UBX_VAL_LAYER_RAM    0x01
#define UBX_VAL_LAYER_BBR    0x02
#define UBX_VAL_LAYER_FLASH  0x04

// UBX RTK Carrier Phase标志 (实测值, zqinghua 20250704)
#define UBX_CARRIER_FLOAT   0x43    // RTK浮点解 (分米级)
#define UBX_CARRIER_FIXED   0x83    // RTK固定解 (厘米级)

// UBX fix type
#define UBX_FIX_NONE        0x00
#define UBX_FIX_DEAD        0x01
#define UBX_FIX_2D          0x02
#define UBX_FIX_3D          0x03
#define UBX_FIX_GPS_DEAD    0x04
#define UBX_FIX_TIME_ONLY   0x05

/* =========================================================================
 * 15. NMEA协议常量
 * ========================================================================= */
#define NMEA_MAX_SENTENCE_LEN   128
#define NMEA_MAX_FIELD_LEN      16
#define NMEA_PREAMBLE           '$'
#define NMEA_CHECKSUM_MARKER    '*'
#define NMEA_SEPARATOR          ','
#define NMEA_TERMINATOR_CR      '\r'
#define NMEA_TERMINATOR_LF      '\n'

// NMEA语句类型
#define NMEA_FRAME_NONE     0
#define NMEA_FRAME_GGA      1
#define NMEA_FRAME_RMC      2
#define NMEA_FRAME_GSV      3
#define NMEA_FRAME_GSA      4
#define NMEA_FRAME_VTG      5
#define NMEA_FRAME_HDV      6   // Femtomes专用 $GNDHV

// 星座前缀兼容 (GP=GPS, GN=Multi-GNSS, GL=GLONASS, GA=Galileo, GB=BeiDou)
#define NMEA_TALKER_MATCH(talker2, suffix3) \
    ( (talker2)[0] == 'G' && strncmp((talker2)+2, suffix3, 3) == 0 )

/* =========================================================================
 * 16. GPS默认参数
 * ========================================================================= */
#define GPS_DEFAULT_BAUDRATE        115200
#define GPS_DEFAULT_UPDATE_RATE_HZ  10
#define GPS_DEFAULT_DYN_MODEL       GPS_DYN_AIRBORNE_4G
#define GPS_TIMEOUT_MS              2500    // 数据超时阈值(ms)
#define GPS_CONFIG_ACK_TIMEOUT_MS   500     // 配置ACK超时(ms)
#define GPS_MAX_RING_BUFFER_SIZE    1024    // 接收RingBuffer大小(bytes)

// 星座掩码位
#define CONSTELLATION_GPS       (1 << 0)
#define CONSTELLATION_SBAS      (1 << 1)
#define CONSTELLATION_GALILEO   (1 << 2)
#define CONSTELLATION_BEIDOU    (1 << 3)
#define CONSTELLATION_GLONASS   (1 << 4)
#define CONSTELLATION_QZSS      (1 << 5)
#define CONSTELLATION_DEFAULT   (CONSTELLATION_GPS | CONSTELLATION_SBAS | CONSTELLATION_GALILEO | CONSTELLATION_BEIDOU | CONSTELLATION_GLONASS)

#endif /* __AFC_GPS_PROTOCOL_H__ */

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/