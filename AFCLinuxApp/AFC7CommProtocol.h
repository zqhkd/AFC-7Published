/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7CommProtocol.h
 * 版    本 ： V1.0.260801
 * 描    述 ： AFC-7 自定义二进制通信协议定义
 *
 *  协议设计原则：
 *    - 轻量化：最小帧开销 8 字节（同步头2 + 长度2 + 消息ID2 + CRC16-2）
 *    - 确定性：固定长度字段，大端序，无需变长解码器
 *    - 兼容性：CRC16-CCITT 与 AFC-6 遗留协议一致 (CalCRC16)
 *    - 无外部依赖：纯 C99 实现，不依赖 MAVLink 等第三方库
 *
 *  帧格式 (Big-Endian):
 *    ┌────────┬────────┬────────┬────────┬──────────────┬────────┐
 *    │ Sync0  │ Sync1  │ Length │ MsgID  │   Payload    │ CRC16  │
 *    │ 0xA5   │ 0x7E   │ 2Byte  │ 2Byte  │ 0~1020 Byte  │ 2Byte  │
 *    └────────┴────────┴────────┴────────┴──────────────┴────────┘
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#ifndef AFC7_COMM_PROTOCOL_H
#define AFC7_COMM_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// =========================================================================
// 1. 帧格式常量
// =========================================================================
#define AFC7_FRAME_SYNC0         0xA5      // 同步字第一字节
#define AFC7_FRAME_SYNC1         0x7E      // 同步字第二字节 (A5 7E = "A7" → AFC-7)
#define AFC7_FRAME_HEADER_SIZE   6         // Sync(2) + Length(2) + MsgID(2)
#define AFC7_FRAME_TAIL_SIZE     2         // CRC16(2)
#define AFC7_FRAME_OVERHEAD      (AFC7_FRAME_HEADER_SIZE + AFC7_FRAME_TAIL_SIZE) // 8字节开销
#define AFC7_FRAME_MAX_PAYLOAD   1020      // 最大载荷 (方便对齐到 1KB 以内)
#define AFC7_FRAME_MAX_SIZE      (AFC7_FRAME_HEADER_SIZE + AFC7_FRAME_MAX_PAYLOAD + AFC7_FRAME_TAIL_SIZE)
#define AFC7_FRAME_MIN_SIZE      AFC7_FRAME_OVERHEAD  // 最小帧长 (空载荷)

// =========================================================================
// 2. 消息ID枚举 (Big-Endian over wire)
// =========================================================================

// --- GCS → AFC7 指令 (0x01xx) ---
#define AFC7_MSGID_GCS_HEARTBEAT     0x0100  // 心跳请求
#define AFC7_MSGID_GCS_MODE_SWITCH   0x0101  // 模态切换 (payload: 1B mode)
#define AFC7_MSGID_GCS_TEST_CMD      0x0110  // 测试指令 (payload: 1B test_id)
#define AFC7_MSGID_GCS_PARA_READ     0x0120  // 参数读取 (payload: 2B para_id)
#define AFC7_MSGID_GCS_PARA_WRITE    0x0121  // 参数写入 (payload: 2B para_id + 4B value)
#define AFC7_MSGID_GCS_CALIB_CMD     0x0130  // 传感器标定 (payload: 1B calib_type)
#define AFC7_MSGID_GCS_SYS_REBOOT    0x01FF  // 系统重启

// --- AFC7 → GCS 遥测 (0x02xx) ---
#define AFC7_MSGID_GCS_HEARTBEAT_ACK 0x0200  // 心跳响应
#define AFC7_MSGID_GCS_TELEMETRY     0x0201  // 遥测数据包
#define AFC7_MSGID_GCS_EVENT_LOG     0x0202  // 事件日志转发
#define AFC7_MSGID_GCS_STATUS_MSG    0x02FF  // ASCII状态消息 (log文本)

// --- 仿真机 → AFC7 (0x03xx) ---
#define AFC7_MSGID_SIMU_IMU          0x0300  // 仿真IMU惯性数据 (角速率+加速度)
#define AFC7_MSGID_SIMU_GPS          0x0301  // 仿真GPS位置/速度
#define AFC7_MSGID_SIMU_MAG          0x0302  // 仿真磁力计
#define AFC7_MSGID_SIMU_BARO         0x0303  // 仿真气压计/温度
#define AFC7_MSGID_SIMU_HEARTBEAT    0x0304  // 仿真心跳

// --- AFC7 → 仿真机 (0x04xx) ---
#define AFC7_MSGID_SIMU_ACTUATOR     0x0400  // 执行机构反馈 (PWM/舵机指令)
#define AFC7_MSGID_SIMU_HEARTBEAT_ACK 0x0401 // 仿真心跳响应

// =========================================================================
// 3. 载荷结构体定义 (packed, 与协议帧Payload区一一对应)
// =========================================================================

// --- GCS指令载荷 ---
typedef struct __attribute__((packed)) {
    uint8_t  Mode;           // EAfc7WorkMode: 0=FLIGHT, 1=SIMU, 2=TEST
} SAfcGcsModeCmd;

typedef struct __attribute__((packed)) {
    uint8_t  TestID;         // 测试项编号 (对应 EGcsCommand: 10=LED, 11=IMU...)
} SAfcGcsTestCmd;

typedef struct __attribute__((packed)) {
    uint16_t ParaID;         // 参数ID
    uint32_t ParaValue;      // 参数值 (仅写入时有效)
} SAfcGcsParaCmd;

typedef struct __attribute__((packed)) {
    uint8_t  CalibType;      // 标定类型: 0=陀螺仪, 1=加速度计, 2=磁力计, 3=水平
} SAfcGcsCalibCmd;

// --- 遥测载荷 (简化版，仅包含GCS监控所需核心字段) ---
typedef struct __attribute__((packed)) {
    uint64_t Timestamp_us;   // 飞控系统时间戳 (M33微秒)
    // 姿态 (Euler角)
    float    Roll;           // 横滚角 (rad)
    float    Pitch;          // 俯仰角 (rad)
    float    Yaw;            // 偏航角 (rad)
    // 角速率
    float    GyroX;          // (rad/s)
    float    GyroY;
    float    GyroZ;
    // 加速度
    float    AccelX;         // (m/s²)
    float    AccelY;
    float    AccelZ;
    // 位置/速度
    double   Lat;            // 纬度 (deg)
    double   Lon;            // 经度 (deg)
    float    Alt;            // 高度 (m)
    float    VelN;           // 北向速度 (m/s)
    float    VelE;           // 东向速度 (m/s)
    float    VelD;           // 地向速度 (m/s)
    // 执行机构
    uint16_t MotorOut[8];    // 8路电机输出 (PWM us)
    uint16_t ServoOut[4];    // 4路舵机输出 (PWM us)
    // 状态
    uint8_t  FlightMode;     // 飞控模态
    uint8_t  ArmStatus;      // 解锁状态
    uint16_t Battery_mV;     // 电池电压 (mV)
    uint8_t  Reserve[37];    // 预留，方便后续扩展
} SAfcTelemetry;  // 共 128 字节

// --- 仿真IMU载荷 (高动态 8kHz) ---
typedef struct __attribute__((packed)) {
    uint64_t Timestamp_us;   // 仿真机时间戳
    float    GyroX;          // 角速率 (rad/s)
    float    GyroY;
    float    GyroZ;
    float    AccelX;         // 加速度 (m/s²)
    float    AccelY;
    float    AccelZ;
    float    Temperature;    // IMU温度 (°C)
    uint32_t FrameSeq;       // 仿真帧序列 (丢帧检测)
} SAfcSimuImu;  // 共 48 字节

// --- 仿真GPS载荷 ---
typedef struct __attribute__((packed)) {
    uint64_t Timestamp_us;
    double   Lat;            // 纬度 (deg)
    double   Lon;            // 经度 (deg)
    float    Alt;            // 高度 (m)
    float    VelN;           // 北向速度 (m/s)
    float    VelE;           // 东向速度 (m/s)
    float    VelD;           // 地向速度 (m/s)
    float    GroundSpeed;    // 地速 (m/s)
    float    Heading;        // 航向 (deg)
    uint8_t  FixType;        // GPS定位类型
    uint8_t  SatCount;       // 卫星数
    float    HDOP;           // 水平精度因子
} SAfcSimuGps;  // 共 64 字节

// --- 仿真磁力计载荷 ---
typedef struct __attribute__((packed)) {
    uint64_t Timestamp_us;
    float    MagX;           // 磁场强度 (uT)
    float    MagY;
    float    MagZ;
} SAfcSimuMag;  // 共 20 字节

// --- 仿真气压计载荷 ---
typedef struct __attribute__((packed)) {
    uint64_t Timestamp_us;
    float    Pressure;       // 气压 (Pa)
    float    Temperature;    // 温度 (°C)
} SAfcSimuBaro;  // 共 16 字节

// --- 执行机构反馈载荷 ---
typedef struct __attribute__((packed)) {
    uint64_t Timestamp_us;   // M33控制输出时标
    uint16_t MotorOut[8];    // 8路电机 PWM (us)
    uint16_t ServoOut[4];    // 4路舵机 PWM (us)
    uint8_t  LedStatus;      // 灯带状态
    uint8_t  Reserve[3];     // 对齐填充
} SAfcSimuActuator;  // 共 32 字节

// =========================================================================
// 4. SHM数据结构 (GCS指令区)
// =========================================================================
typedef struct __attribute__((packed)) {
    uint16_t CmdID;          // EGcsCommand 枚举值
    uint16_t ParaID;         // 参数ID (PARA_READ/WRITE时有效)
    uint32_t ParaValue;      // 参数值 (PARA_WRITE时有效)
    uint8_t  Reserve[1016];  // 填充到1KB (兼容 EnvelopeHeader)
} SAfcGcsShmCmd;

// =========================================================================
// 5. API
// =========================================================================

/**
 * @brief 计算CRC16-CCITT (与AFC-6 CalCRC16算法一致)
 * @param pData  数据指针
 * @param len    数据长度 (字节)
 * @return 16位CRC值
 */
#ifdef __cplusplus
extern "C" {
#endif

uint16_t AFC7Comm_CRC16(const uint8_t* pData, uint32_t len);

/**
 * @brief 打包一帧协议数据到缓冲区
 * @param msgId    消息ID (见 AFC7_MSGID_* 宏)
 * @param pPayload 载荷数据指针
 * @param payloadLen 载荷长度 (字节, 0~1020)
 * @param pOutBuf  输出缓冲区 (至少 AFC7_FRAME_MAX_SIZE 字节)
 * @return 实际写入的帧总长度, 0表示参数错误
 */
uint16_t AFC7Comm_PackFrame(uint16_t msgId, const void* pPayload, uint16_t payloadLen,
                             uint8_t* pOutBuf);

/**
 * @brief 解析接收到的协议帧
 * @param pFrame     接收到的帧缓冲区
 * @param frameLen   帧长度 (字节)
 * @param pMsgId     输出: 消息ID
 * @param pPayload   输出: 载荷数据 (调用方提供缓冲区)
 * @param pPayloadLen 输入/输出: 输入为缓冲区大小, 输出为实际载荷长度
 * @return true=解析成功 (CRC校验通过), false=帧无效
 */
bool AFC7Comm_ParseFrame(const uint8_t* pFrame, uint16_t frameLen,
                          uint16_t* pMsgId, void* pPayload, uint16_t* pPayloadLen);

#ifdef __cplusplus
}
#endif

/**
 * @brief 验证帧同步头
 * @return true=同步头正确
 */
static inline bool AFC7Comm_IsSyncValid(const uint8_t* pFrame)
{
    return (pFrame[0] == AFC7_FRAME_SYNC0 && pFrame[1] == AFC7_FRAME_SYNC1);
}

/**
 * @brief 从帧中提取长度字段 (大端序)
 */
static inline uint16_t AFC7Comm_GetFrameLength(const uint8_t* pFrame)
{
    return ((uint16_t)pFrame[2] << 8) | pFrame[3];
}

#endif // AFC7_COMM_PROTOCOL_H