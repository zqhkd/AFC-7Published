#ifndef __AFC_SHM_TYPES_H__
#define __AFC_SHM_TYPES_H__

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>   // offsetof (编译期对齐硬约束)

#define SHM_LATCH_OPEN   0x0000U
#define SHM_LATCH_LOCKED 0xA5DAU

// 跨 C/C++ 编译期静态断言 (C11 _Static_assert / C++11 static_assert)
#ifdef __cplusplus
    #define AFC_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
    #define AFC_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

// 基础矢量定义
typedef struct {
    float x, y, z;
} Vector3f;

// 1. 基础信封帧头 (16字节)
typedef struct __attribute__((packed)) {
    uint64_t StampTimeUs;   // 绝对微秒时标
    uint32_t FrameSeq;      // 跨核帧序列号
    uint16_t LatchFlag;     // 状态锁存标志 0xA5DA
    uint16_t AlignPad;      // 16字节对齐填充
} TEnvelopeHeader;

// 2. 系统状态字定义
typedef struct __attribute__((packed)) {
    uint32_t systemRunMode;   // 系统运行模态 (0: 实飞, 1: HIL仿真)
    uint32_t isA35Ready;      // A35 守护进程就绪标志
    uint32_t globalBootTick;  // 全局自上电 Tick
} TSystemStateStru;

// 2.1 系统参数 (分区1 载荷，A35写 / M33读)
//     板卡识别与传感器安装旋转配置，供 M33 后续按 ProductID / 安装旋转初始化算法。
#define AFC7_PRODUCT_ID           0x0701U   // AFC-7 板卡产品 ID (与 MAVLink AUTOPILOT_VERSION.product_id 同源)

// 32位产品授权码 P码（编译期常量/"伪变量"）：烧录进固件的产品授权标识，A35 与 M33 双方
// 均已知。A35 用「U码+Key码+P码+ID码+时间戳」算法派生运行密钥 u32RunKey；M33 用「运行密钥+P码」
// 做授权校验。真实值由产品授权流程固化，此处为占位，需按产品授权方案填入实际值。
#define AFC7_PRODUCT_AUTH_CODE    0x00000000U

// 板→体安装旋转枚举 (数值对齐 MAVLink MAV_SENSOR_ORIENTATION / PX4 ROTATION_*，
// QGC 的 SENS_BOARD_ROT 直接下发此值)。全板唯一：各传感器(IMU/磁力计)已先经各自
// ALIGN_MATRIX 转至飞控板系，此处只需一个板→体旋转。M33 快速路径仅支持 {0,±1} 的
// 90° 整数倍旋转，其余值回退 ROTATION_NONE（45° 等非正交安装需另加浮点路径）。
#define AFC7_ROTATION_NONE         0U   // Roll 0   / Pitch 0   / Yaw 0
#define AFC7_ROTATION_YAW_90       2U   // Roll 0   / Pitch 0   / Yaw 90
#define AFC7_ROTATION_YAW_180      4U   // Roll 0   / Pitch 0   / Yaw 180
#define AFC7_ROTATION_YAW_270      6U   // Roll 0   / Pitch 0   / Yaw 270
#define AFC7_ROTATION_ROLL_180     8U   // Roll 180
#define AFC7_ROTATION_PITCH_180    12U  // Pitch 180
#define AFC7_ROTATION_ROLL_90      16U  // Roll 90
#define AFC7_ROTATION_ROLL_270     20U  // Roll 270
#define AFC7_ROTATION_PITCH_90     24U  // Pitch 90
#define AFC7_ROTATION_PITCH_270    25U  // Pitch 270

// 遥控接收协议 (A35 自 afc7Config.json 载入 → 分区1 T_SHM_SysParams.u8RcProtocol 下发；
//  M33 侧 AFCGlobalDef.h 的 RC_PROTO_* 与此值强一致，勿漂移)
#define AFC7_RC_PROTO_AUTO    0U   // 自动帧头探测 (预留)
#define AFC7_RC_PROTO_SBUS    1U   // SBUS (Futaba/天地飞, 100000/8E2/反相)
#define AFC7_RC_PROTO_CRSF    2U   // CRSF (TBS Crossfire/ELRS, 420000/8N1/非反相)
#define AFC7_RC_PROTO_FPORT   3U   // FPort (FrSky, 115200/8N1 半双工/非反相)

typedef struct __attribute__((packed)) {
    uint16_t u16ProductId;           // 板卡产品 ID (0x0701 = AFC-7)
    uint8_t  u8BoardToBodyRotation;  // 飞控板→机体安装旋转 (对应 MAVLink 参数 SENS_BOARD_ROT)，全板唯一
    uint8_t  u8RcProtocol;           // 遥控接收协议 AFC7_RC_PROTO_*（A35 自 afc7Config.json 下发）
    uint32_t u32RunKey;              // 运行密钥 (A35 用 U码+Key码+P码+ID码+时间戳算法派生 → SHM，M33 据此+P码授权；offset4 保证 4 字节对齐)
    uint16_t u16UavId;               // 集群 UAV ID（M33 仅读，不再本地管理）
    uint8_t  u8Align[2];             // 补齐到 12B (原 u8Imu1/Imu2BoardRotation 已废除：各传感器已先转至飞控板系)
} T_SHM_SysParams;                   // 12B

// 2.2 机架电机输出配置 (分区1 载荷扩展，A35写 / M33读，启动期一次性下发)
//     机架中「哪个电机是油门/转向、用 PWM 还是 DShot、脉宽范围」由 QGC 机架参数决定，
//     A35 加载并持久化(存盘)后经分区1 下发；M33 结合板级表 g_motorBoardTimChMap 完成
//     「电机编号 → 物理通道」映射并初始化。物理通道→定时器/引脚映射属硬件固定，不进本结构。
#define AFC7_MOTOR_NUM_MAX       12U   /* 最大可配置输出通道数（SHM 结构体 motor[] 数组长度，与板级物理通道数一致） */

// 电机输出类型 (u8Proto 取值，统一命名 AFC_MOTOR_*；A35 写 / M33 读，两侧共用)
// CUSTOM 类型缺省值：PWM_CUSTOM 无 freq → 50Hz/1000/2000us；DSHOT_CUSTOM 无 rate → 300kbps。
typedef enum {
    AFC_MOTOR_PWM_CUSTOM = 0,   /* 0：自定义 PWM 油门：freq/minUs/maxUs 由本结构字段决定（全 0 = 未配置，跳过） */
    AFC_MOTOR_DSHOT_CUSTOM,     /* 1：自定义 DShot：本结构无速率字段，缺省 300kbps */
    AFC_MOTOR_PWM_50HZ,         /* 2：50Hz   1000~2000us 油门 */
    AFC_MOTOR_PWM_333HZ,        /* 3：333Hz  1000~2000us 油门 */
    AFC_MOTOR_PWM_400HZ,        /* 4：400Hz  1000~2000us 油门 */
    AFC_MOTOR_ONESHOT125,       /* 5：2kHz 刷新 125~250us */
    AFC_MOTOR_DSHOT150,         /* 6：150kbps */
    AFC_MOTOR_DSHOT300,         /* 7：300kbps */
    AFC_MOTOR_DSHOT600,         /* 8：600kbps */
    AFC_MOTOR_DSHOT1200,        /* 9：1200kbps */
    /* —— 舵机型（位置 [-1,+1]）：val 双向，-1=最小/0=中位/+1=最大 —— */
    AFC_SERVO_PWM_CUSTOM,       /* 10：自定义 PWM 舵机：缺省 50Hz/1000~2000us */
    AFC_SERVO_PWM_50HZ,         /* 11：50Hz   1000~2000us（标准舵机） */
    AFC_SERVO_PWM_333HZ,        /* 12：333Hz  1000~2000us（数字舵机） */
    AFC_SERVO_PWM_400HZ,        /* 13:11400Hz  1000~2000us（高速数字舵机） */
    AFC_MOTOR_TYP_COUNT
} EMotorTypType_t;

// 通道电机/舵机功能配置（单字段 u8Motor 编码，A35 写 / M33 读）：
//   0          = 未使用（bInitMotorAllFromCfg 跳过初始化、CommitMotorOutputs 恒 0）
//   1 ~ 8      = 电机 M1~M8（混控电机或油门电机，编号即混控表行号；复合翼可混用两种）
//   9 ~ 20     = 舵机 S1~S12（编号 = 值 - 8；位置 [-1,+1]）
//   其它       = 未使用
#define AFC7_CH_UNUSED       0
#define AFC7_CH_MOTOR_MIN    1
#define AFC7_CH_MOTOR_MAX    8
#define AFC7_CH_SERVO_MIN    9
#define AFC7_CH_SERVO_MAX    20
#define AFC7_CH_IS_MOTOR(v)  ((int)(v) >= AFC7_CH_MOTOR_MIN && (int)(v) <= AFC7_CH_MOTOR_MAX)
#define AFC7_CH_IS_SERVO(v)  ((int)(v) >= AFC7_CH_SERVO_MIN && (int)(v) <= AFC7_CH_SERVO_MAX)
#define AFC7_CH_MOTOR_NO(v)  ((int)(v))                     /* M# = v (1..8) */
#define AFC7_CH_SERVO_NO(v)  ((int)(v) - AFC7_CH_SERVO_MIN + 1) /* S# = v-8 (1..12) */

// 单个电机输出配置
typedef struct __attribute__((packed)) {
    uint8_t  u8PhysCh;      // 物理 PWM 通道索引（板级表 g_motorBoardTimChMap 下标，范围见 AFC7BoardConfig.h）
    uint8_t  u8Proto;       // 输出类型 EMotorTypType_t（存 AFC_MOTOR_*/AFC_SERVO_* 枚举值）
    uint16_t u16MinUs;      // PWM 脉宽下限 us（仅 AFC_MOTOR_PWM_CUSTOM 有效，其余忽略置 0）
    uint16_t u16MaxUs;      // PWM 脉宽上限 us（仅 AFC_MOTOR_PWM_CUSTOM 有效，其余忽略置 0）
    uint16_t u16FreqHz;     // PWM_CUSTOM: 刷新频率 Hz(20~5000)；DSHOT_CUSTOM: 波特率 kbps(150/300/600/1200，0=缺省300)；其余忽略置 0
    uint8_t  u8Motor;       // 通道功能配置 AFC7_CH_*：0=未用，1~8=M1~M8（电机），9~20=S1~S12（舵机）
    uint8_t  u8Reserved[3]; // 补齐到 12B（4 字节对齐，防 SharedMemCopy32 字长取整越界写）
} TMotorOutCfg;             // 12B

// 机架电机/输出通道配置载荷（8 旋翼电机 + 4 通用PWM 共 12 输出通道）
typedef struct __attribute__((packed)) {
    uint32_t     u32Version;     // 配置版本号，变化才触发 M33 重初始化
    uint8_t      u8MotorCount;   // 实际输出通道数量 (<= AFC7_MOTOR_NUM_MAX)
    uint8_t      u8Align[3];     // 对齐到 8B 边界
    TMotorOutCfg motor[AFC7_MOTOR_NUM_MAX];  // 12 × 12B = 144B
} TSHMMotorCfg;                 // 152B (8B 对齐)

// 3. M33 状态与健康字定义
typedef union {
    uint32_t all;
    struct {
        uint32_t bSystemInitSts       : 1;
        uint32_t bLandComplete        : 1;
        uint32_t bArmedEnable         : 1;
        uint32_t bDcmFastGroundGains  : 1;
        uint32_t bLimitRollPitch      : 1;
        uint32_t bLimitYaw            : 1;
        uint32_t bLimitThrottleLower  : 1;
        uint32_t bLimitThrottleUpper  : 1;
        uint32_t bMotorSlowStart      : 1;
        uint32_t bMotorCfgValid       : 1;   /* 机架电机配置已从 SHM 加载成功（QGC 可据此告警） */
        uint32_t bRcSeNotInit         : 1;   /* CH6 SE 模式开关开机未回低档（RC 已连但模式开关未初始化，QGC 告警） */
        uint32_t Reserved             : 1;
        uint32_t iSbusErrNum          : 4;
        uint32_t iSdCardWriteErr      : 8;
        uint32_t iTaskOverTimeNo      : 8;
    } bits;
} AFCSTATUS;

// M33 配置来源位图 (u8ConfigSource，随 TM33StatusStru 上行 QGC)：
//   bit=1 表示该配置来自 A35(SHM 有效)，bit=0 表示使用板级默认配置。
//   QGC 据此显示 M33 当前用的是「默认配置」还是「A35 加载配置」。
#define AFC7_CFGSRC_MOTOR  0x01U   /* bit0: 电机混控 */
#define AFC7_CFGSRC_RC     0x02U   /* bit1: RC 协议/标校 */
#define AFC7_CFGSRC_ROT    0x04U   /* bit2: 板→体旋转 */
#define AFC7_CFGSRC_ALL    (AFC7_CFGSRC_MOTOR | AFC7_CFGSRC_RC | AFC7_CFGSRC_ROT)

typedef struct __attribute__((packed)) {
    uint32_t  isM33Ready;
    uint64_t  m33LocalTimeUs;
    uint64_t  gpsUtcTimeMs;
    float     fBattVoltageV;
    float     fBattCurrentA;
    uint32_t  u32FlightTimeS;
    AFCSTATUS sysHealthStatus;
    float     fRollDeg;      // 新增：M33 融合解算横滚角 (deg)
    float     fPitchDeg;     // 新增：M33 融合解算俯仰角 (deg)
    float     fYawDeg;       // 新增：M33 融合解算偏航角 (deg)
    // —— P2 新增：融合导航状态（估计器输出，NED 相对 Home） ——
    float     fPosNed[3];          // 融合 NED 位置 (m)
    float     fVelNed[3];          // 融合 NED 速度 (m/s)
    uint64_t  u64NavTimestampUs;   // 融合状态时标 (单调微秒)
    uint32_t  u32NavValidFlags;    // 分级有效标志 (bit0=att bit1=yaw bit2=alt bit3=xy_vel bit4=xy_pos)
    uint16_t  u16MotorCalibMask;   // 电调/舵机标校掩码：bit i=1 已标校(或固定类型无需标校)；0=未标校用默认值（QGC 据此提醒）
    uint8_t   u8ConfigSource;      // 配置来源位图 AFC7_CFGSRC_*（默认 vs A35）
    uint8_t   u8FlyMode;           // M33 仲裁后的当前飞行模式 EAfc7FlyMode（上行 QGC 回显，替换原 u8Reserved 占位）
    uint32_t  u32SensorPresentMask; // 传感器「在位/已配置」位图 AFC7_SENSOR_BIT_*（I2C/SPI=自检通过，UART=驱动已配置）
    uint32_t  u32SensorEnabledMask; // 传感器「已连接」位图 AFC7_SENSOR_BIT_*（UART=收到过帧，I2C/SPI=恒等于 present）
    uint32_t  u32SensorFaultMask;   // 传感器故障位图 AFC7_SENSOR_BIT_*（越界/异常，健康 = present & ~fault）
    uint32_t  u32Reserved;          // 4B 补齐到 8 字节对齐
} TM33StatusStru;               // 48 → 88 → 96 → 104B

// 4. 传感器数据结构体
//    为保证 8 字节硬对齐，所有 u64TimeSampleUs 必须置于结构体首位，
//    且一律 __attribute__((packed)) 消除尾部隐式 padding —— 否则 sizeof 会比
//    注释多 4 字节，连锁破坏下游分区的 8 字节对齐 (历史上 SIGBUS 的根因)。
typedef struct __attribute__((packed)) {
    uint64_t  u64TimeSampleUs;
    float     fGyro[3];
    float     fAcc[3];
    float     fTemp;
} TImuData;                     // 8+12+12+4 = 36B

/* 4.1 原始 IMU 采样帧 (分区3 专用，硬件照妖镜)：绝对原始 ADC 计数，零浮点换算。
 *     用于 A35 标定解算 / 黑匣子无损回溯 / 位级保真 HIL 注入。
 *     与 TImuData (分区4 滤波后物理值) 严格物理隔离：原始计数一旦被 Scale 相乘
 *     即丧失 ADC 削顶特征，无法再用于 FFT 频域分析与截断失真溯源。 */
typedef struct __attribute__((packed)) {
    uint64_t u64TimeSampleUs;   // 绝对微秒时标 (首位, 保证 8 字节硬对齐)
    int16_t  rawTemp;           // 温度 ADC 原始计数
    int16_t  rawAcc[3];         // 加计三轴 ADC 原始计数
    int16_t  rawGyro[3];        // 陀螺三轴 ADC 原始计数
    uint16_t u16Reserved;       // 8 字节边界对齐填充
} TRawImuData;                  // 8+2+6+6+2 = 24B

typedef struct __attribute__((packed)) {
    uint64_t  u64TimeSampleUs;
    float     fPress;
    float     fBarHeight;
    float     fTemp;
} TBaroData;                    // 8+4+4+4 = 20B

typedef struct __attribute__((packed)) {
    uint64_t  u64TimeSampleUs;
    Vector3f  fMag;
    float     fHeadDeg;
    float     fTemp;
} TMagData;                     // 8+12+4+4 = 28B

typedef struct __attribute__((packed)) {
    uint64_t  u64TimeSampleUs;   // 绝对微秒时标 (首位, 保证 8 字节硬对齐)
    double    dGpsLon;           // WGS84 经度 (deg)
    double    dGpsLat;           // WGS84 纬度 (deg)
    Vector3f  fVNED;             // NED 绝对地速三轴分量 (m/s)
    float     fGpsAlt;           // 海平面以上高度 MSL (m)
    float     fGeoidSep;         // 大地水准面差距 (m); 椭球高 = fGpsAlt + fGeoidSep
    float     fGroundSpeed;      // 水平地速标量 (m/s)
    float     fGroundCourse;     // 地面航迹角 (deg); atan2(vE, vN)
    float     fHeadDeg;          // 航向角 (deg); 磁航向融合前以航迹角代偿
    float     fTemp;             // GPS 器件温度 (°C)
    uint32_t  u32GpsUtcTimeMs;   // UTC 时间 (ms)
    uint16_t  u16Hdop;           // HDOP ×100 (无单位)
    uint16_t  u16Vdop;           // VDOP ×100 (无单位)
    uint16_t  u16Pdop;           // PDOP ×100 (无单位)
    uint32_t  u32HAcc;           // 水平位置精度 (mm)
    uint32_t  u32VAcc;           // 垂直位置精度 (mm)
    uint32_t  u32SAcc;           // 速度精度 (mm/s)
    uint8_t   iFixStatus;        // GPS_Status: 0=NoGPS,1=NoFix,2=2D,3=3D,4=RTK_Float,5=RTK_Fixed
    uint8_t   u8TimeValidFlag;   // 0=无效,1=UTC有效,2=UTC+PPS联合对齐
    uint8_t   u8NumSatellites;   // 可见/使用卫星数量（驱动 QGC 搜星显示）
    uint8_t   u8ReservedPad[3];  // 8 字节边界对齐填充（显式化尾部 padding）
} TGpsData;                     // 88B (11×8 对齐)

/* 4.2 GPS 逐星信息 (卫星星空图数据源，对齐 MAVLink GPS_STATUS 的 20 颗上限)
 *     仅地面测试「按需使能」时由 M33 以 1Hz 低速上行；飞行时默认关闭，不占带宽。
 *     字段口径与 M33 内部 TGpsSatInfo (AFCGpsProtocol.h, 32 颗) 同源，此处截前 20 颗。
 *     i16Azim 存原始方位角 deg(0~359)，A35 侧按 GPS_STATUS 的 0~255 映射缩放。 */
#define AFC7_GPS_SAT_MAX  20U

typedef struct __attribute__((packed)) {
    uint8_t  u8GnssId;    // 星座ID: 0=GPS,1=SBAS,2=Galileo,3=BeiDou,5=QZSS,6=GLONASS
    uint8_t  u8SvId;      // 卫星编号 (PRN)
    uint8_t  u8Cno;       // 载噪比 (dBHz, 0~55); 0=未跟踪
    int8_t   i8Elev;      // 仰角 (deg, -90~90)
    int16_t  i16Azim;     // 方位角 (deg, 0~359)
    uint8_t  u8Used;      // 是否用于导航解算 (1=是,0=否；来自 NAV-SAT flags bit3)
    uint8_t  u8Reserved;
} TGpsSatInfoShm;              // 8B

typedef struct __attribute__((packed)) {
    uint64_t  u64TimeSampleUs;   // 绝对微秒时标 (首位, 保证 8 字节硬对齐)
    uint8_t   u8NumSats;         // 可见卫星数 (0~AFC7_GPS_SAT_MAX)
    uint8_t   u8Reserved[3];
    TGpsSatInfoShm aSats[AFC7_GPS_SAT_MAX];   // 20 × 8B = 160B
    uint8_t   u8AlignPad[4];     // 补齐到 176B (8 字节对齐)
} TGpsSatDataShm;              // 8+4+160+4 = 176B

/* 4.3 光流/测距数据 (MTF02，地面测试/标定数据源)
 *     u32DistanceMm 为 ToF 测距；i16FlowVelX/Y 为光流速度 (cm/s@1m，
 *     实际水平速度 = 值 × 高度m)。A35 侧映射到 OPTICAL_FLOW_RAD + DISTANCE_SENSOR。 */
typedef struct __attribute__((packed)) {
    uint64_t  u64TimeSampleUs;   // 绝对微秒时标 (首位, 保证 8 字节硬对齐)
    uint32_t  u32DistanceMm;     // ToF 距离 (mm); 0=不可用 (最小有效 10)
    int16_t   i16FlowVelX;       // 光流速度 x 轴 (cm/s @1m)
    int16_t   i16FlowVelY;       // 光流速度 y 轴 (cm/s @1m)
    uint8_t   u8FlowQuality;     // 光流质量 (0~255)
    uint8_t   u8FlowStatus;      // 光流状态
    uint8_t   u8Strength;        // 信号强度
    uint8_t   u8Precision;       // 精度
    uint8_t   u8TofStatus;       // 测距状态
    uint8_t   u8Reserved[3];     // 补齐到 24B (8 字节对齐)
} TOptFlowData;                // 8+4+2+2+1+1+1+1+1+3 = 24B

typedef struct __attribute__((packed)) {
    uint64_t  u64TimeSampleUs;
    float     fDifP;
    float     fAirSpeed;
    float     fTemp;
} TAirspeedData;                // 8+4+4+4 = 20B

// 5. 执行元件与遥控器
typedef struct __attribute__((packed)) {
    uint64_t u64TimeSampleUs;   // 绝对时标 (首位, 保证8字节硬对齐)
    uint16_t iPWM[32];          // 32个电机/舵机 PWM 通道原始输出 (us)
    uint32_t u16ErrInf;         // 执行机构通信链路错帧/堵转错误状态字
    uint8_t  u8LedStatusBits;   // LED状态指示离散位
    uint8_t  u8BuzzerControl;   // 蜂鸣器报警控制字
    uint8_t  u8AlignPad[2];     // 补齐到 80B：必须 4 字节倍数，防 SharedMemCopy32 字长取整越界写
} TSampleMotor;                 // 8+64+4+1+1+2 = 80B

// 5.1 M33 核信号监测与算力监控字 (分区4 子结构，M33写 / A35读)
typedef struct __attribute__((packed)) {
    uint16_t u16IsrExecTimeUs;       // 最新一帧 4kHz 中断实际执行耗时 (μs)
    uint16_t u16IsrMaxExecTimeUs;    // 历史峰值中断耗时 WCET (μs)
    uint16_t u16IsrPeriodJitterUs;   // 中断周期抖动 (μs)
    uint16_t u16CpuLoadBps;          // M33 全局 CPU 占用率 (万分比)
    uint32_t u32HardwareErrorFlags;  // 硬件错误位图 (Bit0: SPI锁死, Bit1: DMA溢出 等)
    uint8_t  u8ArbResult;            // 双余度容错仲裁状态码 (EMemsArbitrationResult)
    uint8_t  u8CalibPhase;           // 惯导标定/飞行阶段 (0=STANDBY 1=ARMING 2=ARMED 3=FAULT)
    uint8_t  u8ImuFaultMask;         // 陀螺零偏标定故障掩码 (bit0=ICM42688, bit1=ICM20602)
    uint8_t  u8Reserved[1];          // 8 字节边界对齐填充
} TM33HealthStatus;                  // 2+2+2+2+4+1+1+1+1 = 16B

// 5.2 电机健康监控字 (分区4 Motor包子结构，M33写 / A35读)
//     与 IMU 健康 (TM33HealthStatus) 平行、各自独立锁存；具体位定义装机后待标定。
typedef struct __attribute__((packed)) {
    uint32_t u32MotorErrFlags;   // 电机故障位图 (Bit0: 通信失联, Bit1: 堵转, Bit2: 过温) —— 占位待定
    uint32_t u32Reserved;        // 预留扩展 —— 占位待定
} TMotorHealthStatus;            // 4+4 = 8B

typedef struct __attribute__((packed)) {
    uint16_t iChannel[16];      // 16个物理遥控通道原始值 (us)
    uint8_t  u8Rssi;            // 信号强度 (0~100%)
    uint8_t  u8FailsafeStatus;  // 失控保护标志 (0:正常, 1:失控)
    uint16_t u16LostFrames;     // 丢帧计数
    uint64_t u64TimeSampleUs;   // 绝对时标 (末位)
} TRcData;                      // 32+1+1+2+8 = 44B

// 6. 导航控制指令 (A35向M33下发)
typedef struct __attribute__((packed)) {
    uint64_t u64TimeSampleUs;   // 绝对时标 (首位)
    uint8_t  u8FlyCtrlMode;     // 飞行控制模式选通字
    uint8_t  u8ArmCmd;          // 解锁/上锁指令 (见 AFC7_ARMCMD_* 取值约定)
    uint8_t  u8Reserved[2];     // 4字节对齐
    uint32_t u32CmdSeq;         // 指令流水号锁
    Vector3f vTargetPosNed;     // 目标空间三轴位置前馈 (m)
    Vector3f vTargetVelNed;     // 目标空间三轴速度前馈 (m/s)
    Vector3f vTargetAccNed;     // 目标空间三轴加速度前馈 (m/s^2)
    float    fTargetYawRad;     // 目标航向角指令 (rad)
} TNavControlCmdStru;           // 8+4+4+12*3+4 = 56B

// u8ArmCmd 取值约定 (A35 与 M33 导航控制任务协商一致)
#define AFC7_ARMCMD_NONE    0x00U   // 无指令
#define AFC7_ARMCMD_ARM     0x01U   // 解锁 (映射自 QGC Arm)
#define AFC7_ARMCMD_DISARM  0x02U   // 上锁 (映射自 QGC Disarm)

// 飞行控制模式选通字 u8FlyCtrlMode 取值约定 (A35 与 M33 共用；任务执行矩阵分派键，
// 见设计报告 §6.4.5)。系统总框架不变，仅各模式「消费字段 + 回路接入 + 融合源」不同。
typedef enum {
    AFC7_FLYMODE_ACRO      = 0U,   // 手动角速率：RC 杆量→rateSpDegS，旁路姿态/速度/位置环
    AFC7_FLYMODE_STABILIZE = 1U,   // 姿态自稳：BF Angle P，RC 杆量→目标姿态角
    AFC7_FLYMODE_ALT_HOLD  = 2U,   // 定高悬停：Stabilize + 垂向定高串级
    AFC7_FLYMODE_POS_HOLD  = 3U,   // 定点/航点悬停：+ 水平位置/速度环（需 GPS/光流）
    AFC7_FLYMODE_OFFBOARD  = 4U,   // 全自主：A35 位置/速度/航向前馈
    AFC7_FLYMODE_RTL       = 5U,   // 返航/降落
    AFC7_FLYMODE_TAKEOFF   = 6U,   // 起飞（CH7 SB 中位，自动爬升至起飞高度）
    AFC7_FLYMODE_HOLD      = 7U,   // 待命/悬停（CH7 SB 低位，可遥控手动飞行/悬停待命，=PX4 Hold）
    AFC7_FLYMODE_FOLLOW    = 8U,   // 跟随/跟踪（PX4 Follow Me，预留，首飞不实现）
    AFC7_FLYMODE_COUNT
} EAfc7FlyMode;

// QGC 未下发飞行模式时的哨兵值（u8FlyCtrlMode）；M33 见此值退回 RC 开关分派。
#define AFC7_FLYMODE_NONE  0xFFU

// RC 遥控通道映射（AETR 顺序，0 基 SBUS 通道索引；M33 本机消费，A35 不消费）。
// g_rcChUs[] 索引 = SBUS 通道号 - 1（g_rcChUs[0]=CH1）。遥控器通道顺序不同时改此处即可。
// 【沿袭 AFC-6 开关定义】CH5~CH8 为三档开关：上=高位(>1700)/中=中位(1300~1700)/下=低位(<1300)。
#define AFC7_RC_CH_ROLL        0U   // CH1 副翼 Aileron (roll)
#define AFC7_RC_CH_PITCH       1U   // CH2 升降 Elevator (pitch)
#define AFC7_RC_CH_THROTTLE    2U   // CH3 油门 Throttle
#define AFC7_RC_CH_YAW         3U   // CH4 方向 Rudder (yaw)
#define AFC7_RC_CH_MOTOR_SAFE  4U   // CH5 SG 电机安控开关（低端=电调断电）
#define AFC7_RC_CH_FLYMODE_SE  5U   // CH6 SE 飞行模式开关（低=自稳/中=定高/高=航点，PX4 主模式三档）
#define AFC7_RC_CH_MISSION_SB  6U   // CH7 SB 任务阶段开关（低=待命/中=起飞/高=航点，航点模式细分）
#define AFC7_RC_CH_RTL_SC      7U   // CH8 SC 返航开关（高=返航/降落，最高优先覆盖）

// RC 杆量基准/满量程 (us)
#define AFC7_RC_MID_US        1500U  // 中位
#define AFC7_RC_MIN_US        1000U  // 满杆下限
#define AFC7_RC_MAX_US        2000U  // 满杆上限

// 外八字解锁手势（AFC-6 双杆 stick arming 同款），持续 AFC7_RC_ARM_HOLD_MS 才生效。
//   外八字解锁 = roll(CH0)>HIGH 且 pitch(CH1)<LOW 且 油门(CH2)<LOW 且 方向(CH3)<LOW
//   【上锁】沿袭 AFC-6：不设独立内八字手势，上锁由 (a) 自动上锁 Auto_Armed_Check
//           （翻转/大倾角 + 落地油门低位关机）+ (b) 已解锁且已着陆时再打外八字 toggle。
//   实际遥控器通道反向时，互换对应轴的高/低判断即可。
#define AFC7_RC_ARM_STICK_HIGH_US    1700U  // 外八字高位杆阈值（roll/pitch 高于此值）
#define AFC7_RC_ARM_STICK_LOW_US     1200U  // 外八字低位杆阈值（油门/方向 低于此值）
#define AFC7_RC_ARM_HOLD_MS          400U   // 手势持续时长 (ms)

// 三段模式开关 (CH6) 分档阈值
#define AFC7_RC_MODE_HIGH_US       1700U  // 三段开关高于此值 = 高位
#define AFC7_RC_MODE_LOW_US        1300U  // 三段开关低于此值 = 低位；中间 = 中位

// RC 通道校准参数（QGC 遥控器校准页 RC1~RC8 的 MIN/TRIM/MAX/DZ/REVERSED → 分区1 下发 M33）。
// M33 应用顺序：反向 → 中位 trim → 死区 → min/max 行程 → 映射回 1000~2000 canonical us。
// 缺省值 = 恒等（min=1000/trim=1500/max=2000/dz=0/rev=0），未校准时行为与旧版一致。
typedef struct __attribute__((packed)) {
    uint16_t u16MinUs;     // 最小行程 (us)，缺省 1000
    uint16_t u16TrimUs;    // 中位 (us)，缺省 1500
    uint16_t u16MaxUs;     // 最大行程 (us)，缺省 2000
    uint16_t u16DzUs;      // 死区 (us)，缺省 0
    uint8_t  u8Reversed;   // 反向 (0=正常, 1=反向)
    uint8_t  u8Reserved[3];// 补齐到 12B（4 字节对齐）
} TRcChCalib;              // 12B

typedef struct __attribute__((packed)) {
    TRcChCalib ch[8];      // CH1~CH8 共 96B
} TRcCalib;                // 96B

// 6.1 在线控制参数 (分区7 载荷，A35写 / M33读)
//     分区7 载荷为定长字节缓冲（见 AFCSHMPartition.h）：float 参数区（速率稳定层
//     TAfcRateStabParam + 运动控制层 TAfcMotionCtrlParam，定义于 AFCControlParam.h）+
//     固定偏移元数据（版本/门控，见 AFCControlParamDesc.h TSvmCtrlParamMeta）。
//     M33 与 A35 共用，本文件不再重复定义，避免双源漂移。

// 6.2 速率稳定层控制日志 (分区8 载荷，M33写 / A35读)
//     速率稳定层 PID 分项 + 期望/测量跟踪 + 电机输出，供 QGC 黑匣子(PID Toolbox)分析调参。
#pragma pack(push, 4)
typedef struct {
    float    fRateSpDegS[3];     /* 期望角速率 (deg/s) */
    float    fGyroMeasDegS[3];   /* 陀螺测量 (deg/s) */
    float    fPTerm[3];          /* P 项输出 */
    float    fITerm[3];          /* I 项输出 */
    float    fDTerm[3];          /* D 项输出 */
    float    fAxisOutNorm[3];    /* 三轴归一化控制量 [-0.5, 0.5] */
    float    fMotorOutNorm[4];   /* 四电机归一化输出 [0,1] */
} TShmControlLog;
#pragma pack(pop)

// 7. 标定与跨核动作指令 (分区9相关类型，4字节打包)

/* 7.1 单惯组标定参数：每片 MEMS 芯片独立标定，主/备惯导各持一份 (机体系) */
typedef struct {
    float fGyroBias[3];         // 陀螺仪零偏补偿 (rad/s)  [预留第一轨：A35 静态零偏，本阶段走动态零偏第二轨]
    float fAccBias[3];          // 加速度计零偏补偿 (m/s^2)
    float fGyroScale[9];        // 陀螺仪 3x3 补偿矩阵 (含轴间非正交/交叉耦合；缺省单位阵，标定引擎未下发前恒为 I)
    float fGyroVarTol;          // 陀螺零偏收敛方差阈值 (rad/s)² (0 表示沿用 M33 缺省；标定文件可逐器件配置)
    float fAccScale[9];         // 加速度计 3x3 补偿矩阵 (含轴间非正交/交叉耦合)
} TImuCalib;                    // 100B

/* 7.2 磁罗盘标定参数 (单设备 IST8310，机体系) */
typedef struct {
    float fMagBias[3];          // 磁罗盘零偏补偿
    float fMagScale[9];         // 磁罗盘 3x3 补偿矩阵 (软铁/标度)
} TMagCalib;                    // 48B

#pragma pack(push, 4)
typedef struct {
    uint32_t  u32CalibVersion;   // 标定参数版本号
    TImuCalib sICM42688;        // 主惯导标定参数
    TImuCalib sICM20602;        // 备惯导标定参数
    TMagCalib sIST8310;         // 磁罗盘标定参数
    uint32_t  u32Reserved;       // 4B 补齐，保证结构体 8 字节对齐
} TSHMSensorCalibParam;         // 256B

typedef struct {
    uint16_t u16CmdCode;        // 动作指令码 (如 0x11挂起EKF, 0x21电机测试, 0x40串口透传)
    uint16_t u16CmdSeq;         // 指令流水号
    union {
        struct {
            uint32_t u32MotorMask;  // 被测电机掩码 (如 Bit0=Motor1)
            uint16_t u16PwmUs;      // 测试 PWM 脉宽
            uint16_t u16TimeoutMs;  // 硬件超时防飞车保护时间
        } motorTest;
        struct {
            uint16_t u16PwmUs;      // 全通道强制输出的 PWM 值 (1000 或 2000)
            uint16_t u16Reserved;
        } escCalib;
        struct {
            uint8_t u8PortId;       // 目标物理串口号 (如 6 表示 UART6)
            uint8_t u8Reserved[3];
            uint8_t u8TxBuffer[255]; // GPS配置与 RTK 裸数据透传缓冲区
        } uartPassthrough;
        uint8_t u8RawArgs[260];      // 撑满联合体对齐
    } args;
} TIpcActionReq;
#pragma pack(pop)

typedef struct {
    uint16_t u16AckCmdCode;
    uint16_t u16AckSeq;
    uint8_t  u8Result;
    uint8_t  u8Reserved[3];
} TIpcActionAck;

// 跨核动作指令码 (分区9 TIpcActionReq.u16CmdCode；A35 与 M33 协商一致，勿漂移)
#define AFC7_IPC_CMD_LED_ON          0x0001U   // 点亮板载 LED
#define AFC7_IPC_CMD_LED_OFF         0x0002U   // 熄灭板载 LED
#define AFC7_IPC_CMD_LED_BLINK       0x0003U   // LED 闪烁自检
#define AFC7_IPC_CMD_REBOOT          0x0004U   // 请求系统复位
#define AFC7_IPC_CMD_GPS_SAT_ON      0x0005U   // 使能 GPS 逐星上报 (卫星星空图，地面测试)
#define AFC7_IPC_CMD_GPS_SAT_OFF     0x0006U   // 禁用 GPS 逐星上报
#define AFC7_IPC_CMD_OPTFLOW_ON      0x0007U   // 使能光流/测距上报 (地面测试/标定)
#define AFC7_IPC_CMD_OPTFLOW_OFF     0x0008U   // 禁用光流/测距上报
#define AFC7_IPC_CMD_MOTOR_TEST      0x0021U   // 电机测试 (args.motorTest: 掩码+油门permil+超时)
#define AFC7_IPC_CMD_ESC_CALIB       0x0022U   // 电调 PWM 标定 (args.escCalib: 1000/2000us，仅 PWM 通道)
#define AFC7_IPC_CMD_ARM             0x0010U   // 解锁 (映射自 QGC Arm)
#define AFC7_IPC_CMD_DISARM          0x0011U   // 上锁 (映射自 QGC Disarm)

#endif /* __AFC_SHM_TYPES_H__ */
