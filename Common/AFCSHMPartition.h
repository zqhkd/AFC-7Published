#ifndef __AFC_SHM_PARTITION_H__
#define __AFC_SHM_PARTITION_H__

#include "AFCSHMTypes.h"
#include "AFCShmCommon.h"        /* AFCShmGlobalFaultReport_t / shmWriteGlobalFault / AFC_FAULT_*（32-bit 故障码） */
#include "AFCControlParamDesc.h" /* TAfcCtrlParamDesc / TSvmCtrlParamDesc / TSvmCtrlParamMeta（控制参数自描述契约） */

// =========================================================================
// 共享内存锚点偏移常量 (Single Source of Truth，A35/M33 共用)
//   VIRTIO_SHMEM ORIGIN = 0x812F8000, LENGTH = 32KB (见链接脚本 stm32mp2xx_DDR_m33_ns.ld)。
//   锚点 gp_AFC7ShmMap / SHM_BASE_ADDR = 0x812F9000，需相对基址后移 SHM_ANCHOR_OFFSET，
//   避开 remoteproc 的 .resource_table（置于 VIRTIO_SHMEM 区首）。
//   因此分区可用窗口 = SHM_REGION_SIZE - SHM_ANCHOR_OFFSET，总尺寸断言据此硬校验。
// =========================================================================
#define SHM_ANCHOR_OFFSET        0x1000U   /* 4096B：锚点相对 VIRTIO_SHMEM 基址的偏移 */
#define SHM_REGION_SIZE          32768U    /* 32KB：VIRTIO_SHMEM 区域总长 */

// 分区 1：系统级状态 + 系统参数区 (A35写 / M33读)
//   载荷 = 系统状态(12B) + 系统参数(12B，含运行密钥 u32RunKey) + 机架电机配置(152B)
//          + RC 通道校准(96B) = 272B，天然 8 字节对齐。
typedef struct __attribute__((packed)) {
    TSystemStateStru sysState;     // 12 Byte
    T_SHM_SysParams  sysParams;    // 12 Byte
    TSHMMotorCfg     motorCfg;     // 152 Byte（机架电机配置：编号→物理通道+功能角色+协议+脉宽）
    TRcCalib         rcCalib;      // 96 Byte（RC 通道校准：QGC 遥控器校准页下发）
} TSHMSysStatePayload;             // 272B

typedef struct __attribute__((packed)) {
    TEnvelopeHeader     header;    // 16 Byte
    TSHMSysStatePayload payload;   // 272 Byte
    // 16 + 272 = 288B，已天然 8 字节对齐
} TSHMSystemStatePartition;        // 288B

// 分区 2：M33 状态区 (M33写 / A35读)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader  header;        // 16 Byte
    TM33StatusStru   m33Status;     // 104 Byte
    // 16 + 104 = 120B，已天然 8 字节对齐
} TSHMM33StatusPartition;

// 分区 3：传感器采集与仿真注入区 —— 忠实的“硬件照妖镜”
// 【语义】只存放绝对原始 ADC 计数 (TRawImuData)，零浮点换算、零滤波。
//         供 A35 标定解算、黑匣子无损回溯 (保留削顶特征)、位级保真 HIL 注入。
// 【注意】子通道必须补齐到 8 的倍数，否则内部 header.StampTimeUs 依然会跨越 8 字节边界崩溃！
typedef struct __attribute__((packed)) { TEnvelopeHeader header; TRawImuData data; } TSHMImuRawChannel;                        // 16+24 = 40B (已对齐)
typedef struct __attribute__((packed)) { TEnvelopeHeader header; TBaroData data; uint8_t alignPad8[4]; } TSHMBaroChannel;     // 16+20=36 +4 = 40B
typedef struct __attribute__((packed)) { TEnvelopeHeader header; TMagData data; uint8_t alignPad8[4]; } TSHMMagChannel;       // 16+28=44 +4 = 48B
typedef struct __attribute__((packed)) { TEnvelopeHeader header; TGpsData data; } TSHMGpsChannel;                             // 16+88 = 104B (已对齐)
typedef struct __attribute__((packed)) { TEnvelopeHeader header; TGpsSatDataShm data; } TSHMGpsSatChannel;                    // 16+176 = 192B (已对齐)
typedef struct __attribute__((packed)) { TEnvelopeHeader header; TOptFlowData data; } TSHMOptFlowChannel;                    // 16+24 = 40B (已对齐)
typedef struct __attribute__((packed)) { TEnvelopeHeader header; TAirspeedData data; uint8_t alignPad8[4]; } TSHMAirspeedChannel; // 16+20=36 +4 = 40B

typedef struct __attribute__((packed)) {
    TSHMImuRawChannel   sICM42688;   // 40B (raw ADC 原始计数)
    TSHMImuRawChannel   sICM20602;   // 40B (raw ADC 原始计数)
    TSHMBaroChannel     sDPS310;     // 40B
    TSHMMagChannel      sIST8310;    // 48B
    TSHMGpsChannel      sGps;        // 104B
    TSHMGpsSatChannel   sGpsSat;     // 192B (逐星星空图，按需 1Hz 上行)
    TSHMOptFlowChannel  sOptFlow;    // 40B  (光流/测距，按需上行)
    TSHMAirspeedChannel sMS5525;     // 40B
    // 总计：312 → 544B (544 % 8 == 0，已对齐)
} TSHMSensPartition;

// 分区 4：M33 核信号监测与执行反馈区 (M33写 / A35读，永不反向，HIL 仿真下亦保持单向)
// 【语义】全透明的“算力手术台”：主/备惯导各自 PT2 滤波后物理值 + 容错仲裁最优值
//         + 算力/Jitter/仲裁状态监控。作为 A35 MAVLink 遥测网关的唯一数据源。
// 【包收口】本分区按业务域收敛为两个嵌套子结构体（两个“包”）：
//         IMU 包   = sImuData(主/备滤波+仲裁) + sImuHealth(IMU/算力健康)
//         Motor 包 = sMotor(电机占空比)       + sMotorHealth(电机健康)
// 【字段级锁存】每个子通道各自持有独立 TEnvelopeHeader + LatchFlag，各字段在其
//         完成时刻独立 SHMWriteData 推入：写某字段只锁存该字段、绝不触碰其它字段，
//         与分区 3 的子通道模型严格同构。
// 【注意】子通道必须补齐到 8 的倍数，否则内部 header.StampTimeUs 仍会跨 8 字节边界崩溃！

// 单个滤波后惯导子通道 (字段级独立锁存)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader header;        // 16 Byte
    TImuData        data;          // 36 Byte
    uint8_t         alignPad8[4];  // 补齐 4B，总 56B
} TSHMImuFilteredChannel;          // 56B (已对齐)

// IMU/算力健康子通道 (字段级独立锁存)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader  header;       // 16 Byte
    TM33HealthStatus data;         // 16 Byte
} TSHMImuHealthChannel;            // 32B (已对齐)

// IMU 数据组：主/备滤波 + 仲裁最优值 (三个同构子通道)
typedef struct __attribute__((packed)) {
    TSHMImuFilteredChannel sICM42688Filtered;  // 56B (主惯导 PT2 二阶低通滤波后浮点物理值)
    TSHMImuFilteredChannel sICM20602Filtered;  // 56B (备惯导 PT2 二阶低通滤波后浮点物理值)
    TSHMImuFilteredChannel sArbitratedImu;     // 56B (容错仲裁器输出的最终最优物理值)
    TSHMImuHealthChannel   sImuHealth; // 32B
} TSHMImuPacket;                      // 200B (已对齐)

// 电机占空比快照子通道 (字段级独立锁存)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader header;        // 16 Byte
    TSampleMotor    data;          // 80 Byte
} TSHMMotorChannel;                // 16+80 = 96B (已对齐)

// 电机健康子通道 (字段级独立锁存)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader    header;     // 16 Byte
    TMotorHealthStatus data;       // 8 Byte
} TSHMMotorHealthChannel;          // 24B (已对齐)

// Motor 包 = 电机占空比 + 电机健康
typedef struct __attribute__((packed)) {
    TSHMMotorChannel       sMotor;        // 96B
    TSHMMotorHealthChannel sMotorHealth;  // 24B
} TSHMMotorPacket;                        // 120B (已对齐)

// 分区 4 整体 = IMU 包 + Motor 包
typedef struct __attribute__((packed)) {
    TSHMImuPacket   imuPacket;    // 200B
    TSHMMotorPacket motorPacket;  // 120B
} TSHMM33MonitorPartition;        // 320B (已对齐)

// 分区 5：导航控制指令区 (A35写 / M33读)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader    header;    // 16 Byte
    TNavControlCmdStru navCmd;    // 56 Byte
    // 16 + 56 = 72B，已天然 8 字节对齐
} TSHMNavCmdPartition;

// 分区 6：遥控器双向通道区
typedef struct __attribute__((packed)) {
    TEnvelopeHeader header;       // 16 Byte
    TRcData         data;       // 44 Byte
    uint8_t         alignPad8[4]; // 补齐 4B，总大小 64B
} TSHMRcPartition;

// 分区 7：算法控制参数命令区 (A35写 / M33读)
//         载荷固化为定长字节缓冲（AFC_CTRL_PARAM_PAYLOAD_MAX=1024），
//         float 参数区在前（M33 强转其控制参数结构体），元数据（版本/门控）在固定偏移
//         AFC_CTRL_PARAM_META_OFFSET。这样 MBD 增删控制结构体 float 字段不会顺移分区 8~11。
typedef struct __attribute__((packed)) {
    TEnvelopeHeader   header;                               // 16 Byte
    uint8_t           controlParam[AFC_CTRL_PARAM_PAYLOAD_MAX]; // 1024 Byte 不透明字节缓冲
} TSHMAlgParaCmdPartition;                                  // 16+1024 = 1040 Byte（已 8 字节对齐）

// 分区 8：算法控制日志区 (M33写 / A35读)
//         内环 PID 分项 + 期望/测量跟踪 + 电机输出，供 QGC 黑匣子(PID Toolbox)分析调参。
typedef struct __attribute__((packed)) {
    TEnvelopeHeader  header;         // 16 Byte
    TShmControlLog   controlLog;     // 88 Byte
} TSHMAlgParaLogPartition;           // 104 Byte（已 8 字节对齐）

// 分区 9：标定与 IPC 请求区 (A35 -> M33)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader       header;         // 16 Byte
    TSHMSensorCalibParam  calibParams;    // 256 Byte
    TIpcActionReq         actionReq;      // 264 Byte
    // 16 + 256 + 264 = 536B，已天然 8 字节对齐
} TSHMIpcRequestPartition;

// 分区 10：标定与 IPC 回执区 (M33 -> A35)
typedef struct __attribute__((packed)) {
    TEnvelopeHeader       header;         // 16 Byte
    TIpcActionAck         actionAck;      // 8 Byte
    // 16 + 8 = 24B，已天然 8 字节对齐
} TSHMIpcAckPartition;

// 分区 11：运行日志区 (M33写 / A35读)
typedef struct __attribute__((packed)) {
    uint8_t rawBuffer[16384];             // 已天然 8 字节对齐
} TSHMLogSysRunStsPartition;

// 分区 13：全局故障上报环形队列 (M33写 / A35读)
//   简单环形队列（非锁存快照，无 TEnvelopeHeader）：M33 底层驱动经 shmWriteGlobalFault 写入，
//   A35 轮询 u8FaultQueueWrIdx/u8FaultQueueRdIdx 消费后组装 MAVLink STATUSTEXT 上报 QGC。
typedef struct __attribute__((packed)) {
    AFCShmGlobalFaultReport_t shmGlobalFaultQueue[SHM_GLOBAL_FAULT_QUEUE_CNT];
    uint8_t u8FaultQueueWrIdx;   // 写索引
    uint8_t u8FaultQueueRdIdx;   // 读索引
    uint8_t u8Align[6];          // 补齐到 8B 边界
} TSHMGlobalFaultPartition;      // 296B

// 分区 12：控制参数描述区 (M33写 / A35读，启动期一次性握手)
//         M33 启动把「参数名→偏移/默认/元数据」描述表 (MBD 工具链生成) 写入本区，
//         A35 启动读取后按偏移寻址分区 7 字节缓冲，实现 A35 与控制结构体的彻底解耦。
//         紧邻分区 7(命令)/8(日志) 之后，与控制参数区归拢为连续区；分区 9~11 顺移。
typedef struct __attribute__((packed)) {
    TEnvelopeHeader   header;        // 16 Byte（复用 SHMWriteData/SHMReadData 无锁快照）
    TSvmCtrlParamDesc desc;          // 16 + 64*120 = 7696 Byte
} TSHMCtrlParamDescPartition;        // 7712 Byte（已 8 字节对齐）

// 总体内存映射结构体 (安全紧凑打包)
typedef struct __attribute__((packed)) { 
    TSHMSystemStatePartition    sysStatePart;
    TSHMM33StatusPartition      m33StatusPart;
    TSHMSensPartition           sensPart;
    TSHMM33MonitorPartition     m33MonitorPart;
    TSHMNavCmdPartition         navCmdPart;
    TSHMRcPartition             rcPart;
    TSHMAlgParaCmdPartition     algCmdPart;
    TSHMAlgParaLogPartition     algLogPart;
    TSHMCtrlParamDescPartition  ctrlParamDescPart;   /* 分区 12：控制参数描述区（紧邻 7/8，归拢控制参数区） */
    TSHMIpcRequestPartition     ipcReqPart;
    TSHMIpcAckPartition         ipcAckPart;
    TSHMLogSysRunStsPartition   logRunStsPart;
    TSHMGlobalFaultPartition    globalFaultPart;   /* 分区 13：全局故障上报环形队列 */
} TAFC7SharedMemMap;

// =========================================================================
// 编译期硬约束：所有分区 / 子通道 / 总尺寸绝对满足 8 字节对齐
//   AArch64 Device Memory 下 uint64_t 非对齐访问会触发 SIGBUS；任何一处违反
//   立即编译失败，杜绝"注释正确、实际偏移漂移"的隐性错位。A35 与 M33 共用
//   本头文件，故两核在同一时刻被强制校验。
// =========================================================================

// ① 帧头与内层载荷精确尺寸 (防止 packed 丢失 / 字段增删导致的隐式漂移)
AFC_STATIC_ASSERT(sizeof(TEnvelopeHeader)    == 16, "TEnvelopeHeader must be 16B");
AFC_STATIC_ASSERT(sizeof(TM33StatusStru)     == 104, "TM33StatusStru must be 104B");
AFC_STATIC_ASSERT(sizeof(TImuData)           == 36, "TImuData must be 36B");
AFC_STATIC_ASSERT(sizeof(TRawImuData)        == 24, "TRawImuData must be 24B");
AFC_STATIC_ASSERT(sizeof(TBaroData)          == 20, "TBaroData must be 20B");
AFC_STATIC_ASSERT(sizeof(TMagData)           == 28, "TMagData must be 28B");
AFC_STATIC_ASSERT(sizeof(TGpsData)           == 88, "TGpsData must be 88B");
AFC_STATIC_ASSERT(sizeof(TGpsSatInfoShm)     == 8,  "TGpsSatInfoShm must be 8B");
AFC_STATIC_ASSERT(sizeof(TGpsSatDataShm)     == 176, "TGpsSatDataShm must be 176B");
AFC_STATIC_ASSERT(sizeof(TOptFlowData)       == 24, "TOptFlowData must be 24B");
AFC_STATIC_ASSERT(sizeof(TAirspeedData)      == 20, "TAirspeedData must be 20B");
AFC_STATIC_ASSERT(sizeof(TSampleMotor)       == 80, "TSampleMotor must be 80B");
AFC_STATIC_ASSERT(sizeof(TM33HealthStatus)   == 16, "TM33HealthStatus must be 16B");
AFC_STATIC_ASSERT(sizeof(TMotorHealthStatus) == 8,  "TMotorHealthStatus must be 8B");
AFC_STATIC_ASSERT(sizeof(TRcData)            == 44, "TRcData must be 44B");
AFC_STATIC_ASSERT(sizeof(TNavControlCmdStru) == 56, "TNavControlCmdStru must be 56B");
AFC_STATIC_ASSERT(sizeof(TImuCalib)            == 100, "TImuCalib must be 100B");
AFC_STATIC_ASSERT(sizeof(TMagCalib)            == 48,  "TMagCalib must be 48B");
AFC_STATIC_ASSERT(sizeof(TSHMSensorCalibParam) == 256, "TSHMSensorCalibParam must be 256B");
AFC_STATIC_ASSERT(sizeof(TMotorOutCfg) == 12,  "TMotorOutCfg must be 12B");
AFC_STATIC_ASSERT(sizeof(TSHMMotorCfg)  == 152, "TSHMMotorCfg must be 152B");
AFC_STATIC_ASSERT(sizeof(AFCShmGlobalFaultReport_t) == 72, "AFCShmGlobalFaultReport_t must be 72B");
AFC_STATIC_ASSERT(sizeof(T_SHM_SysParams) == 12, "T_SHM_SysParams must be 12B");
AFC_STATIC_ASSERT(sizeof(TRcChCalib) == 12, "TRcChCalib must be 12B");
AFC_STATIC_ASSERT(sizeof(TRcCalib) == 96, "TRcCalib must be 96B");
AFC_STATIC_ASSERT(sizeof(TSHMSysStatePayload) == 272, "TSHMSysStatePayload must be 272B");

// ①+ 载荷必须 4 字节对齐 (SharedMemCopy32/SharedMemSet32 以 (bytes+3)>>2 字长取整搬运，
//     非 4 倍数会越界写相邻变量/越界读源结构体；此处编译期锁死所有 payload 尺寸 %4==0)
AFC_STATIC_ASSERT(sizeof(TM33StatusStru)     % 4 == 0, "TM33StatusStru not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TImuData)           % 4 == 0, "TImuData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TRawImuData)        % 4 == 0, "TRawImuData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TBaroData)          % 4 == 0, "TBaroData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TMagData)           % 4 == 0, "TMagData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TGpsData)           % 4 == 0, "TGpsData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TGpsSatDataShm)     % 4 == 0, "TGpsSatDataShm not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TOptFlowData)       % 4 == 0, "TOptFlowData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TAirspeedData)      % 4 == 0, "TAirspeedData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TSampleMotor)       % 4 == 0, "TSampleMotor not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TM33HealthStatus)   % 4 == 0, "TM33HealthStatus not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TMotorHealthStatus) % 4 == 0, "TMotorHealthStatus not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TRcData)            % 4 == 0, "TRcData not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TNavControlCmdStru) % 4 == 0, "TNavControlCmdStru not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMSensorCalibParam) % 4 == 0, "TSHMSensorCalibParam not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TMotorOutCfg) % 4 == 0, "TMotorOutCfg not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMMotorCfg)  % 4 == 0, "TSHMMotorCfg not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TShmControlLog)     % 4 == 0, "TShmControlLog not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TIpcActionReq)      % 4 == 0, "TIpcActionReq not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TIpcActionAck)      % 4 == 0, "TIpcActionAck not 4B-aligned");

// ①++ 控制参数自描述契约硬约束（分区 7 载荷固定布局 + 描述区条目尺寸）
AFC_STATIC_ASSERT(sizeof(TSvmCtrlParamMeta) == 12, "TSvmCtrlParamMeta must be 12B");
AFC_STATIC_ASSERT(AFC_CTRL_PARAM_META_OFFSET + sizeof(TSvmCtrlParamMeta) <= AFC_CTRL_PARAM_PAYLOAD_MAX, "meta region exceeds payload budget");
AFC_STATIC_ASSERT(sizeof(TAfcCtrlParamDesc) == 120, "TAfcCtrlParamDesc must be 120B");
AFC_STATIC_ASSERT(sizeof(TSvmCtrlParamDesc) % 8 == 0, "TSvmCtrlParamDesc not 8B-aligned");

// ② 每个分区尺寸均为 8 的倍数 (顺序排列时保证下一个分区天然 8 字节对齐)
AFC_STATIC_ASSERT(sizeof(TSHMSystemStatePartition)  % 8 == 0, "Part1  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMM33StatusPartition)    % 8 == 0, "Part2  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMSensPartition)         % 8 == 0, "Part3  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMM33MonitorPartition)   % 8 == 0, "Part4  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMNavCmdPartition)       % 8 == 0, "Part5  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMRcPartition)           % 8 == 0, "Part6  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMAlgParaCmdPartition)   % 8 == 0, "Part7  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMAlgParaLogPartition)   % 8 == 0, "Part8  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMIpcRequestPartition)   % 8 == 0, "Part9  size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMIpcAckPartition)       % 8 == 0, "Part10 size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMLogSysRunStsPartition) % 8 == 0, "Part11 size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMCtrlParamDescPartition) % 8 == 0, "Part12 size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMGlobalFaultPartition) % 8 == 0, "Part13 size not 8B-aligned");

// ③ 传感器子通道尺寸均为 8 的倍数 (保证子通道内部 uint64_t 时标不跨 8 字节边界)
AFC_STATIC_ASSERT(sizeof(TSHMImuRawChannel)    % 8 == 0, "ImuRaw channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMBaroChannel)      % 8 == 0, "Baro  channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMMagChannel)       % 8 == 0, "Mag   channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMGpsChannel)       % 8 == 0, "Gps   channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMGpsSatChannel)    % 8 == 0, "GpsSat channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMOptFlowChannel)   % 8 == 0, "OptFlow channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMAirspeedChannel)  % 8 == 0, "Airsp channel not 8B-aligned");
// ③+ 分区4 子通道/包尺寸均为 8 的倍数 (字段级锁存，保证每个 header.StampTimeUs 不跨 8 字节边界)
AFC_STATIC_ASSERT(sizeof(TSHMImuFilteredChannel)  % 8 == 0, "ImuFiltered channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMImuHealthChannel)    % 8 == 0, "ImuHealth  channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMImuPacket)           % 8 == 0, "ImuPacket not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMMotorChannel)        % 8 == 0, "Motor channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMMotorHealthChannel)  % 8 == 0, "MotorHealth channel not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMMotorPacket)         % 8 == 0, "MotorPacket not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TSHMImuPacket)           == 200, "ImuPacket must be 200B");
AFC_STATIC_ASSERT(sizeof(TSHMMotorPacket)         == 120, "MotorPacket must be 120B");
AFC_STATIC_ASSERT(sizeof(TSHMM33MonitorPartition) == 320, "Part4 must be 320B");

// ④ 分区起始偏移绝对 8 字节对齐 (帧头 StampTimeUs 落点硬校验)
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, sysStatePart) % 8 == 0, "Part1  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, m33StatusPart) % 8 == 0, "Part2  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, sensPart)      % 8 == 0, "Part3  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, m33MonitorPart) % 8 == 0, "Part4  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, navCmdPart)    % 8 == 0, "Part5  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, rcPart)        % 8 == 0, "Part6  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, algCmdPart)    % 8 == 0, "Part7  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, algLogPart)    % 8 == 0, "Part8  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, ipcReqPart)    % 8 == 0, "Part9  offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, ipcAckPart)    % 8 == 0, "Part10 offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, logRunStsPart) % 8 == 0, "Part11 offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, ctrlParamDescPart) % 8 == 0, "Part12 offset misaligned");
AFC_STATIC_ASSERT(offsetof(TAFC7SharedMemMap, globalFaultPart) % 8 == 0, "Part13 offset misaligned");

// ⑤ 总尺寸：8 字节对齐，且不得超过 32KB 保留 SRAM 区扣除锚点偏移后的可用窗口
//   (锚点相对 VIRTIO_SHMEM 基址后移 SHM_ANCHOR_OFFSET，故有效上限 = 32KB - 0x1000)
AFC_STATIC_ASSERT(sizeof(TAFC7SharedMemMap) % 8 == 0, "SHM total size not 8B-aligned");
AFC_STATIC_ASSERT(sizeof(TAFC7SharedMemMap) <= SHM_REGION_SIZE - SHM_ANCHOR_OFFSET,
                  "SHM total size exceeds 32KB window (minus anchor offset)");

#endif /* __AFC_SHM_PARTITION_H__ */