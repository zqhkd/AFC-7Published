/******************** (C) COPYRIGHT 2019 ACE Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： LogSysRunSts.h
 * 版    本 ： V7.01.20260713
 * 变动记录 ： 1. 将常规 TEventLogFrame 极致压缩到 16 字节，容量翻倍至 1023 条。
 *            2. 采用多态 FrameType 机制，变长故障 (如 HardFault) 分多帧连续发送。
 * 描    述 ： 异构双核无锁环形队列综合事件监测头文件 (完美对齐 16字节紧凑版)
 *
 *            一、整体功能：
 *                依靠编译计数器 __COUNTER__ 为每个函数分配全局唯一 FuncNo，
 *                配合人工定义文件编号 FileNo、代码行号 __LINE__、业务事件码 UserCode，
 *                通过 OutSysRunPID() 函数将四元组轨迹信息写入共享内存，上传地面站，
 *                用于程序运行流程回溯、卡死/异常定位、初始化时序分析、故障溯源排查。
 *
 *            二、编码定义规则：
 *                FileNo  ：人工分配，单个.c文件全局唯一编号；
 *                FuncNo  ：编译自动分配，单个函数全局唯一编号；
 *                LineNum ：系统自动获取，埋点代码所在精确行号；
 *                UserCode：业务自定义事件编码，标识当前进入/完成/异常等具体业务状态。
 *
 *            三、配套伪指令使用规范：
 *                1. 文件头部定义本文件编号（每个.c开头必须添加）
 *                   #define CURRENT_FILE_NO  自定义数字
 *                   #include "SysRunPIDDef.h"
 *
 *                2. 函数内部声明当前函数编号（每个需要轨迹追踪的函数内部仅写一次）
 *                   FUNC_DEF_ID(函数本名);
 *                   说明：① 括号内直接填写当前函数名，禁止添加双引号；
 *                         ② 可放置在函数体内任意位置，所有 OutSysRunPID 调用必须在该语句之后；
 *                         ③ 同一个函数只允许出现一次 FUNC_DEF_ID，防止变量重定义编译报错。
 *
 *                3. 业务轨迹上报埋点调用
 *                   OutSysRunPID(CURRENT_FILE_NO, RUNPID_FID_GEN(), 自定义事件枚举值);
 *                   其中，RUNPID_FID_GEN() 用于读取当前函数自动分配的 FuncNo。
 *
 *            四、编译开关说明：
 *                宏 ENCODE_TABLE_EXPORT 开启时：宏附带函数字符串，配合预处理脚本提取全部文件、函数名与编号，
 *                自动生成 AFC7CFunEnCodeMap.txt 映射对照表，用于地面站解析编号对应源码位置；
 *                关闭 ENCODE_TABLE_EXPORT 时：剔除冗余字符串常量，节省 Flash/RAM 资源，适用于量产版本。
 *
 * 官    网 ： www.acecreator.com
 * 淘    宝 ： acecreator.taobao.com
 * 公 众 号 ： 无人飞行控制
 *
 * 【共用文件】: 本文件由 AFC-7/Common/ 统一管理，A35(AFCLinuxApp)、
 *              M33(AFCTarget/CM33)、TLD257HWFun 均通过符号链接引用。
 *              修改请在此权威版本中进行。
*****************************************************************************/
#ifndef ZFZK_LOG_SYS_RUN_STS_H
#define ZFZK_LOG_SYS_RUN_STS_H

#include <stdint.h>
#include <string.h>
#include "AFCSHMTransfer.h"

// =========================================================================
// 1. 多态事件类型编码 (FrameType)
// =========================================================================
typedef enum {
    LOG_TYPE_PID             = 1,   // 0x01: 进程运行轨迹 (SysRunPID)
    LOG_TYPE_HARDFAULT_REG1  = 2,   // 0x02: 死机现场1 (PC, LR)
    LOG_TYPE_HARDFAULT_REG2  = 3,   // 0x03: 死机现场2 (xPSR, R12)
    LOG_TYPE_HARDFAULT_REG3  = 4,   // 0x04: 死机现场3 (R0, R1)
    LOG_TYPE_BUS_FAULT       = 5,   // 0x05: 底层外设故障 (I2C/SPI/CAN)
    LOG_TYPE_RTOS_WARN       = 6,   // 0x06: RTOS 告警 (栈溢出, 过载)
    LOG_TYPE_STATE_TRANS     = 7    // 0x07: 关键状态跃迁
} ELogFrameType;

// =========================================================================
// 2. 多态子载荷定义 (每个 Payload 严格锁定在 8 字节)
// =========================================================================

// [载荷 1] 进程运行履历 (常规 SysRunPID 占用 6 字节 + 2 字节对齐补齐)
typedef struct __attribute__((packed)) {
    uint16_t  FileNo;   // 2 Byte: 文件编号
    uint16_t  LineNum;  // 2 Byte: 行号
    uint8_t   FuncNo;   // 1 Byte: 函数编号
    uint8_t   UserCode; // 1 Byte: 业务事件码
    uint16_t  Reserve;  // 补齐到 8 字节
} TPayload_SysRunPID;

// [载荷 2] 硬件异常寄存器分拆载荷 (通过 3 帧共收集 6 个核心寄存器，完美覆盖死机现场)
typedef struct __attribute__((packed)) {
    uint32_t  RegVal1;  // 依据 FrameType，可以是 PC、xPSR 或 R0
    uint32_t  RegVal2;  // 依据 FrameType，可以是 LR、R12  或 R1
} TPayload_HardFaultPart;

// [载荷 3] 底层外设故障载荷
typedef struct __attribute__((packed)) {
    uint16_t  BusId;     // 外设ID (e.g., 1 for I2C1, 4 for SPI4)
    uint16_t  ErrCode;   // 故障码 (e.g., Timeout, BusOff)
    uint32_t  RegDump;   // 状态寄存器值
} TPayload_BusError;

// [载荷 4] RTOS 告警及关键状态跃迁载荷
typedef struct __attribute__((packed)) {
    uint16_t  TaskId;    // 任务ID
    uint16_t  WarnType;  // 告警类型 (e.g., StackOverflow, ModeChange)
    uint32_t  Details;   // 辅助详情 (e.g., 剩余栈大小)
} TPayload_RtosWarn;

// =========================================================================
// 3. 统一监测大信封定义 (严格 16 字节，支持完美自然对齐)
// =========================================================================
#define BytesOfEventLogPayloadData    8   // Log event的载荷数据字节数N
typedef struct __attribute__((packed)) {
// --- 统一公共头部 (16 Bytes，与快照 TEnvelopeHeader 完全同态映射) ---
    uint64_t  M33SysTick_us; // 8 Byte: 系统运行绝对微秒时标 (同态 TimeStamp_us)
    uint32_t  FrameSeq;      // 4 Byte: 补齐保证后续标志位偏移 (同态 FrameSeq)
    uint8_t   FrameType;     // 1 Byte: 事件类型 (ELogFrameType)
    uint8_t   OverWriterFlg; // 1 Byte: 覆盖标志 (组合2字节，同态 LatchFlag)
    uint16_t  AlignPad;      // 2 Byte: 填充，维持 16 字节对齐

    // --- 多态载荷区 (固定 8 Bytes 空间) ---
    union {
        TPayload_SysRunPID     SysRunPID;
        TPayload_HardFaultPart HardFault;
        TPayload_BusError      BusError;
        TPayload_RtosWarn      RtosWarn;
        uint8_t                RawData[BytesOfEventLogPayloadData]; // 强制联合体撑满 8 字节
    } Payload;
} TEventLogFrame;

// =========================================================================
// 4. 环形队列控制头定义 (存放在 OFS_EVENT_LOG 缓冲区的最头部)
// =========================================================================
typedef struct __attribute__((packed)) {
    volatile uint32_t Tail;     // M33 写入指针 (自增序列，绝不主动求模)
    volatile uint32_t Head;     // A35 读取指针
    uint32_t Reserve[2];        // 凑齐 16 字节，保证后续载荷绝对按 16 字节对齐
} TEventLogHeader;

// 容量精算：(16384字节 - 16字节控制头) / 16字节大信封 = 1023 条日志
#define MAX_EVENT_LOG_CNT  ( (16384U - sizeof(TEventLogHeader)) / sizeof(TEventLogFrame) )

// =========================================================================
// 5. 全局共享变量指针与 API 接口声明
// =========================================================================
extern volatile TEventLogHeader *const g_pEventLogHeader;
extern volatile TEventLogFrame  *const g_pEventLogPool;

typedef enum
{
    // 初始化阶段进程码0--49
    USER_INIT_HAL       = 0,
    USER_INIT_IDLE      = 1,
    USER_INIT_WAITPARA  = 2,
    USER_INIT_ESC       = 3,
    USER_INIT_OK        = 4,

    USER_INIT_WAIT_HW_PARA     = 5,
    USER_INIT_HW_PARA_OK       = 6,
    USER_INIT_WAIT_CTRL_PARA   = 7,
    USER_INIT_SIMULINK_PARA_OK = 8,

    // 运行阶段进程码50--99
    USER_RUN_SENSOR     = 50,
    USER_RUN_ALG        = 51,

    // 运行错误编码100--149
    USER_ERR_PARA           = 100,
    USER_ERR_SENSOR         = 101,
    USER_ERR_TASK           = 102,
    USER_ERR_HW_PARA        = 103,
    USER_ERR_SIMULINK_PARA  = 104
} EUserCode;

#if ENCODE_TABLE_EXPORT
    #define FUNC_DEF_ID(funcName)  \
    static const uint8_t s_u8LocalFuncNo = (__COUNTER__); \
    static const char *const s_szLocalFuncName __attribute__((used)) = #funcName;

    #define RUNPID_FID_GEN()       s_u8LocalFuncNo
#else
    #define FUNC_DEF_ID(funcName)  \
    static const uint8_t s_u8LocalFuncNo = ((uint8_t)__COUNTER__);

    #define RUNPID_FID_GEN()       s_u8LocalFuncNo
#endif

extern uint64_t GetM33StampTimeUs(void);

// 泛型写入底层核心函数 (static inline)
static inline void PushToEventLogStream(uint8_t frameType, const void* pPayloadData, uint32_t payloadSize)
{
    if (payloadSize > BytesOfEventLogPayloadData) return;

    TEventLogFrame frame = {0};
    frame.M33SysTick_us = GetM33StampTimeUs();
    frame.FrameType     = frameType;
    memcpy((void*)frame.Payload.RawData, pPayloadData, payloadSize);

    // FrameSeq 自动递增 (也可以直接沿用控制头部的 Tail)
    frame.FrameSeq = g_pEventLogHeader->Tail;

    uint32_t currentTail = g_pEventLogHeader->Tail;
    uint32_t currentHead = g_pEventLogHeader->Head;

    if ((currentTail - currentHead) >= MAX_EVENT_LOG_CNT) {
        frame.OverWriterFlg = 1;
    }

    uint32_t writeIdx = currentTail % MAX_EVENT_LOG_CNT;
    volatile TEventLogFrame* pDest = &g_pEventLogPool[writeIdx];

    // 底层物理搬运 (这里 Frame 是栈变量，size=24)
    SharedMemCopy32((volatile void*)pDest, &frame, sizeof(TEventLogFrame));
    // DCache 开时帧数据仍在缓存，必须 Clean 写回 DDR，否则 A35 侧 mmap 读不到 (A35 侧该宏为空操作)
    SHM_DCACHE_CLEAN(pDest, sizeof(TEventLogFrame));

    SHM_BARRIER();
    g_pEventLogHeader->Tail = currentTail + 1;
    // Tail 是 A35 消费端判断新帧的依据，同样必须 Clean 落盘后才可见
    SHM_DCACHE_CLEAN(&g_pEventLogHeader->Tail, sizeof(uint32_t));
}

// 经典 SysRunPID 轨迹记录业务包装 (MUST be macro: __LINE__ needs call-site expansion)
#define OutSysRunPID(fileNo, funcNo, userCode) do { \
    TPayload_SysRunPID payload; \
    payload.FileNo   = (fileNo); \
    payload.FuncNo   = (funcNo); \
    payload.LineNum  = (uint16_t)__LINE__; \
    payload.UserCode = (userCode); \
    payload.Reserve  = 0x0000; \
    PushToEventLogStream(LOG_TYPE_PID, &payload, sizeof(TPayload_SysRunPID)); \
} while(0)

#define OutHardFaultLog(pc, lr, xpsr, r12, r0, r1) do { \
    TPayload_HardFaultPart part1 = {(pc), (lr)}; \
    TPayload_HardFaultPart part2 = {(xpsr), (r12)}; \
    TPayload_HardFaultPart part3 = {(r0), (r1)}; \
    PushToEventLogStream(LOG_TYPE_HARDFAULT_REG1, &part1, sizeof(TPayload_HardFaultPart)); \
    PushToEventLogStream(LOG_TYPE_HARDFAULT_REG2, &part2, sizeof(TPayload_HardFaultPart)); \
    PushToEventLogStream(LOG_TYPE_HARDFAULT_REG3, &part3, sizeof(TPayload_HardFaultPart)); \
} while(0)

#define OutBusErrorLog(busId, errCode, regDump) do { \
    TPayload_BusError payload = {(busId), (errCode), (regDump)}; \
    PushToEventLogStream(LOG_TYPE_BUS_FAULT, &payload, sizeof(TPayload_BusError)); \
} while(0)

#define OutRtosWarnLog(taskId, warnType, details) do { \
    TPayload_RtosWarn payload = {(taskId), (warnType), (details)}; \
    PushToEventLogStream(LOG_TYPE_RTOS_WARN, &payload, sizeof(TPayload_RtosWarn)); \
} while(0)

#endif // ZFZK_LOG_SYS_RUN_STS_H