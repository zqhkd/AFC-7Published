/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7SharedMemMap.c
 * 版    本 ： V2.00.260816
 * 描    述 ： AFC-7 A35 侧共享内存接口层实现
 *
 *  阶段二：跨核心跳打通
 *    - mmap /dev/mem → 32KB/11 分区共享内存 (0x812F9000)
 *    - FetchM33Status 高频非阻塞提取 M33 状态, 严格遵循原子化快照时序
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <errno.h>
#include <time.h>

#include "AFC7SharedMemMap.h"
#include "../Common/AFCSHMTransfer.h"  // SHMReadData()/SHMWriteData() 无锁传输 (static inline)
#include "AFC7InitA35Para.h"  // 引入测试宏

// 共享内存设备节点
#define SHM_DEVICE_PATH   "/dev/mem"

// A35 侧 mmap 返回的共享内存虚拟基地址 (全局唯一实例)
volatile TAFC7SharedMemMap* g_pShmBase = NULL;

// 单调时钟微秒 (与 SHM 广义时统约定一致，避免 wall-clock 跳变)
static uint64_t ShmMonotonicUs(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

// =========================================================================
// 分区1 系统参数基础填充 (A35 → M33)
//   分区1 为单帧原子快照 (header + payload)，故以完整载荷经 SHMWriteData
//   一次性落盘，保证信封帧头寻址正确、FrameSeq/LatchFlag 完整。
// =========================================================================
bool AFC7InitSysParamsToShm(void)
{
    if (!g_pShmBase) {
        return false;
    }

    TSHMSysStatePayload payload;
    memset(&payload, 0, sizeof(payload));

    payload.sysState.systemRunMode  = 0;                 // 0 = 实飞 (默认)
    payload.sysState.isA35Ready     = 1;                 // A35 就绪
    payload.sysState.globalBootTick = 0;
    payload.sysParams.u16ProductId          = AFC7_PRODUCT_ID;     // 0x0701 = AFC-7
    payload.sysParams.u8BoardToBodyRotation = AFC7_ROTATION_NONE;  // ROTATION_NONE（全板唯一板→体旋转）
    payload.sysParams.u8RcProtocol          = AFC7_RC_PROTO_SBUS;  // 缺省 SBUS（afc7Config.json 下发前）
    payload.sysParams.u32RunKey             = 0U;                  // 缺省运行密钥 0（未授权）
    payload.sysParams.u16UavId              = 0U;                  // 缺省 UAV ID 0

    // 载荷首地址 = payload (帧头紧邻其前 16 字节)，经 SHMWriteData 落盘 Device Memory
    volatile void* pPayload = (volatile void*)&g_pShmBase->sysStatePart.payload;
    SHMWriteData(pPayload, &payload, sizeof(payload), ShmMonotonicUs());
    return true;
}

// =========================================================================
// 分区1 系统参数更新 (A35 → M33)
//   QGC 修改方向参数后回写分区1；A35 独占写分区1，sysState 直接回读当前值
//   保持不破坏 (uint32 四字节对齐读取)。
// =========================================================================
bool AFC7UpdateSysParamsToShm(const T_SHM_SysParams* pParams)
{
    if (!g_pShmBase || !pParams) {
        return false;
    }

    TSHMSysStatePayload payload;
    memset(&payload, 0, sizeof(payload));

    payload.sysState.systemRunMode  = g_pShmBase->sysStatePart.payload.sysState.systemRunMode;
    payload.sysState.isA35Ready     = g_pShmBase->sysStatePart.payload.sysState.isA35Ready;
    payload.sysState.globalBootTick = g_pShmBase->sysStatePart.payload.sysState.globalBootTick;
    payload.sysParams.u16ProductId          = pParams->u16ProductId;
    payload.sysParams.u8BoardToBodyRotation = pParams->u8BoardToBodyRotation;
    payload.sysParams.u8RcProtocol          = pParams->u8RcProtocol;
    payload.sysParams.u32RunKey             = pParams->u32RunKey;
    payload.sysParams.u16UavId              = pParams->u16UavId;
    // u8Align 已由 memset 清零
    /* 分区1 载荷已扩展含 motorCfg：保持现有电机配置不变（A35 独占写，整块读回保留）
       —— 经 SharedMemCopy32 4 字节对齐搬运，防 Device Memory 非 8 字节对齐访问触发 SIGBUS */
    SharedMemCopy32((volatile void*)&payload.motorCfg,
                    (const volatile void*)&g_pShmBase->sysStatePart.payload.motorCfg,
                    sizeof(payload.motorCfg));
    /* 保持 RC 通道校准不变（分区1 已扩展含 rcCalib；memset 已清零，须整块读回保留，
       否则改 SENS_BOARD_ROT/遥控协议会冲掉 QGC 遥控器校准结果） */
    SharedMemCopy32((volatile void*)&payload.rcCalib,
                    (const volatile void*)&g_pShmBase->sysStatePart.payload.rcCalib,
                    sizeof(payload.rcCalib));

    volatile void* pPayload = (volatile void*)&g_pShmBase->sysStatePart.payload;
    SHMWriteData(pPayload, &payload, sizeof(payload), ShmMonotonicUs());
    return true;
}

// =========================================================================
// 分区1 机架电机配置更新 (A35 → M33)
//   A35 从文件系统加载并持久化 UAV 机架参数后调用：保持 sysState/sysParams 不变，
//   只更新 motorCfg。M33 侧 initMotorFromShm 按 u32Version 变化遍历重初始化。
// =========================================================================
bool AFC7UpdateMotorCfgToShm(const TSHMMotorCfg* pCfg)
{
    if (!g_pShmBase || !pCfg) {
        return false;
    }

    TSHMSysStatePayload payload;
    memset(&payload, 0, sizeof(payload));

    /* 保持 sysState / sysParams 不变 */
    payload.sysState.systemRunMode  = g_pShmBase->sysStatePart.payload.sysState.systemRunMode;
    payload.sysState.isA35Ready     = g_pShmBase->sysStatePart.payload.sysState.isA35Ready;
    payload.sysState.globalBootTick = g_pShmBase->sysStatePart.payload.sysState.globalBootTick;
    /* sysParams 位于分区偏移 28 (header16+sysState12)，非 8 字节对齐，raw memcpy 会做
       8 字节宽 load → Device Memory 上 SIGBUS；必须走 SharedMemCopy32 字长搬运 */
    SharedMemCopy32((volatile void*)&payload.sysParams,
                    (const volatile void*)&g_pShmBase->sysStatePart.payload.sysParams,
                    sizeof(payload.sysParams));

    /* 更新机架电机配置（编号→物理通道+协议+脉宽） */
    payload.motorCfg = *pCfg;
    /* 保持 RC 通道校准不变（memset 已清零，须整块读回保留，避免改电机配置冲掉 RC 校准） */
    SharedMemCopy32((volatile void*)&payload.rcCalib,
                    (const volatile void*)&g_pShmBase->sysStatePart.payload.rcCalib,
                    sizeof(payload.rcCalib));

    volatile void* pPayload = (volatile void*)&g_pShmBase->sysStatePart.payload;
    SHMWriteData(pPayload, &payload, sizeof(payload), ShmMonotonicUs());
    return true;
}

// =========================================================================
// 分区1 RC 通道校准 (A35 → M33)
//   QGC 遥控器校准页下发 RC1~RC8 MIN/TRIM/MAX/DZ/REVERSED，经 PARAM_SET 更新 RAM 主拷贝，
//   再由 AFC7UpdateRcCalibToShm 回写分区1 payload.rcCalib；M33 侧 RcCalibrateUs 逐通道应用。
//   缺省恒等（min=1000/trim=1500/max=2000/dz=0/rev=0），未校准时行为与旧版一致。
// =========================================================================
void AFC7InitRcCalibDefaults(TRcCalib* pCalib)
{
    if (pCalib == NULL) {
        return;
    }
    memset(pCalib, 0, sizeof(*pCalib));
    for (uint8_t i = 0; i < 8U; i++) {
        pCalib->ch[i].u16MinUs   = 1000U;
        pCalib->ch[i].u16TrimUs  = 1500U;
        pCalib->ch[i].u16MaxUs   = 2000U;
        pCalib->ch[i].u16DzUs    = 0U;
        pCalib->ch[i].u8Reversed = 0U;
    }
}

bool AFC7UpdateRcCalibToShm(const TRcCalib* pCalib)
{
    if (!g_pShmBase || !pCalib) {
        return false;
    }

    TSHMSysStatePayload payload;
    memset(&payload, 0, sizeof(payload));

    /* 保持 sysState / sysParams / motorCfg 不变 */
    payload.sysState.systemRunMode  = g_pShmBase->sysStatePart.payload.sysState.systemRunMode;
    payload.sysState.isA35Ready     = g_pShmBase->sysStatePart.payload.sysState.isA35Ready;
    payload.sysState.globalBootTick = g_pShmBase->sysStatePart.payload.sysState.globalBootTick;
    SharedMemCopy32((volatile void*)&payload.sysParams,
                    (const volatile void*)&g_pShmBase->sysStatePart.payload.sysParams,
                    sizeof(payload.sysParams));
    SharedMemCopy32((volatile void*)&payload.motorCfg,
                    (const volatile void*)&g_pShmBase->sysStatePart.payload.motorCfg,
                    sizeof(payload.motorCfg));

    /* 更新 RC 通道校准（rcCalib 位于 payload 内 8 字节对齐，直接赋值安全） */
    payload.rcCalib = *pCalib;

    volatile void* pPayload = (volatile void*)&g_pShmBase->sysStatePart.payload;
    SHMWriteData(pPayload, &payload, sizeof(payload), ShmMonotonicUs());
    return true;
}

// =========================================================================
// 分区1 机架电机配置默认填充 (A35 → M33)
//   启动期写入缺省 QuadX 机架（4 电机 PWM 50Hz 1000~2000us），供 M33 initMotorFromShm
//   完成「编号 → 物理通道」遍历初始化。QGC 修改机架参数后经 AFC7UpdateMotorCfgToShm 覆盖。
// =========================================================================
void AFC7InitMotorCfgDefaults(TSHMMotorCfg* pCfg)
{
    if (pCfg == NULL) {
        return;
    }
    memset(pCfg, 0, sizeof(*pCfg));
    pCfg->u32Version   = 1U;
    pCfg->u8MotorCount = AFC7_MOTOR_NUM_MAX;   /* 板级固定 12 路 PWM，恒为 12 */

    /* 主电机1-4(物理通道0~3) → DShot300，缺省 QuadX 电机 M1~M4 */
    for (uint8_t i = 0; i < 4U; i++) {
        pCfg->motor[i].u8PhysCh = i;
        pCfg->motor[i].u8Proto  = AFC_MOTOR_DSHOT300;
        pCfg->motor[i].u8Motor  = (uint8_t)(i + 1U);   /* M1~M4 */
    }
    /* 辅电机5-8(物理通道4~7) → DShot300，缺省未使用（六/八旋翼扩展时经 QGC 改 M5~M8） */
    for (uint8_t i = 4U; i < 8U; i++) {
        pCfg->motor[i].u8PhysCh = i;
        pCfg->motor[i].u8Proto  = AFC_MOTOR_DSHOT300;
        pCfg->motor[i].u8Motor  = AFC7_CH_UNUSED;
    }
    /* PWM9-12(物理通道8~11) → 自定义 PWM 舵机 50Hz 1000~2000us，缺省 S1~S4 */
    for (uint8_t i = 8U; i < 12U; i++) {
        pCfg->motor[i].u8PhysCh  = i;
        pCfg->motor[i].u8Proto   = AFC_SERVO_PWM_CUSTOM;   /* 舵机型（bIsServo=true，量纲[-1,+1]） */
        pCfg->motor[i].u16MinUs  = 1000U;
        pCfg->motor[i].u16MaxUs  = 2000U;
        pCfg->motor[i].u16FreqHz = 50U;   /* 50Hz 刷新 */
        pCfg->motor[i].u8Motor   = (uint8_t)(AFC7_CH_SERVO_MIN + (i - 8U));   /* S1~S4 = 9~12 */
    }
}

bool AFC7InitMotorCfgToShm(void)
{
    if (!g_pShmBase) {
        return false;
    }
    TSHMMotorCfg cfg;
    AFC7InitMotorCfgDefaults(&cfg);
    return AFC7UpdateMotorCfgToShm(&cfg);
}

// =========================================================================
// 初始化: mmap /dev/mem → g_pShmBase
// =========================================================================
bool AFC7SharedMemMap_Init(void)
{
    printf("[AFC7-SHM] mmap 共享内存 (phys=0x%08X, size=%u bytes)...\n",
           SHM_BASE_ADDR, (unsigned int)SHM_TOTAL_SIZE);

    int fd = open(SHM_DEVICE_PATH, O_RDWR | O_SYNC);
    if (fd < 0) {
        fprintf(stderr, "[AFC7-SHM] 错误: 无法打开 %s (errno=%d)\n", SHM_DEVICE_PATH, errno);
        return false;
    }

    void* p = mmap(NULL, SHM_TOTAL_SIZE, PROT_READ | PROT_WRITE,
                   MAP_SHARED, fd, SHM_BASE_ADDR);
    close(fd);

    if (p == MAP_FAILED) {
        fprintf(stderr, "[AFC7-SHM] 错误: mmap 失败 (errno=%d)\n", errno);
        return false;
    }

    g_pShmBase = (volatile TAFC7SharedMemMap*)p;

    // InjectTestData2A35(g_pShmBase);   // 允许强行注入测试数据

    // 分区1 系统参数基础填充：写入默认 IMU 旋转 (ROTATION_NONE) + 产品 ID (0x0701)
    AFC7InitSysParamsToShm();
    // 分区1 机架电机配置默认填充：缺省 QuadX（QGC 机架参数后续覆盖）
    AFC7InitMotorCfgToShm();

    printf("[AFC7-SHM] 共享内存映射成功: virt=%p, phys=0x%08X\n", p, SHM_BASE_ADDR);
    return true;
}

// =========================================================================
// 高频非阻塞提取 M33 状态 (原子化快照时序, 对应第4章设计)
// =========================================================================
bool FetchM33Status(TM33StatusStru* pOutStatus)
{
    if (!g_pShmBase || !pOutStatus) {
        return false;
    }

    // 直接定位到分区 2 的载荷首地址
    volatile void* pPayload = (volatile void*)&g_pShmBase->m33StatusPart.m33Status;
    TEnvelopeHeader headerOut;

    // 直接调用已经封装好的无锁安全读函数
    return SHMReadData(&headerOut, pOutStatus, pPayload, sizeof(TM33StatusStru));
}

// =========================================================================
// 获取M33侧的GPS数据
// =========================================================================
bool FetchGpsData(TGpsData* pOutGps)
{
    if (!g_pShmBase || !pOutGps) {
        return false;
    }

    // 定位到分区 3 中 GPS 子通道的载荷首地址 (sGps.data)
    volatile void* pPayload = (volatile void*)&g_pShmBase->sensPart.sGps.data;
    TEnvelopeHeader headerOut;

    // 非阻塞安全读取
    if (SHMReadData(&headerOut, pOutGps, pPayload, sizeof(TGpsData))) {
        // 校验：仅要求「GPS 有数据输出」(时间有效标志非 0)。定位状态 iFixStatus 不再门控——
        // 无定位(NO_FIX)也要上行 GPS_RAW_INT，让 QGC 显示卫星数/质量等部分信息；只有当 GPS
        // 未安装/损坏/无任何帧输出(u8TimeValidFlag==0)时才整条消失。
        return (pOutGps->u8TimeValidFlag != 0);
    }

    return false;
}

// =========================================================================
// 获取 M33 侧分区3 GPS 逐星数据 (卫星星空图，仅地面测试使能后 M33 才 1Hz 推流)
// =========================================================================
bool FetchGpsSatData(TGpsSatDataShm* pOutSat)
{
    if (!g_pShmBase || !pOutSat) {
        return false;
    }

    // 定位到分区 3 中 GPS 逐星子通道的载荷首地址 (sGpsSat.data)
    volatile void* pPayload = (volatile void*)&g_pShmBase->sensPart.sGpsSat.data;
    TEnvelopeHeader headerOut;

    // 非阻塞安全读取：未使能/未推流时 LatchFlag 未锁存，返回 false
    if (SHMReadData(&headerOut, pOutSat, pPayload, sizeof(TGpsSatDataShm))) {
        return (pOutSat->u8NumSats > 0U);
    }
    return false;
}

// =========================================================================
// 获取 M33 侧分区3 光流/测距数据 (MTF02，仅地面测试使能后 M33 才 20Hz 推流)
// =========================================================================
bool FetchOptFlowData(TOptFlowData* pOutFlow)
{
    if (!g_pShmBase || !pOutFlow) {
        return false;
    }

    // 定位到分区 3 中光流/测距子通道的载荷首地址 (sOptFlow.data)
    volatile void* pPayload = (volatile void*)&g_pShmBase->sensPart.sOptFlow.data;
    TEnvelopeHeader headerOut;

    // 非阻塞安全读取：未使能/未推流时 LatchFlag 未锁存，返回 false
    return SHMReadData(&headerOut, pOutFlow, pPayload, sizeof(TOptFlowData));
}

// =========================================================================
// 获取 M33 侧分区3 磁力计 IST8310 数据 (非阻塞安全快照)
// =========================================================================
bool FetchMagData(TMagData* pOutMag)
{
    if (!g_pShmBase || !pOutMag) {
        return false;
    }

    // 定位到分区 3 中磁力计子通道的载荷首地址 (sIST8310.data)
    volatile void* pPayload = (volatile void*)&g_pShmBase->sensPart.sIST8310.data;
    TEnvelopeHeader headerOut;

    // 非阻塞安全读取：M33 未推流 (WHOAMI 失败/未锁存) 时 LatchFlag 未锁存，返回 false
    return SHMReadData(&headerOut, pOutMag, pPayload, sizeof(TMagData));
}

// =========================================================================
// 获取 M33 侧分区3 气压计 DPS310 数据 (非阻塞安全快照)
// =========================================================================
bool FetchBaroData(TBaroData* pOutBaro)
{
    if (!g_pShmBase || !pOutBaro) {
        return false;
    }

    // 定位到分区 3 中气压计子通道的载荷首地址 (sDPS310.data)
    volatile void* pPayload = (volatile void*)&g_pShmBase->sensPart.sDPS310.data;
    TEnvelopeHeader headerOut;

    // 非阻塞安全读取
    return SHMReadData(&headerOut, pOutBaro, pPayload, sizeof(TBaroData));
}