/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCSHMPartition.c
 * 描    述 ：AFC-7 双核共享内存 12 分区 — 唯一锚点定义 + 尺寸强校验
 *            + M33 状态区无锁上行 + 事件日志环形区 (分区11)
 * 版    本 ：V7.02.260903
 *****************************************************************************/
#include "AFCSHMComm.h"
#include "LogSysRunSts.h"  // TEventLogHeader / TEventLogFrame 定义
#include "cmsis_os2.h"    // osThreadNew / osDelay

/* =========================================================================
 * 全局唯一寻址锚点定义 (Single Source of Truth)
 *   物理基址 0x812F9000（= 0x812F8000 + 0x1000）。
 *   ⚠️ 0x812F8000 起 140 字节为 remoteproc 的 .resource_table，AFC7 分区必须
 *   后移避开它，否则分区1/2/3 会被资源表踩掉。分区内部偏移不变，仅整体平移。
 * ========================================================================= */
volatile TAFC7SharedMemMap* const gp_AFC7ShmMap =
    (volatile TAFC7SharedMemMap*)0x812F9000U;

/* 事件日志环形区全局指针 (分区11 logRunStsPart.rawBuffer)
 * 控制头 16B 置于区首，其后为 1023 条 16B 大信封帧池。 */
volatile TEventLogHeader *const g_pEventLogHeader =
    (TEventLogHeader *)(gp_AFC7ShmMap->logRunStsPart.rawBuffer);
volatile TEventLogFrame  *const g_pEventLogPool   =
    (TEventLogFrame *)(gp_AFC7ShmMap->logRunStsPart.rawBuffer + sizeof(TEventLogHeader));

void CheckShmPartitionSizes(void)
{
    /* 全部分区尺寸 / 8 字节对齐约束已由 AFCSHMPartition.h 编译期 _Static_assert
     * 锁死。此处不再保留任何运行时 printf (飞控废指令)，仅作符号存在锚点。 */
}

void UpdateM33StatusToShm(const TM33StatusStru *pStatus)
{
    /* 分区2 上行：统一走 SHMWriteData 无锁单帧原子快照，
     * 广义时统时标取 m33LocalTimeUs，LatchFlag 由传输层自旋锁管理。 */
    SHMWriteData((volatile void*)&gp_AFC7ShmMap->m33StatusPart.m33Status,
                 (const void*)pStatus,
                 sizeof(TM33StatusStru),
                 pStatus->m33LocalTimeUs);
}

/* ---- 心跳测试态：构造模拟无人机状态，50Hz 泵入分区2 ---- */
static TM33StatusStru s_testM33Status = {0};

static void AFCSHMM33HeartbeatTask(void *argument)
{
    (void)argument;

    for (;;) {
        osDelay(20); /* 50Hz 周期 */

        s_testM33Status.isM33Ready = 1;
        s_testM33Status.m33LocalTimeUs += 20000U;
        s_testM33Status.fBattVoltageV = 24.5f;
        s_testM33Status.fBattCurrentA = 1.2f;
        s_testM33Status.sysHealthStatus.bits.bSystemInitSts = 1;
        s_testM33Status.sysHealthStatus.bits.bArmedEnable  = 1;

        UpdateM33StatusToShm(&s_testM33Status);
    }
}

void AFCSHMM33HeartbeatInit(void)
{
    const osThreadAttr_t attr = {
        .name       = "ShmHeartbeat",
        .stack_size = 512 * 4,
        .priority   = (osPriority_t)osPriorityNormal,
    };
    osThreadNew(AFCSHMM33HeartbeatTask, NULL, &attr);
}