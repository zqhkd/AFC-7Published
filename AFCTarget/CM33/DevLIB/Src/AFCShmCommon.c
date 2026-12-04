/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCShmCommon.c
 * 描    述 ： AFC-7 双核 SHM 全局故障上报实现（M33 侧写入）
 *            仅完成 SHM 内存赋值 + 环形索引推进，无阻塞、无延时、不调用 MAVLink。
 *            所有底层驱动（电机/接收机/IMU/ADC/CAN）统一调用 shmWriteGlobalFault。
 * 版    本 ： V1.00.261124
 *****************************************************************************/
#include "AFCShmCommon.h"
#include "AFCSHMComm.h"   /* gp_AFC7ShmMap + TAFC7SharedMemMap */
#include <stddef.h>

extern uint64_t GetM33StampTimeUs(void);   /* 定义于 AFCTask.c（DWT 硬时标） */

void shmWriteGlobalFault(uint8_t u8ModuleId, uint8_t u8InstanceNo,
                         uint8_t u8FaultCode, const char *szMsg)
{
    if (gp_AFC7ShmMap == NULL) {
        return;   /* SHM 未映射，静默丢弃（不阻塞、不延时） */
    }

    /* SHM 全局故障队列位于 8 字节对齐的固定偏移，成员对齐实际成立；编译器因外层
     * TAFC7SharedMemMap 为 packed 而误报 address-of-packed-member，此处定向消除。 */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
    volatile AFCShmGlobalFaultReport_t *queue =
        gp_AFC7ShmMap->globalFaultPart.shmGlobalFaultQueue;
#pragma GCC diagnostic pop
    uint8_t wr = gp_AFC7ShmMap->globalFaultPart.u8FaultQueueWrIdx;

    volatile AFCShmGlobalFaultReport_t *slot = &queue[wr];
    slot->u8ModuleId   = u8ModuleId;
    slot->u8InstanceNo = u8InstanceNo;
    slot->u8FaultCode  = u8FaultCode;
    slot->u32FaultTick = (uint32_t)GetM33StampTimeUs();

    /* 拷贝文本，保证末尾 '\0'（最大 SHM_GLOBAL_FAULT_MSG_LEN-1 个有效字符） */
    uint32_t n = 0U;
    if (szMsg != NULL) {
        while ((n < (SHM_GLOBAL_FAULT_MSG_LEN - 1U)) && (szMsg[n] != '\0')) {
            slot->szFaultMsg[n] = szMsg[n];
            n++;
        }
    }
    slot->szFaultMsg[n] = '\0';

    /* 环形写索引推进 */
    wr = (uint8_t)((wr + 1U) % SHM_GLOBAL_FAULT_QUEUE_CNT);
    gp_AFC7ShmMap->globalFaultPart.u8FaultQueueWrIdx = wr;
}
