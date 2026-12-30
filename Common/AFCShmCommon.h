/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCShmCommon.h
 * 描    述 ： AFC-7 双核 SHM 公共定义 —— 全局故障上报框架（M33 → SHM → A35 → QGC）
 *            电机、接收机、IMU、ADC、CAN 等所有底层驱动复用本框架上报故障；
 *            本文件仅定义结构体 / 接口，不绑定任何具体驱动。
 * 版    本 ： V2.00.261227（故障码升级为 32-bit，见 AFCSHMHealth.h）
 *****************************************************************************/
#ifndef __AFC_SHM_COMMON_H__
#define __AFC_SHM_COMMON_H__

#include <stdint.h>
#include "AFCSHMHealth.h"   /* AFC_FAULT_* 32-bit 故障码契约 */

#ifdef __cplusplus
extern "C" {
#endif

/* ======================= 常量（宏：全大写 + 下划线） ======================= */
#define SHM_GLOBAL_FAULT_MSG_LEN    64U   /* 故障文本最大长度 */
#define SHM_GLOBAL_FAULT_QUEUE_CNT  4U    /* 首版 4 条环形故障队列，缓存多条避免覆盖丢失 */

/* ======================= 全局故障上报结构体 ======================= */
typedef struct {
    uint32_t u32FaultCode;   /* 32-bit 故障码 [31:24]分段 [23:16]通道 [15:0]类型（见 AFCSHMHealth.h） */
    uint32_t u32FaultTick;   /* M33 本地系统 tick */
    char     szFaultMsg[SHM_GLOBAL_FAULT_MSG_LEN];
} AFCShmGlobalFaultReport_t;  /* 4+4+64 = 72B */

/* ======================= 全局故障写入接口 =======================
 * 仅完成 SHM 内存赋值 + 环形索引推进，无阻塞、无延时、不调用 MAVLink。
 * M33 所有底层驱动统一调用本接口；实现于 AFCShmCommon.c（M33 侧）。
 * u32FaultCode 用 AFC_FAULT(seg, ch, type) 组装。 */
void shmWriteGlobalFault(uint32_t u32FaultCode, const char *szMsg);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_SHM_COMMON_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
