/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCShmCommon.h
 * 描    述 ： AFC-7 双核 SHM 公共定义 —— 全局故障上报框架（M33 → SHM → A35 → QGC）
 *            电机、接收机、IMU、ADC、CAN 等所有底层驱动复用本框架上报故障；
 *            本文件仅定义结构体 / 枚举 / 宏与写入接口，不绑定任何具体驱动。
 * 版    本 ： V1.00.261124
 *****************************************************************************/
#ifndef __AFC_SHM_COMMON_H__
#define __AFC_SHM_COMMON_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ======================= 常量（宏：全大写 + 下划线） ======================= */
#define SHM_GLOBAL_FAULT_MSG_LEN    64U   /* 故障文本最大长度 */
#define SHM_GLOBAL_FAULT_QUEUE_CNT  4U    /* 首版 4 条环形故障队列，缓存多条避免覆盖丢失 */

/* ======================= 模块 ID 枚举 ======================= */
typedef enum {
    MODULE_ID_MOTOR   = 0U,   /* 电机/舵机/电调执行器 */
    MODULE_ID_RC_RECV,        /* 遥控接收机 */
    MODULE_ID_IMU,            /* 惯导 */
    MODULE_ID_ADC,            /* 模拟量采集 */
    MODULE_ID_CAN,            /* CAN 总线 */
    MODULE_ID_OTHER           /* 其他 */
} ModuleId_t;

/* ======================= 故障编码枚举 ======================= */
typedef enum {
    FAULT_CODE_PARAM_INVALID   = 0U,   /* 参数非法 */
    FAULT_CODE_TIM_CONFLICT,           /* 定时器组硬件约束冲突 */
    FAULT_CODE_HW_NULL_HANDLE,         /* 硬件句柄为空 */
    FAULT_CODE_RATE_INVALID,           /* 速率/频率非法 */
    FAULT_CODE_TIMEOUT,                /* 超时 */
    FAULT_CODE_DATA_ERROR              /* 数据错误 */
} FaultCode_t;

/* ======================= 全局故障上报结构体 ======================= */
typedef struct {
    uint8_t  u8ModuleId;                       /* 模块 ID，区分故障来源 */
    uint8_t  u8InstanceNo;                     /* 实例号：电机通道号、IMU 编号等 */
    uint8_t  u8FaultCode;                      /* 故障编码 FaultCode_t */
    uint32_t u32FaultTick;                     /* M33 本地系统 tick */
    char     szFaultMsg[SHM_GLOBAL_FAULT_MSG_LEN];
} AFCShmGlobalFaultReport_t;

/* ======================= 全局故障写入接口 =======================
 * 仅完成 SHM 内存赋值 + 环形索引推进，无阻塞、无延时、不调用 MAVLink。
 * M33 所有底层驱动统一调用本接口；实现于 AFCShmCommon.c（M33 侧）。 */
void shmWriteGlobalFault(uint8_t u8ModuleId, uint8_t u8InstanceNo,
                         uint8_t u8FaultCode, const char *szMsg);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_SHM_COMMON_H__ */
