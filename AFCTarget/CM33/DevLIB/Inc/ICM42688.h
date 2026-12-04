/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：ICM42688.h
 * 描    述 ：AFC-7 主惯导 ICM42688 驱动接口
 *           基于 STM32 HAL 硬件 SPI + DMA 突发读，对接 Common/ 分区3 权威契约。
 * 版    本 ：V7.02.260904
 *
 * 【迁移说明】
 *   由 AFC-6 软件模拟 SPI 版本迁移而来，寄存器序列复用 AFC-5/6 成熟量产代码，
 *   传输层升级为硬件 SPI 突发读，数据经 SHMWriteData 无锁推入 SHM 分区3。
 *****************************************************************************/
#ifndef __ICM42688_H__
#define __ICM42688_H__

#include <stdint.h>
#include <stdbool.h>

#include "AFCSHMTypes.h"   /* TImuData —— 供 ICM42688_GetLastData 零拷贝接口返回 */

// 1. 在 ICM42688.h 中补充结构体定义（如果还没定义的话）
typedef struct {
    uint8_t gyroRange;
    uint8_t accRange;
    uint8_t odr;
} ICM42688_Config_t;

// 2. 修正头文件中的函数声明，使其与 .c 文件一致
extern ICM42688_Config_t g_imuCfg;

/* 驱动可用标志：initICM42688() 上电自检 (WHOAMI==0x47) 成功后被置位 */
extern bool g_bUsedOfICM42688;


/* 上电自检 + 寄存器配置（量程/ODR/滤波器），成功返回 true */
bool initICM42688(const ICM42688_Config_t *config);

/* 读取一帧（温度+加计+陀螺 14B 突发），盖高精度时标并推入 SHM 分区3 */
bool ICM42688_ReadData(void);

/* Simulink 模型兼容通道读取：
 *   0   —— 采集时刻飞控时标 (us)
 *   1~3 —— 陀螺仪 x/y/z (rad/s)
 *   4~6 —— 加计   x/y/z (m/s^2)
 *   7   —— 温度 (°C)
 */
double getICM42688Data(uint8_t iChannel);

/* 获取最近一帧完整 IMU 数据 (只读指针，供双余度仲裁层零拷贝引用) */
const TImuData* ICM42688_GetLastData(void);

/* 原始 ADC 计数 → 滤波后浮点物理值 (HIL 仿真注入与实飞共用同一换算链，位级保真)。
 * 仅换算传感器物理量，不负责时标。 */
void ICM42688_ConvertRawToFiltered(const TRawImuData *pRaw, TImuData *pImu);

#endif /* __ICM42688_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/