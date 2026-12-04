/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：ICM20602.h
 * 描    述 ：AFC-7 备惯导 ICM20602 驱动接口
 *           基于 STM32 HAL 硬件 SPI 突发读，对接 Common/ 分区3 权威契约。
 * 版    本 ：V7.02.260904
 *
 * 【迁移说明】
 *   由 AFC-5/6 旧版软件模拟 SPI 版本迁移而来，寄存器序列严格对齐
 *   ICM-20602 官方数据手册，传输层升级为硬件 SPI 14 字节突发读，
 *   数据经 SHMWriteData 无锁推入 SHM 分区3 sensPart.sICM20602。
 *****************************************************************************/
#ifndef __ICM20602_H__
#define __ICM20602_H__

#include <stdint.h>
#include <stdbool.h>

#include "AFCSHMTypes.h"   /* TImuData —— 供 ICM20602_GetLastData 零拷贝接口返回 */

/* ======================= 量程可配置项取值约定 ======================= */
/* gyroFsr —— 陀螺量程 (dps)，映射 GYRO_CONFIG[4:3] FS_SEL */
#define ICM20602_GYRO_FSR_250DPS   250U
#define ICM20602_GYRO_FSR_500DPS   500U
#define ICM20602_GYRO_FSR_1000DPS  1000U
#define ICM20602_GYRO_FSR_2000DPS  2000U

/* accelFsr —— 加计量程 (g)，映射 ACCEL_CONFIG[4:3] AFS_SEL */
#define ICM20602_ACCEL_FSR_2G      2U
#define ICM20602_ACCEL_FSR_4G      4U
#define ICM20602_ACCEL_FSR_8G      8U
#define ICM20602_ACCEL_FSR_16G     16U

/* 严格对齐 ICM-20602 官方数据手册的可配置项：
 *   gyroFsr   —— 陀螺量程 (dps)，合法值 250/500/1000/2000
 *   accelFsr  —— 加计量程 (g)，合法值 2/4/8/16
 *   smplrtDiv —— SMPLRT_DIV 寄存器原值 (0~255)，
 *                输出率 = 内部采样率 / (1 + smplrtDiv)
 *   dlpfCfg   —— 数字低通 DLPF 档位 (0~6)，
 *                同时写入 CONFIG[2:0] 与 ACCEL_CONFIG2[2:0]
 */
typedef struct {
    uint16_t gyroFsr;
    uint16_t accelFsr;
    uint8_t  smplrtDiv;
    uint8_t  dlpfCfg;
} ICM20602_Config_t;

extern ICM20602_Config_t g_imu2Cfg;

/* 驱动可用标志：initICM20602() 上电自检 (WHOAMI==0x12) 成功后被置位 */
extern bool g_bUsedOfICM20602;

/* 上电自检 + 寄存器配置（量程/分频/DLPF），成功返回 true */
bool initICM20602(const ICM20602_Config_t *config);

/* 读取一帧（加计+温度+陀螺 14B 突发），盖高精度时标并推入 SHM 分区3 */
bool ICM20602_ReadData(void);

/* Simulink 模型兼容通道读取：
 *   0   —— 采集时刻飞控时标 (us)
 *   1~3 —— 陀螺仪 x/y/z (rad/s)
 *   4~6 —— 加计   x/y/z (m/s^2)
 *   7   —— 温度 (°C)
 */
double getICM20602Data(uint8_t iChannel);

/* 获取最近一帧完整 IMU 数据 (只读指针，供双余度仲裁层零拷贝引用) */
const TImuData* ICM20602_GetLastData(void);

/* 原始 ADC 计数 → 滤波后浮点物理值 (HIL 仿真注入与实飞共用同一换算链，位级保真)。
 * 仅换算传感器物理量，不负责时标。 */
void ICM20602_ConvertRawToFiltered(const TRawImuData *pRaw, TImuData *pImu);

#endif /* __ICM20602_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/