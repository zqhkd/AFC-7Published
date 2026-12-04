/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：IST8310.h
 * 描    述 ：AFC-7 磁力计 IST8310 驱动接口
 *           基于 STM32 HAL 硬件 I2C，寄存器序列严格对齐 AFC-6 成熟量产代码，
 *           对接 Common/ 分区3 权威契约 (sensPart.sIST8310)。
 * 版    本 ：V7.02.261116
 *
 * 【迁移说明】
 *   由 AFC-6 旧版软件模拟 I2C 版本迁移而来，传输层升级为 HAL 硬件 I2C
 *   (hi2c2, 7位地址 0x0C)；坐标对齐弃用 iXYZDir 板级 if/else，统一走
 *   AFC7BoardConfig.h 的 IST8310_ALIGN_MATRIX + ImuAlignRaw()，
 *   数据经 SHMWriteData 无锁推入 SHM 分区3 sensPart.sIST8310。
 *****************************************************************************/
#ifndef __IST8310_H__
#define __IST8310_H__

#include <stdint.h>
#include <stdbool.h>

#include "AFCSHMTypes.h"   /* TMagData —— 供 IST8310_GetLastData 零拷贝接口返回 */

/* 驱动可用标志：initIST8310() 上电自检 (WHOAMI==0x10) 成功后被置位 */
extern bool g_bUsedOfIST8310;

/* 上电自检 + 寄存器配置（均值/脉冲模式/单次测量），成功返回 true */
bool initIST8310(void);

/* 读取一帧（XYZ 6 字节），芯片系→机体系对齐，量纲换算 uT，盖时标并推入 SHM 分区3 */
bool IST8310_ReadData(void);

/* Simulink 模型兼容通道读取：
 *   0   —— 采集时刻飞控时标 (us)
 *   1~3 —— 磁力计 x/y/z (uT)
 *   4   —— 航向角 (deg)
 */
double getIST8310Data(uint8_t iChannel);

/* 获取最近一帧完整磁力计数据 (只读指针，供姿态融合层零拷贝引用) */
const TMagData* IST8310_GetLastData(void);

#endif /* __IST8310_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
