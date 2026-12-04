/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：DPS310.h
 * 描    述 ：AFC-7 气压计 DPS310 驱动接口
 *           基于 STM32 HAL 硬件 SPI4 (CS1)，寄存器序列/标定/高度换算严格对齐
 *           AFC-6 成熟量产代码，对接 Common/ 分区3 权威契约 (sensPart.sDPS310)。
 * 版    本 ：V7.02.261116
 *
 * 【迁移说明】
 *   由 AFC-6 旧版软件模拟 SPI 版本迁移而来，传输层升级为 HAL 硬件 SPI4；
 *   与备惯导 ICM20602 共用 SPI4，二者片选互斥，读数据期间关中断防总线冲突。
 *****************************************************************************/
#ifndef __DPS310_H__
#define __DPS310_H__

#include <stdint.h>
#include <stdbool.h>

#include "AFCSHMTypes.h"   /* TBaroData —— 供 DPS310_GetLastData 零拷贝接口返回 */

/* 驱动可用标志：initDPS310() 上电自检 (PID==0x10) 成功后被置位 */
extern bool g_bUsedOfDPS310;

/* 上电自检 + 读标定系数 + 寄存器配置（32Hz/16x 过采样，连续模式），成功返回 true */
bool initDPS310(void);

/* 读取一帧（压力+温度），计算气压高度，盖时标并推入 SHM 分区3 */
bool DPS310_ReadData(void);

/* Simulink 模型兼容通道读取：
 *   0   —— 采集时刻飞控时标 (us)
 *   1   —— 气压 (Pa)
 *   2   —— 相对基准气压高度 (m)
 *   3   —— 温度 (°C)
 */
double getDPS310Data(uint8_t iChannel);

/* 获取最近一帧完整气压计数据 (只读指针，供高度融合层零拷贝引用) */
const TBaroData* DPS310_GetLastData(void);

/* 高度基准复位标志：true 时每次读数把基准气压向当前值缓慢逼近 (低通混合) */
void resetDPS310(bool bflg);

#endif /* __DPS310_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
