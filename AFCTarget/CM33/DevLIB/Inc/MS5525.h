/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MS5525.h
 * 描    述 ： AFC-7 空速计 MS5525（I2C 变体，压差传感器）驱动接口。
 *            数据语义自 AFC-6 `MS5525_get_diff_pressure_temp()` 保留（差压 Pa + 温度 ℃），
 *            但【核心实现】由「阻塞式单次读取」改造为「非阻塞状态机」，对齐 PX4/Betaflight。
 * 版    本 ： V1.01.261204
 *
 * ============================ 问题分析（PX4/Betaflight vs AFC-6） ============================
 * 【PX4 做法】src/drivers/differential_pressure/ms5525/：
 *   采用 work queue + 状态机：measure() 只发一次 I2C「开始转换」命令即返回，转换延时由
 *   调度器 ScheduleDelayed 承担（不阻塞）；collect() 到点后再读 3B ADC 结果。I2C 为硬件
 *   控制器 + 明确超时，绝不忙等。
 * 【Betaflight 做法】drivers/barometer/ms5525（及 ms5611）：
 *   状态机逐拍推进：每次 baroRead 只做【一次】I2C 事务（发转换命令 或 读结果），立即返回；
 *   「等待转换完成(~1ms)」由固定轮询周期（如 100Hz）自然跨越，驱动内无任何 delay。
 * 【AFC-6 问题】Ms5525I2C.c 的 MS5525_get_diff_pressure_temp() 是【单次阻塞调用】：
 *   reset + 读 8 条 PROM + 起 D1 + HAL_Delay(1~3ms) + 读 D1 + 起 D2 + HAL_Delay(1~3ms) +
 *   读 D2 + 计算，一路阻塞 ~10~15ms；且用【软件位带 I2C】的 iic_wait_ack() 忙等（最多 250
 *   次、无硬件超时），HAL_Delay 依赖 SysTick、进不了中断/高优先级任务。AFC-6 的解法是
 *   「把它挪到主循环线程」——绕开了阻塞，但把慢 I/O 塞进非确定上下文，无法在 AFC-7 的
 *   分层任务框架下正确复用。
 * 【AFC-7 改造】保留「读差压+温度」语义，核心改为：① 硬件 I2C（带超时，非软件位带）；
 *   ② 非阻塞状态机，MS5525_Update() 每次只做一次 I2C 事务即返回，由 50Hz 慢环轮询推进，
 *   绝不阻塞实时时序。
 *
 * ⚠️ 集成状态：本驱动为【迁移改造版，尚未接入任务框架】——AFCTask.c 的 TODO 尚未接线。
 * ⚠️ I2C 总线：MS5525_I2C_INSTANCE 为占位配置，上板前须按实际接线核对（可与 IST8310 共享
 *    I2C2——不同地址 0x76 vs 0x0C 可共总线）。
 *****************************************************************************/
#ifndef __AFC_MS5525_H__
#define __AFC_MS5525_H__

#include <stdint.h>
#include <stdbool.h>
#include "AFCSHMTypes.h"   /* TAirspeedData：u64TimeSampleUs / fDifP / fAirSpeed / fTemp */

#ifdef __cplusplus
extern "C" {
#endif

/* 硬件 I2C 配置（占位：上板前按实际接线核对；可与 IST8310 共 I2C2） */
#define MS5525_I2C_INSTANCE    hi2c2
#define MS5525_I2C_ADDR        0x76U
#define MS5525_I2C_TIMEOUT_MS  20U        /* HAL I2C 事务超时（短超时提升死锁容忍度） */

/**
 * @brief 初始化：复位 MS5525 + 状态机回起始态。上电调用一次。
 */
void initMS5525(void);

/**
 * @brief 非阻塞推进状态机：每次调用只做【一次】I2C 事务（发转换命令/读结果/读 PROM），
 *        立即返回。由 50Hz 慢环周期调用，多拍自然完成一轮「读差压+温度」。
 */
void MS5525_Update(void);

/**
 * @brief 取最近一次有效数据（差压 Pa / 温度 ℃ / 空速暂 0）。
 * @return true=本轮状态机已产生新数据；false=尚无有效数据（PROM 未读完/CRC 不符/I2C 失败）
 */
bool MS5525_GetData(TAirspeedData *pOut);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_MS5525_H__ */
