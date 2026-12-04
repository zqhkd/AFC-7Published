/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCSHMComm.h
 * 描    述 ：AFC-7 双核共享内存 M33 侧底层通信 — 全局唯一寻址锚点与无锁接口声明
 * 版    本 ：V7.02.260903
 *
 * 【全局唯一寻址锚点铁律】:
 *   全工程所有 SHM 访问必须通过 gp_AFC7ShmMap 强类型拓扑指针，
 *   严禁散落任何硬编码物理地址 (如 0x0A080000 / 0x38002000)。
 *   物理基址唯一定义于 AFCSHMPartition.c，与链接脚本 VIRTIO_SHMEM 严格一致。
 *****************************************************************************/
#ifndef __AFC_SHM_COMM_H__
#define __AFC_SHM_COMM_H__

#include "AFCSHMPartition.h"
#include "AFCSHMTransfer.h"

/* 全局唯一寻址锚点：指向 STM32MP257 片上保留 SRAM 基址 0x812F9000 (32KB)。
 * 定义于 AFCSHMPartition.c，类型为强类型拓扑指针，全工程唯一。 */
extern volatile TAFC7SharedMemMap* const gp_AFC7ShmMap;

/* 12 分区尺寸 / 8 字节对齐编译期强校验
 * (全部约束已由 AFCSHMPartition.h 的 _Static_assert 编译期锁死，此函数仅作符号锚点) */
void CheckShmPartitionSizes(void);

/* 分区2：M33 状态区上行写接口 (内部走 SHMWriteData 无锁单帧原子快照) */
void UpdateM33StatusToShm(const TM33StatusStru *pStatus);

/* 分区2 心跳任务初始化 (50Hz 周期泵入测试态) */
void AFCSHMM33HeartbeatInit(void);

/* 分区4：M33 核信号监测与执行反馈 — 字段级锁存直写
 * 各子通道 (滤波值/仲裁值/健康监控) 由 AngularVelocityCtrlLoop 在各自完成时刻
 * 直接 SHMWriteData 推入，无整分区影子缓冲，故不再提供 UpdateM33MonitorToShm。 */

#endif /* __AFC_SHM_COMM_H__ */