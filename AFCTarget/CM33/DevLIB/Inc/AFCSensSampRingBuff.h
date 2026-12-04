/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCSensSampRingBuff.h
 * 描    述 ：AFC-7 多速率传感器采样与 SHM 上行总线头文件
 *           本模块统一走 Common/ 权威契约类型，禁止任何 AFC-5/6 遗留结构体。
 * 版    本 ：V7.02.260903
 *****************************************************************************/
#pragma once

#ifndef ZFZK_AFC_SensSamp_RingBuff_H
#define ZFZK_AFC_SensSamp_RingBuff_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "AFCGlobalDef.h"
#include "AFCSHMTypes.h"

/* ---- 采样基准周期 (us)，1ms 硬实时卡点 ---- */
extern uint32_t g_iMinSamplePeriod;

/* ---- 传感器 ID ---- */
typedef enum {
    SENSOR_IMU_ICM42688 = 0,
    SENSOR_IMU_ICM20602,
    SENSOR_BARO_DPS310,
    SENSOR_MAG_IST8310,
    SENSOR_GPS,
    SENSOR_AIRSPEED,
    SENSOR_RC_SBUS,
    SENSOR_TYPE_COUNT
} ESensorID;

/* ---- 系统运行模态 ---- */
typedef enum {
    RUN_MODE_FLIGHT = 0,   // 真实物理自主飞行模态
    RUN_MODE_HIL_SIM       // 半实物在环仿真模态
} ESystemRunMode;

extern volatile ESystemRunMode g_eCurrentRunMode;

/* ---- 飞行控制模式选通字 (对应 Common 分区5 navCmd.u8FlyCtrlMode) ---- */
#define AFC7_CTRL_MODE_MANUAL_STABILIZE   0x01
#define AFC7_CTRL_MODE_TRACK_POSITION     0x02
#define AFC7_CTRL_MODE_TRACK_TRAJECTORY   0x03
#define AFC7_CTRL_MODE_LOITER_HOVER       0x04
#define AFC7_CTRL_MODE_LOITER_CIRCLE      0x05
#define AFC7_CTRL_MODE_AUTO_LANDING       0x06
#define AFC7_CTRL_MODE_HEADING_CLIMB      0x07

/* ---- 外部公共 API ---- */

/* 初始化传感器环形缓冲：按运行模态绑定各子通道 SHM 载荷地址与本地环形缓冲 */
void InitAFCSensorRingBuff(ESystemRunMode eMode);

/* 算法层异步时标对齐提取：从本地历史帧回溯取最贴合目标时刻的一帧 */
bool GetSensorIdData(ESensorID eId, uint64_t u64TargetTimeUs, uint8_t* pOutData);

/* 导航控制指令下行 (分区5)：无锁读一致性快照，返回 true 表示拿到新帧 */
bool GetNavControlCmdFromShm(TNavControlCmdStru* pOutCmd);

/* 外部驱动（如 ICM42688.c）完成 SHM 上行后，将同帧写入本地环形缓冲，
 * 供算法层 GetSensorIdData 时标对齐回溯。仅写本地环形缓冲，不碰 SHM。 */
void AFCSensorRingBuff_EnqueueFrame(ESensorID eId, const void* pFrame);

/* 各传感器 ReadAndPush 驱动 (采集 + 盖时标 + SHM 上行 + 本地入队)
 * 注：IMU (ICM42688/ICM20602) 与磁力计 (IST8310) 已迁移为独立驱动，
 *     分别由 AFCTask.c 2kHz 速率稳定层 / 50Hz 慢环直接调用，不再经此包装。 */
void FemtMesGPS_ReadAndPush(uint32_t u32CurrentTick, uint64_t u64QueryUs);
void SBusRC_ReadAndPush(uint32_t u32CurrentTick, uint64_t u64QueryUs);

/* GPS 解析中断 (AFCGpsCom.c) 完成 GpsInf→TGpsData 映射与 PPS 时标对齐后，
 * 经本接口回写 s_stGpsGlobal 全局快照，供 FemtMesGPS_ReadAndPush 周期上行 SHM。
 * 由 ISR 单写者直写，无需临界区；读者侧用临界区防读撕裂。 */
void AFCSensorRingBuff_SetGpsData(const TGpsData* pGps);

/* 遥控解析中断 (AFCRcCom.c) 完成 SBUS/CRSF/FPORT 帧解析后，经本接口回写
 * s_stRcSbusGlobal 全局快照，供 SBusRC_ReadAndPush 周期上行 SHM。
 * 由 USART3 ISR 单写者直写，无需临界区；读者侧用临界区防读撕裂。 */
void AFCSensorRingBuff_SetRcData(const TRcData* pRc);

/* GPS 绝对时间与 PPS 硬件脉冲的时空对齐状态机 (UTC/PPS 联合有效性判定) */
void EvaluateGpsTimeValidity(TGpsData* pGpsData, uint32_t currentUtcMs);

#endif