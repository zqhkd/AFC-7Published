/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7SharedMemMap.h
 * 版    本 ： V2.00.260816
 * 描    述 ： AFC-7 A35 侧共享内存接口层 (mmap + M33 状态高频提取)
 *
 *  阶段二：跨核心跳打通。本模块仅负责：
 *    ① mmap /dev/mem → 32KB/12 分区共享内存 (0x812F9000)
 *    ② 高频非阻塞提取 M33 心跳/状态 (FetchM33Status)
 *
 *  共用布局定义位于 ../Common/AFCSHMPartition.h 与 AFCSHMTypes.h，
 *  M33 侧对应接口见 AFCTarget/CM33/DevLIB/Inc/AFCSHMComm.h。
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#ifndef AFC7_SHAREDMEM_MAP_H
#define AFC7_SHAREDMEM_MAP_H

#include <stdint.h>
#include <stdbool.h>
#include "../Common/AFCSHMTypes.h"
#include "../Common/AFCSHMPartition.h"

// =========================================================================
// 物理基址与映射长度 (与 M33 侧约定一致)
// =========================================================================
#define SHM_BASE_ADDR           0x812F9000U                          // 片上保留 SRAM 物理基址 (=0x812F8000+0x1000, 避开140B资源表)
#define SHM_TOTAL_SIZE          ((uint32_t)sizeof(TAFC7SharedMemMap)) // 精确 = sizeof(TAFC7SharedMemMap)（分区1 已扩展含电机配置），≤ 32KB 保留区(28672B)

// =========================================================================
// A35 侧 mmap 返回的共享内存虚拟基地址 (由 AFC7SharedMemMap_Init 赋值)
// =========================================================================
extern volatile TAFC7SharedMemMap* g_pShmBase;

/**
 * @brief 初始化共享内存映射 (打开 /dev/mem 并 mmap 至 g_pShmBase)
 * @return true=映射成功, false=失败 (无 root 或内核模块未加载)
 */
bool AFC7SharedMemMap_Init(void);

/**
 * @brief 高频非阻塞提取 M33 状态 (原子化快照时序)
 * @param pOutStatus 输出: 本地 TM33StatusStru 拷贝
 * @return true=抓取到新一帧数据, false=无新数据 (绝不阻塞等待)
 */
bool FetchM33Status(TM33StatusStru* pOutStatus);

/**
 * @brief 分区3 GPS 数据提取 (非阻塞安全快照)
 * @param pOutGps 输出: 本地 TGpsData 拷贝
 * @return true=GPS 有数据输出 (u8TimeValidFlag!=0，含 NO_FIX)；false=GPS 未安装/损坏/无帧输出
 */
bool FetchGpsData(TGpsData* pOutGps);

/**
 * @brief 分区3 GPS 逐星数据提取 (卫星星空图数据源，仅地面测试使能后 M33 才 1Hz 推流)
 * @param pOutSat 输出: 本地 TGpsSatDataShm 拷贝 (最多 AFC7_GPS_SAT_MAX 颗)
 * @return true=锁存新帧且 u8NumSats>0; false=未使能/未推流
 */
bool FetchGpsSatData(TGpsSatDataShm* pOutSat);

/**
 * @brief 分区3 光流/测距数据提取 (MTF02，仅地面测试使能后 M33 才 20Hz 推流)
 * @param pOutFlow 输出: 本地 TOptFlowData 拷贝
 * @return true=锁存新帧成功; false=未使能/未推流
 */
bool FetchOptFlowData(TOptFlowData* pOutFlow);

/**
 * @brief 分区3 磁力计 IST8310 数据提取 (非阻塞安全快照)
 * @param pOutMag 输出: 本地 TMagData 拷贝
 * @return true=锁存新帧成功 (无 FixStatus 门控，M33 未推流时 LatchFlag 未锁存则返回 false)
 */
bool FetchMagData(TMagData* pOutMag);

/**
 * @brief 分区3 气压计 DPS310 数据提取 (非阻塞安全快照)
 * @param pOutBaro 输出: 本地 TBaroData 拷贝
 * @return true=锁存新帧成功
 */
bool FetchBaroData(TBaroData* pOutBaro);

/**
 * @brief 分区1 系统参数基础填充 (A35 → M33)
 *        写入默认安装旋转 (ROTATION_NONE) 与板卡产品 ID (AFC7_PRODUCT_ID=0x0701)，
 *        供 M33 侧后续读取做板卡识别与传感器安装配置。
 * @return true=已写入, false=SHM 未映射
 */
bool AFC7InitSysParamsToShm(void);

/**
 * @brief 分区1 系统参数更新 (A35 → M33)
 *        QGC 修改方向参数 (SENS_BOARD_ROT) 后，
 *        以新 sysParams 回写分区1 (读取并保持 sysState 不变)。
 * @param pParams 新系统参数快照
 * @return true=已写入, false=SHM 未映射或参数为空
 */
bool AFC7UpdateSysParamsToShm(const T_SHM_SysParams* pParams);

/**
 * @brief 分区1 机架电机配置更新 (A35 → M33)
 *        A35 从文件系统加载并持久化 UAV 机架参数后，把电机配置（编号→物理通道+
 *        协议+脉宽）填入 TSHMMotorCfg 经分区1 下发；M33 侧 initMotorFromShm 按
 *        版本号变化遍历初始化。读取并保持 sysState/sysParams 不变。
 * @param pCfg 机架电机配置快照
 * @return true=已写入, false=SHM 未映射或参数为空
 */
bool AFC7UpdateMotorCfgToShm(const TSHMMotorCfg* pCfg);

/**
 * @brief 机架电机配置缺省构造（12 通道：M1~M4 DShot300 + 5~8 未使用 DShot300 + S1~S4 自定义 PWM 舵机 50Hz）。
 *        供 AFC7InitMotorCfgToShm 与 LoadUavConfig 的 RAM 主拷贝初始化共用，保证 u8MotorCount 恒为 12。
 */
void AFC7InitMotorCfgDefaults(TSHMMotorCfg* pCfg);

/**
 * @brief 分区1 机架电机配置默认填充 (A35 → M33，启动期一次性)
 *        写入分区1。QGC 修改机架参数后由 AFC7UpdateMotorCfgToShm 覆盖（存盘持久化）。
 * @return true=已写入, false=SHM 未映射
 */
bool AFC7InitMotorCfgToShm(void);

/**
 * @brief 分区5 导航控制指令清零 (A35 → M33，启动期一次性)
 *        A35 启动/重启时把 navCmd 置零（u32CmdSeq=0），使 M33 复位后不读到
 *        上个会话残留的 QGC 模式指令（SHM 在 DDR，复位不清）。
 * @return true=已写入, false=SHM 未映射
 */
bool AFC7ClearNavCmdToShm(void);

/**
 * @brief RC 通道校准缺省构造（恒等：min=1000/trim=1500/max=2000/dz=0/rev=0，CH1~CH8）。
 *        供 LoadUavConfig 的 RAM 主拷贝初始化与 AFC7UpdateRcCalibToShm 兜底共用。
 */
void AFC7InitRcCalibDefaults(TRcCalib* pCalib);

/**
 * @brief 分区1 RC 通道校准更新 (A35 → M33)
 *        QGC 遥控器校准页下发 RC1~RC8 MIN/TRIM/MAX/DZ/REVERSED 后，
 *        以新 TRcCalib 回写分区1 payload.rcCalib（读取并保持 sysState/sysParams/motorCfg 不变）。
 * @param pCalib RC 通道校准快照
 * @return true=已写入, false=SHM 未映射或参数为空
 */
bool AFC7UpdateRcCalibToShm(const TRcCalib* pCalib);

#endif /* AFC7_SHAREDMEM_MAP_H */