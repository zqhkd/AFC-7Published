/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7SimuBridge.h
 * 版    本 ： V1.0.260731
 * 描    述 ： 实时仿真机TSN通信桥接模块（A35侧）
 *           负责 AFC-7 ↔ 实时仿真机 的双向高动态数据交换：
 *            - 接收仿真传感器数据（IMU/GPS/磁力计/气压计/风速计等）
 *              → 写入SHM (OFS_SENSOR区)
 *            - 读取M33控制输出 (OFS_NAV_OUT中的执行机构指令)
 *              → 通过TSN回传给实时仿真机
 *           通信协议：自定义二进制协议，ENET1 TSN确定性以太网
 * 官    网 ： www.acecreator.com
*****************************************************************************/
#ifndef AFC7_SIMU_BRIDGE_H
#define AFC7_SIMU_BRIDGE_H

#include <stdint.h>
#include <stdbool.h>

// 仿真桥接模块初始化
bool AFC7SimuBridge_Init(void);

// 接收仿真传感器数据帧 → 写入SHM（应在高优先级线程中循环调用）
// 典型调用周期：1kHz（与仿真机同步）
void AFC7SimuBridge_RxSensors(void);

// 从SHM读取执行机构指令 → 通过TSN回传仿真机
// 典型调用周期：1kHz
void AFC7SimuBridge_TxActuators(void);

// 仿真桥接模块清理
void AFC7SimuBridge_Deinit(void);

#endif // AFC7_SIMU_BRIDGE_H