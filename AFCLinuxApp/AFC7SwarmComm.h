/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7SwarmComm.h
 * 版    本 ： V1.0.260731
 * 描    述 ： 无人机集群节点间通信模块（A35侧，桩函数）
 *           预留接口：编队协同数据、避障信息共享、任务分配同步等
 * 官    网 ： www.acecreator.com
*****************************************************************************/
#ifndef AFC7_SWARM_COMM_H
#define AFC7_SWARM_COMM_H

#include <stdint.h>
#include <stdbool.h>

bool AFC7SwarmComm_Init(void);
void AFC7SwarmComm_Process(void);
void AFC7SwarmComm_Deinit(void);

#endif // AFC7_SWARM_COMM_H