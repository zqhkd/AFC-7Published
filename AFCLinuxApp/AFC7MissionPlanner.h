/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7MissionPlanner.h
 * 版    本 ： V1.0.260731
 * 描    述 ： 任务规划与感知模块（A35侧，桩函数）
 *           预留接口：态势感知、目标识别跟踪、航迹规划调度、
 *           协同控制、导航指令生成等顶层智能功能
 * 官    网 ： www.acecreator.com
*****************************************************************************/
#ifndef AFC7_MISSION_PLANNER_H
#define AFC7_MISSION_PLANNER_H

#include <stdint.h>
#include <stdbool.h>

bool AFC7MissionPlanner_Init(void);
void AFC7MissionPlanner_Process(void);
void AFC7MissionPlanner_Deinit(void);

#endif // AFC7_MISSION_PLANNER_H