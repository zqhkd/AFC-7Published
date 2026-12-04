/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCNavRouter.h
 * 描    述 ： AFC-7 导航量测路由（采集→融合 解耦的 SPSC 通道）
 *           —— 传感器采集任务/驱动适配器为生产者，250Hz 调度器为消费者
 * 版    本 ： V1.00.261118
 *
 * 设计目标（决策：不单独为各传感器开融合任务）：
 *   - 各传感器（磁力计/气压计/GPS/光流）按各自到达率异步投递 TNavMeasPacket；
 *   - 统一 SPSC RingBuffer 缓冲，消费者（运动控制层调度器）每拍排空并喂入估计器；
 *   - 生产者在采集上下文只入队不计算，消费者在调度上下文统一执行滤波。
 *****************************************************************************/
#ifndef __AFC_NAV_ROUTER_H__
#define __AFC_NAV_ROUTER_H__

#include "AFCNavIf.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 初始化导航量测路由：分配 SPSC 环形缓冲并绑定估计器（MainLoopTask 启动期调用一次） */
void AFCNavRouterInit(const IAfcNavEstimator *pEstimator);

/* 生产者（传感器采集任务 / B3 驱动适配器）：投递量测包（非阻塞入队） */
bool AFCNavRouterPushMeas(const TNavMeasPacket *pMeas);

/* 消费者（250Hz 运动控制层调度器）：排空环形缓冲，逐条喂入估计器 pushMeas */
void AFCNavRouterDrain(void);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_NAV_ROUTER_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
