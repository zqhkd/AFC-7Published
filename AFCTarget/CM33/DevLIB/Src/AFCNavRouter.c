/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCNavRouter.c
 * 描    述 ： AFC-7 导航量测路由实现（SPSC 对象环形缓冲，采集→融合解耦）
 * 版    本 ： V1.00.261118
 *
 * 容量：16（2 的幂，M33RingBuff 位掩码要求）。量测到达率最高 50Hz（磁力计）、
 *       消费者 250Hz 排空，16 槽足够且留余量；溢出采用 M33RingBuff 覆盖最老策略。
 *****************************************************************************/
#include "AFCNavRouter.h"
#include "M33RingBuff.h"

#define AFC_NAV_MEAS_QUEUE_CAPACITY  16U   /* 必须 2 的幂（M33RingBuff 位掩码） */

static const IAfcNavEstimator *s_pEstimator = NULL;
static M33RingBuff_t  s_measQueue;
static uint8_t        s_measStorage[AFC_NAV_MEAS_QUEUE_CAPACITY * sizeof(TNavMeasPacket)];

void AFCNavRouterInit(const IAfcNavEstimator *pEstimator)
{
    s_pEstimator = pEstimator;
    M33RingBuff_Init(&s_measQueue, s_measStorage,
                     (uint32_t)sizeof(TNavMeasPacket), AFC_NAV_MEAS_QUEUE_CAPACITY);
}

bool AFCNavRouterPushMeas(const TNavMeasPacket *pMeas)
{
    if (pMeas == NULL) {
        return false;
    }
    return M33RingBuff_Push(&s_measQueue, pMeas);
}

void AFCNavRouterDrain(void)
{
    if (s_pEstimator == NULL) {
        return;
    }

    TNavMeasPacket meas;
    while (M33RingBuff_Pop(&s_measQueue, &meas)) {
        s_pEstimator->pushMeas(&meas);
    }
}
