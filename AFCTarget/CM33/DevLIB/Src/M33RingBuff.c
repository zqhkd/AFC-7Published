/******************** (C) COPYRIGHT 2025 ACE Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： M33RingBuf.h
 * 版    本 ： AFC7.03.260908
 * 描    述 ： M33 核通用对象帧环形缓冲区（支持多速率 SPSC，支持实例静态分配）
 *          【它抛弃了字节流的复杂拆分，改用“固定大小结构体对象（Object-based）”存储，完美支持 2 的幂次方快速位运算掩码，
 *            并且在溢出时采用飞控刚需的“覆盖最老数据（Drop Oldest）”策略，确保算法永远拿到最新鲜的姿态。】
 * 官    网 ： www.acecreator.com
 * 淘    宝 ： acecreator.taobao.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#include "M33RingBuff.h"
#include "AFCTestTimePerformance.h"   // DWT CYCCNT 周期埋点 (仅 ARBITRATE_ETC_TEST_TIME_STUB 开启时生效)
#include <string.h>

#if defined(__ARM_ARCH_8M_MAIN__) || defined(__ARM_ARCH_7EM__)
#include "stm32mp2xx.h"
#else
#define __disable_irq() 
#define __enable_irq()
#define __DSB()
#define __get_PRIMASK() 0
#define __set_PRIMASK(x) (void)(x)
#endif

void M33RingBuff_Init(M33RingBuff_t *rb, void *storage, uint32_t elementSize, uint32_t capacity)
{
    if (rb == NULL || storage == NULL || elementSize == 0 || capacity == 0) {
        return;
    }
    
    rb->pStorage    = (uint8_t *)storage;
    rb->elementSize = elementSize;
    rb->capacity    = capacity;
    rb->head        = 0U;
    rb->tail        = 0U;
    
    memset(storage, 0, elementSize * capacity);
}

bool M33RingBuff_Push(M33RingBuff_t *rb, const void *pElement)
{
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_START();
#endif
    if (rb == NULL || rb->pStorage == NULL || pElement == NULL) {
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_RINGBUFF_PUSH);
#endif
        return false;
    }

    /* SPSC 铁律：生产者只碰 head、消费者只碰 tail。本实现为保留「覆盖最老数据」语义，
     * 满时生产者会追尾改 tail，故必须关中断原子化（与 Pop 的关中断临界区对偶）——
     * 否则与消费者 Pop 的 tail 读写竞争，导致 head/tail 撕裂、队列状态错乱（GPS 融合
     * 停摆根因）。2kHz ISR 内调用时 PRIMASK 本为 1，保存-恢复为无害空操作。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t mask = rb->capacity - 1U;
    uint32_t nextHead = (rb->head + 1U) & mask;

    uint8_t *pDest = rb->pStorage + (rb->head * rb->elementSize);
    memcpy(pDest, pElement, rb->elementSize);

    __DSB();
    rb->head = nextHead;

    if (nextHead == rb->tail) {
        rb->tail = (rb->tail + 1U) & mask; // 追尾覆盖最老数据（关中断下原子）
    }

    __set_PRIMASK(primask);
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_END(PERF_IDX_RINGBUFF_PUSH);
#endif
    return true;
}

bool M33RingBuff_Pop(M33RingBuff_t *rb, void *pElement)
{
    if (rb == NULL || rb->pStorage == NULL || pElement == NULL) return false;
    if (rb->head == rb->tail) return false;

    uint32_t mask = rb->capacity - 1U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint8_t *pSrc = rb->pStorage + (rb->tail * rb->elementSize);
    memcpy(pElement, pSrc, rb->elementSize);
    rb->tail = (rb->tail + 1U) & mask;

    __set_PRIMASK(primask);
    return true;
}

uint32_t M33RingBuff_WriteBlock(M33RingBuff_t *rb, const void *pData, uint32_t len)
{
    if (rb == NULL || rb->pStorage == NULL || pData == NULL || len == 0) return 0;
    
    // 字节流模式下 elementSize 必须为 1
    if (rb->elementSize != 1U) return 0;

    uint32_t mask = rb->capacity - 1U;
    uint32_t head = rb->head;
    uint32_t tail = rb->tail;

    // 计算当前可用空间
    uint32_t freeSpace = (tail - head - 1U) & mask;
    if (freeSpace < len) {
        return 0; // 字节流空间不足时拒绝写入（或按需调整为丢弃策略）
    }

    const uint8_t *src = (const uint8_t *)pData;
    uint32_t firstPart = rb->capacity - head;
    if (firstPart > len) {
        firstPart = len;
    }

    memcpy(rb->pStorage + head, src, firstPart);
    if (len > firstPart) {
        memcpy(rb->pStorage, src + firstPart, len - firstPart);
    }

    __DSB();
    rb->head = (head + len) & mask;
    return len;
}

uint32_t M33RingBuff_ReadBlock(M33RingBuff_t *rb, void *pBuffer, uint32_t len)
{
    if (rb == NULL || rb->pStorage == NULL || pBuffer == NULL || len == 0) return 0;
    if (rb->elementSize != 1U) return 0;

    uint32_t mask = rb->capacity - 1U;
    uint32_t head = rb->head;
    uint32_t tail = rb->tail;

    uint32_t available = (head - tail) & mask;
    if (available < len) {
        return 0; // 可读数据不足
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint8_t *dest = (uint8_t *)pBuffer;
    uint32_t firstPart = rb->capacity - tail;
    if (firstPart > len) {
        firstPart = len;
    }

    memcpy(dest, rb->pStorage + tail, firstPart);
    if (len > firstPart) {
        memcpy(dest + firstPart, rb->pStorage, len - firstPart);
    }

    rb->tail = (tail + len) & mask;
    __set_PRIMASK(primask);
    return len;
}

uint32_t M33RingBuff_GetAvailable(const M33RingBuff_t *rb)
{
    if (rb == NULL) return 0;
    return (rb->head - rb->tail) & (rb->capacity - 1U);
}

void M33RingBuff_Flush(M33RingBuff_t *rb)
{
    if (rb == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    rb->head = 0U;
    rb->tail = 0U;
    __set_PRIMASK(primask);
}

