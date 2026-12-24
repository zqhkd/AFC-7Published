#ifndef __AFC_SHM_TRANSFER_H__
#define __AFC_SHM_TRANSFER_H__

#include "AFCSHMTypes.h"

// =========================================================================
// 跨平台数据同步屏障 (A35 Linux / M33 裸机)
//   A35 侧：__sync_synchronize() (GCC 内建全内存屏障)
//   M33 侧：__DSB() (CMSIS 数据同步屏障)
// =========================================================================
#if defined(__ARM_ARCH_8A__) || defined(__linux__)
    #define SHM_BARRIER() __sync_synchronize()
#else
    #include "stm32mp2xx.h"
    #define SHM_BARRIER() __DSB()
#endif

// =========================================================================
// 跨核一致性维护 (仅 M33 侧有效，A35 侧空操作)
//   A35: mmap /dev/mem (O_SYNC, Device/Non-Cacheable) 直写 DDR，无本地缓存，无需维护
//   M33: DCACHE 已开、MPU 关 → 共享区被缓存，必须按地址范围 Clean(写回)/Invalidate(失效)
//   底层：DCACHE 外设 CMDRSADDRR/CMDREADDRR + CR.CACHECMD + CR.STARTCMD，
//        与 HAL HAL_DCACHE_CleanByAddr/HAL_DCACHE_CleanInvalidByAddr 同源。
//   方向铁律：M33 写方 → Clean(写回)；M33 读方 → Invalidate(失效)。
// =========================================================================
#if defined(__ARM_ARCH_8A__) || defined(__linux__)
    /* A35：无缓存，无中断临界区概念 → 全部空操作 */
    #define SHM_DCACHE_CLEAN(addr, size)       ((void)0)
    #define SHM_DCACHE_INVALIDATE(addr, size)  ((void)0)
    #define SHM_CRIT_BEGIN(primask)            ((void)(primask))
    #define SHM_CRIT_END(primask)              ((void)(primask))
    /* A35 无 DCACHE，DMA 缓冲一致性维护为空操作 */
    static inline void AFC_DcacheCleanRange(uint32_t start, uint32_t end)      { (void)start; (void)end; }
    static inline void AFC_DcacheInvalidateRange(uint32_t start, uint32_t end) { (void)start; (void)end; }
#else
    /* DCACHE 按地址范围维护：start~end 闭区间 (字节寻址，硬件内部按 Cache Line 取整)。
     * 【原子性铁律】整段「清标志→填地址→发命令→等结束」关中断执行：DCACHE 命令寄存器
     *  (FCR/CMDRSADDRR/CMDREADDRR/CR) 是单一硬件单元，2kHz TIM12 的 DShot Clean 与 UART
     *  IDLE 的 GPS/RC/MTF02 Invalidate 分属不同优先级，高优先级抢占会改写对方命令寄存器、
     *  破坏正在进行的维护命令。关中断把整段做成原子操作，杜绝命令寄存器竞争。 */
    static inline void AFC_DCache_RangeCmd(uint32_t start, uint32_t end, uint32_t cmd)
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        /* 清命令结束/错误/全失效结束标志，收尾上一次维护。含 CERRF：否则一次命令出错后
         * ERRF 常置，后续每条命令都在轮询首拍误判出错、提前退出，数据永不刷回。 */
        DCACHE_NS->FCR = DCACHE_FCR_CBSYENDF | DCACHE_FCR_CERRF | DCACHE_FCR_CCMDENDF;
        /* 填起始/结束地址 */
        DCACHE_NS->CMDRSADDRR = start;
        DCACHE_NS->CMDREADDRR = end;
        /* 设命令并启动 */
        DCACHE_NS->CR = (DCACHE_NS->CR & ~DCACHE_CR_CACHECMD) | cmd;
        DCACHE_NS->CR |= DCACHE_CR_STARTCMD;
        /* 轮询等待维护结束：DWT 绝对死线超时 + ERRF 错误检查，防 CMDENDF 永不置位/
         * 命令出错时整机死机（与 ICM42688 EOT 忙等 DWT 超时防护同款）。1ms 充裕，
         * 远超实测 ~2.3μs/次 维护开销，仅在硬件异常挂死时兜底触发。 */
        const uint32_t deadline = DWT->CYCCNT +
            (uint32_t)(((uint64_t)SystemCoreClock * 1000U) / 1000000ULL);
        while ((DCACHE_NS->SR & DCACHE_SR_CMDENDF) == 0U) {
            if ((DCACHE_NS->SR & DCACHE_SR_ERRF) != 0U) {
                break;   /* 缓存命令出错：放弃等待 */
            }
            if ((int32_t)(DWT->CYCCNT - deadline) >= 0) {
                break;   /* 超时：放弃等待，避免整机挂死 */
            }
        }

        __set_PRIMASK(primask);
    }
    /* =========================================================================
     * DMA 缓冲区一致性维护（UART RX / DShot 等普通 DDR 缓冲区，非 SHM 区）：
     *   DMA 写 → CPU 读前 Invalidate（失效缓存行，强制从 DDR 取新数据）；
     *   CPU 写 → DMA 读前 Clean（写回脏行到 DDR）。
     * 命令编码：001=clean / 010=invalidate / 011=clean+invalidate。
     * ========================================================================= */
    static inline void AFC_DcacheCleanRange(uint32_t start, uint32_t end)
    {
        AFC_DCache_RangeCmd(start, end, (0x1UL << DCACHE_CR_CACHECMD_Pos));
    }
    static inline void AFC_DcacheInvalidateRange(uint32_t start, uint32_t end)
    {
        AFC_DCache_RangeCmd(start, end, (0x2UL << DCACHE_CR_CACHECMD_Pos));
    }

    /* 【现状铁律 2026-12】DCACHE 已开(main.c 调用 AFC7_DCache_Enable)、MPU 关(DACCVIOL 阻断)，
       SHM 区(VIRTIO_SHMEM 0x812F8000)默认可缓存。但该区是 RISAF/RIF 保护段，实测其上执行
       DCACHE 维护命令 CMDENDF 永不置位（与 [[m33-mpu-virtio-shmem-daccviol]] 同一硬件层拦截），
       故 SHM 的 Clean/Invalidate 保持空操作，跨核一致性目前靠 16KB DCACHE 高频换行写回"碰巧成立"
       （已过全链路验收，脆弱但可用）。正确修法 = A35 设备树把 ipc_shmem 配 non-cacheable。
       ⚠️ 勿盲目把下面两行恢复成 AFC_Dcache*Range —— 会把 SHM 区维护命令的 CMDENDF 死等带回来。 */
    #define SHM_DCACHE_CLEAN(addr, size)      ((void)0)
    #define SHM_DCACHE_INVALIDATE(addr, size) ((void)0)
    /* 中断临界区：PRIMASK 保存-恢复。ISR 内调用时 primask 本为 1，恢复后仍为 1，
     * 不会像裸 __enable_irq() 那样在 ISR 未返回时提前开中断。 */
    #define SHM_CRIT_BEGIN(primask) do { primask = __get_PRIMASK(); __disable_irq(); } while (0)
    #define SHM_CRIT_END(primask)   __set_PRIMASK(primask)
#endif

// =========================================================================
// 通用无锁传输 API (static inline，字节偏移寻址，布局无关，A35/M33 共用)
// 说明：所有接口均已剥离单核专属依赖 —— 时标由调用方通过参数显式传入，
//       不再在内部调用 GetM33StampTimeUs() 等单核 API。
// =========================================================================

// 32位安全内存拷贝（按 4 字节对齐搬运，专为 A35 Device Memory 设计，防 SIGBUS）
static inline void SharedMemCopy32(volatile void *dst, const volatile void *src, uint32_t bytes) {
    volatile uint32_t *d = (volatile uint32_t *)dst;
    const volatile uint32_t *s = (const volatile uint32_t *)src;
    uint32_t words = (bytes + 3U) >> 2;
    for (uint32_t i = 0; i < words; i++) {
        d[i] = s[i];
    }
}

// 32位安全内存清零（专为 A35 Device Memory 设计，防 SIGBUS）
static inline void SharedMemSet32(volatile void *dst, uint32_t val, uint32_t bytes) {
    volatile uint32_t *d = (volatile uint32_t *)dst;
    uint32_t words = (bytes + 3U) >> 2;
    for (uint32_t i = 0; i < words; i++) {
        d[i] = val;
    }
}

// 帧头 + 载荷整体清零 (pPayloadAddr 指向载荷首地址，帧头紧邻其前)
static inline void SHMFrameClear(volatile void *pPayloadAddr, uint32_t size) {
    volatile TEnvelopeHeader *pHeader = (volatile TEnvelopeHeader *)((uint8_t*)pPayloadAddr - sizeof(TEnvelopeHeader));
    uint32_t primask = 0U;
    SHM_CRIT_BEGIN(primask);
    // 1. 强制撤闸，阻断任何正在进行的脏数据读取
    pHeader->LatchFlag = SHM_LATCH_OPEN;
    SHM_BARRIER();
    // 2. 清零核心帧头
    pHeader->FrameSeq = 0;
    pHeader->StampTimeUs = 0;
    // 3. 安全清零 Payload 业务数据区
    if (size > 0) {
        SharedMemSet32(pPayloadAddr, 0, size);
    }
    SHM_BARRIER();
    // 4. 清帧结果写回 DDR (M33 侧 Clean；A35 侧空操作)
    SHM_DCACHE_CLEAN(pHeader, sizeof(TEnvelopeHeader) + size);
    SHM_CRIT_END(primask);
}

// 写数据 (stampTimeUs 由调用方显式传入，避免单核时标依赖)
// 协议：seqlock 生产者。FrameSeq 偶/奇 = 稳定/写中。三步 Clean 保证 DDR 可见顺序为
//       seq(奇) → payload → seq(偶)，消费端据此检测撕裂。
static inline void SHMWriteData(volatile void *pPayloadAddr, const void *pData, uint32_t size, uint64_t stampTimeUs) {
    volatile TEnvelopeHeader *pHeader = (volatile TEnvelopeHeader *)((uint8_t*)pPayloadAddr - sizeof(TEnvelopeHeader));
    uint32_t primask = 0U;
    SHM_CRIT_BEGIN(primask);

    // 1. 进入写状态：seq 自增变奇数，先 Clean 帧头把"写中"落盘
    pHeader->FrameSeq = pHeader->FrameSeq + 1U;
    SHM_BARRIER();
    SHM_DCACHE_CLEAN(pHeader, sizeof(TEnvelopeHeader));

    // 2. 写时标 + 载荷，Clean 载荷落盘
    pHeader->StampTimeUs = stampTimeUs;
    SharedMemCopy32((volatile void*)pPayloadAddr, (const volatile void*)pData, size);
    SHM_BARRIER();
    SHM_DCACHE_CLEAN(pPayloadAddr, size);

    // 3. 结束写：seq 再自增变偶数 + 置新鲜闸，Clean 帧头落盘
    pHeader->FrameSeq = pHeader->FrameSeq + 1U;
    pHeader->LatchFlag = SHM_LATCH_LOCKED;
    SHM_BARRIER();
    SHM_DCACHE_CLEAN(pHeader, sizeof(TEnvelopeHeader));

    SHM_CRIT_END(primask);
}

// 读数据 (返回 true 表示拿到一致性快照)
// 协议：seqlock 消费者。只读不写共享区；读前 Invalidate 强制从 DDR 取新鲜帧，
//       双读 seq (读前/读后) 相等且为偶才可信，否则重试。
static inline bool SHMReadData(TEnvelopeHeader *pHeaderOut, void *pData, volatile void *pPayloadAddr, uint32_t payloadSize) {
    volatile TEnvelopeHeader *pHeader = (volatile TEnvelopeHeader *)((uint8_t*)pPayloadAddr - sizeof(TEnvelopeHeader));
    uint32_t s1, s2;
    uint32_t primask = 0U;

    // 1. 新鲜闸：生产者写满一帧后置 LOCKED，消费者只读不写 (撤闸语义改由 seq 承担)
    SHM_CRIT_BEGIN(primask);
    SHM_DCACHE_INVALIDATE(pHeader, sizeof(TEnvelopeHeader));
    if (pHeader->LatchFlag != SHM_LATCH_LOCKED) {
        SHM_CRIT_END(primask);
        return false;
    }
    SHM_CRIT_END(primask);

    // 2. seqlock 双读 seq 防撕裂 (有界重试，防止 FrameSeq 长期为奇时死循环卡死调用方)
    for (uint32_t _retry = 0U; _retry < 1000U; _retry++) {
        SHM_CRIT_BEGIN(primask);
        // 读前失效整段 (帧头+载荷)，确保 s1 与快照都从 DDR 取
        SHM_DCACHE_INVALIDATE(pHeader, sizeof(TEnvelopeHeader) + payloadSize);
        s1 = pHeader->FrameSeq;
        if ((s1 & 1U) != 0U) {           // 奇数 = 写中，重试
            SHM_CRIT_END(primask);
            continue;
        }
        SHM_BARRIER();
        SharedMemCopy32((volatile void*)pHeaderOut, (const volatile void*)pHeader, sizeof(TEnvelopeHeader));
        SharedMemCopy32((volatile void*)pData, (const volatile void*)pPayloadAddr, payloadSize);
        SHM_BARRIER();
        // 读后只失效帧头 (seq 所在行)，强制重读 DDR 最新 seq 以检测写中撕裂
        SHM_DCACHE_INVALIDATE(pHeader, sizeof(TEnvelopeHeader));
        s2 = pHeader->FrameSeq;
        SHM_CRIT_END(primask);
        if (s1 == s2) {                  // 两次相等且为偶，快照可信
            return true;
        }
    }

    return false;   // 重试超限：放弃本帧（防止死循环）
}

#endif /* __AFC_SHM_TRANSFER_H__ */