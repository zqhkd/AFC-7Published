/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCTestTimePerformance.h
 * 描    述 ： AFC-7 M33 速率稳定层函数 DWT CYCCNT 周期埋点性能测试基础设施
 *           —— 仅增加测量逻辑，不修改任何业务数据流。
 * 版    本 ： V1.00.261016
 *
 * 【使用契约】
 *   1. 三个分组控制宏（不定义即该组埋点整体被预处理器移除，零开销）：
 *        ICM42688_TEST_TIME_STUB     —— ICM42688 相关函数计时
 *        ICM20602_TEST_TIME_STUB     —— ICM20602 相关函数计时
 *        ARBITRATE_ETC_TEST_TIME_STUB—— 仲裁/环缓冲/健康监控公共函数计时
 *   2. 埋点仅放函数首尾：入口 PERF_START() 读一次 DWT->CYCCNT，
 *      每个 return 前 PERF_END(idx) 读一次 DWT->CYCCNT 并落盘统计。
 *   3. perf_stats[] 为 volatile 全局数组，防编译器优化删除计时代码，
 *      稳定运行后经 GDB 读取，换算周期数/微秒。
 *
 * 【注意】PERF_START/PERF_END 展开后直接引用 DWT->CYCCNT，调用文件须已包含
 *        stm32mp2xx.h（CMSIS core）使 DWT 宏可见；否则在对应 #ifdef 块内自行补 include。
 *****************************************************************************/
#ifndef __AFC_TEST_TIME_PERFORMANCE_H__
#define __AFC_TEST_TIME_PERFORMANCE_H__

#include <stdint.h>

/* =========================================================================
 * 测试埋点总开关：定义下列三宏启用对应函数的 DWT CYCCNT 周期埋点 (perf_stats)。
 * 稳定飞行版本注释掉下面三行即可整体零足迹（perf_stats 符号随之消失）。
 * 说明：用源码 #define（而非编译脚本 -D），保证 CubeIDE / VS Code / 命令行
 *       任何构建系统一致生效、源码可见可查。须定义在本头文件（而非其它头）：
 *       M33RingBuff/AFCSensSampRingBuff.c 仅包含本头文件、不含其它测试头，
 *       三宏定义在 perf_stats 所属的本头文件内才能被所有引用处可见。
 * ========================================================================= */
#define ICM42688_TEST_TIME_STUB      /* ICM42688 相关函数计时 (BurstRead/ParseBurst/PushRawToShm) */
#define ICM20602_TEST_TIME_STUB      /* ICM20602 相关函数计时 (同上) */
#define ARBITRATE_ETC_TEST_TIME_STUB /* 仲裁/环缓冲/健康监控公共函数计时 */

/* ======================= 性能统计结构 ======================= */
typedef struct {
    uint32_t last_cycles;   /**< 最近一次执行消耗周期数 */
    uint32_t min_cycles;    /**< 历史最小周期数 */
    uint32_t max_cycles;    /**< 历史最大周期数 */
    uint64_t sum_cycles;    /**< 周期累加总和 */
    uint32_t sample_cnt;    /**< 采样计数 */
} FuncPerf_t;

/* ======================= 被测函数索引（自然数组编号） =======================
 * 0 起为各被测函数编号，末尾 PERF_IDX_COUNT 为数组大小（勿删）。
 * 后续新增被测函数：在 PERF_IDX_COUNT 之前追加一行即可，perf_stats[] 自动扩容。
 * AI 分析时只需把本 enum 编号 + 物理含义交给它，即可直接换算执行时间。 */
typedef enum {
    PERF_IDX_ICM42688_BURSTREAD = 0,   /* ICM42688_BurstRead             : SPI 突发读 */
    PERF_IDX_ICM42688_PARSEBURST,      /* ICM42688_ParseBurst            : 6 通道 PT2 滤波 + 标校补偿 */
    PERF_IDX_ICM42688_PUSHRAWTOSHM,    /* ICM42688_PushRawToShm          : 原始 ADC 推 SHM */
    PERF_IDX_ICM20602_BURSTREAD,       /* ICM20602_BurstRead             : SPI 突发读 */
    PERF_IDX_ICM20602_PARSEBURST,      /* ICM20602_ParseBurst            : 6 通道 PT2 滤波 + 标校补偿 */
    PERF_IDX_ICM20602_PUSHRAWTOSHM,    /* ICM20602_PushRawToShm          : 原始 ADC 推 SHM */
    PERF_IDX_RINGBUFF_ENQUEUEFRAME,    /* AFCSensorRingBuff_EnqueueFrame : 帧入环 */
    PERF_IDX_MEMSDATAARBITRATE,        /* MemsDataArbitrate              : 双余度仲裁 */
    PERF_IDX_RINGBUFF_PUSH,            /* M33RingBuff_Push               : 压本地环 */
    PERF_IDX_HEALTHMONITOR_END,        /* M33HealthMonitor_End           : 健康监控收尾 */
    PERF_IDX_ANGVEL_CTRL_LOOP,         /* AngularVelocityCtrlLoop 全环   : 2kHz 速率稳定层端到端 (子函数合计 vs 全环 差额定位) */
    PERF_IDX_RATE_STAB_PID,            /* AfcRateStabLayerRun PID 步(BfRatePid_Step)   : 周期数 */
    PERF_IDX_RATE_STAB_MIXER,          /* AfcRateStabLayerRun 混控步(SimpleQuadXMixer) : 周期数 */
    PERF_IDX_RATE_STAB_TOTAL,          /* AfcRateStabLayerRun 全环(入口→出口)         : 周期数 */
    PERF_IDX_COUNT                     /* ← 数组大小（勿删，置于末尾） */
} EPerfIdx_t;

/* 全局性能统计数组（定义于 AFCTask.c，仅此一份；volatile 防优化删除）。
 * 仅当任一分组宏开启时才声明/定义，关闭时连同符号一起被预处理器移除，Release 零足迹。 */
#if defined(ICM42688_TEST_TIME_STUB) || \
    defined(ICM20602_TEST_TIME_STUB) || \
    defined(ARBITRATE_ETC_TEST_TIME_STUB)
extern volatile FuncPerf_t perf_stats[PERF_IDX_COUNT];
#endif

/* ======================= 埋点辅助宏 ======================= */
/* 仅在对应 TEST_TIME_STUB 宏开启的 #ifdef 块内调用；
 * 三个分组宏均未定义时，以下宏永不展开，Release 版本零开销、零命名污染。 */
#if defined(ICM42688_TEST_TIME_STUB) || \
    defined(ICM20602_TEST_TIME_STUB) || \
    defined(ARBITRATE_ETC_TEST_TIME_STUB)

/* 入口：读一次 DWT->CYCCNT 保存起始周期 (须置于函数首条语句) */
#define PERF_START() \
    uint32_t _perf_t_start = DWT->CYCCNT

/* 出口：读一次 DWT->CYCCNT，更新 last/max/sum/sample_cnt (置于每个 return 前) */
#define PERF_END(idx) \
    do { \
        uint32_t _perf_t_end = DWT->CYCCNT; \
        uint32_t _perf_cycles = (_perf_t_end - _perf_t_start); \
        perf_stats[idx].last_cycles = _perf_cycles; \
        if (_perf_cycles > perf_stats[idx].max_cycles) { \
            perf_stats[idx].max_cycles = _perf_cycles; \
        } \
        if (perf_stats[idx].sample_cnt == 0U || \
            _perf_cycles < perf_stats[idx].min_cycles) { \
            perf_stats[idx].min_cycles = _perf_cycles; \
        } \
        perf_stats[idx].sum_cycles += (uint64_t)(_perf_cycles); \
        perf_stats[idx].sample_cnt++; \
    } while (0)

/* 直接向 perf_stats[idx] 落盘一次周期采样 (min/avg/max)。
 * 供「非 PERF_START/PERF_END 包裹的整段测量」使用——典型如 AngularVelocityCtrlLoop
 * 全环耗时由 M33HealthMonitor_Start/End 记录起止、M33HealthMonitor_End 算好 execCycles
 * 后调用本函数落盘，补齐子函数级埋点无法覆盖的「端到端」维度。 */
static inline void PerfRecordCycles(uint32_t idx, uint32_t cycles)
{
    perf_stats[idx].last_cycles = cycles;
    if (cycles > perf_stats[idx].max_cycles) {
        perf_stats[idx].max_cycles = cycles;
    }
    if (perf_stats[idx].sample_cnt == 0U || cycles < perf_stats[idx].min_cycles) {
        perf_stats[idx].min_cycles = cycles;
    }
    perf_stats[idx].sum_cycles += (uint64_t)cycles;
    perf_stats[idx].sample_cnt++;
}

#endif /* any TEST_TIME_STUB */

#endif /* __AFC_TEST_TIME_PERFORMANCE_H__ */
