/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7InitA35Para.c
 * 版    本 ： V1.03.260901
 * 描    述 ： AFC-7 A35侧共享内存初始化入口 + M33 心跳模拟测试桩
 *
 *  阶段二重构 (跨核心跳打通)：
 *    - 旧 64KB/10 分区 (OFS_*) 参数加载与事件日志等待已废止
 *    - 新流程仅负责 mmap 新 32KB/11 分区共享内存, 交由 AFC7SharedMemMap 统一管理
 *    - 跨核心跳由 AFC7SystemManager 遥测后台线程经 FetchM33Status() 周期性提取, 不再阻塞等待
 *
 *  方案 B (测试态)：
 *    - InjectTestData2A35 由 AFC7SystemManager 的独立 50Hz 线程周期调用,
 *      模拟真实 M33 物理核心的异步心跳, 彻底解决单次注入"阅后即焚"时序死锁。
 *    - 首次调用一次性安全清零, 后续每次调用仅覆盖 M33 状态 + GPS 两个子通道。
 *
 *  后续阶段 (参数下发 / GCS 指令 / 遥测转发) 将基于新 11 分区继续迁移。
 *
 * 官    网 ： www.acecreator.com
 * 淘    宝 ： acecreator.taobao.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>   // clock_gettime / CLOCK_MONOTONIC

#include "AFC7InitA35Para.h"
#include "AFC7SharedMemMap.h"

// =========================================================================
// 主入口：AFC7InitA35Para
// =========================================================================
EAfc7InitResult AFC7InitA35Para(void)
{
    printf("\n========================================\n");
    printf("  AFC-7 A35 共享内存初始化 v1.3\n");
    printf("========================================\n\n");

    // 步骤 1: mmap 共享内存 (新 32KB/11 分区架构)
    if (!AFC7SharedMemMap_Init()) {
        AFC7InitA35Para_PrintResult(AFC7_INIT_ERR_MMAP);
        return AFC7_INIT_ERR_MMAP;
    }

    // 步骤 2: 输出结果
    AFC7InitA35Para_PrintResult(AFC7_INIT_OK);

    // 注意: g_pShmBase 不 munmap, 后续运行时仍需访问共享内存
    return AFC7_INIT_OK;
}

// =========================================================================
// 测试桩：模拟 M33 物理核心的异步心跳注入 (方案 B 的周期写端)
//   由 AFC7SystemManager 的 50Hz 独立线程周期调用；亦可被 mmap 初始化路径
//   首次调用，用于建立干净初态 + 注入首帧。
// =========================================================================
void InjectTestData2A35(volatile TAFC7SharedMemMap* pShmBase)
{
    if (pShmBase == NULL) {
        return;
    }

    // 首次调用一次性安全清零，杜绝上电残留脏数据被误判为有效帧 (永不调用 memset)
    static bool s_bShmCleared = false;
    if (!s_bShmCleared) {
        SharedMemSet32((volatile void*)pShmBase, 0, sizeof(TAFC7SharedMemMap));
        s_bShmCleared = true;
        // [DEBUG ANCHOR]: 测试桩首帧注入前已一次性安全清零整块 SHM。断点观察：
        //   s_bShmCleared==true (仅执行一次)、pShmBase 映射基址，确认无上电残留脏数据。
    }

    // 单调时标 (微秒)，与 SHM 广义时统约定一致
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    const uint64_t stampUs =
        (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;

    // 帧相位 (0..359°)，令航向在 QGC 中可见地"转动"，验证链路鲜活
    static uint32_t s_phaseDeg = 0;
    s_phaseDeg = (s_phaseDeg + 2u) % 360u;

    // =====================================================================
    // 1. M33 状态 (分区 2) —— 一键安全注入 (帧头寻址/锁存/时标/32位拷贝)
    // =====================================================================
    TM33StatusStru localM33 = {0};
    localM33.isM33Ready     = 1;
    localM33.m33LocalTimeUs = stampUs;
    localM33.fBattVoltageV  = 24.5f;
    localM33.fBattCurrentA  = 1.2f;
    localM33.u32FlightTimeS = (uint32_t)(stampUs / 1000000ULL);
    localM33.sysHealthStatus.bits.bSystemInitSts = 1;
    localM33.sysHealthStatus.bits.bArmedEnable   = 1;
    localM33.fRollDeg       = 15.0f;
    localM33.fPitchDeg      = 10.0f;
    localM33.fYawDeg        = (float)s_phaseDeg;

    SHMWriteData(&pShmBase->m33StatusPart.m33Status, &localM33, sizeof(localM33), stampUs);

    // =====================================================================
    // 2. GPS (分区 3 的 sGps 子通道) —— 满足 FetchGpsData 校验 (iFixStatus>=2)
    // =====================================================================
    TGpsData localGps = {0};
    localGps.u64TimeSampleUs = stampUs;
    localGps.u8TimeValidFlag = 1;
    localGps.iFixStatus      = 3;   // 3D 固定解
    localGps.u8NumSatellites = 12;
    localGps.dGpsLat         = 28.24;
    localGps.dGpsLon         = 112.98833;
    localGps.fGpsAlt         = 53.9f;
    localGps.fHeadDeg        = (float)s_phaseDeg;

    SHMWriteData(&pShmBase->sensPart.sGps.data, &localGps, sizeof(localGps), stampUs);
}

// =========================================================================
// 打印初始化结果
// =========================================================================
void AFC7InitA35Para_PrintResult(EAfc7InitResult result)
{
    printf("\n[AFC7] 初始化结果: ");
    switch (result) {
        case AFC7_INIT_OK:
            printf("成功 — 共享内存已映射, M33 心跳等待主循环提取\n");
            break;
        case AFC7_INIT_ERR_MMAP:
            printf("失败 — 共享内存映射失败\n");
            break;
        case AFC7_INIT_ERR_HW_PARA:
            printf("失败 — 硬件参数加载错误\n");
            break;
        case AFC7_INIT_ERR_CTRL_PARA:
            printf("失败 — 控制律参数加载错误\n");
            break;
        case AFC7_INIT_ERR_M33_TIMEOUT:
            printf("超时 — M33在%d秒内未完成初始化\n", AFC7_M33_INIT_TIMEOUT_S);
            break;
        case AFC7_INIT_ERR_M33_FAULT:
            printf("失败 — M33上报初始化故障\n");
            break;
        default:
            printf("未知错误 (%d)\n", result);
            break;
    }
}
