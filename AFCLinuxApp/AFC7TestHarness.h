/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7TestHarness.h
 * 版    本 ： V1.0.260801
 * 描    述 ： AFC-7 A35侧测试套件 — 独立验证用临时测试代码
 *
 *  使用方式:
 *    ① 取消 AFC7InitA35Para.h 中 #define AFC7_LINUX_APP_FUN_TEST 的注释
 *    ② cmake --build build -j4  (入口 A35AppMain.cpp 将跳过系统管家直接跑测试)
 *    ③ scp build/AFCLinuxApp root@192.168.0.10:~/
 *    ④ ssh root@192.168.0.10 ~/AFCLinuxApp
 *    ⑤ 测试完毕，重新注释该行即可
 *
 *  测试清单:
 *    1. 协议栈自检 — CRC16 正确性 / 帧打包解析往返 / 边界条件
 *    2. UDP Socket — 创建 / bind / 发送接收本地回环
 *    3. GCS 指令解析 — 消息ID → EGcsCommand 映射全覆盖
 *    4. 模态切换 — FLIGHT/SIMU/TEST 三模态切换逻辑
 *    5. 信号处理 — SIGINT/SIGTERM 退出流程
 *
 *  正式发布时只需关闭编译宏，无需删除本文件。
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#ifndef AFC7_TEST_HARNESS_H
#define AFC7_TEST_HARNESS_H

#include <stdint.h>
#include <stdbool.h>
#include "AFC7InitA35Para.h"  // 引入 AFC7_LINUX_APP_FUN_TEST 测试开关

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// 测试结果类型
// =========================================================================
typedef enum {
    AFC7_TEST_PASS = 0,
    AFC7_TEST_FAIL = 1,
    AFC7_TEST_SKIP = 2,   // 条件不满足(如无 root 权限, 无法 mmap)
} EAfc7TestResult;

// =========================================================================
// 测试套件入口
// =========================================================================

/**
 * @brief 执行全部测试套件 (由 A35AppMain.cpp 中测试注入钩子调用)
 * @return 0=全部通过, 非0=有失败项
 */
int AFC7TestHarness_Run(void);

// =========================================================================
// 各测试模块 (也可独立调用)
// =========================================================================

// 测试1: 协议栈自检 (纯软件, 不需要硬件/root)
EAfc7TestResult AFC7Test_Protocol(void);

// 测试2: GCS指令路由 (纯软件, 不需要硬件/root)
EAfc7TestResult AFC7Test_CmdRouting(void);

// 测试3: UDP Socket 创建与本地回环 (需要网络栈)
EAfc7TestResult AFC7Test_UdpSocket(void);

// 测试4: 共享内存读写 (需要 root + /dev/mem)
EAfc7TestResult AFC7Test_ShmAccess(void);

// 测试5: 模态切换逻辑 (纯软件)
EAfc7TestResult AFC7Test_ModeSwitch(void);

// 测试6: 信号处理退出流程 (交互式, 手动 Ctrl-C)
EAfc7TestResult AFC7Test_SignalHandler(void);

// 测试7: M33 监控数据实时探针 (SHM Snoop) — 20Hz 原地打印分区2 融合姿态(fRollDeg/fPitchDeg/fYawDeg+FrameSeq)与分区4 加速度/耗时 (需要 root + M33 推流)
EAfc7TestResult AFC7Test_M33MonitorSnoop(void);

// 测试8: SHM 分区1 系统参数探针 (SysParams Snoop) — 周期打印安装旋转与产品ID (需要 root)
EAfc7TestResult AFC7Test_SysParamsSnoop(void);

#ifdef __cplusplus
}
#endif

#endif // AFC7_TEST_HARNESS_H
