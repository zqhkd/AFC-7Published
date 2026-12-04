/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： A35AppMain.cpp
 * 版    本 ： V0.10.260820
 * 描    述 ： AFC-7 A35 侧主入口 —— 首个极简端到端联通闭环示例
 *
 * 启动流程：
 *   1. 安装退出信号处理器 (SIGINT / SIGTERM，兼容 Ctrl+C 与 systemd)
 *   2. [测试注入钩子] 开启 AFC7_LINUX_APP_FUN_TEST 后：
 *       ./AFCLinuxApp --selftest → 跑纯软件自检套件 (AFC7TestHarness) 后退出
 *       ./AFCLinuxApp           → 交互式 HIL 联调 (mock M33 + 上行指令闭环)
 *   3. AFC7SystemManager::Init() —— 打通 MAVSDK(QGC) + SHM(M33)
 *   4. 主循环挂起等待退出信号 (遥测在后台线程运行)
 *   5. 收到信号后优雅清理退出
 *
 * 说    明：本文件取代旧 C 主入口 main.c，该文件已删除。
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#include "AFC7SystemManager.hpp"

// 测试套件为 C 语言实现，头文件内已自带 extern "C" 包裹。
// 该头同时引入 AFC7InitA35Para.h，测试开关 AFC7_LINUX_APP_FUN_TEST 即由此可见，
// 故必须无条件包含（宏关闭时 AFC7TestHarness.c 编译为空单元，零开销）。
#include "AFC7TestHarness.h"
  
#include <csignal>
#include <cstdio>
#include <cstring>   // strcmp (测试钩子参数解析)

#include <unistd.h>  // sleep()

// =========================================================================
// 全局退出标志 (信号处理器只置位，不调用非异步安全函数)
// =========================================================================
static volatile sig_atomic_t g_stopSignal = 0;

static void HandleSignal(int sig) {
    (void)sig;
    g_stopSignal = 1;
}

// =========================================================================
// 主入口
// =========================================================================
int main(int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    setvbuf(stdout, NULL, _IONBF, 0);   // 强制 printf 就会退化成最原始的直写模式（Unbuffered）

    printf("==================================================\n");
    printf("  AFC-7 A35 端到端联通闭环示例 (v0.10)\n");
    printf("  QGC(udp:14550) ⇄ A35(MAVSDK) ⇄ SHM(32KB) ⇄ M33\n");
    printf("==================================================\n");

    // 1. 安装退出信号处理器
    signal(SIGINT, HandleSignal);   // Ctrl+C
    signal(SIGTERM, HandleSignal);  // systemd / kill

#ifdef AFC7_LINUX_APP_FUN_TEST
    // [测试注入钩子] 传 --selftest → 跑纯软件自检套件 (AFC7TestHarness) 后退出；
    // 传 --snoop → 跑 SHM 分区1 系统参数探针 (观测安装旋转配置同步)；
    // 否则继续走系统管家（交互式 HIL 联调：mock M33 遥测注入 + 上行指令闭环）。
    if (argc > 1 && strcmp(argv[1], "--selftest") == 0) {
        printf("[A35-MAIN] 运行纯软件自检套件 (AFC7TestHarness) ...\n");
        return AFC7TestHarness_Run();
    }
    if (argc > 1 && strcmp(argv[1], "--snoop") == 0) {
        printf("[A35-MAIN] 运行 SHM 分区1 系统参数探针 (SysParams Snoop) ...\n");
        return AFC7Test_SysParamsSnoop();
    }
#endif

    // 2. 初始化系统管家 (全部资源在启动阶段预分配)
    AFC7SystemManager manager;
    if (!manager.Init()) {
        fprintf(stderr, "[A35-MAIN] 系统管家初始化失败，退出\n");
        return 1;
    }

    // 3. 主循环挂起：遥测在后台线程运行，此处仅等待退出信号
    while (!g_stopSignal) {
        sleep(1);
    }

    // 4. 优雅清理
    printf("[A35-MAIN] 收到退出信号，正在清理...\n");
    manager.Deinit();
    printf("[A35-MAIN] 正常退出\n");
    return 0;
}