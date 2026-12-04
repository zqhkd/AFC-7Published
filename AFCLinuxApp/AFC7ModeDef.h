/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7ModeDef.h
 * 版    本 ： V1.01.260801
 * 描    述 ： AFC-7 A35侧工作模态定义
 *           模态切换由地面站通过网口/串口下发指令，运行时可灵活改变
 * 官    网 ： www.acecreator.com
*****************************************************************************/
#ifndef AFC7_MODE_DEF_H
#define AFC7_MODE_DEF_H

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// A35 工作模态枚举
// =========================================================================
typedef enum {
    AFC7_MODE_FLIGHT = 0,  // 飞行模式（默认）：GCS桥接 + 集群通信 + 遥测转发
    AFC7_MODE_SIMU   = 1,  // 仿真模式：TSN仿真桥接（接收仿真传感器，回传执行指令）
    AFC7_MODE_TEST   = 2,  // 测试模式：硬件模块检测 + 传感器标定/测试 + 接口验证
    AFC7_MODE_COUNT        // 模态总数（边界检查用）
} EAfc7WorkMode;

// 模态名称（日志输出用）— 唯一定义在 AFC7ModeDef.c
extern const char* const g_Afc7ModeNames[];

// 默认启动模态
#define AFC7_DEFAULT_MODE  AFC7_MODE_FLIGHT

#ifdef __cplusplus
}
#endif

#endif // AFC7_MODE_DEF_H