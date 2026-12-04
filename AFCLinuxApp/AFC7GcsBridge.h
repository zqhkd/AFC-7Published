/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7GcsBridge.h
 * 版    本 ： V1.0.260731
 * 描    述 ： 地面站通信桥接模块（A35侧唯一的对外命令接口）
 *
 *  AFC-7没有挂接显示器，所有人机交互通过本模块经网口/串口完成：
 *   - 接收地面站指令：模式切换、测试选择、参数读写、传感器标定等
 *   - 将M33遥测数据和事件日志转发给地面站
 *   - 通信协议：自定义二进制协议或MAVLink，通过ENET1 TSN
 * 官    网 ： www.acecreator.com
*****************************************************************************/
#ifndef AFC7_GCS_BRIDGE_H
#define AFC7_GCS_BRIDGE_H

#include <stdint.h>
#include <stdbool.h>
#include "AFC7ModeDef.h"

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// GCS指令类型（所有远程操作均通过此枚举路由）
// =========================================================================
typedef enum {
    GCS_CMD_NONE           = 0,   // 无指令
    GCS_CMD_MODE_FLIGHT    = 1,   // 切换到飞行模式
    GCS_CMD_MODE_SIMU      = 2,   // 切换到仿真模式
    GCS_CMD_MODE_TEST      = 3,   // 切换到测试模式
    GCS_CMD_TEST_LED       = 10,  // 测试项: LED
    GCS_CMD_TEST_IMU       = 11,  // 测试项: IMU传感器
    GCS_CMD_TEST_GPS       = 12,  // 测试项: GPS模块
    GCS_CMD_TEST_MAG       = 13,  // 测试项: 磁力计
    GCS_CMD_TEST_BARO      = 14,  // 测试项: 气压计
    GCS_CMD_TEST_SBUS      = 15,  // 测试项: SBus遥控器
    GCS_CMD_TEST_PWM       = 16,  // 测试项: PWM输出(电机/舵机)
    GCS_CMD_TEST_SHM       = 17,  // 测试项: 共享内存读写
    GCS_CMD_CALIB_START    = 20,  // 开始传感器标定
    GCS_CMD_CALIB_STATUS   = 21,  // 查询标定状态
    GCS_CMD_PARA_READ      = 30,  // 读取飞控参数
    GCS_CMD_PARA_WRITE     = 31,  // 写入飞控参数
    GCS_CMD_SYS_REBOOT     = 99,  // 系统重启
} EGcsCommand;

// =========================================================================
// API
// =========================================================================

// 初始化GCS桥接（网口/串口监听）
bool AFC7GcsBridge_Init(void);

// 轮询地面站指令（非阻塞，每次调用检查是否有新指令）
// 返回收到的指令类型，GCS_CMD_NONE表示无新指令
EGcsCommand AFC7GcsBridge_PollCommand(void);

// 将M33遥测数据（OFS_NAV_OUT）转发给地面站
void AFC7GcsBridge_SendTelemetry(void);

// 向地面站发送一条日志/状态消息
void AFC7GcsBridge_SendLog(const char* message);

// [阶段三] 通过 MAVSDK 向 QGC 上报电池电压与系统就绪标志
//  voltageV: 电池电压 (V), 例如 24.5
//  isReady:  M33 系统就绪标志 (来自 SHM 心跳)
void AFC7GcsBridge_PublishBattery(float voltageV, bool isReady);

// 清理
void AFC7GcsBridge_Deinit(void);

#ifdef __cplusplus
}
#endif

#endif // AFC7_GCS_BRIDGE_H