/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCTestHarness.h
 * 版    本 ： V7.02.260904
 * 描    述 ： AFC-7 双核共享内存核心机制孤立与极限抗压测试桩 (测试入口声明)
 *
 * 迁移说明：本模块由 AFCTarget260722 的 M33ShareMemRunTest() 迁移而来，
 *          已适配最新 Common/ 11 分区 SHM 契约 (gp_AFC7ShmMap 强类型寻址)。
 *****************************************************************************/
#ifndef __AFC_TEST_HARNESS_H__
#define __AFC_TEST_HARNESS_H__

#include <stdint.h>

/* 测试模式枚举 (与历史 M33ShareMemRunTest 语义一一对应) */
typedef enum {
    AFC_TEST_RX_SINGLE     = 1,  /* 单次接收 (A35→M33, 分区5 navCmdPart)        */
    AFC_TEST_TX_SINGLE     = 2,  /* 单次发送 (M33→A35, 分区2 m33StatusPart)      */
    AFC_TEST_RX_BURST      = 3,  /* 高频连续接收压测 (A35 1ms 狂发, M33 无锁监听) */
    AFC_TEST_TX_BURST      = 4,  /* 高频连续发送压测 (M33 1ms 注入 10000 帧)      */
    AFC_TEST_EVENT_STREAM  = 5,  /* 事件流 RingBuffer 压测 (分区11 综合事件监测)  */
} EAfcTestMode;

/* 双核通信核心机制孤立与极限抗压测试桩入口。
 * 必须在 main() 硬件初始化完成之后、FreeRTOS 启动 (osKernelStart()) 之前调用；
 * 内部为 while(1) 测试状态机，单模式跑完后停在断点标记处，不会自行返回。 */
void AFCTestHarnessRun(int testMode);

/* 本地标校测试桩总开关：A35 标定引擎 / QGC 解锁接通后，注释掉本宏即可整体拆除 */
//#define AFC7_CALIB_LOCAL_TEST

#ifdef AFC7_CALIB_LOCAL_TEST
/* 向 SHM 分区9 写入固定标定参数，模拟 A35 标定引擎下发（A35 接通后删除） */
void CalibTestStubWriteShm(void);
/* 返回要注入的 ARM 指令（AFC7_ARMCMD_NONE 表示本拍不注入）；上电延时 2s 后返回一次 AFC7_ARMCMD_ARM */
uint8_t CalibTestStubInjectArm(void);
#endif

/* 本地控制参数测试桩总开关：本地调试时把默认控制参数强行加载到 SHM 分区7；
 * A35/QGC 在线调参接通后，注释掉本宏即可整体拆除，改走真实 A35→SHM 通道。 */
//#define AFC7_CTRL_PARAM_LOCAL_TEST

#ifdef AFC7_CTRL_PARAM_LOCAL_TEST
/* 向 SHM 分区7 写入默认控制参数（速率稳定层 PID + 混控矩阵 + 运动控制层姿态/定高），模拟 A35/QGC 下发 */
void CtrlParamTestStubWriteShm(void);
#endif

#endif /* __AFC_TEST_HARNESS_H__ */