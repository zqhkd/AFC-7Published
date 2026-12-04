/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7InitA35Para.h
 * 版    本 ： V1.02.260816
 * 描    述 ： A35侧共享内存初始化模块（阶段二：跨核心跳打通）
 *
 *  【测试开关】取消下面这行注释即可启用 A35 独立测试模式:
 *    跳过M33等待 → 直接进入主循环 → 可选运行测试套件
 *    测试完毕重新注释掉即可恢复生产模式，对最终程序零影响。
 * 官    网 ： www.acecreator.com
 * 淘    宝 ： acecreator.taobao.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#ifndef AFC7_INIT_A35_PARA_H
#define AFC7_INIT_A35_PARA_H

// <<<< 测试开关: 注释掉此行即可关闭 A35 独立测试模式 >>>>
// 【排查 M33 调试干扰时关闭：AFC7_LINUX_APP_FUN_TEST 会启动 50Hz TestInjectLoop，
//   向 SHM 写入伪 M33 数据，与真实 M33 抢写同一 SHM，导致遥测脏数据 + A35 空转】
// #define AFC7_LINUX_APP_FUN_TEST

// <<<< QGC 传感器观测开关: 注释掉对应行即可关闭该传感器数据上行 QGC >>>>
//   定义 ICM42688_TO_QGC_DETECT → 主惯导 ICM42688 全量数据 (6轴加计+陀螺+温度)
//                                经 HIGHRES_IMU (msg 105) 上行，QGC Analyze→IMU 面板可见。
//   定义 ICM20602_TO_QGC_DETECT → 备惯导 ICM20602 全量数据 (6轴加计+陀螺+温度)
//                                经 HIGHRES_IMU (msg 105, id=1) 上行，QGC Analyze→IMU 面板可见。
#define ICM42688_TO_QGC_DETECT
#define ICM20602_TO_QGC_DETECT

#include <stdint.h>
#include <stdbool.h>

#include "../Common/AFCSHMPartition.h" 
#include "../Common/AFCSHMTransfer.h" 

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// 初始化返回状态
// =========================================================================
typedef enum {
    AFC7_INIT_OK            = 0,   // 初始化成功，M33已完成全部初始化
    AFC7_INIT_ERR_MMAP      = -1,  // /dev/mem mmap 失败
    AFC7_INIT_ERR_HW_PARA   = -2,  // 硬件参数加载/校验失败
    AFC7_INIT_ERR_CTRL_PARA = -3,  // 控制律参数加载/校验失败
    AFC7_INIT_ERR_M33_TIMEOUT = -4,// 等待M33就绪超时
    AFC7_INIT_ERR_M33_FAULT = -5,  // M33上报故障
} EAfc7InitResult;

// 默认参数文件路径（板端 /home/root/afc7Config/ 目录，root 用户主目录下）
#define AFC7_PARA_DIR           "/home/root/afc7Config"

// M33初始化超时（秒）
#define AFC7_M33_INIT_TIMEOUT_S 30

// =========================================================================
// API 声明
// =========================================================================

/**
 * @brief A35侧共享内存初始化主入口
 *
 * 工作流程 (阶段二)：
 *   1. mmap /dev/mem → 0x812F9000 (32KB/11 分区共享内存, sizeof(TAFC7SharedMemMap))
 *      - 由 AFC7SharedMemMap_Init() 完成, 结果写入全局 g_pShmBase
 *   2. 返回 AFC7_INIT_OK
 *
 * 跨核心跳由 AFC7SystemManager 遥测后台线程经 FetchM33Status() 周期性非阻塞提取,
 * 不再在此处阻塞等待 M33 事件日志。
 *
 * @return EAfc7InitResult 初始化结果
 */
EAfc7InitResult AFC7InitA35Para(void);

void InjectTestData2A35(volatile TAFC7SharedMemMap* pShmBase);
/**
 * @brief 打印初始化结果的人类可读信息
 */
void AFC7InitA35Para_PrintResult(EAfc7InitResult result);

#ifdef __cplusplus
}
#endif

#endif // AFC7_INIT_A35_PARA_H