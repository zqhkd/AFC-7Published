/******************** (C) COPYRIGHT 2019 ACE Tech Co.*************************

作    者 ： 曾庆华

文 件 名 ： AFCTask.c

版    本 ： V7.01.260601

描    述 ： AFC-7任务管理模块 (单机最简调试无错标准基准)
*****************************************************************************/

#define CURRENT_FILE_NO   2
#include "LogSysRunSts.h"
// PRINT_FILE_MAP()

#include "cmsis_os2.h"
#include "i2c.h"
#include "tim.h"
#include <string.h> // memcpy 必须


#include "AFCGlobalDef.h"
#include "AFCGlobalVar.h"

#include "AFCTask.h"
#include "M33RingBuff.h"
#include "AFCSensSampRingBuff.h"
#include "AFCGpsCom.h"      /* GpsService (上电自动配置 + 超时检测，10Hz 任务上下文) */
#include "AFCRcCom.h"       /* g_rcChUs / g_bRcFailsafe —— 遥控通道与失控标志，供运动控制层消费 */
#include "ACGCommonAPI.h"
#include "ICM42688.h"
#include "ICM20602.h"
#include "IST8310.h"
#include "DPS310.h"
#include "MTF02.h"
#include "MemsImuPro.h"   /* MemsLowPassFilterInit / MemsDataArbitrate */
#include "MemsImuCalib.h" /* MemsImuCalibInit / MemsImuCalibStateMachineStep / MemsImuCalibSetCalib / GetPhase / GetFaultMask */
#include "MemsMagCalib.h" /* MemsMagCalibInit / MemsMagCalibSetCalib —— 磁标定补偿 */
#include "AFC7FaultCheck.h" /* AFC7_FaultCheckAccel 等 —— 硬故障检测（底层阈值 + 边沿上报） */
#include "AFCTestPerfObs.h" /* DWT CYCCNT 周期埋点 (仅 ARBITRATE_ETC_TEST_TIME_STUB 开启时生效) */
#include "AFCTestCorrObs.h" /* obs_corr 正确性观察值 (仅 AFC7_DIAG_CORRECTNESS_OBS 开启时生效) */
#include "SimuAlgorithm.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

// 引入共享内存底层驱动 API (新架构)
#include "AFCSHMComm.h"
#include "AFCMotor.h"         /* 执行器统一抽象层（readMotorFromShm：分区1 机架电机配置纯读 + bInitMotorAllFromCfg + 电机测试请求） */
#include "AFCRateStabLayer.h" /* 2kHz 速率稳定层（Betaflight 速率 PID + X 混控，默认 Shadow Mode） */
#include "AFCRateStabCmd.h" /* 运动控制层 → 速率稳定层 同核无锁指令缓冲（rateSpDegS + thrustSpNorm + 解锁/着陆标志） */
#include "AFCMotionCtrlLayer.h"  /* 50Hz 运动控制层（BF 姿态角 P + AFC-6 位置/定高串级 + 状态机） */
#include "Afc6CfEstimator.h"  /* 首飞互补滤波估计器（IAfcNavEstimator 实例 g_Afc6CfEstimator） */
#include "AFCArming.h"        /* AfcArmingIsArmed —— 运行时解锁状态真源（电机测试/ESC 标校安全门控） */
#include "AFCNavRouter.h"     /* 导航量测路由（采集→融合 SPSC 通道，B4） */
#include "AFCNavAdapters.h"   /* 传感器量测适配器（驱动→TNavMeasPacket→路由，B3） */
#include "AFCControlParam.h" /* TAfcCtrlParamShm（ReloadCtrlParamFromShm 读分区7 float 参数区） */

#define MAX_WAIT_MS          120000U

#ifndef __FAST_BSS
#define __FAST_BSS
#endif

// =========================================================================
// 全局变量定义
// =========================================================================
/* 64-bit 单调微秒时标累加器（方案A）
 *   —— 仅由 2kHz 速率稳定层中断（AngularVelocityCtrlLoop 首部）独占累加写入，
 *      其余任务/中断一律只读 GetM33StampTimeUs()。单写者，无锁、无临界区。
 *   —— 无符号减法天然处理 DWT CYCCNT 的 32 位回绕；64 位累加消除 ~10.7s 回绕。 */
static uint32_t s_lastCycCnt = 0;
static uint64_t s_accumCycles = 0;
static uint32_t s_cyclesPerUs = 0;

/* ==========================================================================
 * DWT CYCCNT 周期埋点性能统计数组 (唯一定义点，索引见 AFCTestPerfObs.h)
 *   —— volatile 防止编译器优化删除计时代码；稳定运行后经 GDB 读取。
 *   —— 仅当 ICM42688/ICM20602/ARBITRATE_ETC_TEST_TIME_STUB 任一组开启时被写入；
 *      三个宏全关时连同符号整体被预处理器移除，Release 零足迹。
 * ========================================================================== */
#if defined(ICM42688_TEST_TIME_STUB) || \
    defined(ICM20602_TEST_TIME_STUB) || \
    defined(ARBITRATE_ETC_TEST_TIME_STUB)
volatile FuncPerf_t perf_stats[PERF_IDX_COUNT] = {0};
#endif

/* 飞控板→无人机机体安装旋转（慢环 ReloadSysParamsFromShm 从 SHM 分区1 载入，2kHz ISR 只读；
 * 单字节 volatile，读写天然原子，无需临界区。extern 声明见 AFC7BoardConfig.h）。 */
volatile uint8_t g_u8BoardToBodyRotation = AFC7_ROTATION_NONE;

/* 无人机配置参数 M33 本地缓存（A35 侧 afc7Config.json 唯一真源，经 SHM 分区1 T_SHM_SysParams
 * 下发；启动期 ReloadSysParamsFromShm 读取缓存，运行期仅读，M33 不再本地管理/持久化）。
 * 缺省值与 A35 AFC7InitSysParamsToShm 的启动缺省保持一致。 */
volatile uint8_t  g_u8RcProtocol = AFC7_RC_PROTO_SBUS;   /* 缺省 SBUS，与 AFC-6 迁移前 initRc(RC_PROTO_SBUS) 一致 */
volatile uint16_t g_u16UavId     = 0U;
volatile uint32_t g_u32RunKey    = 0U;                   /* 运行密钥（A35 派生），配合 AFC7_PRODUCT_AUTH_CODE 做授权 */

/* 正确性观察值数组（唯一定义点，索引见 AFCTestCorrObs.h）
 *   —— 仅当 AFC7_DIAG_CORRECTNESS_OBS 开启时被写入，关闭时连同符号整体移除。 */
#ifdef AFC7_DIAG_CORRECTNESS_OBS
volatile uint32_t obs_corr[OBS_IDX_COUNT] = {0};
#endif

TImuData  g_sIMURingBuffer[32];
TBaroData g_sBaroRingBuffer[8];   
uint8_t   g_u8IMUWriteIdx = 0;
uint8_t   g_u8BaroWriteIdx = 0;

#define IMU_RB_CAPACITY 64U // 必须是 2 的幂次方 (容纳 16ms 历史数据)
static TImuData s_imuStorage[IMU_RB_CAPACITY];
static M33RingBuff_t g_imuRingBuff;

/* 分区4：M33 核信号监测与执行反馈 — 字段级锁存直写 (无整分区影子缓冲)
 * 各字段 (滤波值/仲裁值/健康监控) 在各自完成时刻经 SHMWriteData 独立推入
 * 对应子通道；sImuHealth 的 WCET 峰值等需跨帧保持的状态由文件内 s_health 承载。 */

static TNavControlCmdStru         g_LocalNavCmd;
static osThreadId_t   xCaptureTaskHandle;
static osThreadId_t   xAlgorithmTaskHandle;

bool g_bParamReadyFlag = false;

/* 配置来源标志（设计准则：默认 vs A35，随 m33Status.u8ConfigSource 上行 QGC）。
 * g_bSysParamsFromShm = 旋转+RC协议来自 A35；g_bRcCalibFromShm = RC 标校来自 A35。
 * 声明须在 pushFastStateToA35SharedRam 之前（该函数引用它们）。 */
static volatile bool g_bSysParamsFromShm = false;
static volatile bool g_bRcCalibFromShm  = false;

// 调试用本地仿真状态控制桩
bool bIsHilSimulationMode(void)         { return true; }
bool bIsA35CommandAvailable(void)       { return false; }

void pushFastStateToA35SharedRam(uint64_t time_us) {
    /* 分区2 上行：运动控制层融合态势（roll/pitch/yaw）与飞行状态（解锁/着陆）写入 SHM，
     * 供 QGC 姿态球/高度显示与 A35 智能算法消费自身状态。 */
    TAfcMotionCtrlState midState;
    AfcMotionCtrlLayerGetState(&midState);

    TM33StatusStru navData;
    memset(&navData, 0, sizeof(navData));
    navData.isM33Ready     = 1;
    navData.m33LocalTimeUs = time_us;
    navData.fRollDeg       = midState.rollDeg;
    navData.fPitchDeg      = midState.pitchDeg;
    navData.fYawDeg        = midState.yawDeg;
    navData.sysHealthStatus.bits.bSystemInitSts = 1;
    navData.sysHealthStatus.bits.bArmedEnable   = midState.bArmed ? 1U : 0U;
    navData.sysHealthStatus.bits.bLandComplete  = midState.bLandComplete ? 1U : 0U;
    navData.sysHealthStatus.bits.bMotorCfgValid = g_bMotorFromShm ? 1U : 0U;
    navData.sysHealthStatus.bits.bRcSeNotInit   = AfcMotionCtrlLayerGetRcSeNotInit() ? 1U : 0U;
    navData.u16MotorCalibMask                  = g_u16MotorCalibMask;
    navData.u8FlyMode                          = midState.u8FlyMode;   /* 模式回显 QGC */

    /* 配置来源位图（AFC7_CFGSRC_*）：bit=1 该配置来自 A35，0=板级默认。上行 QGC 显示。 */
    uint8_t cfgSrc = 0U;
    if (g_bMotorFromShm)    cfgSrc |= AFC7_CFGSRC_MOTOR;
    if (g_bRcCalibFromShm)  cfgSrc |= AFC7_CFGSRC_RC;
    if (g_bSysParamsFromShm) cfgSrc |= AFC7_CFGSRC_ROT;
    navData.u8ConfigSource = cfgSrc;

    /* present/enabled（在位 & 使能）：I2C/SPI 靠自检通过（g_bUsedOfXXX）；UART 器件靠「收到过帧」判定。
     * 未连接的光流/GPS/RC 不应显示成「present 但 Error」，而应显示「未连接/待确定」。 */
    uint32_t presentMask = 0U;
    if (g_bUsedOfICM42688 || g_bUsedOfICM20602) presentMask |= (AFC7_SENSOR_BIT_3D_GYRO | AFC7_SENSOR_BIT_3D_ACCEL);
    if (g_bUsedOfIST8310) presentMask |= AFC7_SENSOR_BIT_3D_MAG;
    if (g_bUsedOfDPS310)  presentMask |= AFC7_SENSOR_BIT_ABS_PRESSURE;
    if (g_bUsedOfGps   && g_gpsFrameCnt   > 0U) presentMask |= AFC7_SENSOR_BIT_GPS;
    if (g_bUsedOfRc    && g_rcFrameCnt    > 0U) presentMask |= AFC7_SENSOR_BIT_RC;
    if (g_bUsedOfMTF02 && g_mtf02FrameCnt > 0U) presentMask |= AFC7_SENSOR_BIT_OPTICAL_FLOW;

    navData.u32SensorPresentMask = presentMask;
    navData.u32SensorEnabledMask = presentMask;   /* enabled = present：当前所有在位器件均使能 */
    navData.u32SensorFaultMask   = AFC7_FaultCheckGetMask();   /* 稳态传感器故障位图（无帧/越界等后续故障） */

    UpdateM33StatusToShm(&navData);
}

// 补齐初始化所缺少的本地变量标记（非全局总线变量）
bool g_bUsedOfA35UAVPara = false;
// 共用总线使用标志
bool bSPI1IsUsing = false, bSPI4IsUsing = false;

/* =================== M33 算力监控私有状态 =================== */
static uint32_t s_isrStartCycles = 0;
static uint32_t s_lastEntryCycles = 0;
static TM33HealthStatus s_health = {0};  /* 分区4 imuPacket.sImuHealth 子通道影子 (WCET 峰值跨帧保持) */

static inline void M33HealthMonitor_Start(void)
{
    s_isrStartCycles = DWT->CYCCNT;
}

static inline void M33HealthMonitor_End(void)
{
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_START();
#endif
    uint32_t endCycles = DWT->CYCCNT;
    uint32_t execCycles = endCycles - s_isrStartCycles;
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    /* 全环端到端周期统计：补齐子函数级埋点无法覆盖的「整环」维度，用于子函数合计 vs 全环差额定位 */
    PerfRecordCycles(PERF_IDX_ANGVEL_CTRL_LOOP, execCycles);
#endif
    uint32_t periodCycles = s_isrStartCycles - s_lastEntryCycles;
    s_lastEntryCycles = s_isrStartCycles;

    /* 系统主频适配 (假设 SystemCoreClock 已正确定义) */
    uint32_t cyclesPerUs = SystemCoreClock / 1000000U;
    uint32_t expectedPeriodCycles = SystemCoreClock / 2000U; // 500μs 周期 (2kHz)

    if (cyclesPerUs == 0U) {
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PERF_END(PERF_IDX_HEALTHMONITOR_END);
#endif
        return; // 防御性除零保护
    }

    uint16_t execTimeUs = (uint16_t)(execCycles / cyclesPerUs);
    
    /* 计算周期抖动 Jitter */
    uint32_t jitterCycles = (periodCycles > expectedPeriodCycles) ? 
                            (periodCycles - expectedPeriodCycles) : 
                            (expectedPeriodCycles - periodCycles);
    uint16_t jitterUs = (uint16_t)(jitterCycles / cyclesPerUs);

    /* 更新分区4 imuPacket.sImuHealth 子通道影子 (经 AngularVelocityCtrlLoop 末尾独立推入 SHM) */
    s_health.u16IsrExecTimeUs = execTimeUs;
    s_health.u16IsrPeriodJitterUs = jitterUs;

    /* 峰值保持 WCET */
    if (execTimeUs > s_health.u16IsrMaxExecTimeUs) {
        s_health.u16IsrMaxExecTimeUs = execTimeUs;
    }

    /* 粗略 CPU Load (万分比) */
    s_health.u16CpuLoadBps = (uint16_t)((execCycles * 10000U) / expectedPeriodCycles);
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PERF_END(PERF_IDX_HEALTHMONITOR_END);
#endif
}

void initRealTaskPara(void)
{
    g_sRealTimeCount.check_flag = 0;
    g_sRealTimeCount.err_flag = 0;

    g_sRealTimeCount.ctlStep  = 0;
    g_sRealTimeCount.testStep = 0;
    g_sRealTimeCount.fcsM33Time = 0; 

    g_sRealTimeCount.cnt_OutTime = 0;
    g_sRealTimeCount.relTime2PPS = 0;

    g_sRealTimeCount.fcsM33Time_us  = 0;

    /* 单调微秒时标累加器初始化：从当前 DWT CYCCNT 起算，避免首拍累积历史大增量 */
    s_cyclesPerUs = SystemCoreClock / 1000000U;
    s_lastCycCnt  = DWT->CYCCNT;
    s_accumCycles = 0;
}

void vTaskRealTimeCount(void)
{
    g_sRealTimeCount.fcsM33Time++;
    g_sRealTimeCount.ctlStep++;
    g_sRealTimeCount.testStep++;

    g_sRealTimeCount.cnt_OutTime++;          
    g_sRealTimeCount.relTime2PPS++;

    if(g_sRealTimeCount.check_flag >= g_iSimulinkAlgorithmStep)  {
        g_sRealTimeCount.err_flag ++;
    }
    else  {
        g_sRealTimeCount.check_flag += 1;   
    }
}

/* 2kHz 速率稳定层中断单写者独占调用：累加 DWT CYCCNT 到 64 位，换算微秒写入 fcsM33Time_us */
static void M33TimeBaseAccumulate(void)
{
    uint32_t current = DWT->CYCCNT;
    uint32_t delta  = current - s_lastCycCnt;   /* 无符号减法天然处理 32 位回绕 */
    s_lastCycCnt = current;
    s_accumCycles += (uint64_t)delta;
    if (s_cyclesPerUs != 0U) {
        g_sRealTimeCount.fcsM33Time_us = s_accumCycles / s_cyclesPerUs;
    }
}

/* 全局统一微秒时标读取接口：只读，由 2kHz 中断单写者维护单调性 */
uint64_t GetM33StampTimeUs(void)
{
    return g_sRealTimeCount.fcsM33Time_us;
}

/**
 * @brief 掏空 IMU 环形缓冲区并执行均值降采样
 * @param pRingBuff  指向 M33 环形缓冲区句柄的指针
 * @param pOutImu    指向用于接收降采样计算结果的结构体指针
 * @return uint32_t  成功参与平均的原始帧数 (若为 0 说明缓冲区为空)
 */
static inline uint32_t MemsProcessImuDownSample(M33RingBuff_t *pRingBuff, TImuData *pOutImu)
{
    if (pRingBuff == NULL || pOutImu == NULL) {
        return 0;
    }

    TImuData tempImu;
    float sumGyro[3] = {0.0f, 0.0f, 0.0f};
    float sumAcc[3]  = {0.0f, 0.0f, 0.0f};
    uint32_t popCount = 0U;

    /* 连续掏空缓冲区，累加所有 4kHz 极速中断产出的健康样本 */
    while (M33RingBuff_Pop(pRingBuff, &tempImu)) {
        sumGyro[0] += tempImu.fGyro[0];
        sumGyro[1] += tempImu.fGyro[1];
        sumGyro[2] += tempImu.fGyro[2];
        
        sumAcc[0]  += tempImu.fAcc[0];
        sumAcc[1]  += tempImu.fAcc[1];
        sumAcc[2]  += tempImu.fAcc[2];
        popCount++;
    }

    /* 若有有效数据，计算算术平均值并更新到输出结构体 */
    if (popCount > 0U) {
        float invPopCount = 1.0f / (float)popCount; // 用乘法代替除法，优化 Cortex-M33 浮点运算
        
        pOutImu->u64TimeSampleUs = tempImu.u64TimeSampleUs; // 继承最后一帧的时标
        for (int i = 0; i < 3; i++) {
            pOutImu->fGyro[i] = sumGyro[i] * invPopCount;
            pOutImu->fAcc[i]  = sumAcc[i]  * invPopCount;
        }
    }

    return popCount;
}

/* ==========================================================================

线程一：独立传感器高频采集任务 (由根任务动态派生，最高优先级硬抢占)

========================================================================== */
/* 全局降采样 IMU 结构体，供算法线程安全读取 */
TImuData g_DownsampledImu = {0};

/* ===================== SensCap 停摆观测（常开水位，非测试桩） =====================
 * 根因修复验证用：SPSC 竞争曾致 SensCap 任务间歇停摆（仅 2kHz 惯组正常，DPS310/IST8310/
 * GPS 全停）。相邻两次 SensCap 调度的间隔正常应 ≈1~2ms；若停摆，间隔会突增。
 * GDB/OpenOCD 直读：g_sensCapMaxGapUs 应恒 ≈2~3ms、g_sensCapStallCnt 应恒 0。
 * 阈值 10ms：正常 1ms 基拍 + 2kHz 中断抢占的抖动远达不到，>10ms 必为真停摆。 */
#define SENS_CAP_STALL_GAP_US   10000U
#ifdef AFC7_OBS_SCEN_SENSCAP
volatile uint32_t g_sensCapMaxGapUs = 0;   /* 相邻两次 SensCap 调度间隔峰值 (us) */
volatile uint32_t g_sensCapStallCnt = 0;   /* 间隔 >10ms 的停摆次数（应恒 0） */
static uint64_t s_lastSensCapUs = 0;
#endif

/* 前向声明：IPC 动作指令消费 (定义于本文件后部，读分区9 actionReq) */
static void ProcessIpcActionReq(void);
/* 前向声明：A35 晚起时周期补读系统参数（定义于本文件后部，SensCap 任务内调用） */
static void SysParamsReloadFromShmIfNeeded(void);
/* 前向声明：标定参数版本号重载（定义于本文件后部，SensCap 任务内 10Hz 调用） */
static void ReloadSensorCalibFromShm(void);

void Task_AFCSensorCaptureEngine(void *argument)
{
    (void)argument;
    uint32_t u32CurrentTick = 0;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xBlock = pdMS_TO_TICKS(g_iMinSamplePeriod / 1000);

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xBlock);
        u32CurrentTick++;

        uint64_t u64QueryUs = GetM33StampTimeUs(); /* 保留：GetM33StampTimeUs() 有刷新时基的副作用 */

#ifdef AFC7_OBS_SCEN_SENSCAP
        /* 停摆观测：相邻两次调度间隔峰值 + 超阈值计数（根因修复后的长跑验证依据） */
        {
            uint64_t gapUs = u64QueryUs - s_lastSensCapUs;
            s_lastSensCapUs = u64QueryUs;
            if (gapUs > g_sensCapMaxGapUs) {
                g_sensCapMaxGapUs = (uint32_t)gapUs;
            }
            if (gapUs > SENS_CAP_STALL_GAP_US) {
                g_sensCapStallCnt++;
            }
        }
#endif

        /* 推进标校飞行阶段状态机 (STANDBY → ARMING 高频采陀螺零偏 → ARMED 放行解锁)。
         * 解锁/上锁请求由运动控制层 50Hz 慢环经 MemsImuCalibSetArmRequest 统一写入
         * (QGC + RC 手势 + 失控三源仲裁)，本任务仅 1kHz 消费推进状态机。
         * 关中断保护：内部 ResetGyro 的 memset 会与 2kHz 中断对 gyroCalib 的读写竞争。 */
        {
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            MemsImuCalibStateMachineStep();
            __set_PRIMASK(primask);
        }

        /* -------------------------------------------------------------
         * 1. 极致简洁的降采样调用：掏空 RingBuffer 并更新全局快照
         * ------------------------------------------------------------- */
        TImuData localNewSample;
        if (MemsProcessImuDownSample(&g_imuRingBuff, &localNewSample) > 0U) {
            
            // 轻量关中断保护全局降采样变量的原子赋值，防止算法线程发生读撕裂
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            
            g_DownsampledImu = localNewSample;
            g_DownsampledImu.u64TimeSampleUs = u64QueryUs; // 覆盖为当前线程调度时标
            
            __set_PRIMASK(primask);
        }

        /* -------------------------------------------------------------
         * 2. 执行其他慢速总线 (SPI/I2C/UART) 传感器的读取与解析
         * ------------------------------------------------------------- */
        // TODO: MS5525(I2C) 迁移为独立驱动后在此接入
        GpsService();   /* GPS 上电自动配置：M10 出厂 NMEA，2s 后下发 CFG-VALSET 切换 UBX NAV-PVT */
        FemtMesGPS_ReadAndPush(u32CurrentTick, u64QueryUs);  /* GPS SHM 上行（10Hz 周期） */
        GpsSatelliteReportService();   /* 卫星星空图上行（默认关；使能后内部 1Hz 节流，零飞行开销） */
        SBusRC_ReadAndPush(u32CurrentTick, u64QueryUs);      /* RC 遥控 SHM 上行（50Hz 周期，分区6 rcPart.rcData） */
        /* IPC 动作指令消费 (分区9 actionReq)：A35 下行 GPS 卫星上报使能等慢速指令，10Hz 轮询 */
        if ((u32CurrentTick % 100U) == 0U) {
            ProcessIpcActionReq();
            ReloadSensorCalibFromShm();         /* 标定参数版本号变化即重载（A35 标定后无需重启 M33 即生效） */
            motorReloadFromShmIfNeeded();       /* 冷上电 A35 晚于 M33 写分区1 电机配置：首次读到后补初始化 */
            SysParamsReloadFromShmIfNeeded();   /* 冷上电 A35 晚于 M33 写分区1 旋转/RC：首次读到后停止 */
            AFCNavAdapterPushGps();   /* GPS 速度/位置量测 → 路由（10Hz；SPSC 已修，不再停摆） */
        }

        /* 硬故障数据新鲜度检查：~1Hz（无数据/失联检测，2s 无更新判失联） */
        if ((u32CurrentTick % 1000U) == 0U) {
            AFC7_FaultCheckFreshness(&g_DownsampledImu);
        }

        /* 磁力计 IST8310：50Hz 周期读取 (1ms 基拍 % 20 = 20ms)。
         * 独立驱动自推 SHM 分区3 sensPart.sIST8310，无需经 ReadAndPush 包装。 */
        if ((u32CurrentTick % 20U) == 0U) {
            (void)IST8310_ReadData();
            AFCNavAdapterPushMag();   /* 50Hz 磁力计量测 → 路由 */
        }

        /* 气压计 DPS310：20Hz 周期读取 (1ms 基拍 % 50 = 50ms)。
         * 与 ICM20602 共用 SPI4，驱动内部读数据期间关中断 + 片选互斥，与 2kHz 速率稳定层无冲突。 */
        if ((u32CurrentTick % 50U) == 25U) { // DPS310 改成 (u32CurrentTick % 50U) == 25U。这样 DPS310 落在 tick 25/75/125…，与 IST8310 的 20 倍数永不相交（25 mod 20 = 5，50 mod 20 = 10，永不为 0），彻底错开。
            (void)DPS310_ReadData();
            AFCNavAdapterPushBaro();  /* 20Hz 气压高度量测 → 路由 */
        }

        /* 光流/测距 MTF02：20Hz 上行 SHM 分区3 sOptFlow (默认关，A35 经分区9 IPC 按需使能)。
         * 与 DPS310(%50==25) 错开落在 %50==0，永不相交。 */
        if ((u32CurrentTick % 50U) == 0U) {
            MTF02_PushToShm();
        }

        g_sRealTimeCount.fcsM33Time = u32CurrentTick;
    }
}

/* ==========================================================================
线程二：运动控制层主调度任务 (由根任务动态派生，中优先级)
   —— 250Hz 姿态角控制环（姿态估计 + BF 姿态角 P → rateSpDegS）
       + 50Hz 位置/速度/定高环（AFC-6 定高串级 + 状态机 + 参数更新 + 上行）
      输出经 AFCRateStabCmd 无锁原子桥下发 2kHz 速率稳定层。
========================================================================== */
/* 前向声明：从 SHM 分区7 读取在线控制参数（定义于本文件后部，与标定参数加载并列） */
static void ReloadCtrlParamFromShm(bool bArmed);
/* 前向声明：从 SHM 分区1 读取系统参数（板→体旋转 + 遥控协议 + UAV ID，定义于本文件后部） */
static void ReloadSysParamsFromShm(void);
/* 启动期把控制参数描述表写入 SHM 分区12（定义于 AlgLIB/Src/AFCControlParamDesc.c） */
extern void AfcCtrlParamDescWriteToShm(void);

/* RC 通道校准已下沉到 AFCRcCom.c（RcSetCalib / RcGetCalibratedUs），此处不再本地维护 s_rcCalib。 */

void Task_AFCSimulinkModelScheduler(void *argument)
{
    (void)argument;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xBlock = pdMS_TO_TICKS(4);   /* 250Hz 姿态角控制环（对齐 PX4 250Hz） */
    uint32_t slowDiv = 0U;                        /* 每 5 拍（20ms）跑一次 50Hz 慢环 */
    TNavStateBus  navState;                       /* 估计器输出统一导航状态（控制层唯一数据源） */
    TNavImuPacket imuPkt;                         /* IMU 包（首飞 CF 只用速率） */

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xBlock);
        g_sRealTimeCount.ctlStep++;
        uint64_t nowUs = GetM33StampTimeUs();

        if (g_bParamReadyFlag) {
            __disable_irq(); g_bParamReadyFlag = false; __enable_irq();
        }

        /* 1. 封装降采样 IMU 为统一 IMU 包并投递估计器（首飞 CF 只用速率，增量无效） */
        memset(&imuPkt, 0, sizeof(imuPkt));
        imuPkt.u64TimestampUs = g_DownsampledImu.u64TimeSampleUs;
        imuPkt.u32DtUs        = 4000U;            /* 250Hz 快环 4ms 积分间隔 */
        imuPkt.fGyroRadS[0]   = g_DownsampledImu.fGyro[0];
        imuPkt.fGyroRadS[1]   = g_DownsampledImu.fGyro[1];
        imuPkt.fGyroRadS[2]   = g_DownsampledImu.fGyro[2];
        imuPkt.fAccMss[0]     = g_DownsampledImu.fAcc[0];
        imuPkt.fAccMss[1]     = g_DownsampledImu.fAcc[1];
        imuPkt.fAccMss[2]     = g_DownsampledImu.fAcc[2];
        imuPkt.u8DeltaValid   = 0U;
        g_Afc6CfEstimator.pushImu(&imuPkt);

        /* 2. 50Hz 慢环预处理：读取高层指令/在线参数（安装旋转/遥控协议等地面配置已移至上电初始化，飞行期不再实时重载） */
        bool isSlow = ((++slowDiv % 5U) == 0U);
        if (isSlow) {
            GetNavControlCmdFromShm(&g_LocalNavCmd);

            {
                TAfcMotionCtrlState midState;
                AfcMotionCtrlLayerGetState(&midState);
                ReloadCtrlParamFromShm(midState.bArmed);
            }
        }

        /* 3. 排空导航量测路由（气压/磁力计/GPS 异步量测）→ 估计器 pushMeas */
        AFCNavRouterDrain();

        /* 4. 执行估计器（姿态 CF @250Hz + 高度 CF 随气压量测到达率）→ 统一导航状态 */
        g_Afc6CfEstimator.step(nowUs, &navState);

        /* 5. 250Hz 快环：姿态环（消费 navState + 本机 RC 通道）→ rateSpDegS（经 AFCRateStabCmd 原子下发） */
        uint16_t rcChUs[16];
        RcGetCalibratedUs(rcChUs);   /* 标校后 canonical us（CH1~8 标校，CH9~16 直通） */
        AfcMotionCtrlLayerStepFast(&navState, rcChUs);

        /* 6. 50Hz 慢环：位置/速度/定高环 + 状态机（消费 navState + 原始比力 + RC 通道/失控） */
        if (isSlow) {
            AfcMotionCtrlLayerStepSlow(&navState, &g_LocalNavCmd, &g_DownsampledImu, rcChUs,
                                       g_bRcFailsafe, 0.02f);

            /* 运动控制层态势与飞行状态上行 SHM 分区2（QGC 姿态球/高度 + A35 智能算法输入） */
            pushFastStateToA35SharedRam(g_sRealTimeCount.fcsM33Time_us);
        }
    }
}

/* ==========================================================================
从 SHM 分区1 读取系统参数 (T_SHM_SysParams)：板→体旋转 SENS_BOARD_ROT + 遥控协议 + UAV ID。
A35 侧 afc7Config.json 是唯一真源，经分区1 下发；M33 仅一次性读入本地缓存，
不再本地管理/持久化。串口反相不再下发（由协议极性 + 板级 AFC7_RCIN_HW_INVERTER 异或确定）。
各字段均为 ≤2 字节 volatile，读写天然原子，无需关中断
（板→体旋转由三个器件驱动 ICM42688/ICM20602/IST8310 的 2kHz 路径原子读取）。
========================================================================== */
static void ReloadSysParamsFromShm(void)
{
    TEnvelopeHeader     hdr;
    TSHMSysStatePayload payload;   /* 分区1 载荷 = sysState(12B) + sysParams(12B) + motorCfg(152B) + rcCalib(96B) = 272B */

    if (!SHMReadData(&hdr, &payload,
                     (volatile void *)&gp_AFC7ShmMap->sysStatePart.payload,
                     sizeof(payload))) {
        return;   /* 无新一致快照：A35 未推送，保持板级默认 */
    }

    g_u8BoardToBodyRotation = payload.sysParams.u8BoardToBodyRotation;
    g_u32RunKey             = payload.sysParams.u32RunKey;
    g_u16UavId              = payload.sysParams.u16UavId;

    /* 遥控协议只接受已实现值 (SBUS/CRSF/FPORT)：AUTO(0)/越界/旧版 A35 残留零值一律
     * 回落缺省 SBUS，避免 initRc() 误入 RcUartReconfig 路径对 SBUS 反相信号错误重配
     * 引发 USART 中断风暴。 */
    uint8_t proto = payload.sysParams.u8RcProtocol;
    if ((proto >= AFC7_RC_PROTO_SBUS) && (proto <= AFC7_RC_PROTO_FPORT)) {
        g_u8RcProtocol = proto;
    }

    /* RC 通道校准：QGC 遥控器校准页下发。有效（trim/max 非 0）则覆盖板级默认标校；
     * 全 0（A35 未启动/旧版未下发）则保留启动期已加载的板级默认标校（RcLoadBoardDefaultCalib）。 */
    if (payload.rcCalib.ch[0].u16TrimUs != 0U && payload.rcCalib.ch[0].u16MaxUs != 0U) {
        RcSetCalib(&payload.rcCalib);
        g_bRcCalibFromShm = true;
    }

    /* A35 已推送系统参数（旋转 + RC 协议 + UAV ID），标记为 A35 来源 */
    g_bSysParamsFromShm = true;
}

/* 冷上电时序兜底：A35 晚于 M33 启动时，启动期 ReloadSysParamsFromShm 读不到，
 * 由 10Hz 慢任务周期补读，直到首次读到 A35 配置（旋转+RC 协议）后停止。 */
static void SysParamsReloadFromShmIfNeeded(void)
{
    if (g_bSysParamsFromShm) {
        return;
    }
    ReloadSysParamsFromShm();
}

/* ==========================================================================
授权校验：根据运行密钥 g_u32RunKey + 产品授权码 P码 判定是否授权。
  A35 用「U码+Key码+P码+ID码+时间戳」派生运行密钥经 SHM 下发；M33 据此+P码做对称校验。
  【待实现】需与 A35 ComputeRunKey 算法对称（A35 生成 / M33 校验）。
  【受限策略暂不接线（2026-11-23 用户指示，不影响首飞）】未授权时的「限制最大油门/
  姿态角」等处置暂不接入控制回路；后续在混控 SimpleQuadXMixer_Step（油门上限）与
  姿态环 BfAttitudeAngleCtrl_Step（倾角上限）处按 bAfc7AuthValid() 收敛限幅即可。
  当前占位：运行密钥非 0 即视为已授权（仅联调打通链路用，正式授权方案务必替换）。
========================================================================== */
bool bAfc7AuthValid(void)
{
    (void)AFC7_PRODUCT_AUTH_CODE;   /* 正式校验会用到 P码 */

    /* 占位判定：A35 未授权时下发运行密钥=0；非 0 即视为已授权。 */
    return (g_u32RunKey != 0U);
}

/* ==========================================================================
从 SHM 分区9 读取标定参数，版本变化时原子载入 MemsImuCalib / MemsMagCalib 补偿上下文。
(加计/陀螺静态参数关中断原子应用，杜绝 2kHz 中断直读 SHM 引发的撕裂；
 磁标定参数由 50Hz 同任务串行消费，无需关中断)
========================================================================== */
static uint32_t s_u32LastCalibVersion = 0U;

static void ReloadSensorCalibFromShm(void)
{
    TEnvelopeHeader      hdr;
    TSHMSensorCalibParam calib;

    if (!SHMReadData(&hdr, &calib,
                     (volatile void *)&gp_AFC7ShmMap->ipcReqPart.calibParams,
                     sizeof(TSHMSensorCalibParam))) {
        return;   /* 无新一致快照，跳过 */
    }

    if (calib.u32CalibVersion != s_u32LastCalibVersion) {
        s_u32LastCalibVersion = calib.u32CalibVersion;

        /* 加计零偏/矩阵 + 陀螺静态零偏：关中断保护，防止 2kHz 中断读到半写状态 */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        MemsImuCalibSetCalib(MEMS_IMU_42688, &calib.sICM42688);
        MemsImuCalibSetCalib(MEMS_IMU_20602, &calib.sICM20602);
        __set_PRIMASK(primask);

        /* 磁标定参数：由 50Hz 导航适配同任务串行消费，直接注入 */
        MemsMagCalibSetCalib(&calib.sIST8310);
    }
}

/* ==========================================================================
从 SHM 分区9 读取 IPC 动作指令 (actionReq) 并按 u16CmdCode 分发。
A35 把 calibParams + actionReq 作为一整个镜像 (520B) 单帧写入、共享同一 TEnvelopeHeader，
故须整帧读取后按 sizeof(TSHMSensorCalibParam) 偏移取 actionReq（packed 布局保证偏移=256）。
当前仅消费 GPS 卫星上报使能/禁用；其余指令码 (LED/REBOOT/ARM/DISARM) 消费者预留扩展。
========================================================================== */
static uint32_t s_u32LastIpcFrameSeq = 0U;

static void ProcessIpcActionReq(void)
{
    /* 分区9 载荷 = calibParams(256B) + actionReq(264B)，A35 单帧写入、共享同一帧头；
     * 用原始字节缓冲整体读取后按 sizeof(TSHMSensorCalibParam) 偏移 memcpy 出 actionReq，
     * 避免 packed 成员取址告警 (未对齐指针)。 */
    uint8_t buf[sizeof(TSHMSensorCalibParam) + sizeof(TIpcActionReq)];

    TEnvelopeHeader hdr;
    if (!SHMReadData(&hdr, buf,
                     (volatile void *)&gp_AFC7ShmMap->ipcReqPart.calibParams,
                     sizeof(buf))) {
        return;   /* 无新一致快照 */
    }

    /* 去重按 SHM 帧序号 (hdr.FrameSeq，seqlock 单调递增，跨 A35 重启不归零)，
     * 而非 A35 的 u16CmdSeq (重启归 1 会与 SHM 残留值碰撞，导致新指令被误去重)。 */
    if (hdr.FrameSeq == s_u32LastIpcFrameSeq) {
        return;   /* 同一帧，已处理过 */
    }
    s_u32LastIpcFrameSeq = hdr.FrameSeq;

    TIpcActionReq req;
    memcpy(&req, buf + sizeof(TSHMSensorCalibParam), sizeof(req));

    switch (req.u16CmdCode) {
        case AFC7_IPC_CMD_GPS_SAT_ON:
            GpsEnableSatelliteReport(1000);   /* 1Hz 逐星上报 (卫星星空图，地面测试) */
            break;
        case AFC7_IPC_CMD_GPS_SAT_OFF:
            GpsDisableSatelliteReport();
            break;
        case AFC7_IPC_CMD_OPTFLOW_ON:
            MTF02_SetReportEnabled(true);     /* 光流/测距 20Hz 上行 (地面测试/标定) */
            break;
        case AFC7_IPC_CMD_OPTFLOW_OFF:
            MTF02_SetReportEnabled(false);
            break;
        case AFC7_IPC_CMD_MOTOR_TEST:
            /* 电机测试：只写测试请求态 {mask, permil, deadline}，不碰电机外设。
             * 真正输出由 2kHz 速率环未解锁分支每拍经 motorTestGetDisarmVal 喂进统一提交点
             * （对齐 Betaflight msp.c:2945 只写 motor_disarmed[]、mixer.c:480-485 未解锁喂它）。
             * 安全：仅未解锁放行（运行时解锁状态真源 AfcArmingIsArmed，覆盖 QGC/RC 双源）。 */
            if (!AfcArmingIsArmed()) {
                motorTestSetRequest(req.args.motorTest.u32MotorMask,
                                    (int16_t)req.args.motorTest.u16PwmUs,   /* 有符号：电机[0,1000]/舵机[-1000,+1000] */
                                    req.args.motorTest.u16TimeoutMs);
            }
            break;
        case AFC7_IPC_CMD_ESC_CALIB:
            /* 电调 PWM 标定：全通道强制 1000/2000us (仅 PWM 电调，DShot 忽略)。安全：未解锁放行（AfcArmingIsArmed 覆盖 QGC/RC 双源） */
            if (!AfcArmingIsArmed()) {
                motorEscCalibAll(req.args.escCalib.u16PwmUs);
            }
            break;
        /* LED / REBOOT / ARM / DISARM 等其余指令码：消费者预留，待后续接入 */
        default:
            break;
    }
}

/* ==========================================================================
从 SHM 分区7 读取在线控制参数（速率稳定层 PID + 混控 + 运动控制层），版本变化时按门控
原子载入速率稳定层/运动控制层本地副本。参数来源：A35/QGC 在线调参；无 A35 时由
AfcRateStabLayerInit/AfcMotionCtrlLayerInit 的内置缺省值兜底。
分区7 载荷为定长字节缓冲（AFC_CTRL_PARAM_PAYLOAD_MAX）：float 参数区在前
（TAfcCtrlParamShm），版本/门控元数据在固定偏移 AFC_CTRL_PARAM_META_OFFSET
（见 Common/AFCControlParamDesc.h），故 MBD 增删 float 字段不挪动元数据偏移。
========================================================================== */
static uint32_t s_u32LastCtrlParamVer = 0U;

static void ReloadCtrlParamFromShm(bool bArmed)
{
    TEnvelopeHeader hdr;
    /* 只读 float 区 + 固定偏移元数据的最小前缀，不整块读 1024B：
     * 整块 1024B 会触发 DCache 1040B 大范围 Invalidate+refill（33 条 line），
     * 把 STM32MP257 的 DDR 总线挂死（全工程首次 1KB 级 SHM 读，实测死机）。
     * 780 = AFC_CTRL_PARAM_META_OFFSET(768) + sizeof(TSvmCtrlParamMeta)(12)，
     * 4 字节对齐，已覆盖 float 区实际 228B 与 768 偏移处元数据。 */
    uint8_t buf[AFC_CTRL_PARAM_META_OFFSET + sizeof(TSvmCtrlParamMeta)];

    if (!SHMReadData(&hdr, buf,
                     (volatile void *)&gp_AFC7ShmMap->algCmdPart.controlParam,
                     sizeof(buf))) {
        return;   /* 无新一致快照 */
    }

    /* 元数据固定在 AFC_CTRL_PARAM_META_OFFSET，与 float 参数区（前部）解耦 */
    TSvmCtrlParamMeta meta;
    memcpy(&meta, buf + AFC_CTRL_PARAM_META_OFFSET, sizeof(meta));

    if (meta.u32ParamVer == s_u32LastCtrlParamVer) {
        return;   /* 版本未变，跳过 */
    }

    /* 空中实时调参门控：已解锁且未使能空中调参 → 忽略本次更新（保持旧参数） */
    if (bArmed && meta.u32TuningEnable == 0U) {
        return;
    }

    s_u32LastCtrlParamVer = meta.u32ParamVer;

    TAfcCtrlParamShm floats;
    memcpy(&floats, buf, sizeof(floats));
    AfcRateStabLayerUpdateParam(&floats.rateStab);   /* 内部关中断原子替换本地副本 */
    AfcMotionCtrlLayerUpdateParam(&floats.motionCtrl);
}

/* ==========================================================================
外部大写 API：作为一个闭环死循环被 freertos.c 的 StartDefaultTask 强行接管跳转调用
========================================================================== */
void MainLoopTask(void *argument)
{
    (void)argument;

    RcSetCalib(NULL);            /* RC 校准初始恒等；initRc 会加载板级默认标校，分区1 有效校准则覆盖 */

    /* 启动期把控制参数描述表（名字→偏移/默认，MBD 工具链生成）写入 SHM 分区12，
     * 供 A35 启动读取后按偏移寻址分区7 字节缓冲，实现 A35 与控制结构体彻底解耦。
     * 【时序修复】提到 AFCTaskInit() 之前：AFCTaskInit 末尾有 HAL_Delay(3000)，
     * 若在其后才写 desc 表，A35 启动期的读窗口会先超时 → QGC 掉 AFC 参数。 */
    AfcCtrlParamDescWriteToShm();

    /* 立即从 SHM 分区1 载入系统参数（板→体旋转 + 遥控协议 + UAV ID）。
     * 必须在 AFCTaskInit()（其内部 InitializeModel()→initRc() 会消费 g_u8RcProtocol）
     * 之前读取；A35 尚未下发时保持缺省（SBUS/UavId=0）。 */
    ReloadSysParamsFromShm();

    /* 立即从 SHM 分区1 载入机架电机配置（编号→物理通道→类型），仅缓存 + 置 g_bMotorFromShm，
     * 不初始化；必须在 AFCTaskInit()（InitializeModel() 会消费 g_bMotorFromShm）之前读取。 */
    readMotorFromShm();

    AFCTaskInit();

    /* 初始化双惯组 12 通道二阶低通滤波器。
     * ICM42688 低通滤波采样频率 2kHz（与 TIM12 速率稳定层中断同频，每帧读取一次）；
     * ICM20602 低通滤波采样频率 1kHz（速率稳定层中断内每 2 帧才读取一次）；
     * 截止频率 50Hz 为统一初值，可参照 AFC-6 闭环验证的 20~50Hz 区间按机架微调。 */
    MemsLowPassFilterInit(MEMS_FILTER_TYPE_PT2, 2000.0f, 1000.0f, 50.0f);

    /* 标校补偿与陀螺动态零偏模块初始化 (回到 STANDBY，加计矩阵缺省单位阵) */
    MemsImuCalibInit();
    /* 磁标定补偿模块初始化 (缺省零偏 0 + 单位阵，等价未补偿) */
    MemsMagCalibInit();

    /* 立即从 SHM 分区9 载入静态标定参数 (A35 标定引擎若已下发则覆盖缺省单位阵) */
    ReloadSensorCalibFromShm();

    /* 立即从 SHM 分区1 载入系统参数 (板→体旋转 + 遥控协议 + UAV ID) */
    ReloadSysParamsFromShm();

    InitAFCSensorRingBuff(g_eCurrentRunMode);

    const osThreadAttr_t cap_attr = { .name = "SensCap", .stack_size = 512 * 4, .priority = (osPriority_t)osPriorityRealtime };  /* 2048B：传感器循环最深链(I2C/SPI)约 0.8KB，1.5x 裕量取 2KB */
    xCaptureTaskHandle = osThreadNew(Task_AFCSensorCaptureEngine, NULL, &cap_attr);

    const osThreadAttr_t alg_attr = { .name = "SimAlg", .stack_size = 1024 * 4, .priority = (osPriority_t)osPriorityNormal };
    xAlgorithmTaskHandle = osThreadNew(Task_AFCSimulinkModelScheduler, NULL, &alg_attr);
    
    // 阶段二：50Hz 测试心跳任务已停用 —— 分区2 上行改由运动控制层任务
    //          pushFastStateToA35SharedRam() 写入真实融合态势（roll/pitch/yaw + 解锁/着陆）。
    // AFCSHMM33HeartbeatInit();

    // 速率稳定层（Betaflight 速率 PID + X 混控）绑定安全缺省参数（默认 Shadow Mode，不驱动电机）
    AfcRateStabLayerInit();

    // 运动控制层（BF 姿态角 P + AFC-6 位置/定高串级 + 状态机）装载缺省参数
    AfcMotionCtrlLayerInit();

    // 导航量测路由：绑定首飞互补滤波估计器（采集→融合 SPSC 通道，B4）
    AFCNavRouterInit(&g_Afc6CfEstimator);

    // 立即从 SHM 分区7 载入在线控制参数（未解锁，门控恒放行；A35/QGC 未下发时保持缺省）
    ReloadCtrlParamFromShm(false);

    // 如果你在 tim.c 注释了 NVIC Enable，这里必须手动打开它！
    HAL_NVIC_EnableIRQ(TIM12_IRQn);

    /* ========================================================== *
     * 3. 🚨 启动角速度控制回路：此时 RTOS 内核已全速运转，子任务已全部就绪 *
     * ========================================================== */
    // 清理残余标志并启动心跳
    __HAL_TIM_CLEAR_IT(&htim12, TIM_IT_UPDATE);
    
    HAL_TIM_Base_Start_IT(&htim12); // 正式开启 2kHz 硬实时心跳

    for(;;) { osDelay(osWaitForever); } // 挂起根任务，彻底移交控制权
}

// 无人机配置参数 (SUavPara) 的加载/校验/回写已在 AFC-7 全部废除：
// 不继承 AFC-6 的本地参数管理，所有配置参数由 A35 侧 afc7Config.json 唯一真源，
// 经 SHM 分区1 T_SHM_SysParams 下发，M33 启动期 ReloadSysParamsFromShm 读取缓存。
#define ERR_FLAG_SIMULINK_PARA_INVALID 102
/*
@brief 加载控制律参数
*/
void initUserSimulinkPara(void)
{
    FUNC_DEF_ID(initUserSimulinkPara);
    OutSysRunPID(CURRENT_FILE_NO, RUNPID_FID_GEN(), USER_INIT_WAIT_CTRL_PARA);
    // 停用：A35→M33 控制律参数下发通道尚未在新 11 分区布局上重新设计
    // g_sRealTimeCount.err_flag |= ERR_FLAG_SIMULINK_PARA_INVALID;

    OutSysRunPID(CURRENT_FILE_NO, RUNPID_FID_GEN(), USER_ERR_SIMULINK_PARA);
}


void initSysDevicePara(void)
{
//  uint8_t i;
//  bInitDtComIn = false;
//  g_bUsedOfGps = false;

//  bInitSBusComIn = false;
//  g_bUsedOfAFCBasicAC = false;  // 缺少为不使用BasicAC模块库
//  g_iProcessRunNo = 0;
//  g_iWriteSDFailedCnt = 0;

//  // 先假定所有遥控器通道都是未使用的，初始化该通道时将其置true
//  for(i=0;i<NumOfSBusChannel;i++) g_bSBusUsed[i] = false;

//  // V5.05.240815: g_bTestCalibOpening用于用户测试时，对于用户模型未使用设备做临时打开标志，测试或校准完成后再将其关闭，确保不影响用户模型程序。
//  for(i=0;i<SENSOR_NUM;i++)   g_bTestCalibOpening[i] = false;

// // 将数传串口输入/输出信号数量全部清零
//  ClrDtComSignalNum();

//  // 外扩串口初始化处理
//  initXComPara();
}

void AFCTaskInit(void)
{
    FUNC_DEF_ID(AFCTaskInit);   // 函数最开头，仅执行一次，分配本函数唯一FuncNo
    OutSysRunPID(CURRENT_FILE_NO, RUNPID_FID_GEN(), USER_INIT_IDLE);

    // 在系统初始化阶段（如 MainLoopTask 中）进行绑定：
    M33RingBuff_Init(&g_imuRingBuff, s_imuStorage, sizeof(TImuData), IMU_RB_CAPACITY);

    HAL_InitTick(TICK_INT_PRIORITY);

    // 无人机配置参数不再本地加载（initAFCPara 已废除）：由 A35 afc7Config.json 唯一真源，
    // 经 SHM 分区1 下发，已在 MainLoopTask 的 ReloadSysParamsFromShm 缓存到本地。

    // 阶段2：加载校验Simulink控制律浮点参数
    initUserSimulinkPara();

    // 初始化系统设备参数，如串口、遥控接收机、传感器状态等
    initSysDevicePara();

    //  初始化实时任务计数器相关参数
    initRealTaskPara();

    // 初始化Simulink算法模型。GPS、MEMS等的初始化测试以最后用户模型设置为准。
    InitializeModel();

    // 为地面站系统级参数获取指令帧，做好初始化工作
    // initGs2FcsCmdFrame();

    // HAL_Delay(3000);
    // 无任何致命故障，清零故障标志
    if(g_sRealTimeCount.err_flag == 0U){
        g_sRealTimeCount.err_flag = 0U;
    }
}

/* 1. 全局观测数组（纯只读，绝对不会触发防火墙；仅 AFC7_OBS_SCEN_CLK 开启时存在。
 *    注意 RunClockDiag 当前未被调用（AngularVelocityCtrlLoop 内已注释），属死代码，可整体删除） */
#ifdef AFC7_OBS_SCEN_CLK
volatile uint32_t obs_clk[11] = {0};

/* 2. 观测函数，纯读操作，无分支 */
void RunClockDiag(void) {
    // A. 抓取 DWT 两次调用的周期差 (验证当前是否还是 1.13ms 的超长延迟)
    static uint32_t last_dwt = 0;
    uint32_t current_dwt = DWT->CYCCNT;
    obs_clk[0] = current_dwt - last_dwt;
    last_dwt = current_dwt;

    // B. 读 RCC XBAR 裸寄存器，看 A35 到底给 SPI 分配了什么时钟源
    obs_clk[1] = RCC->XBARxCFGR[16];  // SPI1 时钟源配置 (Flexgen 16)
    obs_clk[2] = RCC->XBARxCFGR[17];  // SPI4 时钟源配置 (Flexgen 17)

    // C. 读底层振荡器状态，确认 HSE/HSI 到底有没有被 A35 启动
    obs_clk[3] = RCC->OCRDYR;         // 振荡器就绪状态 (Oscillator Ready)
    obs_clk[4] = RCC->OCENSETR;       // 振荡器使能状态 (Oscillator Enable Set)

    // D. 读 SPI 真实控制寄存器，看我们配置的预分频系数是否生效
    obs_clk[5] = SPI1->CFG1;
    obs_clk[6] = SPI4->CFG1;

    // E. 读 APB1 频率 (确认 CPU/TIM 的 400MHz 基准仍然正常)
    obs_clk[7] = HAL_RCC_GetFreq(RCC_CLOCKTYPE_ICN_APB1);

    obs_clk[8]++;

    obs_clk[9] = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI4_5);
    obs_clk[10] = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_SPI1);
}
#endif /* AFC7_OBS_SCEN_CLK */

// 速率稳定层：角速度控制回路 (运行于 TIM12 2kHz 中断)
void AngularVelocityCtrlLoop(void)
{
    // RunClockDiag(); // 观测函数，纯读操作，无分支

    M33TimeBaseAccumulate();   /* 单写者：累加 DWT CYCCNT → fcsM33Time_us（其余上下文只读） */

    static uint8_t s_imu20602Phase = 0U;

    M33HealthMonitor_Start();

    static TImuData    s_stImu1 __FAST_BSS;
    static TImuData    s_stImu2 __FAST_BSS;
    static TImuData    s_arbitratedImu __FAST_BSS;
    static uint16_t    s_fatalHoldCount = 0;
    static uint8_t     s_shmSliceIdx = 0; /* 分区4 四通道分时轮询推送索引 (0~3) */
    static uint32_t    s_hilLastSeq42688 = 0U; /* HIL 模式 42688 上一帧 FrameSeq (去重，防注入慢于 2kHz 时重复采样) */
    static uint32_t    s_hilLastSeq20602 = 0U; /* HIL 模式 20602 上一帧 FrameSeq */

    const TImuData    *pImu1 = NULL;
    const TImuData    *pImu2 = NULL;
    EMemsArbitrationResult arbResult;
    uint64_t currentTimeUs = GetM33StampTimeUs();
    TAfcRateStabCmd innerCmd;   /* 速率稳定层指令快照（Get/测试桩覆盖/Run 后，供执行器提交点读取解锁状态） */

    if (g_eCurrentRunMode == RUN_MODE_HIL_SIM) {
        TEnvelopeHeader hdr1, hdr2;
        TRawImuData rawImu1, rawImu2;
        /* seqlock 后 SHMReadData 恒返回最新帧，须按 FrameSeq 去重：
         * A35 注入速率低于 2kHz 时，同一帧会被反复读到；仅当 FrameSeq 变化
         * (新帧到达) 才做滤波换算，否则保持 pImu=NULL (与实飞分支无新样本同义)。 */
        if (SHMReadData(&hdr1, &rawImu1, (volatile void *)&gp_AFC7ShmMap->sensPart.sICM42688.data, sizeof(TRawImuData))
            && hdr1.FrameSeq != s_hilLastSeq42688) {
            s_hilLastSeq42688 = hdr1.FrameSeq;
            ICM42688_ConvertRawToFiltered(&rawImu1, &s_stImu1);
            s_stImu1.u64TimeSampleUs = rawImu1.u64TimeSampleUs;
            pImu1 = &s_stImu1;
        }
        if (SHMReadData(&hdr2, &rawImu2, (volatile void *)&gp_AFC7ShmMap->sensPart.sICM20602.data, sizeof(TRawImuData))
            && hdr2.FrameSeq != s_hilLastSeq20602) {
            s_hilLastSeq20602 = hdr2.FrameSeq;
            ICM20602_ConvertRawToFiltered(&rawImu2, &s_stImu2);
            s_stImu2.u64TimeSampleUs = rawImu2.u64TimeSampleUs;
            pImu2 = &s_stImu2;
        }
    } else {
        if (g_bUsedOfICM42688) {
            ICM42688_ReadData();
            pImu1 = ICM42688_GetLastData();
        }
        if (g_bUsedOfICM20602) {
            /* ICM20602 采样率 1kHz：速率稳定层中断为 2kHz，故每 2 个中断周期才读取一次 SPI */
            if (s_imu20602Phase == 0U) {
                (void)ICM20602_ReadData();
            }
            /* 未读取 SPI 的周期仍返回最后一次有效数据。注意：不重复调用滤波器。      */
            pImu2 = ICM20602_GetLastData();
        }
        /* 0、1 两相交替，执行开销极小 */
        s_imu20602Phase ^= 1U;
    }

    /* 双余度容错仲裁 */
    arbResult = MemsDataArbitrate(pImu1, pImu2, &s_arbitratedImu);
    /* 硬故障检测：加计单通道/合成值越界（边沿触发上报分区13，不影响业务流） */
    AFC7_FaultCheckAccel(pImu1, AFC_FAULT_SEG_IMU1);
    AFC7_FaultCheckAccel(pImu2, AFC_FAULT_SEG_IMU2);
    s_health.u8ArbResult = (uint8_t)arbResult;
    s_health.u8CalibPhase   = (uint8_t)MemsImuCalibGetPhase();
    s_health.u8ImuFaultMask = MemsImuCalibGetFaultMask();

    if (arbResult != MEMS_ARB_HOLD) {
        s_fatalHoldCount = 0;
        /* 核心写操作：压入 M33 本地环形缓冲区 */
        M33RingBuff_Push(&g_imuRingBuff, &s_arbitratedImu);
    } else {
        s_fatalHoldCount++;
        if (s_fatalHoldCount > 10U) {
            s_health.u32HardwareErrorFlags |= 0x01U;
        }
    }

#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    /* 正确性观察值落盘（volatile 直写，GDB 直读；仅观测，不改业务流） */
    obs_corr[OBS_IDX_LOOP_CNT]++;
    obs_corr[OBS_IDX_ARB_RESULT]     = (uint32_t)arbResult;
    obs_corr[OBS_IDX_ARB_HOLD_CNT]   = s_fatalHoldCount;
    obs_corr[OBS_IDX_CALIB_PHASE]    = s_health.u8CalibPhase;
    obs_corr[OBS_IDX_IMU_FAULT_MASK] = s_health.u8ImuFaultMask;
    /* 仲裁内部判据传出（仲裁本身已算好，这里只转存，不重算） */
    {
        MemsArbObs arbObs;
        uint32_t   u;
        MemsArbitrateGetObs(&arbObs);
        memcpy(&u, &arbObs.gyroDivSq, sizeof(u));
        obs_corr[OBS_IDX_ARB_GYRO_DIV]     = u;
        memcpy(&u, &arbObs.accDivSq, sizeof(u));
        obs_corr[OBS_IDX_ARB_ACC_DIV]      = u;
        obs_corr[OBS_IDX_ARB_SELECTED_SRC] = arbObs.selectedSource;
        obs_corr[OBS_IDX_ARB_FAULT_CNT]    = arbObs.faultCount;
        obs_corr[OBS_IDX_ARB_STABLE_CNT]   = arbObs.stableCount;
    }
#endif

    /* 结束本帧算力测时 */
    M33HealthMonitor_End();

    /* 【核心优化】：分区4 监测数据采用 4 帧时间片轮询推送 (每个子通道保持 1kHz 高频刷新，单帧 SHM 写开销降低 75%) */
    switch (s_shmSliceIdx & 0x03U) {
        case 0U:
            if (pImu1 != NULL) {
                SHMWriteData((volatile void *)&gp_AFC7ShmMap->m33MonitorPart.imuPacket.sICM42688Filtered.data,
                             (const void *)pImu1, sizeof(TImuData), pImu1->u64TimeSampleUs);
            }
            break;
        case 1U:
            if (pImu2 != NULL) {
                SHMWriteData((volatile void *)&gp_AFC7ShmMap->m33MonitorPart.imuPacket.sICM20602Filtered.data,
                             (const void *)pImu2, sizeof(TImuData), pImu2->u64TimeSampleUs);
            }
            break;
        case 2U:
            if (arbResult != MEMS_ARB_HOLD) {
                SHMWriteData((volatile void *)&gp_AFC7ShmMap->m33MonitorPart.imuPacket.sArbitratedImu.data,
                             (const void *)&s_arbitratedImu, sizeof(TImuData), s_arbitratedImu.u64TimeSampleUs);
            }
            break;
        case 3U:
        default:
            SHMWriteData((volatile void *)&gp_AFC7ShmMap->m33MonitorPart.imuPacket.sImuHealth.data,
                         (const void *)&s_health, sizeof(TM33HealthStatus), currentTimeUs);
            break;
    }
    s_shmSliceIdx++;

    /* 【角速度闭环】读取运动控制层指令（rateSpDegS + thrustSpNorm + 解锁/着陆标志）→ 仲裁反馈
     * → Betaflight 速率 PID → X 混控 → CommitMotorOutputs 统一提交。
     * 输出使能由运行时解锁状态仲裁（AFCArming，上电强制未解锁）决定，无编译期输出开关。 */
    {
        AfcRateStabCmdGet(&innerCmd);
        AfcRateStabLayerRun(arbResult, &s_arbitratedImu, &innerCmd);
    }

    /* 执行器输出统一在 AfcRateStabLayerRun 的提交点（CommitMotorOutputs）内：
     *   - 已解锁：喂混控输出（AfcRateStabLayerRun 空中闭环分支）；
     *   - 未解锁：喂 motorTestGetDisarmVal（Betaflight motor_disarmed[] 等价，测试值/0）。
     * 对齐 Betaflight dshot.c:63(disarm=0) + mixer.c:480-485(未解锁喂 motor_disarmed[])，
     * 电调在连续 0 帧流中完成 boot；10Hz 任务只写测试请求态，不在此处直接 setMotorVal。 */
 }

// =========================================================================
