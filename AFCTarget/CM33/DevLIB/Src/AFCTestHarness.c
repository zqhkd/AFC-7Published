/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCTestHarness.c
 * 版    本 ： V7.02.260904
 * 描    述 ： AFC-7 双核共享内存核心机制孤立与极限抗压测试桩
 *            (由 AFCTarget260722 的 M33ShareMemRunTest 迁移，适配最新 11 分区契约)
 *
 * 【迁移适配要点】
 *   1. 寻址：彻底弃用旧版 SHM_BASE_ADDR + OFS_GCS_CMD / OFS_NAV_OUT 硬编码物理偏移，
 *      统一经 gp_AFC7ShmMap 强类型拓扑指针访问对应分区 payload。
 *   2. 载荷：弃用合成 TTestPayload，改用 Common/ 契约真实类型 ——
 *         RX (A35→M33) : navCmdPart.navCmd       (TNavControlCmdStru, 56B)
 *         TX (M33→A35) : m33StatusPart.m33Status  (TM33StatusStru,    48B)
 *   3. 传输层：升级至最新 AFCSHMTransfer.h ——
 *         SHMWriteData 增加 stampTimeUs 显式参数；
 *         SHMReadData  增加输出帧头 TEnvelopeHeader* 参数。
 *   4. 延时/时标：弃用旧 nop 死循环，改走 DWT 硬件精确延时 (InitDWT/DWTDelayNus)
 *      与 DWT 单调时标 (GetDWTTickUs)，彻底规避 SysTick 未工作 (OS 启动前) 的坑。
 *****************************************************************************/

/* 本文件全局唯一编号，人工分配固定值 (已占用: 1=main.c, 2=AFCTask.c, 3=freertos.c) */
#define CURRENT_FILE_NO   4
#include "LogSysRunSts.h"     // FUNC_DEF_ID / RUNPID_FID_GEN / OutSysRunPID / OutBusErrorLog / OutHardFaultLog
// PRINT_FILE_MAP()

#include <stdint.h>
#include <stdbool.h>
#include <string.h>     /* memset */

#include "AFCTestHarness.h"
#include "AFCSHMComm.h"       // gp_AFC7ShmMap / SHMWriteData / SHMReadData / SHMFrameClear
#include "AFCControlParam.h"  // TAfcCtrlParamShm / TAfcRateStabParam / TAfcMotionCtrlParam（测试桩写分区7 float 区）
#include "ACGCommonAPI.h"     // InitDWT / DWTDelayNus / GetDWTTickUs

/* =========================================================================
 * 双核通信核心机制孤立与极限抗压测试桩入口
 * ========================================================================= */
void AFCTestHarnessRun(int testMode)
{
    FUNC_DEF_ID(AFCTestHarnessRun);  /* 直接填本函数名，仅执行一次 */

    /* 启用 DWT 周期计数器：为 DWTDelayNus / GetDWTTickUs / 事件流时标提供时基 */
    InitDWT();

    /* 关键点：payload 地址经 gp_AFC7ShmMap 强类型寻址，
     * 帧头紧邻 payload 之前，SHMWriteData/SHMReadData 会自动定位其 TEnvelopeHeader。 */
    volatile void *const pRxPayload = (volatile void *)&gp_AFC7ShmMap->navCmdPart.navCmd;    /* 分区5 下行 A35→M33 */
    volatile void *const pTxPayload = (volatile void *)&gp_AFC7ShmMap->m33StatusPart.m33Status; /* 分区2 上行 M33→A35 */

    TNavControlCmdStru g_M33LocalRxData;
    TM33StatusStru     g_M33LocalTxData;
    TEnvelopeHeader    localHeader;

    /* 强制清洗接收、发送通道帧头与帧数据 */
    SHMFrameClear(pRxPayload, sizeof(TNavControlCmdStru));
    SHMFrameClear(pTxPayload, sizeof(TM33StatusStru));

    while (1) {
        /* [测试 1] 单次接收 A35 数据 (A35 发, M33 收) */
        if (testMode == AFC_TEST_RX_SINGLE) {
            if (SHMReadData(&localHeader, &g_M33LocalRxData, pRxPayload, sizeof(TNavControlCmdStru))) {
                /* 读取成功，g_M33LocalRxData 已填好一致性快照，停在此断点核对 */
                __asm volatile ("nop");
                testMode = 0;
            }
        }

        /* [测试 2] 单次发送数据给 A35 (M33 发, A35 收) */
        if (testMode == AFC_TEST_TX_SINGLE) {
            g_M33LocalTxData.isM33Ready    = 1;
            g_M33LocalTxData.m33LocalTimeUs = GetDWTTickUs();
            g_M33LocalTxData.fBattVoltageV = 24.5f;
            g_M33LocalTxData.fBattCurrentA = 1.2f;
            g_M33LocalTxData.fRollDeg      = 12.3f;
            g_M33LocalTxData.fPitchDeg     = -4.5f;
            g_M33LocalTxData.fYawDeg       = 88.8f;
            g_M33LocalTxData.sysHealthStatus.bits.bSystemInitSts = 1;
            g_M33LocalTxData.sysHealthStatus.bits.bArmedEnable   = 1;

            SHMWriteData(pTxPayload, &g_M33LocalTxData, sizeof(TM33StatusStru), GetDWTTickUs());
            __asm volatile ("nop");  /* 停在此处，A35 侧核对特征值 */
            testMode = 0;
        }

        /* [测试 3] 高频接收验证 (A35 发, M33 收)
         * 死循环，靠帧序列号到达终点 (10000) 或超时退出。 */
        if (testMode == AFC_TEST_RX_BURST) {
            uint32_t rxCnt = 0, dropCnt = 0, errCnt = 0;
            uint32_t lastSeq = 0, timeout = 0;

            while (1) {
                if (SHMReadData(&localHeader, &g_M33LocalRxData, pRxPayload, sizeof(TNavControlCmdStru))) {
                    uint32_t currentSeq = localHeader.FrameSeq;

                    /* 1. 首帧与中途丢帧处理 */
                    if (rxCnt == 0) {
                        /* 开局丢帧：首帧收到即非 1，说明前几包在启动前错过 */
                        if (currentSeq > 1) dropCnt += (currentSeq - 1);
                    } else {
                        /* 中途丢帧：两包之间序列号不连续 */
                        if (currentSeq > lastSeq + 1) dropCnt += (currentSeq - lastSeq - 1);
                    }

                    /* 2. 实时正确性校验：载荷指令流水号 u32CmdSeq 与信封帧序号同源递增 */
                    if (g_M33LocalRxData.u32CmdSeq != currentSeq) errCnt++;

                    lastSeq = currentSeq;
                    rxCnt++;
                    timeout = 0;

                    /* 只要收到发送方最后一帧，完美结束测试 */
                    if (currentSeq >= 10000) break;
                } else {
                    timeout++;
                    if (timeout > 5000000) break;  /* 彻底没数据了，超时退出 */
                }
            }
            __asm volatile ("nop");  /* 停在此处查看 rxCnt, dropCnt, errCnt */
            testMode = 0;
        }

        /* [测试 4] 高频发送验证 (M33 发, A35 收)
         * 1kHz 高速连续注入 10000 帧，软件延时约 1ms 刷新。 */
        if (testMode == AFC_TEST_TX_BURST) {
            for (int i = 1; i <= 10000; i++) {
                g_M33LocalTxData.isM33Ready     = 1;
                g_M33LocalTxData.m33LocalTimeUs = GetDWTTickUs();
                g_M33LocalTxData.fBattVoltageV  = 24.5f;
                g_M33LocalTxData.fBattCurrentA  = 1.2f;
                g_M33LocalTxData.fRollDeg       = 12.3f;
                g_M33LocalTxData.fPitchDeg      = -4.5f;
                g_M33LocalTxData.fYawDeg        = 88.8f;
                g_M33LocalTxData.sysHealthStatus.bits.bArmedEnable = 1;

                SHMWriteData(pTxPayload, &g_M33LocalTxData, sizeof(TM33StatusStru), GetDWTTickUs());
                DWTDelayNus(1000);  /* ~1ms 刷新，禁止 HAL_Delay (SysTick 未工作) */
            }
            testMode = 0;
        }

        /* [测试 5] 事件流压测 (RingBuffer, 分区11)
         * 600 条运行轨迹 + 1 条总线故障 + 3 帧死机现场 (HardFault 分帧)。 */
        if (testMode == AFC_TEST_EVENT_STREAM) {
            for (int i = 0; i < 600; i++) {
                OutSysRunPID(CURRENT_FILE_NO, RUNPID_FID_GEN(), USER_INIT_HAL);
            }
            OutBusErrorLog(4, 0xFF, 0x12345678);
            OutHardFaultLog(0x08001000, 0x08000FE0, 0x21000000, 0x12, 0x00, 0x01);
            __asm volatile ("nop");  /* 停在此处，A35 侧核对事件流环形队列无丢帧 */
            testMode = 0;
        }
    }
}

/* ======================= 本地标校测试桩（易拆卸，仅 AFC7_CALIB_LOCAL_TEST 时编译） ======================= */
#ifdef AFC7_CALIB_LOCAL_TEST

/* 向 SHM 分区9 写入固定标定参数，模拟 A35 标定引擎下发（A35 接通后删除） */
void CalibTestStubWriteShm(void)
{
    TSHMSensorCalibParam calib;
    memset(&calib, 0, sizeof(calib));

    calib.u32CalibVersion = 1U;   /* 非 0，触发 ReloadAccelCalibFromShm 载入 */

    /* 主惯导 ICM42688：加计零偏 + 3×3 标度（小幅偏离，验证补偿生效） */
    calib.sICM42688.fAccBias[0] =  0.01f;
    calib.sICM42688.fAccBias[1] = -0.02f;
    calib.sICM42688.fAccBias[2] =  0.03f;
    calib.sICM42688.fAccScale[0] = 1.001f;  calib.sICM42688.fAccScale[1] =  0.002f; calib.sICM42688.fAccScale[2] = -0.001f;
    calib.sICM42688.fAccScale[3] = 0.001f;  calib.sICM42688.fAccScale[4] =  0.999f; calib.sICM42688.fAccScale[5] =  0.003f;
    calib.sICM42688.fAccScale[6] = -0.002f; calib.sICM42688.fAccScale[7] =  0.001f; calib.sICM42688.fAccScale[8] =  1.002f;
    calib.sICM42688.fGyroScale[0] = 1.0f; calib.sICM42688.fGyroScale[4] = 1.0f; calib.sICM42688.fGyroScale[8] = 1.0f; /* 陀螺单位阵（零偏走动态第二轨） */
    calib.sICM42688.fGyroVarTol = 0.0025f;

    /* 备惯导 ICM20602：略不同，验证 per-IMU 独立补偿 */
    calib.sICM20602.fAccBias[0] = -0.015f;
    calib.sICM20602.fAccBias[1] =  0.025f;
    calib.sICM20602.fAccBias[2] = -0.010f;
    calib.sICM20602.fAccScale[0] = 0.998f;  calib.sICM20602.fAccScale[1] = -0.001f; calib.sICM20602.fAccScale[2] =  0.002f;
    calib.sICM20602.fAccScale[3] = -0.002f; calib.sICM20602.fAccScale[4] =  1.001f; calib.sICM20602.fAccScale[5] = -0.001f;
    calib.sICM20602.fAccScale[6] =  0.001f; calib.sICM20602.fAccScale[7] = -0.002f; calib.sICM20602.fAccScale[8] =  0.999f;
    calib.sICM20602.fGyroScale[0] = 1.0f; calib.sICM20602.fGyroScale[4] = 1.0f; calib.sICM20602.fGyroScale[8] = 1.0f;
    calib.sICM20602.fGyroVarTol = 0.0025f;

    SHMWriteData((volatile void *)&gp_AFC7ShmMap->ipcReqPart.calibParams,
                 (const void *)&calib,
                 sizeof(TSHMSensorCalibParam),
                 0U);
}

/* 本地解锁注入：上电延时 2s 后返回一次 ARM，驱动 STANDBY→ARMING→ARMED（QGC 接通后删除）。
 * 返回 AFC7_ARMCMD_NONE 表示本拍不注入（调用方保留 SHM 读到的 u8ArmCmd）。
 * 仅注入一次，之后返回 NONE，让位 QGC 真实 DISARM/ARM 指令。 */
uint8_t CalibTestStubInjectArm(void)
{
    static uint32_t s_bootStep = 0U;
    static bool     s_armDone  = false;

    if (s_armDone) {
        return AFC7_ARMCMD_NONE;   /* 已注入过，让位真实指令 */
    }
    if (s_bootStep < 2000U) {   /* 2s @1kHz 调度，让滤波/传感器稳定后再校零 */
        s_bootStep++;
        return AFC7_ARMCMD_NONE;   /* 启动延时未到，不注入 */
    }
    s_armDone = true;
    return AFC7_ARMCMD_ARM;   /* 延时到，注入一次 ARM */
}
#endif /* AFC7_CALIB_LOCAL_TEST */

#ifdef AFC7_CTRL_PARAM_LOCAL_TEST
/* =========================================================================
 * 本地控制参数测试桩：把默认控制参数强行加载到 SHM 分区7 controlParam，
 * 模拟 A35/QGC 在线调参下发（u32ParamVer=1，u32TuningEnable=0）。
 * A35/QGC 接通后注释 AFC7_CTRL_PARAM_LOCAL_TEST 宏即可整体拆除。
 * 注意：默认值须与 AfcRateStabLayerInit / AfcMotionCtrlLayerInit 的缺省一致，改默认需同步。
 * ========================================================================= */
void CtrlParamTestStubWriteShm(void)
{
    uint8_t buf[AFC_CTRL_PARAM_PAYLOAD_MAX];
    memset(buf, 0, sizeof(buf));

    TAfcCtrlParamShm param;
    memset(&param, 0, sizeof(param));

    /* 速率稳定层角速率 PID（Betaflight 语义） */
    for (int i = 0; i < 3; i++) {
        param.rateStab.kp[i]  = 45.0f;
        param.rateStab.ki[i]  = 80.0f;
        param.rateStab.kd[i]  = 30.0f;
        param.rateStab.kff[i] = 0.0f;
    }
    param.rateStab.kd[2] = 0.0f;               /* 偏航不加 D */
    param.rateStab.itermWindup = 80.0f;        /* 80% → 限幅 R/P 400 / Yaw 320 */
    param.rateStab.pidSumLimit[0] = 500.0f;
    param.rateStab.pidSumLimit[1] = 500.0f;
    param.rateStab.pidSumLimit[2] = 400.0f;
    param.rateStab.dtermCutoffHz = 90.0f;
    param.rateStab.idleThrottle  = 0.05f;
    param.rateStab.yawDirection  = 1.0f;

    /* 混控矩阵（QGC/PX4 标准 QuadX：M1 右前 CCW / M2 左后 CCW / M3 左前 CW / M4 右后 CW） */
    param.rateStab.mixTable[0].throttle = 1.0f; param.rateStab.mixTable[0].roll = -1.0f; param.rateStab.mixTable[0].pitch =  1.0f; param.rateStab.mixTable[0].yaw = -1.0f;
    param.rateStab.mixTable[1].throttle = 1.0f; param.rateStab.mixTable[1].roll =  1.0f; param.rateStab.mixTable[1].pitch = -1.0f; param.rateStab.mixTable[1].yaw = -1.0f;
    param.rateStab.mixTable[2].throttle = 1.0f; param.rateStab.mixTable[2].roll =  1.0f; param.rateStab.mixTable[2].pitch =  1.0f; param.rateStab.mixTable[2].yaw =  1.0f;
    param.rateStab.mixTable[3].throttle = 1.0f; param.rateStab.mixTable[3].roll = -1.0f; param.rateStab.mixTable[3].pitch = -1.0f; param.rateStab.mixTable[3].yaw =  1.0f;

    /* 运动控制层（姿态环 / 定高串级） */
    param.motionCtrl.angleKp[0] = 4.5f; param.motionCtrl.angleKp[1] = 4.5f; param.motionCtrl.angleKp[2] = 4.0f;
    param.motionCtrl.maxRateDegS[0] = 180.0f; param.motionCtrl.maxRateDegS[1] = 180.0f; param.motionCtrl.maxRateDegS[2] = 120.0f;
    param.motionCtrl.altPosKp = 0.5f;
    param.motionCtrl.altVelKp = 1.2f; param.motionCtrl.altVelKi = 0.2f; param.motionCtrl.altVelKd = 0.1f;
    param.motionCtrl.altAccKp = 0.6f; param.motionCtrl.altAccKi = 0.3f;
    param.motionCtrl.accelMaxMss = 1.5f; param.motionCtrl.velMaxMps = 2.0f;
    param.motionCtrl.posKp = 0.5f; param.motionCtrl.velKp = 5.0f; param.motionCtrl.maxTiltDeg = 25.0f;
    param.motionCtrl.gyroTrust = 0.98f; param.motionCtrl.hoverThrottle = 0.45f;
    param.motionCtrl.landAltThreshM = 0.3f; param.motionCtrl.landVelThreshMps = 0.2f; param.motionCtrl.groundAccelTolMss = 1.0f;

    /* float 参数区写入缓冲前部；元数据写入固定偏移 AFC_CTRL_PARAM_META_OFFSET */
    memcpy(buf, &param, sizeof(param));

    TSvmCtrlParamMeta meta;
    meta.u32ParamVer     = 1U;   /* 版本号 1，驱动 M33 首次加载 */
    meta.u32TuningEnable = 0U;   /* 默认禁止空中实时调参 */
    meta.u32Reserved     = 0U;
    memcpy(buf + AFC_CTRL_PARAM_META_OFFSET, &meta, sizeof(meta));

    SHMWriteData((volatile void *)&gp_AFC7ShmMap->algCmdPart.controlParam,
                 (const void *)buf,
                 sizeof(buf),
                 0U);
}
#endif /* AFC7_CTRL_PARAM_LOCAL_TEST */
