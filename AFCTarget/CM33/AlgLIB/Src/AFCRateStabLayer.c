/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCRateStabLayer.c
 * 描    述 ： AFC-7 2kHz 速率稳定层实现（Betaflight 速率 PID + QGC 标准 X 混控）
 * 版    本 ： V1.01.261203
 *****************************************************************************/
#include "AFCRateStabLayer.h"
#include "AFCMotor.h"
#include "tim.h"
#include "AFCControlConfig.h"
#include "stm32mp2xx.h"
#include <string.h>
#include "AFCTestCorrObs.h"      /* obs_corr 正确性观察值（仅 AFC7_DIAG_CORRECTNESS_OBS 开启时生效） */
#include "AFCTestPerfObs.h" /* perf_stats / PerfRecordCycles（仅三组计时宏开启时生效） */

/* Betaflight 官方标准缩放常数 (src/main/flight/pid.h) */
#define BF_P_TERM_SCALE       0.032029f
#define BF_I_TERM_SCALE       0.244381f
#define BF_D_TERM_SCALE       0.000529f
#define BF_PID_MIXER_SCALING  1000.0f
#define INNER_LOOP_DT_SEC     0.0005f     /* 2kHz */
#define INNER_LOOP_FREQ_HZ    2000.0f

static inline float ClampFloat(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* ============================ M33 本地参数与状态实例 ============================ */
static TAfcRateStabParam   s_param;
static TAfcRateStabLogSnap s_logSnap;
static bool                 s_initialized = false;

/* Betaflight 速率 PID 内部状态 */
static struct {
    float integrator[3];
    float prevGyroDegS[3];
    float dtermFiltered[3];
    float dtermLpfAlpha;
} s_bfState;

/* GDB 观测数组（速率层「原始」观测，仅 AFC7_DIAG_CORRECTNESS_OBS 开启时存在，关闭随整体零足迹移除；
 * 不做子模块拆分——RateCtrlObsRecord 会读它，拆开会造成子开关互相耦合）：
 *   0:pidCycles  1:mixCycles  2:commitCycles  3:totalCycles
 *   4:runCnt     5:arbResult  6:gatedCount
 *   7:thrustSpNorm 位模式
 *   8~11:motorOutNorm[0..3] 位模式（IEEE-754，0x3F800000=1.0 满油门，
 *        无电机调试时直读混控结果，判混控/稳定方向） */
#ifdef AFC7_DIAG_CORRECTNESS_OBS
volatile uint32_t s_rateCtrlObs[12] = { 0 };
#endif

/* ============================ 插槽实现 1：Betaflight 速率 PID ============================ */
static void BfRatePid_Reset(void)
{
    memset(s_bfState.integrator, 0, sizeof(s_bfState.integrator));
    memset(s_bfState.prevGyroDegS, 0, sizeof(s_bfState.prevGyroDegS));
    memset(s_bfState.dtermFiltered, 0, sizeof(s_bfState.dtermFiltered));
}

static void BfRatePid_Step(const float rateSpDegS[3], const float gyroMeasDegS[3],
                           float dt, const TAfcRateStabParam *param,
                           float axisOutNorm[3], TAfcRateStabLogSnap *logSnap)
{
    for (int axis = 0; axis < 3; ++axis) {
        float errorRate = rateSpDegS[axis] - gyroMeasDegS[axis];

        /* 1. P 项：Kp * scale * error */
        float pTerm = param->kp[axis] * BF_P_TERM_SCALE * errorRate;

        /* 2. I 项：自身硬限幅抗饱和（itermLimit = itermWindup% × pidSumLimit，BF 语义，无跨环 Limit 标志耦合） */
#ifdef AFC7_FLYALG_DIRECTION_TEST
        /* 静态台架方向测试：ki 置 0，I 项恒 0，纯 P/D 判方向（测完删除本段及 AFCTestCorrObs.h 的宏） */
        s_bfState.integrator[axis] = 0.0f;
#else
        float itermLimit = 0.01f * param->itermWindup * param->pidSumLimit[axis];
        s_bfState.integrator[axis] += param->ki[axis] * BF_I_TERM_SCALE * errorRate * dt;
        s_bfState.integrator[axis] = ClampFloat(s_bfState.integrator[axis], -itermLimit, itermLimit);
#endif
        float iTerm = s_bfState.integrator[axis];

        /* 3. D 项：基于陀螺测量值微分（无设定值阶跃冲击）+ PT1 一阶低通滤波 */
        float deltaGyro = -(gyroMeasDegS[axis] - s_bfState.prevGyroDegS[axis]) * INNER_LOOP_FREQ_HZ;
        s_bfState.prevGyroDegS[axis] = gyroMeasDegS[axis];
        s_bfState.dtermFiltered[axis] += s_bfState.dtermLpfAlpha * (deltaGyro - s_bfState.dtermFiltered[axis]);
        float dTerm = param->kd[axis] * BF_D_TERM_SCALE * s_bfState.dtermFiltered[axis];

        /* 4. 总和限幅并按 BF 标准除以 1000 归一化至 [-0.5, 0.5] */
        float pidSum = ClampFloat(pTerm + iTerm + dTerm,
                                  -param->pidSumLimit[axis],
                                   param->pidSumLimit[axis]);
        axisOutNorm[axis] = pidSum / BF_PID_MIXER_SCALING;

        /* 记录分项供黑匣子分析 */
        if (logSnap != NULL) {
            logSnap->pTerm[axis]       = pTerm;
            logSnap->iTerm[axis]       = iTerm;
            logSnap->dTerm[axis]       = dTerm;
            logSnap->axisOutNorm[axis] = axisOutNorm[axis];
        }
    }
}

/* ============================ 插槽实现 2：可配置 X 混控（按 u8Motor 单字段分派） ============================ */
/* 读取通道功能配置 u8Motor：无 SHM 机架配置时回退缺省 QuadX（前 4 通道 M1~M4），保持 M33 独立调试兼容。 */
static inline uint8_t MotorGetChannelCfg(const TSHMMotorCfg *cfg, uint32_t i)
{
    if (cfg == NULL || cfg->u8MotorCount == 0U || i >= cfg->u8MotorCount) {
        return (i < 4U) ? (uint8_t)(i + 1U) : AFC7_CH_UNUSED;   /* 回退 M1~M4 */
    }
    return cfg->motor[i].u8Motor;
}

static void SimpleQuadXMixer_Step(float thrustNorm, const float axisOutNorm[3],
                                  const TAfcRateStabParam *param, float motorOutNorm[AFC_MAX_MOTORS])
{
    float T = ClampFloat(thrustNorm, param->idleThrottle, 1.0f);
    float R = axisOutNorm[0];
    float P = axisOutNorm[1];
    float Y = axisOutNorm[2] * param->yawDirection;

    const TSHMMotorCfg *cfg = motorGetShmCfg();

    float maxMotor = -10.0f;
    bool  anyMotor = false;
    for (uint32_t i = 0; i < AFC_MAX_MOTORS; ++i) {
        uint8_t v = MotorGetChannelCfg(cfg, i);
        if (AFC7_CH_IS_MOTOR(v)) {
            /* M1~M8 电机（混控电机或油门电机，编号即混控表行号；纯油门电机=混控表该行 T=1/R/P/Y=0） */
            const TMotorMixRule *mix = &param->mixTable[AFC7_CH_MOTOR_NO(v) - 1U];
            motorOutNorm[i] = T * mix->throttle
                            + R * mix->roll
                            + P * mix->pitch
                            + Y * mix->yaw;
            anyMotor = true;
            if (motorOutNorm[i] > maxMotor) { maxMotor = motorOutNorm[i]; }
        } else {
            motorOutNorm[i] = 0.0f;   /* 舵机/未使用：本阶段舵面未实现，保持 0 */
        }
    }

    /* 超上限整体平移下拉（仅对电机，保留满油门附近的三轴姿态差动控制权） */
    if (anyMotor && maxMotor > 1.0f) {
        float overflow = maxMotor - 1.0f;
        for (uint32_t i = 0; i < AFC_MAX_MOTORS; ++i) {
            if (AFC7_CH_IS_MOTOR(MotorGetChannelCfg(cfg, i))) {
                motorOutNorm[i] -= overflow;
            }
        }
    }

    /* 钳位：电机 [idle,1]，舵机 [-1,1]，未使用保持 0 */
    for (uint32_t i = 0; i < AFC_MAX_MOTORS; ++i) {
        uint8_t v = MotorGetChannelCfg(cfg, i);
        if (AFC7_CH_IS_MOTOR(v)) {
            motorOutNorm[i] = ClampFloat(motorOutNorm[i], param->idleThrottle, 1.0f);
        } else if (AFC7_CH_IS_SERVO(v)) {
            motorOutNorm[i] = ClampFloat(motorOutNorm[i], -1.0f, 1.0f);
        }
    }
}

/* ============================ 绑定当前激活的算法插槽 ============================ */
static PfnRateStabReset s_pfnRateReset = BfRatePid_Reset;
static PfnRateStabStep  s_pfnRateStep  = BfRatePid_Step;
static PfnMixerStep     s_pfnMixerStep = SimpleQuadXMixer_Step;

/* 计算一阶低通系数 alpha = dt / (rc + dt) */
static void RecalcDtermLpfAlpha(float cutoffHz)
{
    if (cutoffHz <= 0.1f) {
        s_bfState.dtermLpfAlpha = 1.0f;
    } else {
        float rc = 1.0f / (2.0f * 3.14159265f * cutoffHz);
        s_bfState.dtermLpfAlpha = INNER_LOOP_DT_SEC / (rc + INNER_LOOP_DT_SEC);
    }
}

/* ============================ 初始化与运行主入口 ============================ */
void AfcRateStabLayerInit(void)
{
    memset(&s_param, 0, sizeof(s_param));
    memset(&s_logSnap, 0, sizeof(s_logSnap));

    /* 默认赋予 Betaflight 经典四旋翼验证初值 (可在 QGC 中通过 SHM 覆盖) */
    s_param.kp[0] = 45.0f; s_param.kp[1] = 45.0f; s_param.kp[2] = 45.0f;
    s_param.ki[0] = 80.0f; s_param.ki[1] = 80.0f; s_param.ki[2] = 80.0f;
    s_param.kd[0] = 30.0f; s_param.kd[1] = 30.0f; s_param.kd[2] = 0.0f;

    s_param.itermWindup    = 80.0f;  /* 80% → itermLimit = R/P 400 / Yaw 320（对齐 BF 默认） */
    s_param.pidSumLimit[0] = 500.0f; s_param.pidSumLimit[1] = 500.0f; s_param.pidSumLimit[2] = 400.0f;
    s_param.dtermCutoffHz  = 90.0f;
    s_param.idleThrottle   = 0.05f;  /* 5% 怠速开度 */
    s_param.yawDirection   = -1.0f;  /* 偏航方向符号（+1 正常 / -1 反桨）。20261113已修正为-1.0f by zqhkd */

    /* 默认混控表：对齐 QGC 标准 QuadX (M1:右前, M2:左后, M3:左前, M4:右后)
     * 若硬件实际接线为 AFC-6 顺序，可直接修改此默认表或由 SHM 下发覆盖 */
    s_param.mixTable[0] = (TMotorMixRule){ 1.0f, -1.0f, +1.0f, -1.0f }; /* M1 右前 CCW */
    s_param.mixTable[1] = (TMotorMixRule){ 1.0f, +1.0f, -1.0f, -1.0f }; /* M2 左后 CCW */
    s_param.mixTable[2] = (TMotorMixRule){ 1.0f, +1.0f, +1.0f, +1.0f }; /* M3 左前 CW  */
    s_param.mixTable[3] = (TMotorMixRule){ 1.0f, -1.0f, -1.0f, +1.0f }; /* M4 右后 CW  */

    RecalcDtermLpfAlpha(s_param.dtermCutoffHz);
    s_pfnRateReset();

    /* 电机通道初始化在 InitializeModel 完成（用户接口/单步测试），此处不再重复 initMotor */
    s_initialized = true;
}

static inline void CommitMotorOutputs(const float motorOutNorm[AFC_MAX_MOTORS])
{
    /* 输出使能完全由运行时解锁状态决定（未解锁=0/电机测试值，解锁=混控输出），
     * 不再设编译期输出使能开关（对齐 PX4 actuator_armed / Betaflight ARMING_FLAG(ARMED)）。 */
    for (uint32_t i = 0; i < AFC_MAX_MOTORS; ++i) {
        /* 混控输出 [0,1] 直通：0=停(最小)、1=满油门，无需 *2-1 转换 */
        setMotorVal((uint8_t)i, motorOutNorm[i]);
    }
}

/* 把 4 路电机输出指令(motorOutNorm)的 IEEE-754 位模式写入 s_rateCtrlObs[8..11]，
 * 供 GDB 无电机调试时直读混控结果（0x3F800000=1.0 满油门，0x3D23D70A≈0.04 怠速）。
 * 仅在 s_logSnap.motorOutNorm 填充完成后调用。仅 AFC7_DIAG_CORRECTNESS_OBS 开启时编译。 */
#ifdef AFC7_DIAG_CORRECTNESS_OBS
static void RateCtrlObsRecordMotorOut(void)
{
    uint32_t u;
    for (uint32_t m = 0U; m < 4U; ++m) {
        memcpy(&u, &s_logSnap.motorOutNorm[m], sizeof(u));
        s_rateCtrlObs[8U + m] = u;
    }
}

/* ============================ 正确性观察落盘 ============================
 * 把 s_logSnap 的 float 字段按 IEEE-754 位模式转存到 obs_corr（uint32），
 * 并把运行/门控计数一并落盘。调用前提：s_logSnap 已完全填充、s_rateCtrlObs[4]/[6]
 * 已更新（即本函数须置于 s_rateCtrlObs 写完之后）。
 * 按子模块拆分：AFC7_OBS_RATE_LOOP（PID/指令/反馈/axisOutNorm/计数）、
 * AFC7_OBS_MIXER（motorOutNorm[0..11]）。仅 AFC7_DIAG_CORRECTNESS_OBS 开启时编译。 */
static void RateCtrlObsRecord(void)
{
#ifdef AFC7_OBS_RATE_LOOP
    {
        uint32_t u;
        obs_corr[OBS_IDX_RATE_RUN_CNT]   = s_rateCtrlObs[4];
        obs_corr[OBS_IDX_RATE_GATED_CNT] = s_rateCtrlObs[6];

        for (int i = 0; i < 3; ++i) {
            memcpy(&u, &s_logSnap.pTerm[i],        sizeof(u)); obs_corr[OBS_IDX_RATE_PTERM_R + i] = u;
            memcpy(&u, &s_logSnap.iTerm[i],        sizeof(u)); obs_corr[OBS_IDX_RATE_ITERM_R + i] = u;
            memcpy(&u, &s_logSnap.dTerm[i],        sizeof(u)); obs_corr[OBS_IDX_RATE_DTERM_R + i] = u;
            memcpy(&u, &s_logSnap.axisOutNorm[i],  sizeof(u)); obs_corr[OBS_IDX_RATE_AXIS_R   + i] = u;
            memcpy(&u, &s_logSnap.rateSpDegS[i],   sizeof(u)); obs_corr[OBS_IDX_RATE_CMD_R    + i] = u;
            memcpy(&u, &s_logSnap.gyroMeasDegS[i], sizeof(u)); obs_corr[OBS_IDX_RATE_GYRO_R   + i] = u;
        }
    }
#endif

#ifdef AFC7_OBS_MIXER
    {
        uint32_t u;
        for (uint32_t m = 0; m < AFC_MAX_MOTORS; ++m) {
            memcpy(&u, &s_logSnap.motorOutNorm[m], sizeof(u)); obs_corr[OBS_IDX_RATE_MOTOR0 + m] = u;
        }
    }
#endif
}

/* ===================== 飞行算法全链路时间历程缓冲实例 + 落盘 ===================== */
#ifdef AFC7_OBS_FLY_TRACE
volatile TFlyTraceSample s_flyTrace[AFC7_FLY_TRACE_LEN] = { 0 };
volatile uint32_t        s_flyTraceW = 0;

/* 2kHz 内环每 AFC7_FLY_TRACE_DIV 拍降采样写一拍（名义 50Hz）；解锁上升沿清零窗口；
 * 满 AFC7_FLY_TRACE_LEN 后停止（线性缓冲，不覆盖），一次解锁=一个测试窗口。 */
static void FlyTraceRecord(float thrustSpNorm, bool bArmedEnable)
{
    static uint32_t divCnt    = 0;
    static bool     prevArmed = false;

    if (bArmedEnable && !prevArmed) {   /* 解锁上升沿：清空，重新记录本次解锁后的机动 */
        s_flyTraceW = 0U;
        divCnt      = 0U;
    }
    prevArmed = bArmedEnable;

    if (++divCnt < AFC7_FLY_TRACE_DIV) return;
    divCnt = 0U;

    if (s_flyTraceW >= AFC7_FLY_TRACE_LEN) return;   /* 满则停 */
    volatile TFlyTraceSample *s = &s_flyTrace[s_flyTraceW++];
    for (int i = 0; i < 3; ++i) {
        s->rateSpDegS[i]   = s_logSnap.rateSpDegS[i];
        s->gyroMeasDegS[i] = s_logSnap.gyroMeasDegS[i];
        s->axisOutNorm[i]  = s_logSnap.axisOutNorm[i];
    }
    for (int m = 0; m < 4; ++m) {
        s->motorOutNorm[m] = s_logSnap.motorOutNorm[m];
    }
    s->thrustSpNorm = thrustSpNorm;
}
#endif /* AFC7_OBS_FLY_TRACE */

#endif /* AFC7_DIAG_CORRECTNESS_OBS */

void AfcRateStabLayerRun(EMemsArbitrationResult arbResult, const TImuData *arbImu,
                        const TAfcRateStabCmd *cmd)
{
    if (!s_initialized || cmd == NULL) return;

#if defined(AFC7_DIAG_CORRECTNESS_OBS) || defined(ARBITRATE_ETC_TEST_TIME_STUB)
    uint32_t t0 = DWT->CYCCNT;
#endif
    float gyroMeasDegS[3];
    for (int i = 0; i < 3; ++i) {
        gyroMeasDegS[i] = (arbResult != MEMS_ARB_HOLD && arbImu != NULL) ?
                          (arbImu->fGyro[i] * AFC_RAD_TO_DEG) : s_bfState.prevGyroDegS[i];
        s_logSnap.rateSpDegS[i]   = cmd->rateSpDegS[i];
        s_logSnap.gyroMeasDegS[i] = gyroMeasDegS[i];
    }

    /* 门控分支 1 & 2 & 3：电机安控断电 或 未解锁 或 已着陆完成
     *   -> 清零 PID 积分与滤波历史，输出 0(硬断电/测试值)/怠速并返回。
     *   电机安控 SG 向下=电调断电，最高优先，强制 0，不喂测试值/怠速。 */
    if (!cmd->bMotorSafe || !cmd->bArmedEnable || cmd->bLandComplete) {
        s_pfnRateReset();
        /* 保持 prevGyro 跟踪当前真实陀螺，防止解锁瞬间 D 项产生微分尖峰 */
        for (int i = 0; i < 3; ++i) {
            s_bfState.prevGyroDegS[i] = gyroMeasDegS[i];
            s_logSnap.pTerm[i] = s_logSnap.iTerm[i] = s_logSnap.dTerm[i] = s_logSnap.axisOutNorm[i] = 0.0f;
        }
        /* 电机安控断电：硬 0；未解锁：喂 Betaflight motor_disarmed[] 等价（电机测试值，超时回 0）；
         * 已解锁但着陆：怠速。对齐 Betaflight mixer.c:480-485 —— 电机测试与实飞共用同一提交点。 */
        for (uint32_t m = 0; m < AFC_MAX_MOTORS; ++m) {
            s_logSnap.motorOutNorm[m] = (!cmd->bMotorSafe)
                ? 0.0f
                : ((!cmd->bArmedEnable)
                    ? motorTestGetDisarmVal((uint8_t)m)
                    : s_param.idleThrottle);
        }
        CommitMotorOutputs(s_logSnap.motorOutNorm);

#ifdef AFC7_DIAG_CORRECTNESS_OBS
        RateCtrlObsRecordMotorOut();
        s_rateCtrlObs[3] = DWT->CYCCNT - t0;
        s_rateCtrlObs[5] = (uint32_t)arbResult;
        s_rateCtrlObs[6]++;
#endif
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
        PerfRecordCycles(PERF_IDX_RATE_STAB_TOTAL, DWT->CYCCNT - t0);
#endif
#ifdef AFC7_DIAG_CORRECTNESS_OBS
        RateCtrlObsRecord();
#ifdef AFC7_OBS_FLY_TRACE
        FlyTraceRecord(cmd->thrustSpNorm, cmd->bArmedEnable);
#endif
#endif
        return;
    }

    /* 空中闭环态：调用插槽 3（速率控制律）与插槽 4（混控器） */
    float axisOutNorm[3] = { 0.0f, 0.0f, 0.0f };
    s_pfnRateStep(cmd->rateSpDegS, gyroMeasDegS, INNER_LOOP_DT_SEC, &s_param, axisOutNorm, &s_logSnap);
#if defined(AFC7_DIAG_CORRECTNESS_OBS) || defined(ARBITRATE_ETC_TEST_TIME_STUB)
    uint32_t t1 = DWT->CYCCNT;
#endif

#ifdef AFC7_DIAG_CORRECTNESS_OBS
    /* GDB 观测：混控器收到的 thrustSpNorm 位模式（0x3F71C71C≈0.944 正常，0x00000000=传递丢失） */
    {
        uint32_t u;
        memcpy(&u, &cmd->thrustSpNorm, sizeof(u));
        s_rateCtrlObs[7] = u;
    }
#endif

    s_pfnMixerStep(cmd->thrustSpNorm, axisOutNorm, &s_param, s_logSnap.motorOutNorm);
#if defined(AFC7_DIAG_CORRECTNESS_OBS) || defined(ARBITRATE_ETC_TEST_TIME_STUB)
    uint32_t t2 = DWT->CYCCNT;
#endif

    CommitMotorOutputs(s_logSnap.motorOutNorm);
#ifdef AFC7_DIAG_CORRECTNESS_OBS
    RateCtrlObsRecordMotorOut();
#endif

#if defined(AFC7_DIAG_CORRECTNESS_OBS) || defined(ARBITRATE_ETC_TEST_TIME_STUB)
    uint32_t t3 = DWT->CYCCNT;
#endif

#ifdef AFC7_DIAG_CORRECTNESS_OBS
    s_rateCtrlObs[0] = t1 - t0;
    s_rateCtrlObs[1] = t2 - t1;
    s_rateCtrlObs[2] = t3 - t2;
    s_rateCtrlObs[3] = t3 - t0;
    s_rateCtrlObs[4]++;
    s_rateCtrlObs[5] = (uint32_t)arbResult;
#endif
#ifdef ARBITRATE_ETC_TEST_TIME_STUB
    PerfRecordCycles(PERF_IDX_RATE_STAB_PID,   t1 - t0);
    PerfRecordCycles(PERF_IDX_RATE_STAB_MIXER, t2 - t1);
    PerfRecordCycles(PERF_IDX_RATE_STAB_TOTAL, t3 - t0);
#endif
#ifdef AFC7_DIAG_CORRECTNESS_OBS
    RateCtrlObsRecord();
#ifdef AFC7_OBS_FLY_TRACE
    FlyTraceRecord(cmd->thrustSpNorm, cmd->bArmedEnable);
#endif
#endif
}

/* 供 50Hz 运动控制层任务更新参数本地副本（关中断原子替换，防 2kHz ISR 读到半写） */
void AfcRateStabLayerUpdateParam(const TAfcRateStabParam *newParam)
{
    if (newParam == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_param = *newParam;
    RecalcDtermLpfAlpha(s_param.dtermCutoffHz);
    __set_PRIMASK(primask);
}

/* 供黑匣子存盘读取当前速率稳定层观测快照（后台任务上下文，非 ISR） */
void AfcRateStabLayerGetLogSnap(TAfcRateStabLogSnap *outSnap)
{
    if (outSnap == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *outSnap = s_logSnap;
    __set_PRIMASK(primask);
}
