/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCMotor.c
 * 描    述 ： AFC-7 首版执行器（电机/舵机/电调）统一抽象层 — 实现
 *            枚举 + ops 函数指针表 + 通道实例，上层统一 float [0,1]（油门型）归一化接口。
 * 版    本 ： V1.12.261203
 *
 * 【协议实现策略】
 *   - 通用 PWM：定时器「输出比较(PWM1)」模式，硬件周期由 u16FreqHz 动态换算，
 *     只改 CCR 占空比；脉宽范围 minUs/maxUs 由 initMotor 传入。
 *     Oneshot125 属特殊 PWM 时序（freqHz=2000/minUs=125/maxUs=250），走通用 PWM 通路，无独立分支。
 *   - DShot150/300/600：定时器「bit 流编码」模式，ARR=位周期，DMA 逐位刷新 CCR，
 *     位周期由实例 u16DShotRate 查表得到。
 * 【定时器时钟】沿用 AFC6 基线：由 HAL_RCCEx_GetTimerCLKFreq 动态读取（与速率稳定层
 *     TIM12 同源），再按协议换算 PSC/ARR，避免硬编码时钟。
 *****************************************************************************/
#include "AFCMotor.h"
#include "tim.h"           /* htim1/htim2/htim8 —— 展开 AFC7_MOTOR_TIM_CH_TABLE 用 */
#include "AFCSHMComm.h"    /* gp_AFC7ShmMap + SHMReadData —— 分区1 机架电机配置读取 */
#include "AFC7BoardDefaults.h"  /* Afc7MotorCfgBoardDefaults —— 无 SHM 时的板级默认混控配置 */
#include "AFCShmCommon.h"  /* shmWriteGlobalFault + AFC_FAULT_* 32-bit 故障码 —— 全局故障上报 */
#include "stm32mp2xx.h"    /* __get_PRIMASK / __disable_irq / __set_PRIMASK —— 测试请求写临界区 */
#include <string.h>
#include "AFCTestCorrObs.h"  /* 排故场景观测开关 AFC7_OBS_SCEN_MOTOR */

extern uint64_t GetM33StampTimeUs(void);   /* 定义于 AFCTask.c（DWT 硬时标）：电机测试请求超时判定用 */

/* ======================= 内部诊断（GDB/Live Watch 直读；仅 AFC7_OBS_SCEN_MOTOR 开启时存在） ======================= */
#ifdef AFC7_OBS_SCEN_MOTOR
volatile uint32_t g_motorSendCnt = 0;     /* setMotorVal 实际落盘次数 */
volatile uint32_t g_initMotorFailCnt = 0; /* initMotor 失败累计 */
volatile uint32_t g_dshotIrqCnt = 0U;     /* DShot 单次 DMA 已发帧计数（dshotStartDma 每次成功启动 +1，Live-Watch 观测） */
#endif

/* ======================= 内部状态 ======================= */
static MotorInstance_t s_instances[MOTOR_CH_MAX];

/* 逻辑执行器编号 → 物理输出通道 映射表（PX4 actuator_motors/actuator_servos、Betaflight resource 同款思想）。
 * 逻辑编号 = 控制算法/混控/QGC 使用的电机(舵机)编号；物理通道 = 板级 g_motorBoardTimChMap 下标。
 * 缺省恒等映射（编号==物理通道，测试阶段用）；readMotorFromShm 从 SHM 机架配置按 motor[i].u8PhysCh 覆盖。 */
static uint8_t s_actuatorPhysCh[MOTOR_CH_MAX];
/* 无 SHM（M33 独立调试）时的缺省「逻辑执行器编号→物理通道」映射表（来自 AFC7BoardConfig.h） */
static const uint8_t s_defaultPhysCh[AFC7_MOTOR_NUM_MAX] = AFC7_MOTOR_DEFAULT_PHYS_CH_TABLE;

/* 板级 12 路 PWM 通道映射（唯一定义点，来自 AFC7BoardConfig.h） */
const MotorTimCh_t g_motorBoardTimChMap[AFC7_MOTOR_TIM_CH_COUNT] = AFC7_MOTOR_TIM_CH_TABLE;

/* ======================= DShot 单次 DMA（对齐 Betaflight/PX4，NORMAL 模式发 1 帧即停） =======================
 * 架构：每个 DShot 电机用 1 个独立 HPDMA1 通道（ch8~15），单次(NORMAL)把 20 位位图刷进对应 CCR。
 *   - 位图布局 [16 数据位][4 GAP 位]：16 数据位 MSB 先，帧尾 4 个纯低 GAP 位。
 *   - setMotorVal 每次调用：编码 1 帧进单缓冲 + DCACHE clean + 启动一次 DMA，发完 1 帧硬件自动停。
 *   - 无撕裂：2kHz 环 500μs 才调一次，DMA 60μs 就发完，写缓冲时 DMA 必然已停（再加判忙锁双保险）。
 *   - 无完成中断：帧与帧之间留 ~440μs 空闲窗口，供双向 DShot 遥测回传（电调占用总线）。 */

#define MOTOR_DSHOT_DMA_CH_MAX   8U   /* 板级最多 8 路 DShot（TIM1×4 + TIM2×4） */

/* HPDMA1 ch8~15 占用掩码：bit i = ch(8+i) 被 DShot 占用；其它硬件用前查 motorDshotDmaIsFree */
volatile uint32_t g_dshotDmaUsedMask = 0U;

/* DShot DMA 通道池（软件约定，非板级事实）：物理通道 0~7 → HPDMA1 ch8~15 */
static DMA_Channel_TypeDef *const s_dshotDmaCh[MOTOR_DSHOT_DMA_CH_MAX] = {
    HPDMA1_Channel8,  HPDMA1_Channel9,  HPDMA1_Channel10, HPDMA1_Channel11,
    HPDMA1_Channel12, HPDMA1_Channel13, HPDMA1_Channel14, HPDMA1_Channel15,
};

bool motorDshotDmaIsFree(uint8_t idx)
{
    return (idx < MOTOR_DSHOT_DMA_CH_MAX) && ((g_dshotDmaUsedMask & (1UL << idx)) == 0U);
}

/* 单个 DShot 通道的单次 DMA 状态（NORMAL 模式：每次 setMotorVal 发 1 帧，发完即停） */
typedef struct {
    bool                 active;    /* 本通道已配置单次 DMA */
    TIM_HandleTypeDef   *htim;      /* 定时器句柄 */
    uint32_t             timCh;     /* TIM_CHANNEL_x */
    DMA_HandleTypeDef    hdma;      /* 本通道 DMA 句柄 */
    uint32_t             arr;       /* 位周期 tick 数（ARR+1） */
    uint32_t             bit1;      /* bit1 CCR（3/4 高） */
    uint32_t             bit0;      /* bit0 CCR（3/8 高） */
    __ALIGNED(32U)
    uint32_t             buf[MOTOR_DSHOT_DMA_LEN];  /* 单缓冲：1 帧位图 [16数据 + GAP]，32B 对齐 */
} DShotCh_t;

static DShotCh_t s_dshot[MOTOR_DSHOT_DMA_CH_MAX];

/* DCACHE 按地址段 clean（写回 CPU 脏行到 DDR，供 DMA 读取最新缓冲）。
 * 【排故】旧实现 while(SR.BUSYF) 无超时死等：DCache 命令一旦 BUSYF 不回落（与 GPS/RC
 * IDLE 中断的 Invalidate 命令竞争 CMD 寄存器时可能发生），2kHz 中断就被卡死 → 看门狗复位整机。
 * 症状：电机转动/回 0 瞬间整机崩溃重启。改用 Common 的 AFC_DcacheCleanRange：
 * 带 FCR 清尾 + DWT 绝对死线超时，与 GPS/RC 的 AFC_DcacheInvalidateRange 同源、行为一致。 */
static void motorDcacheCleanRange(uint32_t start, uint32_t end)
{
    AFC_DcacheCleanRange(start, end);
}

/* 定时器 → DShot 通道槽位基索引（TIM1→0，TIM2→4；其它不支持 DShot → -1） */
static int dshotTimBaseIdx(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) { return 0; }
    if (htim->Instance == TIM2) { return 4; }
    return -1;
}

/* (htim, timCh) → DShot 通道槽位索引（0~7）。timCh：CH1=0/CH2=4/CH3=8/CH4=12 → 右移2位得 0~3。 */
static int dshotChIndex(TIM_HandleTypeDef *htim, uint32_t timCh)
{
    int base = dshotTimBaseIdx(htim);
    if (base < 0) {
        return -1;
    }
    return base + (int)(timCh >> 2U);
}

/* ======================= 定时器组硬件约束状态表 =======================
 * 以 TIM_HandleTypeDef* 为 key，记录该定时器当前绑定的协议类型、PWM 频率、通道数。
 * 静态内部表，不对模块外暴露，仅在 initMotorCommon / deinit 流程内部查询维护。 */
#define MOTOR_TIM_GROUP_MAX  8U    /* 板级最多 3 个定时器，留足余量 */

typedef struct {
    TIM_HandleTypeDef *htim;        /* 定时器句柄（NULL = 空闲槽） */
    uint8_t            u8Proto;     /* 协议：MOTOR_PWM / MOTOR_DSHOT（0 = 空闲） */
    uint16_t           u16FreqHz;   /* PWM 频率（DShot 无效） */
    uint8_t            u8ChCnt;     /* 该定时器已绑定通道数 */
} MotorTimGroup_t;

static MotorTimGroup_t s_timGroups[MOTOR_TIM_GROUP_MAX];

/* ======================= 内部工具 ======================= */

/* 定时器计数时钟（Hz）：按 htim 实例读取「定时器真实时钟」，不硬编码。
 * 【排故关键】STM32MP2 上 TIM 时钟 ≠ APB 总线时钟：TIM 由 ICN_LS_MCU 经 TIMGxPRER 分频，
 * 必须用 HAL_RCCEx_GetTimerCLKFreq(RCC_PERIPHCLK_TIMx) 取真实值。此前误用
 * RCC_CLOCKTYPE_ICN_APB1/APB2（APB 总线时钟），比真实 TIM 时钟偏高约 4~5%，
 * 导致 DShot 位周期/高电平整体偏移（实测 bit0 1.32μs / bit1 2.6μs，超规范标称约 5%）。 */
static uint32_t motorTimerClkHz(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        return HAL_RCCEx_GetTimerCLKFreq(RCC_PERIPHCLK_TIM1);
    }
    if (htim->Instance == TIM2) {
        return HAL_RCCEx_GetTimerCLKFreq(RCC_PERIPHCLK_TIM2);
    }
    if (htim->Instance == TIM8) {
        return HAL_RCCEx_GetTimerCLKFreq(RCC_PERIPHCLK_TIM8);
    }
    /* 未列出的定时器（TIM4/TIM5/TIM12 等）兜底：仍用 APB1，待用到时再补对应 PERIPHCLK */
    return HAL_RCC_GetFreq(RCC_CLOCKTYPE_ICN_APB1);
}

/* 油门型归一化 [0,1] -> 微秒脉宽，四舍五入 */
static uint16_t normToUs(float val, uint16_t minUs, uint16_t maxUs)
{
    if (val <= MOTOR_INPUT_MIN) {
        return minUs;
    }
    if (val >= MOTOR_INPUT_MAX) {
        return maxUs;
    }
    /* 油门型 [0,1] → [minUs,maxUs] 线性：0=停(最小脉宽)、1=满(最大脉宽) */
    return (uint16_t)((float)minUs + val * (float)(maxUs - minUs) + 0.5f);
}

/* 舵机型归一化 [-1,+1] -> 微秒脉宽：-1=最小、0=中位、+1=最大，四舍五入 */
static uint16_t servoNormToUs(float val, uint16_t minUs, uint16_t maxUs)
{
    if (val <= -1.0f) {
        return minUs;
    }
    if (val >= 1.0f) {
        return maxUs;
    }
    float center = (float)(minUs + maxUs) * 0.5f;
    float halfRange = (float)(maxUs - minUs) * 0.5f;
    return (uint16_t)(center + val * halfRange + 0.5f);
}

/* 油门型归一化 [0,1] -> DShot 油门：0=解绑(0)，(0,1] 映射到 48~2047（1~47 锁止不输出） */
static uint16_t dshotNormToThrottle(float val)
{
    if (val <= MOTOR_INPUT_MIN) {
        return MOTOR_DSHOT_DISARM;   /* 0 = 解绑/停 */
    }
    if (val >= MOTOR_INPUT_MAX) {
        return MOTOR_DSHOT_MAX;      /* 2047 = 满油门 */
    }
    /* 油门型 [0,1] → [48,2047] 线性：0=解绑、(0,1]=怠速~满，规避 1~47 保留禁区 */
    return MOTOR_DSHOT_IDLE
         + (uint16_t)(val * (float)(MOTOR_DSHOT_MAX - MOTOR_DSHOT_IDLE));
}

/* 按 (htim, timCh) 反查通道实例（PWM set 取 minUs/maxUs、init 取 u16FreqHz/u16DShotRate 用） */
static MotorInstance_t *motorFindInstance(TIM_HandleTypeDef *htim, uint32_t timCh)
{
    for (uint32_t i = 0U; i < MOTOR_CH_MAX; i++) {
        if (s_instances[i].ops != NULL
            && s_instances[i].htim == htim
            && s_instances[i].timCh == timCh) {
            return &s_instances[i];
        }
    }
    return NULL;
}

/* 全局故障上报：累加失败计数 + 写入 SHM 全局故障队列（32-bit 故障码） */
static void motorReportFault(uint8_t ch, uint16_t faultType, const char *szMsg)
{
#ifdef AFC7_OBS_SCEN_MOTOR
    g_initMotorFailCnt++;
#endif
    shmWriteGlobalFault(AFC_FAULT(AFC_FAULT_SEG_MOTOR, ch, faultType), szMsg);
}

/* ======================= DShot 纯帧编码（CRC4 标准算法，无软循环） ======================= */

/* CRC4：对 12 位值 (throttle<<1 | telemetry) 计算。标准 DShot 规范：不取反（XOR 3 个 nibble）。
 * 对齐 Betaflight prepareDshotPacket()：只有双向遥测(useDshotTelemetry)才取反 ~csum，标准 DShot 不取反。
 * 注：取反会导致标准电调 CRC 校验失败、拒收所有帧（历史电机不转的根因）。 */
static uint8_t dshotCrc4(uint16_t value12)
{
    uint16_t v = value12 & 0x0FFFU;
    return (uint8_t)((v ^ (v >> 4) ^ (v >> 8)) & 0x0FU);
}

/* 组装 16 位 DShot 帧：[15:5] 油门(11) [4] 遥测请求 [3:0] CRC4 */
static uint16_t dshotEncodeFrame(uint16_t throttle, uint8_t telemetry)
{
    uint16_t t = throttle & 0x07FFU;
    uint16_t value12 = (uint16_t)((t << 1) | (telemetry & 0x01U));
    return (uint16_t)((t << 5) | (uint16_t)((telemetry & 0x01U) << 4) | dshotCrc4(value12));
}

/* DShot 速率 -> 位周期(ns) 查表 */
static uint32_t dshotRateToBitPeriodNs(uint16_t u16Rate)
{
    switch (u16Rate) {
        case MOTOR_DSHOT_RATE_150:  return MOTOR_DSHOT150_BIT_NS;
        case MOTOR_DSHOT_RATE_300:  return MOTOR_DSHOT300_BIT_NS;
        case MOTOR_DSHOT_RATE_600:  return MOTOR_DSHOT600_BIT_NS;
        case MOTOR_DSHOT_RATE_1200: return MOTOR_DSHOT1200_BIT_NS;
        default:                    return 0U;
    }
}

/* ======================= 定时器组约束校验/绑定/释放 ======================= */

/* 校验：新通道配置是否与同一定时器上已绑定的其它通道冲突 */
static bool motorTimGroupCheck(TIM_HandleTypeDef *htim, MotorProtoType_t proto, uint16_t u16FreqHz, uint8_t ch)
{
    for (uint32_t i = 0U; i < MOTOR_TIM_GROUP_MAX; i++) {
        if (s_timGroups[i].htim != htim) {
            continue;
        }
        /* 规则2：同一个 htim 不允许同时存在 PWM 和 DShot 通道 */
        if (s_timGroups[i].u8Proto != (uint8_t)proto) {
            motorReportFault(ch, AFC_FAULT_TYPE_CFG_TIM_CONFLICT, "同定时器不能混用PWM与DShot");
            return false;
        }
        /* 规则1：同一个 htim 下所有 PWM 通道频率必须完全一致 */
        if (proto == MOTOR_PWM && s_timGroups[i].u16FreqHz != u16FreqHz) {
            motorReportFault(ch, AFC_FAULT_TYPE_CFG_TIM_CONFLICT, "同定时器PWM频率配置冲突");
            return false;
        }
        return true;
    }
    return true;   /* 新定时器，无冲突 */
}

/* 绑定：新通道加入定时器组 */
static void motorTimGroupBind(TIM_HandleTypeDef *htim, MotorProtoType_t proto, uint16_t u16FreqHz)
{
    for (uint32_t i = 0U; i < MOTOR_TIM_GROUP_MAX; i++) {
        if (s_timGroups[i].htim == htim) {
            s_timGroups[i].u8ChCnt++;
            return;
        }
    }
    for (uint32_t i = 0U; i < MOTOR_TIM_GROUP_MAX; i++) {
        if (s_timGroups[i].htim == NULL) {
            s_timGroups[i].htim = htim;
            s_timGroups[i].u8Proto = (uint8_t)proto;
            s_timGroups[i].u16FreqHz = u16FreqHz;
            s_timGroups[i].u8ChCnt = 1U;
            return;
        }
    }
}

/* 释放：通道离开定时器组；该定时器所有通道释放后清空记录 */
static void motorTimGroupRelease(TIM_HandleTypeDef *htim)
{
    for (uint32_t i = 0U; i < MOTOR_TIM_GROUP_MAX; i++) {
        if (s_timGroups[i].htim == htim) {
            if (s_timGroups[i].u8ChCnt > 0U) {
                s_timGroups[i].u8ChCnt--;
            }
            if (s_timGroups[i].u8ChCnt == 0U) {
                memset(&s_timGroups[i], 0, sizeof(s_timGroups[i]));
            }
            return;
        }
    }
}

/* ======================= 定时器基础配置 ======================= */

/* 按协议重配定时器 PSC/ARR（PWM 用 1MHz tick，DShot 用 20MHz tick） */
/* noinline：-O2 下防止被内联，保持独立符号/行号，否则 GDB 单步初始化路径会出现行号错乱假象 */
__attribute__((noinline))
static bool motorConfigTimer(TIM_HandleTypeDef *htim, uint32_t tickHz, uint32_t periodUs, uint32_t bitPeriodNs)
{
    uint32_t clk = motorTimerClkHz(htim);
    if (clk == 0U) {
        return false;
    }

    uint32_t psc = clk / tickHz;
    if (psc == 0U) {
        return false;   /* 定时器时钟过低，无法达到目标 tick */
    }
    psc -= 1U;

    /* 实际 tick 频率 = clk/(psc+1)：clk 不被 tickHz 整除时（如 192MHz/20MHz=9.6→9），
     * 实际 tick 会偏离名义 tickHz，ARR 必须按「实际 tick」换算，否则位周期整体偏移。 */
    uint32_t actualTickHz = clk / (psc + 1U);
    uint32_t arr;

    if (bitPeriodNs != 0U) {
        /* DShot：ARR = 位周期(实际 tick 数)，四舍五入，uint64 防溢出 */
        arr = (uint32_t)(((uint64_t)bitPeriodNs * actualTickHz + 500000000ULL) / 1000000000ULL);
    } else {
        /* PWM：ARR = 周期(实际 tick 数)，四舍五入 */
        arr = (uint32_t)(((uint64_t)periodUs * actualTickHz + 500000ULL) / 1000000ULL);
    }
    if (arr < 2U) {
        return false;   /* ARR 至少 2，避免 Period=arr-1 下溢 */
    }

    __HAL_TIM_DISABLE(htim);
    htim->Init.Prescaler = psc;
    htim->Init.Period = arr - 1U;
    if (HAL_TIM_PWM_Init(htim) != HAL_OK) {
        return false;
    }
    return true;
}

/* 配置通道为 PWM1 输出比较模式并启动 */
__attribute__((noinline))
static bool motorStartPwmChannel(TIM_HandleTypeDef *htim, uint32_t ch, uint32_t pulseTicks)
{
    TIM_OC_InitTypeDef oc;
    memset(&oc, 0, sizeof(oc));
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = pulseTicks;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(htim, &oc, ch) != HAL_OK) {
        return false;
    }
    return HAL_TIM_PWM_Start(htim, ch) == HAL_OK;
}

/* ======================= PWM 类 ops ======================= */

__attribute__((noinline))
static bool pwmInit(TIM_HandleTypeDef *htim, uint32_t ch)
{
    /* 反查实例取 u16FreqHz，动态计算 PWM 周期 */
    MotorInstance_t *inst = motorFindInstance(htim, ch);
    if (inst == NULL || inst->u16FreqHz == 0U) {
        return false;
    }
    uint32_t periodUs = 1000000U / inst->u16FreqHz;   /* 1MHz tick -> 周期 us */
    if (!motorConfigTimer(htim, MOTOR_TICK_HZ_PWM, periodUs, 0U)) {
        return false;
    }
    return motorStartPwmChannel(htim, ch, 0U);
}

static void pwmDeinit(TIM_HandleTypeDef *htim, uint32_t ch)
{
    __HAL_TIM_SET_COMPARE(htim, ch, 0U);   /* 先拉低电平，安全关断 */
    (void)HAL_TIM_PWM_Stop(htim, ch);
}

static void pwmSet(TIM_HandleTypeDef *htim, uint32_t ch, float val)
{
    MotorInstance_t *inst = motorFindInstance(htim, ch);
    if (inst == NULL) {
        return;
    }
    uint32_t pulse = inst->bIsServo
        ? (uint32_t)servoNormToUs(val, inst->u16MinUs, inst->u16MaxUs)
        : (uint32_t)normToUs(val, inst->u16MinUs, inst->u16MaxUs);
    __HAL_TIM_SET_COMPARE(htim, ch, pulse);
}

/* ======================= DShot ops ======================= */

/* 定时器 DShot 时序已配置标志（0=TIM1, 1=TIM2）：避免同一 htim 的 4 个通道重复配 PSC/ARR */
static bool s_dshotTimCfg[2] = { false, false };

static void dshotEncodeChannel(DShotCh_t *dc);   /* 前向声明，dshotInit 里预填缓冲用 */

__attribute__((noinline))
static bool dshotInit(TIM_HandleTypeDef *htim, uint32_t ch)
{
    MotorInstance_t *inst = motorFindInstance(htim, ch);
    if (inst == NULL) {
        return false;
    }
    uint32_t bitPeriodNs = dshotRateToBitPeriodNs(inst->u16DShotRate);
    if (bitPeriodNs == 0U) {
        return false;
    }
    int idx = dshotChIndex(htim, ch);
    if (idx < 0) {
        return false;
    }
    DShotCh_t *dc = &s_dshot[idx];

    /* 已激活：同通道重初始化只更新实例，不动 DMA */
    if (dc->active) {
        return true;
    }

    /* 同一 htim 首次配 DShot：配位周期 PSC/ARR（4 通道共享，只配一次） */
    uint32_t timIdx = (htim->Instance == TIM1) ? 0U : 1U;
    if (!s_dshotTimCfg[timIdx]) {
        if (!motorConfigTimer(htim, MOTOR_TICK_HZ_DSHOT, 0U, bitPeriodNs)) {
            return false;
        }
        s_dshotTimCfg[timIdx] = true;
    }
    dc->htim  = htim;
    dc->timCh = ch;
    dc->arr   = htim->Instance->ARR + 1U;
    dc->bit1  = dc->arr * MOTOR_DSHOT_BIT1_NUM / MOTOR_DSHOT_BIT1_DEN;  /* 3/4 */
    dc->bit0  = dc->arr * MOTOR_DSHOT_BIT0_NUM / MOTOR_DSHOT_BIT0_DEN;  /* 3/8 */

    /* 配置本通道 PWM1 输出（CCR 由单次 DMA 逐位刷新） */
    TIM_OC_InitTypeDef oc;
    memset(&oc, 0, sizeof(oc));
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(htim, &oc, ch) != HAL_OK) {
        return false;
    }
    if (HAL_TIM_PWM_Start(htim, ch) != HAL_OK) {
        return false;
    }

    /* 使能定时器 update 事件的 DMA 请求(UDE)：HPDMA 的 TIMx_UP 硬件请求靠它触发。
     * 旧 Burst 代码由 HAL_TIM_DMABurst_MultiWriteStart 内部完成，单通道 HAL_DMA_Start 需手动补。 */
    __HAL_TIM_ENABLE_DMA(htim, TIM_DMA_UPDATE);

    /* 配置本通道单次 DMA（NORMAL 模式，发 1 帧即停，对齐 Betaflight pwm_output_dshot_hal.c）。
     * 必须先开 HPDMA1 时钟（HPDMA1 未在 Linux 设备树启用，M33 自开）。 */
    __HAL_RCC_HPDMA1_CLK_ENABLE();
    DMA_HandleTypeDef *hdma = &dc->hdma;
    memset(hdma, 0, sizeof(*hdma));
    hdma->Instance = s_dshotDmaCh[idx];
    hdma->Init.Request               = (htim->Instance == TIM1) ? HPDMA_REQUEST_TIM1_UP : HPDMA_REQUEST_TIM2_UP;
    hdma->Init.BlkHWRequest          = DMA_BREQ_SINGLE_BURST;
    hdma->Init.Direction             = DMA_MEMORY_TO_PERIPH;
    hdma->Init.SrcInc                = DMA_SINC_INCREMENTED;
    hdma->Init.DestInc               = DMA_DINC_FIXED;
    hdma->Init.SrcDataWidth          = DMA_SRC_DATAWIDTH_WORD;
    hdma->Init.DestDataWidth         = DMA_DEST_DATAWIDTH_WORD;
    hdma->Init.Priority              = DMA_LOW_PRIORITY_LOW_WEIGHT;
    hdma->Init.SrcBurstLength        = 1;
    hdma->Init.DestBurstLength       = 1;
    hdma->Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT1;
    hdma->Init.TransferEventMode     = DMA_TCEM_BLOCK_TRANSFER;
    hdma->Init.Mode                  = DMA_NORMAL;   /* 单次，发完即停 */
    if (HAL_DMA_Init(hdma) != HAL_OK) {
        return false;
    }

    /* 预填缓冲为 DShot-0 帧（初始即可读），并 clean 到 DDR */
    dshotEncodeChannel(dc);
    motorDcacheCleanRange((uint32_t)dc->buf, (uint32_t)dc->buf + sizeof(dc->buf));

    /* 标记 active + 占用掩码。DMA 不在此启动，首次 setMotorVal 时启动。 */
    dc->active = true;
    g_dshotDmaUsedMask |= (1UL << idx);
    return true;
}

static void dshotDeinit(TIM_HandleTypeDef *htim, uint32_t ch)
{
    int idx = dshotChIndex(htim, ch);
    if (idx < 0) {
        return;
    }
    DShotCh_t *dc = &s_dshot[idx];
    if (dc->active) {
        (void)HAL_DMA_Abort(&dc->hdma);
        (void)HAL_DMA_DeInit(&dc->hdma);
        dc->active = false;
        g_dshotDmaUsedMask &= ~(1UL << idx);
    }
    __HAL_TIM_SET_COMPARE(htim, ch, 0U);   /* 拉低电平 */
}

/* 启动一次单次 DMA：把已编码好的 dc->buf 发 1 帧（NORMAL 模式，发完硬件自动停）。 */
static void dshotStartDma(DShotCh_t *dc)
{
    /* 判忙：上帧还没发完就跳过（2kHz 下 500μs >> 60μs，不该发生，纯防御） */
    if ((dc->hdma.Instance->CCR & DMA_CCR_EN) != 0U) {
        return;
    }
    /* 单次 DMA 完成后 HAL 状态停在 BUSY（无中断复位），手动复位以复用 HAL_DMA_Start */
    dc->hdma.State = HAL_DMA_STATE_READY;
    dc->hdma.Lock  = HAL_UNLOCKED;

    uint32_t ccrAddr = (uint32_t)(&dc->htim->Instance->CCR1 + (dc->timCh >> 2U));
    if (HAL_DMA_Start(&dc->hdma, (uint32_t)dc->buf, ccrAddr, MOTOR_DSHOT_DMA_LEN * 4U) == HAL_OK) {
#ifdef AFC7_OBS_SCEN_MOTOR
        g_dshotIrqCnt++;   /* 重定义为「已发帧计数」 */
#endif
    }
}

static void dshotSet(TIM_HandleTypeDef *htim, uint32_t ch, float val)
{
    (void)val;   /* 油门值已存实例 curVal（setMotorVal 写入），此处编码该 curVal 发 1 帧 */
    int idx = dshotChIndex(htim, ch);
    if (idx < 0) {
        return;
    }
    DShotCh_t *dc = &s_dshot[idx];
    if (!dc->active) {
        return;
    }
    dshotEncodeChannel(dc);
    motorDcacheCleanRange((uint32_t)dc->buf, (uint32_t)dc->buf + sizeof(dc->buf));
    dshotStartDma(dc);
}

static void dshotSendCmd(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t cmd)
{
    MotorInstance_t *inst = motorFindInstance(htim, ch);
    if (inst == NULL) {
        return;
    }
    inst->u16RawThrottle = cmd & 0x07FFU;   /* 特殊指令 1~47（11 位内） */
    inst->bRawThrottle = true;

    int idx = dshotChIndex(htim, ch);
    if (idx < 0) {
        return;
    }
    DShotCh_t *dc = &s_dshot[idx];
    if (!dc->active) {
        return;
    }
    dshotEncodeChannel(dc);
    motorDcacheCleanRange((uint32_t)dc->buf, (uint32_t)dc->buf + sizeof(dc->buf));
    dshotStartDma(dc);
}

/* ======================= ops 表（枚举 -> 函数指针） ======================= */

static const MotorOps_t s_opsPwm = {
    pwmInit, pwmDeinit, pwmSet, NULL
};

static const MotorOps_t s_opsDshot = {
    dshotInit, dshotDeinit, dshotSet, dshotSendCmd
};

static const MotorOps_t *motorOpsForProto(MotorProtoType_t proto)
{
    switch (proto) {
        case MOTOR_PWM:   return &s_opsPwm;
        case MOTOR_DSHOT: return &s_opsDshot;
        default:          return NULL;
    }
}

/* ======================= 顶层 API ======================= */

/* 通道初始化公共入口：绑定协议 + 定时器 + 通道 + 时序参数 */
__attribute__((noinline))
static bool initMotorCommon(uint8_t ch, MotorProtoType_t proto, bool bIsServo, TIM_HandleTypeDef *htim,
                            uint32_t timCh, uint16_t u16MinUs, uint16_t u16MaxUs,
                            uint16_t u16FreqHz, uint16_t u16DShotRate)
{
    /* 1. 参数合法性校验 */
    if (ch >= MOTOR_CH_MAX || htim == NULL || htim->Instance == NULL) {
        motorReportFault(ch, AFC_FAULT_TYPE_CFG_NULL_HANDLE, "定时器句柄为空");
        return false;
    }
    if (proto != MOTOR_PWM && proto != MOTOR_DSHOT) {
        motorReportFault(ch, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "非法协议类型");
        return false;
    }
    if (proto == MOTOR_PWM && u16MinUs >= u16MaxUs) {
        motorReportFault(ch, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "PWM脉宽上下限非法");
        return false;
    }
    if (proto == MOTOR_PWM && (u16FreqHz < MOTOR_PWM_FREQ_MIN_HZ || u16FreqHz > MOTOR_PWM_FREQ_MAX_HZ)) {
        motorReportFault(ch, AFC_FAULT_TYPE_CFG_RATE_INVALID, "PWM频率越界");
        return false;
    }
    if (proto == MOTOR_DSHOT
        && u16DShotRate != MOTOR_DSHOT_RATE_150
        && u16DShotRate != MOTOR_DSHOT_RATE_300
        && u16DShotRate != MOTOR_DSHOT_RATE_600
        && u16DShotRate != MOTOR_DSHOT_RATE_1200) {
        motorReportFault(ch, AFC_FAULT_TYPE_CFG_RATE_INVALID, "DShot速率非法");
        return false;
    }

    const MotorOps_t *ops = motorOpsForProto(proto);
    if (ops == NULL) {
        motorReportFault(ch, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "非法协议类型");
        return false;
    }

    MotorInstance_t *inst = &s_instances[ch];

    /* 2. 释放旧配置（同步清理定时器组状态） */
    if (inst->ops != NULL && inst->ops->deinit != NULL && inst->htim != NULL) {
        inst->ops->deinit(inst->htim, inst->timCh);
        motorTimGroupRelease(inst->htim);
    }

    /* 3. 定时器组约束校验（新配置 vs 同定时器其它已绑定通道） */
    if (!motorTimGroupCheck(htim, proto, u16FreqHz, ch)) {
        memset(inst, 0, sizeof(*inst));
        return false;
    }

    /* 4. 预置实例字段（init 内部经 motorFindInstance 反查 u16FreqHz / u16DShotRate） */
    inst->htim = htim;
    inst->timCh = timCh;
    inst->proto = proto;
    inst->ops = ops;
    inst->bIsServo = bIsServo;
    inst->u16MinUs = u16MinUs;
    inst->u16MaxUs = u16MaxUs;
    inst->u16FreqHz = u16FreqHz;
    inst->u16DShotRate = u16DShotRate;
    inst->curVal = MOTOR_INPUT_MIN;

    /* 5. 初始化 */
    if (!ops->init(htim, timCh)) {
        memset(inst, 0, sizeof(*inst));
        motorReportFault(ch, AFC_FAULT_TYPE_CFG_TIMEOUT, "定时器初始化失败");
        return false;
    }

    /* 6. 绑定定时器组 */
    motorTimGroupBind(htim, proto, u16FreqHz);

    return true;
}

/* ======================= initMotor 统一入口（典型类型 → 参数 → 初始化） ======================= */

/* 典型类型 → (协议, 输出类别, PWM时序, DShot速率) 静态查找表，索引 = EMotorTypType_t 枚举值。
 * bIsServo=false 油门型 val∈[0,1]；bIsServo=true 舵机型 val∈[-1,+1]。
 * PWM/DSHOT CUSTOM 缺省 50Hz/1000/2000us、DSHOT 缺省 300kbps（无 freq→50Hz，无 rate→300）。 */
typedef struct {
    MotorProtoType_t proto;
    bool             bIsServo;
    uint16_t         u16FreqHz;
    uint16_t         u16MinUs;
    uint16_t         u16MaxUs;
    uint16_t         u16DShotRate;
} MotorTypeParams_t;

static const MotorTypeParams_t s_motorTypeParams[AFC_MOTOR_TYP_COUNT] = {
    /* AFC_MOTOR_PWM_CUSTOM   */ { MOTOR_PWM,   false, PWM_FREQ_50HZ,   1000U, 2000U, 0U                  },
    /* AFC_MOTOR_DSHOT_CUSTOM */ { MOTOR_DSHOT, false, 0U,              0U,    0U,    MOTOR_DSHOT_RATE_300 },
    /* AFC_MOTOR_PWM_50HZ     */ { MOTOR_PWM,   false, PWM_FREQ_50HZ,   1000U, 2000U, 0U                  },
    /* AFC_MOTOR_PWM_333HZ    */ { MOTOR_PWM,   false, PWM_FREQ_333HZ,  1000U, 2000U, 0U                  },
    /* AFC_MOTOR_PWM_400HZ    */ { MOTOR_PWM,   false, PWM_FREQ_400HZ,  1000U, 2000U, 0U                  },
    /* AFC_MOTOR_ONESHOT125   */ { MOTOR_PWM,   false, PWM_FREQ_2000HZ, 125U,  250U,  0U                  },
    /* AFC_MOTOR_DSHOT150     */ { MOTOR_DSHOT, false, 0U,              0U,    0U,    MOTOR_DSHOT_RATE_150 },
    /* AFC_MOTOR_DSHOT300     */ { MOTOR_DSHOT, false, 0U,              0U,    0U,    MOTOR_DSHOT_RATE_300 },
    /* AFC_MOTOR_DSHOT600     */ { MOTOR_DSHOT, false, 0U,              0U,    0U,    MOTOR_DSHOT_RATE_600 },
    /* AFC_MOTOR_DSHOT1200    */ { MOTOR_DSHOT, false, 0U,              0U,    0U,    MOTOR_DSHOT_RATE_1200 },
    /* AFC_SERVO_PWM_CUSTOM   */ { MOTOR_PWM,   true,  PWM_FREQ_50HZ,   1000U, 2000U, 0U                  },
    /* AFC_SERVO_PWM_50HZ     */ { MOTOR_PWM,   true,  PWM_FREQ_50HZ,   1000U, 2000U, 0U                  },
    /* AFC_SERVO_PWM_333HZ    */ { MOTOR_PWM,   true,  PWM_FREQ_333HZ,  1000U, 2000U, 0U                  },
    /* AFC_SERVO_PWM_400HZ    */ { MOTOR_PWM,   true,  PWM_FREQ_400HZ,  1000U, 2000U, 0U                  },
};

/* 判断类型是否为舵机（位置 [-1,+1]）：舵机类型排在枚举尾部 */
static bool motorIsServoType(EMotorTypType_t typ)
{
    return typ >= AFC_SERVO_PWM_CUSTOM && typ < AFC_MOTOR_TYP_COUNT;
}

/* 逻辑执行器编号 → 物理通道 解析（越界返回 0xFF，由调用方报告故障） */
static uint8_t motorResolvePhysCh(uint8_t actuator)
{
    if (actuator >= MOTOR_CH_MAX) {
        return 0xFFU;
    }
    return s_actuatorPhysCh[actuator];
}

/* 校验逻辑执行器编号并解析物理通道（编号→物理通道映射 → 板级 g_motorBoardTimChMap → 定时器/通道），
 * 再按类型参数分发到低层初始化。实例号 = 逻辑执行器编号，物理绑定 = 映射后的定时器/通道。 */
static bool initMotorByParams(uint8_t actuator, const MotorTypeParams_t *p)
{
    uint8_t physCh = motorResolvePhysCh(actuator);
    if (physCh >= AFC7_MOTOR_TIM_CH_COUNT) {
        motorReportFault(actuator, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "执行器编号越界/未映射物理通道");
        return false;
    }
    const MotorTimCh_t *bc = &g_motorBoardTimChMap[physCh];
    return initMotorCommon(actuator, p->proto, p->bIsServo, bc->htim, bc->timCh,
                           p->u16MinUs, p->u16MaxUs, p->u16FreqHz, p->u16DShotRate);
}

bool initMotorDefault(uint8_t actuator)
{
    /* 缺省：50Hz 通用 PWM 1000~2000us（最安全的标准电调/舵机时序） */
    return initMotorType(actuator, AFC_MOTOR_PWM_50HZ);
}

bool initMotorType(uint8_t actuator, EMotorTypType_t typ)
{
    if (typ >= AFC_MOTOR_TYP_COUNT) {
        motorReportFault(actuator, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "非法电机类型");
        return false;
    }
    return initMotorByParams(actuator, &s_motorTypeParams[typ]);
}

bool initMotorDshotKbps(uint8_t actuator, EMotorTypType_t typ, uint16_t dshotKbps)
{
    /* typ 仅语义占位（约定传 DShot 族类型），速率由 dshotKbps 显式指定；
     * initMotorCommon 内部校验速率 ∈ {150,300,600,1200}。 */
    (void)typ;
    uint8_t physCh = motorResolvePhysCh(actuator);
    if (physCh >= AFC7_MOTOR_TIM_CH_COUNT) {
        motorReportFault(actuator, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "执行器编号越界/未映射物理通道");
        return false;
    }
    const MotorTimCh_t *bc = &g_motorBoardTimChMap[physCh];
    return initMotorCommon(actuator, MOTOR_DSHOT, false, bc->htim, bc->timCh, 0U, 0U, 0U, dshotKbps);
}

bool initMotorPwmCustom(uint8_t actuator, EMotorTypType_t typ, uint16_t freq, uint16_t minUs, uint16_t maxUs)
{
    /* typ 决定输出类别（AFC_MOTOR_PWM_CUSTOM 油门 / AFC_SERVO_PWM_CUSTOM 舵机）；
     * freq/minUs/maxUs 显式指定，initMotorCommon 内部校验合法性。 */
    uint8_t physCh = motorResolvePhysCh(actuator);
    if (physCh >= AFC7_MOTOR_TIM_CH_COUNT) {
        motorReportFault(actuator, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "执行器编号越界/未映射物理通道");
        return false;
    }
    const MotorTimCh_t *bc = &g_motorBoardTimChMap[physCh];
    return initMotorCommon(actuator, MOTOR_PWM, motorIsServoType(typ), bc->htim, bc->timCh, minUs, maxUs, freq, 0U);
}

void setMotorVal(uint8_t actuator, float val)
{
    if (actuator >= MOTOR_CH_MAX) {
        return;
    }
    MotorInstance_t *inst = &s_instances[actuator];
    if (inst->ops == NULL || inst->ops->set == NULL || inst->htim == NULL) {
        return;
    }

    /* 钳位：油门 [0,1]，舵机 [-1,+1] */
    float lo = inst->bIsServo ? -1.0f : MOTOR_INPUT_MIN;
    if (val < lo) {
        val = lo;
    } else if (val > MOTOR_INPUT_MAX) {
        val = MOTOR_INPUT_MAX;
    }

    inst->curVal = val;
    inst->bRawThrottle = false;   /* 正常油门覆盖特殊指令 */
    inst->ops->set(inst->htim, inst->timCh, val);
#ifdef AFC7_OBS_SCEN_MOTOR
    g_motorSendCnt++;
#endif
}

float getMotorVal(uint8_t actuator)
{
    if (actuator >= MOTOR_CH_MAX) {
        return 0.0f;
    }
    return s_instances[actuator].curVal;
}

/* =========================================================================
 * 电调 PWM 标定：全通道强制输出原始脉宽 pwmUs（1000/2000），绕过 minUs/maxUs。
 * 仅对 PWM 通道有效；DShot 数字电调无需 PWM 标定，跳过（保持当前油门）。
 * PWM 定时器以 1MHz tick（1us/tick），CCR 值即脉宽 us。
 * ========================================================================= */
void motorEscCalibAll(uint16_t pwmUs)
{
    for (uint8_t i = 0; i < MOTOR_CH_MAX; i++) {
        MotorInstance_t *inst = &s_instances[i];
        if (inst->ops == NULL || inst->htim == NULL) {
            continue;
        }
        if (inst->proto == MOTOR_PWM) {
            __HAL_TIM_SET_COMPARE(inst->htim, inst->timCh, (uint32_t)pwmUs);
        }
        /* DShot 通道跳过 */
    }
}

/* 把某 DShot 通道当前油门编码进单缓冲：[16 数据位](MSB 先) + 帧尾 [GAP 位](纯低)。 */
static void dshotEncodeChannel(DShotCh_t *dc)
{
    uint16_t frame = 0U;   /* 空置通道缺省：停机（全低） */
    MotorInstance_t *inst = motorFindInstance(dc->htim, dc->timCh);
    if (inst != NULL && inst->proto == MOTOR_DSHOT) {
        uint16_t throttle = inst->bRawThrottle
            ? inst->u16RawThrottle
            : dshotNormToThrottle(inst->curVal);
        frame = dshotEncodeFrame(throttle, 0U);
    }
    /* 16 数据位，MSB 先 */
    for (uint32_t b = 0U; b < MOTOR_DSHOT_FRAME_BITS; b++) {
        uint32_t bit = (frame >> (MOTOR_DSHOT_FRAME_BITS - 1U - b)) & 1U;  /* MSB 先 */
        dc->buf[b] = (bit != 0U) ? dc->bit1 : dc->bit0;
    }
    /* 帧尾 GAP 位（纯低） */
    for (uint32_t b = MOTOR_DSHOT_FRAME_BITS; b < MOTOR_DSHOT_DMA_LEN; b++) {
        dc->buf[b] = 0U;
    }
}

/* ======================= DShot 特殊指令 ======================= */

/* 发送 DShot 特殊指令（1~47：beep/旋转方向/解锁等），绕过 [0,1]→[48,2047] 油门映射。
 * 仅对 DShot 通道有效；下一次 setMotorVal 会覆盖回正常油门。 */
void motorDshotSendCmd(uint8_t actuator, uint16_t cmd)
{
    if (actuator >= MOTOR_CH_MAX) {
        return;
    }
    MotorInstance_t *inst = &s_instances[actuator];
    if (inst->ops == NULL || inst->htim == NULL || inst->proto != MOTOR_DSHOT) {
        return;
    }
    inst->ops->sendCmd(inst->htim, inst->timCh, cmd);   /* dshotSendCmd：置 raw 油门 + 编码 + 发 1 帧 */
}

/* 【已删除 motorDshotUnlock】标准 DShot 无解锁指令，disarm 值(=0) 由 2kHz 输出回路每拍连续发送
 * （对齐 Betaflight mixer.c / dshot.c），电调在连续 0 帧流中完成自身 boot 并建立解绑基线。见 AFCTask.c。 */

/* ======================= SHM 机架电机配置加载 + 系统级初始化 ======================= */

/* SHM 机架配置加载标志 + 缓存（编号→物理通道→类型），供 InitializeModel / 独立测试程序取用 */
volatile bool g_bMotorFromShm = false;
volatile uint16_t g_u16MotorCalibMask = 0;   /* 电调/舵机标校掩码（bit i=1 已标校/无需标校） */
static TSHMMotorCfg s_motorCfg;
static bool s_bMotorInited = false;          /* 电机是否已初始化过：运行时禁止二次 init（deinit+reinit 与 2kHz DShot DMA 竞态） */

/* 单条机架输出配置 → initMotor 分派：CUSTOM 类型带缺省兜底（未标校=0 → 默认值），固定类型直接查表。
 * actuator 为逻辑执行器编号，物理通道由 initMotor 内部经 s_actuatorPhysCh[actuator] 解析。 */
static bool initMotorFromCfgEntry(uint8_t actuator, const TMotorOutCfg *m)
{
    switch (m->u8Proto) {
        case AFC_MOTOR_PWM_CUSTOM: {
            uint16_t freq  = (m->u16FreqHz != 0U) ? m->u16FreqHz : PWM_FREQ_50HZ;
            uint16_t minUs = (m->u16MinUs != 0U) ? m->u16MinUs : 1000U;
            uint16_t maxUs = (m->u16MaxUs != 0U) ? m->u16MaxUs : 2000U;
            return initMotor(actuator, AFC_MOTOR_PWM_CUSTOM, freq, minUs, maxUs);
        }
        case AFC_MOTOR_DSHOT_CUSTOM: {
            uint16_t rate = (m->u16FreqHz != 0U) ? m->u16FreqHz : MOTOR_DSHOT_RATE_300;
            return initMotor(actuator, AFC_MOTOR_DSHOT_CUSTOM, rate);
        }
        case AFC_SERVO_PWM_CUSTOM: {
            uint16_t freq  = (m->u16FreqHz != 0U) ? m->u16FreqHz : PWM_FREQ_50HZ;
            uint16_t minUs = (m->u16MinUs != 0U) ? m->u16MinUs : 1000U;
            uint16_t maxUs = (m->u16MaxUs != 0U) ? m->u16MaxUs : 2000U;
            return initMotor(actuator, AFC_SERVO_PWM_CUSTOM, freq, minUs, maxUs);
        }
        case AFC_MOTOR_PWM_50HZ:
        case AFC_MOTOR_PWM_333HZ:
        case AFC_MOTOR_PWM_400HZ:
        case AFC_MOTOR_ONESHOT125:
        case AFC_MOTOR_DSHOT150:
        case AFC_MOTOR_DSHOT300:
        case AFC_MOTOR_DSHOT600:
        case AFC_MOTOR_DSHOT1200:
        case AFC_SERVO_PWM_50HZ:
        case AFC_SERVO_PWM_333HZ:
        case AFC_SERVO_PWM_400HZ:
            return initMotor(actuator, (EMotorTypType_t)m->u8Proto);
        default:
            motorReportFault(actuator, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "非法电机输出类型");
            return false;
    }
}

/* 判定某条配置是否已标校：固定类型参数内建无需标校（恒 true）；CUSTOM 需关键参数非 0 */
static bool motorIsCalibrated(const TMotorOutCfg *m)
{
    switch (m->u8Proto) {
        case AFC_MOTOR_PWM_CUSTOM:
            return (m->u16MinUs != 0U) && (m->u16MaxUs != 0U);
        case AFC_MOTOR_DSHOT_CUSTOM:
            return (m->u16FreqHz != 0U);
        default:
            return true;
    }
}

void readMotorFromShm(void)
{
    TEnvelopeHeader     hdr;
    TSHMSysStatePayload payload;

    /* 【设计准则】先加载板级默认混控配置（逻辑正确、可直接飞），A35 推送 SHM 后覆盖。
     * 默认「逻辑编号→物理通道」映射 = 恒等（AFC7_MOTOR_DEFAULT_PHYS_CH_TABLE）；
     * actuator 12..15 未用兜底恒等。 */
    Afc7MotorCfgBoardDefaults(&s_motorCfg);
    for (uint8_t i = 0U; i < MOTOR_CH_MAX; i++) {
        s_actuatorPhysCh[i] = (i < AFC7_MOTOR_NUM_MAX) ? s_defaultPhysCh[i] : i;
    }

    g_bMotorFromShm = false;
    g_u16MotorCalibMask = 0;

    /* A35 已启动并推送有效机架配置（u8MotorCount 非 0 且不超上限）则覆盖板级默认 */
    if (SHMReadData(&hdr, &payload,
                    (volatile void *)&gp_AFC7ShmMap->sysStatePart.payload,
                    sizeof(payload))) {
        if (payload.motorCfg.u8MotorCount != 0U &&
            payload.motorCfg.u8MotorCount <= AFC7_MOTOR_NUM_MAX) {
            s_motorCfg = payload.motorCfg;
            g_bMotorFromShm = true;
        }
    }

    /* 纯读：建「逻辑编号→物理通道」映射 + 算标校掩码（默认与 SHM 配置都执行），不初始化电机。
     * 初始化统一由 InitializeModel → bInitMotorAllFromCfg 完成。 */
    uint8_t cnt = s_motorCfg.u8MotorCount;
    if (cnt > AFC7_MOTOR_NUM_MAX) {
        cnt = AFC7_MOTOR_NUM_MAX;
    }
    for (uint8_t i = 0U; i < cnt; i++) {
        uint8_t physCh = s_motorCfg.motor[i].u8PhysCh;
        if (physCh >= AFC7_MOTOR_TIM_CH_COUNT) {
            motorReportFault(i, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "物理通道索引越界");
            continue;   /* 非法配置：不更新映射，标校位保持 0 */
        }
        s_actuatorPhysCh[i] = physCh;   /* 逻辑执行器编号 i → 物理通道 physCh */
        if (motorIsCalibrated(&s_motorCfg.motor[i])) {
            g_u16MotorCalibMask |= (1U << i);
        }
    }
}

bool bInitMotorAllFromCfg(void)
{
    /* 电机只初始化一次：启动期（板级默认或 A35 配置）初始化后，运行时不再二次 init。
     * 运行时 deinit+reinit 会与 2kHz 环 dshotSet 的 DMA 发帧竞态，导致 DShot 通道被搞坏
     * （现象：debug 慢能转、release 快不转）。QGC 改配置本就须重启 M33 生效。 */
    if (s_bMotorInited) {
        return true;
    }
    s_bMotorInited = true;

    /* 无 SHM 时 readMotorFromShm 已填板级默认混控，这里照常初始化，绝不因无 SHM 跳过。 */
    bool bAllOk = true;
    uint8_t cnt = s_motorCfg.u8MotorCount;
    if (cnt > AFC7_MOTOR_NUM_MAX) {
        cnt = AFC7_MOTOR_NUM_MAX;
    }
    /* 按机架配置（编号→物理通道 + 功能配置 u8Motor + 协议 + 参数缺省兜底）逐通道初始化。
     * u8Motor==0(未使用) 的通道跳过初始化（不绑定定时器/不上电输出）。
     * 物理通道越界已在 readMotorFromShm 拦截；此处仍防御性重检一次，避免读到非法映射。
     * 初始化可覆盖：initMotor 内部先 deinit 再重绑，即使此前已初始化也以本次调用为准。 */
    for (uint8_t i = 0U; i < cnt; i++) {
        if (s_motorCfg.motor[i].u8Motor == AFC7_CH_UNUSED) {
            continue;   /* 未使用：不初始化 */
        }
        if (s_motorCfg.motor[i].u8PhysCh >= AFC7_MOTOR_TIM_CH_COUNT) {
            motorReportFault(i, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "物理通道索引越界");
            bAllOk = false;
            continue;
        }
        if (!initMotorFromCfgEntry(i, &s_motorCfg.motor[i])) {
            bAllOk = false;
        }
    }
    return bAllOk;
}

/* =========================================================================
 * 冷上电时序兜底：M33 由 systemd 自动拉起，早于 A35 手动启动写分区1 配置。
 * 启动期 readMotorFromShm() 读不到 → g_bMotorFromShm=false → InitializeModel 的
 * bInitMotorAllFromCfg() 跳过，电机一个都没初始化。
 * 此函数由 10Hz 慢任务周期调用：首次读到有效机架配置(u8MotorCount>0)后补做一次
 * 按配置初始化；已加载则幂等空操作。
 * 【可靠性铁律】运行期【不】动态重初始化——QGC 改动电机/舵机配置后，须重启 M33 才生效，
 *   由 A35 经 STATUSTEXT 提示用户重启；本函数只兜底「M33 先起、A35 后写」的冷上电竞争。
 * ========================================================================= */
bool motorReloadFromShmIfNeeded(void)
{
    /* 电机一旦初始化过（板级默认或 A35 配置），本拍起不再重读/重初始化：
     * 运行时 reinit 会与 2kHz DShot DMA 竞态；A35 配置差异留到下次重启生效。 */
    if (g_bMotorFromShm || s_bMotorInited) {
        return true;
    }

    readMotorFromShm();
    if (!g_bMotorFromShm || s_motorCfg.u8MotorCount == 0U) {
        g_bMotorFromShm = false;   /* 尚未就绪（未写/中间帧）：保持未加载，下拍重读 */
        return false;
    }

    return bInitMotorAllFromCfg();   /* 首次读到有效配置：补初始化全部通道 */
}

/* ======================= 电机测试请求（Betaflight motor_disarmed[] 模型） =======================
 * QGC DO_MOTOR_TEST → A35 → SHM 分区9 IPC → 10Hz 任务写本请求态 → 2kHz 提交点每拍读取，
 * 未解锁时把被测电机喂成 permil 油门（非被测通道喂 0=disarm），到期自动回 0 防飞车。
 * 写方（10Hz RTOS 任务）关中断临界区写；读方（2kHz ISR）直接读，与 AfcRateStabCmd 同构。 */
static volatile uint32_t s_u32MotorTestMask     = 0U;   /* 被测电机掩码（bit i = 电机 i） */
static volatile int16_t  s_i16MotorTestVal      = 0;    /* 有符号 permil：电机 [0,1000]→[0,1]，舵机 [-1000,+1000]→[-1,+1] */
static volatile uint64_t s_u64MotorTestDeadline = 0U;   /* 绝对截止微秒；0 = 无超时（靠下一指令停） */

void motorTestSetRequest(uint32_t u32MotorMask, int16_t i16ValPermil, uint32_t u32TimeoutMs)
{
    uint64_t deadline = 0U;
    if (u32TimeoutMs != 0U) {
        deadline = GetM33StampTimeUs() + (uint64_t)u32TimeoutMs * 1000ULL;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_u32MotorTestMask     = u32MotorMask;
    s_i16MotorTestVal      = i16ValPermil;
    s_u64MotorTestDeadline = deadline;
    __set_PRIMASK(primask);
}

float motorTestGetDisarmVal(uint8_t actuator)
{
    if (actuator >= MOTOR_CH_MAX) {
        return 0.0f;
    }

    /* 快照读：写方已关中断，ISR 读到的是新旧请求之一的一致快照，无撕裂 */
    uint32_t mask     = s_u32MotorTestMask;
    int16_t  val      = s_i16MotorTestVal;
    uint64_t deadline = s_u64MotorTestDeadline;

    if ((mask & (1UL << actuator)) == 0U) {
        return 0.0f;   /* 非被测通道：disarm */
    }
    if (deadline != 0U && GetM33StampTimeUs() >= deadline) {
        return 0.0f;   /* 超时防飞车：自动回 0 */
    }
    return (float)val / 1000.0f;   /* 电机 [0,1]，舵机 [-1,+1]（setMotorVal 按 bIsServo 再钳位） */
}

const TSHMMotorCfg *motorGetShmCfg(void)
{
    return g_bMotorFromShm ? &s_motorCfg : NULL;
}

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/
