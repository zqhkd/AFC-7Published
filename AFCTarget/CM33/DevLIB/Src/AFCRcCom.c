/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCRcCom.c
 * 描    述 ：AFC-7 遥控接收机通用驱动 — 兼容 SBUS / CRSF / FPort 三种协议
 *            统一走 Common 契约 TRcData(us)，经 AFCSensorRingBuff_SetRcData
 *            回写全局快照 s_stRcSbusGlobal，由 SBusRC_ReadAndPush 周期上行
 *            SHM 分区6 rcPart.rcData。
 * 版    本 ：V7.02.261123
 *
 * 【协议状态】
 *   - SBUS : 已按 Betaflight 标准 25 字节帧 + flags 提取实现，【当前唯一实测验证】；
 *   - CRSF : 按 CRSF Rev10 规范 + Betaflight crsf.c 完整编码（0x16 RC 帧 + CRC8 0xD5），
 *            【尚未接入实物 Crossfire/ELRS 接收机调试验证】；
 *   - FPort: 按 FrSky FPORT 规范 + Betaflight fport.c 完整编码（0x7E + 字节转义 + 累加和），
 *            【首版仅 RX-only 控制帧，尚未接入实物接收机验证，遥测回传后续再做】。
 *
 * 【与 AFC-6 SbusRC.c 的迁移修正点】
 *   1. HAL_UART_AbortReceive → 改为 HPDMA3 手动 DeInit+Init 复位（对齐 AFCGpsCom.c）；
 *   2. 移除 0x24000000 SRAM section 硬绑定，改普通 static 缓冲；
 *   3. 废弃 g_bSBusInputed 门锁（稳态只解一帧的缺陷），改为每帧独立解析连续更新；
 *   4. SBUS 帧长 24→25 字节（补 flags 字节，提取 fail-safe/信号丢失位）；
 *   5. 输出量纲由 11-bit 原始值(0x160~0x69F) → 微秒 PWM(988~2012us)；
 *   6. 通道反向/行程不再硬编码到特定遥控器，统一输出标准 PWM us。
 *****************************************************************************/
#include "AFCRcCom.h"
#include "AFC7FaultCheck.h"        /* AFC7_FaultCheckRc —— RC 通道越界硬故障检测 */
#include "AFCSensSampRingBuff.h"   /* AFCSensorRingBuff_SetRcData */
#include "AFC7BoardConfig.h"       /* g_u8RcProtocol (SHM 分区1 下发缓存) + AFC7_RCIN_HW_INVERTER (板级反相器) */
#include "AFCSHMComm.h"            /* AFC_DcacheInvalidateRange（DMA 缓冲读前失效） */
#include "usart.h"                  /* SBusCom (huart3) */
#include <string.h>
#include "AFCTestCorrObs.h"      /* 排故场景观测开关 AFC7_OBS_SCEN_RC_UART */

/* =========================================================================
 * 协议常量
 * ========================================================================= */
#define RCCOM_MAX_RX_SIZE     64U   /* DMA 接收缓冲：CRSF 最长 64B，SBUS 25B，FPORT ~29B */

/* ---- SBUS (Betaflight sbus.c) ---- */
#define SBUS_FRAME_SIZE       25U   /* 0x0F + 22B 通道数据 + flags + endByte(0x00) */
#define SBUS_FRAME_BEGIN      0x0F
#define SBUS_FLAG_SIGNAL_LOSS (1U << 2)   /* 信号丢失 (RX_FRAME_DROPPED) */
#define SBUS_FLAG_FAILSAFE    (1U << 3)   /* 失控保护 (RX_FRAME_FAILSAFE) */

/* ---- CRSF (Betaflight crsf.c / crsf_protocol.h) ---- */
#define CRSF_SYNC              0xC8
#define CRSF_FRAMETYPE_RC      0x16   /* 标准 RC 通道帧 (16ch × 11bit) */
#define CRSF_FRAMETYPE_SUBSET_RC 0x17 /* subset RC 帧 (可变分辨率，当前不解析) */

/* ---- FPORT (Betaflight fport.c) ---- */
#define FPORT_MARKER           0x7E
#define FPORT_ESCAPE           0x7D
#define FPORT_ESCAPE_MASK      0x20
#define FPORT_FRAME_TYPE_CONTROL 0x00
#define FPORT_MAX_FRAME        32U   /* 反转义后最大帧长 */
#define FPORT_CONTROL_PAYLOAD  24U   /* SbusChannels_t(23) + rssi(1) */
#define FPORT_CONTROL_LEN      25U   /* len 字节 = type(1) + payload(24)，不含 fcs（Betaflight 约定） */

/* =========================================================================
 * 全局与状态
 * ========================================================================= */
bool g_bUsedOfRc = false;                        /* RC 驱动可用标志 */

static uint8_t  s_abRcRxBuf[RCCOM_MAX_RX_SIZE];  /* DMA 接收缓冲 */
static uint8_t  s_eRcProtocol = RC_PROTO_SBUS;
static uint16_t s_u16LostFrames = 0;             /* 错帧/校验失败累计 → u16LostFrames */

/* 诊断观察变量（GDB/Live Watch 直读；仅 AFC7_OBS_SCEN_RC_UART 开启时存在，声明统一归集于 AFCTestCorrObs.h） */
#ifdef AFC7_OBS_SCEN_RC_UART
volatile uint32_t g_rcIsrCnt   = 0;   /* ISR 进入次数（正常 ~100/s，风暴则上万） */
volatile uint32_t g_rcIdleCnt  = 0;   /* IDLE 检测次数（正常 ≈ 帧率 ~100/s） */
volatile uint32_t g_rcErrPe    = 0;   /* 校验错误 PE 累计（风暴源判据） */
volatile uint32_t g_rcErrFe    = 0;   /* 帧错误 FE 累计（风暴源判据） */
volatile uint32_t g_rcErrOre   = 0;   /* 溢出 ORE 累计（风暴源判据） */
volatile uint32_t g_rcByteCnt  = 0;
volatile uint8_t  g_RcDbgRaw[64];
volatile uint16_t g_RcDbgRawLen = 0;
#endif
volatile uint16_t g_rcChUs[16];
volatile uint16_t g_rcFrameCnt = 0;        /* 本 boot 有效帧累计（生产依赖：控制权仲裁新鲜度 + 故障检测，勿入 OBS 门控） */
volatile bool     g_bRcFailsafe = false;   /* 统一失控/失联标志：RcCommit 按帧内 flags 置/清，FaultCheck 按帧超时置 */

/* =========================================================================
 * 载荷位域结构（严格对齐 Betaflight，packed 保证 wire-format 一致）
 * ========================================================================= */
/* SBUS/FPORT 通道：16ch × 11bit + flags，共 23 字节 */
typedef struct __attribute__((packed)) {
    unsigned int chan0  : 11;
    unsigned int chan1  : 11;
    unsigned int chan2  : 11;
    unsigned int chan3  : 11;
    unsigned int chan4  : 11;
    unsigned int chan5  : 11;
    unsigned int chan6  : 11;
    unsigned int chan7  : 11;
    unsigned int chan8  : 11;
    unsigned int chan9  : 11;
    unsigned int chan10 : 11;
    unsigned int chan11 : 11;
    unsigned int chan12 : 11;
    unsigned int chan13 : 11;
    unsigned int chan14 : 11;
    unsigned int chan15 : 11;
    uint8_t flags;
} SbusChannels_t;
AFC_STATIC_ASSERT(sizeof(SbusChannels_t) == 23, "SbusChannels_t must be 23B");

/* CRSF 0x16 通道：16ch × 11bit，共 22 字节（无 flags 字节） */
typedef struct __attribute__((packed)) {
    unsigned int chan0  : 11;
    unsigned int chan1  : 11;
    unsigned int chan2  : 11;
    unsigned int chan3  : 11;
    unsigned int chan4  : 11;
    unsigned int chan5  : 11;
    unsigned int chan6  : 11;
    unsigned int chan7  : 11;
    unsigned int chan8  : 11;
    unsigned int chan9  : 11;
    unsigned int chan10 : 11;
    unsigned int chan11 : 11;
    unsigned int chan12 : 11;
    unsigned int chan13 : 11;
    unsigned int chan14 : 11;
    unsigned int chan15 : 11;
} CrsfRcChannelsPacked_t;
AFC_STATIC_ASSERT(sizeof(CrsfRcChannelsPacked_t) == 22, "CrsfRcChannelsPacked_t must be 22B");

/* =========================================================================
 * 11bit → 微秒 PWM 换算（整数，无浮点，符合 ISR 解析限定）
 * ========================================================================= */
/* SBUS/FPORT: (5*v)/8 + 880   → 173→988, 992→1500, 1812→2012 (Betaflight sbus_channels.c) */
static inline uint16_t RcSbusChToUs(uint16_t v)
{
    return (uint16_t)((5U * v) / 8U + 880U);
}

/* CRSF 0x16: 0.62477120195241*v + 881，其中 0.6247712... = 1024/1639 (Betaflight crsf.c) */
static inline uint16_t RcCrsfChToUs(uint16_t v)
{
    return (uint16_t)((1024U * v) / 1639U + 881U);
}

/* =========================================================================
 * CRC8 (poly 0xD5, init 0) — 即 Betaflight crc8_dvb_s2，用于 CRSF 校验
 * ========================================================================= */
static uint8_t Crc8DvbS2(const uint8_t* p, uint32_t n)
{
    uint8_t crc = 0;
    for (uint32_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0xD5U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* =========================================================================
 * FPORT 累加和校验（Betaflight frsky_crc.c）：对 [len..fcs] 折叠累加应 == 0xFF
 * ========================================================================= */
static bool FportChecksumOk(const uint8_t* d, uint32_t n)
{
    uint16_t sum = 0;
    for (uint32_t i = 0; i < n; i++) {
        sum += d[i];
    }
    while (sum > 0xFFU) {
        sum = (sum & 0xFFU) + (sum >> 8);
    }
    return sum == 0xFFU;
}

/* =========================================================================
 * 提交一帧：填充 TRcData 全局快照 (时标由 SBusRC_ReadAndPush 统一盖)
 * ========================================================================= */
static void RcCommit(const uint16_t us[16], uint8_t rssi, uint8_t failsafe)
{
    TRcData rc;
    for (uint8_t i = 0; i < 16; i++) {
        rc.iChannel[i] = us[i];
    }
    rc.u8Rssi           = rssi;
    rc.u8FailsafeStatus = failsafe;
    rc.u16LostFrames    = s_u16LostFrames;
    rc.u64TimeSampleUs  = 0;   /* 时标由 SBusRC_ReadAndPush 盖，ISR 不写 */

    AFCSensorRingBuff_SetRcData(&rc);

    for (uint8_t i = 0; i < 16; i++) {
        g_rcChUs[i] = us[i];   /* 诊断观察 */
        AFC7_FaultCheckRc(i, us[i]);   /* 硬故障检测：通道越界（边沿触发上报分区13） */
    }
    g_bRcFailsafe = (failsafe != 0U);   /* M33 本机消费（解锁仲裁） */
    g_rcFrameCnt++;                     /* 有效帧累计（生产依赖，勿入 OBS 门控） */
}

/* =========================================================================
 * RC 通道校准（原始 us → canonical us，标校逻辑封装在本模块）
 *   - RcCalibrateUs：单通道 原始 us → canonical us（反向 → 死区 → 行程映射，min→1000/max→2000）
 *   - RcGetCalibratedUs：16 通道批量输出（CH1~8 标校，CH9~16 直通）
 *   - RcSetCalib：装载标校参数（NULL=恒等缺省 min1000/trim1500/max2000/dz0/rev0）
 * ========================================================================= */
static TRcCalib s_rcCalib;

static void RcCalibSetDefaults(TRcCalib *pCalib)
{
    for (uint8_t i = 0; i < 8; i++) {
        pCalib->ch[i].u16MinUs   = AFC7_RC_MIN_US;   /* 1000 */
        pCalib->ch[i].u16TrimUs  = AFC7_RC_MID_US;   /* 1500 */
        pCalib->ch[i].u16MaxUs   = AFC7_RC_MAX_US;   /* 2000 */
        pCalib->ch[i].u16DzUs    = 0U;
        pCalib->ch[i].u8Reversed = 0U;
        pCalib->ch[i].u8Reserved[0] = pCalib->ch[i].u8Reserved[1] = pCalib->ch[i].u8Reserved[2] = 0U;
    }
}

uint16_t RcCalibrateUs(const TRcChCalib *c, uint16_t rawUs)
{
    uint16_t us = rawUs;
    /* 1. 反向 */
    if (c->u8Reversed) {
        us = (uint16_t)((int32_t)c->u16MinUs + (int32_t)c->u16MaxUs - (int32_t)rawUs);
    }
    /* 2. 死区（中位附近） */
    int32_t v = (int32_t)us - (int32_t)c->u16TrimUs;
    if (v > (int32_t)c->u16DzUs)          v -= (int32_t)c->u16DzUs;
    else if (v < -(int32_t)c->u16DzUs)    v += (int32_t)c->u16DzUs;
    else                                  v = 0;
    /* 3. 行程映射到 [-1,1] */
    float n;
    int32_t spanHi = (int32_t)c->u16MaxUs - (int32_t)c->u16TrimUs;
    int32_t spanLo = (int32_t)c->u16TrimUs - (int32_t)c->u16MinUs;
    if (v >= 0) n = (spanHi > 0) ? (float)v / (float)spanHi : 0.0f;
    else        n = (spanLo > 0) ? (float)v / (float)spanLo : 0.0f;
    if (n > 1.0f) n = 1.0f;
    if (n < -1.0f) n = -1.0f;
    /* 4. 映射回 canonical us：1500 + n*500 */
    return (uint16_t)((int32_t)AFC7_RC_MID_US + (int32_t)(n * 500.0f));
}

void RcSetCalib(const TRcCalib *pCalib)
{
    /* 关中断保护：除启动期外，SysParamsReloadFromShmIfNeeded 也会在 A35 晚起时运行期装载，
     * 与 RcGetCalibratedUs（250Hz 调度任务读 s_rcCalib）存在竞争，须原子覆盖。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (pCalib != NULL) {
        s_rcCalib = *pCalib;
    } else {
        RcCalibSetDefaults(&s_rcCalib);
    }
    __set_PRIMASK(primask);
}

/* 板级默认 RC 标校：A35 未启动（SHM 分区1 rcCalib 无效）时的兜底配置。
 * 与 A35 afc7Config.json 的 rcCalib 保持一致（当前板 pitch 通道物理反向 rev=1）；
 * 逻辑方向正确，min/trim/max 精度可有偏差；换飞控板/遥控器时在此调整即可。 */
void RcLoadBoardDefaultCalib(void)
{
    TRcCalib calib;
    RcCalibSetDefaults(&calib);
    calib.ch[AFC7_RC_CH_PITCH].u8Reversed = 1U;   /* 当前板 pitch 打"向下"输出高位，物理反向 */
    RcSetCalib(&calib);
}

/* 油门通道标校（两点映射）：油门 0%~100% 非自回中，用 [min, max] 线性映射到 canonical [1000, 2000]，
 * 不参与 trim/死区的三点映射。否则 QGC 把 throttle trim 记成 min（下）时，油门打到下会被误当「中位」
 * （canonical 1500），导致外八字解锁的「油门<1200」判据永远不成立。 */
static uint16_t RcCalibrateThrottleUs(const TRcChCalib *c, uint16_t rawUs)
{
    uint16_t us = rawUs;
    if (c->u8Reversed) {
        us = (uint16_t)((int32_t)c->u16MinUs + (int32_t)c->u16MaxUs - (int32_t)rawUs);
    }
    int32_t span = (int32_t)c->u16MaxUs - (int32_t)c->u16MinUs;
    if (span <= 0) {
        return AFC7_RC_MIN_US;   /* 行程无效，退化回最小 */
    }
    int32_t v = (int32_t)us - (int32_t)c->u16MinUs;
    float n = (float)v / (float)span;   /* ∈ [0, 1]（raw ∈ [min, max]） */
    if (n < 0.0f) n = 0.0f;
    if (n > 1.0f) n = 1.0f;
    /* canonical us = 1000 + n*1000（min→1000、max→2000） */
    return (uint16_t)((int32_t)AFC7_RC_MIN_US + (int32_t)(n * 1000.0f));
}

void RcGetCalibratedUs(uint16_t out[16])
{
    for (uint8_t i = 0; i < 8; i++) {
        if (i == AFC7_RC_CH_THROTTLE) {
            out[i] = RcCalibrateThrottleUs(&s_rcCalib.ch[i], g_rcChUs[i]);   /* 油门两点映射 */
        } else {
            out[i] = RcCalibrateUs(&s_rcCalib.ch[i], g_rcChUs[i]);           /* 自回中三点映射 */
        }
    }
    for (uint8_t i = 8; i < 16; i++) { out[i] = g_rcChUs[i]; }
}

/* =========================================================================
 * 协议解析器
 * ========================================================================= */
/* SBUS：搜索 0x0F 帧头，25 字节标准帧，提取 16 通道 + flags */
/* noinline：-O2 下防止被内联进 RcParseReceived，保持独立符号/行号，否则 GDB 单步会
 * 出现「跳到 RcParseCrsf / 到不了 RcCommit」的行号错乱假象（实测符号表只剩 .part.0） */
__attribute__((noinline))
static void RcParseSbus(const uint8_t* data, uint32_t len)
{
    for (uint32_t i = 0; i + SBUS_FRAME_SIZE <= len; i++) {
        if (data[i] != SBUS_FRAME_BEGIN) {
            continue;
        }
        if (data[i + SBUS_FRAME_SIZE - 1] != 0x00) {   /* endByte 校验 */
            continue;
        }

        const SbusChannels_t* ch = (const SbusChannels_t*)&data[i + 1];
        uint16_t us[16];
        us[0]  = RcSbusChToUs(ch->chan0);
        us[1]  = RcSbusChToUs(ch->chan1);
        us[2]  = RcSbusChToUs(ch->chan2);
        us[3]  = RcSbusChToUs(ch->chan3);
        us[4]  = RcSbusChToUs(ch->chan4);
        us[5]  = RcSbusChToUs(ch->chan5);
        us[6]  = RcSbusChToUs(ch->chan6);
        us[7]  = RcSbusChToUs(ch->chan7);
        us[8]  = RcSbusChToUs(ch->chan8);
        us[9]  = RcSbusChToUs(ch->chan9);
        us[10] = RcSbusChToUs(ch->chan10);
        us[11] = RcSbusChToUs(ch->chan11);
        us[12] = RcSbusChToUs(ch->chan12);
        us[13] = RcSbusChToUs(ch->chan13);
        us[14] = RcSbusChToUs(ch->chan14);
        us[15] = RcSbusChToUs(ch->chan15);

        /* bit3=失控保护(failsafe active，发射机关机) → 置位即报失控。
         * 注意：bit2=信号丢失(frame dropped) 是「丢帧/重复上帧」的链路质量指示，重连期间可能滞留，
         * 会导致「未开机」恢复不回去，故不作为失控判据。 */
        uint8_t failsafe = (ch->flags & SBUS_FLAG_FAILSAFE) ? 1U : 0U;
        RcCommit(us, 0, failsafe);   /* SBUS 帧内无 RSSI，置 0 */
        return;
    }
    s_u16LostFrames++;   /* 未找到有效 SBUS 帧 */
}

/* CRSF：搜索 0xC8 帧头，[addr][len][type][payload][crc8]，仅解析 0x16 RC 帧 */
__attribute__((noinline))
static void RcParseCrsf(const uint8_t* data, uint32_t len)
{
    for (uint32_t i = 0; i + 3 <= len; ) {
        if (data[i] != CRSF_SYNC) {
            i++;
            continue;
        }
        uint8_t frameLen = data[i + 1];
        if (frameLen < 3 || (i + 2 + frameLen) > len) {
            break;   /* 帧头无效或帧未收全（IDLE 突发应为一整帧） */
        }

        uint8_t type = data[i + 2];
        uint8_t crc  = Crc8DvbS2(&data[i + 2], frameLen - 1);   /* type + payload */
        if (crc != data[i + 1 + frameLen]) {
            s_u16LostFrames++;
            break;
        }

        if (type == CRSF_FRAMETYPE_RC) {
            const CrsfRcChannelsPacked_t* ch = (const CrsfRcChannelsPacked_t*)&data[i + 3];
            uint16_t us[16];
            us[0]  = RcCrsfChToUs(ch->chan0);
            us[1]  = RcCrsfChToUs(ch->chan1);
            us[2]  = RcCrsfChToUs(ch->chan2);
            us[3]  = RcCrsfChToUs(ch->chan3);
            us[4]  = RcCrsfChToUs(ch->chan4);
            us[5]  = RcCrsfChToUs(ch->chan5);
            us[6]  = RcCrsfChToUs(ch->chan6);
            us[7]  = RcCrsfChToUs(ch->chan7);
            us[8]  = RcCrsfChToUs(ch->chan8);
            us[9]  = RcCrsfChToUs(ch->chan9);
            us[10] = RcCrsfChToUs(ch->chan10);
            us[11] = RcCrsfChToUs(ch->chan11);
            us[12] = RcCrsfChToUs(ch->chan12);
            us[13] = RcCrsfChToUs(ch->chan13);
            us[14] = RcCrsfChToUs(ch->chan14);
            us[15] = RcCrsfChToUs(ch->chan15);

            /* CRSF 0x16 帧不含 flags 字节：无 RSSI、无失控位。RSSI 需解析 0x14 链路统计帧
             * （当前未实现，置 0）；失控由系统级帧超时判定——AFC7_FaultCheckFreshness 按 2s
             * 无帧置 g_bRcFailsafe，SBusRC_ReadAndPush 据此上行 u8FailsafeStatus。 */
            RcCommit(us, 0, 0);
            return;
        }
        /* 0x17 subset RC / 0x14 链路统计 / 其他帧：当前不解析，待相关接收机接入再补 */
        return;
    }
}

/* FPORT：搜索 0x7E 帧头 → 反转义 → 累加和校验 → 仅解析 type=0x00 控制帧 */
__attribute__((noinline))
static void RcParseFport(const uint8_t* data, uint32_t len)
{
    /* 1. 定位帧头 0x7E */
    uint32_t i = 0;
    while (i < len && data[i] != FPORT_MARKER) {
        i++;
    }
    if (i >= len) {
        s_u16LostFrames++;
        return;
    }

    /* 2. 反转义 (0x7D 后字节异或 0x20) */
    uint8_t f[FPORT_MAX_FRAME];
    uint32_t n = 0;
    bool escaped = false;
    for (uint32_t j = i + 1; j < len && n < FPORT_MAX_FRAME; j++) {
        uint8_t b = data[j];
        if (escaped) {
            b ^= FPORT_ESCAPE_MASK;
            escaped = false;
        } else if (b == FPORT_ESCAPE) {
            escaped = true;
            continue;
        } else if (b == FPORT_MARKER) {
            break;   /* 意外提前遇到下一帧头 */
        }
        f[n++] = b;
    }
    if (n < 3) {   /* 至少 len + type + fcs */
        s_u16LostFrames++;
        return;
    }

    /* 3. 累加和校验：对 [len..fcs] 折叠累加应 == 0xFF */
    uint8_t frameLen = f[0];
    uint32_t total = (uint32_t)frameLen + 2;   /* len字节 + (type+payload+fcs) */
    if (total > n || !FportChecksumOk(f, total)) {
        s_u16LostFrames++;
        return;
    }

    /* 4. 仅解析控制帧 (type=0x00) */
    uint8_t type = f[1];
    if (type == FPORT_FRAME_TYPE_CONTROL) {
        if (frameLen != FPORT_CONTROL_LEN) {
            s_u16LostFrames++;
            return;
        }
        const SbusChannels_t* ch = (const SbusChannels_t*)&f[2];
        uint16_t us[16];
        us[0]  = RcSbusChToUs(ch->chan0);
        us[1]  = RcSbusChToUs(ch->chan1);
        us[2]  = RcSbusChToUs(ch->chan2);
        us[3]  = RcSbusChToUs(ch->chan3);
        us[4]  = RcSbusChToUs(ch->chan4);
        us[5]  = RcSbusChToUs(ch->chan5);
        us[6]  = RcSbusChToUs(ch->chan6);
        us[7]  = RcSbusChToUs(ch->chan7);
        us[8]  = RcSbusChToUs(ch->chan8);
        us[9]  = RcSbusChToUs(ch->chan9);
        us[10] = RcSbusChToUs(ch->chan10);
        us[11] = RcSbusChToUs(ch->chan11);
        us[12] = RcSbusChToUs(ch->chan12);
        us[13] = RcSbusChToUs(ch->chan13);
        us[14] = RcSbusChToUs(ch->chan14);
        us[15] = RcSbusChToUs(ch->chan15);

        uint8_t failsafe = (ch->flags & SBUS_FLAG_FAILSAFE) ? 1U : 0U;   /* 同 SBUS：仅 bit3 判失控 */
        uint8_t rssi     = f[2 + 23];   /* payload = SbusChannels_t(23) + rssi(1) */
        RcCommit(us, rssi, failsafe);
        return;
    }
    /* 遥测请求/响应帧 (type=0x01/0x81) 首版 RX-only 不解析 */
}

/* =========================================================================
 * MP2 HPDMA3 手动停止 UART RX DMA（替代 HAL_UART_AbortReceive）
 * 注：HAL_UART_AbortReceive → HAL_DMA_Abort 在 HPDMA3 上死等 SUSPF 死锁，
 *     改用 DeInit+Init 完整重建通道（对齐 AFCGpsCom.c GpsUartAbortRxManual）。
 * ========================================================================= */
static void RcUartAbortRxManual(void)
{
    /* 1. 关闭接收相关中断 */
    CLEAR_BIT(SBusCom.Instance->CR1, (USART_CR1_PEIE | USART_CR1_RXNEIE_RXFNEIE));
    CLEAR_BIT(SBusCom.Instance->CR3, (USART_CR3_EIE | USART_CR3_RXFTIE));

    /* 2. 关闭 UART RX DMA 请求 */
    if (READ_BIT(SBusCom.Instance->CR3, USART_CR3_DMAR) != 0U) {
        CLEAR_BIT(SBusCom.Instance->CR3, USART_CR3_DMAR);
    }

    /* 3. DeInit+Init 完整复位 DMA 通道（重建 linked-list 与缓冲区地址） */
    if (SBusCom.hdmarx != NULL) {
        SBusCom.hdmarx->XferAbortCallback = NULL;
        HAL_DMA_DeInit(SBusCom.hdmarx);
        HAL_DMA_Init(SBusCom.hdmarx);
    }

    /* 4. 复位接收计数 + 清错误标志 + 刷 RX FIFO + 复位 UART 状态 */
    SBusCom.RxXferCount = 0U;
    __HAL_UART_CLEAR_FLAG(&SBusCom, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(&SBusCom, UART_RXDATA_FLUSH_REQUEST);
    SBusCom.RxState = HAL_UART_STATE_READY;
    SBusCom.ReceptionType = HAL_UART_RECEPTION_STANDARD;
}

/* 解析已收到的 len 字节 + 重启 DMA 接收 */
static void RcParseReceived(uint32_t len)
{
    if (len == 0U) {
        return;
    }

    /* DMA 写 → CPU 读：读前 Invalidate，强制从 DDR 取 HPDMA3 写入的最新字节（DCache 一致性） */
    AFC_DcacheInvalidateRange((uint32_t)s_abRcRxBuf, (uint32_t)s_abRcRxBuf + RCCOM_MAX_RX_SIZE);

#ifdef AFC7_OBS_SCEN_RC_UART
    g_rcByteCnt += len;

    /* 诊断：快照本次突发原始字节 */
    uint16_t dlen = (len < RCCOM_MAX_RX_SIZE) ? (uint16_t)len : (uint16_t)RCCOM_MAX_RX_SIZE;
    for (uint16_t i = 0; i < dlen; i++) {
        g_RcDbgRaw[i] = s_abRcRxBuf[i];
    }
    g_RcDbgRawLen = dlen;
#endif

    /* HPDMA3 手动复位（禁止 HAL_UART_AbortReceive） */
    RcUartAbortRxManual();

    switch (s_eRcProtocol) {
        case RC_PROTO_SBUS:  RcParseSbus(s_abRcRxBuf, len);  break;
        case RC_PROTO_CRSF:  RcParseCrsf(s_abRcRxBuf, len);  break;
        case RC_PROTO_FPORT: RcParseFport(s_abRcRxBuf, len); break;
        default: break;
    }

    /* 重启 DMA 接收 */
    HAL_UART_Receive_DMA(&SBusCom, s_abRcRxBuf, RCCOM_MAX_RX_SIZE);
}

/* =========================================================================
 * 遥控串口 DMA 空闲中断处理函数
 * 处理 IDLE 帧边界 → 手动复位 → 解析 → 重启
 * ========================================================================= */
void ProRcComRcvIRQ(void)
{
#ifdef AFC7_OBS_SCEN_RC_UART
    g_rcIsrCnt++;   /* 诊断：每次进入 USART3 中断计数 */

    /* 诊断：单次读 ISR 分项统计错误来源（读 ISR 不产生清除副作用，随后分支仍会正常清除） */
    {
        uint32_t isrDbg = READ_REG(SBusCom.Instance->ISR);
        if ((isrDbg & USART_ISR_PE)   != 0U) { g_rcErrPe++;  }
        if ((isrDbg & USART_ISR_FE)   != 0U) { g_rcErrFe++;  }
        if ((isrDbg & USART_ISR_ORE)  != 0U) { g_rcErrOre++; }
        if ((isrDbg & USART_ISR_IDLE) != 0U) { g_rcIdleCnt++; }
    }
#endif

    /* 1. 未初始化保护（热复位遗留中断）：关中断源防风暴，不碰 DMA */
    if ((SBusCom.hdmarx == NULL) || (!g_bUsedOfRc)) {
        __HAL_UART_DISABLE_IT(&SBusCom, UART_IT_IDLE);
        __HAL_UART_DISABLE_IT(&SBusCom, UART_IT_ERR);
        __HAL_UART_DISABLE_IT(&SBusCom, UART_IT_PE);
        __HAL_UART_CLEAR_IDLEFLAG(&SBusCom);
        __HAL_UART_CLEAR_OREFLAG(&SBusCom);
        return;
    }

    /* 2. DMA 缓冲满恢复：整缓冲收满按满缓冲解析后重启，不关 IDLEIE */
    if (SBusCom.RxState != HAL_UART_STATE_BUSY_RX) {
        __HAL_UART_CLEAR_IDLEFLAG(&SBusCom);
        __HAL_UART_CLEAR_OREFLAG(&SBusCom);
        RcParseReceived(RCCOM_MAX_RX_SIZE);
        return;
    }

    /* 3. 正常 IDLE 帧检测 + 解析 */
    uint32_t isrflags = READ_REG(SBusCom.Instance->ISR);
    uint32_t cr1its   = READ_REG(SBusCom.Instance->CR1);
    if (((isrflags & USART_ISR_IDLE) != RESET) &&
        ((cr1its & USART_CR1_IDLEIE) != RESET) &&
        ((isrflags & USART_ISR_ORE) != USART_ISR_ORE)) {

        __HAL_UART_CLEAR_IDLEFLAG(&SBusCom);
        uint32_t len = RCCOM_MAX_RX_SIZE - __HAL_DMA_GET_COUNTER(SBusCom.hdmarx);
        if (len) {
            RcParseReceived(len);
        }
    } else {
        /* 4. ORE 溢出恢复 */
        READ_REG(SBusCom.Instance->ISR);
        READ_REG(SBusCom.Instance->RDR);
        __HAL_UART_CLEAR_OREFLAG(&SBusCom);
        s_u16LostFrames++;
    }
}

/* =========================================================================
 * 按协议显式配置 UART —— 三协议波特率/帧格式各不相同，全部在此显式设置，
 * 不依赖 MX_USART3_UART_Init 的 SBUS 缺省（MX 改动后 SBUS 也不会隐式失效）。
 *   SBUS : 100000 / 8E2（9B = 8数据 + 偶校验位）/ 反相
 *   CRSF : 420000 / 8N1 / 非反相
 *   FPort: 115200 / 8N1 / 半双工（首版 RX-only）
 * ========================================================================= */
static bool RcUartReconfig(uint8_t proto)
{
    __HAL_UART_DISABLE_IT(&SBusCom, UART_IT_IDLE);
    HAL_UART_DeInit(&SBusCom);   /* 触发 MspDeInit：禁用 USART3 IRQ + 反初始化 DMA */

    switch (proto) {
        case RC_PROTO_CRSF:
            SBusCom.Init.BaudRate   = 420000U;
            SBusCom.Init.WordLength = UART_WORDLENGTH_8B;
            SBusCom.Init.StopBits   = UART_STOPBITS_1;
            SBusCom.Init.Parity     = UART_PARITY_NONE;
            break;
        case RC_PROTO_FPORT:
            SBusCom.Init.BaudRate   = 115200U;
            SBusCom.Init.WordLength = UART_WORDLENGTH_8B;
            SBusCom.Init.StopBits   = UART_STOPBITS_1;
            SBusCom.Init.Parity     = UART_PARITY_NONE;
            break;
        case RC_PROTO_SBUS:
        default:   /* SBUS（含 AUTO/非法回落）：100000 / 8E2 */
            SBusCom.Init.BaudRate   = 100000U;
            SBusCom.Init.WordLength = UART_WORDLENGTH_9B;   /* 8数据位 + 偶校验位（9B 的"第9位"即校验位） */
            SBusCom.Init.StopBits   = UART_STOPBITS_2;
            SBusCom.Init.Parity     = UART_PARITY_EVEN;
            break;
    }

    SBusCom.Init.Mode            = UART_MODE_RX;   /* 首版 RX-only；FPort 遥测后续需 MODE_RXTX + BIDIR */
    SBusCom.Init.HwFlowCtl       = UART_HWCONTROL_NONE;
    SBusCom.Init.OverSampling    = UART_OVERSAMPLING_16;
    SBusCom.Init.OneBitSampling  = UART_ONE_BIT_SAMPLE_DISABLE;
    SBusCom.Init.ClockPrescaler  = UART_PRESCALER_DIV1;
    SBusCom.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&SBusCom) != HAL_OK) {
        return false;
    }
    HAL_UARTEx_DisableFifoMode(&SBusCom);   /* 与 MX_USART3_UART_Init 保持一致 */
    return true;
}

/* =========================================================================
 * 初始化遥控接收机
 * ========================================================================= */
void initRc(void)
{
    g_bUsedOfRc = false;
    RcLoadBoardDefaultCalib();        /* 加载板级默认标校（A35 未启动时兜底），分区1 有效校准则在 ReloadSysParamsFromShm 覆盖 */

    /* 协议选择：唯一真源 A35 侧 afc7Config.json，经 SHM 分区1 T_SHM_SysParams 下发，
     * M33 启动期 ReloadSysParamsFromShm 缓存至 g_u8RcProtocol；AUTO(0)/越界回落 SBUS。 */
    s_eRcProtocol = ((g_u8RcProtocol >= RC_PROTO_SBUS) && (g_u8RcProtocol <= RC_PROTO_FPORT))
                    ? g_u8RcProtocol : RC_PROTO_SBUS;
    s_u16LostFrames = 0;

    /* 三协议波特率/帧格式各不相同，统一显式重配（含 SBUS，不依赖 MX 缺省）。 */
    if (!RcUartReconfig(s_eRcProtocol)) {
        return;   /* 重配失败：g_bUsedOfRc 保持 false */
    }

    /* 反相配置：唯一由「协议电平极性」与「板级是否装反相器电路」异或确定，非用户配置项。
     *   SBUS 反相(=1)，CRSF/FPORT 非反相(=0)；AFC7_RCIN_HW_INVERTER 为板级固定事实。
     *   needRXINV = (proto==SBUS) ^ AFC7_RCIN_HW_INVERTER。 */
    if (((s_eRcProtocol == RC_PROTO_SBUS) ? 1U : 0U) ^ (uint32_t)AFC7_RCIN_HW_INVERTER) {
        SET_BIT(SBusCom.Instance->CR2, USART_CR2_RXINV);
    } else {
        CLEAR_BIT(SBusCom.Instance->CR2, USART_CR2_RXINV);
    }

    /* 启动 DMA 前清接收器：清除使能窗口内积累的 ORE/RXNE 与残留字节 */
    __HAL_UART_CLEAR_FLAG(&SBusCom, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(&SBusCom, UART_RXDATA_FLUSH_REQUEST);
    memset(s_abRcRxBuf, 0, sizeof(s_abRcRxBuf));

    HAL_UART_Receive_DMA(&SBusCom, s_abRcRxBuf, RCCOM_MAX_RX_SIZE);
    __HAL_UART_ENABLE_IT(&SBusCom, UART_IT_IDLE);

    g_bUsedOfRc = true;
}

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/
