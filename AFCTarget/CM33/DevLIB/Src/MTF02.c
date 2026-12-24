/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MTF02.c
 * 描    述 ： AFC-7 光流/测距传感器 MTF02 驱动实现
 *            基于 UART4 (115200 8N1) + HPDMA3-CH6 DMA 接收 + 串口空闲中断(IDLE)。
 *            协议解析复用厂家参考程序 (DevLIB/SrcRef/MTF02.c) 的 micolink 状态机，
 *            迁移为 ISR 安全版本：逐字节状态机 + 整数小端解包 + 累加和校验。
 * 版    本 ： V7.01.261201
 *
 * 【与厂家参考程序的迁移修正点】
 *   1. 单字节轮询接收 → 升级为 DMA + IDLE 空闲中断 (对齐 AFCGpsCom.c / AFCRcCom.c)；
 *   2. HAL_UART_AbortReceive → 改为 HPDMA3 手动 DeInit+Init 复位 (规避 SUSPF 死锁)；
 *   3. 厂家 micolink_parse_char 的 memcpy 整包负载 → 改为显式小端字节解包 (免对齐告警)；
 *   4. 解析结果落全局快照 s_lastData，经 getMTF02Data / MTF02_GetLastData 供上层零拷贝读取。
 *****************************************************************************/
#include "MTF02.h"
#include "AFCGlobalDef.h"   /* MTF02Com (huart4) */
#include "usart.h"          /* UART_HandleTypeDef / HAL */
#include "AFCSHMComm.h"     /* gp_AFC7ShmMap / SHMWriteData（光流/测距上行分区3 sOptFlow） */
#include <string.h>
#include "AFCTestCorrObs.h"  /* 排故场景观测开关 AFC7_OBS_SCEN_MTF02 */

/* 定义于 AFCTask.c：DWT 周期计数器合成的微秒级硬时标 */
extern uint64_t GetM33StampTimeUs(void);

/* =========================================================================
 * 编译时配置
 * ========================================================================= */
#define MTF02_MAX_RX_SIZE   256U   /* DMA 接收缓冲：单帧 ≤71B(6+64+1)，256B 容纳多帧突发 */

/* =========================================================================
 * 全局变量 (诊断观察，GDB/Live Watch 直读)
 * ========================================================================= */
bool g_bUsedOfMTF02 = false;

#ifdef AFC7_OBS_SCEN_MTF02
volatile uint32_t g_mtf02IsrCnt    = 0;
volatile uint32_t g_mtf02ByteCnt   = 0;
volatile uint32_t g_mtf02FrameCnt  = 0;
volatile uint32_t g_mtf02ChkErrCnt = 0;
volatile uint8_t  g_mtf02DbgRaw[64];
volatile uint16_t g_mtf02DbgRawLen = 0;
#endif

/* =========================================================================
 * 内部状态
 * ========================================================================= */
static uint8_t  s_mtf02RxBuf[MTF02_MAX_RX_SIZE];  /* DMA 接收缓冲 */
static TMTF02Data s_lastData;                    /* 最近一帧快照 */
static uint64_t s_lastStampUs = 0;               /* 最近一帧飞控时标 */
static bool   s_hasValidSample = false;          /* 是否采到过有效帧 */

/* 逐字节状态机状态 (对齐厂家参考程序 micolink_parse_char) */
static uint8_t s_rxState      = 0;   /* 0=帧头 .. 7=校验 */
static uint8_t s_rxLen        = 0;   /* 当前帧负载长度 */
static uint8_t s_rxMsgId      = 0;   /* 当前帧消息 ID */
static uint8_t s_rxPayloadCnt = 0;   /* 已收负载字节数 */
static uint8_t s_rxPayload[MICOLINK_MAX_PAYLOAD_LEN];
static uint8_t s_rxChecksum   = 0;   /* 自帧头起的累加和 (低 8 位) */

/* =========================================================================
 * 逐字节帧解析状态机 (对齐厂家 micolink_parse_char)
 *   返回 true 表示刚收到一帧校验通过的完整帧 (s_rxMsgId / s_rxLen / s_rxPayload 已就绪)
 * ========================================================================= */
static bool MTF02_ParseByte(uint8_t data)
{
    switch (s_rxState) {
    case 0:   /* 帧头 */
        if (data == MICOLINK_MSG_HEAD) {
            s_rxChecksum = data;    /* 累加帧头 */
            s_rxState = 1;
        }
        break;

    case 1:   /* 设备 ID */
        s_rxChecksum += data;
        s_rxState = 2;
        break;

    case 2:   /* 系统 ID */
        s_rxChecksum += data;
        s_rxState = 3;
        break;

    case 3:   /* 消息 ID */
        s_rxMsgId = data;
        s_rxChecksum += data;
        s_rxState = 4;
        break;

    case 4:   /* 包序列 */
        s_rxChecksum += data;
        s_rxState = 5;
        break;

    case 5:   /* 负载长度 */
        if (data == 0U) {
            s_rxChecksum += data;
            s_rxState = 7;              /* 无负载，跳过数据段 */
        } else if (data > MICOLINK_MAX_PAYLOAD_LEN) {
            s_rxState = 0;              /* 非法长度，复位 */
        } else {
            s_rxLen = data;
            s_rxPayloadCnt = 0;
            s_rxChecksum += data;
            s_rxState = 6;
        }
        break;

    case 6:   /* 数据负载 */
        s_rxPayload[s_rxPayloadCnt++] = data;
        s_rxChecksum += data;
        if (s_rxPayloadCnt >= s_rxLen) {
            s_rxState = 7;
        }
        break;

    case 7:   /* 帧校验 */
        s_rxState = 0;
        if (s_rxChecksum == data) {
            return true;                /* 校验通过 → 一帧完整 */
        }
        break;

    default:
        s_rxState = 0;
        s_rxPayloadCnt = 0;
        break;
    }

    return false;
}

/* =========================================================================
 * 提交一帧：仅处理 RANGE_SENSOR (0x51)，小端解包后写入全局快照
 * ========================================================================= */
static void MTF02_Commit(void)
{
    if (s_rxMsgId != MICOLINK_MSG_ID_RANGE_SENSOR) {
        return;
    }
    if (s_rxLen < MICOLINK_PAYLOAD_RANGE_SENSOR_LEN) {
        return;
    }

    const uint8_t *p = s_rxPayload;

    /* 显式小端解包 (与厂家参考 memcpy 到 packed 结构体的语义一致，免对齐告警) */
    s_lastData.time_ms     = (uint32_t)p[0]        | ((uint32_t)p[1] << 8)  |
                             ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    s_lastData.distance_mm = (uint32_t)p[4]        | ((uint32_t)p[5] << 8)  |
                             ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
    s_lastData.strength    = p[8];
    s_lastData.precision   = p[9];
    s_lastData.tof_status  = p[10];
    /* p[11] reserved1 */
    s_lastData.flow_vel_x  = (int16_t)((uint16_t)p[12] | ((uint16_t)p[13] << 8));
    s_lastData.flow_vel_y  = (int16_t)((uint16_t)p[14] | ((uint16_t)p[15] << 8));
    s_lastData.flow_quality = p[16];
    s_lastData.flow_status  = p[17];
    /* p[18..19] reserved2 */

    s_lastStampUs     = GetM33StampTimeUs();
    s_hasValidSample  = true;
#ifdef AFC7_OBS_SCEN_MTF02
    g_mtf02FrameCnt++;
#endif
}

/* =========================================================================
 * MP2 HPDMA3 手动停止 UART RX DMA（替代 HAL_UART_AbortReceive）
 * 注：HAL_UART_AbortReceive → HAL_DMA_Abort 在 HPDMA3 上死等 SUSPF 死锁，
 *     改用 DeInit+Init 完整重建通道（对齐 AFCGpsCom.c GpsUartAbortRxManual）。
 * ========================================================================= */
static void MTF02_UartAbortRxManual(void)
{
    UART_HandleTypeDef *huart = &MTF02Com;

    /* 1. 关闭接收相关中断 */
    CLEAR_BIT(huart->Instance->CR1, (USART_CR1_PEIE | USART_CR1_RXNEIE_RXFNEIE));
    CLEAR_BIT(huart->Instance->CR3, (USART_CR3_EIE | USART_CR3_RXFTIE));

    /* 2. 关闭 UART RX DMA 请求 */
    if (READ_BIT(huart->Instance->CR3, USART_CR3_DMAR) != 0U) {
        CLEAR_BIT(huart->Instance->CR3, USART_CR3_DMAR);
    }

    /* 3. DeInit+Init 完整复位 DMA 通道（重建 linked-list 与缓冲区地址） */
    if (huart->hdmarx != NULL) {
        huart->hdmarx->XferAbortCallback = NULL;
        HAL_DMA_DeInit(huart->hdmarx);
        HAL_DMA_Init(huart->hdmarx);
    }

    /* 4. 复位接收计数 + 清错误标志 + 刷 RX FIFO + 复位 UART 状态 */
    huart->RxXferCount = 0U;
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
    huart->RxState = HAL_UART_STATE_READY;
    huart->ReceptionType = HAL_UART_RECEPTION_STANDARD;
}

/* 解析已收到的 len 字节 + 重启 DMA 接收。
 * IDLE 帧边界 与 DMA 缓冲满(收满 MTF02_MAX_RX_SIZE 字节) 两种场景共用。 */
static void MTF02_ParseReceived(uint32_t len)
{
    if (len == 0U) {
        return;
    }

    /* DMA 写 → CPU 读：读前 Invalidate，强制从 DDR 取 HPDMA3 写入的最新字节（DCache 一致性） */
    AFC_DcacheInvalidateRange((uint32_t)s_mtf02RxBuf, (uint32_t)s_mtf02RxBuf + MTF02_MAX_RX_SIZE);

#ifdef AFC7_OBS_SCEN_MTF02
    g_mtf02ByteCnt += len;   /* 诊断：累计 DMA 收到的字节数 */

    /* 诊断：快照本次突发原始字节，供 GDB/Live Watch 直读（判字节是否刷新） */
    uint16_t dlen = (len < sizeof(g_mtf02DbgRaw)) ? (uint16_t)len : (uint16_t)sizeof(g_mtf02DbgRaw);
    for (uint16_t i = 0; i < dlen; i++) {
        g_mtf02DbgRaw[i] = s_mtf02RxBuf[i];
    }
    g_mtf02DbgRawLen = dlen;
#endif

    /* HPDMA3 手动复位（禁止 HAL_UART_AbortReceive） */
    MTF02_UartAbortRxManual();

    if (g_bUsedOfMTF02) {
        /* 逐字节状态机解析（整数运算 + 累加和校验，禁止浮点） */
        for (uint32_t i = 0; i < len; i++) {
            if (MTF02_ParseByte(s_mtf02RxBuf[i])) {
                MTF02_Commit();
            }
        }

        /* 重启 DMA 接收 */
        HAL_UART_Receive_DMA(&MTF02Com, s_mtf02RxBuf, MTF02_MAX_RX_SIZE);
    }

    __HAL_UART_DISABLE_IT(&MTF02Com, UART_IT_ERR);
    __HAL_UART_DISABLE_IT(&MTF02Com, UART_IT_PE);
}

/* =========================================================================
 * MTF02 串口 DMA 空闲中断处理函数
 * 处理 IDLE 帧边界 → 手动复位 → 解析 → 重启
 * ========================================================================= */
void ProMTF02ComRcvIRQ(void)
{
    UART_HandleTypeDef *huart = &MTF02Com;
    bool bClearOverFlag = true;

#ifdef AFC7_OBS_SCEN_MTF02
    g_mtf02IsrCnt++;   /* 诊断：每次进入 UART4 中断计数 */
#endif

    /* 1. 未初始化保护（热复位遗留中断）：关中断源防风暴，不碰 DMA */
    if ((huart->hdmarx == NULL) || (!g_bUsedOfMTF02)) {
        __HAL_UART_DISABLE_IT(huart, UART_IT_IDLE);
        __HAL_UART_DISABLE_IT(huart, UART_IT_ERR);
        __HAL_UART_DISABLE_IT(huart, UART_IT_PE);
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);
        return;
    }

    /* 2. DMA 缓冲满恢复：整缓冲收满按满缓冲解析后重启，绝不关 IDLEIE */
    if (huart->RxState != HAL_UART_STATE_BUSY_RX) {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        __HAL_UART_CLEAR_OREFLAG(huart);
        MTF02_ParseReceived(MTF02_MAX_RX_SIZE);
        return;
    }

    /* 3. 正常 IDLE 帧检测 + 解析 */
    uint32_t isrflags = READ_REG(huart->Instance->ISR);
    uint32_t cr1its   = READ_REG(huart->Instance->CR1);

    if (((isrflags & USART_ISR_IDLE) != RESET) &&
        ((cr1its & USART_CR1_IDLEIE) != RESET) &&
        ((isrflags & USART_ISR_ORE) != USART_ISR_ORE)) {

        __HAL_UART_CLEAR_IDLEFLAG(huart);
        uint32_t len = MTF02_MAX_RX_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx);

        if (len) {
            MTF02_ParseReceived(len);
            bClearOverFlag = false;
        }
    }

    /* 4. ORE 溢出恢复 */
    if (bClearOverFlag) {
        READ_REG(huart->Instance->ISR);
        READ_REG(huart->Instance->RDR);
        __HAL_UART_CLEAR_OREFLAG(huart);
#ifdef AFC7_OBS_SCEN_MTF02
        g_mtf02ChkErrCnt++;
#endif
    }
}

/* =========================================================================
 * 初始化 MTF02
 * ========================================================================= */
void initMTF02(void)
{
    g_bUsedOfMTF02    = false;
    s_hasValidSample  = false;
    s_lastStampUs     = 0;
    s_rxState         = 0;
    s_rxLen           = 0;
    s_rxMsgId         = 0;
    s_rxPayloadCnt    = 0;
    s_rxChecksum      = 0;
    memset(&s_lastData, 0, sizeof(s_lastData));

    /* 启动 DMA 前先清空接收器：清除「使能接收器 → 启动 DMA」窗口内积累的 ORE/RXNE 与残留字节 */
    __HAL_UART_CLEAR_FLAG(&MTF02Com, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(&MTF02Com, UART_RXDATA_FLUSH_REQUEST);
    memset(s_mtf02RxBuf, 0, sizeof(s_mtf02RxBuf));

    /* 初始化 DMA 串口接收 (直接使用 HAL UART DMA，对齐 initGps/initRc) */
    HAL_UART_Receive_DMA(&MTF02Com, s_mtf02RxBuf, MTF02_MAX_RX_SIZE);

    /* 使能 IDLE 空闲中断：一帧接收完成后由 UART4_IRQHandler → ProMTF02ComRcvIRQ 触发解析 */
    __HAL_UART_ENABLE_IT(&MTF02Com, UART_IT_IDLE);

    g_bUsedOfMTF02 = true;
}

/* =========================================================================
 * 获取 MTF02 数据 (通道索引 0~9)
 * ========================================================================= */
double getMTF02Data(uint8_t iChannel)
{
    double fVal = 0.0;

    switch (iChannel) {
        case 0: fVal = (double)s_lastStampUs;               break;
        case 1: fVal = (double)s_lastData.distance_mm;      break;
        case 2: fVal = (double)s_lastData.strength;         break;
        case 3: fVal = (double)s_lastData.precision;        break;
        case 4: fVal = (double)s_lastData.tof_status;       break;
        case 5: fVal = (double)s_lastData.flow_vel_x;       break;
        case 6: fVal = (double)s_lastData.flow_vel_y;       break;
        case 7: fVal = (double)s_lastData.flow_quality;     break;
        case 8: fVal = (double)s_lastData.flow_status;      break;
        case 9: fVal = (double)s_lastData.time_ms;          break;
        default: fVal = 0.0;                                break;
    }
    return fVal;
}

/* =========================================================================
 * 获取最近一帧完整数据 (只读指针)
 * ========================================================================= */
const TMTF02Data *MTF02_GetLastData(void)
{
    if (!g_bUsedOfMTF02 || !s_hasValidSample) {
        return NULL;
    }
    return &s_lastData;
}

/* =========================================================================
 * 光流/测距数据上行 SHM 分区3 sOptFlow (地面测试/标定)
 *   默认关闭 (飞行零开销)；由 A35 经分区9 IPC 指令 MTF02_SetReportEnabled 使能，
 *   再由传感器采集任务周期调用 MTF02_PushToShm 无锁写 SHM。
 * ========================================================================= */
bool g_bOptFlowReport = false;

void MTF02_SetReportEnabled(bool bEnable)
{
    g_bOptFlowReport = bEnable;
    if (bEnable) {
        /* 使能前清帧：sOptFlow 复用分区3 旧内存，残留奇数 FrameSeq 会使 seqlock
         * (SHMReadData 判偶) 永久失败。清帧后 FrameSeq=0(偶)、Latch=OPEN，
         * 下一次 MTF02_PushToShm 写入后即得偶 FrameSeq，恢复正常读取。 */
        SHMFrameClear((volatile void *)&gp_AFC7ShmMap->sensPart.sOptFlow.data,
                      sizeof(TOptFlowData));
    }
}

bool MTF02_IsReportActive(void)
{
    return g_bOptFlowReport;
}

void MTF02_PushToShm(void)
{
    if (!g_bOptFlowReport || !g_bUsedOfMTF02 || !s_hasValidSample) {
        return;
    }

    TOptFlowData shm;
    memset(&shm, 0, sizeof(shm));
    shm.u64TimeSampleUs = s_lastStampUs;
    shm.u32DistanceMm   = s_lastData.distance_mm;
    shm.i16FlowVelX     = s_lastData.flow_vel_x;
    shm.i16FlowVelY     = s_lastData.flow_vel_y;
    shm.u8FlowQuality   = s_lastData.flow_quality;
    shm.u8FlowStatus    = s_lastData.flow_status;
    shm.u8Strength      = s_lastData.strength;
    shm.u8Precision     = s_lastData.precision;
    shm.u8TofStatus     = s_lastData.tof_status;

    SHMWriteData((volatile void *)&gp_AFC7ShmMap->sensPart.sOptFlow.data,
                 &shm, sizeof(shm), shm.u64TimeSampleUs);
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
