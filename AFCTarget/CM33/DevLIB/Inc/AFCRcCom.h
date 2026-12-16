/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ：AFCRcCom.h
 * 描    述 ：AFC-7 遥控接收机通用驱动 — 公开 API 头文件
 *            兼容 SBUS / CRSF / FPort 三种协议，统一输出 Common 契约 TRcData(us)。
 * 版    本 ：V7.02.261123
 *
 * 【协议状态】
 *   - SBUS : 已实现（Betaflight 标准 25 字节帧 + flags），【当前唯一实测验证】；
 *   - CRSF : 已按 CRSF Rev10 规范 + Betaflight crsf.c 完整编码（0x16 RC 帧 + CRC8 0xD5），
 *            【尚未接入实物 Crossfire/ELRS 接收机调试验证】；
 *   - FPort: 已按 FrSky FPORT 规范 + Betaflight fport.c 完整编码（0x7E + 字节转义 + 累加和），
 *            【首版仅 RX-only 控制帧，尚未接入实物接收机验证，遥测回传后续再做】。
 *****************************************************************************/
#ifndef __AFC_RC_COM_H__
#define __AFC_RC_COM_H__

#include "AFCGlobalDef.h"   /* RC_PROTO_* / SBusCom(huart3) / NumOfSBusChannel */
#include "AFCSHMTypes.h"    /* TRcCalib / TRcChCalib / AFC7_RC_* 标校契约 */
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 外部全局变量
 * ========================================================================= */
extern bool g_bUsedOfRc;        /* RC 驱动可用标志 (initRc 后置 true) */

/* 诊断观察变量（GDB/Live Watch 直读，判定 RX 是否有数据/是否刷新） */
extern volatile uint32_t g_rcIsrCnt;      /* USART3 IDLE 中断进入次数 */
extern volatile uint32_t g_rcByteCnt;     /* DMA 累计接收字节数 */
extern volatile uint16_t g_rcFrameCnt;    /* 有效帧累计 */
extern volatile uint8_t  g_RcDbgRaw[64];  /* 最近一帧原始字节 */
extern volatile uint16_t g_RcDbgRawLen;   /* 最近一帧字节数 */
extern volatile uint16_t g_rcChUs[16];    /* 最近一帧 16 通道【原始】us 值（标校后值经 RcGetCalibratedUs 输出，供控制层消费） */
extern volatile bool     g_bRcFailsafe;   /* 最近一帧失控/信号丢失标志 (SBUS flags bit2/bit3) */

/* =========================================================================
 * 三大公开接口 (对齐 AFCGpsCom.c 的 initGps/ProGpsComRcvIRQ 范式)
 * ========================================================================= */

/**
 * @brief 初始化遥控接收机 (动态配置 UART 帧格式 + DMA 接收 + IDLE 中断)
 * @note  协议不再由调用点显式指定，也不再读本地 g_UavFcsPara：
 *        唯一真源 A35 侧 afc7Config.json，经 SHM 分区1 T_SHM_SysParams.u8RcProtocol 下发，
 *        M33 启动期 ReloadSysParamsFromShm 缓存至 g_u8RcProtocol（声明见 AFC7BoardConfig.h）。
 *        串口反相由「协议电平极性(SBUS 反相/其余非反相)」与「板级 AFC7_RCIN_HW_INVERTER」异或
 *        唯一确定，不再作为用户配置项下发。
 */
void    initRc(void);

/**
 * @brief 遥控串口 DMA 空闲中断处理函数
 * @note  由 stm32mp2xx_it.c 中的 USART3_IRQHandler 调用（对齐 USART6 → ProGpsComRcvIRQ）。
 *        ISR 内完成：IDLE 帧边界判定 → HPDMA3 手动复位 → 协议解析 → 全局快照 → DMA 重启。
 *        解析限定：逐字节状态机 + 整数运算 + 校验和 + 结构体赋值，禁止浮点。
 */
void    ProRcComRcvIRQ(void);

/* =========================================================================
 * RC 通道校准（QGC 遥控器校准页下发；缺省恒等 min=1000/trim=1500/max=2000/dz=0/rev=0）
 *   - g_rcChUs 保持【原始 us】（QGC 标校经 SHM 分区6 读原始范围）；
 *   - 控制层经 RcGetCalibratedUs 拿【标校后 canonical us】（min→1000 / max→2000）。
 * ========================================================================= */
uint16_t RcCalibrateUs(const TRcChCalib *c, uint16_t rawUs); /* 单通道：原始 us → canonical us（反向→死区→行程映射，min→1000/max→2000） */
void     RcSetCalib(const TRcCalib *pCalib);                 /* 装载标校参数（NULL=恒等缺省） */
void     RcGetCalibratedUs(uint16_t out[16]);                /* 读 g_rcChUs（原始）→ 标校后 us 输出（CH1~8 标校，CH9~16 直通），供控制层消费 */

#ifdef __cplusplus
}
#endif

#endif /* __AFC_RC_COM_H__ */

/************************ (C) COPYRIGHT ACG Co. *****END OF FILE****/
