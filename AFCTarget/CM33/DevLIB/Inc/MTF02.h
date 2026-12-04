/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MTF02.h
 * 描    述 ： AFC-7 光流/测距传感器 MTF02 驱动接口
 *            基于 UART4 (115200 8N1) + HPDMA3-CH6 DMA 接收 + 串口空闲中断(IDLE)，
 *            对接 micolink 帧协议 (0xEF 帧头 + 累加和校验)，输出测距 + 光流速度。
 * 版    本 ： V7.01.261201
 *
 * 【协议说明】(依据厂家参考程序 DevLIB/SrcRef/MTF02.c / IncRef/MTF02.h)
 *   - 帧格式: 0xEF | dev_id | sys_id | msg_id | seq | len | payload[len] | checksum
 *   - checksum = 自帧头起 (len+6) 字节的无符号累加和 (低 8 位)
 *   - 仅解析 msg_id == 0x51 (RANGE_SENSOR) 的测距/光流帧
 *   - 距离有效值最小 10(mm)，0 表示距离不可用
 *   - 光流速度单位 cm/s@1m：实际水平速度(cm/s) = 光流速度 * 高度(m)
 *****************************************************************************/
#ifndef __MTF02_H__
#define __MTF02_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * micolink 帧协议常量 (与厂家参考程序一致)
 * ========================================================================= */
#define MICOLINK_MSG_HEAD                 0xEFU   /* 帧头 */
#define MICOLINK_MAX_PAYLOAD_LEN          64U     /* 负载最大长度 */
#define MICOLINK_MSG_ID_RANGE_SENSOR      0x51U   /* 测距/光流传感器消息 ID */
#define MICOLINK_PAYLOAD_RANGE_SENSOR_LEN 20U     /* RANGE_SENSOR 负载长度 (字节) */

/* =========================================================================
 * 最新一帧传感器数据快照 (ISR 填充，任务只读)
 * ========================================================================= */
typedef struct {
    uint32_t time_ms;        /* 传感器系统时间 (ms) */
    uint32_t distance_mm;    /* 距离 (mm)，最小有效值 10，0 = 不可用 */
    uint8_t  strength;       /* 信号强度 */
    uint8_t  precision;      /* 精度 */
    uint8_t  tof_status;     /* 测距状态 */
    int16_t  flow_vel_x;     /* 光流速度 x 轴 (cm/s @1m) */
    int16_t  flow_vel_y;     /* 光流速度 y 轴 (cm/s @1m) */
    uint8_t  flow_quality;   /* 光流质量 */
    uint8_t  flow_status;    /* 光流状态 */
} TMTF02Data;

/* =========================================================================
 * 外部全局变量
 * ========================================================================= */
extern bool g_bUsedOfMTF02;   /* MTF02 驱动可用标志 (initMTF02 后置 true) */

/* 诊断观察变量 (GDB/Live Watch 直读，判定 RX 是否有数据/是否刷新) */
extern volatile uint32_t g_mtf02IsrCnt;     /* UART4 IDLE 中断进入次数 */
extern volatile uint32_t g_mtf02ByteCnt;    /* DMA 累计接收字节数 */
extern volatile uint32_t g_mtf02FrameCnt;   /* 有效帧累计 */
extern volatile uint32_t g_mtf02ChkErrCnt;  /* 校验/溢出错误累计 */
extern volatile uint8_t  g_mtf02DbgRaw[64]; /* 最近一帧原始字节 */
extern volatile uint16_t g_mtf02DbgRawLen;  /* 最近一帧字节数 */

/* =========================================================================
 * 三大公开接口 (对齐 ICM42688 / AFCGpsCom 范式)
 * ========================================================================= */

/**
 * @brief 初始化 MTF02 (UART4 DMA 接收 + IDLE 空闲中断)
 * @note  依赖 MX_UART4_Init 的 115200 / 8N1 缺省配置，不做运行时重配。
 */
void initMTF02(void);

/**
 * @brief MTF02 串口 DMA 空闲中断处理函数
 * @note  由 stm32mp2xx_it.c 的 UART4_IRQHandler 调用 (对齐 USART6 → ProGpsComRcvIRQ)。
 *        ISR 内完成: IDLE 帧边界判定 → HPDMA3 手动复位 → 逐字节状态机解析 → DMA 重启。
 *        解析限定: 逐字节状态机 + 整数运算 + 累加和校验 + 结构体赋值，禁止浮点。
 */
void ProMTF02ComRcvIRQ(void);

/**
 * @brief 获取 MTF02 数据 (按通道索引返回 double 值)
 * @param iChannel  通道索引: 0~9
 * @return double   对应通道的数据值
 * @note  通道定义:
 *        0=采集时刻飞控时标(us), 1=距离(mm), 2=信号强度, 3=精度,
 *        4=测距状态, 5=光流速度x(cm/s@1m), 6=光流速度y(cm/s@1m),
 *        7=光流质量, 8=光流状态, 9=传感器系统时间(ms)
 */
double getMTF02Data(uint8_t iChannel);

/**
 * @brief 获取最近一帧完整数据 (只读指针，供运动控制/导航融合层零拷贝引用)
 * @return const TMTF02Data*  未采到有效帧时返回 NULL
 */
const TMTF02Data *MTF02_GetLastData(void);

/* =========================================================================
 * 光流/测距数据上行 SHM 分区3 sOptFlow (地面测试/标定，对标星空图按需使能)
 * ========================================================================= */

/** @brief 使能/禁用光流测距数据上行 SHM (由 A35 经分区9 IPC 指令触发，默认关) */
void MTF02_SetReportEnabled(bool bEnable);

/** @brief 查询光流测距上行是否活跃 */
bool MTF02_IsReportActive(void);

/** @brief 周期调用：取最近一帧快照无锁写 SHM 分区3 sOptFlow (内部自门控) */
void MTF02_PushToShm(void);

#ifdef __cplusplus
}
#endif

#endif /* __MTF02_H__ */

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
