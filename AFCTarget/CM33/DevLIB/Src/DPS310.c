/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： DPS310.c
 * 描    述 ： AFC-7 气压计 DPS310 驱动实现
 *            寄存器序列/标定/高度换算严格对齐 AFC-6 成熟量产代码 (SrcRef/DPS310.c)；
 *            STM32 HAL 硬件 SPI4 (CS1=PD13) 连续模式，与备惯导 ICM20602 共用 SPI4；
 *            二者片选互斥 + 读数据期间关中断防总线冲突；
 *            数据经 SHMWriteData 无锁推入分区3 sensPart.sDPS310 (TBaroData)。
 *****************************************************************************/
#include "DPS310.h"

#include "spi.h"             /* hspi4 —— SPI4 句柄 */
#include "main.h"            /* SPI4_CS1_Pin / SPI4_CS1_GPIO_Port + SPI4_CS2_* */
#include "AFC7BoardConfig.h" /* DPS310_SPI_INSTANCE / DPS310_CS_PORT/PIN / 超时 */
#include "AFCSHMComm.h"      /* gp_AFC7ShmMap + SHMWriteData */
#include "AFCTestCorrObs.h"  /* obs_corr 正确性观察值 (仅 AFC7_DIAG_CORRECTNESS_OBS 开启时生效) */
#include "stm32mp2xx.h"      /* DWT->CYCCNT / __disable_irq / __DSB / SPI_TypeDef */
#include <string.h>          /* memcpy / memcmp */
#include <math.h>            /* expf / logf */

/* 定义于 AFCTask.c：DWT 周期计数器合成的微秒级硬时标 */
extern uint64_t GetM33StampTimeUs(void);

/* ======================= 芯片常量 ======================= */
#define DPS310_WHOAMI_VALUE        0x10U

/* 寄存器（DPS310 数据手册） */
#define DPS310_REG_PRESS           0x00U   /* 压力 MSB，0x00~0x02 连续 3 字节 */
#define DPS310_REG_TEMP            0x03U   /* 温度 MSB，0x03~0x05 连续 3 字节 */
#define DPS310_REG_PCONF           0x06U   /* 压力配置：速率/过采样 */
#define DPS310_REG_TCONF           0x07U   /* 温度配置：速率/过采样/外部温源 */
#define DPS310_REG_MCONF           0x08U   /* 模式配置：连续压力+温度 */
#define DPS310_REG_CREG            0x09U   /* 传感器选择：位移 16x 过采样 */
#define DPS310_REG_PID             0x0DU   /* 产品 ID (0x10) */
#define DPS310_REG_COEF            0x10U   /* 标定系数起始，连续 18 字节 */
#define DPS310_REG_CSRC            0x28U   /* 系数源 / 温度源选择 */

/* SPI 寻址位：bit7=0 写 / bit7=1 读 */
#define DPS310_SPI_READ            0x80U

/* 标定系数解包用的符号扩展掩码 */
#define DPS310_CAL_12BIT_SIGN      0x0800
#define DPS310_CAL_20BIT_SIGN      0x080000

/* 标定换算比例因子：16x 过采样的 scaling (对齐 AFC-6 实测标定值) */
#define DPS310_SCALING_16          (1.0f / 253952.0f)

/* ======================= 标定系数 ======================= */
typedef struct {
    int16_t C0;              /* 12bit */
    int16_t C1;              /* 12bit */
    int32_t C00;             /* 20bit */
    int32_t C10;             /* 20bit */
    int16_t C01;             /* 16bit */
    int16_t C11;             /* 16bit */
    int16_t C20;             /* 16bit */
    int16_t C21;             /* 16bit */
    int16_t C30;             /* 16bit */
    uint8_t temp_source;     /* 0x00: ASIC 温度, 0x80: MEMS 温度 */
} Dps310Cal_t;

/* ======================= 总线绑定（唯一定义点） ======================= */
typedef struct {
    SPI_HandleTypeDef *hspi;     /* 关联 SPI 句柄 */
    GPIO_TypeDef      *csPort;   /* 片选端口 */
    uint16_t           csPin;    /* 片选引脚 */
} Dps310Bus_t;

static Dps310Bus_t s_bus;

/* ======================= 内部状态（唯一定义点） ======================= */
bool g_bUsedOfDPS310 = false;

static Dps310Cal_t s_cal;
static float       s_basePressure    = 101325.0f;  /* 地面基准压力 (Pa) */
static float       s_baseTemperature = 25.0f;      /* 地面基准温度 (°C) */
static bool        s_resetBaro       = false;      /* 高度基准复位请求 (低通混合逼近) */
static TBaroData   s_lastBaro;                     /* 最近一帧 (机体系) */
static uint64_t    s_lastStampUs     = 0ULL;
static bool        s_hasValidSample  = false;

/* ======================= 底层原语（硬件 SPI4，软件 NSS） ======================= */
/* 片选互斥：断言自身 CS1 的同时解除 ICM20602 的 CS2，防止同总线双 CS 同时有效 */
static void DPS310_CS(bool bAssert)
{
    HAL_GPIO_WritePin(s_bus.csPort, s_bus.csPin, bAssert ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(SPI4_CS2_GPIO_Port, SPI4_CS2_Pin, GPIO_PIN_SET);  /* 禁用备惯导ICM20602 CS2 */
}

/*
 * 通用突发读 (len >= 1 字节)，寄存器级"收 1 发 1 + __DSB"锁步滑动窗口。
 *   与 ICM20602_BurstRead 同源：SPI4 FIFO 仅 8 字节，盲推会溢出；
 *   预装 2 字节 (地址 + 1 时钟)，随后每收 1 字节补发 1 字节，在途字节恒 <= 2。
 *   全事务期间关中断，防止 2kHz 中断里的 ICM20602 读抢占本总线。
 *
 *   单次耗时估算 (2.08MHz)：1 地址 + 6 数据 = 7B ≈ 27us 纯串行，
 *   叠加 CS 翻转与循环开销后关中断窗口 ≈ 30~35us。
 */
static bool DPS310_ReadRegs(uint8_t reg, uint8_t *pData, uint16_t len)
{
    SPI_TypeDef *spi = s_bus.hspi->Instance;
    uint8_t tx_addr = (uint8_t)(reg | DPS310_SPI_READ);
    uint32_t startCyc = DWT->CYCCNT;
    const uint32_t timeoutCyc = 60000U; /* 150us 硬件超时保护 */
    const uint16_t total = (uint16_t)(len + 1U);

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    DPS310_CS(true);

    /* 0. 启动前清残留：若上次异常残留 SPE=1，先关闭清空 FIFO */
    if ((spi->CR1 & SPI_CR1_SPE) != 0U) {
        CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    }
    SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);

    /* 1. 配置传输长度并使能 SPI（暂不置位 CSTART） */
    MODIFY_REG(spi->CR2, SPI_CR2_TSIZE, (uint32_t)total);
    SET_BIT(spi->CR1, SPI_CR1_SPE);

    /* 2. 预装 2 字节（1 地址 + 1 时钟），随后收 1 补 1 */
    *((__IO uint8_t *)&spi->TXDR) = tx_addr;
    *((__IO uint8_t *)&spi->TXDR) = 0x00U;
    SET_BIT(spi->CR1, SPI_CR1_CSTART);

    /* 3. 收 1 发 1 锁步滑动窗口（首字节为地址时钟回读的 dummy，丢弃） */
    for (uint16_t rxIdx = 0U; rxIdx < total; rxIdx++) {
        while ((spi->SR & SPI_SR_RXP) == 0U) {
            if ((DWT->CYCCNT - startCyc) > timeoutCyc) {
                goto abort;
            }
        }
        uint8_t b = *((__IO uint8_t *)&spi->RXDR);

        /* 尾 2 字节不补发（预装 2 + 补发 (total-2) = total） */
        if (rxIdx < (total - 2U)) {
            *((__IO uint8_t *)&spi->TXDR) = 0x00U;
        }

        if (rxIdx > 0U) {
            pData[rxIdx - 1U] = b;  /* 丢弃 rxIdx==0 的 dummy，写入 pData[0..len-1] */
        }

        /* 强制等待 APB 事务完成，保证下一轮读 SR 时 RXP 状态已同步 */
        __DSB();
    }

    /* 4. 等 EOT 硬件收尾（纯兜底） */
    while ((spi->SR & SPI_SR_EOT) == 0U) {
        if ((DWT->CYCCNT - startCyc) > timeoutCyc) {
            goto abort;
        }
    }

    /* 5. 完整性校验：溢出或 RX FIFO 残留则判本帧无效 */
    uint32_t finalSr = spi->SR;
    SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);
    CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    DPS310_CS(false);
    __set_PRIMASK(primask);

    if ((finalSr & (SPI_SR_OVR | SPI_SR_RXP)) != 0U) {
        return false;
    }
    return true;

abort:
    SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);
    CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    DPS310_CS(false);
    __set_PRIMASK(primask);
    return false;
}

static bool DPS310_ReadReg(uint8_t reg, uint8_t *pVal)
{
    /* 单字节读与 ICM20602_ReadReg 同源：HAL 1 地址 + 1 时钟，片选互斥由 DPS310_CS 保证 */
    uint8_t addr = (uint8_t)(reg | DPS310_SPI_READ);
    uint8_t val  = 0U;
    DPS310_CS(true);
    if (HAL_SPI_Transmit(s_bus.hspi, &addr, 1U, DPS310_SPI_TIMEOUT_MS) != HAL_OK) {
        DPS310_CS(false);
        return false;
    }
    if (HAL_SPI_Receive(s_bus.hspi, &val, 1U, DPS310_SPI_TIMEOUT_MS) != HAL_OK) {
        DPS310_CS(false);
        return false;
    }
    DPS310_CS(false);
    *pVal = val;
    return true;
}

static void DPS310_WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { (uint8_t)(reg & ~DPS310_SPI_READ), val };

    DPS310_CS(true);
    (void)HAL_SPI_Transmit(s_bus.hspi, buf, 2U, DPS310_SPI_TIMEOUT_MS);
    DPS310_CS(false);
}

/* ======================= 标定系数解析 ======================= */
static bool Dps310_ReadCalibration(void)
{
    uint8_t buf[18];
    if (!DPS310_ReadRegs(DPS310_REG_COEF, buf, 18U)) {
        return false;
    }

    s_cal.C0  = (int16_t)(((int16_t)buf[0] << 4) + ((buf[1] >> 4) & 0x0F));
    s_cal.C0  = (s_cal.C0  & DPS310_CAL_12BIT_SIGN) ? (int16_t)(0xF000 | s_cal.C0)  : s_cal.C0;
    s_cal.C1  = (int16_t)(buf[2] + (((int16_t)buf[1] & 0x0F) << 8));
    s_cal.C1  = (s_cal.C1  & DPS310_CAL_12BIT_SIGN) ? (int16_t)(0xF000 | s_cal.C1)  : s_cal.C1;
    s_cal.C00 = ((int32_t)buf[4] << 4) + ((int32_t)buf[3] << 12) + ((buf[5] >> 4) & 0x0F);
    s_cal.C00 = (s_cal.C00 & DPS310_CAL_20BIT_SIGN) ? (int32_t)(0xFFF00000 | s_cal.C00) : s_cal.C00;
    s_cal.C10 = (((int32_t)(buf[5] & 0x0F) << 16) + (int32_t)buf[7] + ((int32_t)buf[6] << 8));
    s_cal.C10 = (s_cal.C10 & DPS310_CAL_20BIT_SIGN) ? (int32_t)(0xFFF00000 | s_cal.C10) : s_cal.C10;
    s_cal.C01 = (int16_t)(buf[9]  + ((int16_t)buf[8]  << 8));
    s_cal.C11 = (int16_t)(buf[11] + ((int16_t)buf[10] << 8));
    s_cal.C20 = (int16_t)(buf[13] + ((int16_t)buf[12] << 8));
    s_cal.C21 = (int16_t)(buf[15] + ((int16_t)buf[14] << 8));
    s_cal.C30 = (int16_t)(buf[17] + ((int16_t)buf[16] << 8));

    uint8_t csrc = 0U;
    if (!DPS310_ReadReg(DPS310_REG_CSRC, &csrc)) {
        return false;
    }
    s_cal.temp_source = (uint8_t)(csrc & 0x80U);
    return true;
}

/* ======================= 物理量换算 ======================= */
static void Dps310_CalculatePT(int32_t UT, int32_t UP, float *pressure, float *temperature)
{
    const float temp_scaled  = (float)UT * DPS310_SCALING_16;
    const float press_scaled = (float)UP * DPS310_SCALING_16;

    *temperature = (float)s_cal.C0 * 0.5f + (float)s_cal.C1 * temp_scaled;

    *pressure = (float)s_cal.C00;
    *pressure += press_scaled * ((float)s_cal.C10 + press_scaled * ((float)s_cal.C20 + press_scaled * (float)s_cal.C30));
    *pressure += temp_scaled * (float)s_cal.C01;
    *pressure += temp_scaled * press_scaled * ((float)s_cal.C11 + press_scaled * (float)s_cal.C21);
}

/* 相对基准气压的高度差 (m)，标准气压高度差近似（对齐 AFC-6） */
static float Dps310_GetAltitudeDiff(float press)
{
    const float scaling = press / s_basePressure;
    const float temp    = s_baseTemperature + 273.15f;
    return 153.8462f * temp * (1.0f - expf(0.190259f * logf(scaling)));
}

/* ======================= 公开接口 ======================= */
bool initDPS310(void)
{
    uint8_t pid = 0U;
    g_bUsedOfDPS310 = false;
    s_hasValidSample = false;
    s_resetBaro = false;

    /* 1. 总线静态绑定 */
    s_bus.hspi   = &DPS310_SPI_INSTANCE;
    s_bus.csPort = DPS310_CS_PORT;
    s_bus.csPin  = DPS310_CS_PIN;

    DPS310_CS(false);
    HAL_Delay(2U);

    /* 2. 上电自检：PID == 0x10 */
    if (!DPS310_ReadReg(DPS310_REG_PID, &pid) || pid != DPS310_WHOAMI_VALUE) {
        return false;
    }

    /* 3. 读标定系数 */
    if (!Dps310_ReadCalibration()) {
        return false;
    }

    /* 4. 寄存器配置（严格对齐 AFC-6 / PX4）：
     *   CREG  = 0x0C         传感器位移 16x 过采样
     *   PCONF = 0x54         32Hz, 16x 过采样
     *   TCONF = 0x54|src     32Hz, 16x 过采样 + 温度源
     *   MCONF = 0x07         连续压力 + 温度 */
    DPS310_WriteReg(DPS310_REG_CREG,  0x0CU);
    DPS310_WriteReg(DPS310_REG_PCONF, 0x54U);
    DPS310_WriteReg(DPS310_REG_TCONF, (uint8_t)(0x54U | s_cal.temp_source));
    DPS310_WriteReg(DPS310_REG_MCONF, 0x07U);

    /* 5. 部分传感器温度处理的芯片级 workaround（Infineon 官方驱动同源，未文档化寄存器） */
    DPS310_WriteReg(0x0EU, 0xA5U);
    DPS310_WriteReg(0x0FU, 0x96U);
    DPS310_WriteReg(0x62U, 0x02U);
    DPS310_WriteReg(0x0EU, 0x00U);
    DPS310_WriteReg(0x0FU, 0x00U);

    g_bUsedOfDPS310 = true;
    return true;
}

bool DPS310_ReadData(void)
{
    static uint8_t s_baroSetDelay = 0U;
    static uint8_t s_spiRxBuf[6];   /* 静态接收缓冲（对齐 ICM20602 s_spiRxBuf，供停滞检测） */

    if (!g_bUsedOfDPS310) {
        return false;
    }

#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_BARO)
    uint8_t prevRaw[6];
    memcpy(prevRaw, s_spiRxBuf, 6U);   /* 存上一帧原始字节，供停滞检测 */
#endif

    /* 1. 突发读压力+温度共 6 字节（0x00~0x05 连续，单次 CS 事务，最小化关中断窗口） */
    if (!DPS310_ReadRegs(DPS310_REG_PRESS, s_spiRxBuf, 6U)) {
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_BARO)
        obs_corr[OBS_IDX_DPS310_READ_FAIL]++;
#endif
        return false;
    }
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_BARO)
    /* 相邻帧原始 SPI 字节完全一致 = 数据停滞（底层读取故障），应≈0 */
    if (memcmp(prevRaw, s_spiRxBuf, 6U) == 0) {
        obs_corr[OBS_IDX_DPS310_STALL_CNT]++;
    }
#endif

    /* 2. 大端解包（DPS310 输出 MSB 在前） */
    int32_t press = ((int32_t)s_spiRxBuf[2]) + ((int32_t)s_spiRxBuf[1] << 8) + ((int32_t)s_spiRxBuf[0] << 16);
    press = (press & 0x800000) ? (0xFF000000 | press) : press;
    int32_t temp  = ((int32_t)s_spiRxBuf[5]) + ((int32_t)s_spiRxBuf[4] << 8) + ((int32_t)s_spiRxBuf[3] << 16);
    temp  = (temp  & 0x800000) ? (0xFF000000 | temp)  : temp;

    float pressure, temperature;
    Dps310_CalculatePT(temp, press, &pressure, &temperature);

    const uint64_t stampUs = GetM33StampTimeUs();

    /* 3. 地面基准标定：前 50 帧 (约 2.5s @20Hz) 采集后锁定基准气压/温度 */
    float altitude = 0.0f;
    if (s_baroSetDelay < 50U) {
        s_baroSetDelay++;
        if (s_baroSetDelay == 50U) {
            s_basePressure    = pressure;
            s_baseTemperature = temperature;
        }
    } else {
        /* 高度基准复位：向当前值低通混合逼近（0.9 旧 + 0.1 新） */
        if (s_resetBaro) {
            s_basePressure    = s_basePressure    * 0.9f + pressure    * 0.1f;
            s_baseTemperature = s_baseTemperature * 0.9f + temperature * 0.1f;
        }
        altitude = Dps310_GetAltitudeDiff(pressure);
    }

    /* 4. 填充最近一帧 (TBaroData) */
    s_lastBaro.u64TimeSampleUs = stampUs;
    s_lastBaro.fPress          = pressure;
    s_lastBaro.fBarHeight      = altitude;
    s_lastBaro.fTemp           = temperature;

    s_hasValidSample = true;
    s_lastStampUs    = stampUs;

    /* 5. 推入 SHM 分区3 sensPart.sDPS310 (TBaroData) */
    SHMWriteData((volatile void *)&gp_AFC7ShmMap->sensPart.sDPS310.data,
                 (const void *)&s_lastBaro,
                 sizeof(TBaroData),
                 stampUs);

#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_BARO)
    obs_corr[OBS_IDX_DPS310_READ_OK]++;
#endif

    return true;
}

double getDPS310Data(uint8_t iChannel)
{
    double fVal = 0.0;

    switch (iChannel) {
        case 0:  fVal = (double)s_lastStampUs;         break;
        case 1:  fVal = (double)s_lastBaro.fPress;     break;
        case 2:  fVal = (double)s_lastBaro.fBarHeight; break;
        case 3:  fVal = (double)s_lastBaro.fTemp;      break;
        default: fVal = 0.0;                           break;
    }
    return fVal;
}

const TBaroData *DPS310_GetLastData(void)
{
    if (!g_bUsedOfDPS310 || !s_hasValidSample) {
        return NULL;
    }
    return &s_lastBaro;
}

void resetDPS310(bool bflg)
{
    s_resetBaro = bflg;
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
