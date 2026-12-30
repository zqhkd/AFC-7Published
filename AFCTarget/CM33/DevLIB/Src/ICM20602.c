/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： ICM20602.c
 * 描    述 ： AFC-7 备惯导 ICM20602 驱动实现 (语义解耦 + 极速原位解包版)
 *            寄存器序列严格对齐 ICM-20602 官方数据手册；
 *            硬件 SPI 14 字节突发读（加计6 + 温度2 + 陀螺6）；
 *            原始 ADC 计数经 SHMWriteData 无锁推入分区3 (TRawImuData)，
 *            滤波后物理值仅经指针返回调用者，由 AngularVelocityCtrlLoop 打包进分区4。
 *****************************************************************************/
#include "ICM20602.h"
#include "MemsImuPro.h"           /* MemsLowPassFilter —— 备惯导二阶低通滤波 */
#include "MemsImuCalib.h"        /* MemsImuCalibCompensate —— 标定补偿 + 陀螺动态零偏 */
#include "AFC7BoardConfig.h"
#include "spi.h"                  /* hspi4 */
#include "main.h"                 /* SPI4_CS1_Pin / SPI4_CS1_GPIO_Port */
#include "AFCSHMComm.h"           /* gp_AFC7ShmMap + SHMWriteData */
#include "AFCSensSampRingBuff.h"  /* AFCSensorRingBuff_EnqueueFrame */
#include "AFCTestPerfObs.h"        /* DWT CYCCNT 周期埋点 (仅 ICM20602_TEST_TIME_STUB 开启时生效) */
#include "AFCTestCorrObs.h"   /* obs_corr 正确性观察值 (仅 AFC7_DIAG_CORRECTNESS_OBS 开启时生效) */
#include <string.h>               /* memcpy */

/* 定义于 AFCTask.c：DWT 周期计数器合成的微秒级硬时标 */
extern uint64_t GetM33StampTimeUs(void);

/* 内部高速 SRAM 段属性占位宏（未改链接脚本前为空，后续可统一映射至 .sram2） */
#ifndef __FAST_BSS
#define __FAST_BSS
#endif

/* ======================= 芯片常量 ======================= */
#define ICM20602_WHOAMI_VALUE        0x12U

/* 寄存器（ICM-20602 官方数据手册） */
#define ICM20602_REG_ACCEL_XOUT_H   0x3BU   /* 突发读起始：加计6 + 温度2 + 陀螺6 */
#define ICM20602_REG_TEMP_OUT_H     0x41U   /* 温度原始值 */
#define ICM20602_REG_GYRO_XOUT_H    0x43U   /* 陀螺原始值 */
#define ICM20602_REG_CONFIG         0x1AU   /* [2:0] DLPF_CFG 陀螺低通档位 */
#define ICM20602_REG_GYRO_CONFIG    0x1BU   /* [4:3] FS_SEL 陀螺量程 */
#define ICM20602_REG_ACCEL_CONFIG   0x1CU   /* [4:3] AFS_SEL 加计量程 */
#define ICM20602_REG_ACCEL_CONFIG2  0x1DU   /* [2:0] A_DLPF_CFG 加计低通档位 */
#define ICM20602_REG_SMPLRT_DIV     0x19U   /* 采样率分频 */
#define ICM20602_REG_PWR_MGMT_1     0x6BU   /* bit7 软复位, bit6 睡眠, [2:0] CLKSEL */
#define ICM20602_REG_PWR_MGMT_2     0x6CU   /* bit7 LP_EN, [6:1] 各轴待机 */
#define ICM20602_REG_WHO_AM_I       0x75U

/* SPI 寻址位 */
#define ICM20602_SPI_READ           0x80U
#define ICM20602_SPI_WRITE          0x00U

/* 突发读长度：加计(6) + 温度(2) + 陀螺(6) */
#define ICM20602_BURST_LEN          14U
#define ICM20602_SPI_TIMEOUT_MS     2U      /* 阻塞超时大幅缩短，提升死锁容忍度 */

/* 量纲物理常数 */
#define ICM20602_GRAVITY_MSS        9.80665f
#define ICM20602_DEG2RAD            (3.14159265358979f / 180.0f)
#define ICM20602_TEMP_SCALE         (1.0f / 326.8f)
#define ICM20602_TEMP_OFFSET_C      25.0f

/*
 * 固定读取 14 字节数据，另加 1 字节寄存器地址。
 * 超时覆盖整个 SPI 事务。
 *
 * 50us 是初始调试值，需根据实际 SPI 时钟测量调整。
 */
#define ICM20602_BURST_DATA_LEN       14U
#define ICM20602_BURST_TOTAL_LEN      15U
#define ICM20602_BURST_TIMEOUT_US     50U

/*
 * 有符号差值判断 DWT 绝对死线。
 * 要求单次超时周期数小于 INT32_MAX。
 */
static inline bool ImuDwtExpired(uint32_t deadline)
{
    return ((int32_t)(DWT->CYCCNT - deadline) >= 0);
}

static bool s_hasICM20602ValidSample __FAST_BSS = false;

/* ======================= 轻量化总线配置层 ======================= */
typedef struct {
    SPI_HandleTypeDef *hspi;        /* 关联 SPI 句柄 */
    GPIO_TypeDef      *csPort;      /* 片选端口 */
    uint16_t           csPin;       /* 片选引脚 */
    uint32_t           maxClockHz;  /* 期望最大速率 (Hz) */
    uint8_t            spiMode;     /* SPI 模式：0 或 3 */
} ICM20602BusConfig_t;

static ICM20602BusConfig_t s_bus;

ICM20602_Config_t g_imu2Cfg = {
    .gyroFsr   = ICM20602_GYRO_FSR_2000DPS,   /* 2000 dps */
    .accelFsr  = ICM20602_ACCEL_FSR_8G,        /* 8g */
    .smplrtDiv = 0,                            /* 1kHz 输出率 (内部 1kHz / (1+0)) */
    .dlpfCfg   = 1                             /* 陀螺 184Hz / 加计 218Hz */
};

/* ======================= 内部状态（唯一定义点） ======================= */
bool g_bUsedOfICM20602 = false;

static TImuData    s_lastImu      __FAST_BSS;          /* 最近一帧（直接作为原位滤波目标） */
static TRawImuData s_lastRawImu   __FAST_BSS;          /* 最近一帧原始 ADC 计数（消除栈分配与重复解包） */
static uint8_t     s_spiRxBuf[16] __FAST_BSS;          /* 静态对齐接收缓冲，避免写慢速栈 */
static uint64_t    s_lastStampUs  __FAST_BSS;          /* 最近一帧时标 */
static float       s_fGyroScale   __FAST_BSS = 0.0f;   /* 动态陀螺量纲换算因子 */
static float       s_fAccScale    __FAST_BSS = 0.0f;   /* 动态加计量纲换算因子 */

/* ======================= 底层原语（硬件 SPI, 软件 NSS） ======================= */
static void ICM20602_CS(bool bAssert)
{
    HAL_GPIO_WritePin(s_bus.csPort, s_bus.csPin, bAssert ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(SPI4_CS1_GPIO_Port, SPI4_CS1_Pin, GPIO_PIN_SET);  // 将DPS310的片选端口CS1置为无效
}

static uint8_t ICM20602_ReadReg(uint8_t reg)
{
    uint8_t addr = (uint8_t)(reg | ICM20602_SPI_READ);
    uint8_t val  = 0U;
    ICM20602_CS(true);
    HAL_SPI_Transmit(s_bus.hspi, &addr, 1U, ICM20602_SPI_TIMEOUT_MS);
    HAL_SPI_Receive(s_bus.hspi, &val, 1U, ICM20602_SPI_TIMEOUT_MS);
    ICM20602_CS(false);
    return val;
}

static void ICM20602_WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { (uint8_t)(reg & ~ICM20602_SPI_READ), val };
    ICM20602_CS(true);
    HAL_SPI_Transmit(s_bus.hspi, buf, 2U, ICM20602_SPI_TIMEOUT_MS);
    ICM20602_CS(false);
}

static bool ICM20602_BurstRead(uint8_t reg, uint8_t *pData, uint16_t len)
{
#ifdef ICM20602_TEST_TIME_STUB
    PERF_START();
#endif
    (void)len;
    SPI_TypeDef *spi = s_bus.hspi->Instance;
    uint8_t tx_addr = (uint8_t)(reg | ICM20602_SPI_READ);
    uint32_t startCyc = DWT->CYCCNT;
    const uint32_t timeoutCyc = 60000U; /* 150us 硬件超时保护 */

    ICM20602_CS(true);

    /* 0. 确保启动前状态干净：若上次异常残留 SPE=1，先关闭以清空 FIFO */
    if ((spi->CR1 & SPI_CR1_SPE) != 0U) {
        CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    }
    SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);

    /* 1. 配置 15 字节传输长度并使能 SPI (此时暂不置位 CSTART) */
    MODIFY_REG(spi->CR2, SPI_CR2_TSIZE, 15U);
    SET_BIT(spi->CR1, SPI_CR1_SPE);

    /* 2. 预装 2 字节 (1字节寄存器地址 + 1字节时钟)，在途字节恒 <= 2，绝不触发 8字节 FIFO 溢出 */
    *((__IO uint8_t *)&spi->TXDR) = tx_addr;
    *((__IO uint8_t *)&spi->TXDR) = 0x00U;

    /* 启动主模式连续传输 */
    SET_BIT(spi->CR1, SPI_CR1_CSTART);

    /* 3. 全 15 字节：严格“收 1 字节 -> 发 1 字节 + DSB 屏障”锁步滑动窗口。
     *    每次读 RXDR 后必跟一次 APB 写 TXDR 与 __DSB()，天然跨越 >20 个 CPU 周期，
     *    彻底消除 400MHz CPU 读到 66.5MHz SPI4 未及时清零的陈旧 RXP=1 标志！
     *    尾 2 字节 (Gyro Z_H / Gyro Z_L) 也在此循环内逐字节 RXP 轮询，
     *    不再 EOT 后单独裸读，规避 DCache 提速下 EOT→RXDR 读得过早导致的尾字节半字节误读。 */
    for (uint32_t rxIdx = 0U; rxIdx < 15U; rxIdx++) {
        while ((spi->SR & SPI_SR_RXP) == 0U) {
            if ((DWT->CYCCNT - startCyc) > timeoutCyc) {
                goto abort;
            }
        }
        uint8_t b = *((__IO uint8_t *)&spi->RXDR);

        /* 读出 1 字节后立刻补入 1 字节；TX 只补 13 次 (预装 2 + 13 = 15)，尾 2 字节不补发 */
        if (rxIdx < 13U) {
            *((__IO uint8_t *)&spi->TXDR) = 0x00U;
        }

        if (rxIdx > 0U) {
            pData[rxIdx - 1U] = b; /* 丢弃 rxIdx==0 的首字节 dummy，写入 pData[0..13] */
        }

        /* 强制等待 APB 总线读写事务完成，保证下一轮读取 SR 时 RXP 状态已同步更新 */
        __DSB();
    }

    /* 4. 15 字节全部读完后，等 EOT 硬件收尾 (此时 EOT 应已置位，纯兜底)。 */
    while ((spi->SR & SPI_SR_EOT) == 0U) {
        if ((DWT->CYCCNT - startCyc) > timeoutCyc) {
            goto abort;
        }
    }

    /* 6. 完整性校验：若发生硬件溢出或 RXFIFO 仍有残留字节，判定本帧无效 */
    uint32_t finalSr = spi->SR;
    SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);
    CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    ICM20602_CS(false);

    if ((finalSr & (SPI_SR_OVR | SPI_SR_RXP)) != 0U) {
#ifdef ICM20602_TEST_TIME_STUB
        PERF_END(PERF_IDX_ICM20602_BURSTREAD);
#endif
        return false;
    }

#ifdef ICM20602_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM20602_BURSTREAD);
#endif
    return true;

abort:
    SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);
    CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
    ICM20602_CS(false);
#ifdef ICM20602_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM20602_BURSTREAD);
#endif
    return false;
}

static void ICM20602_EnsureBusConfig(void)
{
    bool bNeedReinit = false;
    if (s_bus.hspi->Init.DataSize != SPI_DATASIZE_8BIT) {
        s_bus.hspi->Init.DataSize = SPI_DATASIZE_8BIT;
        bNeedReinit = true;
    }
    if (s_bus.spiMode == 3U) {
        if ((s_bus.hspi->Init.CLKPolarity != SPI_POLARITY_HIGH) ||
            (s_bus.hspi->Init.CLKPhase    != SPI_PHASE_2EDGE)) {
            s_bus.hspi->Init.CLKPolarity = SPI_POLARITY_HIGH;
            s_bus.hspi->Init.CLKPhase    = SPI_PHASE_2EDGE;
            bNeedReinit = true;
        }
    } else {
        if ((s_bus.hspi->Init.CLKPolarity != SPI_POLARITY_LOW) ||
            (s_bus.hspi->Init.CLKPhase    != SPI_PHASE_1EDGE)) {
            s_bus.hspi->Init.CLKPolarity = SPI_POLARITY_LOW;
            s_bus.hspi->Init.CLKPhase    = SPI_PHASE_1EDGE;
            bNeedReinit = true;
        }
    }
    if (bNeedReinit) {
        (void)HAL_SPI_Init(s_bus.hspi);
    }
}

/* ======================= 数据解析 ======================= */
static inline int16_t ICM20602_Be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* ICM-20602 突发序：加计(6) -> 温度(2) -> 陀螺(6) */
static inline void ICM20602_UnpackRaw(const uint8_t *raw, TRawImuData *pRaw)
{
    int16_t chipAcc[3];
    int16_t chipGyro[3];
    int16_t bodyAcc[3];
    int16_t bodyGyro[3];

    /* 先按芯片系解包，再统一对齐到机体系（对齐矩阵定于 AFC7BoardConfig.h） */
    chipAcc[0]  = ICM20602_Be16(&raw[0]);
    chipAcc[1]  = ICM20602_Be16(&raw[2]);
    chipAcc[2]  = ICM20602_Be16(&raw[4]);
    pRaw->rawTemp = ICM20602_Be16(&raw[6]);
    chipGyro[0] = ICM20602_Be16(&raw[8]);
    chipGyro[1] = ICM20602_Be16(&raw[10]);
    chipGyro[2] = ICM20602_Be16(&raw[12]);

    ImuAlignRaw((const int8_t[3][3])ICM20602_ALIGN_MATRIX, chipAcc,  bodyAcc);
    ImuAlignRaw((const int8_t[3][3])ICM20602_ALIGN_MATRIX, chipGyro, bodyGyro);

    /* 逐元素写回 packed 结构体成员，避免取址引发非对齐指针告警 */
    pRaw->rawAcc[0]  = bodyAcc[0];
    pRaw->rawAcc[1]  = bodyAcc[1];
    pRaw->rawAcc[2]  = bodyAcc[2];
    pRaw->rawGyro[0] = bodyGyro[0];
    pRaw->rawGyro[1] = bodyGyro[1];
    pRaw->rawGyro[2] = bodyGyro[2];
    pRaw->u16Reserved = 0;
}

static inline void ICM20602_UnpackRaw_Fast(const uint8_t *raw, TRawImuData *pRaw)
{
    
// 直接按机体系解包，消除 ImuAlignRaw 调用，提升解包速度
//  ICM20602芯片安装矩阵为：[0,-1,0; -1,0,0; 0,0,-1]，对应机体系为：Xb = -Yc, Yb = -Xc, Zb = -Zc
    pRaw->rawAcc[0]  = -ICM20602_Be16(&raw[2]);
    pRaw->rawAcc[1]  = -ICM20602_Be16(&raw[0]);
    pRaw->rawAcc[2]  = -ICM20602_Be16(&raw[4]);

    pRaw->rawTemp    = ICM20602_Be16(&raw[6]);

    pRaw->rawGyro[0] = -ICM20602_Be16(&raw[10]);
    pRaw->rawGyro[1] = -ICM20602_Be16(&raw[8]);
    pRaw->rawGyro[2] = -ICM20602_Be16(&raw[12]);

    /* 飞控板系 → 无人机机体系 安装旋转（全板唯一 SENS_BOARD_ROT；NONE 时零成本直通）。
     * 经局部数组中转，避免对 packed 成员取地址触发 -Waddress-of-packed-member。 */
    {
        int16_t accBody[3]  = { pRaw->rawAcc[0],  pRaw->rawAcc[1],  pRaw->rawAcc[2]  };
        int16_t gyroBody[3] = { pRaw->rawGyro[0], pRaw->rawGyro[1], pRaw->rawGyro[2] };
        BoardToBodyRotateRaw(g_u8BoardToBodyRotation, accBody,  accBody);
        BoardToBodyRotateRaw(g_u8BoardToBodyRotation, gyroBody, gyroBody);
        pRaw->rawAcc[0]  = accBody[0];  pRaw->rawAcc[1]  = accBody[1];  pRaw->rawAcc[2]  = accBody[2];
        pRaw->rawGyro[0] = gyroBody[0]; pRaw->rawGyro[1] = gyroBody[1]; pRaw->rawGyro[2] = gyroBody[2];
    }

    pRaw->u16Reserved = 0;
}

/* 原始 ADC 计数 → 滤波后浮点物理值 (开启局部 O2 优化 + 对齐缓冲，消除 28 次 STRB 字节写 DDR) */
__attribute__((optimize("O2")))
void ICM20602_ConvertRawToFiltered(const TRawImuData *pRaw, TImuData *pImu)
{
    const float gyroScale = s_fGyroScale;
    const float accScale  = s_fAccScale;
    float gyro[3], acc[3];

    gyro[0] = MemsLowPassFilter(MEMS_IMU_20602, MEMS_SENSOR_GYRO, MEMS_AXIS_X, (float)pRaw->rawGyro[0]) * gyroScale;
    gyro[1] = MemsLowPassFilter(MEMS_IMU_20602, MEMS_SENSOR_GYRO, MEMS_AXIS_Y, (float)pRaw->rawGyro[1]) * gyroScale;
    gyro[2] = MemsLowPassFilter(MEMS_IMU_20602, MEMS_SENSOR_GYRO, MEMS_AXIS_Z, (float)pRaw->rawGyro[2]) * gyroScale;
    acc[0]  = MemsLowPassFilter(MEMS_IMU_20602, MEMS_SENSOR_ACC,  MEMS_AXIS_X, (float)pRaw->rawAcc[0]) * accScale;
    acc[1]  = MemsLowPassFilter(MEMS_IMU_20602, MEMS_SENSOR_ACC,  MEMS_AXIS_Y, (float)pRaw->rawAcc[1]) * accScale;
    acc[2]  = MemsLowPassFilter(MEMS_IMU_20602, MEMS_SENSOR_ACC,  MEMS_AXIS_Z, (float)pRaw->rawAcc[2]) * accScale;
    float temp = (float)pRaw->rawTemp * ICM20602_TEMP_SCALE + ICM20602_TEMP_OFFSET_C;

    memcpy(pImu->fGyro, gyro, sizeof(gyro));
    memcpy(pImu->fAcc,  acc,  sizeof(acc));
    memcpy(&pImu->fTemp, &temp, sizeof(temp));

    /* 标校补偿：滤波+量纲换算后、返回前，应用静态零偏/Scale + 解锁后陀螺动态零偏 */
    MemsImuCalibCompensate(MEMS_IMU_20602, pImu, pImu);
}

__attribute__((optimize("O2")))
void ICM20602_ConvertRawToFiltered_Fast(const TRawImuData *pRaw, TImuData *pImu)
{
    const float gyroScale = s_fGyroScale;
    const float accScale  = s_fAccScale;

    float gyroIn[3], accIn[3];

    float gyroOut[3], accOut[3];

    /* 原始ADC计数转float */
    gyroIn[0] = (float)pRaw->rawGyro[0];    gyroIn[1] = (float)pRaw->rawGyro[1];    gyroIn[2] = (float)pRaw->rawGyro[2];

    accIn[0] = (float)pRaw->rawAcc[0];    accIn[1] = (float)pRaw->rawAcc[1];    accIn[2] = (float)pRaw->rawAcc[2];

    /* 一次完成六轴PT2滤波 */
    MemsLowPassFilter6Axis( MEMS_IMU_20602, gyroIn, accIn, gyroOut, accOut);

    /* 滤波后的计数域结果转换为物理量 */
    gyroOut[0] *= gyroScale;    gyroOut[1] *= gyroScale;    gyroOut[2] *= gyroScale;

    accOut[0] *= accScale;    accOut[1] *= accScale;    accOut[2] *= accScale;

    const float temp =    (float)pRaw->rawTemp * ICM20602_TEMP_SCALE + ICM20602_TEMP_OFFSET_C;

    memcpy(pImu->fGyro, gyroOut, sizeof(gyroOut));    memcpy(pImu->fAcc, accOut, sizeof(accOut));    memcpy(&pImu->fTemp, &temp, sizeof(temp));

    /* 标校补偿：滤波+量纲换算后、返回前，应用静态零偏/Scale + 解锁后陀螺动态零偏 */
    MemsImuCalibCompensate(MEMS_IMU_20602, pImu, pImu);
}

/* 优化后的 ParseBurst：直接接收已解包的 s_lastRawImu，原位写入 s_lastImu，消除重复 UnpackRaw 和栈拷贝 */
static void ICM20602_ParseBurst_Fast(const TRawImuData *pRaw, TImuData *pImu)
{
#ifdef ICM20602_TEST_TIME_STUB
    PERF_START();
#endif
    ICM20602_ConvertRawToFiltered_Fast(pRaw, pImu);
#ifdef ICM20602_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM20602_PARSEBURST);
#endif
}

/* 优化后的 PushRawToShm：直接使用已解包的 s_lastRawImu，不再重复调用 UnpackRaw */
static void ICM20602_PushRawToShm_Fast(const TRawImuData *pRaw, uint64_t stampUs)
{
#ifdef ICM20602_TEST_TIME_STUB
    PERF_START();
#endif
    SHMWriteData((volatile void *)&gp_AFC7ShmMap->sensPart.sICM20602.data,
                 (const void *)pRaw,
                 sizeof(TRawImuData),
                 stampUs);
#ifdef ICM20602_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM20602_PUSHRAWTOSHM);
#endif
}

/* ======================= 配置解析 ======================= */
static uint8_t ICM20602_GyroFsSel(uint16_t fsr)
{
    switch (fsr) {
        case ICM20602_GYRO_FSR_250DPS:  return 0U;
        case ICM20602_GYRO_FSR_500DPS:  return 1U;
        case ICM20602_GYRO_FSR_1000DPS: return 2U;
        case ICM20602_GYRO_FSR_2000DPS: return 3U;
        default:                        return 3U;
    }
}

static uint8_t ICM20602_AccelFsSel(uint16_t fsr)
{
    switch (fsr) {
        case ICM20602_ACCEL_FSR_2G:  return 0U;
        case ICM20602_ACCEL_FSR_4G:  return 1U;
        case ICM20602_ACCEL_FSR_8G:  return 2U;
        case ICM20602_ACCEL_FSR_16G: return 3U;
        default:                     return 2U;
    }
}

/* ======================= 公开接口 ======================= */
bool initICM20602(const ICM20602_Config_t *config)
{
    g_bUsedOfICM20602 = false;
    s_hasICM20602ValidSample = false;

    /* 1. 总线静态绑定 */
    s_bus.hspi       = &ICM20602_SPI_INSTANCE;
    s_bus.csPort     = ICM20602_CS_PORT;
    s_bus.csPin      = ICM20602_CS_PIN;
    s_bus.maxClockHz = ICM20602_MaxClockHz;
    s_bus.spiMode    = ICM20602_spiMode;

    ICM20602_EnsureBusConfig();

    ICM20602_CS(false);
    HAL_Delay(2U);

    /* 2. 上电自检：WHO_AM_I == 0x12 */
    if (ICM20602_ReadReg(ICM20602_REG_WHO_AM_I) != ICM20602_WHOAMI_VALUE) {
        return false;
    }

    /* 3. 设备软复位 + 唤醒（CLKSEL = 自动选择最优时钟源） */
    ICM20602_WriteReg(ICM20602_REG_PWR_MGMT_1, 0x80U);   /* DEVICE_RESET */
    HAL_Delay(100U);
    ICM20602_WriteReg(ICM20602_REG_PWR_MGMT_1, 0x01U);   /* 唤醒 + CLKSEL=auto */
    HAL_Delay(10U);

    /* 4. 动态参数生成 */
    uint16_t gyroFsr   = ICM20602_GYRO_FSR_2000DPS;
    uint16_t accelFsr  = ICM20602_ACCEL_FSR_8G;
    uint8_t  smplrtDiv = 0U;
    uint8_t  dlpfCfg   = 1U;

    if (config != NULL) {
        gyroFsr   = config->gyroFsr;
        accelFsr  = config->accelFsr;
        smplrtDiv = config->smplrtDiv;
        dlpfCfg   = config->dlpfCfg;
        if (dlpfCfg > 6U) {
            dlpfCfg = 6U;
        }
    }

    uint8_t gyroFsSel  = ICM20602_GyroFsSel(gyroFsr);
    uint8_t accelFsSel = ICM20602_AccelFsSel(accelFsr);

    s_fGyroScale = (float)(250U << gyroFsSel) * ICM20602_DEG2RAD     / 32768.0f;
    s_fAccScale  = (float)(2U   << accelFsSel) * ICM20602_GRAVITY_MSS / 32768.0f;

    /* 5. 写入寄存器 */
    ICM20602_WriteReg(ICM20602_REG_PWR_MGMT_2,    0x00U);
    ICM20602_WriteReg(ICM20602_REG_GYRO_CONFIG,   (uint8_t)(gyroFsSel << 3));
    ICM20602_WriteReg(ICM20602_REG_ACCEL_CONFIG,  (uint8_t)(accelFsSel << 3));
    ICM20602_WriteReg(ICM20602_REG_CONFIG,        (uint8_t)dlpfCfg);
    ICM20602_WriteReg(ICM20602_REG_ACCEL_CONFIG2, (uint8_t)dlpfCfg);
    ICM20602_WriteReg(ICM20602_REG_SMPLRT_DIV,    smplrtDiv);

    g_bUsedOfICM20602 = true;
    return true;
}

bool ICM20602_ReadData(void)
{
    if (!g_bUsedOfICM20602)
    {
        return false;
    }

    /*
     * 1. 从 ACCEL_XOUT_H (0x3B) 开始读取：
     * Accel 6 字节
     * Temp  2 字节
     * Gyro  6 字节
     */
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    uint8_t prevRaw[ICM20602_BURST_LEN];
    memcpy(prevRaw, s_spiRxBuf, ICM20602_BURST_LEN);   /* 存上一帧原始字节，供停滞检测 */
#endif
    if (!ICM20602_BurstRead(ICM20602_REG_ACCEL_XOUT_H, s_spiRxBuf, ICM20602_BURST_LEN))
    {
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
        obs_corr[OBS_IDX_20602_READ_FAIL]++;
#endif
        return false;
    }
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    /* 相邻帧原始 SPI 字节完全一致 = 数据停滞（底层读取故障），应≈0 */
    if (memcmp(prevRaw, s_spiRxBuf, ICM20602_BURST_LEN) == 0) {
        obs_corr[OBS_IDX_20602_STALL_CNT]++;
    }
#endif

    const uint64_t stampUs = GetM33StampTimeUs();

    /*
     * 2. 原位解包。
     */
    ICM20602_UnpackRaw_Fast(s_spiRxBuf, &s_lastRawImu);

    s_lastRawImu.u64TimeSampleUs = stampUs;

    /*
     * 3. 原位转换及滤波。
     */
    ICM20602_ParseBurst_Fast(&s_lastRawImu,&s_lastImu);

    s_lastImu.u64TimeSampleUs = stampUs;
    s_lastStampUs = stampUs;

    /*
     * 4. 首次有效数据标志。
     */
    s_hasICM20602ValidSample = true;

    /*
     * 5. 保留原始数据 SHM 上传。
     */
    ICM20602_PushRawToShm_Fast(&s_lastRawImu,stampUs);

#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    obs_corr[OBS_IDX_20602_READ_OK]++;
#endif
    return true;
}

double getICM20602Data(uint8_t iChannel)
{
    double fVal = 0.0;

    switch (iChannel) {
        case 0:  fVal = (double)s_lastStampUs;      break;
        case 1:  fVal = (double)s_lastImu.fGyro[0]; break;
        case 2:  fVal = (double)s_lastImu.fGyro[1]; break;
        case 3:  fVal = (double)s_lastImu.fGyro[2]; break;
        case 4:  fVal = (double)s_lastImu.fAcc[0];  break;
        case 5:  fVal = (double)s_lastImu.fAcc[1];  break;
        case 6:  fVal = (double)s_lastImu.fAcc[2];  break;
        case 7:  fVal = (double)s_lastImu.fTemp;    break;
        default: fVal = 0.0;                        break;
    }
    return fVal;
}

const TImuData *ICM20602_GetLastData(void)
{
    if (!g_bUsedOfICM20602 || !s_hasICM20602ValidSample)
    {
        return NULL;
    }

    return &s_lastImu;
}

// static bool ICM20602_BurstRead(uint8_t reg, uint8_t *pData, uint16_t len)
// {
// #ifdef ICM20602_TEST_TIME_STUB
//     PERF_START();
// #endif
//     (void)len;
//     SPI_HandleTypeDef *hspi = s_bus.hspi;
//     uint8_t tx_addr = reg | ICM20602_SPI_READ;

//     /* 拉低片选，开始通信 */
//     ICM20602_CS(true);
    
//     /* 1. 启动传输：1字节地址 + 14字节数据 = 15字节 */
//     MODIFY_REG(hspi->Instance->CR2, SPI_CR2_TSIZE, 15);
//     __HAL_SPI_ENABLE(hspi);
//     SET_BIT(hspi->Instance->CR1, SPI_CR1_CSTART);

//     /* 2. 压入 TX FIFO */
//     *((__IO uint8_t *)&hspi->Instance->TXDR) = tx_addr; 
//     for(int i = 0; i < 14; i++) {
//         *((__IO uint8_t *)&hspi->Instance->TXDR) = 0x00; 
//     }

//     /* 3. 等待硬件发送完毕 */
//     while (__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_EOT) == 0U) {
//     }

//     /* 4. 必须在 Disable 之前把数据从 RX FIFO 捞出来 */
//     volatile uint8_t dummy = *((__IO uint8_t *)&hspi->Instance->RXDR); 
//     (void)dummy; // 丢弃第 1 字节回读的废数据
    
//     for(int i = 0; i < 14; i++) {
//         pData[i] = *((__IO uint8_t *)&hspi->Instance->RXDR); 
//     }

//     /* 5. 安全收尾 */
//     __HAL_SPI_CLEAR_EOTFLAG(hspi);
//     __HAL_SPI_CLEAR_TXTFFLAG(hspi);
//     __HAL_SPI_DISABLE(hspi);

//     /* 拉高片选，结束通信 */
//     ICM20602_CS(false);
// #ifdef ICM20602_TEST_TIME_STUB
//     PERF_END(PERF_IDX_ICM20602_BURSTREAD);
// #endif
//     return true;
// }

/* ===== 回归测试：恢复 V2.04.261002 的 HAL_SPI_TransmitReceive 版 BurstRead =====
 * 一次性 15 字节全双工收发（1 地址 + 14 数据），无 FIFO 分批。
 * 注意：此版返回 void，调用点已同步去掉 if(!...) 失败检查。 */
// static bool ICM20602_BurstRead(uint8_t reg, uint8_t *pData, uint16_t len)
// {
//     uint8_t tx[ICM20602_BURST_LEN + 1U] = {0U};
//     uint8_t rx[ICM20602_BURST_LEN + 1U] = {0U};
//     tx[0] = (uint8_t)(reg | ICM20602_SPI_READ);

//     ICM20602_CS(true);
//     HAL_SPI_TransmitReceive(s_bus.hspi, tx, rx, (uint16_t)(len + 1U), ICM20602_SPI_TIMEOUT_MS);
//     ICM20602_CS(false);

//     (void)memcpy(pData, &rx[1], len);

//     return true;
// }

// Claude code代码
// static bool ICM20602_BurstRead(uint8_t reg, uint8_t *pData, uint16_t len)
// {
// #ifdef ICM20602_TEST_TIME_STUB
//     PERF_START();
// #endif
//     (void)len;
//     SPI_TypeDef *spi = s_bus.hspi->Instance;
//     uint8_t tx_addr = reg | ICM20602_SPI_READ;
//     uint32_t startCyc = DWT->CYCCNT;
//     const uint32_t timeoutCyc = 60000U; /* 150us 充裕保护，防 A35 DDR 总线竞争误触发 */

//     /* 寄存器级局部数组暂存，避免 SPI 传输敏感期穿插慢速 DDR */
//     uint8_t rx_local[14];

//     ICM20602_CS(true);

//     /* 1. 启动 15 字节传输 */
//     MODIFY_REG(spi->CR2, SPI_CR2_TSIZE, 15U);
//     SET_BIT(spi->CR1, SPI_CR1_SPE);
//     SET_BIT(spi->CR1, SPI_CR1_CSTART);

//     /* 2. 边收边发（SPI4 FIFO 仅 8 字节）：
//      *    - 盲推 15 字节会溢出（后 7 字节丢失 → 陀螺全零）；
//      *    - 「读 8 再补 7」会让 TX 在读取期欠载（产生 dummy 打乱 RX）；
//      *    故必须「读 1 收、补 1 发」交织，TX 永不满、永不欠载。
//      *    初始压满 8 字节（1 地址 + 7 时钟，= FIFO 深度）。 */
//     uint8_t txCount = 0U;
//     uint8_t rxCount = 0U;

//     *((__IO uint8_t *)&spi->TXDR) = tx_addr;
//     txCount++;
//     for (int i = 0; i < 7; i++) {
//         *((__IO uint8_t *)&spi->TXDR) = 0x00U;
//         txCount++;
//     }

//     while (rxCount < ICM20602_BURST_TOTAL_LEN) {
//         const uint32_t sr = spi->SR;   /* 读一次 SR，RXP/TXP/OVR 同源判定，省重复 DDR 读 */

//         /* 读 1 字节（丢弃首字节 dummy，存下 14 个有效字节） */
//         if ((sr & SPI_SR_RXP) != 0U) {
//             uint8_t b = *((__IO uint8_t *)&spi->RXDR);
//             if (rxCount > 0U) {
//                 rx_local[rxCount - 1U] = b;
//             }
//             rxCount++;
//         }

//         /* 补 1 字节 TX（防止欠载产生 dummy） */
//         if ((sr & SPI_SR_TXP) != 0U && txCount < ICM20602_BURST_TOTAL_LEN) {
//             *((__IO uint8_t *)&spi->TXDR) = 0x00U;
//             txCount++;
//         }

//         if ((sr & SPI_SR_OVR) != 0U) goto abort;   /* RX FIFO 溢出即失败 */
//         if ((DWT->CYCCNT - startCyc) > timeoutCyc) goto abort;
//     }

//     /* 3. 等待 EOT 硬件收尾 */
//     while ((spi->SR & SPI_SR_EOT) == 0U) {
//         if ((DWT->CYCCNT - startCyc) > timeoutCyc) goto abort;
//     }

//     SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);
//     CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
//     ICM20602_CS(false);

//     /* 4. SPI 通信彻底结束后，一次性块拷贝到外部 pData */
//     memcpy(pData, rx_local, 14U);

// #ifdef ICM20602_TEST_TIME_STUB
//     PERF_END(PERF_IDX_ICM20602_BURSTREAD);
// #endif
//     return true;

// abort:
//     SET_BIT(spi->IFCR, SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_OVRC);
//     CLEAR_BIT(spi->CR1, SPI_CR1_SPE);
//     ICM20602_CS(false);
// #ifdef ICM20602_TEST_TIME_STUB
//     PERF_END(PERF_IDX_ICM20602_BURSTREAD);
// #endif
//     return false;
// }

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/