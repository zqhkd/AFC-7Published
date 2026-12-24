/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： ICM42688.c
 * 描    述 ： AFC-7 主惯导 ICM42688 驱动实现 (V7.04 语义解耦 + 极速原位解包版)
 *            基于 2000Hz TTA 极速轮询阻塞架构；彻底废弃 DMA 开销；
 *            引入 Betaflight 动态量程/ODR 映射引擎；
 *            原始 ADC 计数经 SHMWriteData 无锁推入分区3 (TRawImuData)，
 *            滤波后物理值仅经指针返回调用者，由 AngularVelocityCtrlLoop 打包进分区4。
 *****************************************************************************/
#include "ICM42688.h"
#include "MemsImuPro.h"           /* MemsLowPassFilter —— 主惯导二阶低通滤波 */
#include "MemsImuCalib.h"        /* MemsImuCalibCompensate —— 标定补偿 + 陀螺动态零偏 */
#include "AFC7BoardConfig.h"
#include "spi.h"                  /* hspi1 */
#include "main.h"                 /* SPI1_CS_Pin / SPI1_CS_GPIO_Port */
#include "AFCSHMComm.h"           /* gp_AFC7ShmMap + SHMWriteData */
#include "AFCSensSampRingBuff.h"  /* AFCSensorRingBuff_EnqueueFrame */
#include "AFCTestPerfObs.h"        /* DWT CYCCNT 周期埋点 (仅 ICM42688_TEST_TIME_STUB 开启时生效) */
#include "AFCTestCorrObs.h"   /* obs_corr 正确性观察值 (仅 AFC7_DIAG_CORRECTNESS_OBS 开启时生效) */
#include <string.h>               /* memcpy */

/* 定义于 AFCTask.c：DWT 周期计数器合成的微秒级硬时标 */
extern uint64_t GetM33StampTimeUs(void);

/* 内部高速 SRAM 段属性占位宏（未改链接脚本前为空，后续可统一映射至 .sram2） */
#ifndef __FAST_BSS
#define __FAST_BSS
#endif

/* ======================= 芯片常量 ======================= */
#define ICM42688_WHOAMI_VALUE        0x47U

/* 寄存器（Bank 0，上电默认所在 Bank） */
#define ICM42688_REG_DEVICE_CONFIG   0x11U   /* bit0 软复位 */
#define ICM42688_REG_TEMP_DATA1_UI   0x1DU   /* 突发读起始：温2+加计6+陀螺6 */
#define ICM42688_REG_PWR_MGMT0       0x4EU   /* 陀螺/加计低噪模式使能 */
#define ICM42688_REG_GYRO_CONFIG0    0x4FU   /* 陀螺量程+ODR */
#define ICM42688_REG_ACCEL_CONFIG0   0x50U   /* 加计量程+ODR */
#define ICM42688_REG_GYRO_CONFIG1    0x51U   /* 陀螺 UI 滤波器 */
#define ICM42688_REG_ACCEL_CONFIG1   0x52U   /* 加计 UI 滤波器 */
#define ICM42688_REG_WHO_AM_I        0x75U
#define ICM42688_REG_BANK_SEL        0x76U

/* SPI 寻址位 */
#define ICM42688_SPI_READ            0x80U
#define ICM42688_SPI_WRITE           0x00U

/* 突发读长度：温度(2) + 加计(6) + 陀螺(6) */
#define ICM42688_BURST_LEN           14U
#define ICM42688_SPI_TIMEOUT_MS      2U      /* 阻塞超时大幅缩短，提升死锁容忍度 */

/* 量纲物理常数 */
#define ICM42688_GRAVITY_MSS         9.80665f
#define ICM42688_DEG2RAD             (3.14159265358979f / 180.0f)
#define ICM42688_TEMP_SCALE          (1.0f / 132.48f)
#define ICM42688_TEMP_OFFSET_C       25.0f

/*
 * 固定读取 14 字节数据，另加 1 字节寄存器地址。
 * 超时覆盖整个 SPI 事务。
 *
 * 50us 是初始调试值，需根据实际 SPI 时钟测量调整。
 */
#define ICM42688_BURST_DATA_LEN       14U
#define ICM42688_BURST_TOTAL_LEN      15U
#define ICM42688_BURST_TIMEOUT_US     50U

/*
 * 有符号差值判断 DWT 绝对死线。
 * 要求单次超时周期数小于 INT32_MAX。
 */
static inline bool ImuDwtExpired(uint32_t deadline)
{
    return ((int32_t)(DWT->CYCCNT - deadline) >= 0);
}

static bool s_hasICM42688ValidSample __FAST_BSS = false;

/* ======================= 轻量化总线配置层 ======================= */
typedef struct {
    SPI_HandleTypeDef *hspi;        /* 关联 SPI 句柄 */
    GPIO_TypeDef      *csPort;      /* 片选端口 */
    uint16_t           csPin;       /* 片选引脚 */
    uint32_t           maxClockHz;  /* 期望最大速率 (Hz) */
    uint8_t            spiMode;     /* SPI 模式：0 或 3 */
} ICM42688BusConfig_t;

static ICM42688BusConfig_t s_bus;

ICM42688_Config_t g_imuCfg = {
    .gyroRange = 0, // 0=2000dps, 1=1000, 2=500, 3=250
    .accRange  = 1, // 0=16g, 1=8g, 2=4g, 3=2g
    .odr       = 5  // 3=8kHz, 4=4kHz, 5=2kHz, 6=1kHz
};

/* ======================= 内部状态（唯一定义点） ======================= */
bool g_bUsedOfICM42688 = false;

static TImuData    s_lastImu      __FAST_BSS;          /* 最近一帧（直接作为原位滤波目标） */
static TRawImuData s_lastRawImu   __FAST_BSS;          /* 最近一帧原始 ADC 计数（消除栈分配与重复解包） */
static uint8_t     s_spiRxBuf[16] __FAST_BSS;          /* 静态对齐接收缓冲，避免写慢速栈 */
static uint64_t    s_lastStampUs  __FAST_BSS;          /* 最近一帧时标 */
static float       s_fGyroScale   __FAST_BSS = 0.0f;   /* 动态陀螺量纲换算因子 */
static float       s_fAccScale    __FAST_BSS = 0.0f;   /* 动态加计量纲换算因子 */

/* ======================= 底层原语（硬件 SPI, 软件 NSS） ======================= */
static void ICM42688_CS(bool bAssert)
{
    HAL_GPIO_WritePin(s_bus.csPort, s_bus.csPin, bAssert ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static uint8_t ICM42688_ReadReg(uint8_t reg)
{
    uint8_t addr = (uint8_t)(reg | ICM42688_SPI_READ);
    uint8_t val  = 0U;
    ICM42688_CS(true);
    HAL_SPI_Transmit(s_bus.hspi, &addr, 1U, ICM42688_SPI_TIMEOUT_MS);
    HAL_SPI_Receive(s_bus.hspi, &val, 1U, ICM42688_SPI_TIMEOUT_MS);
    ICM42688_CS(false);
    return val;
}

static void ICM42688_WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { (uint8_t)(reg & ~ICM42688_SPI_READ), val };
    ICM42688_CS(true);
    HAL_SPI_Transmit(s_bus.hspi, buf, 2U, ICM42688_SPI_TIMEOUT_MS);
    ICM42688_CS(false);
}

static bool ICM42688_BurstRead(uint8_t reg, uint8_t *pData, uint16_t len)
{
#ifdef ICM42688_TEST_TIME_STUB
    PERF_START();
#endif
    (void)len;
    SPI_HandleTypeDef *hspi = s_bus.hspi;
    uint8_t tx_addr = reg | ICM42688_SPI_READ;

    /* DWT 绝对死线：整笔事务只算一次，EOT 忙等超时即安全退出，防止硬件异常时死机。
     * 150us 充裕保护（与 ICM20602 一致），避免 A35 DDR 总线竞争误触发。 */
    const uint32_t timeoutCycles =
        (uint32_t)(((uint64_t)SystemCoreClock * 150U) / 1000000ULL);
    const uint32_t deadline = DWT->CYCCNT + timeoutCycles;

    ICM42688_CS(true);
    
    /* 1. 启动传输 */
    MODIFY_REG(hspi->Instance->CR2, SPI_CR2_TSIZE, 15);
    __HAL_SPI_ENABLE(hspi);
    SET_BIT(hspi->Instance->CR1, SPI_CR1_CSTART);

    /* 2. 压入 TX FIFO */
    *((__IO uint8_t *)&hspi->Instance->TXDR) = tx_addr; 
    for(int i = 0; i < 14; i++) {
        *((__IO uint8_t *)&hspi->Instance->TXDR) = 0x00; 
    }

    /* 3. 等待硬件发送完毕 (DWT 超时保护，防 EOT 永不置位导致死机) */
    while (__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_EOT) == 0U) {
        if (ImuDwtExpired(deadline)) {
            goto burst_timeout;
        }
    }

    /* 4. 必须在 Disable 之前把数据从 RX FIFO 捞出来 */
    volatile uint8_t dummy = *((__IO uint8_t *)&hspi->Instance->RXDR); 
    (void)dummy; // 丢弃第 1 字节回读的废数据
    
    for(int i = 0; i < 14; i++) {
        pData[i] = *((__IO uint8_t *)&hspi->Instance->RXDR); 
    }

    /* 5. 安全收尾 */
    __HAL_SPI_CLEAR_EOTFLAG(hspi);
    __HAL_SPI_CLEAR_TXTFFLAG(hspi);
    __HAL_SPI_DISABLE(hspi);

    ICM42688_CS(false);
#ifdef ICM42688_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM42688_BURSTREAD);
#endif
    return true;

burst_timeout:
    /* 超时安全收尾：清标志、关外设、拉高片选，返回失败 (调用方 ICM42688_ReadData 已处理 false 分支) */
    __HAL_SPI_CLEAR_EOTFLAG(hspi);
    __HAL_SPI_CLEAR_TXTFFLAG(hspi);
    __HAL_SPI_CLEAR_OVRFLAG(hspi);
    __HAL_SPI_DISABLE(hspi);
    ICM42688_CS(false);
#ifdef ICM42688_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM42688_BURSTREAD);
#endif
    return false;
}

static void ICM42688_EnsureBusConfig(void)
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
static inline int16_t ICM42688_Be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/* 原始字节流 → TRawImuData 原始 ADC 计数解包 (分区3 raw 上行与 HIL 换算共用) */
static inline void ICM42688_UnpackRaw(const uint8_t *raw, TRawImuData *pRaw)
{
    int16_t chipAcc[3];
    int16_t chipGyro[3];
    int16_t bodyAcc[3];
    int16_t bodyGyro[3];

    pRaw->rawTemp = ICM42688_Be16(&raw[0]);

    /* 先按芯片系解包，再统一对齐到机体系（对齐矩阵定于 AFC7BoardConfig.h） */
    chipAcc[0]  = ICM42688_Be16(&raw[2]);
    chipAcc[1]  = ICM42688_Be16(&raw[4]);
    chipAcc[2]  = ICM42688_Be16(&raw[6]);
    chipGyro[0] = ICM42688_Be16(&raw[8]);
    chipGyro[1] = ICM42688_Be16(&raw[10]);
    chipGyro[2] = ICM42688_Be16(&raw[12]);

    // 从芯片坐标系转换至飞控板机体系，避免后续滤波器/标定补偿误差
    ImuAlignRaw((const int8_t[3][3])ICM42688_ALIGN_MATRIX, chipAcc,  bodyAcc);
    ImuAlignRaw((const int8_t[3][3])ICM42688_ALIGN_MATRIX, chipGyro, bodyGyro);

    /* 逐元素写回 packed 结构体成员，避免取址引发非对齐指针告警 */
    pRaw->rawAcc[0]  = bodyAcc[0];
    pRaw->rawAcc[1]  = bodyAcc[1];
    pRaw->rawAcc[2]  = bodyAcc[2];
    pRaw->rawGyro[0] = bodyGyro[0];
    pRaw->rawGyro[1] = bodyGyro[1];
    pRaw->rawGyro[2] = bodyGyro[2];
    pRaw->u16Reserved = 0;
}

/* 原始字节流 → TRawImuData 原始 ADC 计数解包 (分区3 raw 上行与 HIL 换算共用) */
static inline void ICM42688_UnpackRaw_Fast(const uint8_t *raw, TRawImuData *pRaw)
{
    pRaw->rawTemp    = ICM42688_Be16(&raw[0]);

// 直接按飞控板机体系解包，消除 ImuAlignRaw 调用，提升解包速度
//  ICM42688芯片安装矩阵为：[0,-1,0; -1,0,0; 0,0,-1]，对应机体系为：Xb = -Yc, Yb = -Xc, Zb = -Zc
    pRaw->rawAcc[0]  = -ICM42688_Be16(&raw[4]);
    pRaw->rawAcc[1]  = -ICM42688_Be16(&raw[2]);
    pRaw->rawAcc[2]  = -ICM42688_Be16(&raw[6]);

    pRaw->rawGyro[0] = -ICM42688_Be16(&raw[10]);
    pRaw->rawGyro[1] = -ICM42688_Be16(&raw[8]);
    pRaw->rawGyro[2] = -ICM42688_Be16(&raw[12]);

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
void ICM42688_ConvertRawToFiltered(const TRawImuData *pRaw, TImuData *pImu)
{
    const float gyroScale = s_fGyroScale;
    const float accScale  = s_fAccScale;
    float gyro[3], acc[3];

    gyro[0] = MemsLowPassFilter(MEMS_IMU_42688, MEMS_SENSOR_GYRO, MEMS_AXIS_X, (float)pRaw->rawGyro[0]) * gyroScale;
    gyro[1] = MemsLowPassFilter(MEMS_IMU_42688, MEMS_SENSOR_GYRO, MEMS_AXIS_Y, (float)pRaw->rawGyro[1]) * gyroScale;
    gyro[2] = MemsLowPassFilter(MEMS_IMU_42688, MEMS_SENSOR_GYRO, MEMS_AXIS_Z, (float)pRaw->rawGyro[2]) * gyroScale;
    acc[0]  = MemsLowPassFilter(MEMS_IMU_42688, MEMS_SENSOR_ACC,  MEMS_AXIS_X, (float)pRaw->rawAcc[0]) * accScale;
    acc[1]  = MemsLowPassFilter(MEMS_IMU_42688, MEMS_SENSOR_ACC,  MEMS_AXIS_Y, (float)pRaw->rawAcc[1]) * accScale;
    acc[2]  = MemsLowPassFilter(MEMS_IMU_42688, MEMS_SENSOR_ACC,  MEMS_AXIS_Z, (float)pRaw->rawAcc[2]) * accScale;
    float temp = (float)pRaw->rawTemp * ICM42688_TEMP_SCALE + ICM42688_TEMP_OFFSET_C;

    memcpy(pImu->fGyro, gyro, sizeof(gyro));
    memcpy(pImu->fAcc,  acc,  sizeof(acc));
    memcpy(&pImu->fTemp, &temp, sizeof(temp));

    /* 标校补偿：滤波+量纲换算后、返回前，应用静态零偏/Scale + 解锁后陀螺动态零偏 */
    MemsImuCalibCompensate(MEMS_IMU_42688, pImu, pImu);
}

__attribute__((optimize("O2")))
void ICM42688_ConvertRawToFiltered_Fast(const TRawImuData *pRaw, TImuData *pImu)
{
    const float gyroScale = s_fGyroScale;
    const float accScale  = s_fAccScale;

    float gyroIn[3], accIn[3];

    float gyroOut[3], accOut[3];

    /* 原始ADC计数转float */
    gyroIn[0] = (float)pRaw->rawGyro[0];    gyroIn[1] = (float)pRaw->rawGyro[1];    gyroIn[2] = (float)pRaw->rawGyro[2];
    accIn[0] = (float)pRaw->rawAcc[0];    accIn[1] = (float)pRaw->rawAcc[1];    accIn[2] = (float)pRaw->rawAcc[2];

    /* 一次完成六轴PT2滤波 */
    MemsLowPassFilter6Axis( MEMS_IMU_42688, gyroIn, accIn, gyroOut, accOut);

    /* 滤波后的计数域结果转换为物理量 */
    gyroOut[0] *= gyroScale;    gyroOut[1] *= gyroScale;    gyroOut[2] *= gyroScale;
    accOut[0] *= accScale;    accOut[1] *= accScale;    accOut[2] *= accScale;

    const float temp = (float)pRaw->rawTemp * ICM42688_TEMP_SCALE +    ICM42688_TEMP_OFFSET_C;

    memcpy(pImu->fGyro, gyroOut, sizeof(gyroOut));    memcpy(pImu->fAcc, accOut, sizeof(accOut));    memcpy(&pImu->fTemp, &temp, sizeof(temp));

    /* 标校补偿：滤波+量纲换算后、返回前，应用静态零偏/Scale + 解锁后陀螺动态零偏 */
    MemsImuCalibCompensate(MEMS_IMU_42688, pImu, pImu);
}

/* 优化后的 ParseBurst：直接接收已解包的 s_lastRawImu，原位写入 s_lastImu，消除重复 UnpackRaw 和栈拷贝 */
static void ICM42688_ParseBurst_Fast(const TRawImuData *pRaw, TImuData *pImu)
{
#ifdef ICM42688_TEST_TIME_STUB
    PERF_START();
#endif
    ICM42688_ConvertRawToFiltered_Fast(pRaw, pImu);
#ifdef ICM42688_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM42688_PARSEBURST);
#endif
}

/* 优化后的 PushRawToShm：直接使用已解包的 s_lastRawImu，不再重复调用 UnpackRaw */
static void ICM42688_PushRawToShm_Fast(const TRawImuData *pRaw, uint64_t stampUs)
{
#ifdef ICM42688_TEST_TIME_STUB
    PERF_START();
#endif
    SHMWriteData((volatile void *)&gp_AFC7ShmMap->sensPart.sICM42688.data,
                 (const void *)pRaw,
                 sizeof(TRawImuData),
                 stampUs);
#ifdef ICM42688_TEST_TIME_STUB
    PERF_END(PERF_IDX_ICM42688_PUSHRAWTOSHM);
#endif
}

/* ======================= 公开接口 ======================= */
bool initICM42688(const ICM42688_Config_t *config)
{
    g_bUsedOfICM42688 = false;
    s_hasICM42688ValidSample = false;

    /* 1. 总线静态绑定 */
    s_bus.hspi       = &ICM42688_SPI_INSTANCE;
    s_bus.csPort     = ICM42688_CS_PORT;
    s_bus.csPin      = ICM42688_CS_PIN;
    s_bus.maxClockHz = ICM42688_MaxClockHz;
    s_bus.spiMode    = ICM42688_spiMode;

    ICM42688_EnsureBusConfig();

    ICM42688_CS(false);
    HAL_Delay(10U);

    if (ICM42688_ReadReg(ICM42688_REG_WHO_AM_I) != ICM42688_WHOAMI_VALUE) {
        return false;
    }

    /* 软复位 */
    ICM42688_WriteReg(ICM42688_REG_DEVICE_CONFIG, 0x01U);
    HAL_Delay(100U);
    ICM42688_WriteReg(ICM42688_REG_DEVICE_CONFIG, 0x00U);
    HAL_Delay(50U);

    /* 2. 动态参数生成 */
    uint8_t gyroFsrReg = 0;
    uint8_t accFsrReg  = 1;
    uint8_t odrReg     = 5;

    if (config != NULL) {
        gyroFsrReg = config->gyroRange & 0x07;
        accFsrReg  = config->accRange & 0x07;
        odrReg     = config->odr & 0x0F;
    }

    float gyroDps = 2000.0f / (float)(1 << gyroFsrReg); 
    s_fGyroScale  = (gyroDps * ICM42688_DEG2RAD) / 32768.0f;
    
    float accG    = 16.0f / (float)(1 << accFsrReg); 
    s_fAccScale   = (accG * ICM42688_GRAVITY_MSS) / 32768.0f;

    /* 3. 写入寄存器 */
    uint8_t gyroCfgVal = (gyroFsrReg << 5) | odrReg;
    uint8_t accCfgVal  = (accFsrReg  << 5) | odrReg;

    ICM42688_WriteReg(ICM42688_REG_PWR_MGMT0,      0x0FU);
    ICM42688_WriteReg(ICM42688_REG_GYRO_CONFIG0,   gyroCfgVal); 
    ICM42688_WriteReg(ICM42688_REG_ACCEL_CONFIG0,  accCfgVal);  
    ICM42688_WriteReg(ICM42688_REG_GYRO_CONFIG1,   0x1AU);
    ICM42688_WriteReg(ICM42688_REG_ACCEL_CONFIG1,  0x72U);

    g_bUsedOfICM42688 = true;
    return true;
}

bool ICM42688_ReadData(void)
{
    if (!g_bUsedOfICM42688)
    {
        return false;
    }

    /*
     * 1. SPI 突发读取。
     * 失败时立即返回，不允许解析旧缓冲区。
     */
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    uint8_t prevRaw[ICM42688_BURST_LEN];
    memcpy(prevRaw, s_spiRxBuf, ICM42688_BURST_LEN);   /* 存上一帧原始字节，供停滞检测 */
#endif
    if (!ICM42688_BurstRead(ICM42688_REG_TEMP_DATA1_UI, s_spiRxBuf, ICM42688_BURST_LEN))
    {
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
        obs_corr[OBS_IDX_42688_READ_FAIL]++;
#endif
        return false;
    }
#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    /* 相邻帧原始 SPI 字节完全一致 = 数据停滞（底层读取故障），应≈0 */
    if (memcmp(prevRaw, s_spiRxBuf, ICM42688_BURST_LEN) == 0) {
        obs_corr[OBS_IDX_42688_STALL_CNT]++;
    }
#endif

    const uint64_t stampUs = GetM33StampTimeUs();

    /*
     * 2. 原始数据只解包一次。
     */
    ICM42688_UnpackRaw_Fast(s_spiRxBuf, &s_lastRawImu);

    s_lastRawImu.u64TimeSampleUs = stampUs;

    /*
     * 3. 转换及滤波。
     *
     * 先完成本地数据更新，再执行 SHM 上传，
     * 避免 SHM 写入时间增加本地滤波链延迟。
     */
    ICM42688_ParseBurst_Fast( &s_lastRawImu,  &s_lastImu);

    s_lastImu.u64TimeSampleUs = stampUs;
    s_lastStampUs = stampUs;

    /*
     * 4. 标记至少存在一帧成功读取的数据。
     */
    s_hasICM42688ValidSample = true;

    /*
     * 5. 保留当前分区3原始数据上传机制。
     * 后续可进一步移至后台任务。
     */
    ICM42688_PushRawToShm_Fast( &s_lastRawImu,   stampUs);

#if defined(AFC7_DIAG_CORRECTNESS_OBS) && defined(AFC7_OBS_IMU_ARB)
    obs_corr[OBS_IDX_42688_READ_OK]++;
#endif
    return true;
}

double getICM42688Data(uint8_t iChannel)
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

const TImuData *ICM42688_GetLastData(void)
{
    if (!g_bUsedOfICM42688 || !s_hasICM42688ValidSample)
    {
        return NULL;
    }

    return &s_lastImu;
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/