/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： IST8310.c
 * 描    述 ： AFC-7 磁力计 IST8310 驱动实现
 *            寄存器序列严格对齐 AFC-6 成熟量产代码（与 PX4/Betaflight 同源）；
 *            STM32 HAL 硬件 I2C (hi2c2) 单次测量模式；
 *            芯片系→机体系对齐走 AFC7BoardConfig.h 的 IST8310_ALIGN_MATRIX，
 *            量纲换算后经 SHMWriteData 无锁推入分区3 sensPart.sIST8310。
 *****************************************************************************/
#include "IST8310.h"

#include "i2c.h"             /* hi2c2 —— I2C2 句柄 */
#include "AFC7BoardConfig.h" /* IST8310_I2C_INSTANCE / IST8310_I2C_ADDR / IST8310_ALIGN_MATRIX + ImuAlignRaw */
#include "AFCSHMComm.h"      /* gp_AFC7ShmMap + SHMWriteData */
#include <math.h>            /* atan2f */

/* 定义于 AFCTask.c：DWT 周期计数器合成的微秒级硬时标 */
extern uint64_t GetM33StampTimeUs(void);

/* ======================= 芯片常量 ======================= */
#define IST8310_WHOAMI_VALUE        0x10U

/* 寄存器（IST8310 数据手册） */
#define IST8310_REG_WIA            0x00U   /* Who am I */
#define IST8310_REG_DATAX          0x03U   /* X 轴低字节，XYZ 连续 6 字节 (小端) */
#define IST8310_REG_CNTRL1         0x0AU   /* 控制寄存器1：操作模式 (0x01 = 单次测量) */
#define IST8310_REG_AVGCNTL        0x41U   /* 均值控制 */
#define IST8310_REG_PDCNTL         0x42U   /* 传感器选择/脉冲模式 */

/* 量纲换算系数 (uT/LSB) —— 沿用 AFC-6 成熟量产标定值。
 * 注：IST8310 数据手册标称 0.3uT/LSB (3mG, 14bit)，AFC-6 实测标定后取下列值。 */
#define IST8310_MAG_XY_SCALE       0.1953125f
#define IST8310_MAG_Z_SCALE        0.30517558125f

/* 航向角量纲 (rad → deg) */
#define IST8310_RAD_TO_DEG         (180.0f / 3.14159265358979f)

/* ======================= 内部状态（唯一定义点） ======================= */
bool g_bUsedOfIST8310 = false;

static TMagData    s_lastMag;               /* 最近一帧 (机体系, uT) */
static uint64_t    s_lastStampUs = 0ULL;    /* 最近一帧时标 */
static bool        s_hasValidSample = false;

/* ======================= 底层原语（硬件 I2C, 短超时） ======================= */
static bool IST8310_ReadRegs(uint8_t reg, uint8_t *pData, uint16_t len)
{
    return HAL_I2C_Mem_Read(&IST8310_I2C_INSTANCE,
                            (uint16_t)(IST8310_I2C_ADDR << 1),
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            pData, len,
                            IST8310_I2C_TIMEOUT_MS) == HAL_OK;
}

static bool IST8310_ReadReg(uint8_t reg, uint8_t *pVal)
{
    return IST8310_ReadRegs(reg, pVal, 1U);
}

static bool IST8310_WriteReg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&IST8310_I2C_INSTANCE,
                             (uint16_t)(IST8310_I2C_ADDR << 1),
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &val, 1U,
                             IST8310_I2C_TIMEOUT_MS) == HAL_OK;
}

/* ======================= 数据解析 ======================= */
/* IST8310 为小端输出：X = buf[0] | buf[1]<<8 */
static inline int16_t IST8310_Le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

  /* 临时调试：捕获 I2C2 失败原因，验证完删除 */
  volatile uint32_t obs_i2c[4];
  
/* ======================= 公开接口 ======================= */
bool initIST8310(void)
{
    uint8_t wia = 0U;
    g_bUsedOfIST8310 = false;
    s_hasValidSample = false;

    HAL_Delay(10U);

// // 1. 上电后，芯片需要 1ms 才能响应 I2C，连续读几次寄存器，确保示波器能够观察到 I2C 波形，确认芯片已经上电。
//     for (;;) {
//         (void)IST8310_ReadReg(IST8310_REG_WIA, &wia);
//         HAL_Delay(1U);
//     }

    /* 上电自检：WHO_AM_I == 0x10 */
    if (!IST8310_ReadReg(IST8310_REG_WIA, &wia) || wia != IST8310_WHOAMI_VALUE) {
      obs_i2c[0] = hi2c2.ErrorCode;            /* HAL_I2C_ERROR_* */
      obs_i2c[1] = hi2c2.Instance->ISR;        /* 原始状态寄存器 */
      obs_i2c[2] = HAL_GetTick();              /* 确认 uwTick 在走 */
      obs_i2c[3] = (uint32_t)wia;
      (void)obs_i2c;
      return false;
    }

    /* 寄存器配置（严格对齐 AFC-6 / PX4）：
     *   AVGCNTL = 0x24  均值控制
     *   PDCNTL  = 0xC0  脉冲模式
     *   CNTRL1  = 0x01  单次测量模式 */
    (void)IST8310_WriteReg(IST8310_REG_AVGCNTL, 0x24U);
    (void)IST8310_WriteReg(IST8310_REG_PDCNTL,  0xC0U);
    (void)IST8310_WriteReg(IST8310_REG_CNTRL1,  0x01U);

    g_bUsedOfIST8310 = true;
    return true;
}

bool IST8310_ReadData(void)
{
    if (!g_bUsedOfIST8310) {
        return false;
    }

    /* 1. 突发读 XYZ 共 6 字节 */
    uint8_t buf[6];
    if (!IST8310_ReadRegs(IST8310_REG_DATAX, buf, 6U)) {
        return false;
    }

    /* 2. 芯片系解包 */
    int16_t chip[3];
    chip[0] = IST8310_Le16(&buf[0]);
    chip[1] = IST8310_Le16(&buf[2]);
    chip[2] = IST8310_Le16(&buf[4]);

    /* 3. 芯片系 → 机体系对齐 (IST8310_ALIGN_MATRIX，det=-1 左手系镜像) */
    int16_t body[3];
    ImuAlignRaw((const int8_t[3][3])IST8310_ALIGN_MATRIX, chip, body);
    BoardToBodyRotateRaw(g_u8BoardToBodyRotation, body, body);   /* 飞控板系 → 无人机机体系 */

    const uint64_t stampUs = GetM33StampTimeUs();

    /* 4. 量纲换算 → TMagData (机体系, uT) */
    s_lastMag.u64TimeSampleUs = stampUs;
    s_lastMag.fMag.x = (float)body[0] * IST8310_MAG_XY_SCALE;
    s_lastMag.fMag.y = (float)body[1] * IST8310_MAG_XY_SCALE;
    s_lastMag.fMag.z = (float)body[2] * IST8310_MAG_Z_SCALE;
    s_lastMag.fTemp    = 0.0f;   /* IST8310 无温度输出 */

    if ((body[0] != 0) || (body[1] != 0)) {
        s_lastMag.fHeadDeg = -atan2f((float)body[1], (float)body[0]) * IST8310_RAD_TO_DEG;
    }

    s_hasValidSample = true;
    s_lastStampUs    = stampUs;

    /* 5. 推入 SHM 分区3 (TMagData) */
    SHMWriteData((volatile void *)&gp_AFC7ShmMap->sensPart.sIST8310.data,
                 (const void *)&s_lastMag,
                 sizeof(TMagData),
                 stampUs);

    /* 6. 重新触发单次测量，为下一帧采样准备 */
    (void)IST8310_WriteReg(IST8310_REG_CNTRL1, 0x01U);

    return true;
}

double getIST8310Data(uint8_t iChannel)
{
    double fVal = 0.0;

    switch (iChannel) {
        case 0:  fVal = (double)s_lastStampUs;        break;
        case 1:  fVal = (double)s_lastMag.fMag.x;     break;
        case 2:  fVal = (double)s_lastMag.fMag.y;     break;
        case 3:  fVal = (double)s_lastMag.fMag.z;     break;
        case 4:  fVal = (double)s_lastMag.fHeadDeg;   break;
        default: fVal = 0.0;                          break;
    }
    return fVal;
}

const TMagData *IST8310_GetLastData(void)
{
    if (!g_bUsedOfIST8310 || !s_hasValidSample) {
        return NULL;
    }
    return &s_lastMag;
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
