/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： MS5525.c
 * 描    述 ： AFC-7 空速计 MS5525（I2C 压差传感器）驱动 —— 非阻塞状态机实现。
 *            数据语义自 AFC-6 保留（差压 Pa / 温度 ℃，温补公式对照芯片手册 + PX4），
 *            核心由「阻塞单次读 + 软件位带 I2C + HAL_Delay」改造为「硬件 I2C + 状态机」。
 * 版    本 ： V1.01.261204
 *****************************************************************************/
#include "MS5525.h"
#include "i2c.h"             /* hi2c2（MS5525_I2C_INSTANCE 句柄） */
#include <string.h>

/* MS5525 命令字（命令模式：先写命令字节，再读结果，非寄存器模式） */
#define MS5525_CMD_RESET          0x1E
#define MS5525_CMD_ADC_READ       0x00
#define MS5525_CMD_PROM_START     0xA0
#define MS5525_CMD_CONVERT_PRES   0x44
#define MS5525_CMD_CONVERT_TEMP   0x54

/* Q 系数矩阵（5525DSO-pp001DS，Pmin=-1 psi, Pmax=+1 psi） */
#define MS5525_Q1  15
#define MS5525_Q2  17
#define MS5525_Q3  7
#define MS5525_Q4  5
#define MS5525_Q5  7
#define MS5525_Q6  21
#define PSI_TO_PA  6894.757f

/* 非阻塞状态机：MS5525_Update() 每次只推进一个状态（一次 I2C 事务）即返回。
 * 「转换完成等待(~1~2ms)」由调用方固定轮询周期（50Hz→20ms）自然跨越，驱动内零阻塞。 */
typedef enum {
    MS5525_ST_RESET,        /* 发 RESET */
    MS5525_ST_PROM_CMD,     /* 发 PROM 读命令（promIdx） */
    MS5525_ST_PROM_RD,      /* 读 PROM[promIdx] 2B */
    MS5525_ST_D1_START,     /* 发 CONVERT_PRES */
    MS5525_ST_D1_CMD,       /* 发 ADC_READ */
    MS5525_ST_D1_RD,        /* 读 D1 3B */
    MS5525_ST_D2_START,     /* 发 CONVERT_TEMP */
    MS5525_ST_D2_CMD,       /* 发 ADC_READ */
    MS5525_ST_D2_RD,        /* 读 D2 3B + 温补计算 */
} MS5525State_t;

static MS5525State_t s_state = MS5525_ST_RESET;
static uint8_t  s_promIdx = 0;
static uint16_t s_prom[8] = {0};
static uint32_t s_D1 = 0, s_D2 = 0;
static bool     s_newData = false;
static TAirspeedData s_data;

/* 写命令字节（命令模式） */
static bool ms5525_write_cmd(uint8_t cmd)
{
    return HAL_I2C_Master_Transmit(&MS5525_I2C_INSTANCE,
                                   (uint16_t)(MS5525_I2C_ADDR << 1),
                                   &cmd, 1U, MS5525_I2C_TIMEOUT_MS) == HAL_OK;
}

/* 读 len 字节结果 */
static bool ms5525_read(uint8_t *buf, uint8_t len)
{
    return HAL_I2C_Master_Receive(&MS5525_I2C_INSTANCE,
                                  (uint16_t)(MS5525_I2C_ADDR << 1),
                                  buf, len, MS5525_I2C_TIMEOUT_MS) == HAL_OK;
}

/* PROM CRC4（PX4 同源） */
static uint16_t prom_crc4(uint16_t n_prom[8])
{
    uint16_t n_rem = 0x00;
    const uint16_t crc_read = n_prom[7];
    n_prom[7] = (uint16_t)(0xFF00U & n_prom[7]);
    for (int cnt = 0; cnt < 16; cnt++) {
        n_rem ^= (cnt % 2 == 1) ? (uint16_t)(n_prom[cnt >> 1] & 0x00FFU)
                                : (uint16_t)(n_prom[cnt >> 1] >> 8);
        for (uint8_t n_bit = 8; n_bit > 0; n_bit--) {
            n_rem = (n_rem & 0x8000U) ? (uint16_t)((n_rem << 1) ^ 0x3000U)
                                      : (uint16_t)(n_rem << 1);
        }
    }
    n_rem = (uint16_t)(0x000FU & (n_rem >> 12));
    n_prom[7] = crc_read;
    return (uint16_t)(n_rem ^ 0x00U);
}

void initMS5525(void)
{
    s_state   = MS5525_ST_RESET;
    s_promIdx = 0;
    s_newData = false;
    memset(&s_data, 0, sizeof(s_data));
}

void MS5525_Update(void)
{
    uint8_t buf[3];
    switch (s_state) {
    case MS5525_ST_RESET:
        if (ms5525_write_cmd(MS5525_CMD_RESET)) { s_state = MS5525_ST_PROM_CMD; s_promIdx = 0; }
        break;

    case MS5525_ST_PROM_CMD:
        if (ms5525_write_cmd((uint8_t)(MS5525_CMD_PROM_START + s_promIdx * 2U))) {
            s_state = MS5525_ST_PROM_RD;
        }
        break;

    case MS5525_ST_PROM_RD:
        if (ms5525_read(buf, 2U)) {
            s_prom[s_promIdx] = (uint16_t)((buf[0] << 8) | buf[1]);
            if (++s_promIdx >= 8U) {
                /* PROM 读完：CRC 校验，通过才进入转换；否则重读 PROM */
                s_state = (prom_crc4(s_prom) == (s_prom[7] & 0x000FU)) ? MS5525_ST_D1_START : MS5525_ST_PROM_CMD;
                s_promIdx = 0;
            } else {
                s_state = MS5525_ST_PROM_CMD;
            }
        }
        break;

    case MS5525_ST_D1_START:
        if (ms5525_write_cmd(MS5525_CMD_CONVERT_PRES)) s_state = MS5525_ST_D1_CMD;
        break;

    case MS5525_ST_D1_CMD:
        if (ms5525_write_cmd(MS5525_CMD_ADC_READ)) s_state = MS5525_ST_D1_RD;
        break;

    case MS5525_ST_D1_RD:
        if (ms5525_read(buf, 3U)) {
            s_D1 = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
            s_state = MS5525_ST_D2_START;
        }
        break;

    case MS5525_ST_D2_START:
        if (ms5525_write_cmd(MS5525_CMD_CONVERT_TEMP)) s_state = MS5525_ST_D2_CMD;
        break;

    case MS5525_ST_D2_CMD:
        if (ms5525_write_cmd(MS5525_CMD_ADC_READ)) s_state = MS5525_ST_D2_RD;
        break;

    case MS5525_ST_D2_RD:
        if (ms5525_read(buf, 3U)) {
            s_D2 = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
            /* 温补（公式对照芯片手册 + PX4） */
            const int64_t Tref = (int64_t)s_prom[5] * (1LL << MS5525_Q5);
            const int64_t dT   = (int64_t)s_D2 - Tref;
            const int64_t TEMP = 2000 + (dT * (int64_t)s_prom[6]) / (1LL << MS5525_Q6);
            const int64_t OFF  = (int64_t)s_prom[2] * (1LL << MS5525_Q2) + ((int64_t)s_prom[4] * dT) / (1LL << MS5525_Q4);
            const int64_t SENS = (int64_t)s_prom[1] * (1LL << MS5525_Q1) + ((int64_t)s_prom[3] * dT) / (1LL << MS5525_Q3);
            const int64_t P    = ((int64_t)s_D1 * SENS / (1LL << 21) - OFF) / (1LL << 15);

            s_data.fDifP     = (float)P * 0.0001f * PSI_TO_PA;   /* psi → Pa */
            s_data.fTemp     = (float)TEMP * 0.01f;              /* ℃ */
            s_data.fAirSpeed = 0.0f;                             /* 空速换算待标定接入 */
            s_newData = true;
            s_state = MS5525_ST_D1_START;   /* 下一轮：重新起 D1（复用已读 PROM） */
        }
        break;

    default:
        s_state = MS5525_ST_RESET;
        break;
    }
}

bool MS5525_GetData(TAirspeedData *pOut)
{
    if (pOut == NULL) return false;
    if (!s_newData)  return false;
    *pOut = s_data;
    s_newData = false;   /* 消费后清标志，下一轮完成再置 */
    return true;
}
