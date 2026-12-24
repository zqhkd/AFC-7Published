#ifndef __AFC7_BOARD_DEFAULTS_H__
#define __AFC7_BOARD_DEFAULTS_H__

#include <string.h>
#include "AFCSHMTypes.h"

/* =========================================================================
 * AFC-7 板级默认配置（M33 无 SHM / A35 未启动时的兜底配置，A35/M33 共用单一真源）
 *
 * 【设计准则】M33 上电先加载本板级默认配置（逻辑正确、可直接飞，仅允许精度偏差），
 * 再读 SHM；A35 启动并推送有效配置后覆盖默认。默认值须与 A35 afc7Config.json 缺省一致。
 * 换飞控板只改本文件（及板级物理反向叠加处），不改代码逻辑。
 * ========================================================================= */

/* 机架电机默认配置：M1~M4 DShot300(物理通道0~3)、M5~M8 未使用 DShot300(4~7)、
 * S1~S4 自定义 PWM 舵机 50Hz 1000~2000us(8~11)。u8MotorCount 恒为 12。 */
static inline void Afc7MotorCfgBoardDefaults(TSHMMotorCfg *pCfg)
{
    if (pCfg == NULL) {
        return;
    }
    memset(pCfg, 0, sizeof(*pCfg));
    pCfg->u32Version   = 1U;
    pCfg->u8MotorCount = AFC7_MOTOR_NUM_MAX;   /* 板级固定 12 路 PWM，恒为 12 */

    for (uint8_t i = 0; i < 4U; i++) {
        pCfg->motor[i].u8PhysCh = i;
        pCfg->motor[i].u8Proto  = AFC_MOTOR_DSHOT300;
        pCfg->motor[i].u8Motor  = (uint8_t)(i + 1U);   /* M1~M4 */
    }
    for (uint8_t i = 4U; i < 8U; i++) {
        pCfg->motor[i].u8PhysCh = i;
        pCfg->motor[i].u8Proto  = AFC_MOTOR_DSHOT300;
        pCfg->motor[i].u8Motor  = AFC7_CH_UNUSED;      /* 未使用 */
    }
    for (uint8_t i = 8U; i < 12U; i++) {
        pCfg->motor[i].u8PhysCh  = i;
        pCfg->motor[i].u8Proto   = AFC_SERVO_PWM_CUSTOM;
        pCfg->motor[i].u16MinUs  = 1000U;
        pCfg->motor[i].u16MaxUs  = 2000U;
        pCfg->motor[i].u16FreqHz = 50U;                /* 50Hz 刷新 */
        pCfg->motor[i].u8Motor   = (uint8_t)(AFC7_CH_SERVO_MIN + (i - 8U));   /* S1~S4 = 9~12 */
    }
}

/* RC 通道标校默认：恒等(min=1000/trim=1500/max=2000/dz=0/rev=0)。
 * 板级物理反向(如 pitch)由 M33 侧 RcLoadBoardDefaultCalib 在此恒等基础上再叠加；
 * A35 侧 JSON 缺省为纯恒等。 */
static inline void Afc7RcCalibBoardDefaults(TRcCalib *pCalib)
{
    if (pCalib == NULL) {
        return;
    }
    memset(pCalib, 0, sizeof(*pCalib));
    for (uint8_t i = 0; i < 8U; i++) {
        pCalib->ch[i].u16MinUs   = AFC7_RC_MIN_US;    /* 1000 */
        pCalib->ch[i].u16TrimUs  = AFC7_RC_MID_US;    /* 1500 */
        pCalib->ch[i].u16MaxUs   = AFC7_RC_MAX_US;    /* 2000 */
        pCalib->ch[i].u16DzUs    = 0U;
        pCalib->ch[i].u8Reversed = 0U;
    }
}

#endif /* __AFC7_BOARD_DEFAULTS_H__ */
