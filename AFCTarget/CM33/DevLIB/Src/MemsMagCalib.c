/******************** (C) COPYRIGHT 2026 ACG Tech Co. *************************
 * 文 件 名 ： MemsMagCalib.c
 * 描    述 ： AFC-7 磁力计标定补偿工具库实现
 *           —— 纯数学计算，无动态内存，无硬件 / SHM 依赖。
 *             缺省（Init 后）为单位阵 + 零偏 0，等价原始输出。
 *****************************************************************************/
#include "MemsMagCalib.h"
#include "MemsImuCalib.h"   /* MemsCompensate3Axis —— 通用三轴补偿 */
#include <string.h>

/* 模块级补偿上下文（.bss 上电零初始化；MemsMagCalibInit 置单位阵，SHM 重载函数注入参数） */
static float s_magBias[3];
static float s_magScale[9];

void MemsMagCalibInit(void)
{
    memset(s_magBias, 0, sizeof(s_magBias));
    memset(s_magScale, 0, sizeof(s_magScale));
    s_magScale[0] = 1.0f;
    s_magScale[4] = 1.0f;
    s_magScale[8] = 1.0f;
}

void MemsMagCalibSetCalib(const TMagCalib *pCalib)
{
    if (pCalib == NULL) {
        return;
    }
    memcpy(s_magBias, pCalib->fMagBias, sizeof(s_magBias));
    memcpy(s_magScale, pCalib->fMagScale, sizeof(s_magScale));
}

void MemsMagCalibApply(const float raw[3], float out[3])
{
    /* 复用通用三轴补偿：out = M · (raw - bias)。
     * s_magScale 已由 Init 置单位阵，未标定时等价 out = raw。 */
    MemsCompensate3Axis(raw, s_magBias, s_magScale, out);
}

/************************ (C) COPYRIGHT ACG Tech Co. *****END OF FILE****/
