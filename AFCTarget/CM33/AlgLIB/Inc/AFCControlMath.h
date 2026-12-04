/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCControlMath.h
 * 描    述 ： AFC-7 角速度闭环控制 — 纯数学工具（无 HAL / 无动态分配）
 * 版    本 ： V1.00.261026
 *****************************************************************************/
#ifndef __AFC_CONTROL_MATH_H__
#define __AFC_CONTROL_MATH_H__

#include <stdint.h>
#include <stdbool.h>
#include "AFCRateCtrlTypes.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 饱和（clamp） */
float AfcClampf(float v, float lo, float hi);

/* 非有限值检测（NaN/Inf），无 <math.h> 依赖，适配极速中断 */
bool  AfcIsFinitef(float v);

/* 三轴向量逐元是否全有限 */
bool  AfcVec3IsFinite(const float v[3]);

/* 非有限向量安全归零（返回 true 表示发生了改写） */
bool  AfcVec3Sanitize(float v[3]);

/* 4x4 方阵求逆（控制效能矩阵残差回算用，quad 专用）。
 * 返回 true 表示成功且行列式非零；false 表示奇异。 */
bool  AfcMat4Invert(const float m[4][4], float inv[4][4]);

/* 4x4 方阵 x 4 维列向量（y = M·x，行主序） */
void  AfcMat4MulVec(const float m[4][4], const float x[4], float y[4]);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_CONTROL_MATH_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
