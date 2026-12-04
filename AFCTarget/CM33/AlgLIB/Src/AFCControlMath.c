/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCControlMath.c
 * 描    述 ： AFC-7 角速度闭环控制 — 纯数学工具实现
 * 版    本 ： V1.00.261026
 *****************************************************************************/
#include "AFCControlMath.h"

float AfcClampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/* 非有限值检测：利用 IEEE754 浮点位域判断，避免依赖 <math.h> 的 isfinite
 * （在极速中断内避免库函数调用与可能的软浮点路径）。 */
bool AfcIsFinitef(float v)
{
    /* 单精度：指数域全 1 即 NaN/Inf。*/
    uint32_t u;
    /* 经 union 位域安全拆解，避免严格别名问题 */
    union { float f; uint32_t u; } cvt;
    cvt.f = v;
    u = cvt.u;
    return ((u & 0x7F800000U) != 0x7F800000U);
}

bool AfcVec3IsFinite(const float v[3])
{
    return AfcIsFinitef(v[0]) && AfcIsFinitef(v[1]) && AfcIsFinitef(v[2]);
}

bool AfcVec3Sanitize(float v[3])
{
    bool changed = false;
    int i;
    for (i = 0; i < 3; ++i) {
        if (!AfcIsFinitef(v[i])) {
            v[i] = 0.0f;
            changed = true;
        }
    }
    return changed;
}

/* 4x4 行主序方阵求逆：伴随矩阵 / 行列式法。
 * 仅用于四旋翼效能矩阵残差回算（4x4 满秩），规模固定，确定性、无动态分配。 */
bool AfcMat4Invert(const float m[4][4], float inv[4][4])
{
    /* 展开的 4x4 行列式（拉普拉斯展开第一行） */
    float det;
    float s[6], c[6];
    float adj[4][4];
    int i, j;

    /* 子式乘积（经典 4x4 行列式分块） */
    s[0] = m[0][0]*m[1][1] - m[1][0]*m[0][1];
    s[1] = m[0][0]*m[1][2] - m[1][0]*m[0][2];
    s[2] = m[0][0]*m[1][3] - m[1][0]*m[0][3];
    s[3] = m[0][1]*m[1][2] - m[1][1]*m[0][2];
    s[4] = m[0][1]*m[1][3] - m[1][1]*m[0][3];
    s[5] = m[0][2]*m[1][3] - m[1][2]*m[0][3];

    c[0] = m[2][0]*m[3][1] - m[3][0]*m[2][1];
    c[1] = m[2][0]*m[3][2] - m[3][0]*m[2][2];
    c[2] = m[2][0]*m[3][3] - m[3][0]*m[2][3];
    c[3] = m[2][1]*m[3][2] - m[3][1]*m[2][2];
    c[4] = m[2][1]*m[3][3] - m[3][1]*m[2][3];
    c[5] = m[2][2]*m[3][3] - m[3][2]*m[2][3];

    det = s[0]*c[5] - s[1]*c[4] + s[2]*c[3] + s[3]*c[2] - s[4]*c[1] + s[5]*c[0];
    if (!AfcIsFinitef(det) || det == 0.0f) {
        return false;  /* 奇异/非有限 */
    }

    /* 伴随矩阵（余子式转置） */
    adj[0][0] =  (m[1][1]*c[5] - m[1][2]*c[4] + m[1][3]*c[3]);
    adj[0][1] = -(m[0][1]*c[5] - m[0][2]*c[4] + m[0][3]*c[3]);
    adj[0][2] =  (m[3][1]*s[5] - m[3][2]*s[4] + m[3][3]*s[3]);
    adj[0][3] = -(m[2][1]*s[5] - m[2][2]*s[4] + m[2][3]*s[3]);

    adj[1][0] = -(m[1][0]*c[5] - m[1][2]*c[2] + m[1][3]*c[1]);
    adj[1][1] =  (m[0][0]*c[5] - m[0][2]*c[2] + m[0][3]*c[1]);
    adj[1][2] = -(m[3][0]*s[5] - m[3][2]*s[2] + m[3][3]*s[1]);
    adj[1][3] =  (m[2][0]*s[5] - m[2][2]*s[2] + m[2][3]*s[1]);

    adj[2][0] =  (m[1][0]*c[4] - m[1][1]*c[2] + m[1][3]*c[0]);
    adj[2][1] = -(m[0][0]*c[4] - m[0][1]*c[2] + m[0][3]*c[0]);
    adj[2][2] =  (m[3][0]*s[4] - m[3][1]*s[2] + m[3][3]*s[0]);
    adj[2][3] = -(m[2][0]*s[4] - m[2][1]*s[2] + m[2][3]*s[0]);

    adj[3][0] = -(m[1][0]*c[3] - m[1][1]*c[1] + m[1][2]*c[0]);
    adj[3][1] =  (m[0][0]*c[3] - m[0][1]*c[1] + m[0][2]*c[0]);
    adj[3][2] = -(m[3][0]*s[3] - m[3][1]*s[1] + m[3][2]*s[0]);
    adj[3][3] =  (m[2][0]*s[3] - m[2][1]*s[1] + m[2][2]*s[0]);

    {
        float invDet = 1.0f / det;
        for (i = 0; i < 4; ++i) {
            for (j = 0; j < 4; ++j) {
                inv[i][j] = adj[i][j] * invDet;
            }
        }
    }
    return true;
}

void AfcMat4MulVec(const float m[4][4], const float x[4], float y[4])
{
    int r;
    for (r = 0; r < 4; ++r) {
        y[r] = m[r][0]*x[0] + m[r][1]*x[1] + m[r][2]*x[2] + m[r][3]*x[3];
    }
}
