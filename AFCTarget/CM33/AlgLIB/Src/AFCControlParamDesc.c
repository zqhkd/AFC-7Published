/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCControlParamDesc.c
 * 描    述 ： AFC-7 M33 侧控制参数描述表（名字 → 偏移/默认值） + 启动写描述区
 * 版    本 ： V1.00.261103
 *
 * 设计目标：本文件是「控制参数描述表」的【唯一真源】，随 M33 一起重编。
 *   MBD 二次开发更新 Common/AFCControlParam.h 后，同步更新本表（offsetof +
 *   默认值），重编 M33 即可；A35 侧不重编、只读分区 12 描述区，实现彻底解耦。
 *
 * 铁    律：
 *   - offset 用 offsetof(TAfcCtrlParamShm, ...) 编译期求得，随头文件一起更新；
 *   - 默认值须与 AfcRateStabLayerInit / AfcMotionCtrlLayerInit 的缺省一致；
 *   - 参数名（name）须与 A35 历史版本 QGC 展示名一致（当前保留 AFC_ 前缀）。
 *****************************************************************************/
#include "AFCControlParamDesc.h"   /* Common: TAfcCtrlParamDesc / TSvmCtrlParamDesc / 常量 */
#include "AFCControlParam.h"       /* AlgLIB: TAfcCtrlParamShm / TAfcRateStabParam / TAfcMotionCtrlParam（M33 专用） */
#include "AFCSHMComm.h"            /* DevLIB: gp_AFC7ShmMap + SHMWriteData */
#include <stddef.h>                /* offsetof */
#include <string.h>                /* memset / memcpy */

/* 结构体增长守卫（从 Common/AFCSHMPartition.h 迁入：控制结构体只归 M33，故校验放 M33 侧）。
 * AFC_STATIC_ASSERT 定义于 AFCSHMTypes.h，经 AFCSHMComm.h → AFCSHMPartition.h 间接引入。 */
AFC_STATIC_ASSERT(sizeof(TAfcCtrlParamShm) % 4 == 0, "TAfcCtrlParamShm not 4B-aligned");
AFC_STATIC_ASSERT(sizeof(TAfcCtrlParamShm) <= AFC_CTRL_PARAM_FLOAT_MAX, "TAfcCtrlParamShm exceeds float region budget");

/* —— 字段偏移宏（与 A35 旧版 CTRL_* 宏同源，仅迁移至会重编的 M33 侧） —— */
#define CTRL_RATE_STAB(f)     (offsetof(TAfcCtrlParamShm, rateStab) + offsetof(TAfcRateStabParam, f))
#define CTRL_RATE_STAB_A(f,i) (CTRL_RATE_STAB(f) + (size_t)(i) * sizeof(float))
#define CTRL_MOTION(f)       (offsetof(TAfcCtrlParamShm, motionCtrl)   + offsetof(TAfcMotionCtrlParam, f))
#define CTRL_MOTION_A(f,i)   (CTRL_MOTION(f)   + (size_t)(i) * sizeof(float))
#define CTRL_MIX(m,f)     (CTRL_RATE_STAB(mixTable) + (size_t)(m) * sizeof(TMotorMixRule) + offsetof(TMotorMixRule, f))

/* 描述条目简写：name + offset + 默认值；其余（type/min/max/unit/group/desc）零初始化 */
#define DESC_ENTRY(nm, off, defv) \
    { .name = (nm), .offset = (uint16_t)(off), .def = (defv) }

/* ============================ 控制参数描述表（唯一真源） ============================ */
const TAfcCtrlParamDesc g_afcCtrlParamDesc[] = {
    /* —— 速率稳定层角速率 PID（Betaflight 语义）—— */
    DESC_ENTRY("AFC_KP_ROLL",   CTRL_RATE_STAB_A(kp, 0), 45.0f),
    DESC_ENTRY("AFC_KP_PITCH",  CTRL_RATE_STAB_A(kp, 1), 45.0f),
    DESC_ENTRY("AFC_KP_YAW",    CTRL_RATE_STAB_A(kp, 2), 45.0f),
    DESC_ENTRY("AFC_KI_ROLL",   CTRL_RATE_STAB_A(ki, 0), 80.0f),
    DESC_ENTRY("AFC_KI_PITCH",  CTRL_RATE_STAB_A(ki, 1), 80.0f),
    DESC_ENTRY("AFC_KI_YAW",    CTRL_RATE_STAB_A(ki, 2), 80.0f),
    DESC_ENTRY("AFC_KD_ROLL",   CTRL_RATE_STAB_A(kd, 0), 30.0f),
    DESC_ENTRY("AFC_KD_PITCH",  CTRL_RATE_STAB_A(kd, 1), 30.0f),
    DESC_ENTRY("AFC_KD_YAW",    CTRL_RATE_STAB_A(kd, 2), 0.0f),
    DESC_ENTRY("AFC_KFF_ROLL",  CTRL_RATE_STAB_A(kff, 0), 0.0f),
    DESC_ENTRY("AFC_KFF_PITCH", CTRL_RATE_STAB_A(kff, 1), 0.0f),
    DESC_ENTRY("AFC_KFF_YAW",   CTRL_RATE_STAB_A(kff, 2), 0.0f),
    DESC_ENTRY("AFC_ITERM_WINDUP",  CTRL_RATE_STAB(itermWindup), 80.0f),
    DESC_ENTRY("AFC_PIDSUM_ROLL",   CTRL_RATE_STAB_A(pidSumLimit, 0), 500.0f),
    DESC_ENTRY("AFC_PIDSUM_PITCH",  CTRL_RATE_STAB_A(pidSumLimit, 1), 500.0f),
    DESC_ENTRY("AFC_PIDSUM_YAW",    CTRL_RATE_STAB_A(pidSumLimit, 2), 400.0f),
    DESC_ENTRY("AFC_DTERM_LPF_HZ",  CTRL_RATE_STAB(dtermCutoffHz), 90.0f),
    DESC_ENTRY("AFC_IDLE_THROTTLE", CTRL_RATE_STAB(idleThrottle), 0.05f),
    DESC_ENTRY("AFC_YAW_DIRECTION", CTRL_RATE_STAB(yawDirection), 1.0f),
    /* 混控矩阵（QGC/PX4 标准，列序 throttle/roll/pitch/yaw） */
    DESC_ENTRY("AFC_MIX_M1_T", CTRL_MIX(0, throttle),  1.0f),
    DESC_ENTRY("AFC_MIX_M1_R", CTRL_MIX(0, roll),     -1.0f),
    DESC_ENTRY("AFC_MIX_M1_P", CTRL_MIX(0, pitch),     1.0f),
    DESC_ENTRY("AFC_MIX_M1_Y", CTRL_MIX(0, yaw),      -1.0f),
    DESC_ENTRY("AFC_MIX_M2_T", CTRL_MIX(1, throttle),  1.0f),
    DESC_ENTRY("AFC_MIX_M2_R", CTRL_MIX(1, roll),      1.0f),
    DESC_ENTRY("AFC_MIX_M2_P", CTRL_MIX(1, pitch),    -1.0f),
    DESC_ENTRY("AFC_MIX_M2_Y", CTRL_MIX(1, yaw),      -1.0f),
    DESC_ENTRY("AFC_MIX_M3_T", CTRL_MIX(2, throttle),  1.0f),
    DESC_ENTRY("AFC_MIX_M3_R", CTRL_MIX(2, roll),      1.0f),
    DESC_ENTRY("AFC_MIX_M3_P", CTRL_MIX(2, pitch),     1.0f),
    DESC_ENTRY("AFC_MIX_M3_Y", CTRL_MIX(2, yaw),       1.0f),
    DESC_ENTRY("AFC_MIX_M4_T", CTRL_MIX(3, throttle),  1.0f),
    DESC_ENTRY("AFC_MIX_M4_R", CTRL_MIX(3, roll),     -1.0f),
    DESC_ENTRY("AFC_MIX_M4_P", CTRL_MIX(3, pitch),    -1.0f),
    DESC_ENTRY("AFC_MIX_M4_Y", CTRL_MIX(3, yaw),       1.0f),
    /* —— 运动控制层（姿态环 / 定高）—— */
    DESC_ENTRY("AFC_ANG_KP_R",     CTRL_MOTION_A(angleKp, 0), 4.5f),
    DESC_ENTRY("AFC_ANG_KP_P",     CTRL_MOTION_A(angleKp, 1), 4.5f),
    DESC_ENTRY("AFC_ANG_KP_Y",     CTRL_MOTION_A(angleKp, 2), 4.0f),
    DESC_ENTRY("AFC_MAX_RATE_R",   CTRL_MOTION_A(maxRateDegS, 0), 180.0f),
    DESC_ENTRY("AFC_MAX_RATE_P",   CTRL_MOTION_A(maxRateDegS, 1), 180.0f),
    DESC_ENTRY("AFC_MAX_RATE_Y",   CTRL_MOTION_A(maxRateDegS, 2), 120.0f),
    DESC_ENTRY("AFC_ALT_POS_KP",   CTRL_MOTION(altPosKp), 0.5f),
    DESC_ENTRY("AFC_ALT_VEL_KP",   CTRL_MOTION(altVelKp), 1.2f),
    DESC_ENTRY("AFC_ALT_VEL_KI",   CTRL_MOTION(altVelKi), 0.2f),
    DESC_ENTRY("AFC_ALT_VEL_KD",   CTRL_MOTION(altVelKd), 0.1f),
    DESC_ENTRY("AFC_ALT_ACC_KP",   CTRL_MOTION(altAccKp), 0.6f),
    DESC_ENTRY("AFC_ALT_ACC_KI",   CTRL_MOTION(altAccKi), 0.3f),
    DESC_ENTRY("AFC_ACCEL_MAX",    CTRL_MOTION(accelMaxMss), 1.5f),
    DESC_ENTRY("AFC_VEL_MAX",      CTRL_MOTION(velMaxMps), 2.0f),
    DESC_ENTRY("AFC_POS_KP",       CTRL_MOTION(posKp), 0.5f),
    DESC_ENTRY("AFC_VEL_KP",       CTRL_MOTION(velKp), 5.0f),
    DESC_ENTRY("AFC_MAX_TILT_DEG", CTRL_MOTION(maxTiltDeg), 25.0f),
    DESC_ENTRY("AFC_GYRO_TRUST",   CTRL_MOTION(gyroTrust), 0.98f),
    DESC_ENTRY("AFC_HOVER_THR",    CTRL_MOTION(hoverThrottle), 0.45f),
    DESC_ENTRY("AFC_LAND_ALT_THR", CTRL_MOTION(landAltThreshM), 0.3f),
    DESC_ENTRY("AFC_LAND_VEL_THR", CTRL_MOTION(landVelThreshMps), 0.2f),
    DESC_ENTRY("AFC_GND_ACC_TOL",  CTRL_MOTION(groundAccelTolMss), 1.0f),
};

const uint32_t g_afcCtrlParamCount = (uint32_t)(sizeof(g_afcCtrlParamDesc) / sizeof(g_afcCtrlParamDesc[0]));

/* 条目数增长守卫：描述表条目数不得超过分区12 载荷条目预算 (AFC_CTRL_PARAM_DESC_MAX)。
 * 一旦 MBD 增参超出 64 条，编译即失败，防止静默越界写坏分区 12 后的分区 9~11。 */
AFC_STATIC_ASSERT(sizeof(g_afcCtrlParamDesc) / sizeof(g_afcCtrlParamDesc[0]) <= AFC_CTRL_PARAM_DESC_MAX,
                  "ctrl param desc count exceeds AFC_CTRL_PARAM_DESC_MAX");

/* ============================ 启动写描述区 ============================ */
/* 一次性握手：把描述表经 SHMWriteData 写入分区 12，供 A35 启动读取。
 * 用 BSS 静态缓冲（~11.5KB）而非栈缓冲，避免 M33 任务栈溢出；写一次后不再改动。 */
static TSvmCtrlParamDesc s_descShm;

void AfcCtrlParamDescWriteToShm(void)
{
    memset(&s_descShm, 0, sizeof(s_descShm));
    s_descShm.magic   = AFC_CTRL_PARAM_DESC_MAGIC;
    s_descShm.version = AFC_CTRL_PARAM_DESC_VERSION;
    s_descShm.count   = g_afcCtrlParamCount;
    memcpy(s_descShm.entries, g_afcCtrlParamDesc,
           g_afcCtrlParamCount * sizeof(TAfcCtrlParamDesc));

    SHMWriteData((volatile void*)&gp_AFC7ShmMap->ctrlParamDescPart.desc,
                 (const void*)&s_descShm,
                 sizeof(s_descShm),
                 0U);
}
