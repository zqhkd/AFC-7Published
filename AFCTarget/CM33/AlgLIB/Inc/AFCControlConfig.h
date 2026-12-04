/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCControlConfig.h
 * 描    述 ： AFC-7 2kHz 角速度闭环控制 — 编译期模块开关 / 接口版本 / 安全缺省
 * 版    本 ： V1.01.261203
 *
 * 本头文件是控制律「编译期策略」唯一权威来源：
 *   - AFC_RATE_CTRL_BUILD_ENABLE：整体是否编译进控制律模块（=1 编译）。
 *
 * 【安全铁律（V1.01.261203 起）】是否允许电机输出不再设编译期开关，完全由
 *   运行时解锁状态仲裁（AFCArming）：上电强制未解锁 → 未解锁输出 0/电机测试值、
 *   解锁才走混控输出；失控(failsafe)强制上锁。对齐 PX4 `actuator_armed` / Betaflight
 *   `ARMING_FLAG(ARMED)`——安全由「初始未解锁 + 显式解锁 + 随时可上锁」承担，而非编译期开关。
 *****************************************************************************/
#ifndef __AFC_CONTROL_CONFIG_H__
#define __AFC_CONTROL_CONFIG_H__

/* ============================ 编译期分阶段开关 ============================ */
#define AFC_RATE_CTRL_BUILD_ENABLE        1   /* 编译控制律模块（阶段二起恒 1） */

/* ============================ 接口版本（跨 ABI 校验） ============================ */
#define AFC_RATE_CTRL_API_VERSION_MAJOR   1U
#define AFC_RATE_CTRL_API_VERSION_MINOR   0U
#define AFC_RATE_CTRL_API_VERSION \
    ((AFC_RATE_CTRL_API_VERSION_MAJOR << 16U) | AFC_RATE_CTRL_API_VERSION_MINOR)

/* ============================ 通用安全缺省（未验证前不得输出） ============================ */
#define AFC_RATE_CTRL_DEFAULT_DT_SEC      0.0005f   /* 2kHz 速率稳定层标称周期 500µs */
#define AFC_RATE_CTRL_DT_TOLERANCE        0.30f     /* dt 相对偏差容忍 ±30% */

/* 电机归一化指令限幅（分配器输出，0=停转/最小，1=满油门） */
#define AFC_ACT_MIN_NORM                  0.0f
#define AFC_ACT_MAX_NORM                  1.0f

/* 最大支持电机通道数（分配器接口通用上限，四旋翼缺省用 4） */
#define AFC_ACT_MAX_MOTORS                8

#endif /* __AFC_CONTROL_CONFIG_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
