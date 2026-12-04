/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCArming.h
 * 描    述 ： AFC-7 M33 解锁/上锁仲裁模块（对标 Betaflight arming / PX4 commander armed）
 * 版    本 ： V1.00.261203
 *
 * 【为何单列本模块】是否允许电机输出，完全由「解锁状态」这一运行时单一真源决定，
 *   不设编译期输出使能开关。对标：
 *   - Betaflight：无编译期 actuator enable；`ARMING_FLAG(ARMED)` 运行时门控，上电
 *     默认未解锁，mixer.c 未解锁时 motor[i]=motor_disarmed[i](=0)、解锁才走混控。
 *   - PX4：`actuator_armed.armed` uORB 运行时门控，上电 false，commander 做预检后才
 *     armed=true；输出驱动（pwm_out/dshot）只认 armed 状态。
 *
 * 【安全铁律】
 *   - 初始态强制未解锁（上电 AfcArmingInit 置 false）；
 *   - 解锁源：QGC（A35→SHM navCmd.u8ArmCmd，边沿触发）或 M33 本机遥控器（预留电平源）；
 *   - 失控(failsafe) 无条件强制上锁（最高优先级）；上锁无条件立即生效；
 *   - 电机测试仅在未解锁态放行（由上层 IPC + 2kHz 提交点双重门控）。
 *****************************************************************************/
#ifndef __AFC_ARMING_H__
#define __AFC_ARMING_H__

#include <stdint.h>
#include <stdbool.h>
#include "AFCSHMTypes.h"   /* AFC7_ARMCMD_NONE/ARM/DISARM */

#ifdef __cplusplus
extern "C" {
#endif

/* 解锁/上锁边沿事件（供运动控制层做解锁瞬间的目标锁存/积分复位） */
typedef enum {
    AFC_ARM_EVT_NONE = 0,   /* 本拍无状态变化 */
    AFC_ARM_EVT_ARMED,      /* 本拍发生解锁边沿 */
    AFC_ARM_EVT_DISARMED,   /* 本拍发生上锁边沿 */
} EAfcArmEvt;

/* 一次性初始化：上电强制未解锁（运行于 FreeRTOS 任务上下文） */
void AfcArmingInit(void);

/* 每拍仲裁（50Hz 运动控制层调用）：
 *   u8NavArmCmd —— QGC 解锁/上锁指令（AFC7_ARMCMD_NONE/ARM/DISARM，来自 SHM 分区5）
 *   bRcArmReq   —— 本机遥控器解锁请求（电平型；RC 源尚未接线，当前恒 false，接线见注）
 *   bRcFailsafe —— 遥控失控标志（true=失控，强制上锁；RC 源尚未接线，当前恒 false）
 * 返回本拍发生的解锁/上锁边沿事件。
 * 【RC 源接线注】bRcArmReq/bRcFailsafe 需 RC_MAP_ARM_SW 配置下发到 M33 + RC 通道读取；
 *   接线时 bRcArmReq 建议取「解锁开关电平」，释放后由 QGC DISARM 或 failsafe 上锁。 */
EAfcArmEvt AfcArmingUpdate(uint8_t u8NavArmCmd, bool bRcArmReq, bool bRcFailsafe);

/* 当前是否已解锁（运行时只读，供运动控制层/速率稳定层/SHM 上行统一读取） */
bool AfcArmingIsArmed(void);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_ARMING_H__ */
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
