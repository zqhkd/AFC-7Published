/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCRateStabCmd.h
 * 描    述 ： AFC-7 M33 同核跨执行域无锁指令契约
 *           —— 运动控制层（50Hz FreeRTOS 任务）→ 速率稳定层（2kHz TIM12 中断）
 *           —— 写方（运动控制层 RTOS 任务）关中断原子写，读方（2kHz ISR）直接读。
 * 版    本 ： V1.00.261102
 *
 * 单    位 ： 角速率统一为 deg/s (°/s)，推力统一为归一化 [0.0f, 1.0f]。
 *
 * 架构铁律：
 *   - 本缓冲区是 M33 同核「运动控制层 → 速率稳定层」唯一控制指令通道，彻底废弃跨核 SHM
 *     对控制指令的介入；SHM 仅承载 A35 高层目标与遥测，不参与底层闭环。
 *   - 速率稳定层对 AFCSTATUS 只读不写：不再产生 Limit_* 反向标志回传运动控制层，消除双向耦合。
 *****************************************************************************/
#ifndef __AFC_RATE_STAB_CMD_H__
#define __AFC_RATE_STAB_CMD_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 运动控制层 → 速率稳定层 指令契约（缺省全 0 / 未解锁 / 着陆态 = 安全）：
 *   rateSpDegS[3] = 期望机体角速度 [Roll, Pitch, Yaw]，单位：deg/s (°/s)
 *   thrustSpNorm  = 基准总推力，归一化范围：[0.0f, 1.0f]
 *   bArmedEnable  = 解锁使能标志 (true: 已解锁; false: 未解锁上锁态)
 *   bLandComplete = 着陆完成标志 (true: 地面怠速态; false: 空中闭环态)
 *   bMotorSafe    = 电机安控开关 (true: 电调上电; false: 电调断电，硬切断，最高优先) */
typedef struct {
    float rateSpDegS[3];
    float thrustSpNorm;
    bool  bArmedEnable;
    bool  bLandComplete;
    bool  bMotorSafe;
} TAfcRateStabCmd;

/* 写接口：仅由 M33 FreeRTOS 运动控制层任务调用（内部关中断保护） */
void AfcRateStabCmdSet(const float rateSpDegS[3], float thrustSpNorm,
                        bool bArmedEnable, bool bLandComplete, bool bMotorSafe);

/* 读接口：仅由 M33 TIM12 2kHz 极速中断调用（只读不写，零阻塞） */
void AfcRateStabCmdGet(TAfcRateStabCmd *out);

#ifdef __cplusplus
}
#endif

#endif /* __AFC_RATE_STAB_CMD_H__ */
