/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCRateStabCmd.c
 * 描    述 ： AFC-7 M33 同核跨执行域无锁指令契约实现
 * 版    本 ： V1.00.261102
 *
 * 原子性：写方（运动控制层 RTOS 任务）关中断临界区写，读方（2kHz ISR）直接读。
 * ISR 不会被 RTOS 任务抢占，写方 __disable_irq 保证 ISR 永不读到半写撕裂值。
 *****************************************************************************/
#include "AFCRateStabCmd.h"
#include "stm32mp2xx.h"   /* __get_PRIMASK / __disable_irq / __set_PRIMASK */

/* 中→内指令缓冲区（volatile 防编译器缓存/优化删除）。
 * 缺省态 = 安全：全 0 角速率指令、零推力、未解锁、着陆完成。 */
static volatile TAfcRateStabCmd s_innerLoopCmd = {
    .rateSpDegS    = { 0.0f, 0.0f, 0.0f },
    .thrustSpNorm  = 0.0f,
    .bArmedEnable  = false,
    .bLandComplete = true,
    .bMotorSafe    = false   /* 上电缺省断电，最安全 */
};

void AfcRateStabCmdSet(const float rateSpDegS[3], float thrustSpNorm,
                        bool bArmedEnable, bool bLandComplete, bool bMotorSafe)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_innerLoopCmd.rateSpDegS[0] = rateSpDegS[0];
    s_innerLoopCmd.rateSpDegS[1] = rateSpDegS[1];
    s_innerLoopCmd.rateSpDegS[2] = rateSpDegS[2];
    s_innerLoopCmd.thrustSpNorm  = thrustSpNorm;
    s_innerLoopCmd.bArmedEnable  = bArmedEnable;
    s_innerLoopCmd.bLandComplete = bLandComplete;
    s_innerLoopCmd.bMotorSafe    = bMotorSafe;
    __set_PRIMASK(primask);
}

void AfcRateStabCmdGet(TAfcRateStabCmd *out)
{
    if (out == NULL) {
        return;
    }
    /* ISR 上下文读：写方已关中断，此处直接读一致性快照，读方无需再关中断 */
    out->rateSpDegS[0] = s_innerLoopCmd.rateSpDegS[0];
    out->rateSpDegS[1] = s_innerLoopCmd.rateSpDegS[1];
    out->rateSpDegS[2] = s_innerLoopCmd.rateSpDegS[2];
    out->thrustSpNorm  = s_innerLoopCmd.thrustSpNorm;
    out->bArmedEnable  = s_innerLoopCmd.bArmedEnable;
    out->bLandComplete = s_innerLoopCmd.bLandComplete;
    out->bMotorSafe    = s_innerLoopCmd.bMotorSafe;
}
