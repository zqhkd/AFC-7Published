/******************** (C) COPYRIGHT 2026 ACG Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFCArming.c
 * 描    述 ： AFC-7 M33 解锁/上锁仲裁模块实现
 * 版    本 ： V1.00.261203
 *
 * 状态真源：s_bArmed（volatile，本模块唯一写者；读者为运动控制层/速率稳定层/SHM 上行）。
 * 上电初始态强制未解锁；失控最高优先级强制上锁；上锁无条件立即生效。
 *****************************************************************************/
#include "AFCArming.h"

static volatile bool s_bArmed = false;                  /* 解锁状态真源 */
static uint8_t        s_prevNavArmCmd = AFC7_ARMCMD_NONE;   /* QGC 指令前一拍值（边沿检测） */

void AfcArmingInit(void)
{
    s_bArmed = false;                 /* 上电强制未解锁（安全铁律） */
    s_prevNavArmCmd = AFC7_ARMCMD_NONE;
}

EAfcArmEvt AfcArmingUpdate(uint8_t u8NavArmCmd, bool bRcArmReq, bool bRcDisarmReq, bool bRcFailsafe)
{
    EAfcArmEvt evt = AFC_ARM_EVT_NONE;

    /* 1. 失控保护：无条件强制上锁（最高安全优先级） */
    if (bRcFailsafe) {
        if (s_bArmed) {
            s_bArmed = false;
            evt = AFC_ARM_EVT_DISARMED;
        }
        s_prevNavArmCmd = u8NavArmCmd;
        return evt;
    }

    /* 2. 上锁：QGC DISARM（电平）或 本机遥控器内八字手势（电平），无条件立即生效 */
    if (u8NavArmCmd == AFC7_ARMCMD_DISARM || bRcDisarmReq) {
        if (s_bArmed) {
            s_bArmed = false;
            evt = AFC_ARM_EVT_DISARMED;
        }
    }
    /* 3. 解锁：QGC ARM 边沿 或 本机遥控器外八字手势（电平） */
    else if ((u8NavArmCmd == AFC7_ARMCMD_ARM && s_prevNavArmCmd != AFC7_ARMCMD_ARM) || bRcArmReq) {
        if (!s_bArmed) {
            s_bArmed = true;
            evt = AFC_ARM_EVT_ARMED;
        }
    }

    s_prevNavArmCmd = u8NavArmCmd;
    return evt;
}

bool AfcArmingIsArmed(void)
{
    return s_bArmed;
}
/************************ (C) COPYRIGHT ACG Co. ********END OF FILE****/
