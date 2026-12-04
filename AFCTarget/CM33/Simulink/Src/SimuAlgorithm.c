/******************** (C) COPYRIGHT 2020 ACG Tech Co.*************************
      * 作    者  ：曾 庆 华
      * 文 件 名  ：SimuAlogrithm.c
      * 版    本  ：V1.05.200128
      * 描    述  ：机载飞控程序入口
      * 官    网  ：www.acecreator.com
      * 淘    宝  ：acecreator.taobao.com
      * 公 众 号  ：无人飞行控制
     *****************************************************************************/
#include "string.h"
#include "AFCGlobalVar.h"

#include "SimuAlgorithm.h"

/*  Insert  Algorithm Simulink Model header file [begin]  */
#include "ICM20602.h"
#include "ICM42688.h"
#include "IST8310.h"
#include "DPS310.h"
#include "AFCGpsCom.h"
#include "AFCRcCom.h"
#include "MTF02.h"
/*  Insert  Algorithm Simulink Model header file [end]  */

#include "AFCMotor.h"         /* bInitMotorAllFromCfg —— 按 SHM 机架配置统一初始化全部输出通道 */

void InitializeModel(void)
{
/* Initialize AFC Algorithm Model will be generated here[begin] */
    /* 电机初始化：按 SHM 机架配置统一初始化（编号→物理通道→协议，参数缺省兜底）。
     * 无 SHM 配置时 bInitMotorAllFromCfg 返回 false、不初始化任何电机（安全：上电不输出）。 */
    initICM42688(&g_imuCfg);
    initICM20602(&g_imu2Cfg);
    initIST8310();
    initDPS310();
    initGps(0);   /* 0 = u-blox M10 (UBX NAV-PVT 协议)，GPS 帧解析在 USART6 IDLE 中断内完成； 1 = NMEA 0183协议 */
    initRc();   /* 遥控接收机：协议由 A35 afc7Config.json 经 SHM 分区1 下发（g_u8RcProtocol），反相由协议+板级反相器唯一确定 */
    initMTF02();   /* 光流/测距传感器：UART4 DMA + IDLE 空闲中断，帧解析在 UART4_IRQHandler 内完成 */

    (void)bInitMotorAllFromCfg();
    /* DShot 无解锁指令：disarm(=0) 由 2kHz 输出回路每拍连续发送，电调在连续 0 帧流中完成 boot；见 AFCTask.c */

/* Initialize AFC Algorithm  Model will be generated here[end] */
}

void StepAlgorithmModel(void)
{

/* AFC Step Algorithm will be generated here[begin] */

/* AFC Step Algorithm will be generated here[end] */
}
/************************ (C) COPYRIGHT ACG co. *****END OF FILE****/
