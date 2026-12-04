/******************** (C) COPYRIGHT 2019 ACE Tech Co.*************************
 * 作者	  ： 曾庆华
 * 文件名  ：AFCGlobalVar.h
 * 描述    ：AFC-2快速原型组件程序全局变量定义文件
 * 官网    ：www.acecreator.com
 * 淘宝    ：acecreator.taobao.com
 * 公众号  ：无人飞行控制
*****************************************************************************/
#ifndef __AFC_GlobalVar_H__
#define __AFC_GlobalVar_H__

#include "AFCGlobalDef.h"
#include "stm32mp2xx.h"

#ifndef __GLOBAL_VAR_FIRST_USE__
   #define _Extern_Global_Var_ extern
#else
	 #define _Extern_Global_Var_ 
#endif
	// _Extern_Global_Var_ uint8_t volatile g_iFlyMode;    // 实时时钟多任务周期计数器
	_Extern_Global_Var_ uint32_t g_iSimulinkAlgorithmStep;          // 用户定义的simulink算法程序的控制步长
	_Extern_Global_Var_ TRealTimeCnt g_sRealTimeCount;    // 飞行控制实时任务调度相关的时钟计数器
	// _Extern_Global_Var_ bool volatile g_bUsedOfAFCBasicAC;    // AFCBasicAC模块使用标志

	// 电机通道配置变量
	_Extern_Global_Var_ uint32_t g_iM1CHANEL, g_iM2CHANEL, g_iM3CHANEL, g_iM4CHANEL, g_iM5CHANEL, g_iM6CHANEL, g_iM7CHANEL, g_iM8CHANEL;
	_Extern_Global_Var_ uint32_t g_iSelfDetectPW;

	// 滤波配置参数
	_Extern_Global_Var_ Vector3f g_GryoFilter, g_AccFilter;

	// 传感器标定状态标志
	_Extern_Global_Var_ bool g_bICM42688Calibing, g_bICM20602Calibing, g_bDPS310Calibing, g_bIst8310Calibing;

	// 无人机配置参数不再由 M33 本地管理（不继承 AFC-6 的 SUavPara 架构）：
	// 全部配置参数由 A35 侧 afc7Config.json 持久化并经 SHM 分区1 T_SHM_SysParams 下发，
	// M33 仅启动期读取一次缓存至 g_u8RcProtocol / g_u16UavId
	// （连同 g_u8BoardToBodyRotation，声明见 AFC7BoardConfig.h）。

	_Extern_Global_Var_ float g_UserSimulinkRunPara[USER_SIMULINK_PARA_NUM];

	_Extern_Global_Var_ char g_sModelName[120],g_sModelVersion[8],g_sAFCToolBoxVersion[8];

	_Extern_Global_Var_ uint64_t g_iGPSPpsStampTimeUs;    // GPS PPS 捕获时刻的 M33 核飞控调度时标（单位：微秒）
	_Extern_Global_Var_ bool g_bGPSPpsCaptured;            // GPS PPS 捕获标志位，交由低优先级串口任务或后台守护任务去匹配

#endif
	 
/************************ (C) COPYRIGHT ACE Co. about ANSGlobalVar *****END OF FILE****/
