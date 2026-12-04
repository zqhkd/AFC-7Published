/******************** (C) COPYRIGHT 2019 ACG Tech Co.*************************
 * 作    者： 曾庆华
 * 文 件 名：AFCGlobalVar.h
 * 描    述：AFC-7快速原型组件程序常数、结构类型等的定义文件
 * 版    本：
 * 官    网：www.acecreator.com
 * 淘    宝：acecreator.taobao.com
 * 公 众 号：无人飞行控制
*****************************************************************************/
#ifndef __AFC_GlobalDef_H__
#define __AFC_GlobalDef_H__
#include "stdint.h"
#include "stdbool.h"
#include "AFCSHMTypes.h"

//#define AFC_SYSTEM_MAIN_VER   5.05
//#define AFC_SYSTEM_DATE_VER   240913

// AFC-5V5.02.231107: AFC-5A仅捕获高电平持续脉冲数，tim2的预分频为3-1
#define PWM_IN_PERIOD_400HZ  106666.6667    // 128*10e6/(400*3)
#define PWM_IN_PERIOD_50HZ   853333.3333    // 128*10e6/(50*3)

#define CUR_PWM_PERIOD_COUNT    PWM_IN_PERIOD_400HZ

// 定义串口数据类型
#define CioCom   huart1       // simulink仿真环境调试串口
#define SimuCom  huart1      //  SimuCom与CioCom复用usart1

#define DtCom    huart2       // 数传串口
#define SBusCom  huart3       // SBus串口
#define GpuCom   huart4       // 智能模块GPU串口（AFC-6 遗留，AFC-7 该串口改作光流 MTF02）
#define MTF02Com huart4       // 光流/测距传感器 MTF02 串口 (115200 8N1, HPDMA3-CH6 RX)
#define GpsCom   huart6        // GPS串口, 兼容M10和NANO GNSS
#define TofCom   huart8       // 激光测距TofCom，标准RS232

#define IdxExtUart4  0      // Uart4的索引值为0  
#define IdxExtUart5  1      // Uart5的索引值为1  
#define IdxExtUart6  2      // Uart6的索引值为2  
#define IdxExtUart7  3      // Uart7的索引值为3  
#define IdxExtUart8  4      // Uart8的索引值为4  

#define NumOfSBusChannel  16  // 遥控器的总通道数
#define SENSOR_NUM        10

#define MAX_SLIDE_WIN_LEN 20   // 滑动滤波器最大采样数据点数，AFCToolbox中已设置最大值，0表示不开启滑动滤波

// 自定义串口帧帧头信息
#define FRAME_HEADER_ID          0xdaa5    // 定义串口帧帧头标识码
#define FRAME_HEADER_LENGTH      11        // 帧头长度为11

// 帧数据位置定义
#define FrameHeaderPos   0                    // 帧头
#define FrameLengthPos   2                    // 帧长度
#define FrameTickPos     4                     // 帧序号
#define FrameSenderPos   8                    // 发送方节点号
#define FrameReceverPos  9                    // 接收方节点号
#define FrameTypePos    10                    // 帧类型
#define FrameParaPos    FRAME_HEADER_LENGTH  // 帧指令类型

#define FrameParaNumPos   12   // 帧参数个数所在位置序号

typedef enum{
	 SUM_CHECK     = 0,          // 累加和校验
	 CRC_CHECK     = 1           // CRC校验
}TFrameCheckMode;

// 串口节点地址标识码
#define ID_Of_FCS            0x10
#define ID_OF_GPS            0x11
#define ID_OF_SIM            0x30
#define ID_OF_FPGA           0x88

#define ID_OF_TestComPort    0x11
#define ID_OF_SimuComPort    0x12
#define ID_OF_GCS            0x20
#define ID_OF_VideoComPort   0x21

// 遥控器定义
#define WFLY_ETS6S    1       // 天地飞遥控器ETS6S
#define JUMPER_T20    2       // 开源遥控器T20

// 遥控接收协议定义 (AFC-7新增：三协议兼容，见 AFCRcCom.c)
//   值与 Common/AFCSHMTypes.h 的 AFC7_RC_PROTO_* 强一致 (跨核契约，勿漂移)，
//   实际取值由 A35 自 afc7Config.json 下发 → SHM 分区1 → M33 本地缓存 g_u8RcProtocol。
#define RC_PROTO_AUTO   AFC7_RC_PROTO_AUTO
#define RC_PROTO_SBUS   AFC7_RC_PROTO_SBUS
#define RC_PROTO_CRSF   AFC7_RC_PROTO_CRSF
#define RC_PROTO_FPORT  AFC7_RC_PROTO_FPORT

// 无人机机架定义
#define F550_UAV     1       // F550大旋翼机机架     
#define K80A_UAV     2       // K80A小旋翼无人机机架
#define K80B_UAV     3       // K80B小旋翼无人机机架(K80机架+自研机壳)
#define HS620_UAV    4       // HS620昊舜620旋翼机机架     

#define SURFERX8_FIX    50      // 冲浪者固定翼
#define HALO190_FIX     51      // 光环固定翼

#define USER_UAV     99         // 用户自定义机架，缺省采用F550_UAV参数，用户可进行更改

// 控制器板选择：AFC5A_BOARD、AFC5B_BOARD
#define AFC5A_BOARD  1     // 
#define AFC5B_BOARD  2
#define AFC6_BOARD   3
#define AFC7_BOARD   4

#define ATTITDE_STAB_MODE    0x01   // 无人机姿态稳定模式
#define ALTITUDE_HOLD_MODE   0x02   // 无人机定高飞行模式
#define POS_NAVI_MODE        0x03   // 无人机位置导航模式

#define RAD_TO_DEG 57.295779513082320876798154814105f

#define USER_SIMULINK_PARA_NUM      126   // 用户Simulink模型中参数数量

#pragma pack(1)
// 帧格式控制信息结构定义，共11字节
typedef struct{
	  uint16_t     iFrameID;    // 帧头标识码
	  uint16_t     iFrameLen;   // 帧长度。从帧头到最后的校验码的全部长度
	  uint32_t     iFrameTick;   // 帧时标
	  uint16_t     idSender;     // 发送方  V5.05.241003更改为发送方
//	  uint8_t      idSender;     // 发送方
//	  uint8_t      idReceiver;    // 接收方
	  uint8_t      iFrameType;         // 帧类型码
}THeaderFrame;
#pragma pack()

typedef union {
	uint8_t sChar[4];
	float   fVal;
}TChar2FloatStruct;

typedef union {
	uint8_t    sChar[2];
	uint16_t   fVal;
}TChar2UInt16Struct;

// A35端存储的完整参数文件头结构
#pragma pack(4)
typedef struct{
    uint32_t FileMagic;          // 固定魔术字 0xAFC70002
    uint16_t ModelHash[8];       // 128位模型匹配哈希
	uint16_t Reserved[5];        // 备份
    uint16_t ParaCrc;            // 后面USER_SIMULINK_PARA_NUM个float的CRC16
    float Para[USER_SIMULINK_PARA_NUM];         // 核心 USER_SIMULINK_PARA_NUM 个用户模型参数
}SUserSimulinkPara;
#pragma pack()


// 飞行控制实时任务调度相关的时钟计数器
typedef struct {
    uint8_t  check_flag;
    uint16_t err_flag;
    
    uint16_t ctlStep;       // Simulink模型中的控制步长计数
    uint8_t  testStep;      // TestCom测控输出步长计数
    
    uint16_t cnt_OutTime;    // 超时检测用时标 (ms)
    uint16_t relTime2PPS;    // 以1PPS为基准的相对时间 (ms)

    uint32_t fcsM33Time;       // 1ms级物理采样步长驱动器 (%4, %20使用)
    
    // 🚨 落实曾总指示：彻底升级为 64 位微秒硬时标，确保 58 万年不溢出
    uint64_t fcsM33Time_us;  // M33核飞控调度时标（单位：微秒，全局统一单调微秒基准）
} TRealTimeCnt;

#define SYSTEM_INIT_STS_D0   0
#define LAND_COMPLETE_D1     1
#define ARMED_ENABLE_D2      2
#define DCM_FAST_GROUND_D3   3

#define MOTORS_CHANEL_NUM    4

#endif

/************************ (C) COPYRIGHT ACE Co. about ANSGlobalDef *****END OF FILE****/
