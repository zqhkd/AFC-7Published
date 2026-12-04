#ifndef __ACG_Common_API_H__
#define __ACG_Common_API_H__

#include "stdint.h"
#include "usart.h"
#include <stdbool.h>

#include "AFCGlobalDef.h"

// 获取当前无人机集群内ID标识号（目前取UavId的低16位值）
uint16_t getCurUAVId(void);

// 安装方向系数：bDir表正装，返回1；否则反装，返回-1
int8_t iXYZDir(bool bDir);

// 根据变量符号返回1或-1的函数
int8_t sign(float fVal);

// V5.04.240717: 添加函数用于将结构体转换为浮点数组
uint8_t structToFloatArray(float *fArray, const void* structPtr, size_t structSize);
// 函数用于将浮点数组转换回结构体
uint8_t floatArrayToStruct(void* structPtr, const float* floatArray, size_t structSize);

void InitDWT(void);
void DWTDelayNus(uint32_t us);
uint64_t GetDWTTickUs(void);   // 获取当前时刻值us

// 自V4.01.191219开始，遥测数据校验方式更改为CRC16-CCITT，引入CRC16计算函数。
uint16_t CalCRC16(uint8_t * data, int length);
bool bChkCRC16(uint8_t * data, int length);

// 累加和校验
uint8_t CalChkSum(uint8_t *str,uint8_t len);  // 求取8位累加校验和
bool bCalChkSum(uint8_t *str,uint8_t len);  // 检验累加校验和是否为0

extern uint32_t __m33_fast_bss_start__;
extern uint32_t __m33_fast_bss_end__;

void AFC_M33FastBssInit(void);

#endif

/************************ (C) COPYRIGHT ACG co. *****END OF FILE****/
