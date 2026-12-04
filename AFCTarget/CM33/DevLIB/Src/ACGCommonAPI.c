/******************** (C) COPYRIGHT 2017 ACE Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： ACGCommonAPI.c
 * 描    述 ： 工程中公用函数
 * 版    本 ： V7.01.260621 -- 软延时、帧校验等
 * 官    网 ： www.acecreator.com
 * 淘    宝 ： acecreator.taobao.com
 * 公 众 号 ： 无人飞行控制
*****************************************************************************/
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "ACGCommonAPI.h"
#include "AFC7BoardConfig.h"   /* g_u16UavId（A35 afc7Config.json 经 SHM 分区1 下发缓存） */

uint32_t __m33_fast_bss_start__;
uint32_t __m33_fast_bss_end__;

void AFC_M33FastBssInit(void)
{
    uint32_t *p = &__m33_fast_bss_start__;

    while (p < &__m33_fast_bss_end__) {
        *p++ = 0U;
    }
}

uint16_t getCurUAVId(void)
{
	/* 集群 UAV ID 不再读本地 g_UavFcsPara，改读 SHM 分区1 下发的缓存 g_u16UavId */
	return g_u16UavId;
}

// 根据变量符号返回1或-1的函数
int8_t sign(float fVal)
{
	 return (fVal > 0) - (fVal < 0);  
}

// 安装方向系数：bDir表正装，返回1；否则反装，返回-1
int8_t iXYZDir(bool bDir)
{
	  int8_t iDir = 1;
	  if(bDir) iDir = -1;
	  return iDir;
}

// 根据当前缓冲区字节数，计算包含多少个float（4字节）
uint8_t iCalFloatNums(uint8_t iBytes)
{
	  uint8_t iNumFloats;
	  iNumFloats = iBytes/4;
	  if(iBytes % 4 != 0) iNumFloats++;
    return iNumFloats;
}

// V5.04.240717: 添加函数用于将结构体转换为浮点数组
uint8_t structToFloatArray(float *g_fArray, const void* structPtr, size_t structSize) {
    // 计算需要多少个float来存储结构体数据（每个float 4字节）
    uint8_t numFloats = iCalFloatNums(structSize); // 向上取整
    // 分配内存
    float* floatArray = (float*)malloc(numFloats * sizeof(float));

		if (!floatArray) {
      perror("Memory allocation failed");
//        exit(EXIT_FAILURE);
			return 0;
    }
    // 使用memcpy将结构体内容复制到float数组
    memcpy(floatArray, structPtr, structSize);
    // 如果结构体大小不是4的整数倍，剩余的字节需要补0
    if (structSize % 4 != 0) {
        uint8_t paddingBytes = 4 - (structSize % 4);
        memset((char*)floatArray + structSize, 0, paddingBytes);
    }
		
		// 将转换结果传递给上一级浮点数组变量
		memcpy(g_fArray, floatArray, numFloats * sizeof(float));
		
		// 释放掉动态分配的内存
		free(floatArray);
		
    return numFloats;
}

// 函数用于将浮点数组转换回结构体
uint8_t floatArrayToStruct(void* structPtr, const float* floatArray, size_t structSize) {
    // 将浮点数组的内容复制回结构体
    memcpy(structPtr, floatArray, structSize);
	  
	  uint8_t numFloats = (structSize + 3) / 4; // 向上取整
	  return numFloats;
}

static uint32_t dwt_overflow_cnt = 0;
static uint32_t last_cyc_cnt     = 0;
static uint32_t cycles_per_us    = 0;

// DWT硬件精确延时Nus方案
// DWT (Data Watchpoint and Trace) 是Cortex-M内核的调试组件，其时钟周期计数器（CYCCNT）可用来实现高精度延时
void InitDWT(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    // 初始化每微秒周期，避免时序过早读取SystemCoreClock
    cycles_per_us = SystemCoreClock / 1000000U;
    last_cyc_cnt = DWT->CYCCNT;
    dwt_overflow_cnt = 0;
}

// 阻塞式延时精确us数
void DWTDelayNus(uint32_t us)
{
    if(cycles_per_us == 0) return;
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * cycles_per_us;
    while((DWT->CYCCNT - start) < cycles);
}

// 获取系统上电总微秒时间戳，非阻塞
uint64_t GetDWTTickUs(void)
{
    uint32_t curr = DWT->CYCCNT;
    // 判断溢出
    if (curr < last_cyc_cnt)
    {
        dwt_overflow_cnt++;
    }
    last_cyc_cnt = curr;

    uint64_t total_cycles = (uint64_t)dwt_overflow_cnt * 0x100000000ULL + curr;
    return total_cycles / cycles_per_us;
}


uint8_t CalChkSum(uint8_t *str,uint8_t len)
{
	  uint8_t i,iChkSum=0;
	  for(i=0;i<len;i++) iChkSum += str[i];
	  iChkSum = ~iChkSum + 1;
	  return iChkSum;
}

bool bCalChkSum(uint8_t *str,uint8_t len)
{
    return (CalChkSum(str,len)==0);          // 校验和为0，则返回true
}

// 采用项目办CRC16大端模式
//#define __CRC16_DataInterface191022__  

uint16_t CalCRC16(uint8_t * data, int length)
{
	uint16_t crc_table [256] = {
		0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
		0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef,
		0x1231, 0x0210, 0x3273, 0x2252, 0x52b5, 0x4294, 0x72f7, 0x62d6,
		0x9339, 0x8318, 0xb37b, 0xa35a, 0xd3bd, 0xc39c, 0xf3ff, 0xe3de,
		0x2462, 0x3443, 0x0420, 0x1401, 0x64e6, 0x74c7, 0x44a4, 0x5485,
		0xa56a, 0xb54b, 0x8528, 0x9509, 0xe5ee, 0xf5cf, 0xc5ac, 0xd58d,
		0x3653, 0x2672, 0x1611, 0x0630, 0x76d7, 0x66f6, 0x5695, 0x46b4,
		0xb75b, 0xa77a, 0x9719, 0x8738, 0xf7df, 0xe7fe, 0xd79d, 0xc7bc,
		0x48c4, 0x58e5, 0x6886, 0x78a7, 0x0840, 0x1861, 0x2802, 0x3823,
		0xc9cc, 0xd9ed, 0xe98e, 0xf9af, 0x8948, 0x9969, 0xa90a, 0xb92b,
		0x5af5, 0x4ad4, 0x7ab7, 0x6a96, 0x1a71, 0x0a50, 0x3a33, 0x2a12,
		0xdbfd, 0xcbdc, 0xfbbf, 0xeb9e, 0x9b79, 0x8b58, 0xbb3b, 0xab1a,
		0x6ca6, 0x7c87, 0x4ce4, 0x5cc5, 0x2c22, 0x3c03, 0x0c60, 0x1c41,
		0xedae, 0xfd8f, 0xcdec, 0xddcd, 0xad2a, 0xbd0b, 0x8d68, 0x9d49,
		0x7e97, 0x6eb6, 0x5ed5, 0x4ef4, 0x3e13, 0x2e32, 0x1e51, 0x0e70,
		0xff9f, 0xefbe, 0xdfdd, 0xcffc, 0xbf1b, 0xaf3a, 0x9f59, 0x8f78,
		0x9188, 0x81a9, 0xb1ca, 0xa1eb, 0xd10c, 0xc12d, 0xf14e, 0xe16f,
		0x1080, 0x00a1, 0x30c2, 0x20e3, 0x5004, 0x4025, 0x7046, 0x6067,
		0x83b9, 0x9398, 0xa3fb, 0xb3da, 0xc33d, 0xd31c, 0xe37f, 0xf35e,
		0x02b1, 0x1290, 0x22f3, 0x32d2, 0x4235, 0x5214, 0x6277, 0x7256,
		0xb5ea, 0xa5cb, 0x95a8, 0x8589, 0xf56e, 0xe54f, 0xd52c, 0xc50d,
		0x34e2, 0x24c3, 0x14a0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
		0xa7db, 0xb7fa, 0x8799, 0x97b8, 0xe75f, 0xf77e, 0xc71d, 0xd73c,
		0x26d3, 0x36f2, 0x0691, 0x16b0, 0x6657, 0x7676, 0x4615, 0x5634,
		0xd94c, 0xc96d, 0xf90e, 0xe92f, 0x99c8, 0x89e9, 0xb98a, 0xa9ab,
		0x5844, 0x4865, 0x7806, 0x6827, 0x18c0, 0x08e1, 0x3882, 0x28a3,
		0xcb7d, 0xdb5c, 0xeb3f, 0xfb1e, 0x8bf9, 0x9bd8, 0xabbb, 0xbb9a,
		0x4a75, 0x5a54, 0x6a37, 0x7a16, 0x0af1, 0x1ad0, 0x2ab3, 0x3a92,
		0xfd2e, 0xed0f, 0xdd6c, 0xcd4d, 0xbdaa, 0xad8b, 0x9de8, 0x8dc9,
		0x7c26, 0x6c07, 0x5c64, 0x4c45, 0x3ca2, 0x2c83, 0x1ce0, 0x0cc1,
		0xef1f, 0xff3e, 0xcf5d, 0xdf7c, 0xaf9b, 0xbfba, 0x8fd9, 0x9ff8,
		0x6e17, 0x7e36, 0x4e55, 0x5e74, 0x2e93, 0x3eb2, 0x0ed1, 0x1ef0
	};

  uint16_t crc16 = 0x0000;
  unsigned short temp;
  int count;

  for (count = 0; count < length; ++count)
  {
    temp = (*data++ ^ (crc16 >> 8)) & 0xff;
    crc16 = crc_table[temp] ^ (crc16 << 8);
  }
#ifndef __CRC16_DataInterface191022__
// 以下程序为正常的CRC16校验。注意：项目办提供的CalCRC16Ref返回值采用的是大端模式存取，为确保正常CRC校验，需要CRC16计算值高低字节交换。Modified by zqh on 20191228
		crc16 = ((crc16 & 0xff)<<8) + ((crc16 & 0xff00)>>8);   // 高低字节交换
#endif
  return crc16;
}

// 采用项目办下发数据接口控制文件中的CRC16格式，CRC16计算结果值采用大端模式存取与传输，和系统采用的小端模式不一致，
//      直接使用的话整帧数据（含CRC16字）的CRC计算结果不为零，只能采用比较方式
bool bChkCRC16(uint8_t * data, int length)
{
	bool bFlg;
#ifdef __CRC16_DataInterface191022__
	uint16_t calCrc16 = CalCRC16(data,length-2);
	uint16_t rcvCrc16 = data[length-2] + (data[length-1] << 8);
	bFlg = (calCrc16==rcvCrc16);
#else
  bFlg = (CalCRC16(data,length)==0x0);
#endif
  return bFlg;
}

/************************ (C) COPYRIGHT ACG co. *****END OF FILE****/
