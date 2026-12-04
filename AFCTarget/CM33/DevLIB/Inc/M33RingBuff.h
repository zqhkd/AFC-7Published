/******************** (C) COPYRIGHT 2025 ACE Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： M33RingBuf.h
 * 版    本 ： AFC7.03.260908
 * 描    述 ： M33 核通用对象帧环形缓冲区（支持多速率 SPSC，支持实例静态分配）
 *          【它抛弃了字节流的复杂拆分，改用“固定大小结构体对象（Object-based）”存储，完美支持 2 的幂次方快速位运算掩码，
 *            并且在溢出时采用飞控刚需的“覆盖最老数据（Drop Oldest）”策略，确保算法永远拿到最新鲜的姿态。】
 * 官    网 ： www.acecreator.com
 * 淘    宝 ： acecreator.taobao.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#ifndef __M33_RING_BUFF_H__
#define __M33_RING_BUFF_H__

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    uint8_t  *pStorage;     // 静态分配的内存首地址
    uint32_t  elementSize;  // 元素大小：传 IMU 时为 sizeof(TImuData)；传 GPS 字节时为 1
    uint32_t  capacity;     // 容量 (必须是 2 的幂次方，如 64, 512...)
    volatile uint32_t head; // 写入索引
    volatile uint32_t tail; // 读取索引
} M33RingBuff_t;

/**
 * @brief 初始化环形缓冲区
 */
void M33RingBuff_Init(M33RingBuff_t *rb, void *storage, uint32_t elementSize, uint32_t capacity);

/**
 * @brief 单个元素压入 (适用于 IMU 帧等定长对象)
 */
bool M33RingBuff_Push(M33RingBuff_t *rb, const void *pElement);

/**
 * @brief 单个元素弹出 (适用于 IMU 帧等定长对象，带关中断保护)
 */
bool M33RingBuff_Pop(M33RingBuff_t *rb, void *pElement);

/**
 * @brief 连续块写入 (适用于 GPS / 串口等字节流，elementSize 必须为 1)
 * @return 实际成功写入的字节数
 */
uint32_t M33RingBuff_WriteBlock(M33RingBuff_t *rb, const void *pData, uint32_t len);

/**
 * @brief 连续块读取 (适用于 GPS / 串口等字节流)
 * @return 实际成功读取的字节数
 */
uint32_t M33RingBuff_ReadBlock(M33RingBuff_t *rb, void *pBuffer, uint32_t len);

/**
 * @brief 获取当前可读的元素数或字节数
 */
uint32_t M33RingBuff_GetAvailable(const M33RingBuff_t *rb);

/**
 * @brief 清空缓冲区
 */
void M33RingBuff_Flush(M33RingBuff_t *rb);

#endif /* __M33_RING_BUFF_H__ */

