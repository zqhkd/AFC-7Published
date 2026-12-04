/*****************************************************************************
 * 文 件 名  ： A35LinuxShareMemTest.c
 * 描    述  ： A35侧 异构内存收发验证控制台 (适配 Header-Only 驱动架构)
 *****************************************************************************/
#define _FILE_OFFSET_BITS 64 
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <time.h>
#include <sys/time.h>

#include "LogSysRunSts.h"
#include "AFC7SharedMemMap.h"

// 必须定义与 M33 一致的 Payload 结构体
typedef struct __attribute__((packed)) {
    float    ControlVal1;
    float    ControlVal2;
    uint32_t StatusCode;
    uint32_t Reserve[5];
} TTestPayload;

TEnvelopeHeader localHeader; // 本地帧头快照

int A35LinuxShareMemTest(void) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return -1; }

    // 映射整个 64KB 物理内存
    void *map_base = mmap(NULL, SHM_TOTAL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)SHM_BASE_ADDR);
    if (map_base == MAP_FAILED) { perror("mmap"); close(fd); return -1; }

    // 适配 Header-Only 架构：根据偏移计算 Payload 起始地址
    // A35 向 M33 写数据区: OFS_GCS_CMD
    // A35 从 M33 读数据区: OFS_NAV_OUT
    volatile void *pTxPayload = (uint8_t*)map_base + OFS_GCS_CMD + sizeof(TEnvelopeHeader);
    volatile void *pRxPayload = (uint8_t*)map_base + OFS_NAV_OUT + sizeof(TEnvelopeHeader);

    SHMFrameClear(pTxPayload, sizeof(TTestPayload));
    SHMFrameClear(pRxPayload, sizeof(TTestPayload));

    TTestPayload myData;
    int mode = 0;

    while(1) {
        printf("\n[A35测试台] 请输入测试模式 (1:写单包, 2:读单包, 3:压测发, 4:压测收, 5:事件流监测, 0:退出): ");
        if (scanf("%d", &mode) != 1) { while(getchar()!='\n'); continue; }
        if (mode == 0) break;

        switch(mode) {
            case 1: // 验证A35写，M33读
                myData.ControlVal1 = 123.456f;
                myData.StatusCode = 0xAABBCCDD;
                SHMWriteData(pTxPayload, &myData, sizeof(TTestPayload));
                printf(">>> [写入] 已发送数据给 M33.\n");
                break;

            case 2: // 验证M33写，A35读
                if (SHMReadData(&localHeader, &myData, pRxPayload, sizeof(TTestPayload))) {
                    printf(">>> [成功] 读取到 M33 数据: Status=0x%08X, Val1=%f\n", myData.StatusCode, myData.ControlVal1);
                } else {
                    printf(">>> [警告] M33 尚未合闸 (LatchFlag=OPEN)\n");
                }
                break;

            case 3: // 压力测试：向 M33 狂轰滥炸 (A35 Tx)
                printf(">>> [压测] 开始发送 10000 帧...\n");
                for(int i = 1; i <= 10000; i++) {
                    myData.StatusCode = 0xA0000000 + i;
                    SHMWriteData(pTxPayload, &myData, sizeof(TTestPayload));
                    usleep(1000); 
                }
                printf(">>> [结束] 发送完成!\n");
                break;

            case 4: // 压力测试：接收 M33 的狂轰滥炸 (A35 Rx)
                printf(">>> [压测] 开始接收并校验 (等待 M33 数据)...\n");
                uint32_t rxCnt = 0, dropCnt = 0, errCnt = 0;
                uint32_t lastSeq = 0; 
                uint32_t timeout = 0;

                while (1) {
                    if (SHMReadData(&localHeader, &myData, pRxPayload, sizeof(TTestPayload))) {
                        uint32_t currentSeq = localHeader.FrameSeq;
                        
                        // 1. 首帧与中途丢帧处理
                        if (rxCnt == 0) {
                            if (currentSeq > 1) dropCnt += (currentSeq - 1);
                        } else {
                            if (currentSeq > lastSeq + 1) dropCnt += (currentSeq - lastSeq - 1);
                        }
                        
                        // 2. 实时校验：只认当前帧对错
                        if (myData.StatusCode != (0xB0000000 + currentSeq)) errCnt++;
                        
                        lastSeq = currentSeq;
                        rxCnt++;
                        timeout = 0;
                        
                        // 🚨 修正：收到终点帧，测试完美落幕
                        if (currentSeq >= 10000) {
                            break;
                        }
                    } else {
                        usleep(100); 
                        timeout++;
                        if (timeout > 20000) {
                            printf("\n>>> [告警] 数据流超时中断\n");
                            break;
                        }
                    }
                }
                printf("==========================================\n");
                printf(">>> [运行结果] 实际接收帧数 rxCnt  : %d\n", rxCnt);
                printf(">>> [运行结果] 错过/丢包数  dropCnt: %d\n", dropCnt);
                printf(">>> [运行结果] 错乱坏包数   errCnt : %d\n", errCnt);
                printf("==========================================\n");
                break;
            case 5: // 事件流监测 (A35 读取 M33 的 RingBuffer)
                printf(">>> [事件流] 开始解析日志...\n");
                // 映射 RingBuffer 区
                volatile TEventLogHeader *pLogHeader = (TEventLogHeader *)((uint8_t*)map_base + OFS_EVENT_LOG);
                volatile TEventLogFrame  *pLogPool   = (TEventLogFrame *)((uint8_t*)map_base + OFS_EVENT_LOG + sizeof(TEventLogHeader));
                
                static uint32_t localA35Head = 0; // A35 本地读取指针
                uint32_t tail = pLogHeader->Tail;

                // 🚨 【核心防错】：如果 M33 写得太快发生追尾，A35 必须放弃已经被覆盖的旧数据，直接跳到当前存活的最老数据处
                if (tail > localA35Head + MAX_EVENT_LOG_CNT) {
                    localA35Head = tail - MAX_EVENT_LOG_CNT;
                }

                uint32_t readCnt = 0;
                while (localA35Head < tail) {
                    uint32_t index = localA35Head % MAX_EVENT_LOG_CNT;
                    volatile TEventLogFrame *pFrame = &pLogPool[index];
                    
                    printf("[LOG %d] Type:0x%02X", localA35Head, pFrame->FrameType);

                    // 🚨 【多态解析】：根据不同的 FrameType，强转并打印具体的业务载荷
                    switch (pFrame->FrameType) {
                        case LOG_TYPE_PID: // 0x01
                            printf(" => [运行轨迹] File:%d, Func:%d, Line:%d, Code:%d", 
                                pFrame->Payload.SysRunPID.FileNo,
                                pFrame->Payload.SysRunPID.FuncNo,
                                pFrame->Payload.SysRunPID.LineNum,
                                pFrame->Payload.SysRunPID.UserCode);
                            break;
                            
                        case LOG_TYPE_HARDFAULT_REG1: // 0x02
                            printf(" => [死机现场1] PC: 0x%08X, LR: 0x%08X", 
                                pFrame->Payload.HardFault.RegVal1, 
                                pFrame->Payload.HardFault.RegVal2);
                            break;
                            
                        case LOG_TYPE_HARDFAULT_REG2: // 0x03
                            printf(" => [死机现场2] xPSR: 0x%08X, R12: 0x%08X", 
                                pFrame->Payload.HardFault.RegVal1, 
                                pFrame->Payload.HardFault.RegVal2);
                            break;
                            
                        case LOG_TYPE_HARDFAULT_REG3: // 0x04
                            printf(" => [死机现场3] R0: 0x%08X, R1: 0x%08X", 
                                pFrame->Payload.HardFault.RegVal1, 
                                pFrame->Payload.HardFault.RegVal2);
                            break;
                            
                        case LOG_TYPE_BUS_FAULT: // 0x05
                            printf(" => [外设故障] BusID:%d, ErrCode:0x%02X, RegDump:0x%08X", 
                                pFrame->Payload.BusError.BusId,
                                pFrame->Payload.BusError.ErrCode,
                                pFrame->Payload.BusError.RegDump);
                            break;
                            
                        default:
                            printf(" => [未知事件数据]");
                            break;
                    }

                    if (pFrame->OverWriterFlg) {
                        printf(" [!追尾覆写]");
                    }
                    printf("\n");
                    
                    localA35Head++;
                    readCnt++;
                }
                
                // 通知 M33: A35 已经读到了这里
                pLogHeader->Head = localA35Head; 
                
                if (readCnt == 0) {
                    printf(">>> 当前无新事件。\n");
                } else {
                    printf(">>> 本次共结算 %d 条事件。\n", readCnt);
                }
                break;
        }
    }

    munmap(map_base, SHM_TOTAL_SIZE);
    close(fd);
    return 0;
}