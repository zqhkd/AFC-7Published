/*
 * shm_evtlog_dump.c —— 读 M33 事件日志环形队列 (SHM 分区11) 并解码打印
 *
 * 物理地址：0x812F9000(SHM锚点) + 0x28C0(分区11偏移) = 0x812FB8C0
 *   控制头 TEventLogHeader(16B: Tail, Head, Reserve[2])
 *   帧池 1023 条 TEventLogFrame(16B) 紧随其后
 * 帧类型：1=SysRunPID(轨迹) 2/3/4=HardFault现场 5=总线故障 6=RTOS告警 7=状态跃迁
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <errno.h>

#define SHM_BASE      0x812F9000UL
#define LOG_OFF       0x28C0UL
#define LOG_BASE      (SHM_BASE + LOG_OFF)   /* 0x812FB8C0 */
#define LOG_SIZE      16384UL
#define MAX_CNT       ((LOG_SIZE - 16) / 16)  /* 1023 */

/* 与 LogSysRunSts.h 严格同构 */
typedef struct {
    volatile uint32_t Tail;
    volatile uint32_t Head;
    uint32_t Reserve[2];
} __attribute__((packed)) EvtHeader;

typedef struct {
    uint64_t t_us;
    uint32_t seq;
    uint8_t  type;
    uint8_t  ovw;
    uint16_t pad;
    uint8_t  payload[8];
} __attribute__((packed)) EvtFrame;

static const char *type_name(uint8_t t) {
    switch (t) {
        case 1: return "PID";
        case 2: return "HF_REG1(PC,LR)";
        case 3: return "HF_REG2(xPSR,R12)";
        case 4: return "HF_REG3(R0,R1)";
        case 5: return "BUS_FAULT";
        case 6: return "RTOS_WARN";
        case 7: return "STATE_TRANS";
        default: return "?";
    }
}

static const char *usercode_name(uint8_t c) {
    switch (c) {
        case 0: return "USER_INIT_HAL";
        case 1: return "USER_INIT_IDLE";
        case 2: return "USER_INIT_WAITPARA";
        case 3: return "USER_INIT_ESC";
        case 4: return "USER_INIT_OK";
        case 5: return "USER_INIT_WAIT_HW_PARA";
        case 6: return "USER_INIT_HW_PARA_OK";
        case 7: return "USER_INIT_WAIT_CTRL_PARA";
        case 8: return "USER_INIT_SIMULINK_PARA_OK";
        case 50: return "USER_RUN_SENSOR";
        case 51: return "USER_RUN_ALG";
        case 100: return "USER_ERR_PARA";
        case 101: return "USER_ERR_SENSOR";
        case 102: return "USER_ERR_TASK";
        case 103: return "USER_ERR_HW_PARA";
        case 104: return "USER_ERR_SIMULINK_PARA";
        default: return "?";
    }
}

int main(void)
{
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return 1; }

    /* 整块 SHM 从 0x812F9000 起映射 32KB */
    void *base = mmap(NULL, 0x8000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, SHM_BASE);
    if (base == MAP_FAILED) { perror("mmap"); return 1; }

    volatile EvtHeader *hdr = (volatile EvtHeader *)((uint8_t *)base + LOG_OFF);
    volatile EvtFrame *pool = (volatile EvtFrame *)((uint8_t *)base + LOG_OFF + 16);

    uint32_t tail = hdr->Tail;
    uint32_t head = hdr->Head;
    uint32_t n = (tail >= head) ? (tail - head) : 0;

    printf("EventLog @0x%08lx  Tail=%u Head=%u  pending=%u\n",
           (unsigned long)LOG_BASE, tail, head, n);

    if (n == 0) {
        printf("(空日志：要么没跑过，要么已被 A35 消费，要么首跑直接死在写日志之前)\n");
    }

    uint32_t show = n > 64 ? n - 64 : 0;  /* 只打印最后 64 条 */
    for (uint32_t i = show; i < n; i++) {
        uint32_t idx = (head + i) % MAX_CNT;
        const volatile EvtFrame *f = &pool[idx];
        printf("[%4u] type=%d(%-14s) seq=%u ovw=%u t=%llu  ",
               i, f->type, type_name(f->type), f->seq, f->ovw,
               (unsigned long long)f->t_us);
        if (f->type == 1) {
            uint16_t file = *(const uint16_t *)&f->payload[0];
            uint16_t line = *(const uint16_t *)&f->payload[2];
            uint8_t  fn   = f->payload[4];
            uint8_t  uc   = f->payload[5];
            printf("File=%u Line=%u Func=%u Code=%d(%s)",
                   file, line, fn, uc, usercode_name(uc));
        } else if (f->type >= 2 && f->type <= 4) {
            uint32_t r1 = *(const uint32_t *)&f->payload[0];
            uint32_t r2 = *(const uint32_t *)&f->payload[4];
            printf("0x%08x 0x%08x", r1, r2);
        } else if (f->type == 5) {
            uint16_t bus = *(const uint16_t *)&f->payload[0];
            uint16_t err = *(const uint16_t *)&f->payload[2];
            uint32_t reg = *(const uint32_t *)&f->payload[4];
            printf("bus=%u err=0x%04x reg=0x%08x", bus, err, reg);
        } else if (f->type == 6 || f->type == 7) {
            uint16_t task = *(const uint16_t *)&f->payload[0];
            uint16_t warn = *(const uint16_t *)&f->payload[2];
            uint32_t det  = *(const uint32_t *)&f->payload[4];
            printf("task=%u warn=%u det=0x%08x", task, warn, det);
        } else {
            printf("raw=%02x%02x%02x%02x%02x%02x%02x%02x",
                   f->payload[0], f->payload[1], f->payload[2], f->payload[3],
                   f->payload[4], f->payload[5], f->payload[6], f->payload[7]);
        }
        printf("\n");
    }

    munmap(base, 0x8000);
    close(fd);
    return 0;
}
