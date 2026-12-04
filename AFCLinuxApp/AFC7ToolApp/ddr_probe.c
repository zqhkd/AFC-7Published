/*
 * ddr_probe.c —— A35 侧 DDR/M33 carveout 探测工具（每地址单独 mmap 一页）
 *
 * 用法：
 *   ./ddr_probe              # 探测一组关键地址
 *   ./ddr_probe 0x812f9000   # 只探测单个地址
 *
 * 与 AFC7SharedMemMap.c 完全相同的做法：open("/dev/mem") + 对每个物理地址单独
 * mmap 一页(4KB 对齐)，读一个 32 位字。捕获 SIGBUS/SIGSEGV，stdout 无缓冲。
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <signal.h>
#include <setjmp.h>
#include <errno.h>

#define PAGE_SZ 4096UL

static sigjmp_buf jmp;
static volatile uintptr_t g_fault;
static volatile int g_sig;

static void on_fault(int sig, siginfo_t *si, void *ctx)
{
    (void)ctx;
    g_sig = sig;
    g_fault = (uintptr_t)si->si_addr;
    siglongjmp(jmp, 1);
}

static int probe_one(int fd, uintptr_t a)
{
    uintptr_t page = a & ~(PAGE_SZ - 1);
    size_t   off   = a - page;

    void *p = mmap(NULL, PAGE_SZ, PROT_READ | PROT_WRITE, MAP_SHARED, fd, page);
    if (p == MAP_FAILED) {
        printf("0x%08lx  MMAP-FAIL (%s)\n", (unsigned long)a, strerror(errno));
        fflush(stdout);
        return -1;
    }

    volatile uint32_t *wp = (volatile uint32_t *)((uint8_t *)p + off);
    uint32_t v = 0;
    g_fault = 0; g_sig = 0;

    if (sigsetjmp(jmp, 1) == 0) {
        v = *wp;
        printf("0x%08lx  READ       0x%08x\n", (unsigned long)a, v);
    } else {
        printf("0x%08lx  FAULT(%s)  fault@0x%08lx\n", (unsigned long)a,
               g_sig == SIGBUS ? "SIGBUS" : "SIGSEGV", (unsigned long)g_fault);
    }
    fflush(stdout);

    munmap(p, PAGE_SZ);
    return 0;
}

int main(int argc, char **argv)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_sigaction = on_fault;
    sa.sa_flags = SA_SIGINFO;
    sigaction(SIGBUS, &sa, NULL);
    sigaction(SIGSEGV, &sa, NULL);

    setvbuf(stdout, NULL, _IONBF, 0);

    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { perror("open /dev/mem"); return 1; }
    fprintf(stderr, "open /dev/mem OK\n");

    if (argc > 1) {
        char *end = NULL;
        unsigned long a = strtoul(argv[1], &end, 0);
        if (end && *end == '\0') { int r = probe_one(fd, a); close(fd); return r; }
        fprintf(stderr, "usage: %s [addr]\n", argv[0]);
        close(fd);
        return 1;
    }

    static const uintptr_t addrs[] = {
        0x812f9000UL, /* SHM 分区锚点 —— A35 程序正常读它，作对照 */
        0x80100000UL, 0x80100800UL, 0x801031dcUL, 0x8010abf0UL, 0x80155540UL,
        0x80a00000UL, 0x80a000d0UL, 0x80a14460UL, 0x81200000UL,
    };
    for (size_t i = 0; i < sizeof(addrs) / sizeof(addrs[0]); i++)
        probe_one(fd, addrs[i]);

    close(fd);
    return 0;
}
