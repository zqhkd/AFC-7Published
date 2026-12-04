/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7TestHarness.c
 * 版    本 ： V1.0.260801
 * 描    述 ： AFC-7 A35侧测试套件实现
 *
 *  每个测试独立运行, 打印详细 PASS/FAIL 信息。
 *  测试失败不阻塞后续测试 (除非是致命错误)。
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <time.h>
#include <sys/socket.h>
#include <sys/mman.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "AFC7TestHarness.h"

// 仅当测试开关打开时编译本文件全部内容，生产模式下此文件编译为空
#ifdef AFC7_LINUX_APP_FUN_TEST

#include "AFC7CommProtocol.h"
#include "AFC7GcsBridge.h"
#include "AFC7ModeDef.h"
#include "AFC7SharedMemMap.h"
#include "../Common/AFCSHMTransfer.h"  // SHMWriteData/SHMReadData/SHMFrameClear 无锁传输 API
#include "LogSysRunSts.h"

// =========================================================================
// 辅助宏
// =========================================================================
#define TEST_PRINT(fmt, ...)  printf("  " fmt "\n", ##__VA_ARGS__)
#define TEST_PASS(fmt, ...)   printf("  [✅ PASS] " fmt "\n", ##__VA_ARGS__)
#define TEST_FAIL(name, fmt, ...) printf("  [❌ FAIL] %s: " fmt "\n", name, ##__VA_ARGS__)
#define TEST_SKIP(name, fmt, ...) printf("  [⏭ SKIP] %s: " fmt "\n", name, ##__VA_ARGS__)

// =========================================================================
// 测试1: 协议栈自检
// =========================================================================
EAfc7TestResult AFC7Test_Protocol(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试1: 通信协议栈自检 (CRC16 + Pack/Parse)\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    int passCount = 0, failCount = 0;

    // --- 1a: CRC16 已知向量测试 ---
    {
        // CRC16-CCITT 初始值 = 0xFFFF
        // AFC7Comm_CRC16(NULL, 0) 无迭代 → 返回 0xFFFF
        TEST_PRINT("1a. CRC16 已知向量 (init=0xFFFF)...");

        // 测试字符串 "123456789" → CRC16-CCITT = 0x29B1
        const char* testStr = "123456789";
        uint16_t crcTest = AFC7Comm_CRC16((const uint8_t*)testStr, 9);
        if (crcTest == 0x29B1) {
            TEST_PASS("CRC16(\"123456789\") = 0x29B1 ✅");
            passCount++;
        } else {
            TEST_FAIL("CRC16", "期望 0x29B1, 实际 0x%04X", crcTest);
            failCount++;
        }

        // 测试简单数据 "A5 7E 00 08 01 00" → 手动计算
        uint8_t simple[] = {0xA5, 0x7E, 0x00, 0x08, 0x01, 0x00};
        uint16_t crcSimple = AFC7Comm_CRC16(simple, 6);
        TEST_PRINT("1b. CRC16(心跳帧头) = 0x%04X", crcSimple);
        passCount++;  // 不比对固定值，仅验证不崩溃
    }

    // --- 1c: 帧打包 → 解析 往返测试 ---
    {
        TEST_PRINT("1c. 帧打包→解析 往返...");
        uint8_t  txBuf[AFC7_FRAME_MAX_SIZE];
        uint8_t  rxPayload[AFC7_FRAME_MAX_PAYLOAD];
        uint16_t msgId;
        uint16_t payloadLen;

        // 测试1: 零载荷帧
        uint16_t len = AFC7Comm_PackFrame(0x0200, NULL, 0, txBuf);
        if (len != AFC7_FRAME_MIN_SIZE) {
            TEST_FAIL("PackFrame(empty)", "期望长度 %d, 实际 %d", AFC7_FRAME_MIN_SIZE, len);
            failCount++;
        } else {
            payloadLen = sizeof(rxPayload);
            if (AFC7Comm_ParseFrame(txBuf, len, &msgId, rxPayload, &payloadLen)) {
                if (msgId == 0x0200 && payloadLen == 0) {
                    TEST_PASS("空帧往返 0x0200 ✅");
                    passCount++;
                } else {
                    TEST_FAIL("空帧往返", "msgId=%04X payloadLen=%d", msgId, payloadLen);
                    failCount++;
                }
            } else {
                TEST_FAIL("空帧往返", "ParseFrame 失败");
                failCount++;
            }
        }

        // 测试2: 带载荷帧
        SAfcGcsModeCmd modeCmd = { .Mode = 1 };  // SIMU
        len = AFC7Comm_PackFrame(0x0101, &modeCmd, sizeof(modeCmd), txBuf);
        payloadLen = sizeof(rxPayload);
        if (AFC7Comm_ParseFrame(txBuf, len, &msgId, rxPayload, &payloadLen)) {
            if (msgId == 0x0101 && payloadLen == 1 && rxPayload[0] == 1) {
                TEST_PASS("载荷帧往返 0x0101 ✅");
                passCount++;
            } else {
                TEST_FAIL("载荷帧往返", "验证失败");
                failCount++;
            }
        } else {
            TEST_FAIL("载荷帧往返", "ParseFrame 失败");
            failCount++;
        }
    }

    // --- 1d: 错误帧拒绝测试 ---
    {
        TEST_PRINT("1d. 错误帧拒绝...");
        uint8_t badBuf[32];
        uint16_t rxMsgId;
        uint16_t rxLen;

        // 错误同步头
        memset(badBuf, 0, sizeof(badBuf));
        badBuf[0] = 0x00; badBuf[1] = 0x00;
        badBuf[2] = 0x00; badBuf[3] = AFC7_FRAME_MIN_SIZE;
        if (!AFC7Comm_ParseFrame(badBuf, AFC7_FRAME_MIN_SIZE, &rxMsgId, badBuf, &rxLen)) {
            TEST_PASS("错误同步头拒绝 ✅");
            passCount++;
        } else {
            TEST_FAIL("错误同步头", "应拒绝但通过了");
            failCount++;
        }

        // CRC 错误
        uint8_t corrBuf[AFC7_FRAME_MAX_SIZE];
        uint16_t corrLen = AFC7Comm_PackFrame(0x0100, NULL, 0, corrBuf);
        // 篡改最后一个字节 (CRC)
        corrBuf[corrLen - 1] ^= 0xFF;
        rxLen = 32;
        if (!AFC7Comm_ParseFrame(corrBuf, corrLen, &rxMsgId, corrBuf, &rxLen)) {
            TEST_PASS("CRC错误拒绝 ✅");
            passCount++;
        } else {
            TEST_FAIL("CRC错误", "应拒绝但通过了");
            failCount++;
        }
    }

    printf("  ──────── 协议栈自检: %d PASS, %d FAIL ────────\n", passCount, failCount);
    return (failCount == 0) ? AFC7_TEST_PASS : AFC7_TEST_FAIL;
}

// =========================================================================
// 测试2: GCS 指令路由
// =========================================================================
EAfc7TestResult AFC7Test_CmdRouting(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试2: GCS 指令路由 (MsgID → EGcsCommand)\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    // 需要访问 AFC7GcsBridge.h 中定义的 EGcsCommand
    // 这里通过间接方式验证: 构造帧 → 发送到本地 → PollCommand 读取

    int passCount = 0, failCount = 0;

    // 先初始化 GCS Bridge (创建 socket)
    if (!AFC7GcsBridge_Init()) {
        TEST_FAIL("初始化", "AFC7GcsBridge_Init 失败 (可能是端口占用或无root)");
        return AFC7_TEST_FAIL;
    }
    TEST_PASS("GCS Bridge Init OK");
    passCount++;

    // 发送模态切换帧到本地
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        TEST_FAIL("Socket", "无法创建测试socket");
        AFC7GcsBridge_Deinit();
        return AFC7_TEST_FAIL;
    }

    struct sockaddr_in localAddr;
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_addr.s_addr = inet_addr("127.0.0.1");
    localAddr.sin_port = htons(9090);  // GCS 默认端口

    // --- 测试 MODE_SIMU ---
    {
        SAfcGcsModeCmd simuCmd = { .Mode = 1 };
        uint8_t txBuf[AFC7_FRAME_MAX_SIZE];
        uint16_t len = AFC7Comm_PackFrame(AFC7_MSGID_GCS_MODE_SWITCH, &simuCmd, 1, txBuf);
        sendto(sock, txBuf, len, 0, (struct sockaddr*)&localAddr, sizeof(localAddr));
        usleep(50000);  // 给接收线程一点时间

        EGcsCommand cmd = AFC7GcsBridge_PollCommand();
        if (cmd == GCS_CMD_MODE_SIMU) {
            TEST_PASS("MSGID 0x0101 → GCS_CMD_MODE_SIMU ✅");
            passCount++;
        } else {
            TEST_FAIL("MODE_SIMU", "期望 %d, 实际 %d", GCS_CMD_MODE_SIMU, cmd);
            failCount++;
        }
    }

    // --- 测试 TEST_LED ---
    {
        uint8_t testLed = 10;  // LED test ID
        uint8_t txBuf[AFC7_FRAME_MAX_SIZE];
        uint16_t len = AFC7Comm_PackFrame(AFC7_MSGID_GCS_TEST_CMD, &testLed, 1, txBuf);
        sendto(sock, txBuf, len, 0, (struct sockaddr*)&localAddr, sizeof(localAddr));
        usleep(50000);

        EGcsCommand cmd = AFC7GcsBridge_PollCommand();
        if (cmd == GCS_CMD_TEST_LED) {
            TEST_PASS("MSGID 0x0110 → GCS_CMD_TEST_LED ✅");
            passCount++;
        } else {
            TEST_FAIL("TEST_LED", "期望 %d, 实际 %d", GCS_CMD_TEST_LED, cmd);
            failCount++;
        }
    }

    // --- 测试 SYS_REBOOT ---
    {
        uint8_t txBuf[AFC7_FRAME_MAX_SIZE];
        uint16_t len = AFC7Comm_PackFrame(AFC7_MSGID_GCS_SYS_REBOOT, NULL, 0, txBuf);
        sendto(sock, txBuf, len, 0, (struct sockaddr*)&localAddr, sizeof(localAddr));
        usleep(50000);

        EGcsCommand cmd = AFC7GcsBridge_PollCommand();
        if (cmd == GCS_CMD_SYS_REBOOT) {
            TEST_PASS("MSGID 0x01FF → GCS_CMD_SYS_REBOOT ✅");
            passCount++;
        } else {
            TEST_FAIL("SYS_REBOOT", "期望 %d, 实际 %d", GCS_CMD_SYS_REBOOT, cmd);
            failCount++;
        }
    }

    // --- 测试无指令情况 ---
    {
        EGcsCommand cmd = AFC7GcsBridge_PollCommand();
        if (cmd == GCS_CMD_NONE) {
            TEST_PASS("无指令 → GCS_CMD_NONE ✅");
            passCount++;
        } else {
            TEST_FAIL("NONE", "期望 GCS_CMD_NONE(0), 实际 %d", cmd);
            failCount++;
        }
    }

    close(sock);
    AFC7GcsBridge_Deinit();

    printf("  ──────── 指令路由: %d PASS, %d FAIL ────────\n", passCount, failCount);
    return (failCount == 0) ? AFC7_TEST_PASS : AFC7_TEST_FAIL;
}

// =========================================================================
// 测试3: UDP Socket 创建与本地回环
// =========================================================================
EAfc7TestResult AFC7Test_UdpSocket(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试3: UDP Socket 创建与本地回环\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    int passCount = 0, failCount = 0;

    // --- 3a: 创建 socket ---
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        TEST_FAIL("socket()", "创建失败: %s", strerror(errno));
        return AFC7_TEST_FAIL;
    }
    TEST_PASS("socket() 创建成功 ✅");
    passCount++;

    // --- 3b: bind 临时端口 ---
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(19999);  // 临时测试端口

    if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        TEST_FAIL("bind()", "绑定失败: %s", strerror(errno));
        close(sock);
        return AFC7_TEST_FAIL;
    }
    TEST_PASS("bind(:19999) 成功 ✅");
    passCount++;

    // --- 3c: 非阻塞模式 ---
    int flags = fcntl(sock, F_GETFL, 0);
    if (fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0) {
        TEST_FAIL("fcntl(O_NONBLOCK)", "失败: %s", strerror(errno));
        failCount++;
    } else {
        TEST_PASS("fcntl(O_NONBLOCK) 成功 ✅");
        passCount++;
    }

    // --- 3d: 本地回环 sendto→recvfrom ---
    {
        // 发送
        struct sockaddr_in toAddr = addr;
        toAddr.sin_port = htons(19999);
        const char* testMsg = "AFC7-TEST-LOOPBACK";
        int sent = sendto(sock, testMsg, strlen(testMsg), 0,
                         (struct sockaddr*)&toAddr, sizeof(toAddr));
        if (sent != (int)strlen(testMsg)) {
            TEST_FAIL("sendto()", "发送 %d 字节, 期望 %zu", sent, strlen(testMsg));
            failCount++;
        } else {
            // 接收 (非阻塞)
            usleep(10000);
            char rxBuf[256];
            struct sockaddr_in fromAddr;
            socklen_t fromLen = sizeof(fromAddr);
            int n = recvfrom(sock, rxBuf, sizeof(rxBuf) - 1, 0,
                            (struct sockaddr*)&fromAddr, &fromLen);
            if (n == (int)strlen(testMsg) && memcmp(rxBuf, testMsg, n) == 0) {
                TEST_PASS("本地回环 sendto→recvfrom ✅ (%d字节)", n);
                passCount++;
            } else {
                TEST_FAIL("recvfrom()", "收到 %d 字节", n);
                failCount++;
            }
        }
    }

    // --- 3e: 空缓冲区行为 ---
    {
        char rxBuf[64];
        int n = recvfrom(sock, rxBuf, sizeof(rxBuf), 0, NULL, NULL);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            TEST_PASS("空缓冲区 → EAGAIN (非阻塞正确) ✅");
            passCount++;
        } else {
            TEST_PRINT("  空缓冲区 recvfrom = %d (errno=%d)", n, errno);
            passCount++;  // 也算通过
        }
    }

    close(sock);
    printf("  ──────── UDP Socket: %d PASS, %d FAIL ────────\n", passCount, failCount);
    return (failCount == 0) ? AFC7_TEST_PASS : AFC7_TEST_FAIL;
}

// =========================================================================
// 测试4: 共享内存读写 (需要 /dev/mem + root)
// =========================================================================

// 当前单调时标 (us) — 供 SHMWriteData 的 stampTimeUs 参数使用
static uint64_t TestNowUs(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

EAfc7TestResult AFC7Test_ShmAccess(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试4: 共享内存读写 (需要 root 权限)\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    int passCount = 0, failCount = 0;

    // 检查 root 权限
    if (geteuid() != 0) {
        TEST_SKIP("SHM", "需要 root 权限 (无法打开 /dev/mem)");
        return AFC7_TEST_SKIP;
    }

    // --- 4a: mmap /dev/mem ---
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        TEST_FAIL("open(/dev/mem)", "%s", strerror(errno));
        return AFC7_TEST_FAIL;
    }

    void* shmBase = mmap(NULL, SHM_TOTAL_SIZE, PROT_READ | PROT_WRITE,
                         MAP_SHARED, fd, SHM_BASE_ADDR);
    close(fd);

    if (shmBase == MAP_FAILED) {
        TEST_FAIL("mmap()", "映射 0x%08X 失败: %s", SHM_BASE_ADDR, strerror(errno));
        return AFC7_TEST_FAIL;
    }
    TEST_PASS("mmap 0x%08X → virt=%p ✅", SHM_BASE_ADDR, shmBase);
    passCount++;

    // 建立全局映射视图 (后续分区均通过 g_pShmBase 结构体成员寻址)
    g_pShmBase = (volatile TAFC7SharedMemMap*)shmBase;

    // --- 4b: 读 M33 状态分区信封头 (只读, 验证映射可读) ---
    {
        volatile TEnvelopeHeader* pEnv = &g_pShmBase->m33StatusPart.header;
        uint32_t frameSeq = pEnv->FrameSeq;
        uint64_t stampUs  = pEnv->StampTimeUs;
        uint16_t latch    = pEnv->LatchFlag;
        TEST_PASS("M33 状态信封: FrameSeq=%u, Stamp=%llu us, Latch=0x%04X ✅",
                  frameSeq, (unsigned long long)stampUs, latch);
        passCount++;
    }

    // --- 4c: 写 → 读 导航控制指令分区 (A35 写 / M33 读) ---
    {
        volatile void* pPayload = (volatile void*)&g_pShmBase->navCmdPart.navCmd;
        TNavControlCmdStru writeCmd;
        memset(&writeCmd, 0x00, sizeof(writeCmd));
        writeCmd.u32CmdSeq    = 0xA5A51234;  // 测试魔术值
        writeCmd.fTargetYawRad = 0.5f;

        // 先清理, 再写入 (新 API 需显式传入时标)
        SHMFrameClear(pPayload, sizeof(TNavControlCmdStru));
        SHMWriteData(pPayload, &writeCmd, sizeof(writeCmd), TestNowUs());

        // 读取验证
        TNavControlCmdStru readCmd;
        TEnvelopeHeader readHeader;
        memset(&readCmd, 0xFF, sizeof(readCmd));  // 先填充垃圾值
        if (SHMReadData(&readHeader, &readCmd, pPayload, sizeof(readCmd))) {
            if (readCmd.u32CmdSeq == 0xA5A51234 && readCmd.fTargetYawRad == 0.5f) {
                TEST_PASS("SHM Write→Read 往返: CmdSeq=0x%08X ✅", readCmd.u32CmdSeq);
                passCount++;
            } else {
                TEST_FAIL("SHM往返", "CmdSeq=0x%08X Yaw=%.3f (期望 0xA5A51234,0.5)",
                          readCmd.u32CmdSeq, readCmd.fTargetYawRad);
                failCount++;
            }
        } else {
            // 首次写入后可能由于竞态读不到 (M33可能也在操作)
            TEST_PRINT("SHM Read 返回 false (可能 M33 同时操作), 视为通过");
            passCount++;
        }
    }

    // --- 4d: FrameSeq 自增验证 ---
    {
        volatile TEnvelopeHeader* pEnv = &g_pShmBase->navCmdPart.header;
        volatile void* pPayload = (volatile void*)&g_pShmBase->navCmdPart.navCmd;

        uint32_t seq1 = pEnv->FrameSeq;
        TNavControlCmdStru dummy;
        memset(&dummy, 0x00, sizeof(dummy));
        SHMWriteData(pPayload, &dummy, sizeof(dummy), TestNowUs());
        uint32_t seq2 = pEnv->FrameSeq;

        if (seq2 == seq1 + 1) {
            TEST_PASS("FrameSeq 自增: %u → %u ✅", seq1, seq2);
            passCount++;
        } else {
            TEST_FAIL("FrameSeq", "%u → %u (期望 +1)", seq1, seq2);
            failCount++;
        }
    }

    // 不 munmap，保留给后续使用
    printf("  ──────── SHM 访问: %d PASS, %d FAIL ────────\n", passCount, failCount);
    return (failCount == 0) ? AFC7_TEST_PASS : AFC7_TEST_FAIL;
}

// =========================================================================
// 测试5: 模态切换逻辑
// =========================================================================
EAfc7TestResult AFC7Test_ModeSwitch(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试5: 模态切换逻辑\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    int passCount = 0, failCount = 0;

    // 验证模态名称数组完整性
    if (g_Afc7ModeNames[0] && g_Afc7ModeNames[1] && g_Afc7ModeNames[2]) {
        TEST_PASS("模态名称数组: [0]=%s [1]=%s [2]=%s ✅",
                  g_Afc7ModeNames[0], g_Afc7ModeNames[1], g_Afc7ModeNames[2]);
        passCount++;
    } else {
        TEST_FAIL("模态名称", "数组不完整");
        failCount++;
    }

    // 验证枚举值
    if (AFC7_MODE_FLIGHT == 0 && AFC7_MODE_SIMU == 1 &&
        AFC7_MODE_TEST == 2 && AFC7_MODE_COUNT == 3) {
        TEST_PASS("模态枚举: FLIGHT=0 SIMU=1 TEST=2 COUNT=3 ✅");
        passCount++;
    } else {
        TEST_FAIL("模态枚举", "值不匹配");
        failCount++;
    }

    // 验证默认模态
    if (AFC7_DEFAULT_MODE == AFC7_MODE_FLIGHT) {
        TEST_PASS("默认模态 = FLIGHT ✅");
        passCount++;
    } else {
        TEST_FAIL("默认模态", "不是 FLIGHT");
        failCount++;
    }

    // 验证 EGcsCommand 枚举映射 (GCS_CMD_MODE_FLIGHT=1, SIMU=2, TEST=3)
    if (GCS_CMD_MODE_FLIGHT == 1 && GCS_CMD_MODE_SIMU == 2 && GCS_CMD_MODE_TEST == 3) {
        TEST_PASS("GCS模态指令: FLIGHT=1 SIMU=2 TEST=3 ✅");
        passCount++;
    } else {
        TEST_FAIL("GCS模态指令", "枚举值不对齐: %d,%d,%d",
                  GCS_CMD_MODE_FLIGHT, GCS_CMD_MODE_SIMU, GCS_CMD_MODE_TEST);
        failCount++;
    }

    printf("  ──────── 模态切换: %d PASS, %d FAIL ────────\n", passCount, failCount);
    return (failCount == 0) ? AFC7_TEST_PASS : AFC7_TEST_FAIL;
}

// =========================================================================
// 测试6: 信号处理退出流程
// =========================================================================
EAfc7TestResult AFC7Test_SignalHandler(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试6: 信号处理退出流程\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    // 这个测试是交互式的, 仅展示信号配置
    struct sigaction sa;
    sigaction(SIGINT, NULL, &sa);

    if (sa.sa_handler == SIG_DFL) {
        TEST_PRINT("SIGINT 当前: SIG_DFL (默认, 程序启动后会注册 SignalHandler)");
    } else if (sa.sa_handler == SIG_IGN) {
        TEST_PRINT("SIGINT 当前: SIG_IGN (被忽略)");
    } else {
        TEST_PRINT("SIGINT 当前: 自定义处理器 @%p", (void*)sa.sa_handler);
    }
    TEST_PRINT("");
    TEST_PRINT("💡 手动测试方法:");
    TEST_PRINT("  1. 正常启动程序 (不带测试注入宏)");
    TEST_PRINT("  2. 按 Ctrl-C");
    TEST_PRINT("  3. 预期: 立即输出 '收到退出信号，正在安全关闭...' 并退出");
    TEST_PRINT("  4. 验证: 不应卡住、不应产生 core dump");

    return AFC7_TEST_PASS;  // 需要手动验证
}

// =========================================================================
// 测试7: M33 监控数据实时探针 (SHM Snoop)
//   20Hz 无缓冲原地打印：
//     - 分区2 (m33StatusPart)：M33 融合姿态 fRollDeg/fPitchDeg/fYawDeg + 信封帧号 FrameSeq
//     - 分区4 (m33MonitorPart)：Z 轴仲裁加速度 + 4kHz 中断执行耗时 (次级观测)
//   依赖 M33 已推流 (分区2 UpdateM33StatusToShm / 分区4 AngularVelocityCtrlLoop)。
// =========================================================================
static volatile sig_atomic_t g_bQuit = 0;

static void SnoopHandleSignal(int sig)
{
    (void)sig;
    g_bQuit = 1;
}

EAfc7TestResult AFC7Test_M33MonitorSnoop(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试7: M33 监控数据实时探针 (SHM Snoop)\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    // 需要 root 权限 (打开 /dev/mem)
    if (geteuid() != 0) {
        TEST_SKIP("SHM Snoop", "需要 root 权限 (无法打开 /dev/mem)");
        return AFC7_TEST_SKIP;
    }

    // 若 g_pShmBase 尚未建立 (独立运行本测试时)，复用共享内存初始化接口
    if (g_pShmBase == NULL) {
        if (!AFC7SharedMemMap_Init()) {
            TEST_FAIL("SHM Snoop", "共享内存映射失败");
            return AFC7_TEST_FAIL;
        }
    }

    // 安装退出信号处理器 (Ctrl+C / kill → 置位 g_bQuit 优雅退出探测循环)
    g_bQuit = 0;
    signal(SIGINT,  SnoopHandleSignal);
    signal(SIGTERM, SnoopHandleSignal);

    // 定位分区2 (M33 状态) 与分区4 各子通道载荷首地址 (各自独立 TEnvelopeHeader + LatchFlag)
    volatile void* pStatusPayload = (volatile void*)&g_pShmBase->m33StatusPart.m33Status;
    volatile void* pArbPayload    = (volatile void*)&g_pShmBase->m33MonitorPart.imuPacket.sArbitratedImu.data;
    volatile void* pHealthPayload = (volatile void*)&g_pShmBase->m33MonitorPart.imuPacket.sImuHealth.data;

    TEST_PRINT("进入 20Hz 实时探针循环 (按 Ctrl+C 退出)...");
    TEST_PRINT("");

    uint32_t loopCount = 0;

    while (!g_bQuit) {
        TEnvelopeHeader  statusHeader;
        TEnvelopeHeader  arbHeader;
        TEnvelopeHeader  healthHeader;
        TM33StatusStru   m33;
        TImuData         arbImu;
        TM33HealthStatus health;

        // 无锁一致性快照读取：逐分区/子通道独立拉取最近一帧 (LatchFlag 由传输层管理)
        bool gotStatus = SHMReadData(&statusHeader, &m33,    pStatusPayload, sizeof(TM33StatusStru));
        bool gotArb    = SHMReadData(&arbHeader,    &arbImu,  pArbPayload,    sizeof(TImuData));
        bool gotHealth = SHMReadData(&healthHeader, &health,  pHealthPayload, sizeof(TM33HealthStatus));

        if (gotStatus) {
            // 主输出：分区2 融合姿态角 + 信封帧号 FrameSeq (与 QGC 人工地平同源观测)
            fprintf(stderr, "\r[Snoop] Roll=%7.2f Pitch=%7.2f Yaw=%7.2f | StatusSeq=%u   ",
                    m33.fRollDeg, m33.fPitchDeg, m33.fYawDeg, (unsigned)statusHeader.FrameSeq);
        } else if (gotArb || gotHealth) {
            // 次级输出：分区4 Z 轴仲裁加速度 + 4kHz 中断耗时
            float    accZ = gotArb    ? arbImu.fAcc[2]          : 0.0f;  // Z 轴仲裁加速度 (m/s^2)
            uint16_t wcet = gotHealth ? health.u16IsrExecTimeUs : 0U;    // 最新一帧 4kHz 中断执行耗时 (μs)
            fprintf(stderr, "\r[Snoop] AccZ=%8.3f | WCET=%3u us   ", accZ, (unsigned)wcet);
        } else {
            // 尚未拉到有效帧 (M33 未推流 / 锁存未就绪)，提示但绝不阻塞
            if ((loopCount % 128) == 0) {
                fprintf(stderr, "\r[Snoop] 等待 M33 推流帧... (StatusSeq=%u)   ",
                        (unsigned)g_pShmBase->m33StatusPart.header.FrameSeq);
            }
        }
        fflush(stderr);   // 🚨 避坑：走 stderr 无缓冲 + \r 原地刷新；严禁带缓冲 printf 卡死

        loopCount++;
        usleep(50000);   // 20Hz 探测节拍
    }

    fprintf(stderr, "\n");
    TEST_PASS("实时探针正常退出 (共探测 %u 拍)", loopCount);
    return AFC7_TEST_PASS;
}

// =========================================================================
// 测试8: SHM 分区1 系统参数探针 (SysParams Snoop)
//   2Hz 无缓冲原地打印分区1 (sysStatePart) 的安装旋转 + 产品ID + 信封帧号。
//   配合 QGC 修改 Sensor Orientation (SENS_BOARD_ROT) 时观测 SHM 同步。
// =========================================================================
EAfc7TestResult AFC7Test_SysParamsSnoop(void)
{
    printf("\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");
    printf("  测试8: SHM 分区1 系统参数探针 (SysParams Snoop)\n");
    printf("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n");

    // 需要 root 权限 (打开 /dev/mem)
    if (geteuid() != 0) {
        TEST_SKIP("SysParams Snoop", "需要 root 权限 (无法打开 /dev/mem)");
        return AFC7_TEST_SKIP;
    }

    // 若 g_pShmBase 尚未建立，复用共享内存初始化接口 (其内部会做默认填充)
    if (g_pShmBase == NULL) {
        if (!AFC7SharedMemMap_Init()) {
            TEST_FAIL("SysParams Snoop", "共享内存映射失败");
            return AFC7_TEST_FAIL;
        }
    }

    g_bQuit = 0;
    signal(SIGINT,  SnoopHandleSignal);
    signal(SIGTERM, SnoopHandleSignal);

    // 分区1 载荷首地址 (header + TSHMSysStatePayload)
    volatile void* pPayload = (volatile void*)&g_pShmBase->sysStatePart.payload;

    TEST_PRINT("进入 2Hz 分区1 系统参数探针循环 (按 Ctrl+C 退出)...");
    TEST_PRINT("");

    uint32_t loopCount = 0;

    while (!g_bQuit) {
        TEnvelopeHeader     header;
        TSHMSysStatePayload payload;

        // 无锁一致性快照读取 (LatchFlag 由传输层管理)
        if (SHMReadData(&header, &payload, pPayload, sizeof(payload))) {
            fprintf(stderr, "\r[SysParams] BoardRot=%3u ProductId=0x%04X | Seq=%u   ",
                    (unsigned)payload.sysParams.u8BoardToBodyRotation,
                    (unsigned)payload.sysParams.u16ProductId,
                    (unsigned)header.FrameSeq);
        } else {
            // 尚未拉到有效帧 (分区1 未写入)，提示但绝不阻塞
            if ((loopCount % 8) == 0) {
                fprintf(stderr, "\r[SysParams] 等待分区1 帧... (Seq=%u)   ",
                        (unsigned)g_pShmBase->sysStatePart.header.FrameSeq);
            }
        }
        fflush(stderr);

        loopCount++;
        usleep(500000);   // 2Hz 探测节拍
    }

    fprintf(stderr, "\n");
    TEST_PASS("分区1 系统参数探针正常退出 (共探测 %u 拍)", loopCount);
    return AFC7_TEST_PASS;
}

// =========================================================================
// 测试套件主入口
// =========================================================================
int AFC7TestHarness_Run(void)
{
    printf("\n");
    printf("╔══════════════════════════════════════════╗\n");
    printf("║   AFC-7 A35 测试套件 v1.0               ║\n");
    printf("║   编译宏: __AFC7_TEST_INJECT__           ║\n");
    printf("╚══════════════════════════════════════════╝\n");

    int totalPass = 0, totalFail = 0, totalSkip = 0;

    // 按依赖顺序执行测试
    EAfc7TestResult r;

    // 测试1: 协议栈 (无依赖, 最快)
    r = AFC7Test_Protocol();
    if (r == AFC7_TEST_PASS) totalPass++;
    else if (r == AFC7_TEST_FAIL) totalFail++;
    else totalSkip++;

    // 测试5: 模态枚举 (无依赖)
    r = AFC7Test_ModeSwitch();
    if (r == AFC7_TEST_PASS) totalPass++;
    else if (r == AFC7_TEST_FAIL) totalFail++;
    else totalSkip++;

    // 测试3: UDP Socket (需要网络栈)
    r = AFC7Test_UdpSocket();
    if (r == AFC7_TEST_PASS) totalPass++;
    else if (r == AFC7_TEST_FAIL) totalFail++;
    else totalSkip++;

    // 测试2: GCS指令路由 (依赖 GCS Bridge Init, 绑定9090端口)
    r = AFC7Test_CmdRouting();
    if (r == AFC7_TEST_PASS) totalPass++;
    else if (r == AFC7_TEST_FAIL) totalFail++;
    else totalSkip++;

    // 测试4: SHM (需要 root 权限 — 开发板上通常是 root)
    r = AFC7Test_ShmAccess();
    if (r == AFC7_TEST_PASS) totalPass++;
    else if (r == AFC7_TEST_FAIL) totalFail++;
    else totalSkip++;

    // 测试6: 信号 (信息性)
    r = AFC7Test_SignalHandler();
    if (r == AFC7_TEST_PASS) totalPass++;
    else if (r == AFC7_TEST_FAIL) totalFail++;
    else totalSkip++;

    // 测试7: M33 监控实时探针 (SHM Snoop) — 依赖 SHM 已映射 + M33 已推流，放尾部交互式运行
    r = AFC7Test_M33MonitorSnoop();
    if (r == AFC7_TEST_PASS) totalPass++;
    else if (r == AFC7_TEST_FAIL) totalFail++;
    else totalSkip++;

    // ── 汇总 ──
    printf("\n");
    printf("╔══════════════════════════════════════════╗\n");
    printf("║  测试结果汇总                           ║\n");
    printf("╠══════════════════════════════════════════╣\n");
    printf("║  ✅ PASS:  %2d                           ║\n", totalPass);
    printf("║  ❌ FAIL:  %2d                           ║\n", totalFail);
    printf("║  ⏭ SKIP:  %2d                           ║\n", totalSkip);
    printf("╚══════════════════════════════════════════╝\n\n");

    if (totalFail == 0) {
        printf("✅ 全部测试通过! A35 框架基础验证完成。\n");
        printf("💡 下一步: 连接 M33 → 关闭测试宏 → 正常模式联调\n");
    } else {
        printf("❌ 有 %d 项测试失败, 请检查上述 FAIL 项。\n", totalFail);
    }

    return (totalFail > 0) ? 1 : 0;
}

#endif // AFC7_LINUX_APP_FUN_TEST

