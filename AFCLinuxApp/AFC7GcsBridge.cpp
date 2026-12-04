/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7GcsBridge.c
 * 版    本 ： V1.01.260801
 * 描    述 ： 地面站通信桥接模块（A35侧唯一的对外命令接口）
 *
 *  功能架构：
 *    1. UDP 非阻塞 Socket 创建 (端口 9090), 绑定 ENET1 TSN 网口 (end1)
 *    2. 独立接收线程: poll() 等待 → recvfrom() → AFC7Comm_ParseFrame() → 指令路由
 *    3. 指令帧 → EGcsCommand 映射 → SHMWriteData() → OFS_GCS_CMD (M33读取)
 *    4. 遥测: SHMReadData() ← OFS_NAV_OUT → AFC7Comm_PackFrame() → sendto(GCS)
 *    5. 心跳: 1Hz 定时发送 + 3s 超时检测, GCS地址自动学习
 *
 *  通信协议：自定义二进制协议 (见 AFC7CommProtocol.h)
 *  网络接口：ENET1 TSN (end1, 192.168.0.10)
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <pthread.h>
#include <fcntl.h>
#include <time.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <poll.h>

#include "AFC7GcsBridge.h"
#include "AFC7CommProtocol.h"

// [阶段三] MAVSDK 地面站遥测上报 (QGC via UDP 14550)
// 注: 经 add_subdirectory 引入 MAVSDK 时, 头文件按源码树布局 (BUILD_INTERFACE),
//     核心为 <mavsdk.h>, 插件为 <plugins/telemetry_server/telemetry_server.h>。
//     (安装态 find_package(MAVSDK) 才是 <mavsdk/mavsdk.h> 前缀)
#include <memory>
#include <mavsdk/mavsdk.hpp>
#include <mavsdk/plugins/telemetry_server/telemetry_server.hpp>

// =========================================================================
// 配置常量
// =========================================================================
#define GCS_LOCAL_PORT          9090      // AFC-7 监听端口
#define GCS_DEFAULT_PORT        9091      // GCS 默认目标端口
#define GCS_DEFAULT_IP          "192.168.0.2"  // GCS 默认IP
#define GCS_TSN_IF_NAME         "end1"    // ENET1 TSN 网口
#define GCS_TSN_PRIORITY        4         // SO_PRIORITY (VLAN PCP=4, 飞控遥测)
#define GCS_RECV_BUF_SIZE       65536     // 接收缓冲区 64KB
#define GCS_MAX_FRAME_SIZE      AFC7_FRAME_MAX_SIZE
#define GCS_HEARTBEAT_INTERVAL_US 1000000 // 心跳间隔 1秒
#define GCS_HEARTBEAT_TIMEOUT_US  3000000 // 心跳超时 3秒
#define GCS_TELEMETRY_MIN_INTERVAL_US 20000 // 遥测最小间隔 20ms (50Hz)
#define GCS_RECV_POLL_TIMEOUT_MS 100     // 接收线程 poll 超时 100ms

// =========================================================================
// 内部状态
// =========================================================================
typedef struct {
    int                 sockFd;             // UDP socket
    struct sockaddr_in  gcsAddr;            // GCS 目标地址 (从首包自动学习)
    bool                gcsAddrLearned;     // 是否已学习 GCS 地址
    pthread_t           recvThread;         // 接收线程
    volatile bool       threadRunning;      // 线程运行标志
    uint8_t             txSeq;              // 发送序列号
    EGcsCommand         lastCommand;        // 最近收到的指令
    pthread_mutex_t     cmdMutex;           // 保护 lastCommand
    pthread_mutex_t     sendMutex;          // 保护 sendto (线程安全)
    uint64_t            lastHeartbeatUs;    // 上次收到心跳的时钟
    uint64_t            lastTelemetryUs;    // 上次发送遥测的时钟
    bool                heartbeatTimeout;   // 心跳超时标志
    uint32_t            crcErrorCount;      // CRC错误计数
    uint32_t            frameRxCount;       // 接收帧计数
} SGcsBridge;

static SGcsBridge g_Gcs = {0};

// [阶段三] MAVSDK 状态 (A35 作为 autopilot 端, 向 QGC 发布遥测)
static std::unique_ptr<mavsdk::Mavsdk>          g_pMavsdk;
static std::shared_ptr<mavsdk::ServerComponent> g_spServerComponent;
static std::unique_ptr<mavsdk::TelemetryServer> g_pTelemetryServer;

// =========================================================================
// 辅助: 获取单调时钟微秒
// =========================================================================
static uint64_t GetNowUs(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

// =========================================================================
// 辅助: 映射 AFC7_MSGID → EGcsCommand
// =========================================================================
static EGcsCommand MapMsgIdToCommand(uint16_t msgId, const uint8_t* pPayload, uint16_t payloadLen)
{
    switch (msgId) {
        case AFC7_MSGID_GCS_MODE_SWITCH:
            if (payloadLen >= 1) {
                switch (pPayload[0]) {
                    case 0: return GCS_CMD_MODE_FLIGHT;
                    case 1: return GCS_CMD_MODE_SIMU;
                    case 2: return GCS_CMD_MODE_TEST;
                    default: break;
                }
            }
            break;

        case AFC7_MSGID_GCS_TEST_CMD:
            if (payloadLen >= 1) {
                // test ID 10-17 映射到 GCS_CMD_TEST_LED(10) ~ GCS_CMD_TEST_SHM(17)
                if (pPayload[0] >= 10 && pPayload[0] <= 17) {
                    return (EGcsCommand)(GCS_CMD_TEST_LED + (pPayload[0] - 10));
                }
            }
            break;

        case AFC7_MSGID_GCS_PARA_READ:   return GCS_CMD_PARA_READ;
        case AFC7_MSGID_GCS_PARA_WRITE:  return GCS_CMD_PARA_WRITE;
        case AFC7_MSGID_GCS_CALIB_CMD:   return GCS_CMD_CALIB_START;
        case AFC7_MSGID_GCS_SYS_REBOOT:  return GCS_CMD_SYS_REBOOT;
        case AFC7_MSGID_GCS_HEARTBEAT:   break; // 心跳帧，不产生指令
        default: break;
    }
    return GCS_CMD_NONE;
}

// =========================================================================
// 接收线程 — 持续监听 GCS 指令
// =========================================================================
static void* GcsRecvThread(void* arg)
{
    (void)arg;
    uint8_t rxBuf[GCS_MAX_FRAME_SIZE];
    uint8_t payload[AFC7_FRAME_MAX_PAYLOAD];

    printf("[AFC7-GCS] 接收线程启动, 监听端口 %d (ENET1 %s)\n",
           GCS_LOCAL_PORT, GCS_TSN_IF_NAME);

    struct pollfd fds;
    fds.fd = g_Gcs.sockFd;
    fds.events = POLLIN;

    while (g_Gcs.threadRunning) {
        int ret = poll(&fds, 1, GCS_RECV_POLL_TIMEOUT_MS);
        if (ret < 0) {
            if (errno == EINTR) continue;
            perror("[AFC7-GCS] poll 错误");
            break;
        }
        if (ret == 0) continue;  // 超时，继续循环
        if (!(fds.revents & POLLIN)) continue;

        // 接收数据
        struct sockaddr_in fromAddr;
        socklen_t fromLen = sizeof(fromAddr);
        int n = recvfrom(g_Gcs.sockFd, rxBuf, sizeof(rxBuf), 0,
                        (struct sockaddr*)&fromAddr, &fromLen);
        if (n <= 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
            perror("[AFC7-GCS] recvfrom 错误");
            continue;
        }

        // 解析协议帧
        uint16_t msgId = 0;
        uint16_t payloadLen = sizeof(payload);
        if (!AFC7Comm_ParseFrame(rxBuf, (uint16_t)n, &msgId, payload, &payloadLen)) {
            g_Gcs.crcErrorCount++;
            if (g_Gcs.crcErrorCount % 1000 == 1) {
                fprintf(stderr, "[AFC7-GCS] CRC校验失败 (累计=%u)\n", g_Gcs.crcErrorCount);
            }
            continue;
        }
        g_Gcs.frameRxCount++;

        // 自动学习 GCS 地址 (以第一个有效帧的源地址为准)
        if (!g_Gcs.gcsAddrLearned) {
            memcpy(&g_Gcs.gcsAddr, &fromAddr, sizeof(fromAddr));
            g_Gcs.gcsAddrLearned = true;
            printf("[AFC7-GCS] 学习到地面站地址: %s:%d\n",
                   inet_ntoa(fromAddr.sin_addr), ntohs(fromAddr.sin_port));
        }

        // 心跳帧 → 更新时间戳
        if (msgId == AFC7_MSGID_GCS_HEARTBEAT) {
            g_Gcs.lastHeartbeatUs = GetNowUs();
            g_Gcs.heartbeatTimeout = false;
            // 发送心跳响应
            uint8_t ackBuf[AFC7_FRAME_MAX_SIZE];
            uint16_t ackLen = AFC7Comm_PackFrame(AFC7_MSGID_GCS_HEARTBEAT_ACK, NULL, 0, ackBuf);
            if (ackLen > 0) {
                pthread_mutex_lock(&g_Gcs.sendMutex);
                sendto(g_Gcs.sockFd, ackBuf, ackLen, 0,
                       (struct sockaddr*)&g_Gcs.gcsAddr, sizeof(g_Gcs.gcsAddr));
                pthread_mutex_unlock(&g_Gcs.sendMutex);
            }
            continue;
        }

        // 映射为 EGcsCommand
        EGcsCommand cmd = MapMsgIdToCommand(msgId, payload, payloadLen);
        if (cmd != GCS_CMD_NONE) {
            pthread_mutex_lock(&g_Gcs.cmdMutex);
            g_Gcs.lastCommand = cmd;
            pthread_mutex_unlock(&g_Gcs.cmdMutex);

            // [阶段3迁移] 旧 OFS_GCS_CMD 分区已废止, 待映射到新 11 分区
            // (指令仍在本进程内路由, 但暂不下发到 SHM, 阶段3 统一迁移)
#if 0
            if (g_pShmBase) {
                SAfcGcsShmCmd shmCmd;
                memset(&shmCmd, 0, sizeof(shmCmd));
                shmCmd.CmdID = (uint16_t)cmd;
                if (msgId == AFC7_MSGID_GCS_PARA_READ || msgId == AFC7_MSGID_GCS_PARA_WRITE) {
                    if (payloadLen >= 2) {
                        memcpy(&shmCmd.ParaID, payload, 2);
                    }
                    if (msgId == AFC7_MSGID_GCS_PARA_WRITE && payloadLen >= 6) {
                        memcpy(&shmCmd.ParaValue, payload + 2, 4);
                    }
                }
                volatile void* pGcsCmdPayload = (volatile void*)((uint8_t*)g_pShmBase
                    + OFS_GCS_CMD + sizeof(TEnvelopeHeader));
                SHMWriteData(pGcsCmdPayload, &shmCmd, sizeof(shmCmd));
            }
#endif
        }
    }

    printf("[AFC7-GCS] 接收线程退出\n");
    return NULL;
}

// =========================================================================
// API 实现
// =========================================================================

bool AFC7GcsBridge_Init(void)
{
    printf("[AFC7-GCS] 初始化地面站通信桥接...\n");
    memset(&g_Gcs, 0, sizeof(g_Gcs));

    // 1. 创建 UDP Socket
    g_Gcs.sockFd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_Gcs.sockFd < 0) {
        perror("[AFC7-GCS] socket 创建失败");
        return false;
    }

    // 2. 绑定到 ENET1 TSN 网口
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, GCS_TSN_IF_NAME, IFNAMSIZ - 1);
    if (setsockopt(g_Gcs.sockFd, SOL_SOCKET, SO_BINDTODEVICE, &ifr, sizeof(ifr)) < 0) {
        perror("[AFC7-GCS] SO_BINDTODEVICE 失败 (继续尝试)");
    }

    // 3. 设置 TSN 优先级 (SO_PRIORITY → VLAN PCP mapping)
    int skPrio = GCS_TSN_PRIORITY;
    if (setsockopt(g_Gcs.sockFd, SOL_SOCKET, SO_PRIORITY, &skPrio, sizeof(skPrio)) < 0) {
        perror("[AFC7-GCS] SO_PRIORITY 失败");
    }

    // 4. 设置接收缓冲区大小
    int rcvBuf = GCS_RECV_BUF_SIZE;
    setsockopt(g_Gcs.sockFd, SOL_SOCKET, SO_RCVBUF, &rcvBuf, sizeof(rcvBuf));

    // 5. 绑定本地端口
    struct sockaddr_in localAddr;
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    localAddr.sin_port = htons(GCS_LOCAL_PORT);

    if (bind(g_Gcs.sockFd, (struct sockaddr*)&localAddr, sizeof(localAddr)) < 0) {
        perror("[AFC7-GCS] bind 失败");
        close(g_Gcs.sockFd);
        g_Gcs.sockFd = -1;
        return false;
    }

    // 6. 设置非阻塞模式
    int flags = fcntl(g_Gcs.sockFd, F_GETFL, 0);
    fcntl(g_Gcs.sockFd, F_SETFL, flags | O_NONBLOCK);

    // 7. 初始化 GCS 默认目标地址
    memset(&g_Gcs.gcsAddr, 0, sizeof(g_Gcs.gcsAddr));
    g_Gcs.gcsAddr.sin_family = AF_INET;
    g_Gcs.gcsAddr.sin_port = htons(GCS_DEFAULT_PORT);
    inet_pton(AF_INET, GCS_DEFAULT_IP, &g_Gcs.gcsAddr.sin_addr);

    // 8. 初始化互斥锁和状态
    pthread_mutex_init(&g_Gcs.cmdMutex, NULL);
    pthread_mutex_init(&g_Gcs.sendMutex, NULL);
    g_Gcs.lastCommand = GCS_CMD_NONE;
    g_Gcs.lastHeartbeatUs = GetNowUs();
    g_Gcs.lastTelemetryUs = 0;

    // 9. [阶段3迁移] 清除 SHM GCS 指令区 (旧 OFS_GCS_CMD 已废止, 待迁移)
#if 0
    if (g_pShmBase) {
        volatile void* pGcsCmdPayload = (volatile void*)((uint8_t*)g_pShmBase
            + OFS_GCS_CMD + sizeof(TEnvelopeHeader));
        SHMFrameClear(pGcsCmdPayload, sizeof(SAfcGcsShmCmd));
    }
#endif

    // 10. 启动接收线程
    g_Gcs.threadRunning = true;
    if (pthread_create(&g_Gcs.recvThread, NULL, GcsRecvThread, NULL) != 0) {
        fprintf(stderr, "[AFC7-GCS] 接收线程创建失败\n");
        g_Gcs.threadRunning = false;
        close(g_Gcs.sockFd);
        g_Gcs.sockFd = -1;
        return false;
    }

    // 11. [阶段三] 初始化 MAVSDK (A35 作为 autopilot, QGC 经 UDP 14550 接入)
    g_pMavsdk = std::make_unique<mavsdk::Mavsdk>(
        mavsdk::Mavsdk::Configuration{mavsdk::ComponentType::Autopilot});

    mavsdk::ConnectionResult connResult = g_pMavsdk->add_any_connection("udpin://0.0.0.0:14550");
    if (connResult != mavsdk::ConnectionResult::Success) {
        // 非致命: 自研 9090 桥接仍可用, 仅 MAVSDK 电池上报不可用
        fprintf(stderr, "[AFC7-MAVSDK] 警告: UDP 14550 监听失败 (电池上报不可用)\n");
    } else {
        g_spServerComponent = g_pMavsdk->server_component();
        g_pTelemetryServer = std::make_unique<mavsdk::TelemetryServer>(g_spServerComponent);
        printf("[AFC7-MAVSDK] 地面站遥测上报就绪 (udpin://0.0.0.0:14550)\n");
    }

    printf("[AFC7-GCS] 初始化完成, 端口=%d, 默认GCS=%s:%d\n",
           GCS_LOCAL_PORT, GCS_DEFAULT_IP, GCS_DEFAULT_PORT);
    printf("[AFC7-GCS] 等待地面站连接...\n");
    return true;
}

EGcsCommand AFC7GcsBridge_PollCommand(void)
{
    // 心跳超时检测 (每轮检查)
    if (g_Gcs.gcsAddrLearned) {
        uint64_t now = GetNowUs();
        if (now - g_Gcs.lastHeartbeatUs > GCS_HEARTBEAT_TIMEOUT_US) {
            if (!g_Gcs.heartbeatTimeout) {
                g_Gcs.heartbeatTimeout = true;
                fprintf(stderr, "[AFC7-GCS] ⚠ 心跳超时 (>3s)! 等待地面站重连...\n");
            }
        }
    }

    // 返回缓冲的指令 (线程安全)
    EGcsCommand cmd = GCS_CMD_NONE;
    pthread_mutex_lock(&g_Gcs.cmdMutex);
    cmd = g_Gcs.lastCommand;
    g_Gcs.lastCommand = GCS_CMD_NONE;
    pthread_mutex_unlock(&g_Gcs.cmdMutex);

    return cmd;
}

void AFC7GcsBridge_SendTelemetry(void)
{
    if (!g_Gcs.gcsAddrLearned) return;

    // 频率节流 (默认 50Hz)
    uint64_t now = GetNowUs();
    if (now - g_Gcs.lastTelemetryUs < GCS_TELEMETRY_MIN_INTERVAL_US) return;
    g_Gcs.lastTelemetryUs = now;

    // 从 SHM 读取导航输出 ([阶段3迁移] 旧 OFS_NAV_OUT 分区已废止, 待映射到新 11 分区)
    SAfcTelemetry telem;
    memset(&telem, 0, sizeof(telem));

    // 阶段3 迁移前: 遥测载荷保持清零, 仅填充本地时间戳维持心跳链路
    telem.Timestamp_us = now;
#if 0
    if (g_pShmBase) {
        volatile void* pNavPayload = (volatile void*)((uint8_t*)g_pShmBase
            + OFS_NAV_OUT + sizeof(TEnvelopeHeader));
        TEnvelopeHeader header;
        if (!SHMReadData(&header, &telem, pNavPayload, sizeof(telem))) {
            // M33 尚未写入新数据 → 发送空遥测帧（保持心跳）
            telem.Timestamp_us = now;
        }
    } else {
        telem.Timestamp_us = now;
    }
#endif

    // 打包 → 发送
    uint8_t txBuf[GCS_MAX_FRAME_SIZE];
    uint16_t frameLen = AFC7Comm_PackFrame(AFC7_MSGID_GCS_TELEMETRY,
        &telem, sizeof(telem), txBuf);
    if (frameLen == 0) return;

    pthread_mutex_lock(&g_Gcs.sendMutex);
    int sent = sendto(g_Gcs.sockFd, txBuf, frameLen, 0,
                     (struct sockaddr*)&g_Gcs.gcsAddr, sizeof(g_Gcs.gcsAddr));
    pthread_mutex_unlock(&g_Gcs.sendMutex);

    if (sent < 0) {
        static int sendErrCount = 0;
        if (++sendErrCount % 100 == 1) {
            fprintf(stderr, "[AFC7-GCS] sendto 遥测失败 (errno=%d, 累计=%d)\n",
                    errno, sendErrCount);
        }
    }
}

void AFC7GcsBridge_SendLog(const char* message)
{
    if (!message) return;
    size_t msgLen = strlen(message);
    if (msgLen > AFC7_FRAME_MAX_PAYLOAD) msgLen = AFC7_FRAME_MAX_PAYLOAD;

    // 本地输出
    printf("[AFC7-GCS] %s\n", message);

    // 打包 → 发送到 GCS
    uint8_t txBuf[GCS_MAX_FRAME_SIZE];
    uint16_t frameLen = AFC7Comm_PackFrame(AFC7_MSGID_GCS_STATUS_MSG,
        message, (uint16_t)msgLen, txBuf);
    if (frameLen == 0) return;

    pthread_mutex_lock(&g_Gcs.sendMutex);

    // 如果 GCS 地址已学习，单播发送；否则广播到默认地址
    if (g_Gcs.gcsAddrLearned) {
        sendto(g_Gcs.sockFd, txBuf, frameLen, 0,
               (struct sockaddr*)&g_Gcs.gcsAddr, sizeof(g_Gcs.gcsAddr));
    } else {
        sendto(g_Gcs.sockFd, txBuf, frameLen, 0,
               (struct sockaddr*)&g_Gcs.gcsAddr, sizeof(g_Gcs.gcsAddr));
    }

    pthread_mutex_unlock(&g_Gcs.sendMutex);
}

// =========================================================================
// [阶段三] 通过 MAVSDK 向 QGC 上报电池电压与系统就绪标志
// =========================================================================
void AFC7GcsBridge_PublishBattery(float voltageV, bool isReady)
{
    if (!g_pTelemetryServer) return;   // MAVSDK 未就绪 (UDP 14550 监听失败)
    if (!isReady) return;              // M33 未就绪时不上报

    mavsdk::TelemetryServer::Battery battery;
    battery.voltage_v = voltageV;
    battery.remaining_percent = 1.0f;  // 模拟满电 (范围 0.0 ~ 1.0)

    (void)g_pTelemetryServer->publish_battery(battery);
}

void AFC7GcsBridge_Deinit(void)
{
    printf("[AFC7-GCS] 清理地面站桥接 (Rx帧=%u, CRC错误=%u)...\n",
           g_Gcs.frameRxCount, g_Gcs.crcErrorCount);

    // 停止接收线程
    g_Gcs.threadRunning = false;
    if (g_Gcs.recvThread) {
        pthread_join(g_Gcs.recvThread, NULL);
    }

    // 关闭 socket
    if (g_Gcs.sockFd >= 0) {
        close(g_Gcs.sockFd);
        g_Gcs.sockFd = -1;
    }

    // 销毁互斥锁
    pthread_mutex_destroy(&g_Gcs.cmdMutex);
    pthread_mutex_destroy(&g_Gcs.sendMutex);

    // [阶段三] 释放 MAVSDK 资源
    g_pTelemetryServer.reset();
    g_spServerComponent.reset();
    g_pMavsdk.reset();

    printf("[AFC7-GCS] 清理完成\n");
}