/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7SimuBridge.c
 * 版    本 ： V1.01.260801
 * 描    述 ： 实时仿真机TSN通信桥接模块（A35侧）
 *
 *  功能架构：
 *    1. TSN UDP Socket 创建 (端口 9092), 绑定 ENET1 TSN (end1)
 *       — SO_PRIORITY=6 (最高TSN优先级, VLAN PCP=6)
 *       — 可选: SIOCSHWTSTAMP 硬件时间戳 (用于gPTP时钟同步)
 *    2. RxSensors: 非阻塞 recvfrom 排空接收缓冲区
 *       — 解析仿真传感器帧 (IMU/GPS/Mag/Baro/Airspeed/RC)
 *       — SHMWriteData → OFS_SENSOR 分区 (M33仿真模式下替代真实SPI/I2C)
 *       — 仿真心跳维持与超时检测 (>500ms)
 *    3. TxActuators: SHMReadData ← OFS_NAV_OUT
 *       — 读取M33执行机构指令 → 打包 → sendto 回传仿真机
 *       — 无新数据时发送心跳保持帧
 *    4. 高动态: 由 SIMU 模态驱动 @1kHz (旧 main.c 驱动，待接入 AFC7SystemManager)
 *       — 每次调用排空全部待处理帧 (支持仿真机 8kHz IMU 突发)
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
#include <time.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <linux/net_tstamp.h>
#include <linux/sockios.h>

#include "AFC7SimuBridge.h"
#include "AFC7CommProtocol.h"

// =========================================================================
// 配置常量
// =========================================================================
#define SIMU_LOCAL_PORT          9092      // 仿真数据监听端口
#define SIMU_DEFAULT_PORT        9092      // 仿真机默认目标端口
#define SIMU_DEFAULT_IP          "192.168.0.3"  // 仿真机默认IP
#define SIMU_TSN_IF_NAME         "end1"    // ENET1 TSN 网口
#define SIMU_TSN_PRIORITY        6         // SO_PRIORITY (VLAN PCP=6, 最高实时优先级)
#define SIMU_RECV_BUF_SIZE       262144    // 接收缓冲区 256KB (8kHz IMU需要)
#define SIMU_MAX_FRAME_SIZE      AFC7_FRAME_MAX_SIZE
#define SIMU_HEARTBEAT_TIMEOUT_US 500000   // 仿真心跳超时 500ms (仿真高动态)
#define SIMU_MAX_DRAIN_LOOPS     32        // 每次RxSensors排空最大循环次数

// =========================================================================
// 内部: OFS_SENSOR 子分区偏移 (传感器区 1KB 内细分)
// [阶段3迁移] 旧 OFS_SENSOR 分区已废止, 待映射到新 11 分区
// =========================================================================
#if 0
#define OFS_SENSOR_IMU_SUB       (OFS_SENSOR + 0x000)  // IMU:    256B
#define OFS_SENSOR_BARO_SUB      (OFS_SENSOR + 0x100)  // Baro:   128B
#define OFS_SENSOR_MAG_SUB       (OFS_SENSOR + 0x180)  // Mag:    128B
#define OFS_SENSOR_GPS_SUB       (OFS_SENSOR + 0x200)  // GPS:    256B
#define OFS_SENSOR_RC_SUB        (OFS_SENSOR + 0x300)  // RC:     128B
#endif

// =========================================================================
// 内部状态
// =========================================================================
typedef struct {
    int                 sockFd;             // UDP socket
    struct sockaddr_in  simuAddr;           // 仿真机地址 (从首包自动学习)
    bool                simuAddrLearned;    // 地址已学习
    uint8_t             txSeq;              // 发送序列号
    uint64_t            lastHeartbeatUs;    // 上次收到仿真心跳
    bool                heartbeatTimeout;   // 心跳超时标志

    // 传感器数据缓存 (保留最新一帧)
    SAfcSimuImu         imuData;
    SAfcSimuGps         gpsData;
    SAfcSimuMag         magData;
    SAfcSimuBaro        baroData;
    bool                imuFresh, gpsFresh, magFresh, baroFresh;

    // 统计
    uint32_t            frameRxCount;
    uint32_t            frameTxCount;
    uint32_t            crcErrorCount;
} SSimuBridge;

static SSimuBridge g_Simu = {0};

// =========================================================================
// 辅助: 获取单调时钟微秒
// =========================================================================
static uint64_t SimuGetNowUs(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

// =========================================================================
// 辅助: 向 SHM 写入传感器数据 (自动计算分区偏移 + EnvelopeHeader)
// [阶段3迁移] 旧 OFS_SENSOR 分区已废止, 该通路暂不启用
// =========================================================================
#if 0
static void SimuWriteSensorToShm(uint32_t subOffset, const void* pData, uint32_t size)
{
    if (!g_pShmBase) return;
    volatile void* pPayload = (volatile void*)((uint8_t*)g_pShmBase
        + subOffset + sizeof(TEnvelopeHeader));
    SHMWriteData(pPayload, pData, size);
}
#endif

// =========================================================================
// 辅助: 解析仿真传感器帧
// =========================================================================
static void SimuParseSensorFrame(uint16_t msgId, const uint8_t* pPayload, uint16_t payloadLen)
{
    switch (msgId) {
        case AFC7_MSGID_SIMU_IMU:
            if (payloadLen >= sizeof(SAfcSimuImu)) {
                memcpy(&g_Simu.imuData, pPayload, sizeof(SAfcSimuImu));
                g_Simu.imuFresh = true;
            }
            break;

        case AFC7_MSGID_SIMU_GPS:
            if (payloadLen >= sizeof(SAfcSimuGps)) {
                memcpy(&g_Simu.gpsData, pPayload, sizeof(SAfcSimuGps));
                g_Simu.gpsFresh = true;
            }
            break;

        case AFC7_MSGID_SIMU_MAG:
            if (payloadLen >= sizeof(SAfcSimuMag)) {
                memcpy(&g_Simu.magData, pPayload, sizeof(SAfcSimuMag));
                g_Simu.magFresh = true;
            }
            break;

        case AFC7_MSGID_SIMU_BARO:
            if (payloadLen >= sizeof(SAfcSimuBaro)) {
                memcpy(&g_Simu.baroData, pPayload, sizeof(SAfcSimuBaro));
                g_Simu.baroFresh = true;
            }
            break;

        default: break;
    }
}

// =========================================================================
// API 实现
// =========================================================================

bool AFC7SimuBridge_Init(void)
{
    printf("[AFC7-SIMU] 初始化仿真桥接模块...\n");
    memset(&g_Simu, 0, sizeof(g_Simu));

    // 1. 创建 UDP Socket
    g_Simu.sockFd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_Simu.sockFd < 0) {
        perror("[AFC7-SIMU] socket 创建失败");
        return false;
    }

    // 2. 绑定到 ENET1 TSN 网口
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, SIMU_TSN_IF_NAME, IFNAMSIZ - 1);
    if (setsockopt(g_Simu.sockFd, SOL_SOCKET, SO_BINDTODEVICE, &ifr, sizeof(ifr)) < 0) {
        perror("[AFC7-SIMU] SO_BINDTODEVICE 失败 (继续)");
    }

    // 3. TSN 优先级 (最高实时优先级 PCP=6, 仿真数据要求确定性低延迟)
    int skPrio = SIMU_TSN_PRIORITY;
    if (setsockopt(g_Simu.sockFd, SOL_SOCKET, SO_PRIORITY, &skPrio, sizeof(skPrio)) < 0) {
        perror("[AFC7-SIMU] SO_PRIORITY 失败");
    }

    // 4. 接收缓冲区 (仿真 8kHz IMU 需要大缓冲)
    int rcvBuf = SIMU_RECV_BUF_SIZE;
    setsockopt(g_Simu.sockFd, SOL_SOCKET, SO_RCVBUF, &rcvBuf, sizeof(rcvBuf));

    // 5. 可选: 启用 TSN 硬件时间戳 (用于 gPTP 时钟同步)
    struct hwtstamp_config hwConfig;
    memset(&hwConfig, 0, sizeof(hwConfig));
    hwConfig.tx_type = HWTSTAMP_TX_ON;
    hwConfig.rx_filter = HWTSTAMP_FILTER_ALL;
    ifr.ifr_data = (char*)&hwConfig;
    if (ioctl(g_Simu.sockFd, SIOCSHWTSTAMP, &ifr) < 0) {
        fprintf(stderr, "[AFC7-SIMU] 警告: 硬件时间戳开启失败 (非致命)\n");
    } else {
        int tsFlags = SOF_TIMESTAMPING_TX_HARDWARE | SOF_TIMESTAMPING_RX_HARDWARE
                    | SOF_TIMESTAMPING_RAW_HARDWARE;
        setsockopt(g_Simu.sockFd, SOL_SOCKET, SO_TIMESTAMPING, &tsFlags, sizeof(tsFlags));
        printf("[AFC7-SIMU] TSN 硬件时间戳已启用\n");
    }

    // 6. 绑定本地端口
    struct sockaddr_in localAddr;
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_addr.s_addr = htonl(INADDR_ANY);
    localAddr.sin_port = htons(SIMU_LOCAL_PORT);

    if (bind(g_Simu.sockFd, (struct sockaddr*)&localAddr, sizeof(localAddr)) < 0) {
        perror("[AFC7-SIMU] bind 失败");
        close(g_Simu.sockFd);
        g_Simu.sockFd = -1;
        return false;
    }

    // 7. 非阻塞模式
    int flags = fcntl(g_Simu.sockFd, F_GETFL, 0);
    fcntl(g_Simu.sockFd, F_SETFL, flags | O_NONBLOCK);

    // 8. 初始化仿真机目标地址
    memset(&g_Simu.simuAddr, 0, sizeof(g_Simu.simuAddr));
    g_Simu.simuAddr.sin_family = AF_INET;
    g_Simu.simuAddr.sin_port = htons(SIMU_DEFAULT_PORT);
    inet_pton(AF_INET, SIMU_DEFAULT_IP, &g_Simu.simuAddr.sin_addr);

    // 9. 初始化时间戳
    g_Simu.lastHeartbeatUs = SimuGetNowUs();

    // 10. [阶段3迁移] 清零 SHM 传感器区 (旧 OFS_SENSOR 已废止, 待迁移)
#if 0
    if (g_pShmBase) {
        SAfcSimuImu   zeroImu;   memset(&zeroImu, 0, sizeof(zeroImu));
        SAfcSimuGps   zeroGps;   memset(&zeroGps, 0, sizeof(zeroGps));
        SAfcSimuMag   zeroMag;   memset(&zeroMag, 0, sizeof(zeroMag));
        SAfcSimuBaro  zeroBaro;  memset(&zeroBaro, 0, sizeof(zeroBaro));
        SimuWriteSensorToShm(OFS_SENSOR_IMU_SUB,  &zeroImu,  sizeof(zeroImu));
        SimuWriteSensorToShm(OFS_SENSOR_GPS_SUB,  &zeroGps,  sizeof(zeroGps));
        SimuWriteSensorToShm(OFS_SENSOR_MAG_SUB,  &zeroMag,  sizeof(zeroMag));
        SimuWriteSensorToShm(OFS_SENSOR_BARO_SUB, &zeroBaro, sizeof(zeroBaro));
    }
#endif

    printf("[AFC7-SIMU] 初始化完成, 端口=%d, 仿真机=%s:%d, TS优先级=%d\n",
           SIMU_LOCAL_PORT, SIMU_DEFAULT_IP, SIMU_DEFAULT_PORT, SIMU_TSN_PRIORITY);
    return true;
}

void AFC7SimuBridge_RxSensors(void)
{
    uint8_t rxBuf[SIMU_MAX_FRAME_SIZE];
    uint8_t payload[AFC7_FRAME_MAX_PAYLOAD];
    int drainCount = 0;

    // 排空接收缓冲区 (非阻塞, 一次处理多帧以支持仿真机 8kHz IMU 突发)
    while (drainCount < SIMU_MAX_DRAIN_LOOPS) {
        struct sockaddr_in fromAddr;
        socklen_t fromLen = sizeof(fromAddr);
        int n = recvfrom(g_Simu.sockFd, rxBuf, sizeof(rxBuf), 0,
                        (struct sockaddr*)&fromAddr, &fromLen);
        if (n <= 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;  // 缓冲区排空
            if (errno == EINTR) continue;
            perror("[AFC7-SIMU] recvfrom 错误");
            break;
        }

        // 解析协议帧
        uint16_t msgId = 0;
        uint16_t payloadLen = sizeof(payload);
        if (!AFC7Comm_ParseFrame(rxBuf, (uint16_t)n, &msgId, payload, &payloadLen)) {
            g_Simu.crcErrorCount++;
            continue;
        }
        g_Simu.frameRxCount++;

        // 自动学习仿真机地址
        if (!g_Simu.simuAddrLearned) {
            memcpy(&g_Simu.simuAddr, &fromAddr, sizeof(fromAddr));
            g_Simu.simuAddrLearned = true;
            printf("[AFC7-SIMU] 学习到仿真机地址: %s:%d\n",
                   inet_ntoa(fromAddr.sin_addr), ntohs(fromAddr.sin_port));
        }

        // 仿真心跳
        if (msgId == AFC7_MSGID_SIMU_HEARTBEAT) {
            g_Simu.lastHeartbeatUs = SimuGetNowUs();
            g_Simu.heartbeatTimeout = false;
            drainCount++;
            continue;
        }

        // 解析传感器数据
        SimuParseSensorFrame(msgId, payload, payloadLen);
        drainCount++;
    }

    // [阶段3迁移] 将新鲜传感器数据写入 SHM (旧 OFS_SENSOR 已废止, 待映射到新分区)
#if 0
    if (g_pShmBase) {
        if (g_Simu.imuFresh) {
            SimuWriteSensorToShm(OFS_SENSOR_IMU_SUB, &g_Simu.imuData, sizeof(SAfcSimuImu));
            g_Simu.imuFresh = false;
        }
        if (g_Simu.gpsFresh) {
            SimuWriteSensorToShm(OFS_SENSOR_GPS_SUB, &g_Simu.gpsData, sizeof(SAfcSimuGps));
            g_Simu.gpsFresh = false;
        }
        if (g_Simu.magFresh) {
            SimuWriteSensorToShm(OFS_SENSOR_MAG_SUB, &g_Simu.magData, sizeof(SAfcSimuMag));
            g_Simu.magFresh = false;
        }
        if (g_Simu.baroFresh) {
            SimuWriteSensorToShm(OFS_SENSOR_BARO_SUB, &g_Simu.baroData, sizeof(SAfcSimuBaro));
            g_Simu.baroFresh = false;
        }
    }
#endif

    // 仿真心跳超时检测
    if (g_Simu.simuAddrLearned) {
        uint64_t now = SimuGetNowUs();
        if (now - g_Simu.lastHeartbeatUs > SIMU_HEARTBEAT_TIMEOUT_US) {
            if (!g_Simu.heartbeatTimeout) {
                g_Simu.heartbeatTimeout = true;
                fprintf(stderr, "[AFC7-SIMU] ⚠ 仿真心跳超时 (>500ms)! 传感器数据可能过期\n");
            }
            // 安全: 心跳超时时清零传感器数据 ([阶段3迁移] 旧 OFS_SENSOR 已废止)
#if 0
            if (g_pShmBase) {
                SAfcSimuImu  zeroImu;  memset(&zeroImu,  0, sizeof(zeroImu));
                SAfcSimuGps  zeroGps;  memset(&zeroGps,  0, sizeof(zeroGps));
                SAfcSimuMag  zeroMag;  memset(&zeroMag,  0, sizeof(zeroMag));
                SAfcSimuBaro zeroBaro; memset(&zeroBaro, 0, sizeof(zeroBaro));
                SimuWriteSensorToShm(OFS_SENSOR_IMU_SUB,  &zeroImu,  sizeof(zeroImu));
                SimuWriteSensorToShm(OFS_SENSOR_GPS_SUB,  &zeroGps,  sizeof(zeroGps));
                SimuWriteSensorToShm(OFS_SENSOR_MAG_SUB,  &zeroMag,  sizeof(zeroMag));
                SimuWriteSensorToShm(OFS_SENSOR_BARO_SUB, &zeroBaro, sizeof(zeroBaro));
            }
#endif
        }
    }
}

void AFC7SimuBridge_TxActuators(void)
{
    if (!g_Simu.simuAddrLearned) return;

    // 从 SHM 读取 M33 执行机构指令 ([阶段3迁移] 旧 OFS_NAV_OUT 已废止, 待迁移)
    SAfcTelemetry telem;
    memset(&telem, 0, sizeof(telem));
    bool hasNewData = false;

#if 0
    if (g_pShmBase) {
        volatile void* pNavPayload = (volatile void*)((uint8_t*)g_pShmBase
            + OFS_NAV_OUT + sizeof(TEnvelopeHeader));
        TEnvelopeHeader header;
        hasNewData = SHMReadData(&header, &telem, pNavPayload, sizeof(telem));
    }
#endif

    // 打包执行机构反馈帧
    SAfcSimuActuator act;
    memset(&act, 0, sizeof(act));
    act.Timestamp_us = telem.Timestamp_us;
    memcpy(act.MotorOut, telem.MotorOut, sizeof(act.MotorOut));
    memcpy(act.ServoOut, telem.ServoOut, sizeof(act.ServoOut));

    uint8_t txBuf[SIMU_MAX_FRAME_SIZE];
    uint16_t msgId = hasNewData ? AFC7_MSGID_SIMU_ACTUATOR : AFC7_MSGID_SIMU_HEARTBEAT_ACK;
    uint16_t frameLen = AFC7Comm_PackFrame(msgId, &act, sizeof(act), txBuf);
    if (frameLen == 0) return;

    int sent = sendto(g_Simu.sockFd, txBuf, frameLen, 0,
                     (struct sockaddr*)&g_Simu.simuAddr, sizeof(g_Simu.simuAddr));
    if (sent > 0) {
        g_Simu.frameTxCount++;
    } else {
        static int txErrCount = 0;
        if (++txErrCount % 100 == 1) {
            fprintf(stderr, "[AFC7-SIMU] sendto 执行器反馈失败 (errno=%d)\n", errno);
        }
    }
}

void AFC7SimuBridge_Deinit(void)
{
    printf("[AFC7-SIMU] 清理仿真桥接 (Rx帧=%u, Tx帧=%u, CRC错误=%u)...\n",
           g_Simu.frameRxCount, g_Simu.frameTxCount, g_Simu.crcErrorCount);

    // [阶段3迁移] 清零 SHM 传感器区 (旧 OFS_SENSOR 已废止, 待迁移)
#if 0
    if (g_pShmBase) {
        SAfcSimuImu  zeroImu;  memset(&zeroImu,  0, sizeof(zeroImu));
        SAfcSimuGps  zeroGps;  memset(&zeroGps,  0, sizeof(zeroGps));
        SAfcSimuMag  zeroMag;  memset(&zeroMag,  0, sizeof(zeroMag));
        SAfcSimuBaro zeroBaro; memset(&zeroBaro, 0, sizeof(zeroBaro));
        SimuWriteSensorToShm(OFS_SENSOR_IMU_SUB,  &zeroImu,  sizeof(zeroImu));
        SimuWriteSensorToShm(OFS_SENSOR_GPS_SUB,  &zeroGps,  sizeof(zeroGps));
        SimuWriteSensorToShm(OFS_SENSOR_MAG_SUB,  &zeroMag,  sizeof(zeroMag));
        SimuWriteSensorToShm(OFS_SENSOR_BARO_SUB, &zeroBaro, sizeof(zeroBaro));
    }
#endif

    if (g_Simu.sockFd >= 0) {
        close(g_Simu.sockFd);
        g_Simu.sockFd = -1;
    }

    memset(&g_Simu, 0, sizeof(g_Simu));
    printf("[AFC7-SIMU] 清理完成\n");
}