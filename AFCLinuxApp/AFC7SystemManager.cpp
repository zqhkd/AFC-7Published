/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7SystemManager.cpp
 * 版    本 ： V0.12.260919
 * 描    述 ： AFC-7 A35 侧系统管家实现 (QGC ⇄ A35 ⇄ SHM ⇄ M33 联通闭环 + 自定义遥测上行)
 *
 *   关键设计点：
 *   1. IPC 载荷镜像：分区 9 的 TEnvelopeHeader 之后紧邻的是 calibParams
 *      (而非 actionReq)，故必须以 calibParams 首地址为载荷基址，写入
 *      「标定参数 + 动作指令」的完整镜像，保证 SHMWriteData 帧头寻址正确。
 *   2. 零动态内存：s_ipcPayloadMirror 为静态预分配，遥测循环只做 POD 拷贝
 *      与预构建状态文本的发布，无 new/delete、无容器扩容。
 *   3. 参数伪装 (阶段一)：ParamServer 注入 PX4 静态参数表并拦截 PARAM_SET
 *      回写规范值。已彻底移除裸 UDP 直发测试桩。
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#include "AFC7SystemManager.hpp"

// 测试开关 AFC7_LINUX_APP_FUN_TEST 定义于 AFC7InitA35Para.h，必须在本翻译
// 单元内可见，PublishTelemetryOnce() 的 #ifdef 宏隔离才会真正生效。
#include "AFC7InitA35Para.h"

// SHM 访问层：mmap 与 FetchM33Status 由 AFC7SharedMemMap.c (C 链接) 提供，
// 因此必须以 extern "C" 包裹引入，否则 C++ 符号修饰会导致链接失败。
extern "C" {
#include "AFC7SharedMemMap.h"
}

#include <chrono>
#include <cmath>
#include <cstring>
#include <string>
#include <time.h>
#include <fstream>
#include <iterator>
#include <array>
#include <sys/stat.h>   // mkdir (方向配置目录创建)
#include <nlohmann/json.hpp>

// ---------------------------------------------------------------------------
// 版本伪装：MAVSDK 公开 ServerComponent 未暴露 set_flight_sw_version，但
// ServerComponentImpl::set_flight_sw_version 已作为全局符号导出到 libmavsdk.a。
// 此处最小化前置声明内部类 + 定义公开包装，让内置 ServerComponent 在回应
// MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES 时直接回发正确 flight_sw_version，
// 避免 MavlinkDirectServer 周期广播与内置 0.0.0 应答之间的时序竞争。
// ---------------------------------------------------------------------------
namespace mavsdk {
class ServerComponentImpl {
public:
    void set_flight_sw_version(uint32_t flight_sw_version);
    void set_base_mode(uint8_t base_mode);
    void set_custom_mode(uint32_t custom_mode);
    void add_capabilities(uint64_t capabilities);
    void set_vendor_id(uint16_t vendor_id);
    void set_product_id(uint16_t product_id);
};

void ServerComponent::set_flight_sw_version(uint32_t flight_sw_version) {
    _impl->set_flight_sw_version(flight_sw_version);
}

void ServerComponent::set_base_mode(uint8_t base_mode) {
    _impl->set_base_mode(base_mode);
}

void ServerComponent::set_custom_mode(uint32_t custom_mode) {
    _impl->set_custom_mode(custom_mode);
}

void ServerComponent::add_capabilities(uint64_t capabilities) {
    _impl->add_capabilities(capabilities);
}

void ServerComponent::set_vendor_id(uint16_t vendor_id) {
    _impl->set_vendor_id(vendor_id);
}

void ServerComponent::set_product_id(uint16_t product_id) {
    _impl->set_product_id(product_id);
}
}  // namespace mavsdk

// =========================================================================
// 配置常量
// =========================================================================
namespace {
constexpr int      kTelemetryPeriodMs = 20;   // 遥测上报周期 1Hz (可调至 20ms=50Hz)
constexpr uint64_t kUsecPerSec       = 1000000ULL;

// 阶段 1.5：QGC 严苛开机检查所需伪装的 PX4 Pro 固件版本 (要求 ≥1.14.4)。
// flight_sw_version 采用 PX4 大端打包：major<<24 | minor<<16 | patch<<8 | type。
constexpr uint8_t  kFwVerMajor = 1;
constexpr uint8_t  kFwVerMinor = 14;
constexpr uint8_t  kFwVerPatch = 4;
constexpr uint8_t  kFwVerType  = 255;   // FIRMWARE_VERSION_TYPE_OFFICIAL (stable)
constexpr uint32_t kFwVersion  =
    (static_cast<uint32_t>(kFwVerMajor) << 24) |
    (static_cast<uint32_t>(kFwVerMinor) << 16) |
    (static_cast<uint32_t>(kFwVerPatch) << 8)  |
    static_cast<uint32_t>(kFwVerType);

constexpr uint64_t kLevelCalDurationUs    = 2000000ULL; // 水平校准时长 (2 秒)

// 阶段 1.6：AFC-7 板卡识别 ID (AUTOPILOT_VERSION 伪装字段)。
//   vendor_id=0x3838 为厂商代码，product_id 复用 Common/AFCSHMTypes.h 的
//   AFC7_PRODUCT_ID (0x0701) 以保证 MAVLink 与 SHM 分区1 同源，QGC 据此识别
//   板卡型号、避免退化为「未知硬件」的简单界面。
constexpr uint16_t kAfcVendorId = 0x3838U;

// 阶段 1.5：AUTOPILOT_VERSION 周期广播间隔 (1 秒)。内置 ServerComponent 会在 QGC
// 请求版本时自动回发 flight_sw_version=0 (0.0.0 → QGC 显示 -1,-1,-1)，且与我方拦截
// 应答存在时序竞争；周期广播 1.14.4 可「压倒」内置 0.0.0，确保 QGC 稳定读到现代版本。
constexpr uint64_t kVersionBroadcastPeriodUs = 200000ULL;   // 5Hz
constexpr uint64_t kSysStatusBroadcastPeriodUs = 200000ULL; // 5Hz (修复3：手动 SYS_STATUS 广播周期)
constexpr uint64_t kStatusResendPeriodUs    = 30000000ULL;  // 30s：周期重发「状态类」STATUSTEXT（配置来源/RC-SE 告警），QGC 任意时刻连接都能看到

#ifdef AFC7_LINUX_APP_FUN_TEST
constexpr int      kTestInjectPeriodMs = 20;    // 测试态 M33 心跳模拟注入周期 (50Hz)
#endif
}  // namespace

// =========================================================================
// PX4 虚拟静态参数表 (阶段一：参数伪装闭环)
// =========================================================================
// QGC v5.1.4 连接 PX4 飞控时会先发起 PARAM_REQUEST_LIST，并依据参数数量与
// 若干「必选参数」完成参数下载与校验；数量不足则进度条卡住、无法进入绿灯
// 「Ready」。此处以硬编码静态表注入 ~30 个 PX4 必备参数，全部视为「只读」：
// 任何来自 QGC 的 PARAM_SET 都会被 OnParam*Changed 拦截并回写规范值，从而
// 保护 A35/M33 既定配置不被地面站意外改写。
namespace {

// int 型虚拟参数条目 (匈牙利命名：pName = 指针型字段前缀)
struct TPx4IntParamEntry {
    const char* pName;   // 参数名 (≤16 字符，符合 MAVLINK_PARAM_KEY_LEN)
    int32_t     value;   // 规范值 (只读)
};

// float 型虚拟参数条目
struct TPx4FloatParamEntry {
    const char* pName;
    float       value;
};

constexpr TPx4IntParamEntry kPx4IntParamTable[] = {
    // ---- 机型与系统能力 ----
    {"SYS_AUTOSTART",    4001},    // 机型定义 (4001 = Generic Quadrotor X, PX4 1.14 官方机型号)
    {"SYS_HAS_ACCEL",    1},       // 具备加速度计
    {"SYS_HAS_GYRO",     1},       // 具备陀螺仪
    {"SYS_HAS_MAG",      1},       // 具备磁力计
    {"SYS_HAS_BARO",     1},       // 具备气压计
    {"SYS_HAS_GPS",      1},       // 具备 GPS
    {"SYS_MC_EST_GROUP", 2},       // 估计器组 (2 = EKF2)

    // ---- 传感器标定 ID / 使能 (QGC 传感器标定 UI 依赖) ----
    {"CAL_ACC0_ID",   1},          // 加速度计 0 器件 ID (QGC 要求 >0 才解锁传感器标定 UI)
    {"CAL_ACC1_ID",   131072},     // 加速度计 1 器件 ID
    {"CAL_GYRO0_ID",  1},          // 陀螺仪 0 器件 ID (>0 即视为已标定)
    {"CAL_GYRO1_ID",  131072},     // 陀螺仪 1 器件 ID
    {"CAL_MAG0_ID",   1},          // 磁力计 0 器件 ID (>0 即视为已标定)
    {"CAL_BARO0_ID",  131072},     // 气压计 0 器件 ID
    {"CAL_ACC0_EN",   1},          // 加速度计 0 使能
    {"CAL_GYRO0_EN",  1},          // 陀螺仪 0 使能
    {"CAL_MAG0_EN",   1},          // 磁力计 0 使能
    {"CAL_BARO0_EN",  1},          // 气压计 0 使能

    // ---- 通信与 MAVLink 占位 (QGC 通信配置页依赖) ----
    {"MAV_TYPE",      2},          // 机型类型 (2 = MAV_TYPE_QUADROTOR)
    {"MAV_SYS_ID",    43},         // 本机系统 ID (与 cfg.set_system_id(43) 一致)
    {"MAV_0_CONFIG",  101},        // MAVLink 实例 0 端口配置 (101 = TELEM1)
    {"MAV_0_MODE",    2},          // MAVLink 实例 0 模式 (2 = Onboard)
    {"MAV_0_RATE",    120000},     // MAVLink 实例 0 波特率 (bytes/s)
    {"MAV_1_CONFIG",  0},          // MAVLink 实例 1 端口配置 (0 = 关闭)
    {"MAV_1_MODE",    0},          // MAVLink 实例 1 模式

    // ---- 安全与遥控 ----
    {"COM_RC_IN_MODE", 1},         // 遥控输入模式 (1 = RC 串口)
    {"COM_ARM_WO_GPS", 1},         // 允许无 GPS 解锁
    {"NAV_RCL_ACT",    0},         // 遥控丢失动作 (0 = 无动作)
    {"BAT_N_CELLS",    3},         // 电池串联数

    // ---- 遥控通道映射 (QGC 必需参数：缺失会报「缺少参数」并锁配置页) ----
    {"RC_MAP_ROLL",     1},        // 横滚   → RC 通道 1
    {"RC_MAP_PITCH",    2},        // 俯仰   → RC 通道 2
    {"RC_MAP_YAW",      4},        // 偏航   → RC 通道 4（Mode2 左手油门/偏航）
    {"RC_MAP_THROTTLE", 3},        // 油门   → RC 通道 3（Mode2 左手油门/偏航）
    {"RC_MAP_FLTMODE",  5},        // 飞行模式开关 → RC 通道 5
    {"RC_MAP_MODE_SW",  5},        // 旧版命名兼容 (QGC 4.4.4 可能查 MODE_SW)

        // ---- 阶段 1.5：补充 PX4 1.14.4 校验所需的整型占位参数 ----
    {"CAL_MAG1_ID",     0},     // 磁力计 1 ID
    {"CAL_MAG2_ID",     0},     // 磁力计 2 ID
    {"NAV_DLL_ACT",     0},     // 数据链路丢失动作 (0 = Disabled)
    {"COM_LOW_BAT_ACT", 0},     // 低电量动作 (0 = Warning)
    {"SYS_AUTOCONFIG",  0},     // 系统自动配置标志
    {"RC_MAP_AUX1",     0},     // 辅助通道 1 映射
    {"RC_MAP_AUX2",     0},     // 辅助通道 2 映射
    {"RC_MAP_FLAPS",    0},     // 襟翼通道映射
    {"COM_FLTMODE1",   -1},     // 飞行模式槽位 1 (-1 = 未分配)
    {"COM_FLTMODE2",   -1},     // 飞行模式槽位 2
    {"COM_FLTMODE3",   -1},     // 飞行模式槽位 3
    {"COM_FLTMODE4",   -1},     // 飞行模式槽位 4
    {"COM_FLTMODE5",   -1},     // 飞行模式槽位 5
    {"COM_FLTMODE6",   -1},     // 飞行模式槽位 6

        // ---- 阶段 1.5：QGC 传感器标定页所需的安装旋转参数 ----
    {"CAL_MAG0_ROT",   0},      // 磁力计 0 安装旋转 (0 = ROTATION_NONE 无旋转)
    {"CAL_MAG1_ROT",   0},      // 磁力计 1 安装旋转
    {"CAL_MAG2_ROT",   0},      // 磁力计 2 安装旋转
    // 注：SENS_BOARD_ROT 已从只读表移除，改为可写方向参数 (见 OnUavConfigParamChanged)，由 PARAM_SET 闭环同步 SHM 分区1。

        // ---- 阶段 1.5：QGC 安全页所需的整型参数 ----
    {"COM_DISARM_LAND", -1},    // 落地后自动上锁延迟 (-1 = 禁用)

        // ---- 阶段 1.5：QGC 遥控器页 / 飞行模式页所需的通道映射参数 ----
    {"RC_MAP_PARAM1",    0},    // 参数调节通道 1
    {"RC_MAP_PARAM2",    0},    // 参数调节通道 2
    {"RC_MAP_PARAM3",    0},    // 参数调节通道 3
    {"RC_MAP_PAY_SW",    0},    // 载荷开关通道
    {"RC_MAP_ARM_SW",    0},    // 解锁开关通道
    {"RC_MAP_GEAR_SW",   0},    // 起落架开关通道
    {"RC_MAP_KILL_SW",   0},    // 急停开关通道
    {"RC_MAP_LOITER_SW", 0},    // 悬停开关通道
    {"RC_MAP_OFFB_SW",   0},    // Offboard 开关通道
    {"RC_MAP_RETURN_SW", 0},    // 返航开关通道
};

constexpr TPx4FloatParamEntry kPx4FloatParamTable[] = {
    // ---- 电池低压保护阈值 (QGC 安全页依赖) ----
    {"BAT_CRIT_THR",    0.07f},    // 严重低电压比例
    {"BAT_EMERGEN_THR", 0.05f},    // 紧急低电压比例
    {"BAT_LOW_THR",     0.15f},    // 低电压比例
    {"BAT_V_CHARGED",   4.2f},     // 满电单体电压
    {"BAT_V_EMPTY",     3.5f},     // 空电单体电压

    // ---- 估计器噪声占位 ----
    {"EKF2_ACC_NOISE",  0.1f},     // 加速度计噪声
    {"EKF2_GYR_NOISE",  0.001f},   // 陀螺仪噪声

    // ---- 悬停推力占位 ----
    {"MPC_THR_HOVER",   0.5f},     // 悬停油门比例

    // ---- 阶段 1.5：补充 PX4 1.14.4 校验所需的浮点占位参数 ----
    {"RTL_LAND_DELAY",  -1.0f}, // 返航降落延迟 (秒)
    {"RTL_DESCEND_ALT", 30.0f}, // 返航下降高度 (米)
    {"RTL_RETURN_ALT",  30.0f}, // 返航高度 (米)
    {"COM_RC_LOSS_T",   0.5f},  // 遥控器丢失超时判定 (秒)

    // ---- 阶段 1.5：差压空速计零偏 (QGC 传感器页显示的 SENS_SPRES_OFF 实为 DPRES 误读) ----
    {"SENS_DPRES_OFF", 0.0f},   // 差压传感器零偏 (Pa)

    // ---- 阶段 1.5：飞控板安装偏置 (QGC 传感器页方向/偏置配置依赖，0 = 无偏置) ----
    {"SENS_BOARD_X_OFF", 0.0f}, // 飞控板 X 轴安装偏置 (m)
    {"SENS_BOARD_Y_OFF", 0.0f}, // 飞控板 Y 轴安装偏置 (m)
    {"SENS_BOARD_Z_OFF", 0.0f}, // 飞控板 Z 轴安装偏置 (m)

    // ---- 阶段 1.5：QGC 安全页所需的浮点参数 ----
    {"GF_MAX_VER_DIST", 0.0f},  // 地理围栏最大垂直距离 (0 = 禁用)
    {"GF_MAX_HOR_DIST", 0.0f},  // 地理围栏最大水平距离 (0 = 禁用)
    {"CP_DIST",       -1.0f},   // 避障/伴随机安全距离 (-1 = 禁用)

    // ---- 阶段 1.5：QGC PID Tuning 页所需的速率环增益 ----
    {"MC_ROLLRATE_K",  0.15f},  // 横滚角速率 P 增益
    {"MC_ROLLRATE_D",  0.0f},   // 横滚角速率 D 增益
    {"MC_ROLLRATE_I",  0.0f},   // 横滚角速率 I 增益
    {"MC_PITCHRATE_K", 0.15f},  // 俯仰角速率 P 增益
    {"MC_PITCHRATE_D", 0.0f},
    {"MC_PITCHRATE_I", 0.0f},
    {"MC_YAWRATE_K",   0.15f},
    {"MC_YAWRATE_I",   0.0f},

    // ---- 阶段 1.5：QGC 遥控器/飞行模式页所需的开关阈值 ----
    {"RC_ARMSWITCH_TH",  0.0f},
    {"RC_GEAR_TH",       0.0f},
    {"RC_KILLSWITCH_TH", 0.0f},
    {"RC_LOITER_TH",     0.0f},
    {"RC_OFFB_TH",       0.0f},
    {"RC_RETURN_TH",     0.0f},
};

constexpr size_t kPx4IntParamCount =
    sizeof(kPx4IntParamTable) / sizeof(kPx4IntParamTable[0]);
constexpr size_t kPx4FloatParamCount =
    sizeof(kPx4FloatParamTable) / sizeof(kPx4FloatParamTable[0]);

// 按名称查找 int 规范值；命中返回 true 并输出规范值
bool FindPx4IntParamValue(const std::string& name, int32_t& outValue) {
    for (size_t i = 0; i < kPx4IntParamCount; ++i) {
        if (name == kPx4IntParamTable[i].pName) {
            outValue = kPx4IntParamTable[i].value;
            return true;
        }
    }
    return false;
}

// 按名称查找 float 规范值；命中返回 true 并输出规范值
bool FindPx4FloatParamValue(const std::string& name, float& outValue) {
    for (size_t i = 0; i < kPx4FloatParamCount; ++i) {
        if (name == kPx4FloatParamTable[i].pName) {
            outValue = kPx4FloatParamTable[i].value;
            return true;
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// 阶段三：控制参数在线调参 (QGC PARAM_SET → SHM 分区7 字节缓冲)
//   控制参数「名字 → 偏移/默认」描述表由 M33 启动写入 SHM 分区12（MBD 工具链生成），
//   A35 启动读取该描述表后，把分区7 载荷当作「按偏移寻址的字节数组」读写，彻底解耦
//   A35 二进制与 Common/AFCControlParam.h 的结构体布局（MBD 改结构体只重编 M33）。
// ---------------------------------------------------------------------------

// A35 侧控制参数 RAM 主拷贝（QGC 显示/写入镜像；PARAM_SET 后 SyncCtrlParamToShm 回写 SHM）。
//   __attribute__((aligned(8))) 保证镜像内 float/u32 按 4 字节对齐访问（AArch64 Device Memory 对齐铁律）。
static uint8_t g_ctrlParamMirror[AFC_CTRL_PARAM_PAYLOAD_MAX] __attribute__((aligned(8)));
static uint32_t g_ctrlParamVer = 0U;   // 参数版本号（每次写 SHM 自增）

// 运行时参数表：从 SHM 分区12 描述区填充（非编译期常量，A35 不再硬编码字段偏移）
static TAfcCtrlParamDesc g_ctrlParamTable[AFC_CTRL_PARAM_DESC_MAX];
static size_t            g_ctrlParamCount = 0U;

// 命中返回字段 float* 指针（写入镜像），未命中返回 nullptr
float* FindCtrlParamField(const std::string& name) {
    for (size_t i = 0; i < g_ctrlParamCount; ++i) {
        if (name == g_ctrlParamTable[i].name) {
            return reinterpret_cast<float*>(g_ctrlParamMirror + g_ctrlParamTable[i].offset);
        }
    }
    return nullptr;
}

// 写元数据（版本/门控）到镜像固定偏移 AFC_CTRL_PARAM_META_OFFSET
static void WriteCtrlParamMeta(uint32_t ver, uint32_t tuningEnable) {
    TSvmCtrlParamMeta meta;
    meta.u32ParamVer     = ver;
    meta.u32TuningEnable = tuningEnable;
    meta.u32Reserved     = 0U;
    memcpy(g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, &meta, sizeof(meta));
}

// 读 SHM 分区12 描述区 → 运行时参数表；返回 true=成功（magic/count 有效）
static bool LoadCtrlParamDescriptorFromShm() {
    if (!g_pShmBase) {
        return false;
    }
    TSvmCtrlParamDesc desc;
    TEnvelopeHeader   hdr;
    if (!SHMReadData(&hdr, &desc,
                     (volatile void*)&g_pShmBase->ctrlParamDescPart.desc,
                     sizeof(desc))) {
        return false;
    }
    if (desc.magic != AFC_CTRL_PARAM_DESC_MAGIC ||
        desc.count == 0U || desc.count > AFC_CTRL_PARAM_DESC_MAX) {
        return false;
    }
    g_ctrlParamCount = desc.count;
    for (uint32_t i = 0; i < desc.count; ++i) {
        g_ctrlParamTable[i] = desc.entries[i];
        g_ctrlParamTable[i].name[sizeof(g_ctrlParamTable[i].name) - 1] = '\0';  // 防御性收尾
    }
    return true;
}

// 启动期：读描述区（有界重试等待 M33 稍晚写）；超时后不注册任何 float 控制参数
//   （仅保留 AFC_TUNING_EN 门控），避免 A35 内嵌陈旧 offset 与 MBD 新结构体漂移。
static void LoadCtrlParamTable(bool shmReady) {
    if (shmReady) {
        constexpr int kMaxRetries = 500;   // 500 × 10ms ≈ 5s（覆盖 M33 侧启动延迟 + 裕量）
        constexpr int kRetryMs    = 10;
        for (int i = 0; i < kMaxRetries; ++i) {
            if (LoadCtrlParamDescriptorFromShm()) {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(kRetryMs));
        }
    }
    g_ctrlParamCount = 0U;   // 描述区不可用：QGC 只显示 AFC_TUNING_EN，无 AFC_* float 参数
}

// 控制参数缺省值：按描述表 def 写入镜像（float 区），元数据写固定偏移
void InitCtrlParamDefaults() {
    memset(g_ctrlParamMirror, 0, sizeof(g_ctrlParamMirror));
    for (size_t i = 0; i < g_ctrlParamCount; ++i) {
        float* pField = reinterpret_cast<float*>(g_ctrlParamMirror + g_ctrlParamTable[i].offset);
        *pField = g_ctrlParamTable[i].def;
    }
    WriteCtrlParamMeta(g_ctrlParamVer, 0U);   // 版本 0，门控 0（默认禁止空中调参）
}

// ---------------------------------------------------------------------------
// 控制参数持久化：afc7CtrlParam.json（name→float + 版本 + 空中调参门控）
//   A35 为控制参数唯一真源：启动期读文件覆盖默认值 → provide 给 QGC（QGC 显示文件值）
//   → SyncCtrlParamToShm 推给 M33；QGC PARAM_SET 后写回文件，保证掉电/重启一致。
//   无论「AFC-7 先启动、QGC 后连」还是「QGC 先启动、AFC-7 后上电」，QGC 最终都以
//   A35 读入/注册的文件值为准，天然消除地面站与飞控两侧不一致。
// ---------------------------------------------------------------------------

// 控制参数文件保存路径 (与 afc7Config.json 同目录)
constexpr const char* kCtrlParamConfigPath = AFC7_PARA_DIR "/afc7CtrlParam.json";

// 启动期：从文件读控制参数，覆盖 RAM 镜像（按名字匹配，未匹配保持默认值）
//   返回 true=成功载入；false=无文件/解析失败，保持默认值。
static bool LoadCtrlParamFromFile() {
    std::ifstream f(kCtrlParamConfigPath, std::ios::binary);
    if (!f.is_open()) {
        return false;   // 首次启动无文件，保持默认值
    }
    std::string content((std::istreambuf_iterator<char>(f)),
                        std::istreambuf_iterator<char>());
    auto j = nlohmann::json::parse(content, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
        return false;
    }
    // 恢复版本号（跨 A35 重启保持单调递增，避免 M33 端版本回退漏载）
    if (j.contains("version") && j["version"].is_number_unsigned()) {
        g_ctrlParamVer = j["version"].get<uint32_t>();
    }
    // 恢复空中调参门控（元数据固定偏移）
    if (j.contains("tuning_enable") && j["tuning_enable"].is_number_integer()) {
        TSvmCtrlParamMeta meta;
        memcpy(&meta, g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, sizeof(meta));
        meta.u32TuningEnable = (j["tuning_enable"].get<int>() != 0) ? 1U : 0U;
        memcpy(g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, &meta, sizeof(meta));
    }
    // 恢复 float 参数（按描述表 name 匹配，命中才覆盖，未命中忽略）
    if (j.contains("params") && j["params"].is_object()) {
        for (auto it = j["params"].begin(); it != j["params"].end(); ++it) {
            if (!it.value().is_number()) {
                continue;
            }
            float* pField = FindCtrlParamField(it.key());
            if (pField != nullptr) {
                *pField = it.value().get<float>();
            }
        }
    }
    return true;
}

// PARAM_SET 后：把当前 RAM 镜像 + 版本号 + 门控写回存盘文件，保证掉电一致
static bool SaveCtrlParamToFile() {
    mkdir(AFC7_PARA_DIR, 0755);   // 确保目录存在 (EEXIST 无害)

    nlohmann::json params = nlohmann::json::object();
    for (size_t i = 0; i < g_ctrlParamCount; ++i) {
        const float* pField = reinterpret_cast<const float*>(g_ctrlParamMirror + g_ctrlParamTable[i].offset);
        params[g_ctrlParamTable[i].name] = *pField;
    }

    TSvmCtrlParamMeta meta;
    memcpy(&meta, g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, sizeof(meta));

    nlohmann::json j = {
        {"version",       g_ctrlParamVer},
        {"tuning_enable", static_cast<int>(meta.u32TuningEnable)},
        {"params",        params},
    };

    std::ofstream f(kCtrlParamConfigPath, std::ios::trunc);
    if (!f.is_open()) {
        return false;
    }
    f << j.dump(4) << "\n";
    f.close();
    return true;
}

// ---------------------------------------------------------------------------
// 阶段 1.6：可写无人机配置参数 (QGC 可修改)
//   三个参数在 QGC 参数页可查、可改：SENS_BOARD_ROT (全板唯一板→体旋转)、
//   AFC_RC_PROTOCOL (遥控接收协议)、AFC_UAV_ID (集群 ID)；
//   修改后由 OnUavConfigParamChanged 接受新值并同步 SHM 分区1 (T_SHM_SysParams)
//   与 afc7Config.json。机架电机配置 (数组) 暂不参数化，仅走 JSON 文件。
// ---------------------------------------------------------------------------

// 无人机配置持久化路径 (方向 + 遥控 + 机架电机，与 afc7Config.json 同目录)
constexpr const char* kUavConfigPath = AFC7_PARA_DIR "/afc7Config.json";

// PX4 安装旋转枚举上界 (ROTATION_MAX=39，留余量到 63)
constexpr int32_t kMaxRotationValue = 63;

}  // namespace

// =========================================================================
// IPC 动作码 (单一真源 = Common/AFCSHMTypes.h 的 AFC7_IPC_CMD_*，与 M33 共用)
// =========================================================================
namespace A35IpcAction {
constexpr uint16_t ARM       = AFC7_IPC_CMD_ARM;
constexpr uint16_t DISARM    = AFC7_IPC_CMD_DISARM;
constexpr uint16_t LED_ON    = AFC7_IPC_CMD_LED_ON;
constexpr uint16_t LED_OFF   = AFC7_IPC_CMD_LED_OFF;
constexpr uint16_t LED_BLINK = AFC7_IPC_CMD_LED_BLINK;
constexpr uint16_t REBOOT    = AFC7_IPC_CMD_REBOOT;
constexpr uint16_t GPS_SAT_REPORT_ON  = AFC7_IPC_CMD_GPS_SAT_ON;   // 卫星星空图使能
constexpr uint16_t GPS_SAT_REPORT_OFF = AFC7_IPC_CMD_GPS_SAT_OFF;  // 卫星星空图禁用
constexpr uint16_t OPTFLOW_REPORT_ON  = AFC7_IPC_CMD_OPTFLOW_ON;   // 光流/测距使能
constexpr uint16_t OPTFLOW_REPORT_OFF = AFC7_IPC_CMD_OPTFLOW_OFF;  // 光流/测距禁用
constexpr uint16_t MOTOR_TEST         = AFC7_IPC_CMD_MOTOR_TEST;   // 电机测试
constexpr uint16_t ESC_CALIB          = AFC7_IPC_CMD_ESC_CALIB;    // 电调 PWM 标定
}  // namespace A35IpcAction

// =========================================================================
// 分区 9 (ipcReqPart) 有效载荷镜像 —— 启动期静态预分配 (零动态内存)
// =========================================================================
namespace {

// 分区 9 布局 (packed):
//   [0..16)  TEnvelopeHeader header
//   [16..272) TSHMSensorCalibParam calibParams   (256B)
//   [272..536) TIpcActionReq actionReq            (264B)
//   [536..2048) u8Reserved
// SHMWriteData 的帧头恒位于 pPayloadAddr 前 sizeof(TEnvelopeHeader) 字节，
// 因此「帧头之后紧邻的载荷首字段」是 calibParams，动作指令必须随完整镜像写入。
struct __attribute__((packed)) TIpcRequestPayload {
    TSHMSensorCalibParam calibParams;
    TIpcActionReq        actionReq;
};

// 唯一写入镜像：生命周期 = 进程；保持标定参数不变，仅更新 actionReq 字段。
TIpcRequestPayload s_ipcPayloadMirror;

// 单调时钟微秒 (与 SHM 广义时统约定一致，避免 wall-clock 跳变)
uint64_t GetMonotonicUs() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * kUsecPerSec + (uint64_t)ts.tv_nsec / 1000ULL;
}

}  // namespace

// =========================================================================
// 生命周期
// =========================================================================

AFC7SystemManager::~AFC7SystemManager() {
    Deinit();
}

bool AFC7SystemManager::Init() {
// 启动期静默窗口：前 5 秒内的 "Sending message failed" 全部丢弃
    const auto appStartTime = std::chrono::steady_clock::now();
    mavsdk::log::subscribe(
        [appStartTime](mavsdk::log::Level level,
                       const std::string& message,
                       const std::string& file, int line) -> bool {
            if (message.find("Sending message failed") != std::string::npos) {
                const auto elapsed = std::chrono::steady_clock::now() - appStartTime;
                if (elapsed < std::chrono::seconds(5)) {
                    return true;  // 启动 5 秒内：丢弃
                }
            }
            return false;  // 其他情况：正常打印
        });

    // [DEBUG ANCHOR]: AFC7SystemManager::Init() 入口。断点观察：单步进入后 m_shmReady
    //   (std::atomic<bool>) 即将被 AFC7SharedMemMap_Init() 赋值，据此确认 SHM 映射成败。

    // 0. 载入无人机配置 (afc7Config.json：方向 + 遥控 + 机架电机) 作为 RAM 初值。
    //    必须在提供 MAVLink 参数与写 SHM 分区1 之前完成。
    LoadUavConfig();
    // 0.5 载入传感器标定参数 (afc7SensorCalib.json)：先写缺省单位阵，再覆盖 JSON。
    InitSensorCalibrationDefaults();
    (void)LoadSensorCalibration();

    // 1. mmap 32KB 共享内存 (0x812F9000)。失败不致命：仅禁用指令下发，遥测仍可用。
    m_shmReady = AFC7SharedMemMap_Init();
    if (m_shmReady.load()) {
        // 启动阶段清零 IPC 载荷镜像，此后不再动态分配
        memset(&s_ipcPayloadMirror, 0, sizeof(s_ipcPayloadMirror));
        // 把本地标定参数写入镜像的 calibParams（分区9 载荷首字段）
        s_ipcPayloadMirror.calibParams = m_sensorCalib;
        // 以载入的配置覆盖 SHM 分区1 (方向 + 遥控协议 + UAV ID)
        SyncSysParamsToShm();
        // 以载入的机架电机配置覆盖 SHM 分区1 (AFC7SharedMemMap_Init 已写缺省 QuadX)
        SyncMotorCfgToShm();
        // 以载入的 RC 通道校准覆盖 SHM 分区1 (缺省恒等)
        AFC7UpdateRcCalibToShm(&m_rcCalib);
        // 把主 IMU/磁力计标定参数写入分区9（M33 启动时读取；M33 版本号变化时重载）
        WriteSensorCalibrationToShm();
        // 卫星星空图上报：地面测试配置使能时，经分区9 IPC 下发 M33 使能 NAV-SAT 逐星上行
        if (m_gpsSatReport) {
            SendGpsSatReport(true);
            // 分区9 是单槽镜像，M33 以 10Hz 轮询；留 200ms 消费窗口，
            // 否则紧接着的下一条 IPC 会覆盖本条，导致前一条丢失。
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        // 光流/测距上报：地面测试/标定配置使能时，经分区9 IPC 下发 M33 使能 MTF02 上行
        if (m_optFlowReport) {
            SendOptFlowReport(true);
        }
        // [DEBUG ANCHOR]: SHM 映射成功 (m_shmReady==true)，分区9 写入就绪。
        //   断点观察：g_pShmBase (volatile TAFC7SharedMemMap*) 非空即映射地址有效。
    } else {
        // [ERROR ANCHOR]: SHM 映射失败 (m_shmReady==false)。断点观察：m_shmReady 为 false、
        //   g_pShmBase==nullptr；进程仅保留遥测上行，禁能一切指令下发。
    }

    // 2. 创建 Mavsdk 实例 (Autopilot 身份) + 绑定 UDP 14550 (QGC 默认接入端口)。
    //    ComponentType::Autopilot 决定 component_id = MAV_COMP_ID_AUTOPILOT1(1)；
    //    而 Heartbeat.autopilot 字段需显式 set_autopilot(Px4) 才会填 MAV_AUTOPILOT_PX4(12)，
    //    否则默认 Unknown → MAV_AUTOPILOT_GENERIC(0)，QGC 将无法识别为 PX4。
    mavsdk::Mavsdk::Configuration cfg{mavsdk::ComponentType::Autopilot};

    cfg.set_system_id(43);                        // 👈 【致命补丁】：必须显式指定 System ID = 43！
    cfg.set_autopilot(mavsdk::Autopilot::Px4);   // Heartbeat.autopilot = 12 (PX4 身份伪装)
    cfg.set_mav_type(static_cast<uint8_t>(MAV_TYPE_QUADROTOR));   // Heartbeat.type = 2 (四旋翼)
    m_mavsdk = std::make_unique<mavsdk::Mavsdk>(cfg);

    // 【时序修复】此处不再立即 add_any_connection：绑定 UDP 会启动 MAVSDK 的 io_context
    //   收发线程，若 QGC 在参数注入完成前抢先发起 PARAM_REQUEST_LIST，会触发
    //   params_locked_down，导致其后 provide 的参数被拒。
    //   连接绑定延后到全部参数与插件初始化完成之后 (见下方「5.5 绑定 UDP」)。
    m_serverComp = m_mavsdk->server_component();

    // 版本伪装：让内置 ServerComponent 回应 AUTOPILOT_VERSION 时直接回 1.14.4，
    // 避免 QGC 读到内置默认 0.0.0（→ -1,-1,-1）而触发「升级固件」警告并回退机型。
    m_serverComp->set_flight_sw_version(kFwVersion);
    m_serverComp->add_capabilities(32767);   // 内置 AUTOPILOT_VERSION 也报全能力位 (0x7FFF)，消除与手动广播的时序竞争
    m_serverComp->set_vendor_id(kAfcVendorId);     // 内置 AUTOPILOT_VERSION 回发厂商 ID (0x3838)
    m_serverComp->set_product_id(AFC7_PRODUCT_ID); // 内置 AUTOPILOT_VERSION 回发板卡型号 (0x0701)

    // 阶段 1.5：让 HEARTBEAT 携带正确的 system_status / base_mode / custom_mode。
    //   内置 ServerComponent 默认 system_status=UNINIT(0)、base_mode=0、custom_mode=0，
    //   QGC 读到「未初始化 + 无自定义模式」会把车辆当作未就绪：右侧仪表盘不渲染、
    //   标定页按默认机型(固定翼)呈现。这里伪装成「地面待命 / PX4 MANUAL」。
    m_serverComp->set_system_status(MAV_STATE_STANDBY);
    m_serverComp->set_base_mode(
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
        MAV_MODE_FLAG_STABILIZE_ENABLED |
        MAV_MODE_FLAG_MANUAL_INPUT_ENABLED);
    m_serverComp->set_custom_mode(65536);   // 修复 2：PX4 MANUAL = main_mode(1)<<16，修复 QGC「未知81:0」

    // 3. 初始化参数服务器 (阶段一：PX4 伪装闭环)。
    //    必须在 QGC 发起 PARAM_REQUEST_LIST 之前完成静态参数注入，否则参数索引
    //    一旦被锁定 (params_locked_down) 将无法再新增参数。
    m_paramServer = std::make_unique<mavsdk::ParamServer>(m_serverComp);
    InitVirtualParams();

    // 4. 初始化遥测插件 (标准 HEARTBEAT 由 ServerComponent 自动发送，无需手动发布)
    m_telemetry = std::make_unique<mavsdk::TelemetryServer>(m_serverComp);

    // 4.5 初始化 MAVLink 直通服务器 (阶段二：自定义遥测 NAMED_VALUE_FLOAT 上行)
    m_mavlinkDirect = std::make_unique<mavsdk::MavlinkDirectServer>(m_serverComp);

    // 4.6 阶段 1.5：消除 QGC 开机检查弹窗
    //   ① MissionRawServer —— 实例化即回空航线列表，消除「任务传输超时」弹窗；
    //   ② 注册 COMMAND_LONG/COMMAND_INT 拦截，处理版本请求 (520) 与标定指令 (241)。
    m_missionRaw = std::make_unique<mavsdk::MissionRawServer>(m_serverComp);
    InitMavlinkInterception();

    // 预构建状态文本 (短字符串走 SSO，遥测循环内不再触发堆分配)
    m_readyStatusText.type = mavsdk::TelemetryServer::StatusTextType::Info;
    m_readyStatusText.text = "AFC-7 A35 Bridge Ready";

    // 5. 初始化动作插件 + 订阅 Arm/Disarm (QGC 解锁按钮 → 动作指令)
    m_action = std::make_unique<mavsdk::ActionServer>(m_serverComp);
    m_action->set_armable(true, true);      // 允许 QGC 解锁
    m_action->set_disarmable(true, true);   // 允许 QGC 上锁

    m_armDisarmHandle = m_action->subscribe_arm_disarm(
        [this](mavsdk::ActionServer::Result res, mavsdk::ActionServer::ArmDisarm ad) {
            OnArmDisarm(res, ad);
        });

    // 订阅 QGC 飞行模式切换 (DO_SET_MODE)：QGC 主界面模式下拉框 / Setup→Flight Modes
    // 页面 RC 开关→模式映射，均经 DO_SET_MODE 下发，映射为 u8FlyCtrlMode 写分区5。
    m_flightModeHandle = m_action->subscribe_flight_mode_change(
        [this](mavsdk::ActionServer::Result res, mavsdk::ActionServer::FlightMode fm) {
            OnFlightModeChange(res, fm);
        });

    // 5.5 绑定 UDP 14550 监听 (QGC 默认接入端口)。
    //     【时序修复】延后到全部参数注入与插件初始化完成之后，确保 QGC 首次
    //     PARAM_REQUEST_LIST 时所有参数 (含自定义 SENS_BOARD_ROT) 均已注册。
    mavsdk::ConnectionResult connResult =
        m_mavsdk->add_any_connection("udpin://0.0.0.0:14550");
    if (connResult != mavsdk::ConnectionResult::Success) {
        // [ERROR ANCHOR]: UDP 14550 监听失败。断点观察：connResult != Success。
        //   此时参数/插件已就绪但无连接，返回 false；Deinit() 会在析构时兜底回收。
        return false;
    }

    // 5.6 可选：USART2（/dev/ttySTM0）作为 MAVLink 串口（与 UDP 14550 并存）。
    //     仅当开关文件存在，且内核控制台已不在 ttySTM0 上时启用；
    //     这样安全模式（仍带 console=ttySTM0）不会与调试控制台冲突。
    bool usart2MavlinkFlag = false;
    {
        std::ifstream flag("/home/root/afc7_usart2_mavlink.enable");
        usart2MavlinkFlag = flag.good();
    }
    bool ttyStm0IsKernelConsole = false;
    {
        // 以实际激活的控制台为准（设备树 stdout-path 也可能把 ttySTM0 变成控制台）。
        std::ifstream active("/sys/class/tty/console/active");
        std::string activeConsoles;
        std::getline(active, activeConsoles);
        ttyStm0IsKernelConsole =
            (activeConsoles.find("ttySTM0") != std::string::npos);
    }
    if (!ttyStm0IsKernelConsole) {
        // 兜底：sysfs 不可用时检查内核命令行。
        std::ifstream cmdline("/proc/cmdline");
        std::string cmdlineText;
        std::getline(cmdline, cmdlineText);
        ttyStm0IsKernelConsole =
            (cmdlineText.find("console=ttySTM0") != std::string::npos);
    }
    if (usart2MavlinkFlag && !ttyStm0IsKernelConsole) {
        const auto serialResult =
            m_mavsdk->add_any_connection("serial:///dev/ttySTM0:460800");
        if (serialResult != mavsdk::ConnectionResult::Success) {
            fprintf(stderr, "[AFC7-MAVSDK] USART2 serial MAVLink connection failed\n");
        } else {
            printf("[AFC7-MAVSDK] USART2 serial MAVLink ready (460800 8N1)\n");
        }
    } else if (usart2MavlinkFlag && ttyStm0IsKernelConsole) {
        fprintf(stderr, "[AFC7-MAVSDK] USART2 serial MAVLink skipped: ttySTM0 is kernel console\n");
    } else {
        printf("[AFC7-MAVSDK] USART2 serial MAVLink disabled\n");
    }

    // 6. 启动后台遥测线程
    m_running = true;
    m_telemetryThread = std::thread(&AFC7SystemManager::TelemetryLoop, this);

    // 6.5 启动时发一次 Bridge Ready 状态文本（仅一次，勿放遥测循环里每秒刷屏 QGC）
    m_telemetry->publish_status_text(m_readyStatusText);

    // 7. 启动测试态 M33 心跳模拟注入线程 (方案 B: 独立 50Hz 周期写端)
#ifdef AFC7_LINUX_APP_FUN_TEST
    if (m_shmReady.load()) {
        m_testInjectRunning = true;
        m_testInjectThread = std::thread(&AFC7SystemManager::TestInjectLoop, this);
        // [DEBUG ANCHOR]: 测试态 50Hz 注入线程已启动。断点观察：m_testInjectRunning==true、
        //   m_testInjectThread.joinable()==true。
    }
#endif

    // 7.5 就绪标志：编排单元 AFC7Boot.service 轮询此文件，出现后才 remoteproc 启动 M33，
    //     保证 M33 读到的是本进程已写入的 SHM 分区1/9（消除 A35/M33 启动时序竞态）。
    {
        std::ofstream ready("/tmp/afc7-a35-ready", std::ios::trunc);
        if (ready.is_open()) {
            ready << "ready\n";
            ready.close();
        }
    }

    // [DEBUG ANCHOR]: Init() 完成，返回 true。断点观察：m_telemetryThread.joinable()==true、
    //   m_action/m_paramServer 非空、m_armDisarmHandle 已订阅，QGC(14550) ⇄ A35 ⇄ SHM 闭环就绪。
    return true;
}

void AFC7SystemManager::Deinit() {
    if (!m_mavsdk) {
        return;  // 从未初始化或已清理
    }

    // [DEBUG ANCHOR]: Deinit() 入口。断点观察：m_mavsdk 非空 (未重复清理)；
    //   随后按「写端(注入)→读端(遥测)→插件→实例」逆序停机。

    // 1. 停止测试态注入线程 (先停写端，再停读端)
#ifdef AFC7_LINUX_APP_FUN_TEST
    m_testInjectRunning = false;
    if (m_testInjectThread.joinable()) {
        m_testInjectThread.join();
    }
#endif

    // 2. 停止后台遥测线程
    m_running = false;
    if (m_telemetryThread.joinable()) {
        m_telemetryThread.join();
    }

    // 3. 释放插件与 Mavsdk 实例 (逆序析构：参数服务器先于 ServerComponent)
    m_paramServer.reset();
    m_action.reset();
    m_telemetry.reset();
    m_mavlinkDirect.reset();
    m_missionRaw.reset();
    m_serverComp.reset();
    m_mavsdk.reset();

    // [DEBUG ANCHOR]: Deinit() 完成。断点观察：m_paramServer/m_action/m_telemetry/
    //   m_serverComp/m_mavsdk 均已 reset() 为空，m_telemetryThread / m_testInjectThread 已 join。
}

// =========================================================================
// 参数伪装 (阶段一)：PX4 静态参数注入 + PARAM_SET 拦截
// =========================================================================

void AFC7SystemManager::InitVirtualParams() {
    // [DEBUG ANCHOR]: InitVirtualParams() 入口。断点观察：m_paramServer 非空；随后逐条
    //   provide_param_int / provide_param_float 将静态表注入参数服务器。

    // 注入 int 型静态参数 (首次 provide 会为每条参数自动挂接 changed 订阅)
    for (size_t i = 0; i < kPx4IntParamCount; ++i) {
        m_paramServer->provide_param_int(kPx4IntParamTable[i].pName,
                                         kPx4IntParamTable[i].value);
    }

    // 注入可写无人机配置参数 (以 RAM 主拷贝为初值，启动期已由 afc7Config.json 载入)
    m_paramServer->provide_param_int("SENS_BOARD_ROT", m_boardRot);
    m_paramServer->provide_param_int("AFC_RC_PROTOCOL", static_cast<int32_t>(m_rcProtocol));
    m_paramServer->provide_param_int("AFC_UAV_ID", static_cast<int32_t>(m_uavId));
    // 授权/密钥 (uint32 存 JSON 全精度；MAVSDK 仅 int32 参数，QGC 侧以 int32 位型回读，>2^31 会显示为负数)
    m_paramServer->provide_param_int("AFC_USER_AUTH", static_cast<int32_t>(m_userAuthCode));
    m_paramServer->provide_param_int("AFC_PROD_KEY", static_cast<int32_t>(m_productKeyCode));
    // 卫星星空图上报开关 (0=关/1=开)：QGC 参数页改此值 → 经分区9 IPC 下发 M33 使能 NAV-SAT
    m_paramServer->provide_param_int("AFC_GPS_SAT_EN", m_gpsSatReport ? 1 : 0);
    // 光流/测距上报开关 (0=关/1=开)：QGC 参数页改此值 → 经分区9 IPC 下发 M33 使能 MTF02 上行
    m_paramServer->provide_param_int("AFC_OPTFLOW_EN", m_optFlowReport ? 1 : 0);

    // 机架电机/舵机配置参数（12 通道 × 5 项；afc7Config.json 为唯一真源，PARAM_SET 闭环写回 + 同步 SHM）
    {
        char nm[24];
        for (uint8_t i = 0; i < AFC7_MOTOR_NUM_MAX; ++i) {
            const int ch = i + 1;   // QGC 1-based 通道号
            snprintf(nm, sizeof(nm), "AFC_CH%d_MOTOR", ch);
            m_paramServer->provide_param_int(nm, static_cast<int32_t>(m_motorCfg.motor[i].u8Motor));
            snprintf(nm, sizeof(nm), "AFC_CH%d_PROTO", ch);
            m_paramServer->provide_param_int(nm, static_cast<int32_t>(m_motorCfg.motor[i].u8Proto));
            snprintf(nm, sizeof(nm), "AFC_CH%d_MIN", ch);
            m_paramServer->provide_param_int(nm, static_cast<int32_t>(m_motorCfg.motor[i].u16MinUs));
            snprintf(nm, sizeof(nm), "AFC_CH%d_MAX", ch);
            m_paramServer->provide_param_int(nm, static_cast<int32_t>(m_motorCfg.motor[i].u16MaxUs));
            snprintf(nm, sizeof(nm), "AFC_CH%d_FREQ", ch);
            m_paramServer->provide_param_int(nm, static_cast<int32_t>(m_motorCfg.motor[i].u16FreqHz));
        }
    }
    // RC 通道校准参数（QGC 遥控器校准页 RC1~RC8 MIN/TRIM/MAX/DZ/REV，缺省恒等；
    // REV 为 QGC 校准拨杆自动检测的反向标志，-1=反向/1=正向，非手动配置项）
    {
        char nm[24];
        for (uint8_t ch = 1; ch <= 8; ++ch) {
            auto provide = [&](const char* suffix, int32_t val) {
                snprintf(nm, sizeof(nm), "RC%u_%s", ch, suffix);
                auto r = m_paramServer->provide_param_int(nm, val);
                if (r != mavsdk::ParamServer::Result::Success) {
                    fprintf(stderr, "[CFG] provide %s -> result %d\n", nm, static_cast<int>(r));
                }
            };
            provide("MIN", static_cast<int32_t>(m_rcCalib.ch[ch - 1].u16MinUs));
            provide("TRIM", static_cast<int32_t>(m_rcCalib.ch[ch - 1].u16TrimUs));
            provide("MAX", static_cast<int32_t>(m_rcCalib.ch[ch - 1].u16MaxUs));
            provide("DZ", static_cast<int32_t>(m_rcCalib.ch[ch - 1].u16DzUs));
            provide("REV", static_cast<int32_t>(m_rcCalib.ch[ch - 1].u8Reversed ? -1 : 1));
        }
    }

    // 电机/舵机通用测试参数（12 通道逐路测试 + 「允许转动」门控）
    m_paramServer->provide_param_int("AFC_TEST_CH",  1);       // 被测通道 (1~12)
    m_paramServer->provide_param_float("AFC_TEST_VAL", 0.0f); // 值（浮点）：电机[0,1] / 舵机[-1,+1]
    m_paramServer->provide_param_int("AFC_TEST_VAL_INT", 0);   // int 版（-1000~+1000 = -1.0~+1.0）：供 QGC「Set RC to Param」绑定（float 版 QGC 绑定不生效）
    fprintf(stderr, "[CFG] ==== 构建标记 AFC_TEST_VAL=float（此日志出现才说明是最新固件）====\n");
    m_paramServer->provide_param_int("AFC_TEST_EN",  0);       // 允许转动 (1=转动, 0=停止)
    m_paramServer->provide_param_int("AFC_RC_TEST_CH", 0);     // 遥控绑定测试通道（1~16），0=关闭；AFC_TEST_EN=1 时该 RC 通道直接驱动舵机/电机

    // 注入 float 型静态参数
    for (size_t i = 0; i < kPx4FloatParamCount; ++i) {
        m_paramServer->provide_param_float(kPx4FloatParamTable[i].pName,
                                           kPx4FloatParamTable[i].value);
    }

    // 阶段三：载入控制参数描述表（SHM 分区12，超时回退内嵌兜底）→ 注入 QGC + 空中调参门控
    LoadCtrlParamTable(m_shmReady.load());
    InitCtrlParamDefaults();          // 默认值（描述表 def）
    LoadCtrlParamFromFile();          // 从存盘文件覆盖（QGC/A35 一致性的唯一真源）
    for (size_t i = 0; i < g_ctrlParamCount; ++i) {
        float* pField = reinterpret_cast<float*>(g_ctrlParamMirror + g_ctrlParamTable[i].offset);
        m_paramServer->provide_param_float(g_ctrlParamTable[i].name, *pField);
    }
    // 空中调参门控：注册文件里的值（非硬编码 0）
    {
        TSvmCtrlParamMeta meta;
        memcpy(&meta, g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, sizeof(meta));
        m_paramServer->provide_param_int("AFC_TUNING_EN", static_cast<int32_t>(meta.u32TuningEnable));
    }
    // 描述表已载入且 SHM 就绪：把文件值推给 M33（版本自增，M33 首次读到非0版本即加载）
    if (g_ctrlParamCount > 0U && m_shmReady.load()) {
        SyncCtrlParamToShm();
    }

    // 订阅参数变更回调：拦截一切 PARAM_SET (本树 MAVSDK 版本提供的是
    // subscribe_changed_param_*，其语义等同 PARAM_SET 拦截点)
    m_changedParamIntHandle = m_paramServer->subscribe_changed_param_int(
        [this](mavsdk::ParamServer::IntParam param) { OnParamIntChanged(param); });
    m_changedParamFloatHandle = m_paramServer->subscribe_changed_param_float(
        [this](mavsdk::ParamServer::FloatParam param) { OnParamFloatChanged(param); });

    // [DEBUG ANCHOR]: 静态参数注入完成。断点观察：kPx4IntParamCount / kPx4FloatParamCount
    //   (共 ~30 条) 已注入，m_changedParamIntHandle / m_changedParamFloatHandle 已订阅。
}

void AFC7SystemManager::OnParamIntChanged(mavsdk::ParamServer::IntParam param) {
    // [DEBUG ANCHOR]: 收到 int 参数变更 (QGC PARAM_SET)。断点观察：param.name / param.value。
    fprintf(stderr, "[PARAM] int %s = %d\n", param.name.c_str(), param.value);

    // 阶段 1.6：无人机配置参数 (可写) —— 接受新值并同步 SHM 分区1 + afc7Config.json。
    //   MAVSDK 的 process_param_set_internally 在触发本回调之前已更新内存参数并回发
    //   PARAM_VALUE，故此处不再回写 (否则值被改回规范值 0 → QGC 显示「未保存」)。
    if (OnUavConfigParamChanged(param)) {
        return;
    }

    // 阶段三：空中调参门控开关 (AFC_TUNING_EN) —— 接受新值并同步 SHM 分区7
    if (param.name == "AFC_TUNING_EN") {
        TSvmCtrlParamMeta meta;
        memcpy(&meta, g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, sizeof(meta));
        meta.u32TuningEnable = (param.value != 0) ? 1U : 0U;
        memcpy(g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, &meta, sizeof(meta));
        SyncCtrlParamToShm();
        SaveCtrlParamToFile();   // 门控开关也持久化，掉电后保持
        return;
    }

    // 其余 PX4 静态参数：拦截回写规范值 (只读保护)
    int32_t canonicalValue = 0;
    if (!FindPx4IntParamValue(param.name, canonicalValue)) {
        return;   // 非本表参数 (理论上不会发生)，忽略
    }

    if (param.value != canonicalValue) {
        // 拦截：回写规范值，拒绝外部修改。provide 对已存在参数返回 OkExistsAlready，
        // 仅更新值并触发一次「规范值」变更广播回 QGC，不会重复订阅、也不会无限递归。
        m_paramServer->provide_param_int(param.name, canonicalValue);
        // [DEBUG ANCHOR]: 已拒绝 PARAM_SET 并回写规范值。断点观察：param.name /
        //   canonicalValue，QGC 参数页应显示值被还原。
    }
}

void AFC7SystemManager::OnParamFloatChanged(mavsdk::ParamServer::FloatParam param) {
    // [DEBUG ANCHOR]: 收到 float 参数变更 (QGC PARAM_SET)。断点观察：param.name / param.value。

    // 电机/舵机测试值（浮点）：电机 [0,1] / 舵机 [-1,+1]
    if (param.name == "AFC_TEST_VAL") {
        float v = param.value;
        if (v < -1.0f) v = -1.0f;
        if (v >  1.0f) v =  1.0f;
        m_motorTestVal = v;
        if (m_motorTestEn) {
            SendMotorTestCurrent();   /* 仅 EN=1 时，改 VAL 才触发（实时扫舵机/电机） */
        }
        /* 诊断：每 25 次打印一次，确认 QGC「Set RC to Param」是否在持续发 PARAM_SET */
        {
            static int s_cnt = 0;
            if ((++s_cnt % 25) == 0) {
                fprintf(stderr, "[CFG] AFC_TEST_VAL=%.3f en=%d\n", v, m_motorTestEn ? 1 : 0);
            }
        }
        return;
    }

    // 阶段三：控制参数 (AFC_ 前缀) —— 接受新值并同步 SHM 分区7
    if (OnControlParamFloatChanged(param)) {
        return;
    }

    // 其余 PX4 静态参数：拦截回写规范值 (只读保护)
    float canonicalValue = 0.0f;
    if (!FindPx4FloatParamValue(param.name, canonicalValue)) {
        return;   // 非本表参数，忽略
    }

    if (param.value != canonicalValue) {
        m_paramServer->provide_param_float(param.name, canonicalValue);
        // [DEBUG ANCHOR]: 已拒绝 PARAM_SET 并回写规范值 (float)。
    }
}

bool AFC7SystemManager::OnControlParamFloatChanged(const mavsdk::ParamServer::FloatParam& param) {
    float* pField = FindCtrlParamField(param.name);
    if (pField == nullptr) {
        return false;   // 非控制参数
    }
    *pField = param.value;   // 更新 RAM 镜像
    SyncCtrlParamToShm();    // 回写 SHM 分区7 + 版本自增
    SaveCtrlParamToFile();   // 写回存盘文件，保证掉电/重启一致
    return true;
}

void AFC7SystemManager::SyncCtrlParamToShm() {
    if (!m_shmReady.load() || !g_pShmBase) {
        return;
    }
    // 版本自增写入镜像元数据（保持当前门控值不变），再整块写回分区 7 字节缓冲
    TSvmCtrlParamMeta meta;
    memcpy(&meta, g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, sizeof(meta));
    meta.u32ParamVer = ++g_ctrlParamVer;
    memcpy(g_ctrlParamMirror + AFC_CTRL_PARAM_META_OFFSET, &meta, sizeof(meta));

    volatile void* pPayload = (volatile void*)&g_pShmBase->algCmdPart.controlParam;
    SHMWriteData(pPayload, g_ctrlParamMirror, sizeof(g_ctrlParamMirror), 0U);
}

// =========================================================================
// 阶段 1.6：方向参数 PARAM_SET 闭环 (SHM 分区1 + afc7Config.json)
// =========================================================================

// 解析 "AFC_CH{n}_{field}" → 通道索引(0-based) + 字段类型；非法返回 false
// field: 0=MOTOR 1=PROTO 2=MIN 3=MAX 4=FREQ
static bool ParseMotorChParamName(const std::string& name, int& chIdx, int& field) {
    const char* p = name.c_str();
    if (strncmp(p, "AFC_CH", 6) != 0) return false;
    p += 6;
    int ch = atoi(p);
    if (ch < 1 || ch > static_cast<int>(AFC7_MOTOR_NUM_MAX)) return false;
    while (*p >= '0' && *p <= '9') ++p;
    if (*p != '_') return false;
    ++p;
    if      (strcmp(p, "MOTOR") == 0) field = 0;
    else if (strcmp(p, "PROTO") == 0) field = 1;
    else if (strcmp(p, "MIN")   == 0) field = 2;
    else if (strcmp(p, "MAX")   == 0) field = 3;
    else if (strcmp(p, "FREQ")  == 0) field = 4;
    else return false;
    chIdx = ch - 1;
    return true;
}

// 解析 "RC{ch}_{MIN|TRIM|MAX|DZ|REV}" → 通道索引(0-based, CH1~CH8) + 字段类型；非法返回 false
// field: 0=MIN 1=TRIM 2=MAX 3=DZ 4=REV（QGC 遥控器校准页标准命名，拨杆自动检测反向）
static bool ParseRcCalibParamName(const std::string& name, int& chIdx, int& field) {
    if (name.size() < 4 || name[0] != 'R' || name[1] != 'C') return false;
    const char* p = name.c_str() + 2;
    int ch = atoi(p);
    if (ch < 1 || ch > 8) return false;
    while (*p >= '0' && *p <= '9') ++p;
    if (*p != '_') return false;
    ++p;
    if      (strcmp(p, "MIN")      == 0) field = 0;
    else if (strcmp(p, "TRIM")     == 0) field = 1;
    else if (strcmp(p, "MAX")      == 0) field = 2;
    else if (strcmp(p, "DZ")       == 0) field = 3;
    else if (strcmp(p, "REV")      == 0) field = 4;   /* PX4: -1=反向 0=自动 1=正常 */
    else return false;
    chIdx = ch - 1;
    return true;
}

bool AFC7SystemManager::OnUavConfigParamChanged(const mavsdk::ParamServer::IntParam& param) {
    int32_t v = param.value;

    if (param.name == "SENS_BOARD_ROT") {
        // 范围钳制：负值 / 超界回落到 ROTATION_NONE (0)
        if (v < 0 || v > kMaxRotationValue) {
            v = 0;
        }
        m_boardRot = static_cast<uint8_t>(v);
    } else if (param.name == "AFC_RC_PROTOCOL") {
        // 只接受已实现协议 SBUS(1)/CRSF(2)/FPORT(3)，AUTO(0)/越界回落 SBUS
        if (v < static_cast<int32_t>(AFC7_RC_PROTO_SBUS) || v > static_cast<int32_t>(AFC7_RC_PROTO_FPORT)) {
            v = static_cast<int32_t>(AFC7_RC_PROTO_SBUS);
        }
        m_rcProtocol = static_cast<uint8_t>(v);
    } else if (param.name == "AFC_UAV_ID") {
        // 集群 UAV ID 取低 16 位
        m_uavId = static_cast<uint16_t>(v & 0xFFFF);
    } else if (param.name == "AFC_USER_AUTH") {
        // int32 → uint32 位级回读（>2^31 时 QGC 侧显示负数，此处按位还原）
        m_userAuthCode = static_cast<uint32_t>(v);
        fprintf(stderr, "[CFG] PARAM_SET AFC_USER_AUTH: v(int32)=%d -> userAuthCode(uint32)=%u (0x%08X)\n",
                v, m_userAuthCode, m_userAuthCode);
    } else if (param.name == "AFC_PROD_KEY") {
        m_productKeyCode = static_cast<uint32_t>(v);
        fprintf(stderr, "[CFG] PARAM_SET AFC_PROD_KEY: v(int32)=%d -> productKeyCode(uint32)=%u (0x%08X)\n",
                v, m_productKeyCode, m_productKeyCode);
    } else if (param.name == "AFC_GPS_SAT_EN") {
        // 卫星星空图开关：不经分区1 sysParams，改经分区9 IPC 下发 M33 使能/禁用 NAV-SAT
        m_gpsSatReport = (v != 0);
        SendGpsSatReport(m_gpsSatReport);
        SaveUavConfig();   // 持久化，重启后保持
        fprintf(stderr, "[CFG] PARAM_SET AFC_GPS_SAT_EN=%d\n", m_gpsSatReport ? 1 : 0);
        return true;
    } else if (param.name == "AFC_OPTFLOW_EN") {
        // 光流/测距开关：经分区9 IPC 下发 M33 使能/禁用 MTF02 上行
        m_optFlowReport = (v != 0);
        SendOptFlowReport(m_optFlowReport);
        SaveUavConfig();   // 持久化，重启后保持
        fprintf(stderr, "[CFG] PARAM_SET AFC_OPTFLOW_EN=%d\n", m_optFlowReport ? 1 : 0);
        return true;
    } else if (param.name == "AFC_TEST_VAL_INT") {
        /* int 版测试值（-1000~+1000 = -1.0~+1.0）：QGC「Set RC to Param」绑定 float 参数不生效，
         * 故提供此 int 参数供遥控绑定；A35 换算成浮点并触发。 */
        int32_t iv = (v < -1000) ? -1000 : ((v > 1000) ? 1000 : v);
        m_motorTestVal = static_cast<float>(iv) / 1000.0f;
        if (m_motorTestEn) {
            SendMotorTestCurrent();
        }
        return true;
    } else if (param.name == "AFC_TEST_CH") {
        /* AFC_TEST_CH = 通道身份（1~8=M1~M8 电机，9~20=S1~S12 舵机），与 AFC_CH{n}_MOTOR 的 u8Motor
         * 编码一致。反查物理通道号：找到 u8Motor==v 的那一路。这样「设通道5=S1 后，测 S1 就填 9」。 */
        int32_t physCh = 0;
        if (v >= 1 && v <= static_cast<int32_t>(AFC7_CH_SERVO_MAX)) {
            for (uint8_t i = 0; i < AFC7_MOTOR_NUM_MAX; ++i) {
                if (m_motorCfg.motor[i].u8Motor == static_cast<uint8_t>(v)) {
                    physCh = static_cast<int32_t>(i + 1);
                    break;
                }
            }
        }
        if (physCh == 0) {
            physCh = 1;   /* 该 M/S 编号未配置到任何物理通道：回退通道1 */
        }
        m_motorTestCh = static_cast<uint8_t>(physCh);
        if (m_motorTestEn) {
            SendMotorTestCurrent();   /* 仅 EN=1 时，换通道才触发 */
        }
        {
            char help[56];
            if (AFC7_CH_IS_MOTOR(v)) {
                snprintf(help, sizeof(help), "AFC_TEST_CH=%d (M%d) -> 物理通道%d", v, AFC7_CH_MOTOR_NO(v), physCh);
            } else if (AFC7_CH_IS_SERVO(v)) {
                snprintf(help, sizeof(help), "AFC_TEST_CH=%d (S%d) -> 物理通道%d", v, AFC7_CH_SERVO_NO(v), physCh);
            } else {
                snprintf(help, sizeof(help), "AFC_TEST_CH=%d -> 物理通道%d", v, physCh);
            }
            mavsdk::TelemetryServer::StatusText txt;
            txt.type = mavsdk::TelemetryServer::StatusTextType::Info;
            txt.text = help;
            m_telemetry->publish_status_text(txt);
        }
        return true;
    } else if (param.name == "AFC_TEST_EN") {
        // 「允许转动」门控：仅一个状态位。EN=1 不触发转动（转动由 CH/VAL 变化触发）；
        // EN=0 时立即下发 0 停止（安全回中），之后 CH/VAL 变化不再转动。
        m_motorTestEn = (v != 0);
        if (!m_motorTestEn) {
            SendMotorTestCurrent();   /* 关闭门控：立即停止 */
        }
        fprintf(stderr, "[CFG] PARAM_SET AFC_TEST_EN=%d ch=%d val=%.3f\n", m_motorTestEn ? 1 : 0, m_motorTestCh, m_motorTestVal);
        return true;
    } else if (param.name == "AFC_RC_TEST_CH") {
        /* 遥控绑定测试通道：1~16 有效，其它(含0)关闭。AFC_TEST_EN=1 时由遥测循环把该 RC 通道
         * 映射到 m_motorTestVal 并持续驱动舵机/电机（替代 QGC「Set RC to Param」对 float 不生效的局限）。 */
        m_rcTestCh = (v >= 1 && v <= 16) ? static_cast<uint8_t>(v) : 0U;
        fprintf(stderr, "[CFG] PARAM_SET AFC_RC_TEST_CH=%d\n", m_rcTestCh);
        return true;
    } else {
        // RC 通道校准参数 RC{ch}_{MIN|TRIM|MAX|DZ|REV}（QGC 遥控器校准页下发）
        int rcChIdx = -1, rcField = -1;
        if (ParseRcCalibParamName(param.name, rcChIdx, rcField)) {
            switch (rcField) {
                case 0: m_rcCalib.ch[rcChIdx].u16MinUs   = static_cast<uint16_t>(v < 0 ? 0 : v); break;
                case 1: m_rcCalib.ch[rcChIdx].u16TrimUs  = static_cast<uint16_t>(v < 0 ? 0 : v); break;
                case 2: m_rcCalib.ch[rcChIdx].u16MaxUs   = static_cast<uint16_t>(v < 0 ? 0 : v); break;
                case 3: m_rcCalib.ch[rcChIdx].u16DzUs    = static_cast<uint16_t>(v < 0 ? 0 : v); break;
                case 4: m_rcCalib.ch[rcChIdx].u8Reversed = (v < 0) ? 1U : 0U; break;   /* PX4 REV: -1=反向 */
                default: return false;
            }
            AFC7UpdateRcCalibToShm(&m_rcCalib);
            SaveUavConfig();
            return true;
        }

        // 机架电机/舵机配置参数 AFC_CH{n}_{FUNC|PROTO|MIN|MAX|FREQ}
        int chIdx = -1, field = -1;
        if (ParseMotorChParamName(param.name, chIdx, field)) {
            switch (field) {
                case 0: /* MOTOR：0=未使用，1~8=M1~M8（电机），9~20=S1~S12（舵机） */
                    if (v < 0 || v > static_cast<int32_t>(AFC7_CH_SERVO_MAX)) v = AFC7_CH_UNUSED;
                    m_motorCfg.motor[chIdx].u8Motor = static_cast<uint8_t>(v);
                    {
                        /* 经 STATUSTEXT 上行解码说明，标准 QGC 消息栏立即可见含义 */
                        char help[56];
                        if (AFC7_CH_IS_MOTOR(v)) {
                            snprintf(help, sizeof(help), "AFC_CH%d_MOTOR=%d -> M%d 电机", chIdx + 1, v, AFC7_CH_MOTOR_NO(v));
                        } else if (AFC7_CH_IS_SERVO(v)) {
                            snprintf(help, sizeof(help), "AFC_CH%d_MOTOR=%d -> S%d 舵机", chIdx + 1, v, AFC7_CH_SERVO_NO(v));
                        } else {
                            snprintf(help, sizeof(help), "AFC_CH%d_MOTOR=%d -> 未使用", chIdx + 1, v);
                        }
                        mavsdk::TelemetryServer::StatusText txt;
                        txt.type = mavsdk::TelemetryServer::StatusTextType::Info;
                        txt.text = help;
                        m_telemetry->publish_status_text(txt);
                    }
                    break;
                case 1: /* PROTO：输出类型 EMotorTypType_t */
                    if (v < 0 || v >= static_cast<int32_t>(AFC_MOTOR_TYP_COUNT)) v = AFC_MOTOR_PWM_50HZ;
                    m_motorCfg.motor[chIdx].u8Proto = static_cast<uint8_t>(v);
                    break;
                case 2: /* MIN：PWM 脉宽下限 us */
                    m_motorCfg.motor[chIdx].u16MinUs = static_cast<uint16_t>(v < 0 ? 0 : v);
                    break;
                case 3: /* MAX：PWM 脉宽上限 us */
                    m_motorCfg.motor[chIdx].u16MaxUs = static_cast<uint16_t>(v < 0 ? 0 : v);
                    break;
                case 4: /* FREQ：PWM 刷新频率 Hz / DShot 波特率 kbps */
                    m_motorCfg.motor[chIdx].u16FreqHz = static_cast<uint16_t>(v < 0 ? 0 : v);
                    break;
                default:
                    return false;
            }
            SyncMotorCfgToShm();
            SaveUavConfig();
            {
                /* 可靠性铁律：电机/舵机配置改动【不】动态重初始化，须重启 M33 才生效；
                 * 此处经 STATUSTEXT 提示用户重启（QGC 消息栏可见）。 */
                mavsdk::TelemetryServer::StatusText txt;
                txt.type = mavsdk::TelemetryServer::StatusTextType::Info;
                txt.text = "电机/舵机配置已保存，请重启系统生效";
                m_telemetry->publish_status_text(txt);
            }
            return true;
        }
        return false;   // 非无人机配置参数
    }

    // 同步 SHM 分区1 + 本地配置文件
    SyncSysParamsToShm();
    SaveUavConfig();
    return true;
}

// ---------------------------------------------------------------------------
// SHA-256 (FIPS 180-4) + HMAC-SHA256 自包含实现（无 OpenSSL 依赖），用于运行密钥派生。
// ---------------------------------------------------------------------------
static const uint32_t kSha256K[64] = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2,
};

static inline uint32_t Sha256Ror(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

struct Sha256Ctx { uint32_t h[8]; uint64_t bitlen; uint8_t buf[64]; size_t buflen; };

static void Sha256Init(Sha256Ctx* c) {
    c->h[0] = 0x6a09e667; c->h[1] = 0xbb67ae85; c->h[2] = 0x3c6ef372; c->h[3] = 0xa54ff53a;
    c->h[4] = 0x510e527f; c->h[5] = 0x9b05688c; c->h[6] = 0x1f83d9ab; c->h[7] = 0x5be0cd19;
    c->bitlen = 0; c->buflen = 0;
}

static void Sha256Block(Sha256Ctx* c, const uint8_t p[64]) {
    uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
        w[i] = ((uint32_t)p[i*4] << 24) | ((uint32_t)p[i*4+1] << 16) | ((uint32_t)p[i*4+2] << 8) | p[i*4+3];
    }
    for (int i = 16; i < 64; ++i) {
        uint32_t s0 = Sha256Ror(w[i-15], 7) ^ Sha256Ror(w[i-15], 18) ^ (w[i-15] >> 3);
        uint32_t s1 = Sha256Ror(w[i-2], 17) ^ Sha256Ror(w[i-2], 19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a = c->h[0], b = c->h[1], cc = c->h[2], d = c->h[3];
    uint32_t e = c->h[4], f = c->h[5], g = c->h[6], hh = c->h[7];
    for (int i = 0; i < 64; ++i) {
        uint32_t S1 = Sha256Ror(e, 6) ^ Sha256Ror(e, 11) ^ Sha256Ror(e, 25);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = hh + S1 + ch + kSha256K[i] + w[i];
        uint32_t S0 = Sha256Ror(a, 2) ^ Sha256Ror(a, 13) ^ Sha256Ror(a, 22);
        uint32_t maj = (a & b) ^ (a & cc) ^ (b & cc);
        uint32_t t2 = S0 + maj;
        hh = g; g = f; f = e; e = d + t1; d = cc; cc = b; b = a; a = t1 + t2;
    }
    c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d;
    c->h[4] += e; c->h[5] += f; c->h[6] += g; c->h[7] += hh;
}

static void Sha256Update(Sha256Ctx* c, const uint8_t* data, size_t len) {
    c->bitlen += (uint64_t)len * 8u;
    while (len > 0) {
        size_t take = 64u - c->buflen;
        if (take > len) take = len;
        memcpy(c->buf + c->buflen, data, take);
        c->buflen += take; data += take; len -= take;
        if (c->buflen == 64u) { Sha256Block(c, c->buf); c->buflen = 0; }
    }
}

static void Sha256Final(Sha256Ctx* c, uint8_t out[32]) {
    const uint64_t bitlen = c->bitlen;
    const uint8_t one = 0x80;
    Sha256Update(c, &one, 1);
    const uint8_t zero = 0;
    while (c->buflen != 56u) Sha256Update(c, &zero, 1);
    uint8_t lenb[8];
    for (int i = 0; i < 8; ++i) lenb[i] = (uint8_t)(bitlen >> (56 - i * 8));
    Sha256Update(c, lenb, 8);
    for (int i = 0; i < 8; ++i) {
        out[i*4]   = (uint8_t)(c->h[i] >> 24);
        out[i*4+1] = (uint8_t)(c->h[i] >> 16);
        out[i*4+2] = (uint8_t)(c->h[i] >> 8);
        out[i*4+3] = (uint8_t)(c->h[i]);
    }
}

static void HmacSha256(const uint8_t* key, size_t keyLen, const uint8_t* msg, size_t msgLen, uint8_t out[32]) {
    uint8_t k[64];
    memset(k, 0, sizeof(k));
    if (keyLen > 64u) {
        Sha256Ctx c; Sha256Init(&c); Sha256Update(&c, key, keyLen); uint8_t kh[32]; Sha256Final(&c, kh);
        memcpy(k, kh, 32);
    } else {
        memcpy(k, key, keyLen);
    }
    uint8_t ipad[64], opad[64];
    for (int i = 0; i < 64; ++i) { ipad[i] = k[i] ^ 0x36; opad[i] = k[i] ^ 0x5c; }

    Sha256Ctx c;
    uint8_t ih[32];
    Sha256Init(&c); Sha256Update(&c, ipad, 64); Sha256Update(&c, msg, msgLen); Sha256Final(&c, ih);
    Sha256Init(&c); Sha256Update(&c, opad, 64); Sha256Update(&c, ih, 32); Sha256Final(&c, out);
}

// ---------------------------------------------------------------------------
// 授权：读取芯片 96 位唯一机器码 ID码 (STM32MP257 电子签名区 BSEC UID)
//   96 位写入 uid[3]（uid[0] 为低 32 位），返回 true 表示读取成功。
//   【安全修复 2026-11-23】原实现直接 mmap /dev/mem 读 BSEC 0x44000014：
//   BSEC 是安全 OTP 区，A35 非安全世界直读会触发防火墙违例 → 整机复位。
//   改读内核已导出的 DT 节点 /sys/firmware/devicetree/base/serial-number
//   （U-Boot 由 BSEC UID 写入的 24 位十六进制串），字节序与 BSEC UID0/1/2
//   完全一致，且为普通文件读，零风险。
// ---------------------------------------------------------------------------
static bool ReadChipUid96(uint32_t uid[3]) {
    if (uid == nullptr) {
        return false;
    }
    uid[0] = uid[1] = uid[2] = 0U;

    std::ifstream f("/sys/firmware/devicetree/base/serial-number");
    if (!f.is_open()) {
        return false;
    }
    std::string hex;
    std::getline(f, hex);
    f.close();

    // 清洗：仅保留十六进制字符，剔除可能的 NUL/换行/空白
    std::string s;
    s.reserve(24U);
    for (char c : hex) {
        if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F')) {
            s += c;
        }
    }
    if (s.size() < 24U) {
        return false;
    }

    // 24 位十六进制 = 96 位 = 3×32；每 8 位一个 UID 字（大端十六进制 → uint32）
    auto hex32 = [](const char* p) -> uint32_t {
        uint32_t v = 0U;
        for (int i = 0; i < 8; ++i) {
            char c = p[i];
            v <<= 4;
            if (c >= '0' && c <= '9')      { v |= (uint32_t)(c - '0'); }
            else if (c >= 'a' && c <= 'f') { v |= (uint32_t)(c - 'a' + 10); }
            else if (c >= 'A' && c <= 'F') { v |= (uint32_t)(c - 'A' + 10); }
            else { return 0U; }
        }
        return v;
    };
    uid[0] = hex32(s.data() + 0);
    uid[1] = hex32(s.data() + 8);
    uid[2] = hex32(s.data() + 16);
    return true;
}

// ---------------------------------------------------------------------------
// 授权：由「U码 + Key码 + P码 + ID码 + 时间戳」算法派生 32 位运行密钥。
//   运行密钥 = HMAC-SHA256(key=P码, msg=U码||Key码||P码||ID码||时间戳) 的前 32 位（小端）。
//   运行密钥是 A35→M33 的授权凭据；M33 侧用「运行密钥 + P码」做授权校验。
//   时间戳做进消息，保证掉电重启后运行密钥变化（滚动/防重放）。
// ---------------------------------------------------------------------------
uint32_t AFC7SystemManager::ComputeRunKey() {
    uint32_t uid[3] = {0U, 0U, 0U};
    ReadChipUid96(uid);   // ID码（读取失败时按 0 兜底，运行密钥仍可算出）

    const uint64_t nowUs = GetMonotonicUs();
    const uint32_t pCode = AFC7_PRODUCT_AUTH_CODE;

    // 消息：U码(4) || Key码(4) || P码(4) || ID码(12) || 时间戳(8) = 32 字节，小端字节序
    uint8_t msg[32];
    size_t n = 0;
    auto Put32 = [&](uint32_t v) {
        msg[n++] = (uint8_t)(v & 0xFFu);
        msg[n++] = (uint8_t)((v >> 8) & 0xFFu);
        msg[n++] = (uint8_t)((v >> 16) & 0xFFu);
        msg[n++] = (uint8_t)((v >> 24) & 0xFFu);
    };
    Put32(m_userAuthCode);          // U码
    Put32(m_productKeyCode);        // Key码
    Put32(pCode);                   // P码
    Put32(uid[0]); Put32(uid[1]); Put32(uid[2]);   // ID码 (96位)
    for (int i = 0; i < 8; ++i) { msg[n++] = (uint8_t)(nowUs >> (8 * i)); }   // 时间戳

    // HMAC-SHA256，key = P码 (4 字节小端)
    uint8_t key[4] = { (uint8_t)(pCode & 0xFFu), (uint8_t)((pCode >> 8) & 0xFFu),
                       (uint8_t)((pCode >> 16) & 0xFFu), (uint8_t)((pCode >> 24) & 0xFFu) };
    uint8_t mac[32];
    HmacSha256(key, sizeof(key), msg, sizeof(msg), mac);

    // 取前 4 字节（小端）作为 32 位运行密钥
    return (uint32_t)mac[0] | ((uint32_t)mac[1] << 8) | ((uint32_t)mac[2] << 16) | ((uint32_t)mac[3] << 24);
}

void AFC7SystemManager::SyncSysParamsToShm() {
    if (!m_shmReady.load()) {
        return;
    }

    T_SHM_SysParams params;
    memset(&params, 0, sizeof(params));
    params.u16ProductId          = AFC7_PRODUCT_ID;      // 0x0701 = AFC-7
    params.u8BoardToBodyRotation = m_boardRot;
    params.u8RcProtocol          = m_rcProtocol;
    params.u32RunKey             = ComputeRunKey();      // U码+Key码+P码+ID码+时间戳 派生的运行密钥
    params.u16UavId              = m_uavId;

    AFC7UpdateSysParamsToShm(&params);
}

void AFC7SystemManager::SyncMotorCfgToShm() {
    if (!m_shmReady.load()) {
        return;
    }
    /* 仅当 afc7Config.json 载入了有效电机配置(u8MotorCount>0)才覆盖 SHM 缺省；
     * 否则保留 AFC7InitMotorCfgToShm 写入的缺省 QuadX 配置。
     * 注：改动后【重启 M33 生效】——运行期不动态重初始化，可靠性优先。 */
    if (m_motorCfg.u8MotorCount > 0U) {
        AFC7UpdateMotorCfgToShm(&m_motorCfg);
    }
}

bool AFC7SystemManager::LoadUavConfig() {
    /* 先用缺省机架配置初始化 RAM 主拷贝（u8MotorCount 恒为 12、physCh=通道号、M1~M4/S1~S4），
     * 再以 JSON 逐字段覆盖。保证即使 JSON 缺失/为空，SaveUavConfig 也能写回完整 12 路配置。 */
    AFC7InitMotorCfgDefaults(&m_motorCfg);
    AFC7InitRcCalibDefaults(&m_rcCalib);   /* RC 校准缺省恒等 */

    std::ifstream f(kUavConfigPath, std::ios::binary);
    if (!f.is_open()) {
        return false;   // 首次启动无配置文件：m_motorCfg 已为缺省 12 路配置
    }

    std::string content((std::istreambuf_iterator<char>(f)),
                        std::istreambuf_iterator<char>());
    auto j = nlohmann::json::parse(content, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
        return false;
    }

    // 方向参数
    if (j.contains("SENS_BOARD_ROT") && j["SENS_BOARD_ROT"].is_number_integer()) {
        int32_t v = j["SENS_BOARD_ROT"].get<int32_t>();
        if (v < 0 || v > kMaxRotationValue) {
            v = 0;
        }
        m_boardRot = static_cast<uint8_t>(v);
    }

    // 遥控接收协议 (只接受已实现值 SBUS/CRSF/FPORT；AUTO(0)/越界回落缺省 SBUS；
    //   反相由协议极性 + 板级反相器唯一确定，非配置项)
    if (j.contains("rcProtocol") && j["rcProtocol"].is_number_integer()) {
        int32_t v = j["rcProtocol"].get<int32_t>();
        if (v >= static_cast<int32_t>(AFC7_RC_PROTO_SBUS) && v <= static_cast<int32_t>(AFC7_RC_PROTO_FPORT)) {
            m_rcProtocol = static_cast<uint8_t>(v);
        }
    }

    // 集群 UAV ID (取低 16 位)
    if (j.contains("uavId") && j["uavId"].is_number_integer()) {
        m_uavId = static_cast<uint16_t>(j["uavId"].get<int32_t>() & 0xFFFF);
    }

    // 授权/密钥 (uint32 无符号；is_number_unsigned 保证非负且 ≤2^32-1)
    if (j.contains("userAuthCode") && j["userAuthCode"].is_number_unsigned()) {
        m_userAuthCode = j["userAuthCode"].get<uint32_t>();
    }
    if (j.contains("productKeyCode") && j["productKeyCode"].is_number_unsigned()) {
        m_productKeyCode = j["productKeyCode"].get<uint32_t>();
    }
    fprintf(stderr, "[CFG] LoadUavConfig: userAuthCode=%u (0x%08X), productKeyCode=%u (0x%08X)\n",
            m_userAuthCode, m_userAuthCode, m_productKeyCode, m_productKeyCode);

    // 卫星星空图上报使能 (地面测试用，默认关；true 时启动期经分区9 IPC 下发 GPS_SAT_ON)
    if (j.contains("gpsSatReport") && j["gpsSatReport"].is_boolean()) {
        m_gpsSatReport = j["gpsSatReport"].get<bool>();
    }
    fprintf(stderr, "[CFG] LoadUavConfig: gpsSatReport=%d\n", m_gpsSatReport ? 1 : 0);

    // 光流/测距上报使能 (地面测试/标定用，默认关)
    if (j.contains("optFlowReport") && j["optFlowReport"].is_boolean()) {
        m_optFlowReport = j["optFlowReport"].get<bool>();
    }
    fprintf(stderr, "[CFG] LoadUavConfig: optFlowReport=%d\n", m_optFlowReport ? 1 : 0);

    // 遥控标校归一化 MANUAL_CONTROL 上报使能 (调试阶段开，正式可关)
    if (j.contains("manualControlReport") && j["manualControlReport"].is_boolean()) {
        m_manualControlReport = j["manualControlReport"].get<bool>();
    }
    fprintf(stderr, "[CFG] LoadUavConfig: manualControlReport=%d\n", m_manualControlReport ? 1 : 0);

    // 机架电机配置 (数组，JSON schema: [{"physCh","proto","minUs","maxUs"}, ...])
    if (j.contains("motor") && j["motor"].is_array()) {
        const auto& arr = j["motor"];
        size_t n = arr.size();
        if (n > AFC7_MOTOR_NUM_MAX) {
            n = AFC7_MOTOR_NUM_MAX;
        }
        for (size_t i = 0; i < n; i++) {
            const auto& e = arr[i];
            if (!e.is_object()) {
                continue;
            }
            if (e.contains("physCh") && e["physCh"].is_number_integer()) {
                m_motorCfg.motor[i].u8PhysCh = static_cast<uint8_t>(e["physCh"].get<int32_t>());
            }
            if (e.contains("proto") && e["proto"].is_number_integer()) {
                m_motorCfg.motor[i].u8Proto = static_cast<uint8_t>(e["proto"].get<int32_t>());
            }
            if (e.contains("minUs") && e["minUs"].is_number_integer()) {
                m_motorCfg.motor[i].u16MinUs = static_cast<uint16_t>(e["minUs"].get<int32_t>());
            }
            if (e.contains("maxUs") && e["maxUs"].is_number_integer()) {
                m_motorCfg.motor[i].u16MaxUs = static_cast<uint16_t>(e["maxUs"].get<int32_t>());
            }
            if (e.contains("freqHz") && e["freqHz"].is_number_integer()) {
                m_motorCfg.motor[i].u16FreqHz = static_cast<uint16_t>(e["freqHz"].get<int32_t>());
            } else {
                m_motorCfg.motor[i].u16FreqHz = 50U;   /* 旧配置缺 freqHz：缺省 50Hz */
            }
            /* 功能配置 u8Motor：0=未使用，1~8=M1~M8（电机），9~20=S1~S12（舵机）。
             * 缺省按 proto 反推：servo 前缀 → 舵机；否则 i<8 → M(i+1) 电机，i>=8 → 未使用。 */
            if (e.contains("motor") && e["motor"].is_number_integer()) {
                int32_t mv = e["motor"].get<int32_t>();
                if (mv < 0 || mv > static_cast<int32_t>(AFC7_CH_SERVO_MAX)) mv = AFC7_CH_UNUSED;
                m_motorCfg.motor[i].u8Motor = static_cast<uint8_t>(mv);
            } else {
                uint8_t proto = m_motorCfg.motor[i].u8Proto;
                if (proto >= AFC_SERVO_PWM_CUSTOM) {
                    m_motorCfg.motor[i].u8Motor = static_cast<uint8_t>(AFC7_CH_SERVO_MIN + i);  /* 舵机 S(i+1) */
                } else if (i < 8U) {
                    m_motorCfg.motor[i].u8Motor = static_cast<uint8_t>(i + 1U);                 /* 电机 M(i+1) */
                } else {
                    m_motorCfg.motor[i].u8Motor = AFC7_CH_UNUSED;
                }
            }
        }
        /* u8MotorCount 恒为 12（板级固定 12 路 PWM），已由 AFC7InitMotorCfgDefaults 置位，此处不再随 JSON 数组长度改写 */
    }

    // RC 通道校准 (数组，JSON schema: [{"minUs","trimUs","maxUs","dzUs","reversed"}, ...] CH1~CH8)
    if (j.contains("rcCalib") && j["rcCalib"].is_array()) {
        const auto& arr = j["rcCalib"];
        size_t n = arr.size();
        if (n > 8) n = 8;
        for (size_t i = 0; i < n; i++) {
            const auto& e = arr[i];
            if (!e.is_object()) continue;
            if (e.contains("minUs") && e["minUs"].is_number_integer()) {
                m_rcCalib.ch[i].u16MinUs = static_cast<uint16_t>(e["minUs"].get<int32_t>());
            }
            if (e.contains("trimUs") && e["trimUs"].is_number_integer()) {
                m_rcCalib.ch[i].u16TrimUs = static_cast<uint16_t>(e["trimUs"].get<int32_t>());
            }
            if (e.contains("maxUs") && e["maxUs"].is_number_integer()) {
                m_rcCalib.ch[i].u16MaxUs = static_cast<uint16_t>(e["maxUs"].get<int32_t>());
            }
            if (e.contains("dzUs") && e["dzUs"].is_number_integer()) {
                m_rcCalib.ch[i].u16DzUs = static_cast<uint16_t>(e["dzUs"].get<int32_t>());
            }
            if (e.contains("reversed") && e["reversed"].is_number_integer()) {
                m_rcCalib.ch[i].u8Reversed = (e["reversed"].get<int32_t>() != 0) ? 1U : 0U;
            }
        }
    }
    return true;
}

bool AFC7SystemManager::SaveUavConfig() {
    mkdir(AFC7_PARA_DIR, 0755);   // 确保目录存在 (EEXIST 无害)

    nlohmann::json motorArr = nlohmann::json::array();
    uint8_t n = m_motorCfg.u8MotorCount;
    if (n > AFC7_MOTOR_NUM_MAX) {
        n = AFC7_MOTOR_NUM_MAX;
    }
    for (uint8_t i = 0; i < n; i++) {
        motorArr.push_back({
            {"physCh",  static_cast<int>(m_motorCfg.motor[i].u8PhysCh)},
            {"proto",   static_cast<int>(m_motorCfg.motor[i].u8Proto)},
            {"motor",   static_cast<int>(m_motorCfg.motor[i].u8Motor)},
            {"minUs",   static_cast<int>(m_motorCfg.motor[i].u16MinUs)},
            {"maxUs",   static_cast<int>(m_motorCfg.motor[i].u16MaxUs)},
            {"freqHz",  static_cast<int>(m_motorCfg.motor[i].u16FreqHz)},
        });
    }

    nlohmann::json rcCalibArr = nlohmann::json::array();
    for (uint8_t i = 0; i < 8; i++) {
        rcCalibArr.push_back({
            {"minUs",    static_cast<int>(m_rcCalib.ch[i].u16MinUs)},
            {"trimUs",   static_cast<int>(m_rcCalib.ch[i].u16TrimUs)},
            {"maxUs",    static_cast<int>(m_rcCalib.ch[i].u16MaxUs)},
            {"dzUs",     static_cast<int>(m_rcCalib.ch[i].u16DzUs)},
            {"reversed", static_cast<int>(m_rcCalib.ch[i].u8Reversed)},
        });
    }

    nlohmann::json j = {
        {"SENS_BOARD_ROT", static_cast<int>(m_boardRot)},
        {"rcProtocol",     static_cast<int>(m_rcProtocol)},
        {"uavId",          static_cast<int>(m_uavId)},
        {"userAuthCode",   m_userAuthCode},
        {"productKeyCode", m_productKeyCode},
        {"gpsSatReport",   m_gpsSatReport},
        {"optFlowReport",  m_optFlowReport},
        {"manualControlReport", m_manualControlReport},
        {"motorCount",     static_cast<int>(m_motorCfg.u8MotorCount)},
        {"motor",          motorArr},
        {"rcCalib",        rcCalibArr},
    };

    std::ofstream f(kUavConfigPath, std::ios::trunc);
    if (!f.is_open()) {
        return false;
    }
    f << j.dump(4) << "\n";
    f.close();
    return true;
}

bool getImuDataByShm(TImuData& out,volatile void* pPayload)
{
        // 必须定义函数内的局部临时变量，严禁直接将外部引用传入底层无锁读函数
    TEnvelopeHeader hdr;
    TImuData        imuData;

    // 无锁一致性快照读取：先在局部栈安全校验和拷贝，未锁存或数据撕裂则返回 false
    if (!SHMReadData(&hdr, &imuData, pPayload, sizeof(TImuData))) {
        return false;   // M33 尚未推流 / 锁存未就绪
    }

    // 校验成功后，安全地产出给输出引用
    out = imuData;
    // 校验成功后，安全地产出给输出引用
    return true;
}

// =========================================================================
// 阶段二：分区4 监测数据读取 + 自定义遥测上行 (NAMED_VALUE_FLOAT)
// =========================================================================

bool AFC7SystemManager::FetchM33Monitor(TImuData& out) {
    if (!m_shmReady.load() || !g_pShmBase) {
        return false;
    }

    // 定位分区4 仲裁 IMU 子通道载荷首地址 (独立 TEnvelopeHeader + LatchFlag)
    volatile void* pPayload =
        (volatile void*)&g_pShmBase->m33MonitorPart.imuPacket.sArbitratedImu.data;

    bool bFlg = getImuDataByShm(out, pPayload);
    return bFlg;
}

// =========================================================================
// 阶段三：分区4 主/备惯导各自滤波后的完整 TImuData 读取 (全量 IMU 遥测上行数据源)
// =========================================================================
bool AFC7SystemManager::FetchM33Imu42688(TImuData& out) {
    if (!m_shmReady.load() || !g_pShmBase) {
        return false;
    }

    // 定位分区4 ICM42688 滤波后子通道载荷首地址
    volatile void* pPayload =
        (volatile void*)&g_pShmBase->m33MonitorPart.imuPacket.sICM42688Filtered.data;

    bool bFlg = getImuDataByShm(out, pPayload);

    return bFlg;
}

bool AFC7SystemManager::FetchM33Imu20602(TImuData& out) {
    if (!m_shmReady.load() || !g_pShmBase) {
        return false;
    }

    // 定位分区4 ICM20602 滤波后子通道载荷首地址
    volatile void* pPayload =
        (volatile void*)&g_pShmBase->m33MonitorPart.imuPacket.sICM20602Filtered.data;

    bool bFlg = getImuDataByShm(out, pPayload);

    return bFlg;
}

// =========================================================================
// 阶段四：分区6 遥控 RC_CHANNELS 上行 (QGC 遥控器页面校准数据源)
// =========================================================================
bool AFC7SystemManager::FetchRcData(TRcData& out) {
    if (!m_shmReady.load() || !g_pShmBase) {
        return false;
    }

    // 定位分区6 遥控载荷首地址 (独立 TEnvelopeHeader + LatchFlag)
    volatile void* pPayload = (volatile void*)&g_pShmBase->rcPart.data;

    TEnvelopeHeader hdr;
    TRcData rc;
    if (!SHMReadData(&hdr, &rc, pPayload, sizeof(TRcData))) {
        return false;   // M33 尚未推流 / 锁存未就绪
    }
    out = rc;
    return true;
}

void AFC7SystemManager::PublishRcChannels(const TRcData& rc) {
    if (!m_mavlinkDirect) {
        return;
    }

    // RC_CHANNELS (msg 65)：16 通道 us 值直通 chan1_raw..chan16_raw (μs 量纲一致，无需换算)。
    //   · chan17/18 无数据 → UINT16_MAX 无效标记；
    //   · rssi：SBUS 帧内无 RSSI (rc.u8Rssi=0)，暂直通 0，后续有真 RSSI 再按 0~254 缩放。
    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "RC_CHANNELS";
    msg.system_id           = 43;
    msg.component_id        = 1;
    msg.target_system_id    = 0;   // 广播
    msg.target_component_id = 0;
    msg.fields_json = nlohmann::json{
        {"time_boot_ms", static_cast<uint32_t>(GetMonotonicUs() / 1000ULL)},
        {"chancount", static_cast<uint8_t>(16)},
        {"chan1_raw",  rc.iChannel[0]},
        {"chan2_raw",  rc.iChannel[1]},
        {"chan3_raw",  rc.iChannel[2]},
        {"chan4_raw",  rc.iChannel[3]},
        {"chan5_raw",  rc.iChannel[4]},
        {"chan6_raw",  rc.iChannel[5]},
        {"chan7_raw",  rc.iChannel[6]},
        {"chan8_raw",  rc.iChannel[7]},
        {"chan9_raw",  rc.iChannel[8]},
        {"chan10_raw", rc.iChannel[9]},
        {"chan11_raw", rc.iChannel[10]},
        {"chan12_raw", rc.iChannel[11]},
        {"chan13_raw", rc.iChannel[12]},
        {"chan14_raw", rc.iChannel[13]},
        {"chan15_raw", rc.iChannel[14]},
        {"chan16_raw", rc.iChannel[15]},
        {"chan17_raw", static_cast<uint16_t>(UINT16_MAX)},
        {"chan18_raw", static_cast<uint16_t>(UINT16_MAX)},
        {"rssi", rc.u8Rssi}
    }.dump();

    m_mavlinkDirect->send_message(msg);
}

/* RC 标校换算（镜像 M33 AFCRcCom.c RcCalibrateUs；标校唯一真源在 M33，此处仅用于 MANUAL_CONTROL 调试上行） */
static uint16_t A35RcCalibrateUs(const TRcChCalib& c, uint16_t rawUs)
{
    uint16_t us = rawUs;
    if (c.u8Reversed) {
        us = (uint16_t)((int32_t)c.u16MinUs + (int32_t)c.u16MaxUs - (int32_t)rawUs);
    }
    int32_t v = (int32_t)us - (int32_t)c.u16TrimUs;
    if (v > (int32_t)c.u16DzUs)          v -= (int32_t)c.u16DzUs;
    else if (v < -(int32_t)c.u16DzUs)    v += (int32_t)c.u16DzUs;
    else                                  v = 0;
    float n;
    int32_t spanHi = (int32_t)c.u16MaxUs - (int32_t)c.u16TrimUs;
    int32_t spanLo = (int32_t)c.u16TrimUs - (int32_t)c.u16MinUs;
    if (v >= 0) n = (spanHi > 0) ? (float)v / (float)spanHi : 0.0f;
    else        n = (spanLo > 0) ? (float)v / (float)spanLo : 0.0f;
    if (n > 1.0f) n = 1.0f;
    if (n < -1.0f) n = -1.0f;
    return (uint16_t)(1500 + (int32_t)(n * 500.0f));
}

/* 油门通道标校（两点映射，镜像 M33 AFCRcCom.c RcCalibrateThrottleUs） */
static uint16_t A35RcCalibrateThrottleUs(const TRcChCalib& c, uint16_t rawUs)
{
    uint16_t us = rawUs;
    if (c.u8Reversed) {
        us = (uint16_t)((int32_t)c.u16MinUs + (int32_t)c.u16MaxUs - (int32_t)rawUs);
    }
    int32_t span = (int32_t)c.u16MaxUs - (int32_t)c.u16MinUs;
    if (span <= 0) {
        return 1000;
    }
    int32_t v = (int32_t)us - (int32_t)c.u16MinUs;
    float n = (float)v / (float)span;
    if (n < 0.0f) n = 0.0f;
    if (n > 1.0f) n = 1.0f;
    return (uint16_t)(1000 + (int32_t)(n * 1000.0f));
}

void AFC7SystemManager::PublishManualControl(const TRcData& rc) {
    if (!m_mavlinkDirect) {
        return;
    }

    // MANUAL_CONTROL (msg 69)：标校后归一化值（对照 PX4 rc_update → rc_channels → MANUAL_CONTROL），
    //   供 QGC MAVLink Inspector 侦听调试。通道映射 AETR：CH1=roll, CH2=pitch, CH3=throttle, CH4=yaw。
    //   canonical us ∈ [1000,2000]：roll/pitch/yaw 归一化 [-1000,1000] = (canonical-1500)*2；
    //                               throttle 归一化 [0,1000] = canonical-1000。
    int32_t roll     = A35RcCalibrateUs(m_rcCalib.ch[0], rc.iChannel[0]);
    int32_t pitch    = A35RcCalibrateUs(m_rcCalib.ch[1], rc.iChannel[1]);
    int32_t throttle = A35RcCalibrateThrottleUs(m_rcCalib.ch[2], rc.iChannel[2]);
    int32_t yaw      = A35RcCalibrateUs(m_rcCalib.ch[3], rc.iChannel[3]);

    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "MANUAL_CONTROL";
    msg.system_id           = 43;
    msg.component_id        = 1;
    msg.target_system_id    = 0;
    msg.target_component_id = 0;
    msg.fields_json = nlohmann::json{
        {"target",  0},
        {"x",       static_cast<int16_t>((pitch - 1500) * 2)},    /* pitch */
        {"y",       static_cast<int16_t>((roll - 1500) * 2)},     /* roll  */
        {"z",       static_cast<int16_t>(throttle - 1000)},       /* throttle */
        {"r",       static_cast<int16_t>((yaw - 1500) * 2)},      /* yaw */
        {"buttons", 0},
        {"buttons2", 0},
        {"enabled_extensions", static_cast<uint8_t>(0xFC)},        /* aux1~aux6 有效（bit2~bit7） */
        {"s",       0},
        {"t",       0},
        {"aux1",    static_cast<int16_t>((A35RcCalibrateUs(m_rcCalib.ch[4], rc.iChannel[4]) - 1500) * 2)},   /* CH5 */
        {"aux2",    static_cast<int16_t>((A35RcCalibrateUs(m_rcCalib.ch[5], rc.iChannel[5]) - 1500) * 2)},   /* CH6 */
        {"aux3",    static_cast<int16_t>((A35RcCalibrateUs(m_rcCalib.ch[6], rc.iChannel[6]) - 1500) * 2)},   /* CH7 */
        {"aux4",    static_cast<int16_t>((A35RcCalibrateUs(m_rcCalib.ch[7], rc.iChannel[7]) - 1500) * 2)},   /* CH8 */
        {"aux5",    static_cast<int16_t>((A35RcCalibrateUs(m_rcCalib.ch[8], rc.iChannel[8]) - 1500) * 2)},   /* CH9 */
        {"aux6",    static_cast<int16_t>((A35RcCalibrateUs(m_rcCalib.ch[9], rc.iChannel[9]) - 1500) * 2)}    /* CH10 */
    }.dump();
    m_mavlinkDirect->send_message(msg);
}

void AFC7SystemManager::PublishNamedValueFloat(const char* pName, float value) {
    if (!m_mavlinkDirect) {
        return;
    }

    // NAMED_VALUE_FLOAT (msg 251)：name 字段为 char[10]，pName 须 ≤ 9 字符。
    // fields_json 使用 libmav 字段名 (time_boot_ms / name / value)，由 MavlinkDirectServer
    // 内部字典按 message_name 匹配 msg id 后经 ServerComponent 广播上行。
    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "NAMED_VALUE_FLOAT";
    msg.target_system_id    = 0;   // 广播
    msg.target_component_id = 0;
    msg.system_id    = 43;
    msg.component_id = 1;
    msg.fields_json = nlohmann::json{
        {"time_boot_ms", static_cast<uint32_t>(GetMonotonicUs() / 1000ULL)},
        {"name", std::string(pName)},
        {"value", value}
    }.dump();

    m_mavlinkDirect->send_message(msg);
}

void AFC7SystemManager::PublishAttitudeQuaternion(
    const mavsdk::TelemetryServer::EulerAngle& euler,
    const mavsdk::TelemetryServer::AngularVelocityBody& angular_velocity) {
    if (!m_mavlinkDirect) {
        return;
    }

    // 欧拉角(deg) → 四元数(Hamilton, ZYX 内旋)：q1=w,q2=x,q3=y,q4=z。
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double roll  = static_cast<double>(euler.roll_deg) * kDegToRad;
    const double pitch = static_cast<double>(euler.pitch_deg) * kDegToRad;
    const double yaw   = static_cast<double>(euler.yaw_deg) * kDegToRad;

    const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);

    const float w = static_cast<float>(cr * cp * cy + sr * sp * sy);
    const float x = static_cast<float>(sr * cp * cy - cr * sp * sy);
    const float y = static_cast<float>(cr * sp * cy + sr * cp * sy);
    const float z = static_cast<float>(cr * cp * sy - sr * sp * cy);

    // ATTITUDE_QUATERNION (msg 31)：libmav 字段名 q1/q2/q3/q4 = w/x/y/z，
    // 角速度三轴直通。QGC 飞行视图人工地平依赖该四元数渲染 pitch/roll。
    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "ATTITUDE_QUATERNION";
    msg.system_id           = 43;
    msg.component_id        = 1;
    msg.target_system_id    = 0;   // 广播
    msg.target_component_id = 0;
    msg.fields_json = nlohmann::json{
        {"time_boot_ms", static_cast<uint32_t>(GetMonotonicUs() / 1000ULL)},
        {"q1", w},
        {"q2", x},
        {"q3", y},
        {"q4", z},
        {"rollspeed",  angular_velocity.roll_rad_s},
        {"pitchspeed", angular_velocity.pitch_rad_s},
        {"yawspeed",   angular_velocity.yaw_rad_s}
    }.dump();

    m_mavlinkDirect->send_message(msg);
}

// =========================================================================
// 阶段三：全量 IMU 遥测上行 (HIGHRES_IMU / SCALED_IMU2)
// =========================================================================

// 主惯导 ICM42688 → HIGHRES_IMU (msg 105)
//   字段名对齐 common.xml：xacc/yacc/zacc (m/s²)、xgyro/ygyro/zgyro (rad/s)、
//   temperature (degC) 全部 SI 单位 float 直通；磁/气压由分区3 IST8310/DPS310 提供
//   (mag/baro 非空时填充并置 fields_updated 对应位，空则保持 0)。QGC Analyze → IMU 面板
//   按 IMU1 (id=0) 曲线展示。
void AFC7SystemManager::PublishImu1(const TImuData& imu, const TMagData* mag, const TBaroData* baro) {
    if (!m_mavlinkDirect) {
        return;
    }

    // fields_updated 位图：X/Y/Z accel(bit0-2) + X/Y/Z gyro(bit3-5) + temperature(bit12)；
    // 磁(bit6/7/8)、气压(bit9/11) 仅在 M33 推流有效帧 (指针非空) 时置位。
    uint16_t updated =
        (1U << 0) | (1U << 1) | (1U << 2) |   // xacc / yacc / zacc
        (1U << 3) | (1U << 4) | (1U << 5) |   // xgyro / ygyro / zgyro
        (1U << 12);                            // temperature
    if (mag)  updated |= (1U << 6) | (1U << 7) | (1U << 8);   // xmag / ymag / zmag
    if (baro) updated |= (1U << 9) | (1U << 11);              // abs_pressure / pressure_alt

    // 量纲换算：磁 uT → mGauss (1 uT = 10 mG)；气压 Pa → hPa (÷100)；高度直通 (m)
    const float xmag = mag  ? (mag->fMag.x * 10.0f) : 0.0f;
    const float ymag = mag  ? (mag->fMag.y * 10.0f) : 0.0f;
    const float zmag = mag  ? (mag->fMag.z * 10.0f) : 0.0f;
    const float absPressure  = baro ? (baro->fPress / 100.0f) : 0.0f;
    const float pressureAlt  = baro ? baro->fBarHeight       : 0.0f;

    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "HIGHRES_IMU";
    msg.system_id           = 43;
    msg.component_id        = 1;
    msg.target_system_id    = 0;   // 广播
    msg.target_component_id = 0;
    msg.fields_json = nlohmann::json{
        {"time_usec",      GetMonotonicUs()},
        {"xacc", imu.fAcc[0]},
        {"yacc", imu.fAcc[1]},
        {"zacc", imu.fAcc[2]},
        {"xgyro", imu.fGyro[0]},
        {"ygyro", imu.fGyro[1]},
        {"zgyro", imu.fGyro[2]},
        {"xmag", xmag},
        {"ymag", ymag},
        {"zmag", zmag},
        {"abs_pressure",  absPressure},
        {"diff_pressure", 0.0f},
        {"pressure_alt",  pressureAlt},
        {"temperature",   imu.fTemp},
        {"fields_updated", static_cast<uint16_t>(updated)}
    }.dump();

    m_mavlinkDirect->send_message(msg);
}

// void AFC7SystemManager::PublishImu2(const TImuData& imu) {
//     if (!m_mavlinkDirect) {
//         return;
//     }

//     // fields_updated 位图：X/Y/Z accel(bit0-2) + X/Y/Z gyro(bit3-5) + temperature(bit12)
//     constexpr uint16_t kUpdatedAccGyroTemp =
//         (1U << 0) | (1U << 1) | (1U << 2) |   // xacc / yacc / zacc
//         (1U << 3) | (1U << 4) | (1U << 5) |   // xgyro / ygyro / zgyro
//         (1U << 12);                            // temperature

//     mavsdk::MavlinkDirectServer::MavlinkMessage msg;
//     msg.message_name        = "HIGHRES_IMU";
//     msg.system_id           = 43;
//     msg.component_id        = 2;
//     msg.target_system_id    = 0;   // 广播
//     msg.target_component_id = 0;
//     msg.fields_json = nlohmann::json{
//         {"time_usec",      GetMonotonicUs()},
//         {"xacc", imu.fAcc[0]},
//         {"yacc", imu.fAcc[1]},
//         {"zacc", imu.fAcc[2]},
//         {"xgyro", imu.fGyro[0]},
//         {"ygyro", imu.fGyro[1]},
//         {"zgyro", imu.fGyro[2]},
//         {"xmag", 0.0f},
//         {"ymag", 0.0f},
//         {"zmag", 0.0f},
//         {"temperature", imu.fTemp},
//         {"fields_updated", static_cast<uint16_t>(kUpdatedAccGyroTemp)}
//     }.dump();

//     m_mavlinkDirect->send_message(msg);
// }

// 备惯导 ICM20602 → SCALED_IMU2 (msg 116)
//   字段名对齐 common.xml：xacc/yacc/zacc 单位 mG (int16)、xgyro/ygyro/zgyro 单位
//   mrad/s (int16)、temperature 单位 cdegC (int16)，由 SI 物理值换算并钳位到 int16。
//   QGC Analyze → IMU 面板按 IMU2 (accel_1/gyro_1) 曲线展示。
void AFC7SystemManager::PublishImu2(const TImuData& imu, const TMagData* mag) {
    if (!m_mavlinkDirect) {
        return;
    }

    constexpr double kMs2ToMg    = 1000.0 / 9.80665;   // m/s² → milli-G
    constexpr double kRadSToMrad = 1000.0;             // rad/s → mrad/s
    constexpr double kDegCToCdeg = 100.0;              // °C → cdegC

    // 换算 + 饱和到 int16 (SCALED_IMU2 为 int16 定点，防满量程溢出)
    auto ToI16 = [](double v) -> int16_t {
        if (v >=  32767.0) return  32767;
        if (v <= -32768.0) return -32768;
        return static_cast<int16_t>(v);
    };

    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "SCALED_IMU2";
    msg.system_id           = 43;
    msg.component_id        = 1;
    msg.target_system_id    = 0;   // 广播
    msg.target_component_id = 0;
    msg.fields_json = nlohmann::json{
        {"time_boot_ms", static_cast<uint32_t>(GetMonotonicUs() / 1000ULL)},
        {"xacc", ToI16(imu.fAcc[0]  * kMs2ToMg)},
        {"yacc", ToI16(imu.fAcc[1]  * kMs2ToMg)},
        {"zacc", ToI16(imu.fAcc[2]  * kMs2ToMg)},
        {"xgyro", ToI16(imu.fGyro[0] * kRadSToMrad)},
        {"ygyro", ToI16(imu.fGyro[1] * kRadSToMrad)},
        {"zgyro", ToI16(imu.fGyro[2] * kRadSToMrad)},
        {"xmag", mag ? ToI16(mag->fMag.x * 10.0) : 0},
        {"ymag", mag ? ToI16(mag->fMag.y * 10.0) : 0},
        {"zmag", mag ? ToI16(mag->fMag.z * 10.0) : 0},
        {"temperature", ToI16(imu.fTemp * kDegCToCdeg)}
    }.dump();

    m_mavlinkDirect->send_message(msg);
}

// =========================================================================
// 卫星星空图：GPS_STATUS (msg 25)。字段对齐 common.xml：
//   satellites_visible + 5×uint8[20] (prn/used/elevation/azimuth/snr)。
//   对标 PX4 MavlinkStreamGPSStatus：prn=svId、used=导航解算标志、
//   elevation=仰角(0=天顶/90=地平)、azimuth 按 0~255 映射 0~360°、snr=cno(dBHz)。
//   仅 m_gpsSatReport 使能且 M33 已推流 (u8NumSats>0) 时才发送。
// =========================================================================
void AFC7SystemManager::PublishGpsStatus() {
    if (!m_mavlinkDirect || !m_gpsSatReport) {
        return;
    }

    TGpsSatDataShm sat;
    if (!FetchGpsSatData(&sat)) {
        return;   // 未使能 / 未推流
    }

    uint8_t n = sat.u8NumSats;
    if (n > AFC7_GPS_SAT_MAX) {
        n = AFC7_GPS_SAT_MAX;
    }

    std::array<int, 20> prn{}, used{}, elev{}, azim{}, snr{};
    for (uint8_t i = 0; i < n; i++) {
        prn[i]  = static_cast<int>(sat.aSats[i].u8SvId);
        used[i] = static_cast<int>(sat.aSats[i].u8Used);
        // 仰角：MAVLink 0=天顶/90=地平；原始 i8Elev(-90~90) 钳位到 [0,90]
        int e = static_cast<int>(sat.aSats[i].i8Elev);
        if (e < 0) e = 0;
        if (e > 90) e = 90;
        elev[i] = e;
        // 方位角：MAVLink uint8 按 0~255 映射 0~360°
        int a = static_cast<int>(sat.aSats[i].i16Azim);
        if (a < 0) a += 360;
        if (a >= 360) a -= 360;
        azim[i] = (a * 255) / 360;
        snr[i]  = static_cast<int>(sat.aSats[i].u8Cno);
    }

    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "GPS_STATUS";
    msg.system_id           = 43;
    msg.component_id        = 1;
    msg.target_system_id    = 0;   // 广播
    msg.target_component_id = 0;
    msg.fields_json = nlohmann::json{
        {"satellites_visible",   static_cast<int>(n)},
        {"satellite_prn",        prn},
        {"satellite_used",       used},
        {"satellite_elevation",  elev},
        {"satellite_azimuth",    azim},
        {"satellite_snr",        snr}
    }.dump();

    m_mavlinkDirect->send_message(msg);
}

// =========================================================================
// 光流/测距上行：DISTANCE_SENSOR(132) + OPTICAL_FLOW_RAD(106)
//   对标 PX4：测距走 DISTANCE_SENSOR，光流走 OPTICAL_FLOW_RAD。
//   MTF02 flow_vel 单位 cm/s@1m → 角速率 ω(rad/s)=flow_vel/100；
//   integrated_* = ω × integration_time(默认 20ms)。仅使能且 M33 推流时发送。
// =========================================================================
void AFC7SystemManager::PublishOptFlow() {
    if (!m_mavlinkDirect || !m_optFlowReport) {
        return;
    }

    TOptFlowData flow;
    if (!FetchOptFlowData(&flow)) {
        // 诊断：使能但 M33 未推流（M33 固件未刷 / MTF02 无有效帧），5s 一条防刷屏
        static uint64_t s_lastNoDataLogUs = 0;
        const uint64_t nowUs = GetMonotonicUs();
        if (nowUs - s_lastNoDataLogUs >= 5000000ULL) {
            s_lastNoDataLogUs = nowUs;
            fprintf(stderr, "[OPTFLOW] enabled but FetchOptFlowData=false (M33 未推流?)\n");
        }
        return;
    }

    constexpr double kIntegrationTimeUs = 20000.0;   // 20ms（可按 MTF02 实际帧率调）

    // --- DISTANCE_SENSOR (msg 132)：ToF 测距 ---
    {
        mavsdk::MavlinkDirectServer::MavlinkMessage msg;
        msg.message_name        = "DISTANCE_SENSOR";
        msg.system_id           = 43;
        msg.component_id        = 1;
        msg.target_system_id    = 0;
        msg.target_component_id = 0;
        msg.fields_json = nlohmann::json{
            {"time_boot_ms",    static_cast<uint32_t>(GetMonotonicUs() / 1000ULL)},
            {"min_distance",    static_cast<uint16_t>(1)},      // 10mm → 1cm
            {"max_distance",    static_cast<uint16_t>(400)},    // 典型 ToF 上限 4m
            {"current_distance", static_cast<uint16_t>(flow.u32DistanceMm / 10U)},  // mm → cm
            {"type",            static_cast<uint8_t>(1)},       // MAV_DISTANCE_SENSOR_LASER
            {"id",              static_cast<uint8_t>(0)},
            {"orientation",     static_cast<uint8_t>(25)},      // ROTATION_PITCH_270 = 朝下
            {"covariance",      static_cast<uint8_t>(255)},     // UINT8_MAX = 未知
            {"horizontal_fov",  0.0f},
            {"vertical_fov",    0.0f},
            {"quaternion",      nlohmann::json::array({0.0f, 0.0f, 0.0f, 0.0f})},
            {"signal_quality",  static_cast<uint8_t>(0)}
        }.dump();
        m_mavlinkDirect->send_message(msg);
    }

    // --- OPTICAL_FLOW_RAD (msg 106)：光流 ---
    {
        const double integX = static_cast<double>(flow.i16FlowVelX) * kIntegrationTimeUs / 1e8;
        const double integY = static_cast<double>(flow.i16FlowVelY) * kIntegrationTimeUs / 1e8;

        mavsdk::MavlinkDirectServer::MavlinkMessage msg;
        msg.message_name        = "OPTICAL_FLOW_RAD";
        msg.system_id           = 43;
        msg.component_id        = 1;
        msg.target_system_id    = 0;
        msg.target_component_id = 0;
        msg.fields_json = nlohmann::json{
            {"time_usec",               GetMonotonicUs()},
            {"integration_time_us",     static_cast<uint32_t>(kIntegrationTimeUs)},
            {"integrated_x",            static_cast<float>(integX)},
            {"integrated_y",            static_cast<float>(integY)},
            {"integrated_xgyro",        0.0f},
            {"integrated_ygyro",        0.0f},
            {"integrated_zgyro",        0.0f},
            {"time_delta_distance_us",  static_cast<uint32_t>(0)},
            {"distance",                static_cast<float>(flow.u32DistanceMm / 1000.0)},  // mm → m
            {"temperature",             static_cast<int16_t>(0)},
            {"sensor_id",               static_cast<uint8_t>(0)},
            {"quality",                 static_cast<uint8_t>(flow.u8FlowQuality)}
        }.dump();
        m_mavlinkDirect->send_message(msg);
    }
}

// =========================================================================
// 阶段 1.5：QGC 开机检查消除 (版本伪装 / 标定拦截 / 任务空列表)
// =========================================================================

void AFC7SystemManager::InitMavlinkInterception() {
    if (!m_mavlinkDirect) {
        return;
    }

    // 拦截 COMMAND_LONG / COMMAND_INT
    m_cmdLongHandle = m_mavlinkDirect->subscribe_message(
        "COMMAND_LONG", [this](const mavsdk::MavlinkDirectServer::MavlinkMessage& msg) {
            OnCommandLong(msg);
        });
    m_cmdIntHandle = m_mavlinkDirect->subscribe_message(
        "COMMAND_INT", [this](const mavsdk::MavlinkDirectServer::MavlinkMessage& msg) {
            OnCommandLong(msg);
        });
}

void AFC7SystemManager::OnCommandLong(const mavsdk::MavlinkDirectServer::MavlinkMessage& msg) {
    // 无异常解析 (MAVSDK 以 -fno-exceptions 编译，防御性禁止抛异常)
    auto j = nlohmann::json::parse(msg.fields_json, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
        return;
    }

    uint16_t command = 0;
    if (j.contains("command")) {
        const auto& v = j["command"];
        if (v.is_number_unsigned()) {
            command = static_cast<uint16_t>(v.get<uint64_t>());
        } else if (v.is_number_integer()) {
            command = static_cast<uint16_t>(v.get<int64_t>());
        }
    }

    const uint8_t originSys  = static_cast<uint8_t>(msg.system_id);
    const uint8_t originComp = static_cast<uint8_t>(msg.component_id);

    // 【排故日志】打印每条下行命令的完整 JSON，定位 QGC 各标定到底发了什么命令/参数。
    //   部署后观察 A35 终端输出：点一次标定按钮，看对应的 [A35 CMD] 行。
    fprintf(stderr, "[A35 CMD] cmd=%u sys=%u comp=%u json=%s\n",
            command, originSys, originComp, msg.fields_json.c_str());

    if (command == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES) {
        // QGC 请求版本 → 伪装为 PX4 Pro 1.14.4，消除「固件版本过低 / 版本不可知」弹窗
      //  SendAutopilotVersion();
        SendCommandAck(command, originSys, originComp);

    } else if (command == MAV_CMD_REQUEST_MESSAGE) {
        // QGC 经 MAV_CMD_REQUEST_MESSAGE(512) 一次性请求指定消息；param1 == 148 (AUTOPILOT_VERSION) 时回发版本
        float reqMsgId = 0.0f;
        if (j.contains("param1") && j["param1"].is_number()) {
            reqMsgId = j["param1"].get<float>();
        }
        if (reqMsgId >= 147.5f && reqMsgId < 148.5f) {   // == MAVLINK_MSG_ID_AUTOPILOT_VERSION (148)
        //    SendAutopilotVersion();
            m_versionReplyPending.store(true, std::memory_order_relaxed);
            SendCommandAck(command, originSys, originComp);
        }

    } else if (command == MAV_CMD_PREFLIGHT_CALIBRATION) {
        // QGC 标定指令 → 立即 ACK，并按 param1/2/4/5/7 决定处理哪种标定流程
        SendCommandAck(command, originSys, originComp);

        float param1 = 0.0f;
        float param2 = 0.0f;
        float param3 = 0.0f;
        float param4 = 0.0f;
        float param5 = 0.0f;
        float param6 = 0.0f;
        float param7 = 0.0f;
        if (j.contains("param1") && j["param1"].is_number()) {
            param1 = j["param1"].get<float>();
        }
        if (j.contains("param2") && j["param2"].is_number()) {
            param2 = j["param2"].get<float>();
        }
        if (j.contains("param3") && j["param3"].is_number()) {
            param3 = j["param3"].get<float>();
        }
        if (j.contains("param4") && j["param4"].is_number()) {
            param4 = j["param4"].get<float>();
        }
        if (j.contains("param5") && j["param5"].is_number()) {
            param5 = j["param5"].get<float>();
        }
        if (j.contains("param6") && j["param6"].is_number()) {
            param6 = j["param6"].get<float>();
        }
        if (j.contains("param7") && j["param7"].is_number()) {
            param7 = j["param7"].get<float>();
        }

        const bool anyCalibParam = ((param1 != 0.0f) || (param2 != 0.0f) ||
                                    (param3 != 0.0f) || (param4 != 0.0f) ||
                                    (param5 != 0.0f) || (param6 != 0.0f));

        // QGC stopCalibration() 发全 0。A35 的校准状态机在本地，不需要 M33 命令。
        if (!anyCalibParam && (param7 == 0.0f)) {
            RequestSensorCalibrationCancel();
        }
        if (param1 > 0.5f && param1 < 1.5f) {   // param1 == 1 → 陀螺仪标定
            RequestSensorCalibration(1U);
        }
        if (param2 > 0.5f && param2 < 1.5f) {   // param2 == 1 → 磁罗盘标定
            RequestSensorCalibration(3U);
        }
        // param4 == 1 → RC 遥控器标定 (Radio calibration)：QGC 标校页自行读 RC_CHANNELS 采集
        //   min/trim/max 并写 RCn_MIN/TRIM/MAX/REV/DZ 参数；A35 只需 ACK，不参与换算、也不触发其它标定。
        if (param5 > 0.5f && param5 < 1.5f) {   // param5 == 1 → 加速度计标定
            RequestSensorCalibration(2U);
        } else if (param5 > 1.5f && param5 < 2.5f) {   // param5 == 2 → 板级水平标定
            StartLevelCalSequence();
        }
        // param7：ESC 标定只在"没有其它传感器的标定参数"时处理，避免传感器命令的 param7=0 被误判为 ESC stop。
        if (!anyCalibParam) {
            if (param7 > 0.5f) {
                SendEscCalib(2000);
                fprintf(stderr, "[A35] ESC CALIB start (all -> 2000us)\n");
            } else if (j.contains("param7") && param7 >= 0.0f && param7 < 0.5f) {
                SendEscCalib(1000);
                fprintf(stderr, "[A35] ESC CALIB stop (all -> 1000us)\n");
            }
        }

    } else if (command == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN) {
        // QGC 修改 SENS_BOARD_ROT (Sensor Orientation) 后请求重启以生效。A35 侧方向参数
        //   已实时同步 SHM 分区1 (M33 循环读取)，无需真正重启本进程；回 ACK 避免 QGC 报
        //   「保存失败/启动失败」，并再刷一次 SHM 确保 M33 读到最新方向。
        SendCommandAck(command, originSys, originComp);
        SyncSysParamsToShm();

    } else if (command == MAV_CMD_DO_MOTOR_TEST) {
        // 电机测试 (QGC Vehicle Setup → Motors)：param1=电机序号(1-based)、param2=油门类型
        //   (0=百分比/1=PWM)、param3=油门值、param4=超时(s)、param5=电机总数(测试全部)。
        SendCommandAck(command, originSys, originComp);

        float p1 = 0.0f, p2 = 0.0f, p3 = 0.0f, p4 = 0.0f, p5 = 0.0f;
        if (j.contains("param1") && j["param1"].is_number()) p1 = j["param1"].get<float>();
        if (j.contains("param2") && j["param2"].is_number()) p2 = j["param2"].get<float>();
        if (j.contains("param3") && j["param3"].is_number()) p3 = j["param3"].get<float>();
        if (j.contains("param4") && j["param4"].is_number()) p4 = j["param4"].get<float>();
        if (j.contains("param5") && j["param5"].is_number()) p5 = j["param5"].get<float>();

        // 电机掩码：param5>0 → 测试全部(bit0..N-1)；param1>0 → 单电机(1-based→bit)；缺省四旋翼 4 电机
        uint32_t mask;
        if (p5 > 0.5f) {
            uint32_t cnt = (uint32_t)p5;
            if (cnt > 16U) cnt = 16U;
            mask = (cnt >= 32U) ? 0xFFFFFFFFu : ((1u << cnt) - 1u);
        } else if (p1 > 0.5f) {
            uint32_t motor = (uint32_t)p1;   // PX4 1-based
            mask = (motor >= 1U && motor <= 16U) ? (1u << (motor - 1U)) : 0x0Fu;
        } else {
            mask = 0x0Fu;   // 缺省四旋翼 4 电机
        }

        // 油门 → permil(0~1000)：p2<0.5 百分比，否则 PWM us(1000~2000)
        float val = (p2 < 0.5f) ? (p3 / 100.0f) : ((p3 - 1000.0f) / 1000.0f);
        if (val < 0.0f) val = 0.0f;
        if (val > 1.0f) val = 1.0f;
        uint16_t permil    = (uint16_t)(val * 1000.0f + 0.5f);
        uint16_t timeoutMs = (uint16_t)(p4 * 1000.0f);   // s → ms

        SendMotorTest(mask, permil, timeoutMs);
        fprintf(stderr, "[A35] MOTOR_TEST mask=0x%X permil=%u timeoutMs=%u\n", mask, permil, timeoutMs);

    } else if (command == MAV_CMD_DO_START_MAG_CAL) {
        // 罗盘校准启动 → ACK + A35 本地运行真实 Compass 校准（QGC Daily 实际也走 param2=1）
        SendCommandAck(command, originSys, originComp);
        RequestSensorCalibration(3U);

    } else if (command == MAV_CMD_DO_ACCEPT_MAG_CAL) {
        // 校准结果由 A35 直接生成并保存；仅 ACK（同事方案：进度走 STATUSTEXT）。
        SendCommandAck(command, originSys, originComp);

    } else if (command == MAV_CMD_DO_CANCEL_MAG_CAL) {
        SendCommandAck(command, originSys, originComp);
        RequestSensorCalibrationCancel();
    }
}

void AFC7SystemManager::SendCommandAck(uint32_t command, uint8_t targetSys, uint8_t targetComp) {
    if (!m_mavlinkDirect) {
        return;
    }

    mavsdk::MavlinkDirectServer::MavlinkMessage ack;
    ack.message_name        = "COMMAND_ACK";
    ack.target_system_id    = targetSys;    // 由直通服务器映射为 COMMAND_ACK.target_system
    ack.target_component_id = targetComp;   // 同上 → target_component
    ack.system_id    = 43;
    ack.component_id = 1;

    ack.fields_json = nlohmann::json{
        {"command",       static_cast<uint16_t>(command)},
        {"result",        static_cast<int>(MAV_RESULT_ACCEPTED)},
        {"progress",      255},   // 255 = 完成
        {"result_param2", 0}
    }.dump();

    m_mavlinkDirect->send_message(ack);
}

void AFC7SystemManager::SendAutopilotVersion() {
    if (!m_mavlinkDirect) return;
    mavsdk::MavlinkDirectServer::MavlinkMessage ver;
    ver.message_name        = "AUTOPILOT_VERSION";
    ver.system_id           = 43;   // ✅ 新增：与 cfg.set_system_id(43) 一致
    ver.component_id        = 1;    // ✅ 新增：MAV_COMP_ID_AUTOPILOT1
    ver.target_system_id    = 0;
    ver.target_component_id = 0;
    ver.fields_json = nlohmann::json{
        {"capabilities",          static_cast<uint64_t>(32767)},   // 修复 4：全能力位 (0x7FFF)
        {"flight_sw_version",     kFwVersion},   // 0x010E04FF = 1.14.4 official
        {"middleware_sw_version", static_cast<uint32_t>(0)},
        {"os_sw_version",         static_cast<uint32_t>(0)},
        {"board_version",         static_cast<uint32_t>(0)},
        {"vendor_id",             static_cast<uint16_t>(kAfcVendorId)},
        {"product_id",            static_cast<uint16_t>(AFC7_PRODUCT_ID)}
    }.dump();
    m_mavlinkDirect->send_message(ver);
}

void AFC7SystemManager::SendSysStatus() {
    if (!m_mavlinkDirect) return;

    // SYS_STATUS (msg 1)：三个健康标志位由 M33 上行 u32SensorPresentMask 真实驱动
    //   （bit=1 该传感器在线且自检通过），替换早期固定伪装 0x27；传感器具体故障原因
    //   由分区13 全局故障队列经 STATUSTEXT 上报（见 DrainGlobalFaultQueue）。
    TM33StatusStru m33{};
    const bool hasM33 = FetchM33Status(&m33);
    const uint32_t present = hasM33 ? m33.u32SensorPresentMask : 0U;
    const uint32_t enabled = hasM33 ? m33.u32SensorEnabledMask : 0U;
    /* health = 初始化成功(enabled) 且 无后续故障(~fault) */
    const uint32_t health  = hasM33 ? (m33.u32SensorEnabledMask & ~m33.u32SensorFaultMask) : 0U;

    mavsdk::MavlinkDirectServer::MavlinkMessage msg;
    msg.message_name        = "SYS_STATUS";
    msg.system_id           = 43;   // 与 cfg.set_system_id(43) 一致
    msg.component_id        = 1;    // MAV_COMP_ID_AUTOPILOT1
    msg.target_system_id    = 0;
    msg.target_component_id = 0;
    msg.fields_json = nlohmann::json{
        {"onboard_control_sensors_present", present},
        {"onboard_control_sensors_enabled", enabled},
        {"onboard_control_sensors_health",  health},
        {"load",                0},
        {"voltage_battery",     hasM33 ? m33.fBattVoltageV : 0.0f},
        {"current_battery",    -1},
        {"battery_remaining",  -1},
        {"drop_rate_comm",      0},
        {"errors_comm",         0},
        {"errors_count1",       0},
        {"errors_count2",       0},
        {"errors_count3",       0},
        {"errors_count4",       0}
    }.dump();
    m_mavlinkDirect->send_message(msg);
}

// =========================================================================
// 阶段四：水平校准 (板级水平，PREFLIGHT_CALIBRATION param5=2)
// =========================================================================
void AFC7SystemManager::StartLevelCalSequence() {
    if (m_telemetry) {
        mavsdk::TelemetryServer::StatusText start;
        start.type = mavsdk::TelemetryServer::StatusTextType::Info;
        start.text = "[cal] calibration started: 2 level";
        m_telemetry->publish_status_text(start);
    }
    fprintf(stderr, "[A35 CAL] level started\n");
    m_levelCalDoneAtUs.store(GetMonotonicUs() + kLevelCalDurationUs, std::memory_order_relaxed);
    m_levelCalRunning.store(true, std::memory_order_relaxed);
}

void AFC7SystemManager::ServiceLevelCal() {
    if (!m_levelCalRunning.load(std::memory_order_relaxed)) {
        return;
    }
    if (GetMonotonicUs() >= m_levelCalDoneAtUs.load(std::memory_order_relaxed)) {
        if (m_telemetry) {
            mavsdk::TelemetryServer::StatusText done;
            done.type = mavsdk::TelemetryServer::StatusTextType::Info;
            done.text = "[cal] calibration done: 2 level";
            m_telemetry->publish_status_text(done);
        }
        fprintf(stderr, "[A35 CAL] level done\n");
        m_levelCalRunning.store(false, std::memory_order_relaxed);
    }
}

// =========================================================================
// 上行：动作指令 (QGC → M33)
// =========================================================================

void AFC7SystemManager::OnArmDisarm(mavsdk::ActionServer::Result result,
                                    mavsdk::ActionServer::ArmDisarm armDisarm) {
    fprintf(stderr, "[ARM] OnArmDisarm result=%d arm=%d force=%d\n",
            static_cast<int>(result),
            static_cast<int>(armDisarm.arm),
            static_cast<int>(armDisarm.force));
    if (result != mavsdk::ActionServer::Result::Success) {
        fprintf(stderr, "[ARM] 丢弃：result=%d != Success（QGC ARM 被 ActionServer 拒绝）\n",
                static_cast<int>(result));
        // [ERROR ANCHOR]: QGC Arm/Disarm 动作回调失败。断点观察：result != Success
        //   (mavsdk::ActionServer::Result)，本次动作被丢弃、不下发 SHM。
        return;
    }

    const bool isArm = armDisarm.arm;
    // [DEBUG ANCHOR]: 收到 QGC Arm/Disarm 动作。断点观察：armDisarm.arm 决定 isArm；
    //   随后构造 TNavControlCmdStru 写入分区5。

    // QGC 解锁/上锁 → 显式构造导航控制指令 → SHM 分区 5 (navCmdPart.navCmd)
    if (!m_shmReady.load() || !g_pShmBase) {
        // [ERROR ANCHOR]: SHM 不可用，ARM/DISARM 指令丢弃。断点观察：m_shmReady==false
        //   或 g_pShmBase==nullptr。
        return;
    }

    const uint64_t nowUs = GetMonotonicUs();

    TNavControlCmdStru cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.u64TimeSampleUs = nowUs;                                      // 广义时标
    cmd.u8FlyCtrlMode   = AFC7_FLYMODE_NONE;                          // 只发解锁/上锁，不覆盖 RC 开关（NONE=不覆盖）
    cmd.u8ArmCmd        = isArm ? AFC7_ARMCMD_ARM : AFC7_ARMCMD_DISARM;
    cmd.u32CmdSeq       = m_actionSeq.fetch_add(1, std::memory_order_relaxed) + 1;

    // 载荷首地址 = navCmd (帧头紧邻其前 16 字节)，经 SHMWriteData 落盘 Device Memory
    volatile void* pPayload = (volatile void*)&g_pShmBase->navCmdPart.navCmd;
    SHMWriteData(pPayload, &cmd, sizeof(cmd), nowUs);

    // [DEBUG ANCHOR]: ARM/DISARM 指令已经 SHMWriteData 写入分区5 (navCmdPart.navCmd)。
    //   断点观察：cmd.u8ArmCmd / cmd.u32CmdSeq (m_actionSeq 自增) / g_pShmBase->navCmdPart.header.FrameSeq。
}

// QGC 飞行模式 (ActionServer::FlightMode, 对齐 PX4 MAVLink 模式) → M33 u8FlyCtrlMode (EAfc7FlyMode)。
//   未识别/不支持的模式返回 AFC7_FLYMODE_NONE（M33 见此值退回 RC 开关分派，安全默认自稳）。
static uint8_t MapQgcFlightMode(mavsdk::ActionServer::FlightMode fm)
{
    switch (fm) {
        case mavsdk::ActionServer::FlightMode::Acro:            return AFC7_FLYMODE_ACRO;
        case mavsdk::ActionServer::FlightMode::Manual:          return AFC7_FLYMODE_STABILIZE;  /* 手动=姿态自稳安全默认 */
        case mavsdk::ActionServer::FlightMode::Stabilized:      return AFC7_FLYMODE_STABILIZE;
        case mavsdk::ActionServer::FlightMode::Altctl:          return AFC7_FLYMODE_ALT_HOLD;
        case mavsdk::ActionServer::FlightMode::Posctl:          return AFC7_FLYMODE_POS_HOLD;
        case mavsdk::ActionServer::FlightMode::Hold:            return AFC7_FLYMODE_HOLD;
        case mavsdk::ActionServer::FlightMode::Ready:           return AFC7_FLYMODE_HOLD;       /* 已解锁待命=待命/悬停 */
        case mavsdk::ActionServer::FlightMode::Takeoff:         return AFC7_FLYMODE_TAKEOFF;
        case mavsdk::ActionServer::FlightMode::Mission:         return AFC7_FLYMODE_POS_HOLD;   /* 航点=定点/航点悬停 */
        case mavsdk::ActionServer::FlightMode::ReturnToLaunch:  return AFC7_FLYMODE_RTL;
        case mavsdk::ActionServer::FlightMode::Land:            return AFC7_FLYMODE_RTL;        /* 降落并入返航/降落 */
        case mavsdk::ActionServer::FlightMode::Offboard:        return AFC7_FLYMODE_OFFBOARD;
        case mavsdk::ActionServer::FlightMode::FollowMe:        return AFC7_FLYMODE_FOLLOW;     /* 预留：首飞不实现 */
        default:                                                return AFC7_FLYMODE_NONE;       /* Unknown 等：不覆盖 */
    }
}

// M33 仲裁后的当前飞行模式 (EAfc7FlyMode) → PX4 HEARTBEAT custom_mode（main_mode<<16 | sub_mode）。
// QGC 据 custom_mode 显示当前模式名；此为「回显」方向（M33 → QGC），与 MapQgcFlightMode（QGC → M33）互补。
static uint32_t MapFlyModeToPx4CustomMode(uint8_t flyMode)
{
    switch (flyMode) {
        case AFC7_FLYMODE_ACRO:      return (5U << 16);              /* PX4 ACRO */
        case AFC7_FLYMODE_STABILIZE: return (7U << 16);              /* PX4 STABILIZED */
        case AFC7_FLYMODE_ALT_HOLD:  return (2U << 16);              /* PX4 ALTCTL */
        case AFC7_FLYMODE_POS_HOLD:  return (3U << 16);              /* PX4 POSCTL */
        case AFC7_FLYMODE_OFFBOARD:  return (6U << 16);              /* PX4 OFFBOARD */
        case AFC7_FLYMODE_RTL:       return (4U << 16) | (5U << 24);         /* PX4 AUTO/RTL */
        case AFC7_FLYMODE_TAKEOFF:   return (4U << 16) | (2U << 24);         /* PX4 AUTO/TAKEOFF */
        case AFC7_FLYMODE_HOLD:      return (4U << 16) | (3U << 24);         /* PX4 AUTO/LOITER（待命/悬停） */
        case AFC7_FLYMODE_FOLLOW:    return (4U << 16) | (8U << 24);         /* PX4 AUTO/FOLLOW_TARGET（预留） */
        default:                     return (7U << 16);              /* 兜底 STABILIZED */
    }
}

void AFC7SystemManager::OnFlightModeChange(mavsdk::ActionServer::Result result,
                                           mavsdk::ActionServer::FlightMode flightMode) {
    if (result != mavsdk::ActionServer::Result::Success) {
        // [ERROR ANCHOR]: QGC 飞行模式切换回调失败。断点观察：result != Success，本次切换丢弃。
        return;
    }

    const uint8_t mode = MapQgcFlightMode(flightMode);
    if (mode == AFC7_FLYMODE_NONE) {
        // [DEBUG ANCHOR]: 收到未识别/不支持的飞行模式，不覆盖 RC 开关（退回自稳）。断点观察 flightMode。
        return;
    }

    if (!m_shmReady.load() || !g_pShmBase) {
        // [ERROR ANCHOR]: SHM 不可用，飞行模式指令丢弃。断点观察：m_shmReady==false / g_pShmBase==nullptr。
        return;
    }

    const uint64_t nowUs = GetMonotonicUs();

    TNavControlCmdStru cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.u64TimeSampleUs = nowUs;                          // 广义时标
    cmd.u8FlyCtrlMode   = mode;                           // 只切飞行模式（覆盖 RC 开关，权威态）
    cmd.u8ArmCmd        = AFC7_ARMCMD_NONE;               // 不触发解锁/上锁（与 OnArmDisarm 互不干扰）
    cmd.u32CmdSeq       = m_actionSeq.fetch_add(1, std::memory_order_relaxed) + 1;

    volatile void* pPayload = (volatile void*)&g_pShmBase->navCmdPart.navCmd;
    SHMWriteData(pPayload, &cmd, sizeof(cmd), nowUs);

    // [DEBUG ANCHOR]: 飞行模式指令已经 SHMWriteData 写入分区5。断点观察：cmd.u8FlyCtrlMode (映射后
    //   的 EAfc7FlyMode) / cmd.u32CmdSeq / g_pShmBase->navCmdPart.header.FrameSeq。
}

bool AFC7SystemManager::SendLedTest(bool enable) {
    TIpcActionReq req;
    memset(&req, 0, sizeof(req));
    req.u16CmdCode = enable ? A35IpcAction::LED_ON : A35IpcAction::LED_OFF;
    return DispatchAction(req);
}

// 卫星星空图上报使能：经分区9 IPC 指令下发 M33 (地面测试按需，飞行默认关)
bool AFC7SystemManager::SendGpsSatReport(bool enable) {
    TIpcActionReq req;
    memset(&req, 0, sizeof(req));
    req.u16CmdCode = enable ? A35IpcAction::GPS_SAT_REPORT_ON : A35IpcAction::GPS_SAT_REPORT_OFF;
    return DispatchAction(req);
}

// 光流/测距上报使能：经分区9 IPC 指令下发 M33 (地面测试/标定按需，飞行默认关)
bool AFC7SystemManager::SendOptFlowReport(bool enable) {
    TIpcActionReq req;
    memset(&req, 0, sizeof(req));
    req.u16CmdCode = enable ? A35IpcAction::OPTFLOW_REPORT_ON : A35IpcAction::OPTFLOW_REPORT_OFF;
    return DispatchAction(req);
}

// 电机/舵机测试：经分区9 IPC 下发 M33 (掩码逐通道 setMotorVal，有符号 permil：电机[0,1000]/舵机[-1000,+1000])
bool AFC7SystemManager::SendMotorTest(uint32_t motorMask, int16_t valPermil, uint16_t timeoutMs) {
    TIpcActionReq req;
    memset(&req, 0, sizeof(req));
    req.u16CmdCode                 = A35IpcAction::MOTOR_TEST;
    req.args.motorTest.u32MotorMask = motorMask;
    req.args.motorTest.u16PwmUs     = static_cast<uint16_t>(valPermil);   /* 有符号 permil，负值按补码存，M33 侧 reinterpret */
    req.args.motorTest.u16TimeoutMs = timeoutMs;
    return DispatchAction(req);
}

/* 按当前 AFC_TEST_CH/VAL/EN 状态下发一次测试：EN=0 → 下发 0（停止/回中）；EN=1 → 下发 VAL。
 * CH/VAL/EN 任一参数变化都调用，保证「先 EN=1 允许，再扫 VAL」也能实时跟随（对齐用户直觉）。 */
void AFC7SystemManager::SendMotorTestCurrent() {
    const uint32_t mask = (1UL << (m_motorTestCh - 1));
    const int16_t  valPermil = m_motorTestEn ? static_cast<int16_t>(m_motorTestVal * 1000.0f) : 0;
    SendMotorTest(mask, valPermil, 0);   /* timeout=0：靠下一条指令停 */
}

// 电调 PWM 标定：经分区9 IPC 下发 M33 (全通道强制 1000/2000us，仅 PWM 通道有效)
bool AFC7SystemManager::SendEscCalib(uint16_t pwmUs) {
    TIpcActionReq req;
    memset(&req, 0, sizeof(req));
    req.u16CmdCode            = A35IpcAction::ESC_CALIB;
    req.args.escCalib.u16PwmUs = pwmUs;
    return DispatchAction(req);
}

bool AFC7SystemManager::DispatchAction(const TIpcActionReq& req) {
    if (!m_shmReady.load() || !g_pShmBase) {
        // [ERROR ANCHOR]: SHM 不可用，动作指令丢弃。断点观察：m_shmReady==false 或
        //   g_pShmBase==nullptr；req.u16CmdCode 为被丢弃动作码。
        return false;
    }

    // 应用层序列号自增 (与 SHM FrameSeq 双保险，供 M33 判别新指令)
    TIpcActionReq local = req;
    local.u16CmdSeq = m_actionSeq.fetch_add(1, std::memory_order_relaxed) + 1;

    {
        std::lock_guard<std::mutex> lock(m_ipcMutex);

        // 仅更新镜像中的动作字段，标定参数保持上次内容不被破坏
        s_ipcPayloadMirror.actionReq = local;

        // 载荷基址 = calibParams 首地址 (帧头紧邻其前 16 字节)
        volatile void* pPayload = (volatile void*)&g_pShmBase->ipcReqPart.calibParams;
        SHMWriteData(pPayload, &s_ipcPayloadMirror, sizeof(s_ipcPayloadMirror),
                     GetMonotonicUs());
    }

    // [DEBUG ANCHOR]: 动作已下发分区9 (ipcReqPart)。断点观察：local.u16CmdCode / local.u16CmdSeq
    //   (m_actionSeq 自增) / s_ipcPayloadMirror.actionReq / g_pShmBase->ipcReqPart.header.FrameSeq。
    return true;
}

// =========================================================================
// 标定参数写 SHM 分区9 (A35 → M33)
//   calibParams 与 actionReq 共享同一 TEnvelopeHeader（分区9 单帧镜像），
//   故必须像 DispatchAction 一样整帧写入；此处把 actionReq 置 0，避免误触动作。
//   M33 侧 ReloadAccelCalibFromShm 按 u32CalibVersion 变化原子载入。
// =========================================================================
void AFC7SystemManager::WriteSensorCalibrationToShm() {
    if (!m_shmReady.load() || !g_pShmBase) {
        return;
    }
    std::lock_guard<std::mutex> lock(m_ipcMutex);
    s_ipcPayloadMirror.calibParams = m_sensorCalib;
    s_ipcPayloadMirror.actionReq.u16CmdCode = 0U;
    s_ipcPayloadMirror.actionReq.u16CmdSeq = 0U;
    SHMWriteData((volatile void*)&g_pShmBase->ipcReqPart.calibParams,
                 &s_ipcPayloadMirror, sizeof(s_ipcPayloadMirror),
                 GetMonotonicUs());
}

// =========================================================================
// 健康状态上报：全局故障队列（分区13）消费者 + 故障码映射表（A35 统一查表）
// =========================================================================
namespace {

struct FaultTextEntry {
    uint8_t  seg;    /* AFC_FAULT_SEG_* */
    uint16_t type;   /* AFC_FAULT_TYPE_* */
    const char* text;
};

// 故障码 → 中文文案映射表（段+类型匹配；通道号 [23:16] 单独拼接）。逐条线性查找。
const FaultTextEntry kFaultTextMap[] = {
    // 主/备惯导
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_SELFTEST_FAIL,   "主惯导 ICM42688 自检失败" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_COMM_TIMEOUT,    "主惯导 ICM42688 通信超时" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_DATA_STALL,      "主惯导 ICM42688 数据停滞" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_FILTER_NAN,      "主惯导 ICM42688 滤波发散" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_BIAS_NO_CONV,    "主惯导陀螺零偏过大/不收敛" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_CH_OVERRANGE,    "主惯导加计单通道越界" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_NORM_OVERRANGE,  "主惯导加计合成值偏离重力" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_ARB_DIVERGE,     "主惯导双路仲裁分歧" },
    { AFC_FAULT_SEG_IMU1, AFC_FAULT_TYPE_NO_DATA,         "主惯导 ICM42688 无数据/停滞" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_SELFTEST_FAIL,   "备惯导 ICM20602 自检失败" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_COMM_TIMEOUT,    "备惯导 ICM20602 通信超时" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_DATA_STALL,      "备惯导 ICM20602 数据停滞" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_FILTER_NAN,      "备惯导 ICM20602 滤波发散" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_BIAS_NO_CONV,    "备惯导陀螺零偏过大/不收敛" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_CH_OVERRANGE,    "备惯导加计单通道越界" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_NORM_OVERRANGE,  "备惯导加计合成值偏离重力" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_ARB_DIVERGE,     "备惯导双路仲裁分歧" },
    { AFC_FAULT_SEG_IMU2, AFC_FAULT_TYPE_NO_DATA,         "备惯导 ICM20602 无数据/停滞" },
    // 磁力计 / 气压计
    { AFC_FAULT_SEG_MAG,  AFC_FAULT_TYPE_SELFTEST_FAIL,   "磁力计 IST8310 自检失败" },
    { AFC_FAULT_SEG_MAG,  AFC_FAULT_TYPE_COMM_TIMEOUT,    "磁力计 IST8310 读失败" },
    { AFC_FAULT_SEG_MAG,  AFC_FAULT_TYPE_NORM_OVERRANGE,  "磁力计总场/水平分量越界（未标定或硬磁干扰）" },
    { AFC_FAULT_SEG_MAG,  AFC_FAULT_TYPE_NO_DATA,         "磁力计 IST8310 无数据" },
    { AFC_FAULT_SEG_BARO, AFC_FAULT_TYPE_SELFTEST_FAIL,   "气压计 DPS310 自检失败" },
    { AFC_FAULT_SEG_BARO, AFC_FAULT_TYPE_COMM_TIMEOUT,    "气压计 DPS310 读失败" },
    { AFC_FAULT_SEG_BARO, AFC_FAULT_TYPE_CH_OVERRANGE,    "气压计压力/温度越界" },
    { AFC_FAULT_SEG_BARO, AFC_FAULT_TYPE_NO_DATA,         "气压计 DPS310 无数据" },
    // GPS / 遥控 / 光流
    { AFC_FAULT_SEG_GPS,  AFC_FAULT_TYPE_NO_DATA,         "GPS 无帧/未检测到模块" },
    { AFC_FAULT_SEG_GPS,  AFC_FAULT_TYPE_CH_OVERRANGE,    "GPS 无法定位/卫星数少/精度偏低" },
    { AFC_FAULT_SEG_RC,   AFC_FAULT_TYPE_NO_DATA,         "遥控接收机无帧/失联" },
    { AFC_FAULT_SEG_RC,   AFC_FAULT_TYPE_CH_OVERRANGE,    "遥控接收机通道越界" },
    { AFC_FAULT_SEG_OPTFLOW, AFC_FAULT_TYPE_NO_DATA,      "光流/测距 MTF02 无帧" },
    { AFC_FAULT_SEG_OPTFLOW, AFC_FAULT_TYPE_CFG_DATA_ERROR, "光流/测距 MTF02 校验错误" },
    // 电机/舵机（通道号在 [23:16]）
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_MOTOR_INIT_FAIL, "电机初始化失败" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_MOTOR_UNCALIB,   "电机未标校" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_MOTOR_LOST,      "电机通信失联" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_MOTOR_STALL,     "电机堵转" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_MOTOR_OVERTEMP,  "电机过温" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "电机参数非法" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_CFG_TIM_CONFLICT,  "电机定时器组冲突" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_CFG_NULL_HANDLE,   "电机硬件句柄为空" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_CFG_RATE_INVALID,  "电机频率/速率非法" },
    { AFC_FAULT_SEG_MOTOR, AFC_FAULT_TYPE_CFG_TIMEOUT,       "电机初始化超时" },
    { AFC_FAULT_SEG_SERVO, AFC_FAULT_TYPE_MOTOR_INIT_FAIL, "舵机初始化失败" },
    { AFC_FAULT_SEG_SERVO, AFC_FAULT_TYPE_CFG_PARAM_INVALID, "舵机参数非法" },
    // 系统/CPU
    { AFC_FAULT_SEG_CPU, AFC_FAULT_TYPE_ISR_WCET_HIGH,    "M33 中断 WCET 超预算" },
    { AFC_FAULT_SEG_CPU, AFC_FAULT_TYPE_CPU_OVERLOAD,     "M33 CPU 负载过高" },
    { AFC_FAULT_SEG_SYS, AFC_FAULT_TYPE_TASK_OVERTIME,    "M33 任务超时" },
    { AFC_FAULT_SEG_SYS, AFC_FAULT_TYPE_SD_WRITE_ERR,     "SD 卡写入错误" },
    { AFC_FAULT_SEG_SYS, AFC_FAULT_TYPE_HW_SPI_LOCK,      "SPI 锁死" },
    { AFC_FAULT_SEG_SYS, AFC_FAULT_TYPE_HW_DMA_OVERFLOW,  "DMA 溢出" },
    // A35 融合分析
    { AFC_FAULT_SEG_A35_CONSIST, AFC_FAULT_TYPE_A35_YAW_DRIFT,   "航向源漂移（磁 vs 陀螺）" },
    { AFC_FAULT_SEG_A35_CONSIST, AFC_FAULT_TYPE_A35_XYVEL_DIV,   "水平速度源不一致" },
    { AFC_FAULT_SEG_A35_CONSIST, AFC_FAULT_TYPE_A35_ALT_DIV,     "高度源不一致" },
    { AFC_FAULT_SEG_A35_RESID,   AFC_FAULT_TYPE_A35_INNOV_OVER,  "融合新息超限" },
    { AFC_FAULT_SEG_A35_DRIFT,   AFC_FAULT_TYPE_A35_MAG_DRIFT,   "磁偏置缓慢漂移" },
    { AFC_FAULT_SEG_A35_DRIFT,   AFC_FAULT_TYPE_A35_INTERMIT,    "间歇性接触不良" },
};

}  // namespace

void AFC7SystemManager::DrainGlobalFaultQueue() {
    if (!m_shmReady.load() || !g_pShmBase || !m_telemetry) {
        return;
    }

    volatile TSHMGlobalFaultPartition& part = g_pShmBase->globalFaultPart;
    uint8_t rd = part.u8FaultQueueRdIdx;
    const uint8_t wr = part.u8FaultQueueWrIdx;

    while (rd != wr) {
        AFCShmGlobalFaultReport_t rep;
        SharedMemCopy32(&rep,
                        (const volatile void*)&part.shmGlobalFaultQueue[rd],
                        sizeof(rep));

        // 查表映射：段+类型匹配，通道号 [23:16] 非 0 时拼接
        const uint8_t  seg  = AFC_FAULT_SEG(rep.u32FaultCode);
        const uint8_t  ch   = AFC_FAULT_CH(rep.u32FaultCode);
        const uint16_t type = AFC_FAULT_TYPE(rep.u32FaultCode);
        char text[96];
        bool found = false;
        for (const auto& e : kFaultTextMap) {
            if (e.seg == seg && e.type == type) {
                if (ch != 0U) {
                    snprintf(text, sizeof(text), "[F%u] 通道%u %s",
                             static_cast<unsigned>(seg), static_cast<unsigned>(ch), e.text);
                } else {
                    snprintf(text, sizeof(text), "[F%u] %s",
                             static_cast<unsigned>(seg), e.text);
                }
                found = true;
                break;
            }
        }
        if (!found) {
            snprintf(text, sizeof(text), "[F] 未知故障 0x%08X", rep.u32FaultCode);
        }

        mavsdk::TelemetryServer::StatusText st;
        st.type = mavsdk::TelemetryServer::StatusTextType::Error;
        st.text = text;
        m_telemetry->publish_status_text(st);
        fprintf(stderr, "[A35 FAULT] %s\n", text);

        rd = static_cast<uint8_t>((rd + 1U) % SHM_GLOBAL_FAULT_QUEUE_CNT);
    }

    if (rd != part.u8FaultQueueRdIdx) {
        part.u8FaultQueueRdIdx = rd;
    }
}

// =========================================================================
// 下行：遥测 (M33 → QGC)
// =========================================================================

void AFC7SystemManager::TelemetryLoop() {
    // [DEBUG ANCHOR]: TelemetryLoop 入口。断点观察：m_running==true；循环内每
    //   kTelemetryPeriodMs (1000ms) 调用一次 PublishTelemetryOnce()。

    while (m_running.load(std::memory_order_relaxed)) {
        PublishTelemetryOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(kTelemetryPeriodMs));
    }

    // [DEBUG ANCHOR]: 遥测线程退出。断点观察：m_running==false (Deinit 已置位)。
}

#ifdef AFC7_LINUX_APP_FUN_TEST
void AFC7SystemManager::TestInjectLoop() {
    // [DEBUG ANCHOR]: TestInjectLoop 入口。断点观察：m_testInjectRunning==true；循环内每
    //   kTestInjectPeriodMs (20ms) 注入一次 M33 状态/GPS 并模拟消费分区5指令。

    while (m_testInjectRunning.load(std::memory_order_relaxed)) {
        if (g_pShmBase) {
            InjectTestData2A35(g_pShmBase);   // 写端：周期注入 M33 状态 + GPS
            TestReadM33Command();              // 读端：模拟 M33 消费下行指令
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kTestInjectPeriodMs));
    }

    // [DEBUG ANCHOR]: 测试态注入线程退出。断点观察：m_testInjectRunning==false。
}

void AFC7SystemManager::TestReadM33Command() {
    if (!g_pShmBase) {
        return;
    }

    // 分区 5 (navCmdPart) 导航控制指令：与 OnArmDisarm 写端对齐，模拟 M33 消费指令
    TNavControlCmdStru cmdData;
    TEnvelopeHeader    cmdHeader;

    // 无锁读取：仅当 LatchFlag == LOCKED (有新指令) 时取到一致快照，否则返回 false
    if (!SHMReadData(&cmdHeader, &cmdData, &g_pShmBase->navCmdPart.navCmd,
                     sizeof(TNavControlCmdStru))) {
        return;
    }

    // [DEBUG ANCHOR]: 虚拟 M33 从 SHM 成功提取分区5 指令。断点观察：cmdData.u8ArmCmd
    //   (AFC7_ARMCMD_ARM/DISARM) 与 cmdHeader.FrameSeq，验证 QGC→A35→SHM 上行闭环。
}
#endif

void AFC7SystemManager::PublishTelemetryOnce() {
    if (!m_telemetry) return;

    const uint64_t nowUs = GetMonotonicUs();

    // 状态类 STATUSTEXT 周期重发标志（配置来源/RC-SE/RC未开机/未标校）：QGC 任意时刻连接都能看到
    const bool resendStatus = (nowUs >= m_nextStatusResendUs.load(std::memory_order_relaxed));
    if (resendStatus) {
        m_nextStatusResendUs.store(nowUs + kStatusResendPeriodUs, std::memory_order_relaxed);
    }

    // === 修复 3：停用内置 publish_sys_status 后，改由 MavlinkDirectServer 以 5Hz(200ms)
    //    手动广播 SYS_STATUS(msg 1)，精确伪装 onboard_control_sensors_* 三健康标志位 = 0x27(39)。
    if (nowUs >= m_nextSysStatusBroadcastUs.load(std::memory_order_relaxed)) {
        SendSysStatus();
        m_nextSysStatusBroadcastUs.store(nowUs + kSysStatusBroadcastPeriodUs, std::memory_order_relaxed);
    }

    // A35-only 传感器校准：读取 SHM 分区3/4，使用本地状态机，校准完成写分区9参数并保存 JSON。
    ServiceSensorCalibration();
    // 水平校准仍是原有模拟流程。
    ServiceLevelCal();
    // 健康状态上报：消费分区13 全局故障队列 → 查表映射 STATUSTEXT。
    DrainGlobalFaultQueue();

    // 阶段 1.5：版本伪装 —— 周期广播 AUTOPILOT_VERSION(1.14.4)，压倒内置应答器的 0.0.0，
    //   消除 QGC「固件版本过低 / 版本不可知」弹窗 (不依赖拦截时序，规避与内置应答的竞争)。
    // === 新增：消费延迟版本回复标志（确保后于 MAVSDK 内置 0.0.0 发出）===
    if (m_versionReplyPending.exchange(false, std::memory_order_relaxed)) {
        SendAutopilotVersion();   // 延迟约 20ms 后回复，覆盖内置 0.0.0
    }

    if (nowUs >= m_nextVersionBroadcastUs.load(std::memory_order_relaxed)) {
        SendAutopilotVersion();
        m_nextVersionBroadcastUs.store(nowUs + kVersionBroadcastPeriodUs, std::memory_order_relaxed);
    }

    mavsdk::TelemetryServer::Battery battery{};
    battery.voltage_v         = 0.0f;
    battery.remaining_percent = 0.0f;

    bool hasValidM33 = false;
    bool hasValidGps = false;
    bool publishPos  = false;
    bool publishAtt  = false;

    mavsdk::TelemetryServer::Position    currentPos{};
    mavsdk::TelemetryServer::EulerAngle  euler{};
    mavsdk::TelemetryServer::AngularVelocityBody angular_velocity{};
    // MAVSDK 结构体字段默认 NAN (表示「未设置」)，分区4 无数据时不显式置 0 会把 nan
    // 发到 QGC；故声明后立即清 0，保证无数据时 Attitude.rollspeed 等显示 0 而非 nan。
    angular_velocity.roll_rad_s  = 0.0f;
    angular_velocity.pitch_rad_s = 0.0f;
    angular_velocity.yaw_rad_s   = 0.0f;
    mavsdk::TelemetryServer::RawGps      rawGps{};
    mavsdk::TelemetryServer::GpsInfo     gpsInfo{};
    mavsdk::TelemetryServer::VelocityNed velocity{};
    mavsdk::TelemetryServer::Heading     heading{};

    static mavsdk::TelemetryServer::Position s_homePosition{};
    static bool s_homeLocked = false;

    TGpsData       gps{};
    TM33StatusStru m33{};
    TMagData       mag{};
    TBaroData      baro{};
    TRcData        rc{};
    bool           haveRc    = false;
    bool           rcPowered = false;   // RC 发射机实际在线（以 SBUS failsafe 标志为准，非帧计数/通道值启发式）

    // =====================================================================
    // 真实运行模式：只负责从底层取数据，不再关心数据是真实的还是注入的
    // =====================================================================
    hasValidM33 = FetchM33Status(&m33);

    /* RC 发射机是否实际在线：SBUS 接收机在发射机关机时仍持续输出有效串口帧（g_rcFrameCnt
     * 照常递增），故「帧新鲜度」无法区分发射机开关。真正的判据是 SBUS 帧尾 flags 字节的
     * bit2(信号丢失)/bit3(失控保护)：M33 已解析为 rc.u8FailsafeStatus（0=发射机在线，1=失控/关机）。
     * 注意：不能用 u32SensorFaultMask 的 RC 位——它只检测「无帧」，而接收机始终有帧。 */
    haveRc = FetchRcData(rc);
    rcPowered = haveRc && (rc.u8FailsafeStatus == 0U);

    // 配置来源上报：M33 的 u8ConfigSource 变化时发一次 STATUSTEXT，QGC 显示「默认 vs A35」配置。
    // 为避免 QGC 后连接错过仅发送一次的状态，另按 10s 周期重发（状态类消息）。
    if (hasValidM33) {
        const uint8_t cfgSrc = m33.u8ConfigSource;
        if (cfgSrc != m_m33ConfigSource.load(std::memory_order_relaxed) || resendStatus) {
            m_m33ConfigSource.store(cfgSrc, std::memory_order_relaxed);
            mavsdk::TelemetryServer::StatusText cfgText;
            cfgText.type = mavsdk::TelemetryServer::StatusTextType::Info;
            if (cfgSrc == AFC7_CFGSRC_ALL) {
                cfgText.text = "M33 config: A35 (motor+RC+rot)";
            } else if (cfgSrc == 0U) {
                cfgText.text = "M33 config: board default";
            } else {
                std::string s = "M33 config: partial (A35:";
                if (cfgSrc & AFC7_CFGSRC_MOTOR) s += " motor";
                if (cfgSrc & AFC7_CFGSRC_RC)    s += " RC";
                if (cfgSrc & AFC7_CFGSRC_ROT)   s += " rot";
                s += ")";
                cfgText.text = s;
            }
            m_telemetry->publish_status_text(cfgText);
        }

        /* 模式回显：M33 仲裁后的 u8FlyMode → PX4 custom_mode（替换启动时写死的 65536 MANUAL）。
         * 这样 QGC 界面始终显示 M33 真实工作模式（RC 切换 / QGC 下发 / 失控自稳），而非 QGC 自以为是。 */
        static uint32_t s_lastCustomMode = 0xFFFFFFFFU;   /* 上次上报的 custom_mode（首拍强制刷新） */
        const uint32_t cm = MapFlyModeToPx4CustomMode(m33.u8FlyMode);
        if (cm != s_lastCustomMode) {
            s_lastCustomMode = cm;
            m_serverComp->set_custom_mode(cm);
        }

        /* CH6 SE 开机未回低档告警：仅在 RC 实际开机时才有意义。RC 未开机 → SBUS 无帧、SE 通道读 0，
         * 此时由下方「遥控器未开机/无信号」提示覆盖，不再重复报 SE。 */
        static bool s_lastRcSeNotInit = false;
        const bool seNotInit = rcPowered && (m33.sysHealthStatus.bits.bRcSeNotInit != 0U);
        /* 「已就绪」仅边沿播报一次；「未回低档已锁自稳」是持续告警，才按 30s 周期重发（QGC 后连接可见）。 */
        if (rcPowered && (seNotInit != s_lastRcSeNotInit || (resendStatus && seNotInit))) {
            s_lastRcSeNotInit = seNotInit;
            mavsdk::TelemetryServer::StatusText txt;
            txt.type = mavsdk::TelemetryServer::StatusTextType::Warning;
            txt.text = seNotInit ? "RC 模式开关(CH6 SE)开机未回低档，已锁自稳" : "RC 模式开关已就绪";
            m_telemetry->publish_status_text(txt);
        }

        /* 传感器未标校提示：u32CalibVersion<=1 表示从未标校，周期重发（QGC 后连接也能看到）。
         * 消息控制在 MAVLink STATUSTEXT char[50] 以内，避免中文被截断。 */
        if (resendStatus && m_sensorCalib.u32CalibVersion <= 1U) {
            mavsdk::TelemetryServer::StatusText calText;
            calText.type = mavsdk::TelemetryServer::StatusTextType::Warning;
            calText.text = "传感器未标校，请执行标定";
            m_telemetry->publish_status_text(calText);
        }

        /* 武装状态回显：M33 的 bArmedEnable → ActionServer armed 状态。
         * 修复「QGC 点 Arm 后 Hold-to-Confirm 又弹回 Arm」——A35 此前从不上报 armed，
         * QGC 永远认为未武装。边沿触发，仅 armed 变化时调用（set_armed_state 为阻塞接口）。 */
        static bool s_lastArmed = false;
        const bool armed = (m33.sysHealthStatus.bits.bArmedEnable != 0U);
        if (armed != s_lastArmed) {
            s_lastArmed = armed;
            m_action->set_armed_state(armed);
        }
    }

    hasValidGps = FetchGpsData(&gps);
    // GPS 数据新鲜(有帧输出，含 NO_FIX) vs 定位可用(≥2D)分离：前者上行 GPS_RAW_INT(卫星数/质量)，
    // 后者才发布 position/velocity/home（避免无定位时把 (0,0) 伪坐标当有效位置发上 QGC）。
    const bool hasValidFix = hasValidGps && (gps.iFixStatus >= 2);

    // 磁力计/气压计分区3 数据 (非阻塞快照；M33 未推流时返回 false，遥测字段保持 0)
    bool hasValidMag  = FetchMagData(&mag);
    bool hasValidBaro = FetchBaroData(&baro);

    battery.voltage_v         = hasValidM33 ? m33.fBattVoltageV : 0.0f;
    battery.remaining_percent = hasValidM33 ? 100.0f : 0.0f;

    if (hasValidFix) {
        if (gps.iFixStatus >= 3 && !s_homeLocked) {
            s_homePosition.latitude_deg        = gps.dGpsLat;
            s_homePosition.longitude_deg       = gps.dGpsLon;
            s_homePosition.absolute_altitude_m = gps.fGpsAlt;
            s_homePosition.relative_altitude_m = 0.0f;
            s_homeLocked                       = true;
        }

        currentPos.latitude_deg        = gps.dGpsLat;
        currentPos.longitude_deg       = gps.dGpsLon;
        currentPos.absolute_altitude_m = gps.fGpsAlt;
        currentPos.relative_altitude_m = gps.fGpsAlt - s_homePosition.absolute_altitude_m;
        publishPos = true;

        velocity.north_m_s = gps.fVNED.x;
        velocity.east_m_s  = gps.fVNED.y;
        velocity.down_m_s  = gps.fVNED.z;

        heading.heading_deg = hasValidM33 ? m33.fYawDeg : gps.fHeadDeg;
    }

    // GPS_RAW_INT (msg 24)：只要 GPS 有数据输出就上行，含 NO_FIX，让 QGC 显示卫星数/质量等
    // 部分信息；无定位(hasValidFix==false)时经纬度/高度/速度置 0，避免把 (0,0) 伪坐标当有效位置。
    if (hasValidGps) {
        rawGps.timestamp_us         = gps.u64TimeSampleUs;
        rawGps.latitude_deg         = hasValidFix ? gps.dGpsLat : 0.0;
        rawGps.longitude_deg        = hasValidFix ? gps.dGpsLon : 0.0;
        rawGps.absolute_altitude_m  = hasValidFix ? gps.fGpsAlt : 0.0f;
        rawGps.altitude_ellipsoid_m = hasValidFix ? (gps.fGpsAlt + gps.fGeoidSep) : 0.0f;
        rawGps.hdop                 = gps.u16Hdop / 100.0f;
        rawGps.vdop                 = gps.u16Vdop / 100.0f;
        rawGps.velocity_m_s         = hasValidFix ? gps.fGroundSpeed : 0.0f;
        rawGps.cog_deg              = hasValidFix ? gps.fGroundCourse : 0.0f;
        rawGps.horizontal_uncertainty_m = gps.u32HAcc / 1000.0f;
        rawGps.vertical_uncertainty_m   = gps.u32VAcc / 1000.0f;
        rawGps.velocity_uncertainty_m_s = gps.u32SAcc / 1000.0f;
        gpsInfo.num_satellites      = gps.u8NumSatellites;
        /* fix_type +1 映射：内部 4=DGPS(浮点)→5=RtkFloat、5=RTK(固定)→6=RtkFixed */
        uint8_t gpsFixType = gps.iFixStatus;
        if (gpsFixType >= 4U) { gpsFixType++; }
        gpsInfo.fix_type = static_cast<mavsdk::TelemetryServer::FixType>(gpsFixType);
    }

    if (hasValidM33) {
        euler.roll_deg     = m33.fRollDeg;
        euler.pitch_deg    = m33.fPitchDeg;
        euler.yaw_deg      = m33.fYawDeg;
        euler.timestamp_us = GetMonotonicUs();   // 补：非零采样时标 (单调微秒)

        // VFR_HUD heading 兜底：M33 姿态航向无需 GPS，GPS 未锁定时也要填，避免全 0 空报
        if (!hasValidFix) {
            heading.heading_deg = m33.fYawDeg;
        }

        publishAtt = true;
    }

    // === 阶段二：分区4 监测数据 → 角速度真数据 + 自定义遥测上行 ===
    //   角速度取自分区4 仲裁 IMU 的 fGyro (rad/s)，取代原先的恒零占位；
    //   ARB_ACC_Z / WCET_US 以 NAMED_VALUE_FLOAT 命名值上行，QGC Inspector 可观测曲线。
    TImuData arbImu;
    if (FetchM33Monitor(arbImu)) {
        if (publishAtt) {
            angular_velocity.roll_rad_s  = arbImu.fGyro[0];
            angular_velocity.pitch_rad_s = arbImu.fGyro[1];
            angular_velocity.yaw_rad_s   = arbImu.fGyro[2];
        }
        // PublishNamedValueFloat("ARB_ACC_Z", arbImu.fAcc[2]);
    }
    // uint16_t wcetUs      = 178U;
    // PublishNamedValueFloat("WCET_US",   static_cast<float>(wcetUs));

    // === 阶段三：全量 IMU 遥测上行 (编译期开关各自独立控制) ===
    //   主惯导 ICM42688 → HIGHRES_IMU(105)；备惯导 ICM20602 → SCALED_IMU2(116)。
    //   各自经 FetchM33Imu* 读取分区4 滤波后完整 TImuData，未锁存则本帧跳过。
#ifdef ICM42688_TO_QGC_DETECT
    {
        TImuData imu42688;
        if (FetchM33Imu42688(imu42688)) {
            PublishImu1(imu42688, hasValidMag ? &mag : nullptr, hasValidBaro ? &baro : nullptr);
        }
    }
#endif

#ifdef ICM20602_TO_QGC_DETECT
    {
        TImuData imu20602;
        if (FetchM33Imu20602(imu20602)) {
            PublishImu2(imu20602, hasValidMag ? &mag : nullptr);
        }
    }
#endif

    // === 阶段四：遥控 RC_CHANNELS 上行 (QGC 遥控器页面校准数据源) + RC 未开机检测 ===
    {
        if (haveRc) {
            PublishRcChannels(rc);
            if (m_manualControlReport) {
                PublishManualControl(rc);   /* 标校后归一化值（QGC MAVLink Inspector 侦听 MANUAL_CONTROL 调试） */
            }
            /* 遥控绑定测试：AFC_RC_TEST_CH>0 且 AFC_TEST_EN=1 时，把该 RC 通道(us)映射到 [-1,+1]
             * 驱动 m_motorTestVal，并持续下发给舵机/电机（替代 QGC「Set RC to Param」）。 */
            if (m_rcTestCh > 0 && m_rcTestCh <= 16 && m_motorTestEn) {
                int32_t pwm = static_cast<int32_t>(rc.iChannel[m_rcTestCh - 1]);
                if (pwm < 1000) pwm = 1000;
                if (pwm > 2000) pwm = 2000;
                float norm = (static_cast<float>(pwm) - 1500.0f) / 500.0f;   /* 1500us=0, 1000=-1, 2000=+1 */
                m_motorTestVal = norm;
                SendMotorTestCurrent();
            }
        }

        /* RC 未开机检测（A35 系统层面）：rcPowered 已在上方 FetchRcData 后统一计算。 */
        static bool s_lastRcPowered = true;
        if (!rcPowered && (rcPowered != s_lastRcPowered || resendStatus)) {
            mavsdk::TelemetryServer::StatusText rcText;
            rcText.type = mavsdk::TelemetryServer::StatusTextType::Warning;
            rcText.text = "遥控器未开机/无信号";
            m_telemetry->publish_status_text(rcText);
        }
        s_lastRcPowered = rcPowered;
    }

    // === 阶段二：自定义 VFR_HUD 上行 (msg 74) ===
    mavsdk::MavlinkDirectServer::MavlinkMessage vfr;
    vfr.message_name        = "VFR_HUD";
    vfr.system_id           = 43;   // 与 cfg.set_system_id 一致
    vfr.component_id        = 1;    // Autopilot
    vfr.target_system_id    = 0;    // 广播
    vfr.target_component_id = 0;
    vfr.fields_json = nlohmann::json{
        {"airspeed",    0.0f},                       // 空速 (m/s)，多旋翼通常为0
        {"groundspeed", hasValidFix ? std::sqrt(velocity.north_m_s * velocity.north_m_s +
                                                   velocity.east_m_s  * velocity.east_m_s) : 0.0f},
        {"heading",     static_cast<int>(heading.heading_deg)},     // 航向角 (int16, 0-359)
        {"throttle",    0},                          // 油门百分比 (uint16, 0-100)
        {"alt",         currentPos.relative_altitude_m},            // 相对高度 (字段名 alt，非 altitude)
        {"climb",       -velocity.down_m_s}          // 爬升率 (down为正，取反)
    }.dump();
    m_mavlinkDirect->send_message(vfr);

    // === 统一发布层 ===
    // === 修复 1：停用内置 publish_sys_status，改由上方手动 SYS_STATUS(5Hz) 精确控制
    //    onboard_control_sensors_* 健康标志位 (0x27/39)，避免内置遥测覆盖伪装值。
    // m_telemetry->publish_sys_status(battery, hasValidM33, hasValidM33, hasValidM33, hasValidM33, hasValidGps);
    m_telemetry->publish_battery(battery);

    if (s_homeLocked) m_telemetry->publish_home(s_homePosition);
    if (publishPos)   m_telemetry->publish_position(currentPos, velocity, heading);
    // === 修复 5（修正）：始终广播姿态 (修复「姿态仪界面不出现」) ===
    //   原实现 gated 在 publishAtt(hasValidM33) 之后，M33 未推流时 ATTITUDE(30)/ATTITUDE_QUATERNION(31)
    //   均不发送，QGC 姿态仪/人工地平界面不渲染。改为无条件广播。
    //   【关键】仅当 M33 无有效数据 (hasValidM33==false) 时以硬编码角度兜底；一旦 M33 推流
    //   真实姿态，必须透传 m33.fRollDeg/fPitchDeg/fYawDeg——否则航向被钉死、地图图标不再转动。
    if (!hasValidM33) {
        euler.roll_deg  = 5.0f;
        euler.pitch_deg = 20.0f;
        euler.yaw_deg   = 10.0f;
    }
    euler.timestamp_us = GetMonotonicUs();
    m_telemetry->publish_attitude(euler, angular_velocity);          // ATTITUDE(30) 欧拉角
    PublishAttitudeQuaternion(euler, angular_velocity);              // ATTITUDE_QUATERNION(31) 四元数
    if (hasValidGps)  m_telemetry->publish_raw_gps(rawGps, gpsInfo);
    PublishGpsStatus();   // 卫星星空图 GPS_STATUS(25)，仅地面测试使能时上行
    PublishOptFlow();     // 光流/测距 DISTANCE_SENSOR(132)+OPTICAL_FLOW_RAD(106)，仅使能时上行
    // （Bridge Ready 状态文本已移到 Init() 末尾发一次，此处不再每秒重复发送）

    m_telemetry->publish_extended_sys_state(
        mavsdk::TelemetryServer::VtolState::Mc,          // 多旋翼
        mavsdk::TelemetryServer::LandedState::OnGround    // 在地面
    );
}