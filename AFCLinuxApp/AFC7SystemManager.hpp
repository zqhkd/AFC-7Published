/******************** (C) COPYRIGHT 2026 AFC Tech Co.*************************
 * 作    者 ： 曾庆华
 * 文 件 名 ： AFC7SystemManager.hpp
 * 版    本 ： V0.12.260919
 * 描    述 ： AFC-7 A35 侧「系统管家」—— QGC ⇄ A35(MAVSDK) ⇄ SHM ⇄ M33 联通闭环 + 自定义遥测上行
 *
 *   本类打通「QGC ←→ A35(MAVSDK) ←→ 32KB SHM ←→ M33」的最小数据闭环：
 *
 *   · 上行(遥测)：后台 1Hz 线程经 TelemetryServer 向 QGC 上报标准心跳
 *     (MAVSDK ServerComponent 自动发送) + 自定义系统状态(电池/传感器健康/
 *     状态文本/Home 位置)，使 QGC 顶栏显示「连接就绪」。
 *
 *   · 下行(指令)：订阅 ActionServer 的 Arm/Disarm 动作，将 QGC 触发的
 *     Arm/Disarm 映射为导航控制指令 (TNavControlCmdStru.u8ArmCmd)，经内联
 *     原语 SHMWriteData 安全写入 SHM 分区 5 (navCmdPart.navCmd)，交由 M33 响应。
 *     （测试态由虚拟 M33 线程经 SHMReadData 消费并打印，验证上行闭环）
 *
 *   · 参数伪装(阶段一)：引入 ParamServer 插件，硬编码注入 ~30 个 PX4 必备静态
 *     参数 (SYS_AUTOSTART / CAL_ACC0_ID 等)，并拦截一切 PARAM_SET 请求回写规范
 *     值，满足 QGC v5.1.4 的参数数量校验，达成进度条绿灯「Ready」验收。
 *
 *  【红线约束】
 *   ① 所有内存(MAVSDK 实例 / IPC 载荷镜像 / 状态文本)均在启动阶段分配，
 *      后台循环与动作回调中绝不 new/delete、绝不隐式扩容容器。
 *   ② 严格通过 SHMWriteData 内联原语写 SHM，绝不裸写分区内存。
 *   ③ 已彻底移除裸 UDP 直发测试桩 (阶段二波形验证改由 MAVSDK 正规遥测承载)。
 *
 * 官    网 ： www.acecreator.com
 * 公 众 号 ： 飞行控制与仿真
*****************************************************************************/
#ifndef AFC7_SYSTEM_MANAGER_HPP
#define AFC7_SYSTEM_MANAGER_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>

// ---------------------------------------------------------------------------
// MAVSDK 头文件 (add_subdirectory 源码树布局，无 mavsdk/ 前缀)
// ---------------------------------------------------------------------------
#include <mavsdk/mavsdk.hpp>
#include <mavsdk/log_callback.hpp>   // v3 正确写法（推测，需验证）
#include <mavsdk/plugins/telemetry_server/telemetry_server.hpp>
#include <mavsdk/plugins/action_server/action_server.hpp>
#include <mavsdk/plugins/param_server/param_server.hpp>
#include <mavsdk/plugins/mavlink_direct_server/mavlink_direct_server.hpp>
#include <mavsdk/plugins/mission_raw_server/mission_raw_server.hpp>

// ---------------------------------------------------------------------------
// 与 M33 共用的共享内存类型 / 分区布局 / 传输原语 (纯类型 + static inline，
// 无 C 链接符号，可直接引入)。对应任务约定路径 "Common/AFCSHMTransfer.h"
// 与 "Common/AFCSHMTypes.h" (本工程树中位于 ../Common/)。
// ---------------------------------------------------------------------------
#include "../Common/AFCSHMTypes.h"
#include "../Common/AFCSHMPartition.h"
#include "../Common/AFCSHMTransfer.h"

// 引入测试主开关 AFC7_LINUX_APP_FUN_TEST 与 InjectTestData2A35 声明 (单行控制)
#include "AFC7InitA35Para.h"

/**
 * @brief A35 侧系统管家：封装 MAVSDK (QGC 链路) 与 SHM (M33 链路) 的双向桥接。
 *
 *  生命周期：构造 → Init() (全部资源预分配) → [后台遥测线程] → Deinit()。
 */
class AFC7SystemManager {
public:
    AFC7SystemManager() = default;
    ~AFC7SystemManager();

    // 禁止拷贝 (内部持有线程与独占资源)
    AFC7SystemManager(const AFC7SystemManager&) = delete;
    AFC7SystemManager& operator=(const AFC7SystemManager&) = delete;

    // =========================================================================
    // 生命周期
    // =========================================================================

    /**
     * @brief 初始化整个桥接链路。
     *  ① mmap 32KB 共享内存 (需 root + /dev/mem；失败不致命，仅禁用指令下发)
     *  ② 创建 Mavsdk 实例 (Autopilot 身份) + 绑定 udp://0.0.0.0:14550
     *  ③ 初始化 ParamServer 插件并注入 PX4 静态参数 (参数伪装闭环)
     *  ④ 初始化 TelemetryServer / ActionServer 插件并订阅动作回调
     *  ⑤ 启动后台遥测线程
     * @return true=就绪, false=MAVSDK 链路初始化失败
     */
    bool Init();

    /** @brief 停止后台线程并释放全部 MAVSDK/SHM 资源。 */
    void Deinit();

    // =========================================================================
    // 下行：QGC → A35 → M33 (动作指令)
    // =========================================================================

    /**
     * @brief 通用原子动作下发：将动作指令安全写入 SHM 分区 9 (ipcReqPart)。
     * @param req 待下发的动作指令 (u16CmdCode + args)
     * @return true=已写入 SHM, false=SHM 不可用
     */
    bool DispatchAction(const TIpcActionReq& req);

    /**
     * @brief 独立 IPC 示例动作：点亮 / 熄灭板载 LED（非 Arm/Disarm 映射）。
     * @param enable true=点亮, false=熄灭
     */
    bool SendLedTest(bool enable);

    /**
     * @brief 卫星星空图上报使能：经分区9 IPC 指令下发 M33 (地面测试按需，飞行默认关)。
     * @param enable true=使能 NAV-SAT 逐星上行(1Hz), false=禁用
     */
    bool SendGpsSatReport(bool enable);

    /**
     * @brief 光流/测距上报使能：经分区9 IPC 指令下发 M33 (地面测试/标定按需，飞行默认关)。
     * @param enable true=使能 MTF02 光流/测距 20Hz 上行, false=禁用
     */
    bool SendOptFlowReport(bool enable);

    /**
     * @brief 电机测试：经分区9 IPC 下发 M33（掩码逐电机 setMotorVal，油门 permil 0~1000）。
     */
    bool SendMotorTest(uint32_t motorMask, int16_t valPermil, uint16_t timeoutMs);

    /**
     * @brief 电调 PWM 标定：经分区9 IPC 下发 M33（全通道 1000/2000us，仅 PWM 电调有效）。
     */
    bool SendEscCalib(uint16_t pwmUs);

    // =========================================================================
    // 上行：M33 → A35 → QGC (遥测)
    // =========================================================================

    /** @brief 单次遥测上报 (由后台线程周期调用，亦可外部单步调试)。 */
    void PublishTelemetryOnce();

private:
    // 后台遥测线程体 (低频，非实时)
    void TelemetryLoop();

    // 参数伪装 (阶段一)：注入 PX4 静态参数表并订阅 PARAM_SET 拦截回调
    void InitVirtualParams();

    // ParamServer 变更回调：QGC 下发 PARAM_SET 时触发，回写静态只读规范值以拒绝修改
    void OnParamIntChanged(mavsdk::ParamServer::IntParam param);
    void OnParamFloatChanged(mavsdk::ParamServer::FloatParam param);

    // 控制参数 (阶段三)：QGC 在线调参。命中控制参数时接受新值并同步 SHM 分区7。
    bool OnControlParamFloatChanged(const mavsdk::ParamServer::FloatParam& param);
    void SyncCtrlParamToShm();   // 把控制参数镜像 + 版本号自增写回 SHM 分区7

    // 阶段 1.6：无人机配置参数 PARAM_SET 闭环 (SENS_BOARD_ROT / AFC_RC_PROTOCOL / AFC_UAV_ID)
    //   命中配置参数时返回 true：接受新值并同步 SHM 分区1 + afc7Config.json
    bool OnUavConfigParamChanged(const mavsdk::ParamServer::IntParam& param);
    void SyncSysParamsToShm();     // 以 RAM 主拷贝 (方向 + 遥控协议 + UAV ID + 运行密钥) 回写 SHM 分区1
    bool LoadUavConfig();          // 启动期从 afc7Config.json 载入无人机配置(方向 + 遥控 + 机架电机)
    bool SaveUavConfig();          // 参数修改后写回 afc7Config.json
    void SyncMotorCfgToShm();      // 以 m_motorCfg 回写 SHM 分区1（机架电机配置）
    uint32_t ComputeRunKey();      // U码+Key码+P码+ID码+时间戳 算法派生运行密钥

    // 阶段二：读取分区4 仲裁 IMU (Z轴加速度 + 三轴角速度)，供角速度真数据与自定义遥测上行。
    //         返回 true 表示拉到一帧有效快照。
    bool FetchM33Monitor(TImuData& out);

    // 阶段三：读取分区4 主/备惯导各自滤波后的完整 TImuData (6轴加计+陀螺+温度)，
    //         供 HIGHRES_IMU 全量上行。返回 true 表示拉到一帧有效快照。
    bool FetchM33Imu42688(TImuData& out);
    bool FetchM33Imu20602(TImuData& out);

    // 阶段三：全量 IMU 遥测上行。主惯导 ICM42688 → HIGHRES_IMU(id=0)、
    //         备惯导 ICM20602 → HIGHRES_IMU(id=1)，均为 msg 105、SI 单位 float 直通，
    //         各自带编译期开关。QGC 以 id 区分 IMU1/IMU2。
    //         mag/baro 为可空指针：非空时填充磁/气压字段并置 fields_updated 对应位，空则保持 0。
    void PublishImu1(const TImuData& imu, const TMagData* mag, const TBaroData* baro);
    void PublishImu2(const TImuData& imu, const TMagData* mag);

    // 阶段四：遥控 RC_CHANNELS 上行。读取分区6 rcPart 的 TRcData (16通道 us)，
    //         经 MavlinkDirectServer 直发 RC_CHANNELS (msg 65)，驱动 QGC 遥控器页面校准。
    bool FetchRcData(TRcData& out);
    void PublishRcChannels(const TRcData& rc);
    void PublishManualControl(const TRcData& rc);

    // 阶段二：自定义遥测上行 —— 以 NAMED_VALUE_FLOAT (msg 251) 命名值发往 QGC，
    //         QGC MAVLink Inspector 可直接观测该字段的动态曲线。
    void PublishNamedValueFloat(const char* pName, float value);

    // 阶段二：补齐 ATTITUDE_QUATERNION (msg 31) 直通上行。MAVSDK publish_attitude 只发
    //         ATTITUDE(30) 欧拉角；QGC 飞行视图人工地平(姿态仪)主要吃四元数(31)驱动
    //         pitch/roll 地平线，故以欧拉角→四元数换算后经 MavlinkDirectServer 补发。
    void PublishAttitudeQuaternion(const mavsdk::TelemetryServer::EulerAngle& euler,
                                   const mavsdk::TelemetryServer::AngularVelocityBody& angular_velocity);

    // 卫星星空图：读分区3 sGpsSat → 经 MavlinkDirectServer 发 GPS_STATUS(25)，
    //   仅 m_gpsSatReport 使能且 M33 推流时上行。字段映射对标 PX4 MavlinkStreamGPSStatus。
    void PublishGpsStatus();

    // 光流/测距：读分区3 sOptFlow → 经 MavlinkDirectServer 发 DISTANCE_SENSOR(132) +
    //   OPTICAL_FLOW_RAD(106)，仅 m_optFlowReport 使能且 M33 推流时上行。
    void PublishOptFlow();

#ifdef AFC7_LINUX_APP_FUN_TEST
    // 测试态：M33 心跳模拟注入线程体 (50Hz，方案 B)
    void TestInjectLoop();
    // 测试态：模拟 M33 消费下行指令分区 (分区9 ipcReqPart)，验证 QGC→A35→SHM 闭环
    void TestReadM33Command();
#endif

    // ActionServer 动作回调 (QGC Arm/Disarm)
    void OnArmDisarm(mavsdk::ActionServer::Result result,
                     mavsdk::ActionServer::ArmDisarm armDisarm);

    // ActionServer 动作回调 (QGC 飞行模式切换 DO_SET_MODE)
    void OnFlightModeChange(mavsdk::ActionServer::Result result,
                            mavsdk::ActionServer::FlightMode flightMode);

    // 阶段 1.5：消除 QGC 开机检查弹窗 (版本伪装 / 任务空列表 / 标定拦截)
    void InitMavlinkInterception();                 // 注册 COMMAND_LONG/COMMAND_INT 拦截
    void OnCommandLong(const mavsdk::MavlinkDirectServer::MavlinkMessage& msg);
    void SendCommandAck(uint32_t command, uint8_t targetSys, uint8_t targetComp);
    void SendAutopilotVersion();                    // 伪装 PX4 Pro 1.14.4 版本
    void SendSysStatus();                           // 手动组包 SYS_STATUS (健康标志位 = 0x27/39)
    // 仅 A35 实现的 QGC 传感器校准 (不修改 M33；通过 SHM 分区3/4读数据、分区9写参数)
    void RequestSensorCalibration(uint8_t type);
    void RequestSensorCalibrationCancel();
    void ServiceSensorCalibration();
    void StartSensorCalibration(uint8_t type);
    void TickSensorCalibration();
    void FinishSensorCalibration(bool success, bool cancelled, const char* reason = nullptr);
    void PublishSensorCalibrationText(const char* text);
    void InitSensorCalibrationDefaults();
    bool LoadSensorCalibration();
    bool SaveSensorCalibration();
    void WriteSensorCalibrationToShm();
    void DrainGlobalFaultQueue();   // 消费分区13 全局故障队列 → 查表映射 STATUSTEXT（健康上报）

    // 阶段四：水平校准 (板级水平，PREFLIGHT_CALIBRATION param5=2)
    void StartLevelCalSequence();
    void ServiceLevelCal();

    // ---- MAVSDK 实例 (全部在 Init 阶段 new，此后零动态分配) ----
    std::unique_ptr<mavsdk::Mavsdk>          m_mavsdk;
    std::shared_ptr<mavsdk::ServerComponent> m_serverComp;
    std::unique_ptr<mavsdk::TelemetryServer> m_telemetry;
    std::unique_ptr<mavsdk::ActionServer>    m_action;
    std::unique_ptr<mavsdk::ParamServer>     m_paramServer;   // 参数服务器 (PX4 伪装)
    std::unique_ptr<mavsdk::MavlinkDirectServer> m_mavlinkDirect;   // MAVLink 直通服务器 (自定义遥测上行)
    std::unique_ptr<mavsdk::MissionRawServer>    m_missionRaw;      // 任务服务器 (回空航线，消除任务传输超时)
    mavsdk::ActionServer::ArmDisarmHandle          m_armDisarmHandle;
    mavsdk::ActionServer::FlightModeChangeHandle   m_flightModeHandle;
    mavsdk::ParamServer::ChangedParamIntHandle     m_changedParamIntHandle;
    mavsdk::ParamServer::ChangedParamFloatHandle   m_changedParamFloatHandle;
    mavsdk::MavlinkDirectServer::MessageHandle     m_cmdLongHandle;  // COMMAND_LONG 拦截句柄
    mavsdk::MavlinkDirectServer::MessageHandle     m_cmdIntHandle;   // COMMAND_INT  拦截句柄

    // ---- 后台线程与运行状态 ----
    std::thread       m_telemetryThread;
    std::atomic<bool> m_running{false};
    std::atomic<bool> m_shmReady{false};

    // 版本请求延迟回复标志：OnCommandLong 置位，遥测循环消费并延迟回复
    std::atomic<bool> m_versionReplyPending{false};

#ifdef AFC7_LINUX_APP_FUN_TEST
    // ---- 测试态：M33 心跳模拟注入线程 (方案 B) ----
    std::thread       m_testInjectThread;
    std::atomic<bool> m_testInjectRunning{false};
#endif

    // ---- 动作指令下发 (零动态内存) ----
    std::atomic<uint16_t> m_actionSeq{0};   // 应用层指令序列号 (供 M33 判别新指令)
    std::mutex            m_ipcMutex;        // 保护 IPC 载荷镜像 (分区 9 单写者)

    // ---- 方向参数 RAM 主拷贝 (QGC PARAM_SET 后更新，同步 SHM + json) ----
    //   SENS_BOARD_ROT → T_SHM_SysParams.u8BoardToBodyRotation（全板唯一板→体旋转）
    uint8_t m_boardRot{0};

    // ---- 卫星星空图上报使能 (afc7Config.json 载入；地面测试开/飞行关，默认关) ----
    bool m_gpsSatReport{false};

    // ---- 光流/测距上报使能 (afc7Config.json 载入；地面测试/标定开/飞行关，默认关) ----
    bool m_optFlowReport{false};

    // ---- 遥控标校归一化 MANUAL_CONTROL 上报使能 (afc7Config.json 载入；调试开/正式关，默认开) ----
    bool m_manualControlReport{true};

    // ---- M33 配置来源位图 (AFC7_CFGSRC_*，随 m33Status 上行；用于 QGC 显示默认 vs A35 配置) ----
    //   0xFF = 尚未读到有效 m33Status；读到后缓存，变化时发一次 STATUSTEXT。
    std::atomic<uint8_t> m_m33ConfigSource{0xFF};

    // ---- 遥控接收 + 集群 ID RAM 主拷贝 (afc7Config.json 载入 → SHM 分区1 T_SHM_SysParams) ----
    //   串口反相不是用户配置项：由「协议电平极性 + 板级 AFC7_RCIN_HW_INVERTER」异或确定，不进 JSON/SHM。
    uint8_t  m_rcProtocol{AFC7_RC_PROTO_SBUS};
    uint16_t m_uavId{0};

    // ---- 授权/密钥 RAM 主拷贝 (afc7Config.json 载入，仅 A35 侧授权逻辑使用，不进 SHM) ----
    uint32_t m_userAuthCode{0};    // 用户授权码 U码 (32位无符号)
    uint32_t m_productKeyCode{0};  // 产品密钥 Key码 (32位无符号)

    // ---- 机架电机配置 RAM 主拷贝 (QGC 机架参数更新后同步 SHM + json) ----
    //   TSHMMotorCfg → 分区1 payload.motorCfg（编号→物理通道+功能角色+协议+脉宽）
    TSHMMotorCfg m_motorCfg{};

    // ---- RC 通道校准 RAM 主拷贝 (QGC 遥控器校准页 RC1~RC8 → SHM 分区1 payload.rcCalib + json) ----
    //   TRcCalib → 分区1 payload.rcCalib（每通道 MIN/TRIM/MAX/DZ/REVERSED），缺省恒等
    TRcCalib m_rcCalib{};

    // ---- 电机/舵机通用测试 RAM 状态（AFC_TEST_CH/VAL/EN 参数，允许转动门控） ----
    uint8_t m_motorTestCh{1};       // 被测通道（物理通道，1~12）
    float   m_motorTestVal{0.0f};   // 测试值：电机 [0,1] / 舵机 [-1,+1]（浮点）
    bool    m_motorTestEn{false};   // 允许转动门控（1=按 CH/VAL 输出，0=停止/回中）
    uint8_t m_rcTestCh{0};          // 遥控绑定测试：RC 通道号（1~16），0=关闭；AFC_TEST_EN=1 时该 RC 通道直接驱动舵机/电机

    // 按当前 CH/VAL/EN 状态下发一次测试（EN=0 时下发 0=停止）；CH/VAL/EN 任一变化即调用
    void SendMotorTestCurrent();

    // ---- 预构建的状态文本 (避免遥测循环内触发 std::string 堆分配) ----
    mavsdk::TelemetryServer::StatusText m_readyStatusText;

    // ---- 仅 A35 的 QGC 传感器校准状态（只由遥测线程推进，QGC 回调只投递请求） ----
    std::atomic<uint8_t>  m_sensorCalRequest{0};       // 1=gyro, 2=accel, 3=mag
    std::atomic<bool>     m_sensorCalCancelRequest{false};
    bool                  m_sensorCalActive{false};
    uint8_t               m_sensorCalType{0};
    uint8_t               m_sensorCalPhase{0};
    uint8_t               m_sensorCalFaceMask{0};
    uint8_t               m_sensorCalFace{0xFF};
    uint8_t               m_sensorCalFaceCount{0};
    uint8_t               m_sensorCalRestCount{0};
    uint16_t              m_sensorCalSampleCount{0};
    uint8_t               m_sensorCalSlot{0};
    uint32_t              m_sensorCalTickCount{0};
    uint64_t              m_sensorCalLastTickUs{0};
    float                 m_sensorCalRestAccSum[3]{};
    float                 m_sensorCalSampleAccSum[3]{};
    float                 m_sensorCalSampleMagSum[3]{};
    float                 m_sensorCalGyroSum[3]{};
    float                 m_sensorCalFaceAcc[6][3]{};
    float                 m_sensorCalFaceMag[6][3]{};
    float                 m_sensorCalFaceNormal[3]{};
    float                 m_sensorCalTurnDeg{0.0f};
    float                 m_sensorCalMagSamples[96][3]{}; // 6 面 × 16 槽，用于椭球拟合
    uint16_t              m_sensorCalMagSampleCount{0};
    TSHMSensorCalibParam  m_sensorCalib{};

    // ---- 阶段四：水平校准状态 (零动态内存，保留原模拟流程) ----
    std::atomic<bool>     m_levelCalRunning{false};
    std::atomic<uint64_t> m_levelCalDoneAtUs{0};

    // ---- 阶段 1.5：版本伪装周期广播 (压倒内置应答器的 0.0.0，规避响应时序竞争) ----
    std::atomic<uint64_t> m_nextVersionBroadcastUs{0};   // 下一广播 AUTOPILOT_VERSION 时刻
    std::atomic<uint64_t> m_nextSysStatusBroadcastUs{0}; // 下一广播 SYS_STATUS 时刻
    std::atomic<uint64_t> m_nextStatusResendUs{0};       // 下一周期重发「状态类」STATUSTEXT 时刻（配置来源/RC-SE）
};

#endif // AFC7_SYSTEM_MANAGER_HPP