# AFC-7 异构双核系统联调与开发任务板 (M33 <-> A35 <-> QGC)

## 📂 工程目录与上下文索引 (Context)
- **A35 侧 (Linux)**: `AFC-7/AFCLinuxApp/` 
  - 核心设计文档：`doc/A35DesignReport.md` (主抓大算力框架与 MAVSDK)
- **M33 侧 (FreeRTOS+ISR)**: `AFC-7/AFCTarget/`
  - 核心设计文档：`doc/AFC7DesignReport.md` (主抓硬实时底座与控制律)
- **公共契约**: `AFC-7/Common/` (保存 `AFCSHMPartition.h` 等全局权威结构)

---

## 📌 当前基线状态 (已完成的里程碑)

### 1. A35 侧 (AFCLinuxApp - MAVSDK 框架) —— MAVLink / QGC 协议底座全面打通
- [x] **顶层框架**：已完成基于 MAVSDK 库的顶层框架程序开发，修正 `system_id=43` 与 `component_id=1`，消除了双心跳冲突。
- [x] **PX4 身份与模式伪装**：完成 `custom_mode=65536`（Manual 手动模式解析）、`MAV_STATE_STANDBY`、`0x7FFF` 能力位及 `SYS_STATUS` 健康位（0x27）的组包下发，QGC 顶栏稳定显示“Ready”与“手动Manual”。
- [x] **虚拟参数服务器**：引入 `ParamServer`，成功注入并响应 ~30 个 PX4 必备虚拟静态参数（包含 `SYS_AUTOSTART=4001` 通用四旋翼、`CAL_*` 传感器 ID 以及 `SENS_BOARD_ROT=0` 固定桩），通过 QGC 机架与标定页校验。
- [x] **下行遥测 (A35 -> QGC)**：完成电池状态、`VFR_HUD` (Msg #74) 与高频 `ATTITUDE` 数据上行推送，成功解锁并完美渲染 QGC 5.1.4 右下角圆形姿态仪与罗盘。
- [x] **上行指令与指令拦截 (QGC -> A35)**：已利用 Arm/Disarm 滑块验证测试了参数操作和显示；成功拦截 520 (REQUEST_AUTOPILOT_CAPABILITIES) 和 241 标定指令，`MissionRawServer` 即回空航线消除了 QGC 开机报错。

### 2. M33 侧 (AFCTarget - 双域采集底座)
- [x] **双域框架建立**：已初步完成顶层框架，建立 TIM12 高频高优先级中断 (`AngularVelocityCtrlLoop`) + FreeRTOS 任务线程（包含采集线程 `Task_AFCSensorCaptureEngine` 和算法线程 `Task_AFCSimulinkModelScheduler`）。
- [x] **极速中断域前端**：已完成 `AngularVelocityCtrlLoop` 的双惯组数据采集、滤波、容错、循环缓冲处理程序实现和初步测试，简单观察正常。
- [x] **采集任务线程**：已完成 `Task_AFCSensorCaptureEngine` 中对高频 MEMS 双惯组数据的仲裁读取双惯组环形缓冲区并均值处理的程序及简单测试。
- [x] **SHM 总线语义解耦**：彻底剥离分区 3 (Raw ADC) 与 分区 4 (Processed Float)，解决 `packed` 成员对齐警告。

### 3. 当前刻意保留的拦截与未验证项 (Blockers & WIP)
- [ ] **算法线程死循环拦截**：算法任务线程 `Task_AFCSimulinkModelScheduler` 基本未展开，目前通过一个**死循环**进行了暴力拦截，目的是先把传感器前端调稳后再开始后续工作。（明日攻坚核心）
- [ ] **内环控制律缺失**：还没有进行 `FastInnerLoopStep` 的算法程序的实现和测试。
- [ ] **前端深度验证不足**：还没有进行更深入的多场景滤波、容错正确性等的验证测试。
- [ ] **低速传感器缺失**：需要以当前底座为基础开展多源传感融合算法研究，以及其他低速传感器（磁力计、气压计、GPS）数据的采集处理。

---

## 🚀 下一步计划：M33 MEMS 标定、姿态解算与全链路数据闭环 (明日开始执行)

### 🎯 阶段一：M33 姿态解算与算法线程激活（明日重点）
- [ ] **MEMS 零偏扣除与轴向校准**：在 `Task_AFCSensorCaptureEngine` 或解算前，实现陀螺仪/加速度计零偏扣除（Bias Compensation）与安装轴向映射，确保静止状态下陀螺仪归零、加速度计 Z 轴为 $1g$。
- [ ] **解除算法线程死循环**：移除 `Task_AFCSimulinkModelScheduler` 中的 `while(1)` 暴力拦截。
- [ ] **姿态解算算法接入**：接入姿态估计算法（如 Mahony/Madgwick 补偿互补滤波，或 Simulink MBD 生成的 EKF2 代码），实现四元数/欧拉角（Roll, Pitch, Yaw）高频实时解算。
- [ ] **SHM 分区 4 真实写入**：将 M33 计算出的真实 `Roll/Pitch/Yaw` 及传感器状态高频写入 `g_pShmBase->partition4_processedFloat` 结构体。

### 🎯 阶段二：A35 真实姿态代换与 QGC 动态联动（明日重点）
- [ ] **A35 废弃 Dummy 假数据**：改造 `AFC7SystemManager::TelemetryLoop()`，废弃原本写死的虚拟角度，改为从 SHM 分区 4 实时读取 M33 写入的真实姿态角与角速度。
- [ ] **QGC 动态联动验证**：手摇/倾斜 M33 物理硬件板卡，在 QGC 5.1.4 右下角圆形姿态仪上实时观测 3D 地平线与 3 轴角度的同步联动，达成硬件到地面站的闭环。

### 🎯 阶段三：指令与控制全链路闭环 (WIP)
- [ ] **在线标定交互响应**：拦截 QGC 传感器标定指令（`MAV_CMD_PREFLIGHT_CALIBRATION`），实现 M33 零偏采样与静态写入。
- [ ] **强化 OnArmDisarm**：严守 M33 “最终裁决权”原则。QGC 下行解锁指令 -> A35 写入 SHM -> M33 校验安全条件（传感器健康、故障标志）并执行实际解锁，回写状态到 SHM。
- [ ] **模式指令翻译**：A35 翻译飞行模式指令，验证 IPC 请求双向序列号一致性。

### 🎯 阶段四：扩展层与机载日志
- [ ] 实施超过 100Hz 数据的 A35 侧异步本地 eMMC 落盘。
- [ ] 接入 `log_files_server`，支撑 QGC 远程回放。

---

## 🔮 远期规划与高阶业务
- [ ] 解除 M33 `Task_AFCSimulinkModelScheduler` 死循环拦截，接入控制律。
- [ ] 运行 RT_PREEMPT 补丁，挂载 ROS2 插件，实现深度感知融合。

---

## 渐进式闭环编程实施思路
在完善 A35 顶层框架（AFC7SystemManager）与 M33 算法时，遵循极速单步闭环：

**阶段一（参数伪装 - 已完成）**：启动 ParamServer 注入静态参数表，拦截 PARAM_SET，骗过 QGC 校验，达成进度条绿灯 Ready。

**阶段 1.5（标定与 UI 姿态仪 - 已完成）**：补齐加速度计与罗盘交互协议，引入 SYSTEM_TIME，对高频抽帧执行 <=100Hz 的下发限流，解锁 QGC 5.1.4 姿态仪与罗盘渲染。

**阶段二（M33 实测数据替代与解算 - 明日重点）**：激活 M33 解算线程，扣除 MEMS 零偏并计算欧拉角，回写 SHM 分区 4，A35 读取后替代 Dummy 数据下发，达成物理板卡手晃与 QGC 仪表盘实时联动。

**阶段三（IPC 闭环）**：打通 QGC 解锁 → A35 翻译 → SHM 写入 → M33 裁决回传的全链路。

**阶段四（系统扩展）**：预留实装 ROS2 DDS 桥接、机载 ULog 异步生成与相机视频流外挂。