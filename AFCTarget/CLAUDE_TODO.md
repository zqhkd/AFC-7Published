# AFC-7 异构双核系统联调与开发任务板 (M33 <-> A35 <-> QGC)

## 📂 工程目录与上下文索引 (Context)
- **A35 侧 (Linux)**: `AFC-7/AFCLinuxApp/` 
  - 核心设计文档：`doc/A35DesignReport.md` (主抓大算力框架与 MAVSDK)
- **M33 侧 (FreeRTOS+ISR)**: `AFC-7/AFCTarget/`
  - 核心设计文档：`doc/AFC7DesignReport.md` (主抓硬实时底座与控制律)
- **公共契约**: `AFC-7/Common/` (保存 `AFCSHMPartition.h` 等全局权威结构)

---

## 📌 当前基线状态 (已完成的里程碑)

### 1. A35 侧 (AFCLinuxApp - MAVSDK 框架)
- [x] **顶层框架**：已完成基于 MAVSDK 库的顶层框架程序开发。
- [x] **下行遥测 (A35 -> QGC)**：已验证测试了电池状态、仪表盘等参数的传输和地面站显示。
- [x] **上行指令 (QGC -> A35)**：已利用 Arm 和 Disarm 滑块验证测试了参数操作和显示。

### 2. M33 侧 (AFCTarget - 双域采集底座)
- [x] **双域框架建立**：已初步完成顶层框架，建立 TIM12 高频高优先级中断 (`AngularVelocityCtrlLoop`) + FreeRTOS 任务线程（包含采集线程 `Task_AFCSensorCaptureEngine` 和算法线程 `Task_AFCSimulinkModelScheduler`）。
- [x] **极速中断域前端**：已完成 `AngularVelocityCtrlLoop` 的双惯组数据采集、滤波、容错、循环缓冲处理程序实现和初步测试，简单观察正常。
- [x] **采集任务线程**：已完成 `Task_AFCSensorCaptureEngine` 中对高频 MEMS 双惯组数据的仲裁读取双惯组环形缓冲区并均值处理的程序及简单测试。
- [x] **SHM 总线语义解耦**：彻底剥离分区 3 (Raw ADC) 与 分区 4 (Processed Float)，解决 `packed` 成员对齐警告。

### 3. 当前刻意保留的拦截与未验证项 (Blockers & WIP)
- [ ] **算法线程死循环拦截**：算法任务线程 `Task_AFCSimulinkModelScheduler` 基本未展开，目前通过一个**死循环**进行了暴力拦截，目的是先把传感器前端调稳后再开始后续工作。
- [ ] **内环控制律缺失**：还没有进行 `FastInnerLoopStep` 的算法程序的实现和测试。
- [ ] **前端深度验证不足**：还没有进行更深入的多场景滤波、容错正确性等的验证测试。
- [ ] **低速传感器缺失**：需要以当前底座为基础开展多源传感融合算法研究，以及其他低速传感器（磁力计、气压计、GPS）数据的采集处理。

---

## 🚀 下一步计划：SHM 总线闭环与联调打通 (当前执行中)

### 阶段一：M33 推流与 A35 探针窥探 (SHM Snoop)
- [x] **M33 侧 (Push)**：在 `AngularVelocityCtrlLoop` 中，主/备滤波值、仲裁值（`sArbitratedImu`）、算力健康监控在各自完成时刻独立 `SHMWriteData` 推入分区 4 对应子通道（字段级锁存，互不破坏）。
- [x] **A35 侧 (Snoop)**：在现有的 `AFC7TestHarness.c` 中新增窥探测试项。复用已有的 `mmap` 机制，使用 `fprintf(stderr, ... \r)` 绕过缓冲，实现 10Hz 原地实时打印 M33 推上来的加速度与中断耗时。

### 阶段二：A35 遥测网关挂载与 QGC 波形验证
- [ ] **真实数据替换**：将 A35 侧 MAVSDK 框架中的模拟仪表盘数据，替换为从 SHM 分区 4 实时提取的真实物理数据。
- [ ] **具名通道封包**：利用 MAVSDK `NAMED_VALUE_FLOAT` 打包 `ARB_ACC_Z` 和 `WCET_US`。
- [ ] **动态验证**：在 QGC `MAVLink Inspector` 中观察波形，验证 PT2 滤波器相移、底噪，并注入故障验证 `MemsDataArbitrate` 的无感切换。

### 阶段三：算法线程解锁与全面迁移
- [ ] 解除 `Task_AFCSimulinkModelScheduler` 的死循环拦截。
- [ ] 挂载 Simulink 生成的控制律代码 (`FastInnerLoopStep` 等)。
- [ ] 开展多源传感融合算法研究。

---

## 🔮 远期规划与高阶业务
- [ ] **AFC7SwarmComm**：集群节点间通信协议 (TSN / Wi-Fi)。
- [ ] **AFC7MissionPlanner**：态势感知 / 目标识别 / 航迹规划 / 导航指令。
- [ ] **机载视觉接入**：YOLO/DeepSORT 目标检测模型部署。