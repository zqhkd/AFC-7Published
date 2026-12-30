# AFC-7 项目上下文

## 项目概述

AFC-7 是基于 STM32MP257 双核异构芯片的智能飞行控制系统。

| 核心 | 操作系统 | 职责 |
|------|---------|------|
| **M33** (Cortex-M33) | FreeRTOS | 强实时飞控控制域：传感器采集、控制律解算、执行机构输出 |
| **A35** (Cortex-A35) | Linux (可选RT_PREEMPT) | 通信网关 & 仿真桥接域：GCS通信、集群通信、TSN仿真 |

**关键设计原则**：M33=封闭的强实时控制域，A35=开放的通信域，双核通过共享内存(SHM @0x812F8000)交换数据。ENET1 TSN挂在A35侧以保护M33控制域不受外部通信干扰。

## 坐标系与姿态约定（⚠️ 硬性要求，所有算法必须遵循）

AFC-7 全链路统一使用 **FRD 机体系**（前 X+ / 右 Y+ / 下 Z+，右手系）。传感器数据经三级坐标系逐级对齐，**任何算法模块（姿态解算 / 控制律 / 混控 / 导航）都不得再引入额外符号约定**：

| 层级 | 坐标系 | 说明 | 对齐方式 |
|------|--------|------|----------|
| 1 芯片系 | Chip Frame | 各 MEMS 芯片自身轴（ICM：前-左-上右手系；IST8310：前-右-天左手系） | — |
| 2 飞控板系 | Board FRD | AFC-7 板卡自身机体系 | `ICMxxx_ALIGN_MATRIX`（`AFC7BoardConfig.h`，chip→board） |
| 3 机体系 | Body FRD | 无人机机体（QGC 姿态球所显示的坐标系） | 安装旋转 `SENS_BOARD_ROT`（board→body，分区1 `T_SHM_SysParams`，M33 侧待接线） |

### 物理量符号约定（铁律）

- **加速度计 `fAcc` = 比力（specific force），单位 m/s²**。飞控板水平静置、正面朝上时：
  `fAcc = [0, 0, −g]`（≈[0,0,−9.80665]），**不是** `[0,0,+g]`。
- **陀螺 `fGyro` = 角速度，单位 rad/s，右手定则（FRD）**：右滚 `fGyro[0]>0`、抬头 `fGyro[1]>0`、机头右转 `fGyro[2]>0`。
- **姿态角 roll/pitch/yaw，单位 deg，右手定则（FRD）**：右滚 roll>0、抬头 pitch>0、右转 yaw>0。QGC 的 ATTITUDE(30)/ATTITUDE_QUATERNION(31) 直接使用这三个角。

### 加速度计反解姿态角的正确公式（比力约定）

```c
float accRollDeg  = atan2f(-fAcc[1], -fAcc[2]) * RAD_TO_DEG;                         // roll：右滚为正
float accPitchDeg = atan2f( fAcc[0], sqrtf(fAcc[1]*fAcc[1] + fAcc[2]*fAcc[2])) * RAD_TO_DEG;  // pitch：抬头为正
```

> 历史错误：曾按 `+g` 约定写成 `roll=atan2f(ay,az)`、`pitch=atan2f(-ax,…)`，导致 roll 反号且偏置 180°、pitch 反号（QGC 姿态球显示俯仰/滚转方向全反）。

### 垂直加速度（比力约定）

```c
float accZUp = -(fAcc[2] + GRAVITY_MSS);   // 向上加速度 = -(比力_z + g)，静置时应为 0
```

## 目录结构

```
AFC-7/
├── Common/                          # A35/M33 共用文件（权威版本）
│   ├── AFC7SharedMemMap.c/h        #   共享内存映射 & 无锁通信 API
│   └── LogSysRunSts.h              #   事件日志环形队列
├── AFCTarget/                       # M33 飞控固件工程
│   ├── CM33/                        #   CM33 FreeRTOS 项目
│   │   ├── DevLIB/                  #   设备库（AFCTask, 传感器, 通信）
│   │   ├── AlgLIB/                  #   算法库（控制律, 姿态解算）
│   │   └── Simulink/                #   Simulink 代码生成
│   └── doc/
│       └── AFC7DesignReport.md      #   AFC-7 总体设计方案文档（含M33和A35双核设计内容）
├── AFCLinuxApp/                     # A35 智能飞控程序框架
│   ├── main.c                       #   嵌入式无头主程序
│   ├── AFC7InitA35Para.c/h          #   参数加载 & M33 初始化同步
│   ├── AFC7GcsBridge.c/h            #   地面站通信桥接（唯一命令入口）
│   ├── AFC7SimuBridge.c/h           #   TSN 仿真桥接
│   ├── AFC7SwarmComm.c/h            #   集群通信
│   ├── AFC7MissionPlanner.c/h       #   任务规划 & 感知
│   ├── .vscode/                     #   编译调试脚本
│   └── Makefile                     #   交叉编译
│   └── doc/
│       └── A35DesignReport.md       # AFC-7飞控板A35侧程序设计方案文档
└── 01MyirLd257Test/TLD257HWFun/     # 已冻结的硬件测试程序
```

## 通信架构

- **双核间**：共享内存 SHM (0x812F8000, 64KB)，10个分区，无锁防撕裂信封机制
- **A35↔GCS**：ENET1 TSN 网口（确定性以太网 IEEE 802.1Qbv）
- **A35↔仿真机**：ENET1 TSN（高动态传感器数据注入 + 执行指令回传）
- **M33↔传感器**：SPI1/4(IMU), I2C3(磁力计/气压计), UART(GPS/SBus/风速计/光流)
- **M33↔执行机构**：PWM(电机/舵机), GPIO(灯带)
- **前 10 分区单帧原子快照 + 唯一 RingBuffer（与 A35 设计绝对一致）**：前 10 个分区（含传感器区）严格执行单帧原子快照——每个传感器子通道（TSHMImuChannel / TSHMBaroChannel / TSHMMagChannel / TSHMGpsChannel / TSHMAirspeedChannel）内嵌独立 TEnvelopeHeader，M33 每帧覆写最新一帧、A35 取最近一致快照。彻底删除用于凑齐分区极值的冗余大数组（旧 u8Reserved[930] 一类），仅保留结构体内部为自然对齐所设的少量硬对齐占位符，分区尺寸上限由 CheckShmPartitionSizes() 的 <= 断言承接。全系统唯一环形缓冲（SPSC RingBuffer）仅限分区 11（运行日志区，记录 OutSysRunPID 等事件驱动的非周期运行轨迹）；高频连续流（如 IMU 1000Hz）的逐帧暂存下沉到 A35 本地内存 SPSC 环形缓冲，不占用 SHM 预算。

## 工作模式

AFC-7 无显示器，所有指令由地面站通过网口/串口下发：

| 模式 | 说明 |
|------|------|
| **FLIGHT**（默认） | GCS桥接 + 集群通信 + 遥测 |
| **SIMU** | TSN仿真桥接（接收仿真传感器 / 回传执行指令） |
| **TEST** | 硬件模块检测 / 传感器标定 / 接口验证 |

## M33 启动配置加载准则（⚠️ 设计铁律，涉及跨核配置一律遵循）

M33 核上电/复位启动时的配置加载，必须走「**默认配置优先、SHM 配置覆盖**」的降级策略：

1. **先加载板级默认配置**：在读取 SHM 之前，M33 先加载一份板级默认配置（电机混控、RC 协议/反相/标校、板→体旋转等）。默认配置针对**当前这块飞控板**定制，**逻辑正确、可直接用**，仅允许精确度有偏差（如 RC 标校用恒等、电机用缺省 DShot300）。默认值应与 A35 侧 `afc7Config.json` 的缺省保持一致。
2. **SHM 有效则覆盖**：若 A35 已启动并推送配置到 SHM（`LatchFlag==LOCKED` 且数据有效），M33 用 SHM 配置覆盖默认配置。
3. **SHM 失效则用默认**：A35 未启动 / SHM 读失败 / 中间帧 → M33 保持默认配置，**不因无 SHM 而跳过初始化**，保证单核调试（无 A35）也能正常跑电机/RC。
4. **配置来源标志位 + QGC 可见**：设「配置来源」标志（默认 vs A35），随 m33Status 上行 QGC，地面站明确显示 M33 当前用的是哪份配置。
5. **换板只改默认值**：后期更换飞控板，只调板级默认配置，不改代码逻辑。

**现状与已确认的坑（2026-12-19 核实）**：

- 电机混控已走 `motorReloadFromShmIfNeeded()`（10Hz）周期兜底，A35 晚起可补上；但 `bInitMotorAllFromCfg()` 在 `g_bMotorFromShm==false` 时直接 `return false`（一个电机都不初始化），**尚未按本准则用板级默认混控初始化**，需补默认混控表。
- RC 协议/标校、板→体旋转走 `ReloadSysParamsFromShm()`，**仅在启动期读两次（间隔≈3s）**，无周期兜底 → A35 晚于 ~3s 推送时 M33 永久停在默认配置。需把 RC/旋转也纳入周期兜底重读，或统一进「配置来源标志 + 配置版本号」比对。
- 「配置来源」标志位与 QGC 显示**尚未实现**，需补。

## Cache（ICache/DCache）技术状态与使用注意事项

### 当前状态（V2.06.261025 起）

| Cache | 状态 | 使能位置 |
|-------|------|----------|
| ICache（16KB 指令缓存） | ✅ 已使能 | `main.c` 中 `HAL_ICACHE_Enable()` |
| DCache（16KB 数据缓存） | ✅ 已使能 | `main.c` 中 `AFC7_DCache_Enable()`（直接寄存器，工程 HAL 缺 `stm32mp2xx_hal_dcache.c/.h`） |

- DCache 使能后，内环 `AngularVelocityCtrlLoop` 由 ~283μs 降至 ~34μs（**8× 提速**），负载率 57%→7%，4kHz 目标周期可回迁。
- 当前 **MPU 未配置**：DDR 与共享内存(0x812F8000)默认都被标为"可缓存"。

### 后续使用注意事项（⚠️ 编程必读）

1. **DMA 缓冲区一致性（最高风险）**：DMA（HPDMA3）是独立总线主设备、**旁路 DCache**。凡 DMA 读写的 DDR 缓冲区，CPU 访问前后必须做缓存维护：
   - DMA 写 → CPU 读（如 GPS `HAL_UART_Receive_DMA` → `g_sGpsComRxBuf`）：CPU 读前 **Invalidate**（失效）。
   - CPU 写 → DMA 读（如 UART 发数）：DMA 读前 **Clean**（清洗写回）。
   - 或把 DMA 缓冲区用 MPU 标为 **Non-Cacheable**（一劳永逸，无需逐次维护）。
   - 当前唯一 DMA 使用者：`AFCGpsCom.c` 的 GPS 串口接收。

2. **共享内存 SHM(0x812F8000) 需标 Non-Cacheable**：跨核 M33↔A35 一致性要求 SHM 不可缓存，须用 MPU 显式标 Non-Cacheable（当前未标，靠 DCache 写穿"碰巧"正常，脆弱）。

3. **缺失 HAL DCache 驱动**：工程 HAL 包缺 `stm32mp2xx_hal_dcache.c/.h`、`stm32mp2xx_ll_dcache.h`（打开 `HAL_DCACHE_MODULE_ENABLED` 会编译报错）。需按地址缓存维护时，直接操作 DCache 命令寄存器：`CMDRSADDRR`(起始地址) + `CMDREADDRR`(结束地址) + `CR.CACHECMD`(失效/清洗/清洗+失效) + `CR.STARTCMD`(启动命令)，等 `SR.BUSYCMDF` 清零。

4. **片上 SRAM2 迁移已证伪**：SRAM2(0x0A060000) 是取指别名（`SRAMS_FETCH_BASE_NS`），数据写"一次后锁死"+慢(429 周期/次)，**不能**当快速数据区用（详见设计报告 §6.3.3(五) 与 §6.3.7）。

## 命名规范
本项目所有新代码必须遵循以下命名规则：
- **常规命名（文件名、变量名、结构体名等）**：使用匈牙利命名前缀 + 驼峰法，**不要使用下划线**。对于专有名词或缩写，如果它是整个名称的一部分，则全大写；否则仅首字母大写。
  - 示例：`getUserProfile`, `parseHTMLString`, `HttpClient`

- **伪指令变量名**：全部使用大写字母，单词间用下划线连接。
  - 示例：`SHM_BASE_ADDR`, `MAX_BUFFER_SIZE`

## 观测/测试基础设施规则（正确性与时间指标）

调试观测/测试变量遵循以下固定规则（勿再重复询问）：

1. **每个域只有一个观测数组，索引用 enum，末尾 `*_COUNT` = 数组大小**：
   - 正确性观测：`volatile uint32_t obs_corr[OBS_IDX_COUNT]`，索引 enum `EObsIdx_t`（`CM33/DevLIB/Inc/AFCTestCorrectObs.h`）。
   - 时间指标：`volatile FuncPerf_t perf_stats[PERF_IDX_COUNT]`，索引 enum `EPerfIdx_t`（`CM33/DevLIB/Inc/AFCTestTimePerformance.h`）。

2. **新增观察点/被测函数**：只在对应 enum 的 `*_COUNT` 之前追加一行（带物理含义 + 期望值注释），数组自动扩容。**禁止新增第二个观测数组**（如 obs_health 之类）。

3. **只传递判据、不另加测试处理**：测试观察只「传递」飞行程序里**本身已经在算**的、能判定正确性的变量（如仲裁的 gyroDivSq/accDivSq 分歧度量、选源 selectedSource、故障/稳定计数 faultCount/stableCount），或做简单的标记/计数。**不要为测试另起炉灶做附加处理**（如另算一套 EMA 均值/方差）。运行结束后把观测值交给 AI 大模型离线判断正确性。

4. **门控宏**：正确性 `AFC7_DIAG_CORRECTNESS_OBS`（AFCTestCorrectObs.h）；时间三宏 `ICM42688/ICM20602/ARBITRATE_ETC_TEST_TIME_STUB`（AFCTestTimePerformance.h）。注释掉对应宏 = 整体零足迹。

## 设计报告版本管控要求
设计报告中的内容需要随着每次程序的更改而更新，特别是大的调整必须更新设计报告，报告名称为doc/AFC7DesignReport.md。每次更新文档内容后注意更改文件头部的版本号及其版本说明：
- **日   期：** 更改为更新时日期
- **版本号命名规则**： 诸如“文档版本：V2.01.260818"：
  - 主版本号（如 `2`）：从 1 开始，由开发人员手动管理，AI 不得更改；
  - 次版本号（如 `01`）：从 1 开始，**上一个次版本经 git 提交「锁死」后，后续改动（哪怕尚未提交）都用下一个次版本**（01→02→…，每跳对应一个已提交的架构阶段）；**同一未提交次版本内的日常改动只更新 yymmdd 日期、不再 +1**（例：V2.07.261223 已提交后，其后 V2.08.261227/V2.08.261230 都属次版本 08）；
  - 日期版本号（如 `260818`）：yymmdd 6 位（年后2位+月2位+日2位）；同一日多次更新追加 2 位同日序号 `yymmddNN`（如 261205、26120501、26120502）；
  - 后缀（可选）：`M`=仅改 M33、`A`=仅改 A35、`F`=里程碑/功能到位、`E`=存在故障未验收（如 V2.07.261204F）；
  - **未提交版本的归并（关键）**：未单独 git 备份、但又更新了程序和报告的版本，其版本说明用 `(n)` 顺序序号导引 + 缩进段落，**每条顶格版本下挂它自己独立的缩进组 (1)~(N)**（顶格 = 该组备份点，其说明末尾注明「下方 (1)~(n) 为各时间点修改、未单独 git 备份、统一归入本版」）；`(1)`=该组最新、序号越大越早；**新增顶格版本时，只把之前那条未提交的顶格降为新顶格下的 (1)，旧顶格下已归并的 (1)~(N) 保持原序号、不得重排**；
  - **顶格 vs 缩进**：变更记录里**顶格** = 有 git 备份的版本（或最新待备份的版本）；**缩进 + `(1)/(2)/…`** = 无独立 git 备份的时间点，**归入紧邻其上方的那条顶格版本**（每条顶格下是独立的 (1)~(N) 组）。切勿把顶格版本退回/删除，也不要把缩进时间点改回顶格、更不要跨顶格重排缩进组。
- **版本变更记录**： 需要说明清楚本版本为什么要改，新增或修改了哪些内容等？