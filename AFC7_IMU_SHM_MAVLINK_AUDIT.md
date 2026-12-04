# AFC-7 IMU 数据链路专项审计报告

> **审计对象**：M33 → SHM → A35 → MAVLink → QGC 的 IMU 数据链路
> **核心问题**：QGC 中 `ARB_ACC_Z` 数值几乎不随飞控板姿态变化，而 M33 端 `s_arbitratedImu.fAcc[2]` 明显变化
> **审计日期**：2026-10-19
> **审计性质**：只读静态审计（未修改任何业务代码）

---

## 0. 一句话结论（先给答案）

静态源码审计下，**M33 采样→仲裁→SHM 写入** 与 **A35 SHM 读取→NAMED_VALUE_FLOAT 发布** 两段各自逻辑均正确，且两核共用同一份 `Common/` 头文件、两侧二进制均为 2026-10-19 当天重新编译。**因此在"两侧部署二进制确与源码一致、且共享同一物理 DDR 地址"这一前提成立时，链路本身找不到必然导致该故障的代码缺陷。**

故障最可能落在"**运行时/部署态**"而非"源码逻辑"上，前三候选为：

1. **部署的 M33 固件与 A35 二进制存在 SHM 布局错位（8 字节偏移）**——根因是 `Common/AFCSHMPartition.h` 的**未提交修改**把分区 1 从 32B 改成 40B，导致 `m33MonitorPart` 整体后移 8 字节。若板上一侧是改前编译、一侧是改后编译，`sArbitratedImu.data.fAcc[2]` 的绝对偏移相差 8 字节（`0x812F8214` vs `0x812F821C`）。
2. **跨核缓存一致性问题**（M33 `DCACHE` 关闭 → 直写 DDR；A35 `mmap /dev/mem` 的缓存属性需运行时确认）。
3. **A35 部署二进制过期 / 存在重复 A35 进程**（A35 程序为手工 `scp`+直接运行，非 systemd 服务，`killall` 漏杀或未重新 `scp` 时会上报旧值）。

> 上述三条中，**第 1 条与"旧版 V2.04.261002ME 能正常显示、现在不能"的回归现象最吻合**，且与用户描述的"回退 V2.04.241002 + V2.05ME 快照覆盖 + 大量手工修改"的版本混用史直接相关。

---

## 1. 端到端数据流图（Mermaid）

```mermaid
flowchart TD
    subgraph M33[Cortex-M33 裸机 (TIM12 2kHz 中断)]
        A1["ICM42688 (2kHz)<br/>ICM42688_ReadData()"] --> A2["SPI BurstRead()<br/>ICM42688.c:547"]
        B1["ICM20602 (1kHz, 每2周期读一次)<br/>ICM20602_ReadData()"] --> B2["SPI BurstRead()<br/>ICM20602.c:619"]
        A2 --> A3["UnpackRaw_Fast()<br/>ICM42688.c:389 坐标变换+取反"]
        B2 --> B3["UnpackRaw_Fast()<br/>ICM20602.c:431"]
        A3 --> A4["ConvertRawToFiltered()<br/>ICM42688.c:408<br/>(MemsLowPassFilter PT2)"]
        B3 --> B4["ConvertRawToFiltered()<br/>ICM20602.c:451"]
        A4 --> A5["ICM42688_GetLastData()<br/>返回 s_lastImu"]
        B4 --> B5["ICM20602_GetLastData()<br/>返回 s_lastImu"]
        A5 --> C["AngularVelocityCtrlLoop()<br/>AFCTask.c:639"]
        B5 --> C
        C --> D["MemsDataArbitrate()<br/>MemsImuPro.c:158<br/>→ s_arbitratedImu.fAcc[2]"]
        D --> E{"case 2U 分时写<br/>AFCTask.c:718"}
        E -->|"arbResult!=HOLD"| F["SHMWriteData(sArbitratedImu.data)<br/>AFCTask.c:720"]
    end

    F --> G["gp_AFC7ShmMap<br/>0x812F8000 (DDR)<br/>m33MonitorPart.imuPacket.sArbitratedImu.data<br/>偏移 512, fAcc[2] 偏移 540"]

    subgraph A35[Cortex-A35 Linux aarch64]
        G --> H["g_pShmBase<br/>mmap /dev/mem O_SYNC<br/>AFC7SharedMemMap.c:110"]
        H --> I["FetchM33Monitor()<br/>AFC7SystemManager.cpp:732"]
        I --> J["getImuDataByShm()<br/>AFC7SystemManager.cpp:711<br/>SHMReadData()"]
        J --> K["PublishTelemetryOnce()<br/>AFC7SystemManager.cpp:1268<br/>(50Hz, kTelemetryPeriodMs=20)"]
        K --> L["PublishNamedValueFloat('ARB_ACC_Z', fAcc[2])<br/>AFC7SystemManager.cpp:776"]
        L --> M["MavlinkDirectServer::send_message()<br/>NAMED_VALUE_FLOAT msg 251"]
    end

    M --> N["MAVLink UDP:14550"]
    N --> O["QGC MAVLink Inspector<br/>ARB_ACC_Z"]
```

---

## 2. 实际函数调用链与源码位置（逐环核实）

| # | 环节 | 函数 | 文件:行号 | 核实结论 |
|---|------|------|-----------|----------|
| 1 | 42688 采样 | `ICM42688_ReadData()` | `AFCTarget/CM33/DevLIB/Src/ICM42688.c:536` | 每 TIM12 周期读一次 |
| 2 | 42688 SPI 突发读 | `ICM42688_BurstRead()` | `ICM42688.c:175` | 失败返回 false，不解析旧缓冲 |
| 3 | 42688 解包 | `ICM42688_UnpackRaw_Fast()` | `ICM42688.c:389` | 字节偏移 4/2/6 + 取反 |
| 4 | 42688 物理量+滤波 | `ICM42688_ConvertRawToFiltered()` | `ICM42688.c:408` | `*Scale`，`MemsLowPassFilter` |
| 5 | 42688 取结果 | `ICM42688_GetLastData()` | `ICM42688.c:604` | 返回 `&s_lastImu` |
| 6 | 20602 采样 | `ICM20602_ReadData()` | `ICM20602.c:605` | 每 2 周期读一次（phase 交替） |
| 7 | 20602 解包 | `ICM20602_UnpackRaw_Fast()` | `ICM20602.c:431` | 字节偏移 2/0/4 + 取反 |
| 8 | 20602 物理量+滤波 | `ICM20602_ConvertRawToFiltered()` | `ICM20602.c:451` | 同 42688 |
| 9 | 20602 取结果 | `ICM20602_GetLastData()` | `ICM20602.c:684` | 返回 `&s_lastImu` |
| 10 | 内环控制 | `AngularVelocityCtrlLoop()` | `AFCTask.c:639` | TIM12 2kHz 中断 |
| 11 | 双余度仲裁 | `MemsDataArbitrate()` | `MemsImuPro.c:158` | 融合/主/备/HOLD |
| 12 | 分时写 SHM | `SHMWriteData()` case 2U | `AFCTask.c:718-722` | 500Hz 理论更新 |
| 13 | 无锁写原语 | `SHMWriteData()` | `Common/AFCSHMTransfer.h:60` | LatchFlag 协议 |
| 14 | A35 映射 | `AFC7SharedMemMap_Init()` | `AFCLinuxApp/AFC7SharedMemMap.c:99` | mmap `/dev/mem` O_SYNC |
| 15 | 读仲裁 IMU | `FetchM33Monitor()` | `AFC7SystemManager.cpp:732` | 定位 `sArbitratedImu.data` |
| 16 | 无锁读原语 | `SHMReadData()` | `Common/AFCSHMTransfer.h:78` | LatchFlag 协议 |
| 17 | 单次遥测 | `PublishTelemetryOnce()` | `AFC7SystemManager.cpp:1268` | 50Hz 循环 |
| 18 | 命名值发布 | `PublishNamedValueFloat()` | `AFC7SystemManager.cpp:776` | msg 251 |

---

## 3. 关键环节逐项核查

### A. M33 数据生成与处理

**A.1 BurstRead / ReadData 有效性**
- `ICM42688_ReadData()`（`ICM42688.c:536-584`）：BurstRead 失败立即返回 false，不解析旧缓冲；成功后打时标 `GetM33StampTimeUs()`，解包一次，滤波，`s_hasICM42688ValidSample=true`，最后 `PushRawToShm_Fast` 把**原始计数**写入分区 3。
- `ICM20602_ReadData()`（`ICM20602.c:605+`）：结构一致，配置 1kHz（`smplrtDiv=0`，`ICM20602.c:93`）。
- `GetLastData()`：`ICM42688.c:604` 在 `!g_bUsedOfICM42688 || !s_hasValidSample` 时返回 NULL，否则返回 `&s_lastImu`。**`s_lastImu` 是静态缓冲，未读 SPI 的周期返回上次有效数据**（与 20602 1kHz 分频兼容）。

**A.2 1kHz 分频与仲裁时间戳兼容性**
- `AFCTask.c:641, 675-683`：`s_imu20602Phase` 0/1 交替，仅 phase==0 时读 20602，phase==1 用 `GetLastData()` 返回的上一帧。`pImu2` 恒非 NULL（只要有历史有效样本）。
- `MemsDataArbitrate` 用 `u64TimeSampleUs` 取 `max(imu1, imu2)`（`MemsImuPro.c:259`）。1kHz 与 2kHz 混频在时间戳上无越界，**兼容性成立**。

**A.3 滤波初始化**
- `AFCTask.c:453`：`MemsLowPassFilterInit(MEMS_FILTER_TYPE_PT2, 4000.0f, 50.0f)`。**注意：注释仍写 4000Hz，但实际 TIM12 为 2kHz**。滤波系数按 4000Hz 采样率计算，实际 2kHz 下截止频率减半（~25Hz），会引入约 2× 的相位/幅度差异，但**不会造成"几乎不变"**，仅影响动态响应带宽。

**A.4 仲裁输出完整性**
- `MemsDataArbitrate()`（`MemsImuPro.c:158-269`）：三个分支（仅主/仅备/双路融合或分歧择优）都完整写 `fGyro[3]/fAcc[3]/fTemp/u64TimeSampleUs`，无成员漏赋值。融合分支 `fused.u64TimeSampleUs = max(...)` 已正确回填。
- `AlignedImu_t` 字段顺序与 `TImuData` 不同（time 在末尾），但 `MemsLoadAlignedImu/MemsStoreAlignedImu` **逐字段 memcpy**，顺序无关，**无 ABI 隐患**。

**A.5 进入 SHMWriteData 的源数据**
- `AFCTask.c:720-721`：`SHMWriteData(&...sArbitratedImu.data, &s_arbitratedImu, sizeof(TImuData), s_arbitratedImu.u64TimeSampleUs)`。**源即用户断点观察的 `s_arbitratedImu`，一致**。

### B. SHM 结构体与 ABI 一致性（最高优先级）

**B.1 单一权威头文件**
- 全工程仅存在一份 `Common/AFCSHMPartition.h`（`find` 已确认，`AFCTarget/tmp/` 下只有 `.c`/`.h` 副本、无 `.h` 分区头）。
- M33 include 路径：`AFCTarget/CM33/CMakeLists.txt` 的 `target_include_directories(... ${CMAKE_CURRENT_SOURCE_DIR}/../../Common)` → 指向顶层 `Common/`。
- A35 include 路径：`AFCLinuxApp/CMakeLists.txt` 的 `COMMON_DIR = ../Common`。
- **两核编译的是同一份 `Common/AFCSHMPartition.h`、`AFCSHMTypes.h`、`AFCSHMTransfer.h`。**

**B.2 关键结构尺寸（源码推导）**

| 结构 | 尺寸 | 依据 |
|------|------|------|
| `TEnvelopeHeader` | 16B | `8+4+2+2` packed |
| `TImuData` | 36B | `8+12+12+4` packed |
| `TSHMImuFilteredChannel` | 56B | `16+36+4` |
| `TSHMImuPacket` | 200B | `56×3+32` |
| `TSHMM33MonitorPartition` | 320B | `200+120` |
| `TSHMSystemStatePartition` | **40B（改前 32B）** | `16+24` |
| `TAFC7SharedMemMap` | **21928B** | 见下求和 |

**B.3 `sArbitratedImu.data.fAcc[2]` 绝对字节偏移（本次审计核心数值）**

```
TAFC7SharedMemMap 布局（改后/工作区版本）：
  sysStatePart     offset 0       (40B)
  m33StatusPart    offset 40      (64B)
  sensPart         offset 104     (280B)
  m33MonitorPart   offset 384     (320B)
    └ imuPacket   offset 384     (200B)
      ├ sICM42688Filtered  offset 384  (56B)
      ├ sICM20602Filtered  offset 440  (56B)
      ├ sArbitratedImu     offset 496  (56B)
      │   ├ header         offset 496  (16B)
      │   └ data           offset 512  (36B)
      │       ├ u64TimeSampleUs 512
      │       ├ fGyro[0..2]     520..532
      │       ├ fAcc[0]         532
      │       ├ fAcc[1]         536
      │       ├ fAcc[2]         540   ← 0x812F8000 + 540 = 0x812F821C
      │       └ fTemp          544
      └ sImuHealth        offset 552  (32B)
```

**B.4 ⚠️ 未提交修改导致的 8 字节偏移风险（本次最重要发现）**

`git diff Common/AFCSHMPartition.h` 显示**工作区相对最后一次提交**做了未提交修改：

```diff
- 分区1 = header(16) + sysState(12) + alignPad8[4] = 32B
+ 分区1 = header(16) + payload(sysState12B + sysParams8B + pad4) = 40B
```

分区 1 从 32B→40B，**使分区 2~11 全部后移 8 字节**：

| 位置 | 改前偏移 | 改后偏移 |
|------|---------|---------|
| `m33MonitorPart` | 376 | 384 |
| `sArbitratedImu.data` | 504 | 512 |
| `sArbitratedImu.data.fAcc[2]` | 532 (`0x812F8214`) | 540 (`0x812F821C`) |

> 若板上一侧（M33 或 A35）是用**改前**头文件编译、另一侧用**改后**编译，则 A35 读到的 `fAcc[2]` 位置与 M33 写入位置相差 8 字节，读取的是错位的字段混叠数据。

**B.5 编译器/ABI 差异核查**

| 项 | M33 | A35 | 结论 |
|----|-----|-----|------|
| 架构 | ARMv8-M (Cortex-M33) | AArch64 (Cortex-A35) | 均 little-endian |
| 编译器 | `arm-none-eabi-gcc` | `aarch64-ostl-linux-gcc` | 均 GCC |
| float | IEEE754 单精度 hard | IEEE754 单精度 | 一致 |
| double | 8B | 8B | 一致 |
| uint64_t | 8B | 8B | 一致 |
| 对齐 | 全 packed | 全 packed | 一致 |
| 二进制 | ELF32 (已确认) | ELF64 aarch64 (已确认) | 一致预期 |

- 所有结构体 `__attribute__((packed))`，尺寸/偏移由 `AFCSHMPartition.h` 的 `AFC_STATIC_ASSERT` 编译期锁死。**只要两侧用同一头文件，ABI 一致**。
- `sArbitratedImu.data`（offset 512）8 字节对齐；`fAcc[2]`（offset 540）4 字节对齐，`float` 访问合法，**不会触发 AArch64 非对齐 SIGBUS**。

**B.6 需要两核分别运行的 ABI 检查程序（见 §8）**

### C. SHM 读写协议与内存一致性

**C.1 协议一致性**
- `SHMWriteData`（`AFCSHMTransfer.h:60`）与 `SHMReadData`（`:78`）**都通过 `(uint8_t*)pPayloadAddr - sizeof(TEnvelopeHeader)` 反向定位帧头**，无固定帧头字节数硬编码，**寻址方式一致**。
- LatchFlag 语义：写前 OPEN、写后 LOCKED；读仅当 LOCKED 才拷贝，读后复位 OPEN。**单写者单读者模型成立**（`sArbitratedImu` 仅 `AFCTask.c:720` 一处写入，已 grep 确认无第二写者）。

**C.2 潜在撕裂（数据撕裂）风险**
- `SharedMemCopy32`（`:25`）按 4 字节字搬运，`TImuData` 36B = 9 字，无多余字节。
- **理论上存在**：A35 在 `LatchFlag==LOCKED` 后开始拷贝 payload 的过程中，M33 恰好进入下一次写（先 OPEN 再覆盖），导致 payload 半新半旧。但 A35 读周期 20ms、单次拷贝微秒级，M33 写周期 2ms，**碰撞窗口极小，不构成"几乎不变"**。

**C.3 内存屏障与 volatile**
- M33：`SHM_BARRIER()` = `__DSB()`（`AFCSHMTransfer.h:11-16`，`__linux__`/`__ARM_ARCH_8A__` 未定义走 CMSIS 分支）。
- A35：`SHM_BARRIER()` = `__sync_synchronize()`。
- `gp_AFC7ShmMap`/`g_pShmBase` 均 `volatile` 指向，编译器不消除访问。
- **这些是编译屏障 + 部分 CPU 屏障，不包含任何数据缓存清理/失效**（见 C.5）。

**C.4 M33 MPU / 缓存（关键证据）**
- `AFCTarget/CM33/Core/Src/main.c:116-122`：
  ```c
  // AFC7_MPU_Cache_Config();   ← 被注释掉！
  HAL_ICACHE_Enable();          // 仅开指令缓存
  ```
- `AFC7_MPU_Cache_Config()`（`main.c:204-257`）本意是：区域 0 = DDR 256MB Normal 可缓存（WBWA），区域 1 = 跨核共享内存 0x812F8000 → Device 不可缓存，`IsShareable=OUTER_SHAREABLE`。**该函数被注释后：MPU 不配置、DCACHE 不使能**。
- 结论：**M33 侧 DCACHE 关闭 → 写 DDR 为直写（uncached）**，跨核写一致性本身是"安全"方向（写直达内存）。

**C.5 A35 mmap 缓存属性**
- `AFC7SharedMemMap.c:104-111`：`open("/dev/mem", O_RDWR|O_SYNC)` + `mmap(..., MAP_SHARED, offset=0x812F8000)`。
- 内核侧：arm64 `phys_mem_access_prot()` 对 `pfn_valid`（DDR 属系统 RAM）且 `O_SYNC` 置位时返回 `pgprot_writecombine`（**Normal-NonCacheable，未缓存**）。
- 结论：**`O_SYNC` 使 A35 映射为未缓存内存，读直达 DDR**。据此**缓存一致性不是首要嫌疑**，但该推断依赖实际内核 `phys_mem_access_prot` 实现，须 P3 实机字节对比最终确认。

**C.6 资源表重叠（次要隐患，不影响分区4）**
- `stm32mp2xx_DDR_m33_ns.ld:50`：`.resource_table` 段置于 `>VIRTIO_SHMEM`（0x812F8000 起始）。
- `resource_table` 结构约百字节，**与分区 1/2 重叠**（0~104B 区间），但**不触及分区 4**（offset 384+）。对 `ARB_ACC_Z` 无直接影响；对分区 1/2（系统参数/M33 状态）存在潜在互相踩踏风险，建议后续排期修。

### D. A35 读取与 MAVLink 发布

- `FetchM33Monitor()`（`AFC7SystemManager.cpp:732`）→ `getImuDataByShm()`（`:711`）→ `SHMReadData()`，数据源字段 `m33MonitorPart.imuPacket.sArbitratedImu.data`，与 M33 写入字段**完全同名同路径**。
- `PublishTelemetryOnce()`（`:1268`）：`kTelemetryPeriodMs = 20`（`:88`，注释误写 1Hz，实为 **50Hz**）。每周期 `FetchM33Monitor(arbImu)`，成功则 `PublishNamedValueFloat("ARB_ACC_Z", arbImu.fAcc[2])`。
- `PublishNamedValueFloat()`（`:776`）：`NAMED_VALUE_FLOAT` 字段 `{time_boot_ms, name, value}`，`name`="ARB_ACC_Z"（≤9 字符合法），`value`=`arbImu.fAcc[2]`。`MavlinkDirectServer::send_message` 走 `libmavsdk.a`（已确认存在，非桩）。
- **数据源无误**：最终发布的 `fAcc[2]` 确来自本次 `SHMReadData` 返回的 `TImuData`（`getImuDataByShm` 用局部临时 `imuData` 接住再 `out = imuData`，非旧变量/错误通道/静态缓存）。
- 读取失败（LatchFlag 未 LOCKED）时 `FetchM33Monitor` 返回 false，本帧**跳过发布**（不发送旧值）。

### E. 版本回退与混合版本

- 提交历史 `V2.04.261002ME` 相关提交存在（`6b82a8bd`/`cf9fb29f`/`912c32c0`），但**未发现以 "V2.04.261002ME" 命名的独立快照压缩包**；用户所述快照为外部文件，本仓库内无法逐文件对比其内容（**历史版本比较未完成，如实声明**）。
- 仓库内可确认的版本漂移证据：
  1. `Common/AFCSHMPartition.h`、`AFCSHMTypes.h` 有**未提交修改**（分区 1 重构 + 健康字字段拆分 + 标定参数重构），直接改变 ABI。
  2. `AFCTarget/tmp/`（未跟踪目录）存在 `AFCSHMPartition.c(V7.03.261002)`、`AFCSHMComm.h`、`AFCTask.c`、`MemsImuPro.c`、`ICM*.c` 等**迁移中的新旧混放文件**，其中 `AFCSHMPartition.c` 显示"50Hz 测试心跳已废止、改由 Task_AFCSimulinkModelScheduler 推入"的注释，与 `DevLIB/` 当前版本(V7.02.260903，仍保留测试心跳)不一致——**印证 M33 侧存在两套并发演进的代码**。
  3. `AFCTarget/m33MonitorPar`（0 字节空文件）为迁移残留。

---

## 4. 发现的问题清单与证据

| 严重度 | 问题 | 证据 | 是否直接导致本故障 |
|--------|------|------|--------------------|
| 🔴 P0 | `Common/AFCSHMPartition.h` 分区 1 未提交修改，ABI 整体后移 8B，若两侧编译版本不同步 → `sArbitratedImu` 错位 | `git diff Common/AFCSHMPartition.h` | **是（首要嫌疑）** |
| 🔴 P0 | M33 `AFC7_MPU_Cache_Config()` 被注释，MPU/DCACHE 均未配置，跨核缓存属性失控 | `main.c:120` | 可能（与候选 2 关联） |
| 🟠 P1 | M33 滤波初始化仍按 4000Hz 采样率，实际 2kHz | `AFCTask.c:453` | 否（仅影响带宽/相位） |
| 🟠 P1 | `.resource_table` 与 AFC7 SHM 分区 1/2 重叠 | `stm32mp2xx_DDR_m33_ns.ld:50` | 否（不触及分区 4，但为潜伏踩踏） |
| 🟠 P1 | A35 遥测注释写 1Hz，实际 50Hz（`kTelemetryPeriodMs=20`） | `AFC7SystemManager.cpp:88` | 否（文档失真） |
| 🟡 P2 | A35 程序为手工运行非服务，存在重复进程/旧二进制风险 | `.vscode/tasks.json:22,29` | 可能（候选 3） |
| 🟡 P2 | `-Wno-address-of-packed-member` 屏蔽了 packed 成员取址告警 | `tasks.json:29` | 否（当前偏移已对齐） |
| 🟡 P2 | `AFCTarget/tmp/` 新旧代码混放，存在编译选错文件风险 | 目录内容 diff | 间接 |

---

## 5. 根因候选（按可能性排序）

> 前提回顾：M33 `fAcc[2]` 变化（用户断点实测）、A35 `ARB_ACC_Z` 几乎不变、QGC 能识别该变量（说明 `SHMReadData` 至少曾成功返回 true）。

### 候选 1（最高）：部署侧 SHM 布局错位（8 字节）
- **机理**：`m33MonitorPart` 偏移在改前/改后相差 8B。若板上 M33 固件为改前编译、A35 为改后编译（或反之），A35 的 `sArbitratedImu.data` 定位比 M33 写入位置偏移 8B，`fAcc[2]` 读到的是 `fGyro[2]/fAcc[0]` 等错位字段混叠，或帧头 `LatchFlag` 偶发误命中。
- **与现象契合点**：① 版本混用史明确；② 旧版能正常显示、现在不能的回归；③ 若 `LatchFlag` 错位偶发命中 `0xA5DA`，A35 会间歇读到一个"几乎不变"的错位值，QGC 仍能识别变量名。
- **证伪/证实**：P1+P2（M33 侧字节）与 P3（A35 侧字节）比对，重点比对 `0x812F8214` vs `0x812F821C`。

### 候选 2（次高）：跨核缓存一致性
- **机理**：M33 DCACHE 关闭（直写），若 A35 实际 mmap 为可缓存（尽管 `O_SYNC` 理论上给出写合并/未缓存），A35 会长期命中陈旧 cacheline，`fAcc[2]` 冻结。
- **与现象契合点**：与 `main.c` 注释 MPU 的改动时间吻合（"V2.05ME 迁移"前后）。
- **证伪/证实**：P3 读原始字节，若 A35 侧字节长期不变而 M33 侧在变，则坐实缓存问题。

### 候选 3：A35 部署二进制过期 / 重复进程
- **机理**：板上 `~/AFCLinuxApp` 未随 `build/AFCLinuxApp` 重新 `scp`；或 gdbserver/手工启动的旧进程未被 `killall` 杀掉，旧进程持续上报旧数据。
- **证伪/证实**：板端 `md5sum ~/AFCLinuxApp` 与本地比对；`ps -ef | grep AFCLinuxApp` 查重复实例。

### 候选 4（较低）：仲裁长期 HOLD/仅单路，`fAcc[2]` 本身漂移
- 已基本排除：用户断点确认 `arbResult != MEMS_ARB_HOLD` 且 `fAcc[2]` 变化。仅作为残余可能列示。

---

## 6. P1~P7 诊断点与相邻不一致的含义

> 原则：**不在 TIM12 2kHz 中断内做 printf/文件/动态内存**，只用静态 `volatile` 数组 `obs[N]` 低频快照（遵循仓库既有 [[debug-obs-vars-as-array]] 约定）。

| 观察点 | 位置（建议插入点） | 内容 |
|--------|---------------------|------|
| **P1** | `AFCTask.c:720`（case 2U 内，`SHMWriteData` 前） | `obs[0]=s_arbitratedImu.fAcc[2]` 的位模式；`obs[1]=s_arbitratedImu.u64TimeSampleUs` 低 32 位 |
| **P2** | `AFCTask.c:720` 后（或直接读 `&gp_AFC7ShmMap->...sArbitratedImu.data`） | 写后立即回读 `obs[2]=gp_AFC7ShmMap->m33MonitorPart.imuPacket.sArbitratedImu.data.fAcc[2]`、`obs[3]=header.FrameSeq`、`obs[4]=header.LatchFlag` |
| **P3** | A35 `AFC7SharedMemMap.c` 或独立探针 | `uint32_t` 直读 `g_pShmBase` 偏移 540 处 4 字节、偏移 504(LatchFlag)、512(StampTimeUs 低32) |
| **P4** | `getImuDataByShm()` 成功后（`AFC7SystemManager.cpp:723`） | `obs` 记 `out.fAcc[2]`、`hdr.FrameSeq`、`hdr.StampTimeUs` |
| **P5** | `PublishTelemetryOnce()` 内 `FetchM33Monitor` 之后（`:1381`） | 记 `arbImu.fAcc[2]` |
| **P6** | `PublishNamedValueFloat()` 入口（`:776`） | 记 `value` 位模式 |
| **P7** | QGC 侧 / MAVLink 抓包 | 实际 `NAMED_VALUE_FLOAT` 的 `value` 字段字节 |

**相邻不一致 → 含义**：

| 相邻观察点不一致 | 结论指向 |
|------------------|----------|
| P1 变化，P2 不变/错位 | M33 写入地址或 `SHMWriteData` 定位错误（帧头反向寻址问题） |
| P2 正确，P3 不变 | A35 映射到**不同物理地址**，或 **A35 缓存陈旧**（跨核一致性） |
| P3 变化，P4 不变/错字段 | A35 解包字段偏移错误（ABI 8B 错位实锤） |
| P4 正确，P5 错误 | `FetchM33Monitor` 输出或 `arbImu` 局部变量被覆盖 |
| P5 正确，P6 错误 | `PublishNamedValueFloat` 传参/序列化问题 |
| P6 正确，P7 错误 | `MavlinkDirectServer` 打包（大端/字段名）问题 |
| P7 正确但 QGC 不更新 | QGC 端刷新/曲线缓存问题（最不可能，但需排除） |

**最小决定性测试**：只做 P2↔P3 对比。若 M33 侧 `obs[2]` 变而 A35 侧 P3 字节不变 → 锁定"跨核地址/缓存"；若 P3 字节跟着变 → 问题在 A35 解包/发布侧。

---

## 7. 推荐最小修复方案（待确认后实施）

> 本轮不实施；以下为方案，需用户确认。

**方案 A（若 P2↔P3 证实 8B 错位）**
1. 统一两侧编译基线：确认板端 M33 `/lib/firmware/AFCTarget.elf` 与 A35 `~/AFCLinuxApp` **均由当前工作区 `Common/` 重新编译并部署**。
2. 将 `Common/AFCSHMPartition.h` 的未提交修改**正式提交**，作为两侧唯一契约基线（配合 `AFC_STATIC_ASSERT` 已可编译期锁死）。

**方案 B（若 P3 证实缓存陈旧）**
- 最小改法（不动实时行为）：A35 侧 `mmap` 增加显式未缓存语义（在已 `O_SYNC` 基础上核对内核 `phys_mem_access_prot`；必要时用 `MAP_SHARED_VALIDATE`/`madvise`/`cacheflush`），或 M33 侧恢复 `AFC7_MPU_Cache_Config()`（把 0x812F8000 配为 Device/非缓存、OUTER_SHAREABLE）后再使能 DCACHE——**恢复 DCACHE 亦是已记录 P0**（[[m33-dcache-disabled]]）。

**方案 C（若证实旧二进制/重复进程）**
- 部署脚本固化：`scp` 后校验 `md5sum`；启动前 `pkill -9 AFCLinuxApp` 并确认无残留；改用 systemd 服务单实例运行。

**注意**：任何 `Common/` 公共结构、SHM 协议或内存布局改动，须同时重编 M33 与 A35 两侧并重部署，否则会再制造 8B 类错位。

---

## 8. ABI 检查程序（供两核分别编译运行）

以下为独立工具，**不修改业务代码**，需用户确认后加入。

```c
/* ABI_Check.c —— 两核通用，编译后分别运行，比对输出一致 */
#include <stdio.h>
#include <stddef.h>
#include <stdint.h>
#include "AFCSHMPartition.h"   /* 指向各自工程实际 include 的 Common */

#define P(name, field) \
    printf("%-28s off=%-4u size=%-4u\n", #name "." #field, \
           (unsigned)offsetof(name, field), (unsigned)sizeof(((name*)0)->field))

int main(void) {
    printf("sizeof(TEnvelopeHeader)   = %u\n", (unsigned)sizeof(TEnvelopeHeader));
    printf("sizeof(TImuData)          = %u\n", (unsigned)sizeof(TImuData));
    printf("sizeof(TSHMImuFilteredChannel)=%u\n", (unsigned)sizeof(TSHMImuFilteredChannel));
    printf("sizeof(TSHMImuPacket)     = %u\n", (unsigned)sizeof(TSHMImuPacket));
    printf("sizeof(TSHMM33MonitorPartition)=%u\n", (unsigned)sizeof(TSHMM33MonitorPartition));
    printf("sizeof(TAFC7SharedMemMap) = %u\n", (unsigned)sizeof(TAFC7SharedMemMap));

    P(TAFC7SharedMemMap, m33MonitorPart);
    P(TSHMM33MonitorPartition, imuPacket);
    P(TSHMImuPacket, sArbitratedImu);
    P(TSHMImuFilteredChannel, data);
    P(TImuData, fAcc);
    /* fAcc[2] 精确偏移 = offsetof(TImuData,fAcc) + 2*sizeof(float) */

    /* 关键断言：偏移必须为 540 */
    uintptr_t off = offsetof(TAFC7SharedMemMap, m33MonitorPart)
                  + offsetof(TSHMM33MonitorPartition, imuPacket)
                  + offsetof(TSHMImuPacket, sArbitratedImu)
                  + offsetof(TSHMImuFilteredChannel, data)
                  + offsetof(TImuData, fAcc) + 2*sizeof(float);
    printf("== sArbitratedImu.data.fAcc[2] absolute offset = %u (expect 540) ==\n",
           (unsigned)off);
    return (off == 540U) ? 0 : 1;
}
```

**预期结果**：两核输出完全一致，且 `absolute offset == 540`。任何一侧输出 `≠540` 即证明该侧用的头文件与当前 `Common/` 不一致（8B 错位的直接证据）。

---

## 9. 实时性影响与回归测试项

**方案 A/B 的实时性影响**
- 方案 A（纯重编译重部署）：零实时影响。
- 方案 B（恢复 MPU+DCACHE）：若正确把 0x812F8000 配为 Device/非缓存并 OUTER_SHAREABLE，恢复 DCACHE 会**大幅缩短内环耗时**（已记录从 ~263μs 回落），为正向收益；但**必须**保证 SHM 区属性为不可缓存，否则反而引入 M33 写缓存→A35 读旧值的新故障。

**回归测试**
1. 平放 → ARB_ACC_Z ≈ -9.8；Y 轴向下静置 → ≈0（QGC Inspector 跟随）。
2. 同时观察 `ARB_ACC_Z`、姿态角速度、`ARB_ACC_X/Y` 是否同步跟随（排除单字段）。
3. M33 内环 WCET（DWT CYCCNT 埋点）不因修改上升。
4. 分区 1/2（系统参数、M33 状态、电池电压）读写仍正常（回归资源表重叠修复）。
5. 冷启动 + 热重启各跑一次，确认 remoteproc 加载与 SHM 首帧握手正常。

---

## 10. 已验证事实 / 推测 / 待实机验证（严格区分）

### ✅ 已验证事实（源码级）
1. 两核共用同一份 `Common/` 头文件，include 路径均已确认。
2. `TImuData=36B`、`sArbitratedImu.data.fAcc[2]` 改后绝对偏移=540（`0x812F821C`）。
3. `sArbitratedImu` 仅 `AFCTask.c:720` 一处写入（无第二写者/无覆盖）。
4. A35 发布链路字段名、数据源、局部变量传递均正确。
5. M33 侧 `main.c:120` 注释掉 `AFC7_MPU_Cache_Config()`，DCACHE 未使能、MPU 未配置。
6. `Common/AFCSHMPartition.h` 存在未提交的 8B 偏移修改。
7. 本地 `build/AFCLinuxApp`（21:50）与 `AFCTarget.elf`（22:15）均为当天新编译，架构 ELF64-aarch64 / ELF32-ARM 已确认。
8. A35 `mmap` 使用 `O_SYNC`，`kTelemetryPeriodMs=20`（50Hz）。
9. M33 滤波初始化采样率参数仍为 4000Hz（与实际 2kHz 不符）。

### ⚠️ 推测（未实机证实）
1. 部署在板上的 M33 固件 / A35 二进制**可能**与本地新编译产物不一致（8B 错位）。
2. A35 `mmap` 实际为未缓存（依赖内核 `phys_mem_access_prot` 实现）。
3. 板端可能存在重复 A35 进程。

### ❓ 尚待实机验证
1. P2↔P3 字节对比（决定性：定位"地址/缓存" vs "解包/发布"）。
2. 板上 M33 固件与 A35 二进制的 `md5sum` / 时间戳比对。
3. 板端 `ps` 查重复 A35 实例。
4. A35 实际 mmap 缓存属性（`/proc` 或 `mattr` 查询，或 P3 行为推断）。
5. 历史版本 V2.04.261002ME 快照内容逐文件对比（仓库内无该快照，未完成）。

---

## 11. 附：关键源码定位索引

| 符号 | 位置 |
|------|------|
| `TImuData`/`TEnvelopeHeader`/`TSHMImuPacket`/`TSHMM33MonitorPartition` | `Common/AFCSHMTypes.h`、`Common/AFCSHMPartition.h` |
| `SHMWriteData`/`SHMReadData`/`SharedMemCopy32` | `Common/AFCSHMTransfer.h:25,60,78` |
| `gp_AFC7ShmMap` 定义 | `AFCTarget/CM33/DevLIB/Src/AFCSHMPartition.c:17` |
| `AngularVelocityCtrlLoop` | `AFCTarget/CM33/DevLIB/Src/AFCTask.c:639` |
| `MemsDataArbitrate` | `AFCTarget/CM33/DevLIB/Src/MemsImuPro.c:158` |
| `ICM42688_ReadData`/`_UnpackRaw_Fast`/`_GetLastData` | `ICM42688.c:536,389,604` |
| `ICM20602_ReadData`/`_UnpackRaw_Fast`/`_GetLastData` | `ICM20602.c:605,431,684` |
| MPU/Cache 开关 | `AFCTarget/CM33/Core/Src/main.c:116-122` |
| 链接脚本 SHM/资源表 | `AFCTarget/CM33/stm32mp2xx_DDR_m33_ns.ld:29,50` |
| `g_pShmBase`/mmap | `AFCLinuxApp/AFC7SharedMemMap.c:30,99` |
| `FetchM33Monitor`/`getImuDataByShm`/`PublishTelemetryOnce`/`PublishNamedValueFloat` | `AFCLinuxApp/AFC7SystemManager.cpp:732,711,1268,776` |
| A35 编译配置 | `AFCLinuxApp/CMakeLists.txt:101-106` |
| M33 编译配置 | `AFCTarget/CM33/CMakeLists.txt`、`AFCTarget/gcc-arm-none-eabi.cmake` |
