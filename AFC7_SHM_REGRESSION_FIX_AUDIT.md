# AFC-7 SHM 回归改造与 M33 惯组变量适配性专项审计

> 审计对象：`git diff 912c32c0 -- Common/` 及 M33/A35 惯组数据链路的适配完整性
> 基线：V2.04.261002（`912c32c0`，实机验证正常）；当前：工作区（含大量未提交修改）
> 审计日期：2026-10-21
> 性质：只读审计 + 修复补丁草案（未修改正式源码）

---

## 《最可能一击即中的三个问题》

### 问题① —— 滤波采样率与 TIM12 实际中断频率错配（慢响应根因）

- **源码路径**：`AFCTarget/CM33/DevLIB/Src/AFCTask.c`
- **函数**：`MainLoopTask()`，行 `453`（及注释 `449-452`）
- **对照**：`AFCTarget/CM33/Core/Src/tim.c:402`
- **正常版本**：`tim.c` `Period = 250-1`（4kHz）；滤波 `MemsLowPassFilterInit(PT2, 4000.0f, 50.0f)`，二者一致 → 截止 50Hz。
- **当前版本**：`tim.c` `Period = 500-1`（2kHz，注释“2026.10.19 降低 CPU 负载”）；滤波仍 `4000.0f`。
- **故障机制**：滤波系数按 4000Hz 计算，实际在 2kHz 中断调用 → 等效截止频率 `50×(2000/4000)=25Hz`，响应时间翻倍。ICM42688 az 与仲裁 az 因此同时变慢。
- **证据等级**：**B 级**（源码 diff 确认，ABI 已编译验证）。
- **最小验证**：阶跃 90% 时长实测，~15ms（50Hz）vs ~30ms（25Hz）。
- **修复 diff（草案，需确认 TIM12 最终频率后实施）**：
```diff
--- a/AFCTarget/CM33/DevLIB/Src/AFCTask.c
+++ b/AFCTarget/CM33/DevLIB/Src/AFCTask.c
@@ -449,7 +449,7 @@
-    /* sampleFreqHz = 4000 与 TIM12 的 4kHz 硬实时心跳（250us 周期）一致， */
+    /* sampleFreqHz = 2000 与 TIM12 的 2kHz 硬实时心跳（500us 周期）一致， */
@@ -453,7 +453,7 @@
-    MemsLowPassFilterInit(MEMS_FILTER_TYPE_PT2, 4000.0f, 50.0f);
+    MemsLowPassFilterInit(MEMS_FILTER_TYPE_PT2, 2000.0f, 50.0f);
```
> 注：属“滤波参数”改动，按本轮要求仅列草案，待确认 2kHz 为最终设计频率。

### 问题② —— 健康监控周期常量未随 TIM12 同步（适配不完整的直接证据）

- **源码路径**：`AFCTarget/CM33/DevLIB/Src/AFCTask.c`
- **函数**：`M33HealthMonitor_End()`，行 `196`
- **正常版本**：`expectedPeriodCycles = SystemCoreClock / 4000U`（与 4kHz TIM12 一致）。
- **当前版本**：仍为 `/ 4000U`，但 TIM12 已改 2kHz。
- **故障机制**：`u16IsrPeriodJitterUs` 会恒定误报约 250μs 抖动；`u16CpuLoadBps = execCycles*10000/expectedPeriodCycles` 会把 CPU 占用误算为约 2 倍（内环 263μs / 250μs ≈ 105% 而非真实的 52%），甚至饱和 `u16`。这是 TIM12 4→2kHz 改动**未完全传导**的明确适配缺口。
- **证据等级**：**A 级**（源码确认 + 与 `tim.c:402` 直接矛盾）。
- **最小验证**：读 `s_health.u16IsrPeriodJitterUs` 应恒为 ~250μs（错），`u16CpuLoadBps` 应 >10000（错）。
- **修复 diff（第一类，可直接应用）**：
```diff
--- a/AFCTarget/CM33/DevLIB/Src/AFCTask.c
+++ b/AFCTarget/CM33/DevLIB/Src/AFCTask.c
@@ -193,7 +193,7 @@
     uint32_t cyclesPerUs = SystemCoreClock / 1000000U;
-    uint32_t expectedPeriodCycles = SystemCoreClock / 4000U; // 250μs 理想周期
+    uint32_t expectedPeriodCycles = SystemCoreClock / 2000U; // 500μs 理想周期 (TIM12 2kHz)
```
- **影响范围**：仅分区4 `sImuHealth` 的监控数值（jitter/CPU 负载），不触碰控制律/滤波/仲裁数据。
- **验证**：重新部署后，jitter 回落至近 0，CPU 负载回落到 ~52%（万分比 ≈5200）。
- **回退**：改回 `/ 4000U` 即可。

### 问题③ —— Common ABI 8B/144B 偏移 + 部署二进制不同步（20602/ARB 读取失败部署侧根因）

- **源码路径**：`Common/AFCSHMPartition.h:6-18`（分区1 32B→40B）、`Common/AFCSHMTypes.h`（分区9 calib 112B→256B）
- **正常版本**：分区1=32B，`sICM20602Filtered.data`=448，`sArbitratedImu.data.fAcc[2]`=532。
- **当前版本**：分区1=40B，`sICM20602Filtered.data`=**456**，`sArbitratedImu.data.fAcc[2]`=**540**。
- **故障机制**：两处 Common 头文件修改均为**未提交**状态。若板端 M33 与 A35 二进制不是由当前同一份 `Common/` 编译，则一侧按旧偏移写、另一侧按新偏移读，`LatchFlag` 落位错位 → `SHMReadData` 恒返回 false。
- **证据等级**：**B 级**（偏移已通过独立编译验证：400/456/512/540 全部命中；未提交状态经 `git status` 确认）。
- **最小验证**：两侧各跑 `offsetof` 检查（下表），并 `md5sum` 比对板端 `/lib/firmware/AFCTarget.elf` 与 A35 `~/AFCLinuxApp`。
- **修复（第一类，需两侧重编重部署）**：
  1. 提交 `Common/AFCSHMPartition.h`、`Common/AFCSHMTypes.h` 作为唯一契约基线；
  2. M33 与 A35 均用当前 `Common/` 重新编译并部署；
  3. 部署脚本 `scp` 后校验 `md5sum`。

---

## 1. V2.04.261002 与当前 Common 结构差异（编译已验证）

### 1.1 结构尺寸/偏移对照表

| 结构或成员 | V2.04.261002 | 当前版本 | 变化类型 | 受影响的调用位置 |
|---|---|---|---|---|
| `TSHMSystemStatePartition` | 32B（`header`+`sysState`+pad） | **40B**（`header`+`payload`） | 大小+8，字段改嵌套 | A35 `AFC7SharedMemMap.c:63,82-91`；M33 无引用 |
| `T_SHM_SysParams` | 无 | **8B（新增）** | 新增 | A35 写；M33 未读 |
| `TSHMSensorCalibParam` | 112B（扁平） | **256B**（`TImuCalib`×2+`TMagCalib`） | 大小+144 | A35 定义；M33 无引用 |
| `TImuCalib` | 无 | **100B（新增）** | 新增 | 仅 `TSHMSensorCalibParam` 内 |
| `TMagCalib` | 无 | **48B（新增）** | 新增 | 仅 `TSHMSensorCalibParam` 内 |
| `TM33HealthStatus` | 16B（`u8Reserved[3]`） | 16B（`u8CalibPhase`+`u8ImuFaultMask`+`u8Reserved[1]`） | 字段语义拆分，大小不变 | `AFCTask.c:178,214-223,688,726-727` |
| `TEnvelopeHeader` | 16B | 16B | 不变 | 无 |
| `TImuData` | 36B | 36B | 不变 | 无 |
| `TRawImuData` | 24B | 24B | 不变 | 无 |
| `TM33StatusStru` | 48B | 48B | 不变 | `AFCSHMPartition.c:37` |
| `TSHMImuFilteredChannel` | 56B | 56B | 不变 | `AFCTask.c:708,714,720` |
| `TSHMImuPacket` | 200B | 200B | 不变 | 无 |
| `TSHMM33MonitorPartition` | 320B | 320B | 不变 | 无 |
| `TGpsData` | 56B | 56B（`u8ReservedPad`→`u8NumSatellites`+`u8ReservedPad`） | 字段语义 | A35 GPS 发布 |
| `AFCSHMTransfer.h` | — | **无 diff** | 不变 | 无 |

### 1.2 关键结论

- **IMU 数据通路结构（`TImuData`/`TEnvelopeHeader`/`TSHMImuPacket`/`TSHMImuFilteredChannel`）零改动**——分区4 的 42688/20602/仲裁三个 IMU 子通道布局与基线完全一致，唯一变化是分区1 变大导致分区4 整体后移 8B。
- **分区1 的 `sysState` 由直接成员改为 `payload.sysState` 嵌套**——这是唯一一处“字段改名”。但 M33 侧**零引用**分区1，故不产生编译或运行断裂；A35 侧已正确适配为 `payload.sysState`。
- **分区9 标校结构 112B→256B**——M33 侧**零引用**（标校解算尚未在 M33 接线），故无适配问题。

### 1.3 独立编译验证结果（`/tmp/afc7_abi_check`，仅读 Common 头文件，未改工程）

```
sizeof(TAFC7SharedMemMap)          = 21928      (A35 注释误写 21584，注释陈旧)
m33MonitorPart                     = 384
sICM42688Filtered.data             = 400  ✓
sICM20602Filtered.data             = 456  ✓
sArbitratedImu.data                = 512  ✓
sArbitratedImu.data.fAcc[2]        = 540  ✓
```
> 全部命中任务给定的“当前预期偏移”表。头文件内 `_Static_assert` 全部通过（能编译即证明尺寸/对齐/偏移约束满足）。

---

## 2. M33 惯组变量适配性审计

### 2.1 全局/静态变量与数据缓存对照

| M33 变量 | 位置 | 类型 | 对应 SHM 通道 | 适配结论 |
|---------|------|------|--------------|---------|
| `s_lastImu`（42688） | `ICM42688.c:98` | `static TImuData` | 分区4 `sICM42688Filtered`（case 0） | ✅ 类型正确（TImuData 未变） |
| `s_lastImu`（20602） | `ICM20602.c:100` | `static TImuData` | 分区4 `sICM20602Filtered`（case 1） | ✅ 类型正确 |
| `s_lastRawImu` | 两驱动 | `static TRawImuData` | 分区3 raw | ✅ TRawImuData 未变 |
| `s_arbitratedImu` | `AFCTask.c:647` | `static TImuData __FAST_BSS` | 分区4 `sArbitratedImu`（case 2） | ✅ |
| `s_health` | `AFCTask.c:178` | `static TM33HealthStatus` | 分区4 `sImuHealth`（case 3） | ✅ 16B 未变；新字段 `u8CalibPhase/u8ImuFaultMask` 未写（保持 0，非 bug） |
| `g_pEventLogHeader/Pool` | `AFCSHMPartition.c:22-25` | 分区11 | 日志 | ✅ struct 相对寻址 |
| `s_astSensorChan[].uDataSize` | `AFCSensSampRingBuff.c:122-125` | `sizeof(TImuData/TBaroData/…)` | 分区3 各通道 | ✅ 用 sizeof 动态，无硬编码 |

### 2.2 重点排查结论

- **A. 结构修改但变量仍用旧类型**：❌ 未发现。所有惯组缓存均为 `TImuData`/`TRawImuData`，二者未变。
- **B. 结构扩展但赋值未同步**：⚠️ `TM33HealthStatus` 新增 `u8CalibPhase/u8ImuFaultMask` 两字段，`s_health` 从不写入（保持 0）。**功能未实现，非内存错误**——`s_health` 以 `{0}` 初始化，`sizeof` 仍 16B，写入 SHM 用 `sizeof(TM33HealthStatus)`，不产生越界或错位。
- **C. 数据大小变化但内存操作沿用旧长度**：❌ 未发现硬编码长度。所有 `SHMWriteData` 均传 `sizeof(T…)`（见下表）。
- **D. M33 内部变量与 SHM 载荷不再对应**：❌ 未发现。逐通道映射见 §3。
- **硬编码地址/偏移**：❌ 除基址 `0x812F8000`（`AFCSHMPartition.c:18`，唯一定义点）外，M33 无任何手工偏移计算或旧地址残留。
- **`memcpy`/`memset`/`SharedMemCopy32` 直写 SHM**：❌ 未发现业务代码直写；仅 `AFCTestHarness.c`（测试）用 `SHMFrameClear`。

### 2.3 核心结论

**Common 结构调整在源码层面是自洽的，M33 侧不存在“旧类型/旧偏移/旧长度”的适配缺陷。** 一切 SHM 访问均经 `gp_AFC7ShmMap` 强类型指针 + `sizeof` 动态求值，故分区1/分区9 变大被编译期自动吸收。**真正的“适配不完整”发生在两个层面**：
1. **常量未同步**：`M33HealthMonitor_End` 的 `/4000` 与 `MemsLowPassFilterInit` 的 `4000.0f` 未随 TIM12 4→2kHz 更新（问题①②）。
2. **部署不同步**：8B/144B 偏移要求两侧二进制必须用同一份 Common 重编（问题③）。

---

## 3. M33 SHM 写入与 A35 读取逐通道对应

| 分区 | 子通道 | M33 写入点 | 写入源变量 | 写入频率 | A35 读取点 | 结论 |
|------|--------|-----------|-----------|---------|-----------|------|
| 2 | m33Status | `AFCSHMPartition.c:37` | `s_testM33Status` | 50Hz（心跳任务） | `FetchM33Status` | ✅ |
| 3 | sICM42688(原始) | `ICM42688.c:445` | `s_lastRawImu` | 2kHz | （标定/黑匣） | ✅ |
| 3 | sICM20602(原始) | `ICM20602.c:487` | `s_lastRawImu` | 2kHz | （标定/黑匣） | ✅ |
| 4 | sICM42688Filtered | `AFCTask.c:708`（case 0） | `pImu1`=`s_lastImu(42688)` | 500Hz | `FetchM33Imu42688` | ✅ |
| 4 | sICM20602Filtered | `AFCTask.c:714`（case 1） | `pImu2`=`s_lastImu(20602)` | 500Hz（若 `pImu2!=NULL`） | `FetchM33Imu20602` | ⚠️ 见 §4 |
| 4 | sArbitratedImu | `AFCTask.c:720`（case 2） | `s_arbitratedImu` | 500Hz（若非 HOLD） | `FetchM33Monitor` | ✅ |
| 4 | sImuHealth | `AFCTask.c:726`（case 3） | `s_health` | 500Hz | 健康遥测 | ✅ |

> 每个 SHM 子通道的数据源变量已明确。20602 滤波通道是唯一存在“守卫条件可能长期不成立”的通道（`pImu2!=NULL`）。

---

## 4. ICM20602 SHMReadData 持续失败最可能原因（四类原因裁决）

### 4.1 四类原因逐项裁决

| 类 | 原因 | 裁决 | 依据 |
|----|------|------|------|
| 1 | M33 没提交有效帧（`pImu2==NULL`/case1 不执行） | **最符合** | 非对称现象（42688+仲裁正常、20602 失败）；`MemsDataArbitrate(imu1,NULL)` 透传 42688 作为仲裁输出，精确解释“仲裁 az 与 42688 az 同慢” |
| 2 | 写入地址/数据源错误 | 排除 | `sICM20602Filtered.data` 偏移编译验证=456，写源 `pImu2` 为 `TImuData*`、长度 `sizeof(TImuData)` 正确 |
| 3 | 多消费者/时序异常 | 排除 | 仅 `FetchM33Imu20602` 一个消费者，无第二读者置 OPEN（见 §5） |
| 4 | ABI/部署不同步 | 可能（若两侧二进制不同源） | 8B 偏移存在且未提交；但纯 ABI 错位应三通道全挂，与非对称不符，故次之 |

### 4.2 裁决

**最可能为“类1：`pImu2 == NULL`”**，即 `ICM20602_GetLastData()` 返回 NULL（`!g_bUsedOfICM20602 || !s_hasICM20602ValidSample`）。其链式后果：
- `g_bUsedOfICM20602=false` → `initICM20602()`（经 `InitializeModel`）WHOAMI 校验失败，或 `s_hasICM20602ValidSample=false` → 首帧 `ICM20602_BurstRead()` 一直失败。
- 于是 `case 1` 的 `if(pImu2!=NULL)` 恒假，分区4 的 20602 滤波通道**从未写入** → A35 恒 false。

**与用户观察的张力**（需澄清）：若“M33 已执行有效 20602 SHM 写入”指的是**分区3 原始通道**，则它只证明 `ReadData` 成功（`s_hasICM20602ValidSample` 应为 true），反而应使 `pImu2` 非空。因此**决定性判据是：分区4 的 `sICM20602Filtered` 是否真的被写过**——需靠 case 1 写计数埋点 + 观察 `g_bUsedOfICM20602`/`s_hasICM20602ValidSample` 实机确认。

---

## 5. 重复消费者检查结果

- `sICM20602Filtered.data` 的消费者：仅 `AFC7SystemManager.cpp:769`（`FetchM33Imu20602`→`getImuDataByShm`→`SHMReadData`）。
- 其它直接读 `sICM20602Filtered` 的代码：**无**（`AFC7TestHarness.c:607-626` 只读 `sArbitratedImu`/`m33Status`/`sImuHealth`）。
- 修改 `LatchFlag` 的代码：仅 `SHMWriteData`/`SHMReadData`/`SHMFrameClear`。
- **结论：20602 滤波通道为单写单读，无重复消费者。** `SHMReadData` 置 OPEN 的“读后失锁”不会由第二个消费者触发。
- ⚠️ 附注（部署态风险）：若板端同时运行 A35 主程序与 `AFC7TestHarness`（两者都读仲裁通道），会形成仲裁通道的**双消费者**，导致其中一方间歇读失败。但当前证据无 20602 双消费者。

---

## 6. 42688 慢响应是否受 Common 改造影响

**结论：否。** 慢响应与 Common 结构改造无因果关系，根因是 TIM12 4→2kHz 与滤波 4000Hz 的错配（问题①）。

- 42688 滤波数据缓存 `s_lastImu`、SHM 写入源 `pImu1`、写入地址 `sICM42688Filtered.data` 三者类型/偏移均正确且与基线同构。
- 未发现旧数据重复使用：`ICM42688_ReadData()` 读失败即返回（`ICM42688.c:547-550`），成功才滤波一次。
- 未发现标校参数影响：M33 未接线标校（`TSHMSensorCalibParam` 零引用）。
- 需排除的次级因素（仅当实测慢于 ~30ms 才需追查）：20602 缺失致仲裁退化、DCACHE 关闭致内环抖动、M33/A35 运行版本不一致。

---

## 7. 已确认的小问题及最小修复补丁（第一类）

### 7.1 【已确认】健康监控周期常量未随 TIM12 更新
- 见“问题②”，diff 已给。影响 jitter/CPU 负载两项健康遥测数值。

### 7.2 【已确认】A35 `SHM_TOTAL_SIZE` 注释陈旧
- **位置**：`AFCLinuxApp/AFC7SharedMemMap.h:29`
- **现状**：注释写 `sizeof(TAFC7SharedMemMap) = 21584B`，实际为 **21928B**（编译验证）。
- **影响**：仅文档失真；`SHM_TOTAL_SIZE` 本身取 `sizeof`，运行时正确。
```diff
--- a/AFCLinuxApp/AFC7SharedMemMap.h
+++ b/AFCLinuxApp/AFC7SharedMemMap.h
@@ -29,1 +29,1 @@
-#define SHM_TOTAL_SIZE          ((uint32_t)sizeof(TAFC7SharedMemMap)) // 精确 = sizeof(TAFC7SharedMemMap) = 21584B，≤ 32KB 保留区
+#define SHM_TOTAL_SIZE          ((uint32_t)sizeof(TAFC7SharedMemMap)) // 精确 = sizeof(TAFC7SharedMemMap) = 21928B，≤ 32KB 保留区
```

### 7.3 【已确认】`s_imu20602Phase` 死代码 + 误导注释
- **位置**：`AFCTarget/CM33/DevLIB/Src/AFCTask.c:675-683`
- **现状**：`s_imu20602Phase ^= 1U` 恒执行但从不被读取（分频判断已注释）；注释“未读取 SPI 的周期仍返回最后一次有效数据”与实际“每周期都读”矛盾。
- **影响**：无功能影响（死代码），但误导后续维护、掩盖 20602 2× 过采样（ODR 1kHz 被 2kHz 重复读）。
```diff
--- a/AFCTarget/CM33/DevLIB/Src/AFCTask.c
+++ b/AFCTarget/CM33/DevLIB/Src/AFCTask.c
@@ -675,11 +675,8 @@
         }
         if (g_bUsedOfICM20602) {
-            // if (s_imu20602Phase == 0U){
-            //     (void)ICM20602_ReadData();
-            // }
-            /* 未读取 SPI 的周期仍返回最后一次有效数据。注意：不重复调用滤波器。      */
+            /* 每周期读取 20602（ODR 1kHz，TIM12 2kHz 下存在 2× 过采样） */
             ICM20602_ReadData();
             pImu2 = ICM20602_GetLastData();
         }
-        /* 0、1 两相交替，执行开销极小 */
-        s_imu20602Phase ^= 1U;
     }
```

---

## 8. 尚需实机验证的项目

1. **20602 分区4 滤波通道是否被写**（决定性）：M33 `case 1` 写计数、`g_bUsedOfICM20602`、`s_hasICM20602ValidSample` 三值 → 裁决“类1 pImu2 NULL” vs “类4 ABI 错位”。
2. **两侧 offsetof 检查**：确认板端 M33 与 A35 二进制的 `sICM20602Filtered.data==456`、`fAcc[2]==540`。
3. **板端 md5sum**：`/lib/firmware/AFCTarget.elf` 与本地是否一致；A35 `~/AFCLinuxApp` 是否单实例、是否为最新。
4. **慢响应量化**：阶跃 90% 时长，判 25Hz（~30ms）还是秒级（存在第二因子）。
5. **A35 mmap 缓存属性**：`O_SYNC` 下是否真 Non-Cacheable（`phys_mem_access_prot` 行为）。
6. **20602 上电 WHOAMI**：是否稳定返回 0x12（`g_bUsedOfICM20602` 真值）。

---

## 9. 推荐修复顺序

1. **（第一类，立即可做）** 问题② 健康监控 `/4000→/2000` + 7.2/7.3 注释/死代码清理。
2. **（第二类，需确认）** 问题① 滤波 `4000.0f→2000.0f`（确认 2kHz 为最终 TIM12 频率后）。
3. **（部署）** 提交 `Common/` 头文件 → 两侧重编重部署 → `md5sum` 校验（消除 8B 错位）。
4. **（诊断）** 实机埋点判 20602 失败真因（pImu2 vs ABI）。
5. **（后续）** 恢复 `AFC7_MPU_Cache_Config()` + DCACHE（须先保证 0x812F8000 Non-Cacheable）以回收内环性能。
