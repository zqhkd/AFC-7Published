# AFC-7 回归故障根因总体审计报告

> 审计性质：只读静态审计（未修改任何业务源码）
> 审计日期：2026-10-21
> 基线版本：V2.04.261002（commit `912c32c0`，2026-10-02，实机验证正常）
> 当前版本：工作区（HEAD `81481858` = V2.05.26101701 + 大量未提交改动）
> 目标现象：① ICM42688 az 慢响应 ② 仲裁 az 慢响应 ③ ICM20602 SHM 读取持续失败 ④ M33 调试异常

---

## 第一章：V2.04.261002 正常基线与当前版本回归差异分析

### 1.1 版本定位

| 概念 | 具体对象 | 证据 |
|------|---------|------|
| **正常基线源码** | commit `912c32c0`（`V2.04.261002: …删除MAVSDK编译库过程文件`，2026-10-02 16:09） | `git log` |
| 基线前置 | `6b82a8bd` / `cf9fb29f`（同版本名的前两次提交） | `git log` |
| 备份标签 | `baseline_before_v205me_migrate` → `ccaac60f`（= 912c32c0 + .gitattributes 规范化） | `git rev-parse` |
| **当前 HEAD** | `81481858`（V2.05.26101701，2026-10-17） | `git log` |
| **当前工作区** | HEAD + 26 个未提交文件（含 Common/ 头文件、两 IMU 驱动、AFCTask、A35 侧） | `git status` |
| 板端运行 ELF | `AFCTarget/CM33/build/AFCTarget.elf`（本地产物，板端一致性待核） | tasks.json |

> 判定：正常版本唯一候选为 `912c32c0`。后续所有 diff 均以 `912c32c0` 为基线。仓库内**未发现**名为 "V2.04.261002ME" 的独立 tar.gz 快照，用户所述快照为仓库外文件，本报告无法逐文件比对（如实声明）。

### 1.2 与当前故障具有因果关系的回归差异（已筛除无关 diff）

| 差异项 | 基线行为 (912c32c0) | 当前行为 | 关联故障 |
|--------|--------------------|---------|---------|
| **TIM12 周期** | `Period=250-1` → 4kHz | `Period=500-1` → 2kHz（`tim.c:402` 注释“2026.10.19 降低 CPU 负载”） | 慢响应 |
| **滤波初始化采样率** | `MemsLowPassFilterInit(PT2,4000,50)` | 不变（仍是 4000Hz） | 慢响应 |
| **分区4 SHM 写入** | 每周期写 4 通道（42688/20602/仲裁/健康） | 4 帧分时轮询（每通道 500Hz） | 20602 失败 |
| **分区1 大小** | 32B | 40B（新增 `T_SHM_SysParams` 8B） | ABI 后移 8B |
| **分区9 大小** | calib 112B | calib 256B | 分区10/11 后移 144B |
| **DCACHE/MPU** | （见下） | `AFC7_MPU_Cache_Config()` 注释 + `HAL_DCACHE_MODULE_ENABLED` 注释 | 性能/一致性 |
| **A35 20602 读取** | 无 `FetchM33Imu20602`（新增） | 新增 `FetchM33Imu20602`/`getImuDataByShm` | 20602 失败 |

### 1.3 关键历史差异详述

1. **TIM12 4kHz→2kHz（`tim.c`）**：这是唯一一条能解释“慢响应”的采样率改动。滤波系数仍按 4000Hz 采样率计算，但实际在 2kHz 中断里被调用，**截止频率由 50Hz 减半为 25Hz**。
2. **分区4 写入从“每周期全写”改为“4 帧分时轮询”（`AFCTask.c`）**：把 20602 滤波通道的写入频率从 4kHz 降到 500Hz。本身不应导致持续读失败，但把 20602 写路由集中到 `case 1` 分片，且其唯一守卫条件变为 `pImu2 != NULL`。
3. **Common 头文件 ABI 重构（未提交）**：分区1 32B→40B 使分区2~11 整体后移 8B；分区9 calib 112B→256B 使分区10/11 再后移 144B。`m33MonitorPart` 由 376→384，`sArbitratedImu.data` 由 504→512，`fAcc[2]` 由 532→540。

### 1.4 根因候选排序（综合后）

| 排名 | 根因候选 | 解释现象 | 证据等级 |
|------|---------|---------|---------|
| **1** | TIM12 4kHz→2kHz 但滤波仍按 4000Hz 初始化 → 截止频率减半（50→25Hz） | ICM42688/仲裁 az 慢响应 | **B级**（源码差异确认） |
| **2** | 分区4 轮询改写 + 20602 分片写入（守卫 `pImu2!=NULL`）→ 20602 滤波通道未产生有效帧 | 20602 SHM 读取持续失败 | **C级**（需实机验证） |
| **3** | Common ABI 8B 偏移 + 两侧部署二进制不同步 | 20602 读取失败 / 曾见 ARB_ACC_Z 消失 | **C级**（需两侧 ABI 字节比对） |
| **4** | DCACHE 关闭 + MPU 注释 → 未缓存 DDR 访问，内环 ~263μs | 性能劣化、调试断点异常 | **A级**（已确认，但对慢响应是间接） |
| **5** | Debug/Release 共用 build 目录 + `bkpt #0` 宏 | GDB 停 Reset_Handler / bkpt #0 / 断点不命中 | **A级**（已确认） |

### 1.5 共同根因分析

**不存在单一共同根因。** 三个主故障分别由三处独立修改引入：

```
V2.04.261002 正常
      │
      ├─(a) TIM12 4kHz→2kHz，滤波仍 4000Hz ──────→ 慢响应（25Hz）
      ├─(b) 分区4 全写 → 4 帧轮询 + 20602 分片     ──→ 20602 读取失败
      ├─(c) Common 分区1 32→40B（未提交 ABI 变更） ──→ 部署不同步时 8B 错位
      └─(d) 注释 MPU/DCACHE + 共用 build + bkpt#0 ──→ 调试/性能异常
```

其中 (a)(b)(c)(d) 相互独立，但 (b) 与 (c) 都会作用在“20602 读取失败”上，二者可能叠加，也可能仅其一为真因。

---

## 第二章：三个最值得优先检查的代码差异

1. **`AFCTarget/CM33/Core/Src/tim.c:402`** —— `Period = 500-1` 与 `AFCTask.c:453` 的 `MemsLowPassFilterInit(PT2,4000,50)` 不一致。这是慢响应的最直接、最可回退证据。
2. **`AFCTarget/CM33/DevLIB/Src/AFCTask.c:704-730`** —— 分区4 轮询 switch：`case 1` 的 20602 写入仅受 `pImu2 != NULL` 守卫，`pImu2` 来自 `ICM20602_GetLastData()`（`ICM20602.c:684-692`），其判空依赖 `g_bUsedOfICM20602` 与 `s_hasICM20602ValidSample`。
3. **`Common/AFCSHMPartition.h:6-18`（分区1 32→40B）** 与两侧部署二进制是否同源。

---

## 第三章：三个最值得优先执行的验证实验

1. **两侧 ABI 字节比对**（决定性）：在 M33 与 A35 各跑一次 `offsetof` 检查，确认 `sArbitratedImu.data.fAcc[2] == 540` 且 `sICM20602Filtered.data == 456` 两侧一致。一处 ≠540 即坐实 8B 错位。
2. **M33 侧写计数埋点**（决定性）：在 `AngularVelocityCtrlLoop` 的 `case 0/1/2` 各置一个 `obs` 计数，确认 `case 1` 是否真的在写（排除 `pImu2==NULL`）。
3. **单轴阶跃 + 时间戳观察**：平放→快速翻转，在 A35 侧记录 `ARB_ACC_Z` 从 -9.8 到 0 的过渡时长，量化“慢”到多少毫秒，判断是 25Hz（~15ms）还是更慢（存在第二因子）。

---

## 第四章：哪些修改不应该立即进行

- ❌ 恢复 `AFC7_MPU_Cache_Config()` / 打开 DCACHE（会改变跨核缓存属性，需先保证 0x812F8000 区域为 Non-Cacheable，否则引入新的一致性问题）。
- ❌ 直接改 `MemsLowPassFilterInit` 的 4000Hz 为 2000Hz（治标，需先确认 TIM12 与滤波调用频率的最终设计口径）。
- ❌ 绕过 `SHMReadData` 或改写仲裁算法（会掩盖问题、破坏契约）。
- ❌ 提交 `Common/` 头文件前未两侧重编重部署。
- ❌ 在 TIM12 2kHz 中断内加 printf。

---

## 第五章：必须依靠实机数据才能确认的问题

1. 20602 滤波通道未写是“`pImu2==NULL`”还是“ABI 8B 错位”。
2. 慢响应是 25Hz（2× 变慢）还是秒级（存在额外因子，需阶跃时长实测）。
3. 板端 M33 `/lib/firmware/AFCTarget.elf` 与 A35 `~/AFCLinuxApp` 是否与本地新 Common 头文件同步编译（`md5sum` 比对）。
4. A35 `mmap /dev/mem O_SYNC` 的实际缓存属性（`phys_mem_access_prot` 行为）。
5. `ICM20602` 上电 WHOAMI 是否稳定返回 0x12（`g_bUsedOfICM20602` 的真值）。

---

## 第六章：推荐最小修复顺序

1. **先诊断后修复**：跑第三章实验 1+2，锁定 20602 失败真因（ABI vs pImu2）。
2. **统一 TIM12 与滤波口径**：确认内环 2kHz 为最终设计后，把 `MemsLowPassFilterInit` 的采样率改为 2000Hz（或保留 4000Hz 但明确“滤波在 2kHz 运行，等效截止 25Hz”的注释与系数）。这是慢响应的最小可回退修复。
3. **提交 Common ABI**：把 `Common/` 头文件作为两侧唯一契约提交，并强制两侧重编重部署。
4. **构建目录隔离**：`CM33/build-debug/` 与 `CM33/build-release/` 分离，杜绝 bkpt 宏/缓存污染。
5. **恢复 MPU+DCACHE**（在验证 SHM 区 Non-Cacheable 之后）以回收内环性能。

详见各专题报告：
- [AFC7_IMU_FILTER_AUDIT.md](./AFC7_IMU_FILTER_AUDIT.md)
- [AFC7_SHM_ABI_AUDIT.md](./AFC7_SHM_ABI_AUDIT.md)
- [AFC7_BUILD_DEBUG_AUDIT.md](./AFC7_BUILD_DEBUG_AUDIT.md)
- [AFC7_MINIMAL_DIAGNOSTIC_PLAN.md](./AFC7_MINIMAL_DIAGNOSTIC_PLAN.md)

---

## 附：根因候选总表

| 排名 | 根因候选 | 影响现象 | 历史改动证据 | 当前源码证据 | 验证方法 | 证据等级 |
|------|---------|---------|-------------|-------------|---------|---------|
| 1 | 滤波采样率错配（4kHz→2kHz） | 慢响应 | `tim.c` 250→500 | `AFCTask.c:453` 仍 4000Hz | 阶跃时长实测 | B |
| 2 | 20602 分片写入/`pImu2==NULL` | 20602 读失败 | 全写→轮询 | `AFCTask.c:712-716` 守卫 | 写计数埋点 | C |
| 3 | Common ABI 8B 偏移 + 部署不同步 | 20602/ARB 读失败 | 分区1 32→40B 未提交 | `AFCSHMPartition.h:6-18` | 两侧 offsetof | C |
| 4 | DCACHE/MPU 关闭 | 性能/一致性 | `main.c:120` 注释 | `main.c:120` + HAL 注释 | 恢复后测 WCET | A |
| 5 | 共用 build + bkpt#0 | 调试异常 | — | `main.c:105` + tasks.json | 分目录重编 | A |
