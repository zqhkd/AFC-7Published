# AFC-7 SHM 物理地址、ABI 与无锁通信专项审计报告

> 审计对象：M33 ↔ A35 共享内存布局、ABI 一致性、SHMWriteData/SHMReadData 无锁协议、ICM20602 读取失败定点
> 基线：V2.04.261002（`912c32c0`）；当前：工作区

---

## 1. SHM 物理地址与容量

| 项 | 值 | 证据 |
|----|----|------|
| 物理基址 | `0x812F8000` | M33 `AFCSHMPartition.c:17`；A35 `AFC7SharedMemMap.h:28` |
| 容量 | 32KB（链接脚本 `VIRTIO_SHMEM LENGTH=32K`） | `stm32mp2xx_DDR_m33_ns.ld:29` |
| 实际映射大小 | `sizeof(TAFC7SharedMemMap)` | A35 `mmap`（`:110`） |
| 总结构尺寸 | **21928B**（当前，含分区1=40B、分区9=256B） | 手推 + `_Static_assert ≤32768` |
| A35 注释误标 | 注释写 21584B，实为 21928B（注释陈旧，`sizeof` 编译期自会正确） | `AFC7SharedMemMap.h:29` |

---

## 2. 分区布局与 ABI 对照（基线 vs 当前）

### 2.1 当前（分区1=40B）
| 分区 | 偏移 | 尺寸 |
|------|------|------|
| sysStatePart | 0 | 40 |
| m33StatusPart | 40 | 64 |
| sensPart | 104 | 280 |
| **m33MonitorPart** | **384** | 320 |
| navCmdPart | 704 | 72 |
| rcPart | 776 | 64 |
| algCmdPart | 840 | 2072 |
| algLogPart | 2912 | 2072 |
| ipcReqPart | 4984 | 536 |
| ipcAckPart | 5520 | 24 |
| logRunStsPart | 5544 | 16384 |
| **总计** | | **21928** |

分区4 内部（当前）：
| 子通道 | 偏移 | 尺寸 | header | data |
|--------|------|------|--------|------|
| sICM42688Filtered | 384 | 56 | 384 | 400 |
| sICM20602Filtered | 440 | 56 | 440 | **456** |
| sArbitratedImu | 496 | 56 | 496 | **512** |
| sImuHealth | 552 | 32 | 552 | 568 |

### 2.2 基线（分区1=32B，分区9 calib=112B）
| 子通道 | data 偏移（基线） | data 偏移（当前） | Δ |
|--------|------------------|------------------|---|
| sICM42688Filtered.data | 392 | 400 | +8 |
| sICM20602Filtered.data | 448 | 456 | +8 |
| sArbitratedImu.data | 504 | 512 | +8 |
| sArbitratedImu.data.fAcc[2] | 532 | 540 | +8 |

> `fAcc[2]` 在 `TImuData` 内偏移 = 8(u64TimeSampleUs)+12(fGyro)+8(fAcc[0..1]) = 28。故 data+28。

### 2.3 ABI 偏移变化的原因
- `Common/AFCSHMPartition.h` 未提交修改：分区1 载荷由 `TSystemStateStru(12)+alignPad(4)`=16B 改为 `TSystemStateStru(12)+T_SHM_SysParams(8)+pad(4)`=24B，分区1 32B→40B → **分区2~11 整体后移 8B**。
- `Common/AFCSHMTypes.h`：`TSHMSensorCalibParam` 由 112B 重构为 256B（TImuCalib 100B×2 + TMagCalib 48B + header）→ 分区9 392B→536B，**分区10/11 再后移 144B**。

### 2.4 ABI 一致性结论
- 两核均 include 顶层 `Common/`（M33 `CMakeLists.txt:73`；A35 `CMakeLists.txt:64,77`），**编译同一份头文件**。
- 所有结构 `__attribute__((packed))` + `_Static_assert` 编译期锁死尺寸/偏移。
- **只要两侧二进制均由当前 `Common/` 重新编译，ABI 一致；否则任何一侧用旧头文件即产生 8B（或 8B+144B）错位。**

---

## 3. TEnvelopeHeader 与 TImuData 布局

```
TEnvelopeHeader (16B, packed):
  StampTimeUs  uint64  0..7
  FrameSeq     uint32  8..11
  LatchFlag    uint16  12..13   (OPEN=0x0000, LOCKED=0xA5DA)
  AlignPad     uint16  14..15

TImuData (36B, packed):
  u64TimeSampleUs uint64  0..7
  fGyro[3]       float  8..19
  fAcc[3]        float  20..31   (fAcc[2] @ 28..31)
  fTemp          float  32..35
```

---

## 4. SHM 无锁读写协议

### 4.1 寻址方式（关键）
- `SHMWriteData(pPayloadAddr, ...)` / `SHMReadData(..., pPayloadAddr, ...)` **都通过 `(uint8_t*)pPayloadAddr - sizeof(TEnvelopeHeader)` 反向定位帧头**（`AFCSHMTransfer.h:61,79`）。
- **为什么传 data 地址而非整包首地址**：为了与字段级锁存模型统一——每个子通道的载荷紧跟在各自 header 之后，调用方只关心“数据载荷首地址”，帧头由相对偏移自动定位。此设计正确，但**要求调用方传入的必须是 `.data` 字段地址**，传错（传成 header 或整个子通道）会定位到错误的 LatchFlag。

### 4.2 写协议 `SHMWriteData`（`:60-75`）
1. `LatchFlag = OPEN`（撤闸）
2. `__DSB()` / `__sync_synchronize()`
3. `FrameSeq += 1`（内存自增）
4. `StampTimeUs = stampTimeUs`
5. `SharedMemCopy32(payload)`（4 字节搬运）
6. barrier
7. `LatchFlag = LOCKED`

### 4.3 读协议 `SHMReadData`（`:78-94`）——**每个 return false 的条件逐一列出**
| 分支 | 返回 | 触发条件 |
|------|------|---------|
| `pHeader->LatchFlag != LOCKED` | false | M33 尚未写入 / 写入中 / 已被他人读走（置 OPEN）/ ABI 错位读到非 LatchFlag 字节 |
| （无其它 false 分支） | true | LOCKED 时拷贝 header+payload 并置 OPEN |

> **结论**：`SHMReadData` 只有唯一 false 出口——`LatchFlag != 0xA5DA`。因此 `FetchM33Imu20602` 持续 false 等价于“A35 在它算出的 sICM20602Filtered 偏移处读到的 LatchFlag 不是 0xA5DA”。

### 4.4 内存屏障与 volatile
- M33：`SHM_BARRIER()` = `__DSB()`（`AFCSHMTransfer.h:11-16`，非 linux/8A 走 CMSIS 分支）。
- A35：`SHM_BARRIER()` = `__sync_synchronize()`。
- `gp_AFC7ShmMap` / `g_pShmBase` 均为 `volatile` 指向。
- **这些是编译屏障 + CPU 屏障，不含数据缓存清理/失效**（见 §5）。

---

## 5. Cache / MPU / 映射检查

| 项 | 状态 | 证据 |
|----|------|------|
| M33 MPU | **未配置**（`AFC7_MPU_Cache_Config()` 注释） | `main.c:120` |
| M33 DCACHE | **未使能**（`HAL_DCACHE_MODULE_ENABLED` 注释） | `stm32mp2xx_hal_conf.h:43` |
| M33 ICACHE | 使能 | `main.c:122` + `:54` |
| A35 mmap | `/dev/mem` + `O_RDWR|O_SYNC` + `MAP_SHARED` | `AFC7SharedMemMap.c:104-111` |

- M33 DCACHE 关闭 → 写 DDR 为直写（uncached），跨核写一致性是“安全”方向。
- A35 `O_SYNC` 理论上映射为 Non-Cacheable（依赖内核 `phys_mem_access_prot`，DDR 属 pfn_valid 系统 RAM 时返回 `pgprot_writecombine`）。
- **不能仅凭 volatile/O_SYNC/注释认定缓存一定正确**，也不能未经证据判定缓存为根因——需 P3 实机字节比对。

---

## 6. ICM20602 读取失败定点

### 6.1 事实核对
| 问题 | 结论 |
|------|------|
| M33 写入 20602 滤波数据的准确位置 | `AFCTask.c:714` `&gp_AFC7ShmMap->m33MonitorPart.imuPacket.sICM20602Filtered.data`（case 1） |
| A35 读取位置 | `AFC7SystemManager.cpp:769` 同名字段 |
| 双方相对 SHM 基址偏移 | 当前均为 456（同头文件）；若部署不同步则差 8B |
| 载荷大小 | `sizeof(TImuData)`=36B 一致 |
| 包头布局 | `TEnvelopeHeader` 16B 一致 |
| 是否存在多写者 | 否（`sICM20602Filtered` 仅 case 1 一处写） |
| 是否被其它任务覆盖 | 需排除 `.resource_table`（见 §7，仅重叠分区1/2，不触及分区4） |
| 为什么 42688 可能正常而 20602 持续失败 | 见 §6.2 |

### 6.2 非对称失败的候选机制

**候选 1（最可能）：`pImu2 == NULL`，case 1 从未写**
- `case 1` 守卫 `if (pImu2 != NULL)`，`pImu2 = ICM20602_GetLastData()`。
- `ICM20602_GetLastData()` 在 `!g_bUsedOfICM20602 || !s_hasICM20602ValidSample` 时返回 NULL。
- 若 20602 上电 WHOAMI 失败（`initICM20602` 返回 false，`g_bUsedOfICM20602=false`），或首帧 BurstRead 一直失败（`s_hasICM20602ValidSample=false`），则 `pImu2` 恒 NULL → 分区4 的 20602 滤波通道**从未写入** → A35 恒读 false。
- 该机制**精确解释非对称性**：42688 有效（pImu1 非空，case 0 写）、仲裁有效（`MemsDataArbitrate(imu1,NULL)` 返回 `MEMS_ARB_PRIMARY` 透传 42688，case 2 写），唯独 20602 缺失。

**候选 2：ABI 8B 偏移 + 部署不同步**
- 若 M33 用旧头文件、A35 用新头文件（或反之），A35 读到的 LatchFlag 落在错位字节，恒非 0xA5DA。
- 但该机制应**同时**影响 42688/20602/仲裁三个通道，与非对称现象不符，故**次之**。

**候选 3：A35 缓存陈旧**
- 同样应影响所有通道，与现象不符，除非另有通道级差异。排于最末。

### 6.3 分区4 轮询写入机制核查
- `switch (s_shmSliceIdx & 0x03U)`：case 0/1/2/3 各写 42688/20602/仲裁/健康，`s_shmSliceIdx` 每帧自增，四通道均分。
- 每个 case 独立执行一次、条件（pImu1/pImu2/arbResult 非 HOLD）独立判断。
- **轮询本身不引入持续读失败**（A35 20ms 读周期内 M33 已写 ~10 次）；但把 20602 写集中到 `case 1`，使其完全依赖 `pImu2 != NULL`，与候选 1 叠加后即为“20602 恒失败”。

---

## 7. `.resource_table` 与分区1/2 重叠（次要隐患）

- `stm32mp2xx_DDR_m33_ns.ld:45-50`：`.resource_table` 置于 `>VIRTIO_SHMEM`（0x812F8000 起始），与分区1（0..40）、分区2（40..104）**重叠**。
- remoteproc 加载时读/写该表；A35 `AFC7InitSysParamsToShm` 写分区1 会与资源表互踩。
- **不触及分区4**（384+），对 IMU 数据无直接影响，但属潜伏踩踏，建议后续修复（资源表改回独立保留区或 SHM 基址后移）。

---

## 8. 正常版本与当前版本差异小结

| 项 | 基线 | 当前 | 是否破坏通信 |
|----|------|------|-------------|
| SHM 物理基址 | 0x812F8000 | 不变 | 否 |
| 分区1 大小 | 32B | 40B | **是（若两侧不同步）** |
| 分区9 calib | 112B | 256B | **是（若两侧不同步）** |
| TEnvelopeHeader / TImuData | 不变 | 不变 | 否 |
| SHMWriteData / SHMReadData | 不变 | 不变 | 否 |
| 分区4 写入调度 | 每周期全写 | 4 帧轮询 | **是（配合 pImu2 守卫）** |
| 内存屏障 | 不变 | 不变 | 否 |
| A35 mmap | O_SYNC | 不变 | 否 |

---

## 9. 附：低侵入诊断点位（不绕过 SHMReadData）

- M33 侧：`obs` 记 case 0/1/2 各自写入次数、`g_bUsedOfICM20602`、`s_hasICM20602ValidSample`、20602 滤波后 `fAcc[2]`。
- A35 侧：`FetchM33Imu20602/42688/Monitor` 各成功/失败计数、`hdr.LatchFlag/FrameSeq` 快照、相对基址偏移回读。
- 决定性：两侧各跑 offsetof 检查，比对 `sICM20602Filtered.data==456`、`sArbitratedImu.data.fAcc[2]==540`。
