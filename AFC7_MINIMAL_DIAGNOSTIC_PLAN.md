# AFC-7 最小实机诊断方案

> 目标：一次台架采集（断桨、动力断电，连续 5–10 秒）内，用最小侵入诊断补丁同时排除多个故障假设。
> 原则：不在 TIM12 2kHz 中断内 printf；不改变控制律/滤波/仲裁/数据源；不绕过 SHMReadData；不自动改 MPU/Cache；不自动部署复位。所有改动经用户确认后实施。

---

## 1. 诊断补丁设计（仅静态 volatile 数组，遵循仓库 [[debug-obs-vars-as-array]] 约定）

### 1.1 M33 侧 `AngularVelocityCtrlLoop`（`AFCTask.c`）

在 `case 0/1/2` 三个分片内，以及 `pImu2` 判空处，各累加一个 `volatile uint32_t` 计数器，并在末尾把关键位模式快照进观测数组：

```c
/* 观测数组（新增，仅诊断期） */
volatile uint32_t obsT[16] = {0};
volatile float    obsF[8]  = {0.0f};

/* case 0 写 42688 前 */  obsT[0]++;            /* 42688 写计数 */
/* case 1 写 20602 前 */  obsT[1]++;            /* 20602 写计数 */
/* case 2 写仲裁前  */    obsT[2]++;            /* 仲裁写计数 */
/* pImu2==NULL 时   */    if(pImu2==NULL) obsT[3]++;  /* 20602 判空计数 */

/* 每帧末尾快照（节流到低频即可） */
obsT[4] = g_bUsedOfICM20602;                      /* 20602 初始化标志 */
obsT[5] = (uint32_t)g_bUsedOfICM42688;            /* 42688 初始化标志 */
obsF[0] = s_arbitratedImu.fAcc[2];                /* 仲裁 az（写入源） */
obsF[1] = (pImu2? pImu2->fAcc[2] : 0.0f);         /* 20602 滤波 az（写入源） */
obsF[2] = (pImu1? pImu1->fAcc[2] : 0.0f);         /* 42688 滤波 az（写入源） */
(void)obsT; (void)obsF;
```

> 计数器 `obsT[0..3]` 随运行秒数增长，比较其比值即可判断：若 `obsT[1]==0` 且 `obsT[3]` 持续增长 → **20602 判空**（候选1实锤）；若 `obsT[1]` 正常增长 → 20602 确实在写，转查 ABI/部署。

### 1.2 M33 侧时间戳快照
- `obsT[6] = (uint32_t)(s_arbitratedImu.u64TimeSampleUs & 0xFFFFFFFF);`
- `obsT[7] = (uint32_t)(GetM33StampTimeUs() & 0xFFFFFFFF);`（供判断采样周期是否真的 500μs）

### 1.3 A35 侧 `FetchM33*` 计数
在 `getImuDataByShm` 或三个 `FetchM33*` 入口各加：
```cpp
static volatile uint32_t g_rd42688=0, g_rd20602=0, g_rdArb=0;
static volatile uint32_t g_ok42688=0, g_ok20602=0, g_okArb=0;
```
成功/失败计数，以及 `hdr.LatchFlag`、`hdr.FrameSeq` 快照。

### 1.4 A35 侧原始字节回读（决定性 P3）
直接以 `uint32_t` 读 `g_pShmBase` 偏移 456（20602 data）与 540（arb fAcc[2]）、496（arb header）处 4 字节，看是否随板子转动变化。

---

## 2. 观测矩阵与根因判别

| 观测结果 | 结论指向 |
|---------|---------|
| `obsT[1]==0` 且 `obsT[3]` 增 | 20602 未产生有效样本（`pImu2==NULL`）→ 候选1 |
| `obsT[1]` 增但 A35 `g_ok20602==0` | M33 在写但 A35 读不到 → ABI 错位（候选2）或缓存 |
| M33 `obsF[1]` 变、A35 P3 字节不变 | 跨核地址/缓存问题 |
| A35 P3 字节变、但 `SHMReadData` false | A35 解包字段偏移错（ABI 8B 错位实锤） |
| `obsF[0]`（仲裁 az）≈ `obsF[2]`（42688 az） | 仲裁退化为单路（20602 缺失） |
| `obsF[0]` ≈ (obsF[1]+obsF[2])/2 | 仲裁正常融合双路 |
| `obsT[7]-obsT[6]` 增量 ≈ 500μs | TIM12 确为 2kHz |
| 阶跃 90% 时长 ~30ms | 慢响应 = 25Hz 截止（唯一根因） |
| 阶跃 90% 时长 秒级 | 存在第二因子，继续查 |

---

## 3. 测试步骤

1. 台架：断桨、动力系统断电，仅 M33 + 传感器 + A35 + QGC 上电。
2. 部署带诊断补丁的 **ReleaseDbg**（-Os -g3，不含 bkpt 宏），确认板端 ELF == 本地。
3. 平放静置 2s（建立 −9.8 基线）。
4. 快速绕 Z 轴翻转 90°（az 从 −9.8 → 0），保持 3s，再翻回。
5. 全程 QGC 记录 `ARB_ACC_Z`；A35 侧经 gdb attach 或日志读 `g_ok*/g_rd*` 计数；M33 侧经 gdb attach 读 `obsT/obsF`。
6. 结束采集，分析 §2 判别矩阵。

---

## 4. 性能影响与恢复

| 补丁 | 影响 |
|------|------|
| M33 计数器/快照 | 每帧 +几十周期，远小于 263μs 内环，可忽略；不改变控制律数据 |
| A35 计数器 | 微秒级，可忽略 |
| 恢复 | 诊断宏（如 `AFC7_DIAG_OBS`）包裹，改回后零足迹（参照现有 `_TEST_TIME_STUB` 模式） |

---

## 5. 如何区分根因（一次实验多假设）

- **慢响应是否为 25Hz**：阶跃 90% 时长实测，~30ms 即确认，秒级即排除并另查。
- **20602 失败是 pImu2 还是 ABI**：`obsT[1]` vs `g_ok20602` vs A35 P3 字节，三者交叉唯一锁定。
- **缓存一致性**：A35 P3 字节是否随 M33 `obsF` 变化（M33 变而 A35 字节不变 → 缓存/地址）。
- **部署不同步**：两侧 `md5sum` + offsetof 检查（`sICM20602Filtered.data==456`，`fAcc[2]==540`）。

---

## 6. 附：两侧 offsetof 检查要点（复用现有审计 §8 思路）

- M33/A35 各自编译一个小工具，打印 `offsetof(TAFC7SharedMemMap, m33MonitorPart)`、`offsetof(TSHMImuPacket, sICM20602Filtered)`、`offsetof(TSHMImuFilteredChannel, data)`、`offsetof(TImuData, fAcc)`。
- 合成 `sICM20602Filtered.data` 绝对偏移 = 384+56+16 = **456**；`sArbitratedImu.data.fAcc[2]` = 496+16+28 = **540**。
- 任一侧 ≠ 该值 → 该侧头文件与当前 `Common/` 不一致（8B 错位直接证据）。
