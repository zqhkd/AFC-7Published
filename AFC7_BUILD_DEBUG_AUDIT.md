# AFC-7 构建、部署与调试环境专项审计报告

> 审计对象：Debug/Release 构建、ELF 生成与部署、remoteproc、OpenOCD、GDB、符号匹配、断点异常
> 焦点：GDB 停 Reset_Handler / bkpt #0 / AngularVelocityCtrlLoop 断点不命中

---

## 1. Debug/Release 构建流程

| 任务 | 标签 | 构建类型 | 输出目录 |
|------|------|---------|---------|
| 0.1 | Build M33 Debug Firmware | `-DCMAKE_BUILD_TYPE=Debug` | `CM33/build` |
| 1 | Build & Deploy M33 (Release) | `-DCMAKE_BUILD_TYPE=Release` | `CM33/build` |
| 3 | Release-Dbg | `-DCMAKE_BUILD_TYPE=ReleaseDbg` | `CM33/build` |

**结论（问题1）**：Debug / Release / ReleaseDbg **三者共用 `CM33/build` 目录**。切换构建类型时 CMake 会在同一缓存上重新配置，可能复用旧 CMakeCache、残留旧目标对象，导致“本机以为在编 Release，实际链接了 Debug 对象”或反之。

---

## 2. bkpt #0 与 Debug 宏

`main.c:105-107`：
```c
#ifdef __AFC7_DEBUG_MODE__
  __asm volatile ("bkpt #0");
#endif
```
- `__AFC7_DEBUG_MODE__` 由 `-DCMAKE_BUILD_TYPE=Debug` 激活（见 `gcc-arm-none-eabi.cmake` 分支）。
- 该 `bkpt #0` 是 `main()` 的**第一条指令**，位于 `HAL_Init()` 之前。
- **现象归因**：Debug 版固件运行后，CPU 复位→Reset_Handler→进入 `main()`→立即 `bkpt #0` 触发调试异常，GDB “Continue 后停在 bkpt #0” 即为命中此断点，**不是 HardFault、不是跑飞**。

---

## 3. GDB / OpenOCD 断点异常

| 现象 | 直接原因 | 证据 |
|------|---------|------|
| GDB 停 Reset_Handler 附近 | `launch.json` `runToEntryPoint: "Reset_Handler"` | `launch.json:7` |
| Continue 后停 `bkpt #0` | `main.c:105-107` Debug 宏 | `main.c` |
| AngularVelocityCtrlLoop 断点不命中 | ① 断点打在 `MemsImuPro.c`/驱动等 `#pragma GCC optimize("O2")` 或 `__attribute__((optimize("O2")))` 文件，O2 内联/重排导致行断点失效；② 当前 ELF 与 GDB 符号文件不同步（共用 build 目录）；③ TIM12 中断优先级 0，FreeRTOS 无法抢占，断点打断点重入 | 见下 |

### 3.1 局部 O2 对调试的影响
- `MemsImuPro.c:12` `#pragma GCC optimize("O2")`。
- `ICM42688.c:407` / `ICM20602.c:449` `__attribute__((optimize("O2")))`。
- Debug(-O0) 下这些文件被强制 O2 → 变量被寄存器化/内联，**局部变量（如滤波状态 d1/d2、中间量）单步观察值不可靠**，行断点可能落在被合并/重排的指令上。这解释了“观察变量异常”与“断点不命中”。

### 3.2 OpenOCD 重复实例
- `tasks.json` 任务 `0.3 Auto Launch OpenOCD Gateway` 以 `isBackground` 启动一个 OpenOCD（监听 3334）。
- `launch.json` 的 cortex-debug 又通过 `serverpath: afc7OpenOcd.sh` 启动另一个 OpenOCD。
- 两个 OpenOCD 若同时挂 ST-Link，可能争抢调试口，导致 attach/断点异常。任务 `3` 里也显式 `pkill -x openocd` 再起，说明作者已知此冲突。

### 3.3 OpenOCD 与 remoteproc 双重复位
- 部署任务 `1/0.4/3` 均通过 `echo stop/start > /sys/class/remoteproc/remoteproc0/state` 复位并唤醒 M33。
- 若随后又用 OpenOCD `monitor halt` 复位 M33，会与 remoteproc 的生命周期管理打架，导致“remoteproc 报 running 但实际 CPU 被 halt”。

---

## 4. ELF 生成、部署与符号匹配

| 步骤 | 结论 | 证据 |
|------|------|------|
| 本地编译成功 | `AFCTarget/CM33/build/AFCTarget.elf` 存在 | `find` |
| scp 上传 | 任务 1/0.4/3 均 `scp .../AFCTarget.elf /lib/firmware/` | tasks.json |
| remoteproc 报 running | `echo start > state` | tasks.json |
| 板端实际运行最新 ELF | **未核实**（需 `md5sum` 比对板端与本地） | — |
| GDB 符号匹配 | **未核实**（`launch.json` `executable` 指向 `CM33/build/...elf`，若该 ELF 已被后续 Release 覆盖，符号即错位） | — |

> 这五项不是同一结论。当前证据仅覆盖“本地编译成功 + scp + remoteproc 启动”，**“板端运行镜像 == 本地最新 ELF == GDB 符号文件”未验证**。

---

## 5. A35 部署

- A35 侧 `AFCLinuxApp/build/AFCLinuxApp` 为本地产物；板上 `~/AFCLinuxApp` 为手工 scp + 直接运行（非 systemd 服务）。
- 风险：`killall` 漏杀旧进程 → 旧进程持续上报旧数据（配合 ARB_ACC_Z “曾几乎不变化”）。

---

## 6. 构建隔离建议（第一轮仅建议，不实施）

```
AFCTarget/CM33/build-debug/      # -DCMAKE_BUILD_TYPE=Debug（含 bkpt 宏，仅调试）
AFCTarget/CM33/build-release/    # -DCMAKE_BUILD_TYPE=Release（实飞/连续运行）
AFCTarget/CM33/build-releasedbg/ # ReleaseDbg（-Os -g3，观测用）
```
配套：
1. tasks.json 三任务分别指定独立 `-B` 构建目录，杜绝共用 CMakeCache。
2. 部署脚本在 `scp` 后校验 `md5sum`（本地 vs 板端）。
3. A35 启动前 `pkill -9 AFCLinuxApp` 并确认无残留；优先改 systemd 单实例。
4. GDB `executable` 始终指向与 `scp` 到 `/lib/firmware` 同一个 ELF 文件。

---

## 7. 附：问题清单

| 严重度 | 问题 | 证据 | 与调试异常的关系 |
|--------|------|------|-----------------|
| 🔴 | Debug/Release 共用 build 目录 | tasks.json 全部 `CM33/build` | 符号/缓存错位 |
| 🔴 | Debug 版 `bkpt #0` 于 main 首行 | `main.c:105-107` | 停 bkpt #0 |
| 🟠 | `runToEntryPoint=Reset_Handler` | `launch.json:7` | 停 Reset_Handler |
| 🟠 | 滤波/驱动局部 O2 | `MemsImuPro.c:12` 等 | 断点不命中/观察异常 |
| 🟠 | 双 OpenOCD 实例 | tasks 0.3 + launch serverpath | 调试口争抢 |
| 🟡 | scp 后未校验 md5 / A35 无单实例 | tasks.json | 板上旧镜像/重复进程 |
