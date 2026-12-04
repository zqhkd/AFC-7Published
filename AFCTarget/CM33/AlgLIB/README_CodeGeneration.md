# AlgLIB — Simulink / AI 代码生成替换指南

本文档说明如何用 Simulink Embedded Coder 或 AI 辅助生成的代码**原位替换** AFC-7 的
角速度控制律与控制分配器，同时不破坏 M33 硬实时底座、DevLIB 与 TIM12 ISR。

---

## 1. 长期稳定 ABI/API 契约（不可破坏）

| 契约项 | 内容 |
|--------|------|
| 控制律接口 | `TAfcRateCtrlIfc`（`AFCRateCtrlTypes.h`），方法表 `init/reset/step`，显式上下文 |
| 控制分配器接口 | `TAfcAllocIfc`（`AFCControlAllocator.h`），方法表 `init/reset/step` |
| 输入 | `TAfcRateCtrlInput`（显式传入：设定值/测量/dt/分配器残差/flags） |
| 输出 | `TAfcRateCtrlOutput`（显式返回：三轴力矩指令 + status） |
| 持久状态 | 全部在上下文结构体（`TAfcRatePidState` / `TAfcAllocState`），无全局/静态算法态 |
| 数组 | 固定尺寸（`float[3]`、`float[AFC_ACT_MAX_MOTORS]`） |

**铁律**：生成代码只能替换 `AlgLIB` 内算法实现，不得：
1. 修改 `DevLIB`（执行机构/设备驱动）；
2. 修改 TIM12 ISR（`stm32mp2xx_it.c` / `AFCTask.c` 的 `AngularVelocityCtrlLoop`）；
3. 直接访问 HAL / CMSIS 设备寄存器 / FreeRTOS / SHM / DMA；
4. 使用递归 / 动态内存 / 隐藏静态状态 / 依赖内部变量名或文件名。

---

## 2. 替换方法

### 2.1 生成代码应满足的约束
- C99（工程 `CMAKE_C_STANDARD 11`，但保持 C99 兼容即可）；
- `float` 为主计算类型（硬浮点 ABI：`-mfloat-abi=hard -mfpu=fpv5-sp-d16`）；
- 无 `malloc/free`、无递归、无全局积分器；
- `init/reset/step` 三函数，全部显式传参。

### 2.2 适配器封装（推荐做法）
不要直接改生成代码，而是写一个薄适配器（如 `AFCRateCtrlGeneratedAdapter.c`），把生成代码的
`*_initialize()` / `*_step()` 包成 `TAfcRateCtrlIfc` 的三个方法：

```c
/* AFCRateCtrlGeneratedAdapter.c 示例骨架 */
#include "AFCRateCtrlInterface.h"
#include "my_generated_model.h"   /* 生成代码头，仅算法层可见 */

uint32_t GenAdapterInit(TAfcRateCtrlIfc *self, const void *param, void *state)
{ (void)self; (void)param; my_generated_model_initialize(); return AFC_RATE_STATUS_OK; }

uint32_t GenAdapterReset(TAfcRateCtrlIfc *self)
{ (void)self; my_generated_model_initialize(); return AFC_RATE_STATUS_OK; }

uint32_t GenAdapterStep(TAfcRateCtrlIfc *self, const TAfcRateCtrlInput *in, TAfcRateCtrlOutput *out)
{
    (void)self;
    /* 把 TAfcRateCtrlInput → 生成代码的输入总线（固定尺寸、显式拷贝） */
    /* 调 my_generated_model_step(...) */
    /* 把生成代码的输出 → TAfcRateCtrlOutput（含 status 清 0） */
    out->momentCmdNorm[0] = /* ... */;
    out->status = AFC_RATE_STATUS_OK;
    return out->status;
}
```

### 2.3 编译期选择实现
在 `AFCRateCtrlInterface.h` 中把 `AFC_RATE_CTRL_IMPL_SELECT` 改为
`AFC_RATE_CTRL_IMPL_GEN`，并在 `AfcRateCtrlBindDefault` 的 `switch` 中加入 `GEN` 分支
绑定适配器（或在 `AFCRateCtrlLoop.c` 中直接 `Bind` 适配器）。

---

## 3. 目录放置

```text
CM33/AlgLIB/
  Inc/
    AFCRateCtrlTypes.h        # ABI 契约（勿改）
    AFCRateCtrlInterface.h    # 抽象接口 + 编译期选择（改此处切换实现）
    AFCRateCtrlPID.h          # 参考实现（可被替换，勿删除）
    <my_generated_model.h>    # Simulink 生成头文件放这里
  Src/
    AFCRateCtrlGeneratedAdapter.c   # 适配器放这里
    <my_generated_model.c>          # Simulink 生成源文件放这里
```

CMake 已用 `file(GLOB_RECURSE ... AlgLIB/Src/*.c)` 自动收录 `AlgLIB/Src` 下所有 `.c`，
新增文件**无需改 CMake**。

---

## 4. 验证流程（生成代码与手写 PID 同等待遇）

1. **PC 单元测试**：把适配器纳入 `tests/test_alg.c`，跑通与手写 PID 相同的
   零误差/阶跃/积分限幅/抗饱和/NaN/dt 异常/Reset/多实例 用例（`tests/Makefile`）。
2. **SIL 仿真**：用 `AfcQuadAllocDefaultXMatrix` + 零设定值注入，验证生成代码输出的
   力矩指令与残差反馈语义一致。
3. **M33 编译 + 静态检查**：`cmake . && make`，确认 `-Wall` 无警告、`.su` 栈用量可控。
4. **DWT 时序测试**：在 `AFCRateCtrlLoop.c` 的 `s_rateCtrlObs[]` 读取 PID/分配/全链周期，
   确认 WCET 满足 500µs 预算（当前仅静态指令数估算，硬件实测待 JTAG）。
5. **安全验证**：Shadow Mode（`AFC_RATE_CTRL_SHADOW_MODE=1`）下先跑满，观察
   `s_rateCtrlObs[6]/[7]` 的 status，确认无 `NON_FINITE_IN/DT_INVALID` 后，再经明确授权
   关闭 Shadow Mode + 打开 `AFC_RATE_CTRL_ACTUATOR_ENABLE` 上真实台架。

---

## 5. 运行时安全切换预留（本阶段不实现）

`TAfcRateCtrlIfc` / `TAfcAllocIfc` 的方法表已为「运行时热切换」预留了结构上的可能
（不同实现各自独立 context + 静态注册）。但 ISR 内热切换不在本阶段范围；
切换只能在 `init/reset` 阶段进行，且必须满足：
- 新实现状态经 `init` 完整建立；
- 切换瞬间执行 `reset` 清空积分/滤波态，避免输出跳变；
- 切换前后 `AFC_RATE_CTRL_SHADOW_MODE` 保持开启直至验证完成。
