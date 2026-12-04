# AFC7ToolApp —— A35 侧独立诊断工具集

本目录存放**独立运行的调试/诊断工具**，各自带自己的 `main()`，**不参与
AFCLinuxApp 主程序编译**（主程序的 `file(GLOB "*.c")` 不会扫描本子目录）。

## 工具清单

| 工具 | 用途 | 用法 |
|------|------|------|
| `ddr_probe` | 逐地址探测 M33 carveout / DDR 物理地址可读性（定位硬件总线故障） | `./ddr_probe` 或 `./ddr_probe <addr>` |
| `shm_evtlog_dump` | 读 M33 事件日志环形队列（SHM 分区11 @0x812FB8C0）并解码打印 | `./shm_evtlog_dump` |

## 编译

```sh
cd AFC7ToolApp
./build.sh
```

或手动（需先 source Yocto SDK 环境）：

```sh
source /home/zqhkd/st_mp2_sdk/environment-setup-cortexa35-ostl-linux
${CC} -O2 -o ddr_probe        ddr_probe.c
${CC} -O2 -o shm_evtlog_dump  shm_evtlog_dump.c
```

## 注意事项

- 两者均通过 `open("/dev/mem") + mmap` 直读物理内存，运行前确保 A35 侧没有
  `AFCLinuxApp` 同时在操作 SHM（尤其 `shm_evtlog_dump`，避免与主程序竞争消费日志）。
- **禁止**用同样方式读 `0x44000014`（BSEC UID），会致 A35 复位；应走 DT
  `serial-number`/`nvmem`。本工具默认地址均为 SHM/DDR 区，不在禁止清单内。
