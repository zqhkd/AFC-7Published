#!/bin/sh
# 独立编译 AFC7ToolApp 下的 A35 诊断工具（不链接 MAVSDK，仅标准 C + mmap）
set -e

# 需要 Yocto SDK 环境（提供 CC / aarch64 交叉工具链）
if [ -z "$CC" ] && [ -f /home/zqhkd/st_mp2_sdk/environment-setup-cortexa35-ostl-linux ]; then
    . /home/zqhkd/st_mp2_sdk/environment-setup-cortexa35-ostl-linux
fi

CC=${CC:-aarch64-ostl-linux-gcc}

${CC} -O2 -o ddr_probe       ddr_probe.c
${CC} -O2 -o shm_evtlog_dump shm_evtlog_dump.c

echo "OK: ddr_probe shm_evtlog_dump"
