#!/usr/bin/env bash
# ============================================================================
# jointtest_archive.sh <场景名> —— AFC-7 联调仲裁测试（T1 模式矩阵 / F1~F4 仲裁）归档+解码
# 从 AFCTarget/doc/ 读取 fly_dump_bin.gdb 落盘的 3 个二进制，归档到 doc/jointtest/，
# 并解码快照(obs_corr)与时间序(s_modeTrace)落盘同名 .txt + 打印到终端。
#
# 用法： ./jointtest_archive.sh T1        （T1 模式分派矩阵）
#       ./jointtest_archive.sh F1         （F1~F4 仲裁场景）
# ============================================================================
set -euo pipefail

NAME="${1:?用法: jointtest_archive.sh <T1|F1|F2|F3|F4>}"

DOC="/home/zqhkd/AFC-7/AFCTarget/doc"
OUT="$DOC/jointtest"
mkdir -p "$OUT"

# 1) 归档（源：fly_dump_bin.gdb 落盘产物）
for src in obs_corr.bin modeTrace.bin modeTraceW.bin; do
    if [[ ! -f "$DOC/$src" ]]; then
        echo "❌ 缺少 $DOC/$src —— 请先中断后 source doc/fly_dump_bin.gdb" >&2
        exit 1
    fi
done
cp "$DOC/obs_corr.bin"   "$OUT/${NAME}_obs.bin"
cp "$DOC/modeTrace.bin"  "$OUT/${NAME}_mode.bin"
cp "$DOC/modeTraceW.bin" "$OUT/${NAME}_modeW.bin"

# 2) 解码落盘 + 打印
echo "==================== 快照 obs_corr（${NAME}） ===================="
python3 "$DOC/decode_obs.py"  "$OUT/${NAME}_obs.bin"  | tee "$OUT/${NAME}_obs.txt"

echo
echo "==================== 时间序 s_modeTrace（${NAME}，10Hz） ===================="
python3 "$DOC/decode_mode.py" "$OUT/${NAME}_mode.bin" | tee "$OUT/${NAME}_mode.txt"

echo
echo "✅ 已归档并解码："
echo "   $OUT/${NAME}_{obs,mode,modeW}.bin"
echo "   $OUT/${NAME}_{obs,mode}.txt"
