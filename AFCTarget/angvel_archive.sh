#!/usr/bin/env bash
# ============================================================================
# angvel_archive.sh —— 角速率控制回路测试场景 P1/P2/P3：一键「归档 + 解码 + 打印」
#
# 用法（AFCTarget 目录下）：
#     ./angvel_archive.sh P1     # 水平静置
#     ./angvel_archive.sh P2     # Y 轴向下
#     ./angvel_archive.sh P3     # X 轴向下
#   （也接受 1~3，自动归一化为 P1~P3）
#
# 前置：已中断目标并执行 source doc/angvel_dump_bin.gdb
#       （生成 doc/perf_stats.bin + doc/obs_corr.bin）
#
# 产出（doc/TAngVelCtrLoop/ 下）：
#   <场景>_perf.bin / <场景>_obs.bin     ← 原始二进制归档
#   <场景>_perf.txt                     ← perf_stats 时间指标解码（贴给 AI）
#   <场景>_obs.txt                      ← obs_corr 正确性观测解码（贴给 AI）
# ============================================================================
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$SCRIPT_DIR/doc"
DST_DIR="$SCRIPT_DIR/doc/TAngVelCtrLoop"

SCN="${1:-}"
SCN="$(printf '%s' "$SCN" | tr 'a-z' 'A-Z')"
case "$SCN" in
    P1|1) SCN="P1" ;;
    P2|2) SCN="P2" ;;
    P3|3) SCN="P3" ;;
    *) echo "用法: $0 <P1|P2|P3>" >&2
       echo "  P1=水平静置  P2=Y轴向下  P3=X轴向下" >&2
       exit 1 ;;
esac

mkdir -p "$DST_DIR"

cp_arch() {
    local src="$1" dst="$2" sp="$SRC_DIR/$1" dp="$DST_DIR/$2"
    if [[ ! -s "$sp" ]]; then
        echo "✗ $src 缺失或为空 —— 请先 source doc/angvel_dump_bin.gdb" >&2
        return 1
    fi
    cp -f "$sp" "$dp"
    printf '✓ %-16s → doc/TAngVelCtrLoop/%-16s (%s B)\n' "$src" "$dst" "$(stat -c%s "$dp")"
}

fail=0
cp_arch "perf_stats.bin" "${SCN}_perf.bin" || fail=1
cp_arch "obs_corr.bin"  "${SCN}_obs.bin"  || fail=1

if [[ $fail -ne 0 ]]; then
    echo "归档不完整，请先补 dump 后重跑本命令。" >&2
    exit 1
fi

echo ""
echo "========== 解码时间指标 perf_stats（落盘 ${SCN}_perf.txt）=========="
python3 "$SCRIPT_DIR/doc/decode_angvel.py" perf "$DST_DIR/${SCN}_perf.bin" | tee "$DST_DIR/${SCN}_perf.txt"

echo ""
echo "========== 解码正确性观测 obs_corr（落盘 ${SCN}_obs.txt）=========="
python3 "$SCRIPT_DIR/doc/decode_angvel.py" obs "$DST_DIR/${SCN}_obs.bin" | tee "$DST_DIR/${SCN}_obs.txt"

echo ""
echo "场景 ${SCN} 完成：归档 + 解码已落盘 doc/TAngVelCtrLoop/${SCN}_*.bin / ${SCN}_*.txt"
echo "下一场景：monitor reset halt → 摆姿态 → continue ≥10s → interrupt → source doc/angvel_dump_bin.gdb → ./angvel_archive.sh <场景>"
