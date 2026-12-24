#!/usr/bin/env bash
# ============================================================================
# jointtest_archive.sh —— 联调仲裁场景 F1~F4：一键「归档 + 解码 + 打印」
#
# 用法（AFCTarget 目录下）：
#     ./jointtest_archive.sh F1     # RC 先开机、SE 低
#     ./jointtest_archive.sh F2     # RC 先开机、SE 非低
#     ./jointtest_archive.sh F3     # RC 后开机（QGC 全权→夺权）
#     ./jointtest_archive.sh F4     # QGC 后连接
#   （也接受 1~4，自动归一化为 F1~F4）
#
# 产出（doc/jointtest/ 下）：
#   <场景>_obs.bin / <场景>_modeW.bin / <场景>_mode.bin   ← 原始二进制归档
#   <场景>_obs.txt                                        ← obs_corr 快照解码
#   <场景>_mode.txt                                       ← s_modeTrace 时间序表格（贴给 AI）
# ============================================================================
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$SCRIPT_DIR/doc"
DST_DIR="$SCRIPT_DIR/doc/jointtest"

SCN="${1:-}"
SCN="$(printf '%s' "$SCN" | tr 'a-z' 'A-Z')"
case "$SCN" in
    F1|1) SCN="F1" ;;
    F2|2) SCN="F2" ;;
    F3|3) SCN="F3" ;;
    F4|4) SCN="F4" ;;
    *) echo "用法: $0 <F1|F2|F3|F4>" >&2
       echo "  F1=RC先开机SE低  F2=RC先开机SE非低  F3=RC后开机  F4=QGC后连接" >&2
       exit 1 ;;
esac

mkdir -p "$DST_DIR"

cp_arch() {
    local src="$1" dst="$2" sp="$SRC_DIR/$1" dp="$DST_DIR/$2"
    if [[ ! -s "$sp" ]]; then
        echo "✗ $src 缺失或为空 —— 请先 source doc/fly_dump_bin.gdb" >&2
        return 1
    fi
    cp -f "$sp" "$dp"
    printf '✓ %-16s → doc/jointtest/%-18s (%s B)\n' "$src" "$dst" "$(stat -c%s "$dp")"
}

fail=0
cp_arch "obs_corr.bin"   "${SCN}_obs.bin"   || fail=1
cp_arch "modeTraceW.bin" "${SCN}_modeW.bin" || fail=1
cp_arch "modeTrace.bin"  "${SCN}_mode.bin"  || fail=1

if [[ $fail -ne 0 ]]; then
    echo "归档不完整，请先补 dump 后重跑本命令。" >&2
    exit 1
fi

echo ""
echo "========== 解码快照 obs_corr（落盘 ${SCN}_obs.txt）=========="
python3 "$SCRIPT_DIR/doc/decode_obs.py" "$DST_DIR/${SCN}_obs.bin" | tee "$DST_DIR/${SCN}_obs.txt"

echo ""
echo "========== 解码时间历程 s_modeTrace（落盘 ${SCN}_mode.txt，贴给 AI）=========="
python3 "$SCRIPT_DIR/doc/decode_mode.py" "$DST_DIR/${SCN}_mode.bin" | tee "$DST_DIR/${SCN}_mode.txt"

echo ""
echo "场景 ${SCN} 完成：归档 + 解码已落盘 doc/jointtest/${SCN}_*.bin / ${SCN}_*.txt"
echo "下一场景：重新上电 → 跑操作序列 → 中断 → source doc/fly_dump_bin.gdb → ./jointtest_archive.sh <场景>"
