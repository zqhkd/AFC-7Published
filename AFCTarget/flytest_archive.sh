#!/usr/bin/env bash
# ============================================================================
# flytest_archive.sh —— 归档一次 fly_dump_bin.gdb 的三份 bin 到 doc/flytest/<场景>_*.bin
#
# 用法（在 AFCTarget 目录下，或任意目录，脚本会自动定位自身目录）：
#     ./flytest_archive.sh A      # 场景 A：起飞/油门
#     ./flytest_archive.sh B      # 场景 B：俯仰 拉→推
#     ./flytest_archive.sh C      # 场景 C：滚转 右→左
#     ./flytest_archive.sh D      # 场景 D：偏航 右→左
#     ./flytest_archive.sh E      # 场景 E：晃动姿态
#
# 归档后三份源 bin 仍保留在 doc/ 下，下次 source doc/fly_dump_bin.gdb 会覆盖它们，
# 所以「dump → 归档 → 下一组」循环不会丢数据。
# ============================================================================
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$SCRIPT_DIR/doc"
DST_DIR="$SCRIPT_DIR/doc/flytest"

SCN="${1:-}"
SCN="$(printf '%s' "$SCN" | tr 'a-z' 'A-Z')"

if [[ -z "$SCN" || ! "$SCN" =~ ^[A-Z]$ ]]; then
    echo "用法: $0 <场景字母 A~Z>" >&2
    echo "  A=油门  B=俯仰拉推  C=滚转左右  D=偏航左右  E=晃动姿态" >&2
    exit 1
fi

mkdir -p "$DST_DIR"

cp_arch() {
    local src="$1" dst="$2" sp="$SRC_DIR/$1" dp="$DST_DIR/$2"
    if [[ ! -s "$sp" ]]; then
        echo "✗ $src 缺失或为空 —— 请先执行 source doc/fly_dump_bin.gdb" >&2
        return 1
    fi
    cp -f "$sp" "$dp"
    printf '✓ %-18s → doc/flytest/%-16s (%s B)\n' "$src" "$dst" "$(stat -c%s "$dp")"
}

fail=0
cp_arch "obs_corr.bin"  "${SCN}_obs.bin"   || fail=1
cp_arch "flytraceW.bin" "${SCN}_W.bin"     || fail=1
cp_arch "flytrace.bin"  "${SCN}_trace.bin" || fail=1

if [[ $fail -ne 0 ]]; then
    echo "归档不完整，请先补 dump 后重跑本命令。" >&2
    exit 1
fi
echo "场景 ${SCN} 归档完成，可继续下一组（上锁→解锁→做动作→中断→dump→归档）。"
