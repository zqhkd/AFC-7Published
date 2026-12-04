#!/bin/bash
BASE_VER="V2.07"
DATE_SUFFIX=$(date '+%y%m%d')
PROJ_VER="${BASE_VER}.${DATE_SUFFIX}"

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT_DIR=$(dirname "${SCRIPT_DIR}")

OUT_HEADER="${ROOT_DIR}/CM33/Core/Inc/AutoFileId.h"
MAP_FILE="${ROOT_DIR}/AFC7CFunEnCodeMap.txt"
FUNC_ID_STORE="${SCRIPT_DIR}/.func_id_persist.txt"
NOW=$(date '+%Y-%m-%d %H:%M:%S')
CUR_ID=1

cat > "$OUT_HEADER" <<EOF
// Auto Generated, DO NOT EDIT MANUALLY
#ifndef AUTO_FILE_ID_H
#define AUTO_FILE_ID_H
#define GLOBAL_FILE_ID  (${CUR_ID}U)
#endif
EOF

> "$MAP_FILE"
cat >> "$MAP_FILE" <<EOM
===== AFC7 M33 编码映射表 =====
工程版本: ${PROJ_VER}
编译时间: ${NOW}
================================
【文件映射 FileNo --> 文件名】
EOM

# 提取文件编号，排版正常
find "${ROOT_DIR}/CM33" -type f -name "*.c" -print0 | while IFS= read -r -d '' cfile
do
    raw_line=$(grep '#define\s*CURRENT_FILE_NO' "$cfile" 2>/dev/null || true)
    if [ -n "$raw_line" ]; then
        fid=$(echo "$raw_line" | tr -d '\r\n' | grep -oP '\K\d+$')
        path=$(echo "$cfile" | tr -d '\r\n')
        if [ -n "$fid" ]; then
            echo "FILE_ID:${fid} --> ${path}" >> "$MAP_FILE"
        fi
    fi
done

echo -e "\n【函数映射 FuncID --> 文件路径:函数名】" >> "$MAP_FILE"

TMP_RAW=$(mktemp /tmp/fdef_raw.XXXXXX)
> "$TMP_RAW"

# 精准提取 FUNC_DEF_ID(函数名) 内部名字，无任何复杂解析
find "${ROOT_DIR}/CM33" -type f -name "*.c" -print0 | while IFS= read -r -d '' src
do
    grep -oP 'FUNC_DEF_ID\(\s*\K[\w]+(?=\s*\))' "$src" 2>/dev/null | sort -u | while read fn
    do
        echo "${src}:${fn}" >> "$TMP_RAW"
    done
done

# 持久化ID逻辑不变
[ ! -f "$FUNC_ID_STORE" ] && > "$FUNC_ID_STORE"
declare -A old_map
max_fid=0
while IFS='|' read -r key fid || [ -n "$key" ]; do
    fid=$(echo "$fid" | tr -d '\r')
    if [[ "$fid" =~ ^[0-9]+$ ]]; then
        old_map["$key"]=$fid
        (( fid > max_fid )) && max_fid=$fid
    fi
done < "$FUNC_ID_STORE"

new_store=""
cur_fid=$max_fid

sort -u "$TMP_RAW" | while IFS= read -r entry; do
    [[ -z "$entry" ]] && continue
    fpath="${entry%%:*}"
    fname="${entry#*:}"
    key="${fpath}|${fname}"
    if [[ -n "${old_map[$key]}" ]]; then
        assign="${old_map[$key]}"
    else
        ((cur_fid++))
        assign="$cur_fid"
    fi
    echo "FUNC_ID:${assign}--> ${fpath}:${fname}" >> "$MAP_FILE"
    new_store+="${key}|${assign}"$'\n'
done

echo "$new_store" > "$FUNC_ID_STORE"
rm -f "$TMP_RAW"
echo "[Success] 映射表生成完成: ${MAP_FILE}"