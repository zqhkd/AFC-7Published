#!/usr/bin/env bash
# ============================================================================
#  migrate-installer.sh — AFC-7 开发环境迁移安装器
# ----------------------------------------------------------------------------
#  用途：自动化执行 readme.md §1.8《旧版环境无缝迁移指南》，把遗留的
#        `myir_sdk` 命名规范环境，无损迁移到新版 `.afc7_env` + `.profile`
#        标准化架构，并清理因硬编码绝对路径导致的编译缓存残留。
#
#  迁移四步（幂等，可安全重复执行）：
#    ① 物理目录更名 : ~/myir_sdk  →  ~/st_mp2_sdk
#    ② 剥离旧版耦合 : 清除 ~/.bashrc / ~/.bash_profile / ~/.profile 中的 myir_sdk 引用
#    ③ 部署新架构   : 生成 ~/.afc7_env（缺失时）+ 向 ~/.profile 追加引导链（幂等标记）
#    ④ 清理编译缓存 : 删除引用过期 SDK 绝对路径的 CMake 构建缓存
#
#  用法：
#    ./migrate-installer.sh              # 交互执行（每步确认）
#    ./migrate-installer.sh --dry-run    # 只演练不落盘（首次运行强烈建议先跑这个）
#    ./migrate-installer.sh --yes        # 非交互，自动确认
#    ./migrate-installer.sh --clear-all-builds   # ④ 步改为清空全部应用级构建缓存
#    ./migrate-installer.sh --help       # 查看帮助
#
#  设计红线：
#    - 幂等：每步先探测现状，已达标即跳过，可反复执行。
#    - 安全：任何落盘前先备份（~/.bashrc 等），SDK 目录只改名不删除。
#    - 多用户自适应：一律使用 $HOME，绝不硬编码具体用户名。
# ============================================================================

set -uo pipefail

# --- 终端颜色 ---
C_RED='\033[0;31m'; C_GREEN='\033[0;32m'; C_YELLOW='\033[0;33m'
C_CYAN='\033[0;36m'; C_BOLD='\033[1m'; C_RESET='\033[0m'

# --- 脚本自定位：仓库根 = 脚本所在目录（可被 AFC7_SYSTEM_ROOT 覆盖） ---
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="${AFC7_SYSTEM_ROOT:-$SCRIPT_DIR}"

# --- 关键路径（多用户自适应） ---
HOME_DIR="${HOME:?HOME 未定义，无法继续}"
OLD_SDK_NAME="myir_sdk"
NEW_SDK_NAME="st_mp2_sdk"
OLD_SDK_DIR="$HOME_DIR/$OLD_SDK_NAME"
NEW_SDK_DIR="$HOME_DIR/$NEW_SDK_NAME"

ENV_TEMPLATE="$REPO_ROOT/.afc7_env.setup"
ENV_FILE="$HOME_DIR/.afc7_env"
PROFILE_FILE="$HOME_DIR/.profile"
PROFILE_MARKER="加载 AFC-7 平台全局环境变量"

# --- 运行标志 ---
DRY_RUN=0
ASSUME_YES=0
CLEAR_ALL_BUILDS=0

# ============================================================================
# 日志辅助函数
# ============================================================================
step()  { echo -e "\n${C_BOLD}${C_CYAN}== $*${C_RESET}"; }
info()  { echo -e "   ${C_CYAN}[·]${C_RESET} $*"; }
ok()    { echo -e "   ${C_GREEN}[✓]${C_RESET} $*"; }
warn()  { echo -e "   ${C_YELLOW}[!]${C_RESET} $*"; }
err()   { echo -e "   ${C_RED}[✗]${C_RESET} $*"; }

confirm() {
  # 非交互（--yes）与演练（--dry-run）直接放行
  [ "$ASSUME_YES" -eq 1 ] && return 0
  [ "$DRY_RUN" -eq 1 ] && return 0
  local ans
  read -r -p "   ${C_BOLD}👉 确认继续？[Y/n] ${C_RESET}" ans
  [[ "${ans:-Y}" =~ ^[Yy]$ ]]
}

usage() {
  cat <<EOF
用法: $0 [选项]

AFC-7 开发环境迁移安装器（旧版 myir_sdk → 新版 st_mp2_sdk）。

选项:
  -n, --dry-run         只演练不落盘，打印将要执行的动作（首次运行强烈建议）
  -y, --yes             非交互模式，所有确认自动回答 Yes
      --clear-all-builds
                        ④ 步改为清空全部应用级 CMake 构建缓存（不仅限于过期 SDK 路径）
  -h, --help            显示本帮助

示例:
  $0 --dry-run
  $0 --yes
EOF
}

# ============================================================================
# 参数解析
# ============================================================================
while [ $# -gt 0 ]; do
  case "$1" in
    -n|--dry-run)        DRY_RUN=1; shift ;;
    -y|--yes)            ASSUME_YES=1; shift ;;
    --clear-all-builds)  CLEAR_ALL_BUILDS=1; shift ;;
    -h|--help)           usage; exit 0 ;;
    *) echo "未知参数: $1（--help 查看帮助）" >&2; exit 2 ;;
  esac
done

# ============================================================================
# 解析当前 SDK 绝对路径（用于陈旧缓存判定）
#   优先级：环境变量 ST_MP2_SDK_PATH → ~/.afc7_env → 默认 $HOME/st_mp2_sdk
# ============================================================================
resolve_sdk_path() {
  local raw=""
  if [ -n "${ST_MP2_SDK_PATH:-}" ]; then
    raw="$ST_MP2_SDK_PATH"
  elif [ -f "$ENV_FILE" ] && grep -q 'ST_MP2_SDK_PATH' "$ENV_FILE" 2>/dev/null; then
    raw="$(grep -oE 'ST_MP2_SDK_PATH=.*' "$ENV_FILE" | head -1 | sed -E 's/^ST_MP2_SDK_PATH="?([^"]*)"?$/\1/')"
  fi
  [ -z "$raw" ] && raw="$HOME_DIR/$NEW_SDK_NAME"
  raw="${raw//\$HOME/$HOME_DIR}"   # 展开 $HOME 字面量
  raw="${raw/#\~/$HOME_DIR}"       # 展开 ~ 前缀
  raw="${raw%/}"                   # 去掉尾部斜杠
  echo "$raw"
}

# ============================================================================
# ① 物理目录更名：~/myir_sdk → ~/st_mp2_sdk
# ============================================================================
migrate_sdk_dir() {
  step "① 物理目录更名：~/$OLD_SDK_NAME → ~/$NEW_SDK_NAME"
  if [ -e "$OLD_SDK_DIR" ]; then
    if [ -e "$NEW_SDK_DIR" ]; then
      warn "新旧 SDK 目录同时存在，为防覆盖不自动合并："
      echo "      旧: $OLD_SDK_DIR"
      echo "      新: $NEW_SDK_DIR"
      warn "请人工核对后，保留 ~/$NEW_SDK_NAME、移除/合并 ~/$OLD_SDK_NAME，再重跑本脚本。"
      return 0
    fi
    info "发现旧目录 $OLD_SDK_DIR"
    if ! confirm; then info "已跳过目录更名。"; return 0; fi
    if [ "$DRY_RUN" -eq 1 ]; then
      echo "   [dry-run] mv \"$OLD_SDK_DIR\" \"$NEW_SDK_DIR\""
    elif mv "$OLD_SDK_DIR" "$NEW_SDK_DIR"; then
      ok "已更名 → $NEW_SDK_DIR"
    else
      err "更名失败（权限？），请手动执行: mv \"$OLD_SDK_DIR\" \"$NEW_SDK_DIR\""
      return 1
    fi
  else
    info "未发现 ~/$OLD_SDK_NAME，跳过（可能已迁移或全新环境）。"
  fi
}

# ============================================================================
# ② 剥离旧版耦合：清除 myir_sdk 残留引用
# ============================================================================
strip_legacy_refs() {
  step "② 剥离旧版耦合：清除 $OLD_SDK_NAME 残留引用"
  local targets=("$HOME_DIR/.bashrc" "$HOME_DIR/.bash_profile" "$HOME_DIR/.profile")
  local changed=0
  local f
  for f in "${targets[@]}"; do
    [ -f "$f" ] || continue
    if grep -q -i "$OLD_SDK_NAME" "$f"; then
      local bak="$f.bak-migrate-$(date +%Y%m%d%H%M%S)"
      info "检测到 $f 含 $OLD_SDK_NAME 引用"
      if [ "$DRY_RUN" -eq 1 ]; then
        echo "   [dry-run] 备份至 $bak 后，删除含 '$OLD_SDK_NAME' 的行"
        changed=1
        continue
      fi
      cp -p "$f" "$bak"
      local tmp; tmp="$(mktemp)"
      grep -v -i "$OLD_SDK_NAME" "$f" > "$tmp"
      cat "$tmp" > "$f"
      rm -f "$tmp"
      ok "已清理 $f（原文件备份: $bak）"
      changed=1
    fi
  done
  [ "$changed" -eq 0 ] && info "未发现 $OLD_SDK_NAME 残留引用，跳过。"
}

# ============================================================================
# ③ 部署新架构：~/.afc7_env + ~/.profile 引导链
# ============================================================================
deploy_env_and_profile() {
  step "③ 部署新架构：~/.afc7_env + ~/.profile 引导链"

  # 3a. ~/.afc7_env（缺失时由仓库模板生成，已存在则不覆盖）
  if [ -f "$ENV_FILE" ]; then
    info "已存在 $ENV_FILE，保留现状（不覆盖板卡 IP/用户名等个性化设置）。"
  elif [ -f "$ENV_TEMPLATE" ]; then
    if ! confirm; then
      info "已跳过 .afc7_env 生成。"
    elif [ "$DRY_RUN" -eq 1 ]; then
      echo "   [dry-run] cp \"$ENV_TEMPLATE\" \"$ENV_FILE\""
    else
      cp "$ENV_TEMPLATE" "$ENV_FILE"
      ok "已生成 $ENV_FILE"
      warn "请核对 ST_MP2_SDK_PATH / AFC7_BOARD_IP / AFC7_WSL_USER 是否符合实际。"
    fi
  else
    warn "未找到模板 $ENV_TEMPLATE，跳过 .afc7_env 生成。"
  fi

  # 3b. ~/.profile 引导链（幂等标记，与 SetupWSL2Env.sh 保持一致）
  if grep -q "$PROFILE_MARKER" "$PROFILE_FILE" 2>/dev/null; then
    info "~/.profile 已含 AFC-7 引导链，跳过。"
  elif ! confirm; then
    info "已跳过引导链注入。"
  elif [ "$DRY_RUN" -eq 1 ]; then
    echo "   [dry-run] 向 $PROFILE_FILE 追加引导链"
  else
    cat >> "$PROFILE_FILE" <<'EOF'

# ==========================================
# 加载 AFC-7 平台全局环境变量
# ==========================================
if [ -f "$HOME/.afc7_env" ]; then
    source "$HOME/.afc7_env"
fi
EOF
    ok "已向 $PROFILE_FILE 追加引导链"
  fi
}

# ============================================================================
# ④ 清理编译缓存残留
# ============================================================================
cache_refers_stale_sdk() {
  # 判定单个 CMakeCache.txt / compile_commands.json 是否含过期 SDK 绝对路径
  local f="$1"
  # 1) 旧名 myir_sdk 出现 → 陈旧
  grep -q "$OLD_SDK_NAME" "$f" 2>/dev/null && return 0
  # 2) 引用了 /home/<user>/st_mp2_sdk 绝对路径，但 != 当前 SDK 路径 → 陈旧
  local cur; cur="$(resolve_sdk_path)"
  local ref
  ref="$(grep -oE "/home/[A-Za-z0-9_.-]+/${NEW_SDK_NAME}" "$f" 2>/dev/null | sort -u | head -1)"
  [ -n "$ref" ] && [ "$ref" != "$cur" ] && return 0
  return 1
}

clear_stale_build_caches() {
  step "④ 清理编译缓存残留"
  local cur; cur="$(resolve_sdk_path)"
  info "当前 SDK 路径基准: $cur"
  [ "$CLEAR_ALL_BUILDS" -eq 1 ] && info "模式: 清空全部应用级构建缓存（--clear-all-builds）"

  # 枚举应用级 CMake 构建缓存（排除 BSP 发行包/参考源码/第三方/Cube FW/.git），
  # 按父目录去重：同一构建目录可能同时含 CMakeCache.txt 与 compile_commands.json。
  declare -A build_dirs=()
  local f d
  while IFS= read -r f; do
    if [ "$CLEAR_ALL_BUILDS" -eq 1 ] || cache_refers_stale_sdk "$f"; then
      d="$(dirname "$f")"
      build_dirs["$d"]=1
    fi
  done < <(find "$REPO_ROOT" \( -name CMakeCache.txt -o -name compile_commands.json \) \
             -not -path '*/.git/*' \
             -not -path '*/AFC7-Distribution-*/*' \
             -not -path '*/RefSrc/*' \
             -not -path '*/tinyxml2/*' \
             -not -path '*/MYIR-STM32Cube_FW_MP2_*/*' \
             2>/dev/null)

  if [ ${#build_dirs[@]} -eq 0 ]; then
    ok "未发现需要清理的编译缓存，跳过。"
    return 0
  fi

  local -a dirs=()
  mapfile -t dirs < <(printf '%s\n' "${!build_dirs[@]}" | sort)

  info "发现 ${#dirs[@]} 处需清理的编译缓存（构建目录将被清空、目录保留）："
  for d in "${dirs[@]}"; do
    echo -e "     ${C_YELLOW}•${C_RESET} $d"
  done

  if ! confirm; then info "已取消清理。"; return 0; fi

  for d in "${dirs[@]}"; do
    if [ "$DRY_RUN" -eq 1 ]; then
      echo "   [dry-run] 清空 $d"
      continue
    fi
    find "$d" -mindepth 1 -maxdepth 1 -exec rm -rf {} + 2>/dev/null || true
    ok "已清空 $d"
  done
}

# ============================================================================
# ⑤ 收尾
# ============================================================================
finalize() {
  step "⑤ 收尾：激活与验证"
  echo "   1. （Windows PowerShell）执行: wsl --shutdown"
  echo "   2. 重新打开 Ubuntu 终端后执行: source ~/.profile"
  echo "   3. 验证环境变量:"
  echo "        echo \$ST_MP2_SDK_PATH"
  echo "        echo \$AFC7_BOARD_IP"
  echo "   4. 验证 SDK 释放: ls ~/st_mp2_sdk/environment-setup-cortexa35-ostl-linux"
}

# ============================================================================
# 主流程
# ============================================================================
main() {
  echo -e "${C_BOLD}===================== 🚀 AFC-7 环境迁移安装器 =====================${C_RESET}"
  echo "  仓库根: $REPO_ROOT"
  echo "  家目录: $HOME_DIR"
  [ "$DRY_RUN" -eq 1 ] && echo -e "  模式: ${C_YELLOW}DRY-RUN（不落盘，仅演练）${C_RESET}"
  echo -e "-------------------------------------------------------------------"

  migrate_sdk_dir
  strip_legacy_refs
  deploy_env_and_profile
  clear_stale_build_caches
  finalize

  echo -e "\n${C_GREEN}===================== 🏁 迁移流程结束 =====================${C_RESET}"
}

main
