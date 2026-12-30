#!/bin/sh
# =============================================================================
# AFC-7 飞控板启动 / 配置一体化管理脚本
#   —— A35 / M33 两个核完全解耦，各团队独立调试，最终一键合并自启。
#
# 子命令：
#   enable / on     开启「A35 + M33」开机自启（最终部署；A35 自动重启）
#   disable / off   关闭「A35 + M33」开机自启（无参数默认 = off，调试友好）
#   noauto          只关开机自启，不停止当前进程
#   a35-start/stop  单独启停 A35（A35 团队调试；经 systemd 托管 + 崩溃自动重启）
#   m33-start/stop  单独启停 M33（M33 团队调试；直接 remoteproc，不碰 A35）
#   serial          切换地面站连接为 J15/USART2 串口（释放控制台 + 建开关 + 重启）
#   net             恢复地面站连接为网口（恢复控制台 + 删开关 + 重启）
#   mavlink-on      控制台已释放时，仅建串口开关并重启 A35（不重启板卡）
#   status          查看自启/串口/服务状态
#
# 服务分工：
#   AFC7Boot.service      = A35 进程（Type=simple + Restart=on-failure 自动重启）
#   AFC7M33Boot.service   = M33 固件（remoteproc；After=AFC7Boot + 就绪标志等待）
# =============================================================================

A35_SERVICE="AFC7Boot.service"
M33_SERVICE="AFC7M33Boot.service"

# 串口模式相关路径
BOOT=/boot/mmc1_extlinux/myb-stm32mp257x-2GB_extlinux.conf
BAK=${BOOT}.afc7-console.bak
FLAG=/home/root/afc7_usart2_mavlink.enable
GETTY_SERVICE=serial-getty@ttySTM0.service

MODE="${1:-off}"

# ---------------------------------------------------------------------------
# 串口模式：备份当前控制台配置（仅当尚未备份且当前确为控制台模式时）
# ---------------------------------------------------------------------------
backup_if_needed() {
    if [ ! -f "$BAK" ]; then
        if ! grep -q 'console=ttySTM0,115200' "$BOOT"; then
            echo "当前启动配置中没有 console=ttySTM0,115200，无法生成备份，已中止" >&2
            exit 1
        fi
        cp -a "$BOOT" "$BAK"
        echo "已创建原调试控制台备份: $BAK"
    fi
    if ! grep -q 'console=ttySTM0,115200' "$BAK"; then
        echo "备份文件缺少 console=ttySTM0,115200，已中止" >&2
        exit 1
    fi
}

# ---------------------------------------------------------------------------
# 串口模式：把默认启动项的控制台从 ttySTM0 改到 tty0（释放 USART2）
# ---------------------------------------------------------------------------
patch_default_label() {
    sed -i '/^LABEL afc7-test/,/^LABEL myb-stm32mp257x-2GB/{
        s/ earlyprintk//g
        s/ earlycon//g
        s/ console=ttySTM0,115200//g
    }' "$BOOT"
    chmod 644 "$BOOT"

    if ! awk '/^LABEL afc7-test/{b=1} /^LABEL myb-stm32mp257x-2GB/{b=0} b' "$BOOT" | grep -q 'console=tty0'; then
        sed -i '/^LABEL afc7-test/,/^LABEL myb-stm32mp257x-2GB/{
            /^[[:space:]]*APPEND/ s/$/ console=tty0/
        }' "$BOOT"
        chmod 644 "$BOOT"
    fi
    if awk '/^LABEL afc7-test/{b=1} /^LABEL myb-stm32mp257x-2GB/{b=0} b' "$BOOT" | grep -q 'console=ttySTM0'; then
        echo "默认启动项仍包含 console=ttySTM0，修改失败" >&2
        exit 1
    fi
    if ! awk '/^LABEL afc7-test/{b=1} /^LABEL myb-stm32mp257x-2GB/{b=0} b' "$BOOT" | grep -q 'console=tty0'; then
        echo "默认启动项未设置 console=tty0，修改失败" >&2
        exit 1
    fi
}

do_reboot() {
    sync
    echo "准备重启..."
    reboot
}

case "$MODE" in
    # ------------------------- 自启开关（一体控制 A35+M33） -------------------------
    enable|on)
        systemctl enable --now "$A35_SERVICE" "$M33_SERVICE"
        ;;
    disable|off)
        systemctl disable --now "$A35_SERVICE" "$M33_SERVICE"
        ;;
    noauto)
        systemctl disable "$A35_SERVICE" "$M33_SERVICE"
        ;;

    # ------------------------- A35 独立启停（A35 团队调试） -------------------------
    a35-start)
        systemctl start "$A35_SERVICE"
        ;;
    a35-stop)
        systemctl stop "$A35_SERVICE"
        ;;

    # ------------------------- M33 独立启停（M33 团队调试，不碰 A35） -------------------------
    m33-start)
        echo AFCTarget.elf > /sys/class/remoteproc/remoteproc0/firmware
        echo start > /sys/class/remoteproc/remoteproc0/state
        echo "M33 已启动: $(cat /sys/class/remoteproc/remoteproc0/state 2>/dev/null)"
        ;;
    m33-stop)
        echo stop > /sys/class/remoteproc/remoteproc0/state 2>/dev/null || true
        echo "M33 已停止"
        ;;

    # ------------------------- 地面站连接模式 -------------------------
    serial)
        [ "$(id -u)" -ne 0 ] && { echo "必须以 root 运行" >&2; exit 1; }
        [ -f "$BOOT" ] || { echo "缺少启动配置: $BOOT" >&2; exit 1; }
        backup_if_needed
        systemctl stop "$A35_SERVICE" 2>/dev/null || true
        systemctl disable --now "$GETTY_SERVICE" 2>/dev/null || true
        patch_default_label
        : > "$FLAG"
        chmod 644 "$FLAG"
        echo "已释放 ttySTM0 并创建串口开关；安全模式仍保留 console=ttySTM0,115200"
        do_reboot
        ;;
    mavlink-on)
        [ "$(id -u)" -ne 0 ] && { echo "必须以 root 运行" >&2; exit 1; }
        if grep -q 'ttySTM0' /sys/class/tty/console/active 2>/dev/null; then
            echo "当前活跃控制台仍包含 ttySTM0，不能启用串口；请先执行 serial 并重启" >&2
            exit 1
        fi
        if systemctl is-active --quiet "$GETTY_SERVICE"; then
            echo "serial-getty@ttySTM0 仍在运行，不能启用串口；请先执行 serial 并重启" >&2
            exit 1
        fi
        : > "$FLAG"
        chmod 644 "$FLAG"
        systemctl restart "$A35_SERVICE"
        echo "串口开关已创建，A35 已重启"
        ;;
    net)
        [ "$(id -u)" -ne 0 ] && { echo "必须以 root 运行" >&2; exit 1; }
        [ -f "$BAK" ] || { echo "缺少备份文件: $BAK，无法一键恢复" >&2; exit 1; }
        if ! grep -q 'console=ttySTM0,115200' "$BAK"; then
            echo "备份文件缺少 console=ttySTM0,115200，无法恢复，已中止" >&2
            exit 1
        fi
        systemctl stop "$A35_SERVICE" 2>/dev/null || true
        rm -f "$FLAG"
        cp -a "$BAK" "$BOOT"
        chmod 644 "$BOOT"
        systemctl enable --now "$GETTY_SERVICE"
        echo "已恢复 console=ttySTM0,115200 和 serial-getty，准备重启"
        do_reboot
        ;;

    # ------------------------- 状态 -------------------------
    status)
        echo "--- 自启状态 ---"
        echo -n "AFC7Boot.service (A35):    enabled="; systemctl is-enabled "$A35_SERVICE" 2>&1 || true
        echo -n "AFC7Boot.service (A35):    active=";  systemctl is-active "$A35_SERVICE" 2>&1 || true
        echo -n "AFC7M33Boot.service (M33): enabled="; systemctl is-enabled "$M33_SERVICE" 2>&1 || true
        echo -n "AFC7M33Boot.service (M33): active=";  systemctl is-active "$M33_SERVICE" 2>&1 || true
        echo -n "M33 remoteproc:            "; cat /sys/class/remoteproc/remoteproc0/state 2>&1 || true
        echo "--- 地面站连接模式 ---"
        echo "MAVLink 串口开关:"
        ls -l "$FLAG" 2>&1 || true
        echo "当前内核控制台: $(cat /sys/class/tty/console/active 2>/dev/null)"
        echo -n "serial-getty@ttySTM0: "; systemctl is-active "$GETTY_SERVICE" 2>&1 || true
        ;;

    *)
        echo "用法: $0 {enable|on|disable|off|noauto|a35-start|a35-stop|m33-start|m33-stop|serial|mavlink-on|net|status}" >&2
        echo "  无参数默认 = off（关自启 + 网口连接）" >&2
        echo "  A35 团队调试: VSCode 手动跑 A35，或 $0 a35-start" >&2
        echo "  M33 团队调试: $0 m33-start（不碰 A35）" >&2
        echo "  最终部署:     $0 enable（A35+M33 开机自启，A35 崩溃自动重启）" >&2
        exit 2
        ;;
esac
