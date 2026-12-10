#!/bin/bash
# R1 任务码看板启动器（ROS 2 版）
#
# 职责：把双屏布局摆正 → 启动 r1_board 节点（GTK 全屏画到 HDMI）。
#
# ★ 为什么布局要在这里兜底，而不是只靠 ~/.config/monitors.xml
#   monitors.xml 里 monitorspec 的 vendor/product/serial/rate 必须与
#   Mutter DisplayConfig 的权威值逐字一致，否则整份配置被丢弃、回退成
#   「两屏镜像到 +0+0」—— 看板就被画到 DSI 上或两屏各切一半。
#   实测即使字段全对，开机时 mutter 仍可能先套用镜像再被我们改回来，
#   两者存在竞态。所以这里**循环施加 xrandr 直到布局连续稳定**，
#   而不是执行一次就走。
#
# ★ 判据只用 xrandr --query 的几何：`HDMI-1 connected 1024x600+1024+0`。
#
# 路径基准：本脚本在 <ws>/bin/ 下
#   _WS = 脚本目录上一级（ros2_ws）
#   _R1 = _WS 上一级（板端工程根 /home/youyeetoo）
_WS="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
_R1="$(cd "$_WS/.." && pwd)"
mkdir -p "$_R1/logs"

export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/home/youyeetoo/.Xauthority}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}"

log() { echo "[$(date '+%F %T')] $*" >> "$_R1/logs/board_start.log"; }

# ── 1. 等 X 起来 ───────────────────────────────────────────────────
for _ in $(seq 1 45); do
    xrandr --query >/dev/null 2>&1 && break
    sleep 2
done

# ── 2. 等 HDMI 被点亮 ──────────────────────────────────────────────
for _ in $(seq 1 30); do
    xrandr --query 2>/dev/null | grep -q '^HDMI[^ ]* connected' && break
    sleep 2
done

# ── 3. 摆正双屏：循环施加，直到连续 3 次检查都稳定 ─────────────────
#   单次执行会输给 mutter 稍后套用的镜像配置（实测：开机后先镜像、
#   几秒后才稳定），所以必须验证持续性而不是「发一次命令就认为好了」。
layout_ok() {
    xrandr --query 2>/dev/null \
        | grep -qE '^HDMI[^ ]* connected 1024x600\+1024\+0'
}

stable=0
for _ in $(seq 1 40); do
    if layout_ok; then
        stable=$((stable + 1))
        [ "$stable" -ge 3 ] && break
    else
        stable=0
        xrandr --output DSI-1 --pos 0x0 --output HDMI-1 --pos 1024x0 \
            >/dev/null 2>&1
    fi
    sleep 1
done
if layout_ok; then
    log "双屏布局已稳定：$(xrandr --query | grep -E '^HDMI|^DSI' | tr '\n' ' ')"
else
    log "⚠ 双屏布局仍未稳定，继续启动看板（可能画错屏）：$(xrandr --query | grep -E '^HDMI|^DSI' | tr '\n' ' ')"
fi

# ── 4. 等合成器把窗口管理器准备好 ─────────────────────────────────
sleep 2

# ── 5. 看板（ROS 2 节点）──────────────────────────────────────────
log "启动看板节点"
exec "$_WS/bin/ros2_run.sh" r1_board board_node \
    --target hdmi \
    --stat-file /dev/shm/r1_task_stat.json \
    --latch-file /dev/shm/r1_task_latch.json \
    >> "$_R1/logs/qr_board.log" 2>&1
