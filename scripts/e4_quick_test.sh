#!/usr/bin/env bash
# Run on the GEM07 graphical desktop. Keep the PACMod permit on a foreground TTY.
set -eu
role() {
    local name=$1
    shift
    cd "$SLY_PROJECT_DIR"
    echo "日志目录 $SLY_SESSION_DIR"
    if [[ $name == enable ]]; then
        while true; do
            printf '确认 record 有写入、stack 显示 AWAIT_OPERATOR，车静止、空挡、前方可通行后输入 ENABLE：'
            read -r confirmation || return
            [[ $confirmation == ENABLE ]] || return 0
            grep -q AWAIT_OPERATOR "$SLY_SESSION_DIR/stack.log" 2>/dev/null && break
            echo '本次 stack 尚未报告就绪。'
        done
        local pid
        read -r pid < "$SLY_SESSION_DIR/stack.pid" || return 1
        kill -0 "$pid" || { echo '本次 stack 已退出'; return 1; }
    fi
    # script preserves the interactive terminal and flushes stdout/stderr to disk.
    local cmd
    printf -v cmd '%q ' bash scripts/e4.sh "$@"
    if [[ $name == stack ]]; then
        cmd="echo \$\$ > \"\$SLY_SESSION_DIR/stack.pid\"; exec $cmd"
    fi
    local rc=0
    script -qefc "$cmd" "$SLY_SESSION_DIR/$name.log" || rc=$?
    echo "进程已结束，退出码 $rc。日志 $SLY_SESSION_DIR/$name.log"
    read -rp '按回车关闭窗口。' _ || true
    return "$rc"
}
if [[ ${1:-} == --role ]]; then
    shift
    role "$@"
    exit
fi
mode=auto
if [[ ${1:-} == record-lap ]]; then
    mode=manual
    shift
fi
model=${1:-night}
[[ $# -le 1 && ( $model == night || $model == v3 ) ]] || { echo '用法：bash e4_quick_test.sh [record-lap] [night|v3]'; exit 2; }
for tool in gnome-terminal script; do command -v "$tool" >/dev/null || { echo "缺少 $tool，请使用指南的四终端命令"; exit 1; }; done
[[ -n ${DISPLAY:-}${WAYLAND_DISPLAY:-} ]] || { echo '请在 GEM07 图形桌面终端运行'; exit 1; }
self=$(realpath "$0")
root=${SLY_PROJECT_DIR:-$HOME/sly_public}
[[ -f $root/scripts/e4.sh ]] || { echo "未找到 $root/scripts/e4.sh"; exit 1; }
export SLY_PROJECT_DIR=$(cd "$root" && pwd)
mkdir -p "$SLY_PROJECT_DIR/results/e4"
SLY_SESSION_DIR=$(mktemp -d "$SLY_PROJECT_DIR/results/e4/${mode}_$(date +%Y%m%d_%H%M%S)_XXXXXX")
export SLY_SESSION_DIR
git -C "$SLY_PROJECT_DIR" rev-parse HEAD > "$SLY_SESSION_DIR/version.txt"
git -C "$SLY_PROJECT_DIR" status --short >> "$SLY_SESSION_DIR/version.txt"
echo "本次测试请复制整个目录：$SLY_SESSION_DIR"
open_role() {
    local title=$1
    shift
    gnome-terminal --window --title="GEM07 · $title" -- env SLY_PROJECT_DIR="$SLY_PROJECT_DIR" SLY_SESSION_DIR="$SLY_SESSION_DIR" PYTHONUNBUFFERED=1 bash "$self" --role "$title" "$@"
}
open_role devices devices
open_role record record fusion
if [[ $mode == manual ]]; then
    open_role perception perception --model "$model" --device cuda-private --diagnostics
else
    open_role stack stack --model "$model" --device cuda-private --diagnostics
    open_role enable enable --terminal
fi
echo '如某个窗口启动失败，请查看已打开的窗口。停车后在 record 窗口按 Ctrl+C，等 Finalized。'
