#!/bin/bash
# 一键起跑（最快方式）。
#
# 用法（bringup_armed.launch 已在跑、已打印 ARMED 之后）：
#     bash go.sh
# 或复制到任意目录后用绝对路径调用。
#
# ── 为什么不用 roslaunch ──
# 实测同一台 Pi 4B、同一预热状态，"从敲命令到车真的动"：
#     roslaunch bringup_go.launch        5.39s
#     rosservice call /race/start        2.27s
#     rosrun + C++ 客户端                1.27s
#     本脚本（直接跑 C++ 二进制）         0.38s   <- 快 14 倍
#
# 拆解（Pi 4B 实测）：
#     python3 -c "import rospy"    1.75s   <- roslaunch/rosrun/rosservice 都要付
#     import roslaunch             1.59s   <- 只有 roslaunch 要付
#     roslaunch 解析 + 启动 server   ~1.3s
#     真正的控制链路                 0.27s
# 本脚本绕过全部 python 启动，只留控制链路。
#
# ── 前置条件 ──
# 必须先运行 bringup_armed.launch 并等到：
#     [race] ARMED: all ready, robot holding still.
# 起跑失败不会让车动，会打印原因（ASCII），可直接排查后重跑本脚本。
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 环境准备：**只在必要时 source**。
# source 三个 setup.bash 本身就要 ~1.6s；而比赛终端通常已经 source 过
# （能敲 roslaunch 就说明环境是好的），所以先做一次**纯 shell** 的快速判断。
# 注意不能用 rospack find 来测 —— rospack 本身是 python 脚本，又要 0.3s+，
# 那就把省下来的时间又花回去了。直接看环境变量字符串，零开销。
_env_ready() {
    case "${ROS_PACKAGE_PATH:-}" in
        *car01*) ;;
        *) return 1 ;;
    esac
    [ -n "${ROS_MASTER_URI:-}" ]
}

if ! _env_ready; then
    echo "[go] 环境未就绪，正在 source（约 1.6s）..." >&2
    # ROS 的 setup.bash 会引用未定义的 ROS_DISTRO 等变量，
    # 与 `set -u` 冲突（实测报 "ROS_DISTRO: unbound variable"）。
    # 这里临时关闭 nounset，source 完再恢复。
    set +u
    source /opt/ros/noetic/setup.bash
    source "$ROOT/devel/setup.bash"
    if [ -f /home/ubuntu/carto_ws/install_isolated/setup.bash ]; then
        source /home/ubuntu/carto_ws/install_isolated/setup.bash --extend
    fi
    set -u
fi

# 2026-12-02 新增：master 可达性快检。
#
# 为什么需要：本机 ~/.bashrc 里是
#     export ROS_MASTER_URI=http://$(wlan0 的 IP):11311
# 即 **URI 依赖 wlan0 的 IP**。如果预热 launch 是在 IP 变化前启动的
# （切过网络、wlan0 重连、或先插了网线），两个终端的 URI 就会不一致，
# 表现为 go.sh 报 "service /race/start not available"，
# 看起来像"预热没成功"，实际只是连错了 master —— 排错方向会被带偏。
#
# 用 bash 内建的 /dev/tcp 做一次 TCP 连接测试：
#   * 不产生子进程（纯内建），耗时约 1ms，对 0.35s 的目标无影响；
#   * 失败时直接给出可操作的提示，而不是让 ROS 报模糊错误。
_master_reachable() {
    local uri="${ROS_MASTER_URI:-}"
    [ -n "$uri" ] || return 1
    local hostport="${uri#*://}"
    hostport="${hostport%%/*}"
    local host="${hostport%%:*}"
    local port="${hostport##*:}"
    [ "$host" != "$port" ] || port=11311
    (exec 3<>"/dev/tcp/$host/$port") 2>/dev/null || return 1
    return 0
}

if ! _master_reachable; then
    echo "[go] 连不上 ROS master: ${ROS_MASTER_URI:-<未设置>}" >&2
    echo "[go] 常见原因：ROS_MASTER_URI 用的是 wlan0 的 IP，网络变化后不一致。" >&2
    echo "[go] 处理：确认预热的 bringup_armed 还在跑，然后在本终端执行" >&2
    echo "[go]       export ROS_MASTER_URI=http://127.0.0.1:11311" >&2
    echo "[go]       再重新 bash go.sh" >&2
    exit 1
fi

BIN="$ROOT/devel/lib/robot_bringup/race_start_client_node"
if [ ! -x "$BIN" ]; then
    echo "[go] 找不到 $BIN" >&2
    echo "[go] 请先编译： cd $ROOT && catkin_make --pkg robot_bringup" >&2
    exit 1
fi

# 直接 exec，不再套任何 python 层。
exec "$BIN" "$@"
