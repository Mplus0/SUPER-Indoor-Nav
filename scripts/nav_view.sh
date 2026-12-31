#!/usr/bin/env bash
# Share the running nav network only. This viewer owns neither ROS nor the simulator.
set -euo pipefail
cd "$(dirname "$0")/.."
nav=$(docker compose ps --status running -q nav)
if [[ -z $nav || $nav == *$'\n'* ]]; then
    echo "请在当前 Compose 项目中启动一个 nav 及其导航服务。" >&2
    exit 1
fi
display=${DISPLAY:-:0}
if [[ ! $display =~ ^:([0-9]+)(\.[0-9]+)?$ ]]; then
    echo "需要本地 X11 或 WSLg 桌面。" >&2
    exit 1
fi
socket=/tmp/.X11-unix/X${BASH_REMATCH[1]}
[[ -S $socket ]] || { echo "找不到显示套接字 $socket" >&2; exit 1; }
gui=(-e DISPLAY="$display" -v "$socket:$socket:ro")
auth=${NAV_XAUTH:-${XAUTHORITY:-$HOME/.Xauthority}}
if [[ -n ${NAV_XAUTH:-} && ( ! -f $auth || ! -r $auth || ! -s $auth ) ]]; then
    echo "NAV_XAUTH 指定的 X11 授权文件不可用；请按项目文档生成授权文件。" >&2
    exit 1
fi
font=${NAV_VIEW_FONT:-/mnt/c/Windows/Fonts/msyh.ttc}
if [[ -f $auth ]]; then
    gui+=(-v "$auth:/tmp/view.xauth:ro" -e XAUTHORITY=/tmp/view.xauth)
fi
if [[ -f $font ]]; then gui+=(-v "$font:/tmp/view.ttc:ro"); fi
exec docker run --rm --init --network "container:$nav" --shm-size 256m \
    -e ROS_MASTER_URI=http://127.0.0.1:11311 -e ROS_IP=127.0.0.1 \
    -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 -e OPENBLAS_NUM_THREADS=1 \
    -v "$PWD:/project:ro" -w /project "${gui[@]}" --entrypoint /bin/bash \
    "$(docker inspect -f '{{.Image}}' "$nav")" -ec '
        source /opt/ros/noetic/setup.bash
        exec python3 -Bu -m src.nav_targets.nav_view
    '
