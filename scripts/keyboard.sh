#!/usr/bin/env bash
# Private manual simulator, independent of the Compose navigation master.
set -euo pipefail
cd "$(dirname "$0")/.."
name=duplex-keyboard
volume=${KB_WORKSPACE:-duplex-keyboard-workspace}
image=zhiyi-noetic:dev
base=(--rm --init --network none --shm-size 2g -v "$PWD:/project:ro" -v "$volume:/ws"
      -e SCENE=duplex -e BUILD_JOBS=2 -e OMP_NUM_THREADS=2 -e OPENBLAS_NUM_THREADS=1
      -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1 -e ROS_IP=127.0.0.1
      -e ROS_MASTER_URI=http://127.0.0.1:11311)
spawn=()
case ${1:-hall} in
    build) ;;
    hall) ;;
    v101|check) spawn=(-e INIT_X=3.26 -e INIT_Y=5.5 -e INIT_Z=1.35 -e INIT_YAW=-1.57079632679) ;;
    *) echo "Usage: bash scripts/keyboard.sh [build|hall|v101|check]" >&2; exit 2 ;;
esac
if [[ ${1:-} == check ]]; then name=duplex-keyboard-check; fi
if [[ -n $(docker ps -q --filter "volume=$volume") ]]; then
    echo "This workspace is busy. Close the manual window or choose another KB_WORKSPACE." >&2
    exit 1
fi
if [[ ${1:-} == build ]]; then
    exec docker run "${base[@]}" "$image" build
fi

gui=()
if [[ ${1:-} != check ]]; then
    display=${DISPLAY:-:0}
    if [[ ! $display =~ ^:([0-9]+)(\.[0-9]+)?$ ]]; then
        echo "A local X11 display such as :0 is required" >&2
        exit 1
    fi
    socket=X${BASH_REMATCH[1]}
    if [[ ! -S /tmp/.X11-unix/$socket ]]; then
        echo "Please start an X11 or WSLg desktop." >&2
        exit 1
    fi
    # Only the Qt client uses the host display. MARSIM uses its own Xvfb.
    gui=(-v /tmp/.X11-unix:/tmp/host-x11:ro)
    font=${KB_FONT:-/mnt/c/Windows/Fonts/msyh.ttc}
    if [[ -f $font ]]; then gui+=(-v "$font:/tmp/font.ttc:ro"); fi
    if [[ -n ${XAUTHORITY:-} && -f $XAUTHORITY ]]; then
        gui+=(-v "$XAUTHORITY:/tmp/keyboard.xauth:ro" -e XAUTHORITY=/tmp/keyboard.xauth)
    fi
fi
docker run -d "${base[@]}" "${spawn[@]}" "${gui[@]}" --name "$name" "$image" sim planner:=false
cleanup() { docker stop -t 12 "$name" >/dev/null 2>&1 || true; }
trap cleanup EXIT
trap 'exit 130' INT TERM
docker exec -d "$name" bash /project/docker/nav.sh exec bash -ec '
    cd /project
    exec python3 -Bu -m src.duplex_keyboard.driver > /tmp/driver.log 2>&1'
for i in {1..90}; do
    if ! docker exec "$name" test -d /ws/devel; then
        echo "Run bash scripts/keyboard.sh build first" >&2
        exit 1
    fi
    if docker exec "$name" grep -qs "Manual ready" /tmp/driver.log; then
        if [[ ${1:-} == check ]]; then
            docker exec "$name" bash /project/docker/nav.sh exec bash -ec '
                cd /project
                exec env LP_NUM_THREADS=3 xvfb-run -a python3 -Bu -m src.duplex_keyboard.check_sim'
            exit 0
        fi
        docker exec "$name" ln -s "/tmp/host-x11/$socket" "/tmp/.X11-unix/$socket"
        docker exec -e DISPLAY="$display" "$name" bash /project/docker/nav.sh exec bash -ec '
            cd /project
            exec env LP_NUM_THREADS=3 python3 -Bu -m src.duplex_keyboard.panel'
        exit 0
    fi
    if docker exec "$name" grep -qs Traceback /tmp/driver.log; then break; fi
    sleep 1
done
docker logs --tail 15 "$name" >&2
docker exec "$name" tail -20 /tmp/driver.log >&2
exit 1
