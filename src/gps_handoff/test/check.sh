#!/bin/bash
# Run with a private ROS master inside an isolated, disposable Noetic container.
set -eo pipefail
source /opt/ros/noetic/setup.bash
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$(mktemp -d)"
cd "$ROS_HOME"
mkdir src
ln -s /project/src/gps_handoff src/gps_handoff
catkin_make -DCATKIN_ENABLE_TESTING=OFF -j2
source devel/setup.bash
export PYTHONPATH="/project/src/zhiyi_mapping/src:$PYTHONPATH"
python3 -m unittest discover -s /project/src/gps_handoff/test
python3 /project/src/gps_handoff/test/plaza.py
roslaunch gps_handoff handoff.launch simulate:=true > "$ROS_HOME/launch.log" 2>&1 &
pid=$!
cleanup() {
    kill -INT "$pid" 2>/dev/null || true
    wait "$pid" || true
}
trap cleanup EXIT
if ! timeout 40 python3 /project/src/gps_handoff/test/ros_trial.py; then
    tail -60 "$ROS_HOME/launch.log"
    exit 1
fi
