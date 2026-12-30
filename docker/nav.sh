#!/bin/bash
# Run inside the project container. Only /ws is writable and persistent.
set -eo pipefail
cd /ws
source /opt/ros/noetic/setup.bash
action=${1:-shell}
shift || true
export SCENE="${SCENE:-duplex}"
[[ "$SCENE" == duplex ]] || { echo 'Only SCENE=duplex is supported.' >&2; exit 2; }
export NAV_MAP="/project/scenes/zhiyi_${SCENE}.pcd"
export NAV_RUN="/ws/run/$SCENE"
export ROS_HOME=/ws/ros
mkdir -p "$ROS_HOME" "$NAV_RUN"
if [[ $action == build ]]; then
  [[ ${BUILD_JOBS} =~ ^[1-9][0-9]*$ ]] || exit 2
  mkdir -p src/SUPER
  # The upstream selector rewrites package files. Only run on this managed copy.
  for part in mars_uav_sim rog_map super_planner mission_planner scripts; do
    rsync -a --no-owner --no-group --delete --exclude '*.pcd' --exclude .git \
      --exclude build/ --exclude install/ --exclude log/ "/project/third_party/SUPER/$part/" "src/SUPER/$part/"
  done
  ln -sfn /project/src src/indoor_nav
  bash -e src/SUPER/scripts/select_ros_version.sh ROS1
  mkdir -p src/SUPER/super_planner/log/{cmd_logs,replan_logs} src/SUPER/rog_map/log
  # Generate custom message headers before dependent targets. Avoid GCC
  # debug symbols on large Eigen translation units in small Docker VMs.
  for part in super_planner rog_map mission_planner mars_uav_sim/perfect_drone_sim; do
    sed -i 's/ -g -fPIC/ -g0 -fPIC/g' "src/SUPER/$part/CMakeLists.txt"
  done
  printf '\nadd_dependencies(super quadrotor_msgs_generate_messages_cpp)\n' >> src/SUPER/super_planner/CMakeLists.txt
  printf '\nadd_dependencies(waypoint_mission quadrotor_msgs_generate_messages_cpp)\n' >> src/SUPER/mission_planner/CMakeLists.txt
  printf '\nadd_dependencies(perfect_drone quadrotor_msgs_generate_messages_cpp)\n' >> src/SUPER/mars_uav_sim/perfect_drone_sim/CMakeLists.txt
  catkin_make -j"$BUILD_JOBS" -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
  exit 0
fi
if [[ -f devel/setup.bash ]]; then source devel/setup.bash; fi
case "$action" in
  shell) exec bash "$@";;
  exec) exec "$@";;
  sim|headon|smoke|check|rviz) ;;
  *) echo 'Use build | check | smoke | sim | headon | rviz | shell | exec COMMAND' >&2; exit 2;;
esac
if [[ ! -x devel/lib/super_planner/fsm_node || ! -x devel/lib/perfect_drone_sim/perfect_drone ]]; then
  echo 'Run docker compose run --rm nav build first.' >&2; exit 1
fi
if [[ "$action" == rviz ]]; then
  [[ -n "$DISPLAY" ]] || { echo 'Use compose.x11.yaml from a Linux desktop.' >&2; exit 2; }
  exec rviz -d /ws/src/SUPER/mars_uav_sim/perfect_drone_sim/rviz/top_down.rviz
fi
if [[ -z "$DISPLAY" ]]; then
  exec xvfb-run -a -s '-screen 0 1280x800x24 -nolisten tcp +extension GLX' bash /project/docker/nav.sh "$action" "$@"
fi
mkdir -p src/SUPER/super_planner/log/{cmd_logs,replan_logs} src/SUPER/rog_map/log
python3 /project/docker/configure.py
if [[ ${NAV_HEADLESS:-0} == 1 ]]; then
  vgl=/project/outputs/virtualgl
  export LD_LIBRARY_PATH="$vgl/usr/lib:$vgl/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
  unset LIBGL_ALWAYS_SOFTWARE
  if info=$("$vgl/opt/VirtualGL/bin/vglrun" -d egl0 glxinfo -B) &&
      [[ $info == *"OpenGL vendor string: NVIDIA"* ]]; then
    export NAV_RENDER_PREFIX="$vgl/opt/VirtualGL/bin/vglrun -d egl0"
    echo "$info"
  else
    echo "NVIDIA EGL unavailable, falling back to software Xvfb." >&2
    export LIBGL_ALWAYS_SOFTWARE=1
  fi
fi
if [[ -z ${NAV_RENDER_PREFIX:-} ]]; then glxinfo -B; fi
for pkg in quadrotor_msgs marsim_render perfect_drone_sim rog_map super_planner mission_planner; do
  rospack find "$pkg"
done
case "$action" in
  check) exit 0;;
  smoke) exec python3 -u /project/docker/smoke.py;;
  headon) exec python3 -B /project/src/dynamic_obstacle_demo/headon_sim.py "$@";;
  sim) exec roslaunch /project/docker/zhiyi.launch "$@";;
esac
