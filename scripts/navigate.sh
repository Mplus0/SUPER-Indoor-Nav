#!/bin/bash
# Use the ROS master in the running nav container. No second simulator.
set -eu
cd "$(dirname "$0")/.."
module=src.duplex_route.client
if [[ ${1:-} == localization || ${1:-} == relocalize ]]; then
    exec docker compose exec -T nav bash -ec '
        source /ws/devel/setup.bash
        if [[ $1 == localization ]]; then
            exec timeout 10 rostopic echo -n 1 /gps_handoff/status
        fi
        exec rosservice call /gps_handoff/relocalize
    ' _ "$1"
elif [[ ${1:-} == trial ]]; then
    shift
    exec python3 -B src/dynamic_obstacle_demo/run_live.py "$@"
elif [[ ${1:-} == view ]]; then
    exec bash scripts/nav_view.sh
elif [[ ${1:-} == start ]]; then
    shift
    module=src.duplex_route.server
elif [[ ${1:-} == ui ]]; then
    shift
    module=src.nav_targets.semantic_ui
fi
exec docker compose exec -T -w /project nav bash -c '
    source /ws/devel/setup.bash
    exec python3 -Bu -m "$@"
' _ "$module" "$@"
