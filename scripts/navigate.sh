#!/bin/bash
# Use the ROS master in the running nav container. No second simulator.
set -eu
cd "$(dirname "$0")/.."
module=src.duplex_route.client
if [[ ${1:-} == trial ]]; then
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
