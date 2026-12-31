#!/usr/bin/env bash
# Use the same built Compose workspace as navigation. No desktop display needed.
set -euo pipefail
cd "$(dirname "$0")/.."
docker compose run --rm -T --no-deps nav exec bash -ec '
  cd /project
  source /ws/lio/devel/setup.bash
  export PYTHONPATH=/project:$PYTHONPATH PYTHONDONTWRITEBYTECODE=1
  xvfb-run -a bash -ec "
    python3 -m unittest discover -s src/dynamic_obstacle_demo
    python3 -m unittest src.duplex_route.test_task src.duplex_route.test_live_grid src.duplex_route.test_planner \
        src.duplex_keyboard.test_control src.duplex_keyboard.test_view src.nav_targets.tests.test_nav_targets \
        src.nav_targets.tests.test_rooms src.nav_targets.tests.test_ros1
    python3 -m unittest discover -s src/indoor_outdoor_demo/test
    python3 src/zhiyi_mapping/test/test_mapping.py
    python3 docker/fastlio/test_report.py
  "
'
docker run --rm --init --network none -e OPENBLAS_NUM_THREADS=1 -v "$PWD:/project:ro" \
  --entrypoint bash zhiyi-noetic:dev -ec 'xvfb-run -a bash /project/src/gps_handoff/test/check.sh'
