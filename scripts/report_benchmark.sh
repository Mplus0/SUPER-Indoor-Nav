#!/usr/bin/env bash
# Read the selected folders from the checkout without starting a simulator.
set -euo pipefail
cd "$(dirname "$0")/.."
(( $# )) || { echo "Pass one or more outputs/benchmark/<run> directories"; exit 2; }
out=${REPORT_DIR:-outputs/benchmark/report}
mkdir -p "$out"
docker run --rm --init --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e OPENBLAS_NUM_THREADS=1 \
    -v "$PWD:/project:ro" -v "$(realpath "$out"):/report" -w /project \
    --entrypoint bash zhiyi-noetic:dev -ec '
        source /opt/ros/noetic/setup.bash
        export PYTHONPATH=/project/src/zhiyi_mapping/src:$PYTHONPATH
        exec xvfb-run -a python3 -Bu docker/fastlio/report.py "$@"
    ' _ "$@"
echo "$out"
