#!/usr/bin/env bash
# One fresh fused simulator per trial, in the chosen Compose project's built workspace.
set -euo pipefail
cd "$(dirname "$0")/.."
export COMPOSE_FILE=${COMPOSE_FILE:-compose.yaml:compose.localization.yaml}
export MAX_VEL=1.0 LIO_MAP=manual MARSIM_MATCH_VOXEL=1 INFLATION_STEP=3
suite=${1:-matrix}
run=${2:-$(date -u +%Y%m%dT%H%M%SZ)}
if [[ $suite == all ]]; then
    "$0" matrix "$run"
    for id in clear people rejoin recovery exterior joint; do
        "$0" "$id" "$run"
    done
    exit
fi
if [[ $suite == matrix ]]; then
    for repeat in 1 2 3; do
        for id in {01..10}; do
            "$0" "$id" "$run-$repeat"
        done
    done
    exit
fi
[[ $suite =~ ^(0[1-9]|10|joint|people|rejoin|clear|exterior|recovery)$ && $run =~ ^[a-zA-Z0-9_-]+$ ]] ||
    { echo 'Usage: scripts/benchmark.sh all|matrix|01..10|joint|people|rejoin|clear|exterior|recovery [run_id]'; exit 2; }
folder="$PWD/outputs/benchmark/$run-$suite"
mkdir -p outputs/benchmark
mkdir "$folder"
# Container uid can differ from the owner of the checkout.
chmod 1777 "$folder"
trap 'chmod 755 "$folder"' EXIT
# The report parser expects revision and diff digest on separate lines.
if [[ -e .git ]]; then
    git rev-parse HEAD > "$folder/revision"
    git diff HEAD -- src docker scripts compose*.yaml | sha256sum >> "$folder/revision"
else
    printf 'source-archive\nunavailable\n' > "$folder/revision"
fi
cat third_party/SUPER/REVISION docker/maps.sha256 >> "$folder/revision"
uname -mrs >> "$folder/revision"
docker image inspect zhiyi-noetic:dev --format '{{.Id}}' >> "$folder/revision"
docker compose run --rm -T --no-deps -e "BENCH_GPU=${NAV_GPU:-cpu}" -v "$folder:/evidence" nav exec bash -ec '
  source /ws/lio/devel/setup.bash
  cd /project
  export PYTHONPATH=/project:$PYTHONPATH
  exec python3 -Bu docker/fastlio/benchmark.py "$1"
' _ "$suite"
echo "$folder"
