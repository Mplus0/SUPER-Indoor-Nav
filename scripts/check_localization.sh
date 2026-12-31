#!/usr/bin/env bash
# Record and evaluate a running fused simulation and its persistent navigator.
set -eo pipefail
cd "$(dirname "$0")/.."
case ${1:-} in
    loop) goals=(LOBBY A202 LOBBY "-16,-32.6,1.63,-1.5707963"); spawn="-16,-32.6,1.63" ;;
    west) goals=(A202 LOBBY); spawn="-16,3.48,1.35" ;;
    east) goals=(D202 M101); spawn="16.16,-5.7,1.35" ;;
    *) echo "Usage: $0 loop | west | east" >&2; exit 2 ;;
esac
initial=$(./scripts/navigate.sh get_status)
python3 - "$initial" "$spawn" <<'PY'
import json, math, sys
s=json.loads(sys.argv[1])
if s['state']!='idle' or not s['pose'] or s['mode']!='stairs':
    sys.exit('Use a fresh, idle stair-mode navigator')
if math.dist([s['pose'][k] for k in 'xyz'],list(map(float,sys.argv[2].split(','))))>.3:
    sys.exit('Wrong spawn for this test')
PY
name="lio-$1-$(date -u +%Y%m%dT%H%M%SZ)"
out="outputs/fastlio/$name"
mkdir -p "$out"
if [[ -e .git ]]; then
    git rev-parse HEAD
else
    echo source-archive
fi > "$out/revision"
cat third_party/SUPER/REVISION docker/maps.sha256 >> "$out/revision"
uname -mrs >> "$out/revision"
container=$(docker compose ps -q nav)
docker exec "$container" bash -ec 'source /ws/lio/devel/setup.bash; rostopic info /lidar_slam/odom | grep -q /gps_handoff/localizer'
for file in sim.yaml super.yaml; do docker cp "$container:/ws/run/duplex/$file" "$out/$file"; done
docker exec -d "$container" bash -ec '
    source /ws/lio/devel/setup.bash
    exec rosbag record --lz4 -O "/tmp/$1.bag" /gps_handoff/status /gps/fix /fastlio/odom \
        /lidar_slam/odom /evaluation/truth /goal /planning/pos_cmd __name:=localization_recorder
' _ "$name"
finish_recording() {
    docker exec "$container" bash -ec '
        source /ws/lio/devel/setup.bash
        rosnode kill /localization_recorder
        for i in {1..50}; do
            if test -s "/tmp/$1.bag"; then exit 0; fi
            sleep .2
        done
        exit 1
    ' _ "$name"
    docker cp "$container:/tmp/$name.bag" "$out/flight.bag"
    docker exec "$container" bash -ec '
        source /ws/lio/devel/setup.bash
        python3 -B /project/docker/fastlio/evaluate.py "/tmp/$1.bag"
    ' _ "$name" | tee "$out/metrics.json"
    echo "$out"
}
trap finish_recording EXIT
sleep 2
docker exec "$container" test -s "/tmp/$name.bag.active"
for goal in "${goals[@]}"; do
    if [[ $goal == *,* ]]; then
        IFS=, read -ra coords <<< "$goal"
        args=(--coord "${coords[@]}")
    else
        args=(--name "$goal")
    fi
    ./scripts/navigate.sh navigate "${args[@]}" --wait --timeout 300 | tee -a "$out/tasks.jsonl"
done
sleep 1
