#!/bin/bash
set -eo pipefail
source /ws/lio/devel/setup.bash
if [[ -z ${DISPLAY:-} ]]; then
    exec xvfb-run -a -s '-screen 0 1280x800x24 -nolisten tcp +extension GLX' bash "$0" "$@"
fi
python3 /project/docker/configure.py
# Limit per-scan CPU work to ~28k rays at 10 Hz. Do not treat no-returns as hits.
python3 - "$NAV_RUN/sim.yaml" <<'PY'
import sys, yaml
from pathlib import Path
path = Path(sys.argv[1])
config = yaml.safe_load(path.read_text())
config.update(polar_resolution=1.5, inf_point_en=False)
path.write_text(yaml.safe_dump(config))
PY
case ${1:-check} in
    check) exec python3 -Bu /project/docker/fastlio/check.py ;;
    sim) exec roslaunch duplex_lio world.launch ;;
    map) exec roslaunch duplex_lio world.launch mapping:=true ;;
    explore) exec roslaunch duplex_lio world.launch mapping:=true explore:=true ;;
    *) echo "Expected check | sim | map | explore" >&2; exit 2 ;;
esac
