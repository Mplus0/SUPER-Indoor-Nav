#!/bin/bash
set -eo pipefail
source /ws/lio/devel/setup.bash
if [[ -z ${DISPLAY:-} ]]; then
    exec xvfb-run -a -s '-screen 0 1280x800x24 -nolisten tcp +extension GLX' bash "$0" "$@"
fi
if [[ ${NAV_HEADLESS:-0} == 1 ]]; then
    vgl=/project/outputs/virtualgl
    export LD_LIBRARY_PATH="$vgl/usr/lib:$vgl/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
    unset LIBGL_ALWAYS_SOFTWARE
    export NAV_RENDER_PREFIX="$vgl/opt/VirtualGL/bin/vglrun -d egl0"
fi
python3 /project/docker/configure.py
# Limit per-scan CPU work to ~28k rays at 10 Hz. Do not treat no-returns as hits.
python3 - "$NAV_RUN/sim.yaml" "${1:-check}" <<'PY'
import sys, yaml
from pathlib import Path
path = Path(sys.argv[1])
config = yaml.safe_load(path.read_text())
config.update(polar_resolution=1.5, inf_point_en=False)
if sys.argv[2] == 'fused':
    # The entrance facade is over 20 m from the plaza spawn.
    config.update(sensing_horizon=32., polar_resolution=1.0)
path.write_text(yaml.safe_dump(config))
PY
case ${1:-check} in
    check) exec python3 -Bu /project/docker/fastlio/check.py ;;
    sim) exec roslaunch duplex_lio world.launch ;;
    map) exec roslaunch duplex_lio world.launch mapping:=true ;;
    explore) exec roslaunch duplex_lio world.launch mapping:=true explore:=true ;;
    fused) exec roslaunch duplex_lio world.launch fused:=true "${@:2}" ;;
    *) echo "Expected check | sim | map | explore | fused" >&2; exit 2 ;;
esac
