#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
B=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
if [[ ! -x "$B" && -x /tmp/zyapp/Blender.app/Contents/MacOS/Blender ]]; then
  B=/tmp/zyapp/Blender.app/Contents/MacOS/Blender
fi
if [[ ! -x "$B" && -z ${BLENDER:-} ]]; then B=blender; fi
glm=${GLM_INCLUDE:-"$PWD/third_party/SUPER/mars_uav_sim/marsim_render/include"}
tmp=$(mktemp -d)
trap 'rm -r "$tmp"' EXIT
"${CXX:-c++}" -std=c++17 -O3 -DGLM_ENABLE_EXPERIMENTAL -DGLM_FORCE_PURE -I"$glm" scripts/duplex_cloud.cpp -o "$tmp/sample"
"$B" -b --factory-startup --python-exit-code 1 -P scripts/duplex.py -- "$tmp"
"$tmp/sample" "$tmp/duplex.bin" scenes/zhiyi_duplex.pcd
python3 scripts/verify_duplex.py
python3 scripts/build_rooms.py
python3 scripts/verify_rooms.py > "$tmp/rooms_verification.json"
cp "$tmp/rooms_verification.json" docs/rooms_verification.json
mkdir -p previews
"$B" -b scenes/zhiyi_duplex.blend --python-exit-code 1 -P scripts/render_duplex.py -- 100 9 upper lower west_stair landing east_stair exit terrace outside drawing gallery print dance sculpture
