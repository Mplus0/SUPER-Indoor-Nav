#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
B=${BLENDER:-/Applications/Blender.app/Contents/MacOS/Blender}
if [[ ! -x "$B" && -x /tmp/zyapp/Blender.app/Contents/MacOS/Blender ]]; then
  B=/tmp/zyapp/Blender.app/Contents/MacOS/Blender
fi
glm=${GLM_INCLUDE:-"$(cd .. && pwd)/Intelligent_Unmanned_System/SUPER/mars_uav_sim/marsim_render/include"}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
"${CXX:-clang++}" -std=c++17 -O3 -DGLM_ENABLE_EXPERIMENTAL -DGLM_FORCE_PURE -I"$glm" scripts/indoor_cloud.cpp -o "$tmp/sample"
"$B" -b scenes/zhiyi_indoor.blend --python-exit-code 1 -P scripts/duplex.py -- "$tmp"
"$tmp/sample" "$tmp/duplex.bin" scenes/zhiyi_duplex.pcd
python3 scripts/verify_duplex.py
mkdir -p previews
"$B" -b scenes/zhiyi_duplex.blend --python-exit-code 1 -P scripts/render_duplex.py -- 100 9 upper lower west_stair landing east_stair exit terrace outside drawing gallery print dance sculpture
