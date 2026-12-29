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
"$B" -b --python-exit-code 1 -P scripts/zhiyi_indoor.py -- "$tmp"
"$tmp/sample" "$tmp/floor.bin" scenes/zhiyi_indoor.pcd
python3 scripts/verify_indoor.py
mkdir -p previews
"$B" -b scenes/zhiyi_indoor.blend --python-exit-code 1 -P scripts/render_zhiyi.py -- 100 16 corridor classroom piano vocal ensemble lobby plan
