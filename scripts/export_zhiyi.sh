#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
src=${CAMPUS_SRC:-"$HOME/Desktop/深大建模/源代码"}
glm=${GLM_INCLUDE:-"$(cd ../.. && pwd)/Intelligent_Unmanned_System/SUPER/mars_uav_sim/marsim_render/include"}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# Expose builders consistently in all translation units, in a disposable include directory.
sed 's/^private:/public:/' "$src/include/CampusWorld.h" > "$tmp/CampusWorld.h"
# Retain the original path and bridge loops only, tagging their output per island.
# Clamp the palm tip: sin(float(pi)) can be negative before the fractional power.
awk '
/^void Campus::build\(\)/ { print "extern void route(Campus&,int,int);"; part=1; print; next }
/auto path=/{part=2; paths++}
/十六盏实体路灯/{print "}"; end++; exit}
part!=1 {
 sub(/pow\(sin\(pi\*v\),/, "pow(std::max(0.f,sin(pi*v)),")
 if(part==2 && /^    };/) print "        route(*this,island,-1);"
 print
 if(part==2 && /bridge\(t\);/){print "        route(*this,i,next);"; bridges++}
}
END {if(paths!=1 || end!=1 || bridges!=1) exit 1}
' "$src/CampusWorld.cpp" > "$tmp/world.cpp"
# Omit reading room furnishings from the distant library.
sed '/^[[:space:]]*readingRoom(t,/d' "$src/Interiors.cpp" > "$tmp/library.cpp"
"${CXX:-clang++}" -std=c++17 -O3 -DGLM_ENABLE_EXPERIMENTAL -DGLM_FORCE_PURE \
  -I"$tmp" -I"$src/include" -I"$glm" export_zhiyi.cpp "$tmp/world.cpp" \
  "$src"/{Geometry,Arts,Commons,Archives,Technology,Landscape,Districts}.cpp "$tmp/library.cpp" -o "$tmp/export"
mkdir -p ../scenes/textures
"$tmp/export" "$src/assets/textures" ../scenes
