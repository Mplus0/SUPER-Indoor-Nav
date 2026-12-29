#!/bin/bash
# Optional checkout for a new team member. Never change an existing tree.
set -euo pipefail
cd "$(dirname "$0")/.."
target=${1:-../Intelligent_Unmanned_System}
rev=15a35511e2d472a4259fa77c0f2c718a4ec00d2f
if [[ -e "$target" ]]; then
  echo "Existing directory: $target. Set SUPER_SRC in .env or specify an unused checkout path." >&2
  exit 1
fi
git clone --filter=blob:none --no-checkout https://github.com/Mplus0/Intelligent_Unmanned_System.git "$target"
git -C "$target" sparse-checkout init --cone
git -C "$target" sparse-checkout set SUPER/scripts SUPER/mars_uav_sim SUPER/mission_planner SUPER/rog_map SUPER/super_planner
git -C "$target" checkout --detach "$rev"
echo "SUPER_SRC=$(cd "$target/SUPER" && pwd)"
