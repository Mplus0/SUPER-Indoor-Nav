#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p outputs/fastlio/vendor
cd outputs/fastlio/vendor
fetch() {
    local name=$1 remote=$2 rev=$3
    if [[ ! -d $name/.git ]]; then
        git init -q "$name"
        git -C "$name" fetch --depth 1 "$remote" "$rev"
        git -C "$name" checkout --detach "$rev"
    fi
    [[ $(git -C "$name" rev-parse HEAD) == "$rev" ]] || { echo "Wrong revision in $name" >&2; exit 1; }
}
fetch fast_lio https://github.com/hku-mars/FAST_LIO.git 7cc4175de6f8ba2edf34bab02a42195b141027e9
git -C fast_lio submodule update --init --depth 1
fetch livox https://github.com/Livox-SDK/livox_ros_driver.git 3d240d5666129e1a3052e78ee8487a04b08fdda3
