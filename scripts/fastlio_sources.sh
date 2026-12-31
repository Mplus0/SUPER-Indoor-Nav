#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p outputs/fastlio/vendor
cd outputs/fastlio/vendor
fetch_lio_source() {
    local name=$1 remote=$2 rev=$3
    shift 3
    if [[ ! -d $name/.git ]]; then
        git init -q "$name"
        git -C "$name" remote add origin "$remote"
    fi
    if ! git -C "$name" rev-parse -q --verify HEAD >/dev/null; then
        # Omit large upstream media. Retain the pinned build inputs and licenses.
        git -C "$name" sparse-checkout set --cone "$@"
        git -C "$name" fetch --filter=blob:none --depth 1 origin "$rev"
        git -C "$name" checkout --detach "$rev"
    fi
    [[ $(git -C "$name" rev-parse HEAD) == "$rev" ]] || { echo "Wrong revision in $name" >&2; exit 1; }
}
fetch_lio_source fast_lio https://github.com/hku-mars/FAST_LIO.git 7cc4175de6f8ba2edf34bab02a42195b141027e9 config include launch msg src
git -C fast_lio submodule update --init --depth 1
fetch_lio_source livox https://github.com/Livox-SDK/livox_ros_driver.git 3d240d5666129e1a3052e78ee8487a04b08fdda3 livox_ros_driver/msg
