#!/bin/bash
# Extract only into the ignored project output directory. No host installation.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p outputs/virtualgl
cd outputs/virtualgl
curl --retry 3 -fLsS https://github.com/VirtualGL/virtualgl/releases/download/3.1.4/virtualgl_3.1.4_amd64.deb -o virtualgl.deb
curl --retry 3 -fLsS https://mirrors.tuna.tsinghua.edu.cn/ubuntu/pool/main/libx/libxv/libxv1_1.0.11-1_amd64.deb -o libxv.deb
sha256sum -c <<'CHECK'
02edc6b599571c385389af1a006f07a70c298e1d97c580a9bfd4b39d835c51e6  virtualgl.deb
b9340e0e0a48d7c0375d36327a13e97ffa15499c55e15e12b1cbe091c19c918f  libxv.deb
CHECK
dpkg-deb -x virtualgl.deb .
dpkg-deb -x libxv.deb .
chmod 755 .
