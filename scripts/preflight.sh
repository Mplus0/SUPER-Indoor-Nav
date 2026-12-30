#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $# -gt 1 || ${1:-duplex} != duplex ]]; then
    echo 'Usage: ./scripts/preflight.sh [duplex]' >&2
    exit 2
fi
docker compose config --quiet
docker info >/dev/null
docker compose build nav
docker compose run --rm -T nav build
docker compose run --rm -T nav smoke
