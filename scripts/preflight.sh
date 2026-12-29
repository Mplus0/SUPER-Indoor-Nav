#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
docker compose config --quiet
docker info >/dev/null
docker compose build nav
docker compose run --rm -T nav build
for scene in "${@:-indoor}"; do
    docker compose run --rm -T -e "SCENE=$scene" nav smoke
done
