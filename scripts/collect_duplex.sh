#!/bin/bash
# Host-side entrypoint, using the existing duplex nav container.
set -euo pipefail
cd "$(dirname "$0")/.."
run="duplex-$(date -u +%Y%m%dT%H%M%SZ)"
dest="outputs/$run"
mkdir -p outputs
mkdir "$dest"
container_dir="/ws/results/$run"
nav_exec() {
  docker compose exec -T nav bash /project/docker/nav.sh exec "$@"
}
{
  date -u
  uname -a
  if [[ -e .git ]]; then
    git rev-parse HEAD
    git status --short
  else
    echo source-archive
  fi
  docker compose version
  docker compose images nav
  printf 'SUPER baseline: %s\n' "$(<third_party/SUPER/REVISION)"
  printf 'bash scripts/collect_duplex.sh %s\n' "$*"
} > "$dest/environment.txt"
nav_exec dpkg-query -W > "$dest/packages.tsv"
# Export partial evidence even when the evaluation or reload check fails.
export_results() {
  docker compose cp "nav:$container_dir/." "$dest/"
  printf 'Results: %s\n' "$dest"
}
trap export_results EXIT
nav_exec python3 /project/docker/record_duplex.py "$container_dir" "$@"
nav_exec python3 /project/scripts/evaluate_duplex.py "$container_dir"
