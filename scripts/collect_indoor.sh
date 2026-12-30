#!/bin/bash
# Host-side entrypoint, using the existing indoor nav container.
set -euo pipefail
cd "$(dirname "$0")/.."
run="indoor-$(date -u +%Y%m%dT%H%M%SZ)"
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
  git rev-parse HEAD
  git status --short
  docker compose version
  docker compose images nav
  upstream=$(docker inspect -f '{{range .Mounts}}{{if eq .Destination "/upstream"}}{{.Source}}{{end}}{{end}}' "$(docker compose ps -q nav)")
  upstream=${upstream#/host_mnt}
  if git -C "$upstream" rev-parse HEAD 2>/dev/null; then
    git -C "$upstream" status --short -- .
  else
    echo 'SUPER revision unknown (mount has no Git metadata)'
  fi
  printf 'bash scripts/collect_indoor.sh %s\n' "$*"
} > "$dest/environment.txt"
nav_exec dpkg-query -W > "$dest/packages.tsv"
# Export partial evidence even when the evaluation or reload check fails.
export_results() {
  docker compose cp "nav:$container_dir/." "$dest/"
  printf 'Results: %s\n' "$dest"
}
trap export_results EXIT
nav_exec python3 /project/docker/record_indoor.py "$container_dir" "$@"
nav_exec python3 /project/scripts/evaluate_indoor.py "$container_dir"
