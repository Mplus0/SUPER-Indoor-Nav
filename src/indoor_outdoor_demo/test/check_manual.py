"""Offline cross-check only. Never seed the live explorer with these cells."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
ROOT = PKG.parents[1]
sys.path.insert(0, str(PKG / "src"))
from indoor_outdoor_demo.mission import Mission


def inspect(path, samples, grid, origin, step):
    # Same discrete spherical footprint as maps/duplex_manual/verify.py.
    delta = np.diff(path, axis=0)
    n = np.maximum(1, np.ceil(np.linalg.norm(delta, axis=1) / .02).astype(int))
    idx = np.repeat(np.arange(len(n)), n)
    t = (np.arange(len(idx)) - np.repeat(n.cumsum() - n, n)) / n[idx]
    pts = np.vstack((path[idx] + t[:, None]*delta[idx], path[-1]))
    centres = np.unique(np.floor((pts-origin)/step).astype(int), axis=0)
    report = {"kind": samples, "samples": len(pts), "centre_cells": len(centres)}
    for radius in (.20, .30):
        r = int(np.ceil(radius/step))
        offsets = np.indices([2*r+1]*3).reshape(3, -1).T - r
        offsets = offsets[np.linalg.norm(offsets*step, axis=1) <= radius + 1e-9]
        cells = np.unique((centres[:, None]+offsets).reshape(-1, 3), axis=0)
        if np.any(cells < 0) or np.any(cells >= grid.shape[::-1]):
            raise ValueError("Route leaves grid")
        vals = grid[tuple(cells[:, ::-1].T)]
        report[str(radius)] = dict(total=len(vals), unknown=int((vals==0).sum()),
                                   occupied=int((vals==2).sum()), clear=bool((vals==1).all()))
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("trial", nargs="?", type=Path, help="directory with flight.bag and metrics.json")
    args = parser.parse_args()
    base = ROOT/"maps/duplex_manual"
    sha = (base/"source.sha256").read_text().strip()
    if sha != (ROOT/"docker/maps.sha256").read_text().split()[0]:
        raise ValueError("Manual grid and scene digests differ")
    cfg = yaml.safe_load((PKG/"config/entry.yaml").read_text())
    route = np.asarray([cfg["spawn"]] + Mission(cfg).goals)
    with (base/"checkpoints.csv").open(encoding="utf-8-sig") as f:
        checkpoints = {p["id"]: [float(p[k+"_m"]) for k in "xyz"] for p in csv.DictReader(f)}
    for key, p in (("entry", route[0]), ("LOBBY", route[-1])):
        if not np.allclose(p, checkpoints[key], atol=1e-6, rtol=0):
            raise ValueError("Checkpoint mismatch: "+key)
    with np.load(base/"grid.npz", allow_pickle=False) as m:
        grid, origin, step = m["cells"], m["origin"], float(m["resolution"])
    rows = [inspect(route, "planned", grid, origin, step)]
    if args.trial:
        sys.path[:0] = [str(ROOT/"scripts"), str(ROOT/"src/zhiyi_mapping/src")]
        from evaluate_duplex import trajectory
        metrics = json.loads((args.trial/"metrics.json").read_text())
        if metrics["map_sha256"] != sha:
            raise ValueError("Trial uses a different scene")
        end = metrics["handover_stamp"]
        _, points = trajectory(args.trial/"flight.bag", end-metrics["elapsed_s"], end)
        rows.append(inspect(points, "flown", grid, origin, step))
    print(json.dumps(dict(source_sha256=sha, entry=route[0].tolist(), LOBBY=route[-1].tolist(),
                          checks=rows), indent=2))
    return 0 if all(x[str(r)]["clear"] for x in rows for r in (.2, .3)) else 1


if __name__ == "__main__":
    sys.exit(main())
