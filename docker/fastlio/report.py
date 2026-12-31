"""Offline ROS bag audit. Run with scripts/report_benchmark.sh after flights."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag
from scipy.spatial import cKDTree

from evaluate import read_flight, scene_cloud
from evaluate_duplex import path_clearance


def pedestrian_gap(times, positions, actors):
    # The three cylinders exist from the first synthetic scan. The actors stay
    # on the ground floor, even while the aircraft is upstairs.
    ts = np.array([r[0] for r in actors])
    if np.any(np.diff(ts) <= 0) or np.max(np.diff(ts)) > 0.3:
        raise ValueError("Missing or out-of-order pedestrian frames")
    moving = times >= ts[0]
    if not moving.any():
        return None
    t, q = times[moving], positions[moving]
    if t[-1] > ts[-1] + 0.3:
        raise ValueError("Incomplete pedestrian recording")
    actors_xy = np.array([r[1] for r in actors])
    if actors_xy.shape[1:] != (3, 2):
        raise ValueError("Expected three pedestrians")
    gaps = []
    for track in actors_xy.transpose(1, 0, 2):
        xy = np.column_stack([np.interp(t, ts, v) for v in track.T])
        dz = np.maximum(0.0, q[:, 2] - 1.70)
        gap = np.sqrt(np.sum((q[:, :2] - xy) ** 2, axis=1) + dz**2) - 0.30 - 0.20
        # Conservative between-sample allowance for drone motion and the 1.4 m/s actor bound.
        travel = np.linalg.norm(np.diff(q, axis=0), axis=1) + 1.4 * np.diff(t)
        gaps.append(np.minimum(gap[1:], gap[:-1]) - 0.5 * travel)
    return float(np.min(gaps))


def audit(folder, tree, scene, profile):
    config = json.loads((folder / "case.json").read_text())
    revisions = (folder / "revision").read_text().splitlines()
    if revisions[3].split()[0] != scene:
        raise ValueError("Wrong scene")
    bagfile = folder / "flight.bag"
    truth, t, estimate, raw_error, err, _, reports, _ = read_flight(bagfile)
    graph = json.loads((folder / "graph.json").read_text())
    for topic, allowed in [
        ("/evaluation/truth", {"/gps_handoff/sim_fix", "/lio_scene"}),
        ("/corridor/actors", set()),
    ]:
        for node in graph["sub"].get(topic, []):
            if not node.startswith("/record_") and node not in allowed:
                raise ValueError("Unexpected reference consumer " + node)
    if graph["pub"]["/lidar_slam/odom"] != ["/gps_handoff/localizer"]:
        raise ValueError("Expected fused navigation")
    if any(r["grid_sha256"] != reports[0]["grid_sha256"] for r in reports):
        raise ValueError("Localization map changed")
    tasks = [json.loads(row) for row in (folder / "tasks.jsonl").read_text().splitlines()]
    actors, actions, faults = [], [], []
    commands = []
    topics = ["/planning/pos_cmd"]
    if config["actors"]:
        topics += ["/corridor/actors", "/corridor/decision"]
    with rosbag.Bag(str(bagfile)) as bag:
        for topic, msg, _ in bag.read_messages(topics):
            if topic == "/planning/pos_cmd":
                v = msg.velocity
                commands.append((msg.header.stamp.to_sec(), (v.x * v.x + v.y * v.y + v.z * v.z) ** 0.5))
            elif topic == "/corridor/actors":
                actors.append(
                    (msg.header.stamp.to_sec(), [(p.position.x, p.position.y) for p in msg.poses])
                )
            else:
                report = json.loads(msg.data)
                if report.get("fault"):
                    faults.append([report["stamp"], report["fault"]])
                if report.get("action"):
                    actions.append(
                        [report["stamp"], "return" if report.get("return_to_lane") else report["action"]]
                    )
    if (
        config["actors"]
        and len(actors) < 2
        and any(r["goal"] == "P101" and r["state"] == "arrived" for r in tasks)
    ):
        raise ValueError("No pedestrian evidence in " + folder.name)
    if not tasks or tasks[-1]["stamp"] > truth[-1, 0] or tasks[0]["start"] < truth[0, 0]:
        raise ValueError("Incomplete trajectory " + folder.name)
    rows = []
    plans = []
    for task in tasks:
        if task["grid_sha256"] != reports[0]["grid_sha256"]:
            raise ValueError("Different localization and routing grids")
        start, stop = task["start"], task["stamp"]
        duration = stop - start
        span = truth[(truth[:, 0] >= start) & (truth[:, 0] <= stop)]
        ts, q = span[:, 0], span[:, 1:4]
        goal = np.array([task["target"][k] for k in "xyz"])
        delta = np.linalg.norm(q - goal, axis=1)
        hold = float(delta[ts >= stop - 1.0].max())
        if max(np.diff(ts)) > 0.03 or abs(ts[-1] - stop) > 0.01 or abs(ts[0] - start) > 0.01:
            raise ValueError("Truth recording gap " + folder.name)
        path = path_clearance(tree, q, 0.20)
        cmd_peak = max((v for at, v in commands if start <= at <= stop), default=None)
        gap = pedestrian_gap(ts, q, actors) if actors else None
        passed = (
            task["state"] == "arrived"
            and 1 <= duration <= 180
            and hold <= 0.30
            and not path["collision_episodes"]
            and (gap is None or gap >= 0.50)
        )
        mask = (t >= start) & (t <= stop)
        if config["case"] in ("joint", "exterior"):
            reference = np.column_stack([np.interp(t[mask], ts, c) for c in q.T])
            for stamp, pos, measured, error, raw in zip(
                t[mask], reference, estimate[mask, 1:4], err[mask], raw_error[mask]
            ):
                if abs(np.linalg.norm(pos - measured) - error) > 1e-4:
                    raise ValueError("Profile XYZ does not reproduce the position error")
                fields = [stamp - tasks[0]["start"], *pos, *measured, error, raw]
                profile.writerow([folder.name, task["goal"], *[round(v, 5) for v in fields]])
        distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
        end = ts >= ts[0] + 0.2
        peak = np.max((distance[end] - np.interp(ts[end] - 0.2, ts, distance)) / 0.2)
        samples = np.array(task["resources"], dtype=float)
        cpu = mem = None
        if len(samples) > 1 and np.isfinite(samples).all():
            cpu = float(np.ptp(samples[:, 2]) / np.ptp(samples[:, 1]))
            mem = float(np.max(samples[:, 3]) / 2**20)
        plans.extend(task["planning_ms"])
        rows.append(
            dict(
                run=folder.name,
                task=task["task_id"],
                origin=config["route"][task["task_id"] - 1],
                goal=task["goal"],
                result="pass" if passed else "fail",
                state=task["state"],
                reason=task["reason"] or ("deadline" if duration > 180 else ""),
                duration_s=duration,
                **path,
                arrival_m=float(delta[-1]),
                hold_max_m=hold,
                estimated_arrival_m=task["error_m"],
                min_person_m=gap,
                frames=int(mask.sum()),
                rmse_m=float(np.sqrt(np.mean(err[mask] ** 2))),
                raw_rmse_m=float(np.sqrt(np.mean(raw_error[mask] ** 2))),
                max_error_m=float(np.max(err[mask])),
                max_gap_s=float(np.diff(t[mask]).max()),
                avg_speed_mps=float(distance[-1] / duration),
                peak_200ms_mps=float(peak),
                peak_cmd_mps=cmd_peak,
                plan_ms=task["planning_ms"][0] if task["planning_ms"] else None,
                plans=len(task["planning_ms"]),
                replans=task["replans"],
                cpu_cores=cpu,
                memory_mib=mem,
                crossings=",".join(task["crossings"]),
            )
        )
    changes = []
    for r in reports:
        if not changes or changes[-1][1] != r["state"]:
            changes.append([round(r["stamp"] - tasks[0]["start"], 3), r["state"]])
    passed = len(rows) == len(config["route"]) - 1 and all(r["result"] == "pass" for r in rows)
    checks = {}
    if config["case"] == "recovery":
        checks = json.loads((folder / "recovery.json").read_text())
        checks["phases"] = [[round(a - tasks[0]["start"], 3), b] for a, b, _ in tasks[0]["phases"]]
        passed = (
            passed
            and reports[-1]["relocations"] >= 2
            and any(b == "paused" for a, b in checks["phases"])
        )
    if config["case"] == "joint":
        states = [x[1] for x in changes]
        passed = (
            passed
            and "LIO_ONLY" in states
            and states[0] == states[-1] == "FUSED"
            and any("west_up" in r["crossings"] for r in rows)
            and any("east_down" in r["crossings"] for r in rows)
        )
    if config["case"] == "exterior":
        passed = passed and any("exterior_down" in r["crossings"] for r in rows)
    if config["actors"]:
        passed = (
            passed
            and not faults
            and [a[1] for a in actions if a[1] in ("pause", "resume")][:2] == ["pause", "resume"]
        )
    if config["case"] == "rejoin":
        passed = passed and any(a[1] == "return" for a in actions)
    return dict(
        **config,
        checks=checks,
        run=folder.name,
        passed=passed,
        revision=revisions[0],
        diff_sha256=revisions[1].split()[0],
        super=revisions[2],
        scene_sha256=scene,
        grid_sha256=reports[-1]["grid_sha256"],
        image=revisions[5],
        kernel=revisions[4],
        bag_sha256=hashlib.sha256(bagfile.read_bytes()).hexdigest(),
        transitions=changes,
        relocations=reports[-1]["relocations"],
        map_updates=reports[-1]["updates"] - reports[0]["updates"],
        actions=[[round(t0 - tasks[0]["start"], 3), s] for t0, s in actions],
        faults=faults,
        actor_frames=len(actors),
        warnings=(folder / "sim.log")
        .read_text()
        .count("OptimizationExpTrajInPolytopes for new path failed"),
        planning_ms=plans,
        tasks=rows,
    )


def aggregate(runs):
    rows = [t for r in runs for t in r["tasks"]]
    plans = [v for r in runs for v in r["planning_ms"]]

    def values(key):
        return np.array([r[key] for r in rows])

    def rms(key):
        return float(np.sqrt(np.average(values(key) ** 2, weights=values("frames"))))

    person = [r["min_person_m"] for r in rows if r["min_person_m"] is not None]
    path = values("distance_m").sum()
    duration = values("duration_s").sum()
    return dict(
        runs=len(runs),
        passed_runs=sum(r["passed"] for r in runs),
        tasks=len(rows),
        passed_tasks=sum(r["result"] == "pass" for r in rows),
        distance_m=path,
        duration_s=duration,
        collision_episodes=int(values("collision_episodes").sum()),
        avg_arrival_m=values("arrival_m").mean(),
        max_arrival_m=values("arrival_m").max(),
        max_hold_m=values("hold_max_m").max(),
        min_clearance_m=values("min_clearance_m").min(),
        min_person_m=min(person) if person else None,
        raw_rmse_m=rms("raw_rmse_m"),
        rmse_m=rms("rmse_m"),
        max_error_m=values("max_error_m").max(),
        avg_speed_mps=path / duration,
        peak_200ms_mps=values("peak_200ms_mps").max(),
        peak_cmd_mps=max((v for v in values("peak_cmd_mps") if v is not None), default=None),
        plan_count=len(plans),
        plan_p50_ms=float(np.median(plans)) if plans else None,
        plan_p95_ms=float(np.percentile(plans, 95)) if plans else None,
        mean_cpu_cores=float(values("cpu_cores").mean()) if None not in values("cpu_cores") else None,
        peak_memory_mib=float(values("memory_mib").max()) if None not in values("memory_mib") else None,
        warnings=sum(r["warnings"] for r in runs),
        replans=int(values("replans").sum()),
    )


def write_reports(out, runs):
    with (out / "flights.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=runs[0]["tasks"][0].keys(), lineterminator="\n")
        writer.writeheader()
        for run in runs:
            for task in run["tasks"]:
                writer.writerow({k: round(v, 6) if isinstance(v, float) else v for k, v in task.items()})
    groups = {}
    for run in runs:
        key = "matrix" if run["case"].isdigit() else run["case"]
        groups.setdefault(key, []).append(run)
    summary = {k: aggregate(v) for k, v in groups.items()}
    if "matrix" in groups:
        pairs = {}
        for run in groups["matrix"]:
            pairs.setdefault(run["case"], []).append(run)
        matrix = summary["matrix"]
        matrix["complete_10x3"] = set(pairs) == {f"{n:02d}" for n in range(1, 11)} and all(
            len(group) == 3 for group in pairs.values()
        )
        with (out / "pairs.csv").open("w", newline="") as f:
            writer = csv.writer(f, lineterminator="\n")
            writer.writerow(
                [
                    "id",
                    "origin",
                    "goal",
                    "passed",
                    "trials",
                    "mean_s",
                    "mean_arrival_m",
                    "max_arrival_m",
                    "rmse_m",
                    "raw_rmse_m",
                    "min_clearance_m",
                    "collisions",
                ]
            )
            for case, group in sorted(pairs.items()):
                data = aggregate(group)
                writer.writerow(
                    [
                        case,
                        *group[0]["route"],
                        data["passed_runs"],
                        len(group),
                        round(data["duration_s"] / len(group), 3),
                        *[
                            round(data[k], 6)
                            for k in (
                                "avg_arrival_m",
                                "max_arrival_m",
                                "rmse_m",
                                "raw_rmse_m",
                                "min_clearance_m",
                            )
                        ],
                        data["collision_episodes"],
                    ]
                )
    for name, data in [("summary", summary), ("evidence", runs)]:
        (out / (name + ".json")).write_text(json.dumps(data, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folders", type=Path, nargs="+")
    args = parser.parse_args()
    cloud, scene = scene_cloud()
    tree = cKDTree(cloud, balanced_tree=False, leafsize=48)
    runs = []
    out = Path("/report")
    if len({d.resolve() for d in args.folders}) != len(args.folders):
        parser.error("Duplicate trial")
    with (out / "profile.csv").open("w", newline="") as f:
        profile = csv.writer(f, lineterminator="\n")
        profile.writerow(
            [
                "run",
                "goal",
                "elapsed_s",
                "x_m",
                "y_m",
                "z_m",
                "est_x_m",
                "est_y_m",
                "est_z_m",
                "error_m",
                "raw_error_m",
            ]
        )
        for folder in sorted(args.folders):
            r = audit(folder, tree, scene, profile)
            if any(prev["bag_sha256"] == r["bag_sha256"] for prev in runs):
                raise ValueError("Duplicate bag " + folder.name)
            runs.append(r)
            print(
                folder.name,
                r["passed"],
                [
                    (t["goal"], round(t["arrival_m"], 3), round(t["min_clearance_m"], 3))
                    for t in r["tasks"]
                ],
            )
    write_reports(out, runs)
