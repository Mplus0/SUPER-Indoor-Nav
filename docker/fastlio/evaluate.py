"""Offline only. Align the raw FAST-LIO baseline once at the stationary start."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import rosbag
from tf.transformations import euler_from_quaternion

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from duplex_truth import truth as scene_cloud
from evaluate_duplex import clearance


def read_flight(bag_path):
    streams = {"/evaluation/truth": [], "/lidar_slam/odom": [], "/fastlio/odom": []}
    reports = []
    fixes = 0
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, _ in bag.read_messages([*streams, "/gps_handoff/status", "/gps/fix"]):
            if topic == "/gps_handoff/status":
                reports.append(json.loads(msg.data))
            elif topic == "/gps/fix":
                fixes += 1
            else:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                yaw = euler_from_quaternion((q.x, q.y, q.z, q.w))[2]
                streams[topic].append([msg.header.stamp.to_sec(), p.x, p.y, p.z, yaw])
    if not reports or any(len(data) < 2 for data in streams.values()):
        raise ValueError("Missing synchronized reference, LIO, estimate or status")
    truth, estimate, raw = [np.array(v) for v in streams.values()]
    for data in (truth, estimate, raw):
        if not np.isfinite(data).all() or (np.diff(data[:, 0]) <= 0).any():
            raise ValueError("Nonfinite data or non-increasing timestamps")
    t, i, j = np.intersect1d(estimate[:, 0], raw[:, 0], return_indices=True)
    inside = (t >= truth[0, 0]) & (t <= truth[-1, 0])
    t, est, lidar = t[inside], estimate[i[inside]], raw[j[inside]]
    if len(t) < 2 or len(t) < 0.95 * len(estimate):
        raise ValueError("Insufficient timestamp coverage")
    truth[:, 4] = np.unwrap(truth[:, 4])
    reference = np.column_stack([np.interp(t, truth[:, 0], col) for col in truth[:, 1:].T])
    d = reference[0, 3] - lidar[0, 4]
    c, s = np.cos(d), np.sin(d)
    baseline = (lidar[:, 1:4] - lidar[0, 1:4]) @ np.array(
        [[c, s, 0], [-s, c, 0], [0, 0, 1]]
    ) + reference[0, :3]
    raw_error = np.linalg.norm(baseline - reference[:, :3], axis=1)
    error = np.linalg.norm(est[:, 1:4] - reference[:, :3], axis=1)
    yaw_error = np.abs(np.degrees(np.angle(np.exp(1j * (est[:, 4] - reference[:, 3])))))
    return truth, t, est, raw_error, error, yaw_error, reports, fixes


def evaluate(bag_path):
    truth, t, est, raw_error, error, yaw_error, reports, fixes = read_flight(bag_path)
    # Evaluate clearance against the full-rate simulated trajectory, not estimated poses.
    positions = truth[(truth[:, 0] >= t[0]) & (truth[:, 0] <= t[-1]), 1:4]
    cloud, digest = scene_cloud()
    footprint = clearance(cloud, positions, 0.20)
    transitions = []
    for r in reports:
        if not transitions or r["state"] != transitions[-1]["state"]:
            transitions.append(
                {
                    "elapsed_s": round(max(0.0, r["stamp"] - t[0]), 3),
                    "state": r["state"],
                    "reason": r["reason"],
                }
            )
    return {
        "bag_sha256": hashlib.sha256(bag_path.read_bytes()).hexdigest(),
        "map": reports[-1]["map"],
        "grid_sha256": reports[-1]["grid_sha256"],
        "frames": len(t),
        "duration_s": round(t[-1] - t[0], 3),
        "max_gap_s": round(float(np.diff(t).max()), 4),
        "fixes": fixes,
        "transitions": transitions,
        "baseline_rmse_m": float(np.sqrt(np.mean(raw_error**2))),
        "rmse_m": float(np.sqrt(np.mean(error**2))),
        "max_error_m": float(error.max()),
        "final_error_m": float(error[-1]),
        "max_yaw_error_deg": float(yaw_error.max()),
        "max_step_m": float(np.linalg.norm(np.diff(est[:, 1:4], axis=0), axis=1).max()),
        "scene_sha256": digest,
        **footprint,
        "map_updates": reports[-1]["updates"] - reports[0]["updates"],
        "relocations": reports[-1]["relocations"],
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    print(json.dumps(evaluate(parser.parse_args().bag), indent=2, allow_nan=False))
