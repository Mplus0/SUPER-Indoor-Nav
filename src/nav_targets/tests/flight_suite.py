"""One independent, fixed-start simulator experiment. No map access for planning."""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

# Each entry lists explicit test inputs, not autonomous navigation decisions.
SPAWN = (-16, 3.48, 1.35, 1.5707963)
CASES = {
    "corridor": (SPAWN, [(-16, 5.5, 1.35, 0), (-24.78, 5.5, 1.35, 1.57), "A102"]),
    "direct": (SPAWN, ["A103"]),
    "between": ((-14.08, 8.8, 1.35, -1.57), ["A102"]),
    "staged": ((-14.08, 8.8, 1.35, -1.57),
               [(-14.08, 5.5, 1.35, 3.14), (-24.78, 5.5, 1.35, 1.57), "A102"]),
    "art": ((-35.5, 5.5, 1.35, 1.57), ["一号画室"]),
    "music": ((16.16, -2.4, 1.35, -1.57), ["合奏室"]),
    "vocal": ((3.26, 5.5, 1.35, -1.57), ["一号声乐室"]),
    "lobby": ((-16, 5.5, 1.35, -1.57), ["大厅"]),
    "upper": ((-7.44, 1.29, 5.094, 1.57), ["A202"]),
    "stairs": ((-12.48, 3.48, 1.35, -1.57),
               [(-12.48, -1.95, 3.222, -1.57), (-12.48, -8.1, 5.094, 0)]),
    "timeout": (SPAWN, [(-24.78, 5.5, 1.35, 0)]),
    "blocked": (SPAWN, [(-12, 7.3, 1.35, 0)]),
}


def run(case, directory, proc):
    import rosbag
    import rosgraph
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from quadrotor_msgs.msg import PositionCommand
    from sensor_msgs.msg import PointCloud2

    spawn, requests = CASES[case]
    until = time.monotonic() + 100
    while not rosgraph.is_master_online():
        if proc.poll() is not None or time.monotonic() > until:
            raise RuntimeError("roslaunch startup failed")
        time.sleep(.25)
    rospy.init_node("target_experiment", disable_signals=True)
    data = {k: [] for k in ("/goal", "/planning/pos_cmd", "/lidar_slam/odom")}
    subs = [rospy.Subscriber(k, cls, data[k].append)
            for k, cls in zip(data, (PoseStamped, PositionCommand, Odometry))]
    occ = []
    subs.append(rospy.Subscriber("/fsm_node/rog_map/occ", PointCloud2,
                                 lambda m: occ.append(m.width) if m.width else None, queue_size=1))
    while len(occ) < 4 or not data["/lidar_slam/odom"]:
        if time.monotonic() > until or proc.poll() is not None:
            raise RuntimeError("local map startup failed")
        time.sleep(.1)
    def xyz(msg):
        p = msg.pose.pose.position
        return p.x, p.y, p.z
    if math.dist(xyz(data["/lidar_slam/odom"][-1]), spawn[:3]) > .02:
        raise RuntimeError("wrong initial pose")
    segments = []
    for item in requests:
        table = "zhiyi_rooms_sample" if case in ("lobby", "art", "music", "vocal") else "zhiyi_rooms"
        args = (["--name", item, "--table", "scenes/" + table + ".json"]
                if isinstance(item, str) else ["--coord", *map(str, item)])
        cmd = [sys.executable, "-B", "-m", "src.nav_targets", "--ros", *args, "--radius", ".3",
               "--hold", "1", "--max-gap", ".5", "--timeout",
               str({"timeout": 1.2, "blocked": 10}.get(case, 24))]
        cli = subprocess.run(cmd, cwd="/project", stdout=subprocess.PIPE, timeout=50)
        result = json.loads(cli.stdout)
        segments.append(result)
        print(case, item, result["status"], result["reason"], result.get("error_m"), flush=True)
        if cli.returncode:
            break
    for sub in subs:
        sub.unregister()
    with rosbag.Bag(str(directory / "flight.bag"), "w") as bag:
        for topic, messages in data.items():
            for msg in messages:
                bag.write(topic, msg, msg.header.stamp)
    goals = data["/goal"]
    trace = [[m.header.stamp.to_sec(), *xyz(m)] for m in data["/lidar_slam/odom"]]
    report = dict(case=case, scene="duplex", spawn=spawn, requests=requests, segments=segments,
                  trace=trace, command_count=len(data["/planning/pos_cmd"]), goal_count=len(goals),
                  max_vel=os.environ["MAX_VEL"], inflation_step=3, occupancy_frames=len(occ))
    good = len(segments) == len(goals) == len(requests)
    for seg, g in zip(segments, goals):
        p = g.pose.position
        q = g.pose.orientation
        target = seg["target"]["pose"]
        sent = (p.x, p.y, p.z)
        stamp = g.header.stamp.to_sec()
        seg["sent_at"] = stamp
        if (g.header.frame_id != "world" or sent != tuple(target[k] for k in "xyz")
                or abs(2*math.atan2(q.z, q.w)-target["yaw"]) > 1e-6):
            raise RuntimeError("unexpected goal on wire")
        end = stamp + seg.get("elapsed_s", 0)
        held = [s for s in trace if end-seg.get("held_s", 0)-1e-6 <= s[0] <= end+1e-6]
        seg["held_frames"] = len(held)
        good &= (seg["status"] == "arrived" and len(held) >= 2 and
                 held[-1][0]-held[0][0] >= 1-1e-6 and
                 all(0 < b[0]-a[0] <= .5 for a,b in zip(held,held[1:])) and
                 all(math.dist(s[1:],sent) <= .3 for s in held) and
                 any(stamp <= m.header.stamp.to_sec() <= end for m in data["/planning/pos_cmd"]))
    report["verified"] = good
    expected = good
    if case == "blocked":
        expected = (not goals and segments[-1].get("blocked") is True
                    and segments[-1]["published"] is False)
    elif case == "timeout":
        expected = (len(goals) == 1 and segments[-1]["status"] == "not_arrived"
                    and segments[-1]["reason"] == "超时")
    report["expectation_met"] = expected
    (directory/"result.json").write_text(json.dumps(report, ensure_ascii=False, allow_nan=False))
    rospy.signal_shutdown("finished")
    if not expected:
        raise RuntimeError("goal or odometry check failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("case", choices=CASES)
    args = parser.parse_args()
    if not os.getenv("DISPLAY"):
        os.execvp("xvfb-run", ["xvfb-run", "-a", sys.executable, "-B", __file__, args.case])
    import rosgraph
    start, _ = CASES[args.case]
    if os.getenv("SCENE") != "duplex" or rosgraph.is_master_online():
        sys.exit("Use a fresh container of the requested scene")
    os.environ.update(dict(zip(("INIT_X","INIT_Y","INIT_Z","INIT_YAW"), map(str,start))))
    os.environ.update(MAX_VEL="1.0" if args.case in ("vocal","stairs") else "1.5", INFLATION_STEP="3")
    folder = Path("/ws/target-runs") / args.case
    folder.mkdir(exist_ok=True, parents=True)
    with (folder/"sim.log").open("w") as stream:
        launch = subprocess.Popen(["bash", "/project/docker/nav.sh", "sim"], stdout=stream,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        try:
            run(args.case, folder, launch)
        finally:
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()
            if launch.returncode:
                raise RuntimeError("roslaunch did not exit normally")
