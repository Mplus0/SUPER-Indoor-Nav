"""Run one isolated trial. The mission client never subscribes to ground truth."""

import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

import rosgraph
import rospy
from std_msgs.msg import String, Time
from std_srvs.srv import Trigger
from src.duplex_route.client import Navigator
from src.nav_targets import resolve_target
from src.nav_targets.targets import ROOMS

OUT = Path("/evidence")
# All positions in world. Special waypoints are only goals of the benchmark.
EXTRA = {
    "plaza": (-16.0, -32.6, 1.63, 1.5707963),
    "hall": (-16.0, 5.5, 1.35, 0.0),
    "bottom": (38.56, -30.1, 1.63, -1.5707963),
}
CASES = {
    "01": ["LOBBY", "A103"],
    "02": ["A103", "A102"],
    "03": ["P101", "V101"],
    "04": ["V101", "P102"],
    "05": ["LOBBY", "A202"],
    "06": ["A202", "LOBBY"],
    "07": ["M101", "D202"],
    "08": ["D202", "M101"],
    "09": ["D202", "TERRACE"],
    "10": ["plaza", "LOBBY"],
    "people": ["hall", "P101"],
    "rejoin": ["hall", "P101"],
    "clear": ["hall", "P101"],
    "joint": ["plaza", "LOBBY", "hall", "P101", "A202", "D202", "M101", "LOBBY", "plaza"],
    "exterior": ["D202", "TERRACE", "bottom", "plaza", "LOBBY"],
    "recovery": ["LOBBY", "A202"],
}
TOPICS = [
    "/evaluation/truth",
    "/fastlio/odom",
    "/lidar_slam/odom",
    "/gps_handoff/status",
    "/gps/fix",
    "/goal",
    "/planning/pos_cmd",
    "/corridor/actors",
    "/corridor/start",
    "/corridor/decision",
]
TABLE = json.loads(ROOMS.read_text())


def target(name):
    if name in EXTRA:
        return EXTRA[name]
    p = resolve_target(dict(kind="name", name=name), TABLE).pose
    return p.x, p.y, p.z, p.yaw


def launch(log, *args):
    with (OUT / (log + ".log")).open("w") as f:
        return subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)


def resources():
    base = Path("/sys/fs/cgroup")
    if (base / "memory.current").is_file():
        usage = dict(line.split() for line in (base / "cpu.stat").read_text().splitlines())
        return [
            time.monotonic(),
            int(usage["usage_usec"]) / 1e6,
            int((base / "memory.current").read_text()),
        ]
    return [time.monotonic(), None, None]


def run(case):
    route = CASES[case]
    dynamic = case in ("people", "joint", "rejoin")
    initial = "global" if case in ("joint", "recovery") else "known"
    os.environ.update(dict(zip(("INIT_X", "INIT_Y", "INIT_Z", "INIT_YAW"), map(str, target(route[0])))))
    os.environ["LIO_INIT"] = initial
    os.environ["LIO_PEOPLE"] = "true" if dynamic else "false"
    config = dict(
        case=case,
        route=route,
        spawn=target(route[0]),
        init=initial,
        gpu=os.environ.get("BENCH_GPU"),
        actors=3 if dynamic else 0,
    )
    (OUT / "case.json").write_text(json.dumps(config, indent=2))
    print(config)
    procs = [launch("sim", "bash", "docker/fastlio/run.sh", "fused")]
    deadline = time.monotonic() + 60
    while not rosgraph.is_master_online() or not rosgraph.Master("/trial").hasParam("/use_sim_time"):
        if time.monotonic() > deadline or procs[0].poll() is not None:
            raise RuntimeError("Simulator did not start, see sim.log")
        time.sleep(0.2)
    rospy.init_node("benchmark", disable_signals=True)
    if dynamic:
        procs.append(launch("actors", "python3", "-Bu", "src/dynamic_obstacle_demo/lio_scene.py", case))
    procs.append(
        launch(
            "server", "python3", "-Bu", "-m", "src.duplex_route.server", "--map", "manual", "--avoidance"
        )
    )
    rospy.wait_for_service("/duplex_nav/get_status", timeout=75)
    nav = Navigator()
    trigger = rospy.Publisher("/corridor/start", Time, queue_size=1, latch=True)
    for name in ("sim.yaml", "super.yaml"):
        shutil.copyfile(Path(os.environ["NAV_RUN"]) / name, OUT / name)
    bag = launch("recorder", "rosbag", "record", "--lz4", "-O", str(OUT / "flight.bag"), *TOPICS)
    try:
        time.sleep(2.0)
        pubs, subs, _ = map(dict, rosgraph.Master(rospy.get_name()).getSystemState())
        assert len(pubs["/goal"]) == 1 and pubs["/planning/pos_cmd"] == ["/fsm_node"]
        assert pubs["/lidar_slam/odom"] == pubs["/cloud_registered"] == ["/gps_handoff/localizer"]
        assert not subs.get("/debug/ground_truth") and (OUT / "flight.bag.active").exists()
        (OUT / "graph.json").write_text(json.dumps(dict(pub=pubs, sub=subs), indent=2))
        if case == "recovery":
            # Check rejection and a deliberate global search at a stopped launch.
            try:
                nav.navigate(-12.0, 7.3, 1.35)
            except ValueError as exc:
                rejection = str(exc)
            else:
                raise RuntimeError("Wall target accepted")
            assert nav.get_status()["task_id"] == 0
            topic = "/gps_handoff/status"
            before = json.loads(rospy.wait_for_message(topic, String, timeout=5).data)
            start = rospy.get_time()
            ack = rospy.ServiceProxy("/gps_handoff/relocalize", Trigger)()
            if not ack.success:
                raise RuntimeError(ack.message)
            while rospy.get_time() - start < 15:
                after = json.loads(rospy.wait_for_message(topic, String, timeout=5).data)
                if (
                    after["valid"]
                    and after["tracking"] == "TRACKING"
                    and after["relocations"] > before["relocations"]
                ):
                    break
                time.sleep(0.05)
            else:
                raise TimeoutError("No confirmed global match")
            checks = dict(
                rejection=rejection,
                requested=start,
                recovered=after["stamp"],
                elapsed_s=after["stamp"] - start,
                score=after["score"],
            )
            (OUT / "recovery.json").write_text(json.dumps(checks, indent=2))
            print(checks)
        with (OUT / "tasks.jsonl").open("w", buffering=1) as results:
            for goal in route[1:]:
                first = nav.navigate(*target(goal))
                start = first["stamp"]
                print(goal, start, flush=True)
                sent = False
                paused_at = None
                samples = []
                phases = []
                limit = time.monotonic() + 600
                while time.monotonic() < limit:
                    status = nav.get_status()
                    assert status["task_id"] == first["task_id"]
                    t = status["stamp"]
                    if not samples or t - samples[-1][0] >= 0.5:
                        samples.append([t, *resources()])
                    phase = [status["state"], status["avoidance"]]
                    if not phases or phase != phases[-1][1:]:
                        phases.append([t, *phase])
                    if dynamic and goal == "P101" and not sent and status["pose"]["x"] >= -14.55:
                        assert trigger.get_num_connections()
                        trigger.publish(Time(data=rospy.Time.from_sec(t)))
                        sent = True
                    if case == "recovery":
                        if not sent and status["state"] == "flying" and status["speed_mps"] > 0.4:
                            nav.pause()
                            sent = True
                        if status["state"] == "paused":
                            if paused_at is None:
                                paused_at = t
                            if t - paused_at >= 2:
                                nav.resume()
                    if status["state"] in ("arrived", "failed", "cancelled") or t - start > 180:
                        break
                    time.sleep(0.06)
                status.update(goal=goal, start=start, phases=phases, resources=samples)
                results.write(json.dumps(status) + "\n")
                print(goal, status["state"], status["reason"], round(t - start, 2), status["crossings"])
                if status["state"] != "arrived" or t - start > 180:
                    break
        time.sleep(1.0)
    finally:
        os.killpg(bag.pid, signal.SIGINT)
        bag.wait(timeout=20)
    # Exiting this single-use container also stops the simulator and ROS master.


if __name__ == "__main__":
    run(sys.argv[1])
