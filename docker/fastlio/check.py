"""One isolated, open-loop simulation. Only this evaluator subscribes to truth."""
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rosgraph
import rospy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import Imu, PointCloud2

OUT = Path('/ws/lio/results')
EST = '/fastlio/odom'
TRUTH = '/evaluation/truth'
SCAN = '/quad0_pcl_render_node/sensor_cloud'
IMU = '/quad_0/imu'
WALL_TIMEOUT_S = 240


def wall_timeout(signum, frame):
    # A simulated-time rospy.Rate.sleep() may never return if /clock stalls.
    raise RuntimeError(f"FAST-LIO self-check exceeded {WALL_TIMEOUT_S} wall seconds")


def sample(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return msg.header.stamp.to_sec(), p.x, p.y, p.z, yaw


def metrics(truth, estimate, start):
    # Compare relative orientations and positions in the start frame, never
    # fit a trajectory or feed an evaluation transform to the estimator.
    ref = np.array(truth)
    samples = np.array(estimate)
    est = samples[:, :5]
    wall = samples[:, 5] - samples[0, 5]
    if wall[-1] <= 0:
        raise RuntimeError("Invalid monotonic arrival times")
    t = est[:, 0]
    if len(t) < 2 or t[0] > start or t[-1] < start+6 or t[-1] > ref[-1, 0]+.01:
        raise RuntimeError(f"Estimate coverage {t[0]-start:.3f} to {t[-1]-start:.3f} seconds")
    synced = np.column_stack([np.interp(t, ref[:, 0], col) for col in ref[:, 1:].T])
    x, y, z, yaw = ref[0, 1:]
    c, s = math.cos(yaw), math.sin(yaw)
    synced -= (x, y, z, yaw)
    synced[:, :2] = synced[:, :2] @ np.array([[c, -s], [s, c]])
    error = np.linalg.norm(est[:, 1:4]-synced[:, :3], axis=1)
    angle = np.abs(np.degrees(np.angle(np.exp(1j*(est[:, 4]-synced[:, 3])))))
    with (OUT/'trajectory.csv').open('w') as stream:
        rows = csv.writer(stream)
        rows.writerow('stamp,x,y,z,yaw,ref_x,ref_y,ref_z,ref_yaw,error_m,yaw_error_deg,wall_elapsed_s'.split(','))
        rows.writerows(np.column_stack((est, synced, error, angle, wall)))
    dt = np.diff(t)
    # Both durations span exactly the first and last received estimate.
    duration = t[-1]-t[0]
    displacement = np.linalg.norm(est[-1, 1:4]-est[0, 1:4])
    yaw_est = np.unwrap(est[:, 4])
    turn = np.degrees(yaw_est[-1]-yaw_est[0])
    return dict(frames=len(t), duration_s=duration, wall_duration_s=wall[-1],
                realtime_factor=duration/wall[-1], max_gap_s=dt.max(),
                min_gap_s=dt.min(), position_rmse_m=np.sqrt(np.mean(error**2)),
                max_error_m=error.max(), final_error_m=error[-1],
                max_yaw_error_deg=angle.max(), final_yaw_error_deg=angle[-1],
                displacement_m=displacement, turn_deg=turn,
                motion_ok=bool(abs(displacement-2.) <= .2 and abs(turn+90.) <= 5.))


def evaluate(proc):
    deadline = time.monotonic()+100
    while not rosgraph.is_master_online() or not rospy.get_param('/use_sim_time', False):
        if proc.poll() is not None or time.monotonic() > deadline:
            raise RuntimeError("Missing ROS master")
        time.sleep(.1)
    rospy.init_node("lio_evaluator", disable_signals=True)
    truth, estimate, inertial, scans = [], [], [], []

    def on_estimate(m):
        received = time.monotonic()
        estimate.append((*sample(m), received))

    def scan(m):
        fields = {f.name for f in m.fields}
        if m.header.frame_id == 'lidar' and fields >= {'x', 'y', 'z', 'intensity'} and m.width:
            scans.append(m.header.stamp.to_nsec())

    def imu(m):
        a = m.linear_acceleration
        w = m.angular_velocity
        inertial.append((m.header.stamp.to_nsec(), a.x, a.y, a.z, w.x, w.y, w.z))

    subs = [rospy.Subscriber(TRUTH, Odometry, lambda m: truth.append(sample(m))),
            rospy.Subscriber(EST, Odometry, on_estimate),
            rospy.Subscriber(SCAN, PointCloud2, scan, queue_size=2, buff_size=2**24),
            rospy.Subscriber(IMU, Imu, imu)]
    cmd = rospy.Publisher('/planning/pos_cmd', PositionCommand, queue_size=1)
    while len(estimate)<10 or not truth or not scans or not inertial or not cmd.get_num_connections():
        if time.monotonic()>deadline or proc.poll() is not None:
            raise RuntimeError(f"Startup failed: truth/est/imu/scan {list(map(len,[truth,estimate,inertial,scans]))}")
        time.sleep(.1)
    subscribers = dict(rosgraph.Master(rospy.get_name()).getSystemState()[1])
    if subscribers.get(TRUTH) != [rospy.get_name()]:
        raise RuntimeError("Unexpected truth subscriber")
    if rospy.get_param('/preprocess/lidar_type') != 4:
        raise RuntimeError("Expected FAST-LIO MARSIM mode")
    print("FAST-LIO ready, beginning translation and turn", flush=True)
    start = rospy.get_time()
    rate = rospy.Rate(100)
    while True:
        if proc.poll() is not None:
            raise RuntimeError("roslaunch exited during manoeuvre")
        elapsed = rospy.get_time()-start
        u = min(1., elapsed/5)
        f = u**3*(10-15*u+6*u*u)
        msg = PositionCommand()
        msg.header.stamp = rospy.Time.now()
        msg.position.x, msg.position.y, msg.position.z = -16., 3.48+2*f, 1.35
        msg.velocity.y = 2*30*u*u*(1-u)**2/5
        msg.acceleration.y = 2*60*u*(1-u)*(1-2*u)/25
        msg.yaw = math.pi/2*(1-f)
        cmd.publish(msg)
        if elapsed > 7:
            break
        rate.sleep()
    print("Frames, lag (s)", len(estimate), rospy.get_time()-estimate[-1][0])
    for sub in subs:
        sub.unregister()
    result = metrics(truth, estimate, start)
    data = np.asarray(inertial)
    stamps = set(row[0] for row in inertial)
    result.update(scans=len(scans), imu_frames=len(inertial), final_lag_s=truth[-1][0]-estimate[-1][0],
                  synced=sum(t in stamps for t in scans),
                  rest_acc_z=float(np.mean(data[:50, 3])),
                  peak_gyro_z=float(np.max(np.abs(data[:, 6]))))
    # Local smoke criteria for this synthetic manoeuvre only.
    result['passed'] = bool(result['motion_ok']
                            and 0 < result['min_gap_s'] and result['max_gap_s'] < .3
                            and result['final_lag_s'] < .3
                            and result['max_error_m'] < .2 and result['max_yaw_error_deg'] < 5
                            and result['synced'] >= .95*len(scans) and np.isfinite(data).all())
    report = json.dumps(result, indent=2, allow_nan=False)
    (OUT/'metrics.json').write_text(report+'\n')
    print(report, flush=True)
    return result['passed']


if __name__ == '__main__':
    if rosgraph.is_master_online() or any(os.getenv(k) for k in ('INIT_X','INIT_Y','INIT_Z','INIT_YAW')):
        raise SystemExit("Use an isolated nav container with the default lobby spawn")
    OUT.mkdir(parents=True, exist_ok=True)
    signal.signal(signal.SIGALRM, wall_timeout)
    with (OUT/'ros.log').open('w') as log:
        proc = subprocess.Popen(['roslaunch','duplex_lio','marsim.launch'], stdout=log,
                                stderr=subprocess.STDOUT, start_new_session=True)
        try:
            signal.setitimer(signal.ITIMER_REAL, WALL_TIMEOUT_S)
            passed = evaluate(proc)
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0)
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=35)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(timeout=5)
    raise SystemExit(0 if passed else 1)
