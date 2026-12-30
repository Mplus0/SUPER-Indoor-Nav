"""Derive Noetic YAML files in the writable volume. Never edit upstream."""
import os
import hashlib
import math
import tempfile
import numpy as np
from pathlib import Path
import yaml


def override(name, default):
    """Compose forwards unset options as empty strings. Preserve the YAML scalar type."""
    raw = os.environ.get(name, '').strip()
    if not raw:
        return default
    try:
        value = type(default)(raw)
    except ValueError:
        raise SystemExit(f'{name} must be a valid {type(default).__name__}, got {raw!r}')
    if isinstance(value, float) and not math.isfinite(value):
        raise SystemExit(f'{name} must be finite, got {raw!r}')
    return value


workspace = Path('/ws/src/SUPER')
sim = workspace / 'mars_uav_sim'
scene = os.environ['SCENE']
run = Path(os.environ['NAV_RUN'])
pcd = Path(os.environ['NAV_MAP'])
position = dict(x=override('INIT_X', -16.), y=override('INIT_Y', 3.48),
                z=override('INIT_Z', 1.35))
yaw = override('INIT_YAW', 1.5707963)
max_vel = override('MAX_VEL', 1.5)
if max_vel <= 0:
    raise SystemExit('MAX_VEL must be positive (m/s)')
if scene == 'indoor':
    # Coarse first-floor footprint only, not an obstacle clearance test.
    x, y = position['x'], position['y']
    if not ((-36.836 <= x <= -4.636 and -10.42 <= y <= 21.62)
            or (-.42 <= x <= 32.74 and -16.74 <= y <= 18.02)
            or (-4.67 <= x <= -.37 and 3.6 <= y <= 7.4)):
        raise SystemExit('INIT_X/INIT_Y outside indoor floor. Use SCENE=duplex for outdoor starts.')
if not pcd.is_file():
    raise SystemExit(f'Expected {pcd}. Obtain the binary map from the team before starting.')
with pcd.open('rb') as f:
    header = {}
    for _ in range(32):
        line = f.readline(512).decode('ascii').strip()
        if line.startswith('#'):
            continue
        key, value = line.split(maxsplit=1)
        header[key] = value
        if key == 'DATA':
            break
    size = f.tell()
expected = {'FIELDS':'x y z', 'SIZE':'4 4 4', 'TYPE':'F F F', 'COUNT':'1 1 1',
            'HEIGHT':'1','VERSION':'0.7','DATA':'binary'}
points = int(header['POINTS'])
if (any(header.get(k) != v for k,v in expected.items()) or points <= 0
        or int(header['WIDTH']) != points or pcd.stat().st_size != size + 12*points):
    raise SystemExit(f'Invalid binary XYZ PCD: {pcd}')
# The simulator loads pcl::PointXYZI. Preserve XYZ bit-for-bit and supply a
# neutral intensity only to its private copy in the persistent workspace.
digest = hashlib.sha256()
with pcd.open('rb') as f:
    for block in iter(lambda: f.read(1024*1024), b''):
        digest.update(block)
checksum = digest.hexdigest()
cache = run / 'map_xyzi.pcd'
stamp = run / 'source.sha256'
target_header = (f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n'
                 f'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {points}\nHEIGHT 1\n'
                 f'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {points}\nDATA binary\n').encode()
if not (cache.exists() and stamp.exists() and stamp.read_text()==checksum
        and cache.stat().st_size == len(target_header)+points*16):
    with tempfile.NamedTemporaryFile(dir=run) as temp, pcd.open('rb') as source:
        source.seek(size)
        temp.write(target_header)
        for start in range(0,points,250000):
            n=min(points-start,250000)
            data=np.ones((n,4),dtype='<f4')
            data[:,:3]=np.fromfile(source,dtype='<f4',count=n*3).reshape(n,3)
            if not np.isfinite(data).all():
                raise ValueError('Map contains non-finite values')
            temp.write(data.tobytes())
        temp.flush()
        os.link(temp.name, temp.name+'.ready')
        os.replace(temp.name+'.ready', cache)
    stamp.write_text(checksum)
print('Map SHA-256:',checksum)
# MARSIM constructs ROOT_DIR + "pcd/" + pcd_name from its inline config.
for pkg in ('marsim_render', 'perfect_drone_sim'):
    link = sim / pkg / 'pcd' / pcd.name
    link.parent.mkdir(exist_ok=True)
    if link.is_symlink():
        link.unlink()
    link.symlink_to(cache)
sensor = yaml.safe_load((sim/'perfect_drone_sim/config/click.yaml').read_text())
sensor.update(pcd_name=pcd.name, init_position=position,
              init_yaw=yaw, sensing_horizon=16., sensing_rate=10,
              polar_resolution=.6, depth_image_en=False)
# Optional MARSIM no-return markers at twice the sensing horizon. The
# preflight baseline remains unchanged unless explicitly requested.
if os.environ.get('MARSIM_INF_POINTS') == '1':
    sensor['inf_point_en'] = True
planner = yaml.safe_load((workspace/'super_planner/config/click_smooth_ros1.yaml').read_text())
dual = scene == 'duplex'
# The upstream FSM overrides incoming Z when click_height > -5.
planner['fsm'].update(click_height=-6.0 if dual else 1.35, click_goal_topic='/goal')
planner['traj_opt']['boundary'].update(max_vel=max_vel, max_acc=2.0)
planner['astar']['map_voxel_num'] = [180,180,80]
grid = planner['rog_map']
grid.update(load_pcd_en=False, map_size=[24,24,10], virtual_ground_height=-2.0 if dual else -.1,
            virtual_ceil_height=7.1 if dual else 3., inflation_resolution=.1, inflation_step=3)
# Keep the literal baseline above readable by the offline room checker.
steps = override('INFLATION_STEP', grid['inflation_step'])
height = grid['virtual_ceil_height'] - grid['virtual_ground_height']
if not 0 <= steps < height / (2 * grid['inflation_resolution']):
    raise SystemExit('INFLATION_STEP must be nonnegative and leave vertical clearance')
grid['inflation_step'] = steps
grid['ros_callback'].update(enable=True,cloud_topic='/cloud_registered',odom_topic='/lidar_slam/odom')
grid['raycasting'].update(enable=True,local_update_box=[20,20,9],ray_range=[.2,16.])
for name, data in [('sim',sensor),('super',planner)]:
    (run/(name+'.yaml')).write_text(yaml.safe_dump(data,sort_keys=False))
print(f'{scene}: {points:,} XYZ points, config {run}, spawn {sensor["init_position"]}')
if any(os.environ.get(k, '').strip() for k in
       ('INIT_X', 'INIT_Y', 'INIT_Z', 'INIT_YAW', 'INFLATION_STEP', 'MAX_VEL')):
    print(f'Configured yaw={yaw} rad, inflation_step={steps}, max_vel={max_vel} m/s')
