"""Isolated indoor settings for the head-on experiment. Never edit upstream YAML."""
import os
from pathlib import Path
import subprocess
import sys
import yaml

assert os.environ['SCENE']=='duplex'
subprocess.run(['python3','/project/docker/configure.py'],check=True)
source=Path(os.environ['NAV_RUN'])
cfg=yaml.safe_load((source/'super.yaml').read_text())
run=source/'headon'
run.mkdir(exist_ok=True)
(run/'sim.yaml').write_bytes((source/'sim.yaml').read_bytes())
os.environ['NAV_RUN']=str(run)
# Planning buffer is deliberately larger than the physical 0.20 m model.
# The corridor needs the original long view past the group to rejoin the lane.
cfg['super_planner'].update(robot_r=.30,obs_skip_num=1,planning_horizon=7.,receding_dis=4.)
cfg['rog_map']['inflation_step']=5
# First-floor experiment only. Limit planner headroom before the independent
# height interlock, so avoidance stays lateral in the open stairwell map.
cfg['rog_map'].update(virtual_ground_height=-.1,virtual_ceil_height=3.0)
cfg['rog_map']['ros_callback']['cloud_topic']='/corridor/planning_cloud'
# Faster decay for previously occupied cells crossed by a new free ray.
if os.environ.get('HEADON_DECAY','fast')=='fast':
    cfg['rog_map']['raycasting'].update(p_miss=.32,p_max=.94)
cfg['rog_map']['visualization']['time_rate']=5
cfg['traj_opt']['boundary']['max_vel']=1.2
(run/'super.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False))
os.execvp('roslaunch',['roslaunch','/project/src/dynamic_obstacle_demo/duplex.launch',*sys.argv[1:]])
