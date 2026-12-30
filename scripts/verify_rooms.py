"""Offline semantic fixture, exact point-to-polyline clearance and doorway inflation checks."""
import ast
import hashlib
import json
import math
import sys

import numpy as np

from indoor_truth import ROOT, SCENES, catalog, read_json, truth

RADIUS = .45
VOCAL = {f'V10{i}' for i in range(1,5)}
SAMPLE = ('LOBBY','A101','M101','V101')


def inflation_config():
    # Read literals without executing configure.py or requiring ROS, PCL or YAML.
    source = (ROOT/'docker/configure.py').read_text()
    for node in ast.walk(ast.parse(source)):
        if (isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute)
                and isinstance(node.func.value,ast.Name) and node.func.value.id=='grid'
                and node.func.attr=='update'):
            kw = {k.arg:ast.literal_eval(k.value) for k in node.keywords
                  if k.arg in ('inflation_resolution','inflation_step')}
            res, steps = kw['inflation_resolution'], kw['inflation_step']
            if res>0 and type(steps)==int and steps>=0:
                return res, steps
    raise ValueError('Check inflation configuration in docker/configure.py')


def fixture():
    full = read_json(SCENES/'zhiyi_rooms.json')
    sample = read_json(SCENES/'zhiyi_rooms_sample.json')
    if sample != dict(full, rooms={k:full['rooms'][k] for k in SAMPLE}):
        raise ValueError('Sample differs from the catalog. Regenerate with scripts/build_rooms.py')
    return {k:hashlib.sha256((SCENES/k).read_bytes()).hexdigest()
            for k in ('zhiyi_rooms.json','zhiyi_rooms_sample.json')}


class Cloud:
    """X bins support repeated local distance queries without a SciPy dependency."""
    def __init__(self, points):
        bins = np.floor(points[:,0]).astype(np.int32)
        order = np.argsort(bins,kind='stable')
        self.points = points[order]
        self.bins = bins[order]

    def box(self, lo, hi):
        left,right = np.searchsorted(self.bins,[math.floor(lo[0]),math.floor(hi[0])+1])
        q = self.points[left:right]
        keep = ((q[:,1]>=lo[1]) & (q[:,1]<=hi[1]) & (q[:,2]>=lo[2]) & (q[:,2]<=hi[2])
                & (q[:,0]>=lo[0]) & (q[:,0]<=hi[0]))
        return q[keep].astype(float)

    def clearance(self, a, b):
        # For any closer point, every coordinate must lie inside the padded box.
        # Projection onto the closed segment covers endpoints and all intermediate t.
        delta = b-a
        length2 = delta @ delta
        for pad in (.95,1.8,3.6):
            q = self.box(np.minimum(a,b)-pad,np.maximum(a,b)+pad)
            if not len(q):
                continue
            diff = q-a
            if length2:
                t = np.clip(np.einsum('ij,j->i', diff, delta)/length2,0,1)
                diff -= t[:,None]*delta
            d2 = np.einsum('ij,ij->i', diff, diff)
            best = math.sqrt(float(d2.min()))
            if best<=pad:
                return best
        raise ValueError(f'No nearby floor or obstacle for {a} to {b}')


def approach(item):
    """Independent geometric fixtures only. Never published as goals or used by exploration."""
    code = item['id']
    goal = item['goal_pose'][:3]
    if code=='LOBBY':
        return np.array([[-16,5.5,1.35],goal])
    door = item['door_pose'][:3]
    x,_,z = door
    if item['floor']==1:
        waypoints = [[-16,5.5,z],[x,5.5,z]]
    else:
        # Start at the upper west landing. Go around the stairwell on the target side.
        side = -20.15 if code=='A201' else -8.3
        waypoints = [[-12.48,-8.1,z],[side,-8.1,z],[side,1.29,z]]
        if code=='TERRACE':
            waypoints += [[27.9,1.29,z],[27.9,-3.98,z]]
        else:
            waypoints.append([x,1.29,z])
    return np.array(waypoints+[door,goal],float)


def vocal_passage(cloud, item, width, resolution, steps):
    # Static ROG-Map approximation: ORIGIN_AT_CORNER, floor(x / res),
    # integer Euclidean dilation. Only real PCD samples count as occupied.
    x,y,z = item['door_pose'][:3]
    r = resolution
    side = r*steps
    if not math.isclose(width,1.02):
        raise ValueError(f'Unexpected width for {item["id"]}')
    # Check a straight 1.2 m crossing at fixed Z, across the full door width.
    xs = np.arange(math.floor((x-width/2)/r),math.floor((x+width/2)/r)+1)
    xs = xs[np.abs((xs+.5)*r-x)<width/2]
    ys = np.arange(math.floor((y-.6)/r),math.floor((y+.6)/r)+1)
    zi = math.floor(z/r)
    lo = np.array([xs[0],ys[0],zi])-steps
    hi = np.array([xs[-1],ys[-1],zi])+steps+1
    q = cloud.box(lo*r,hi*r)
    obstacles = np.unique(np.floor(q*(1/r)).astype(int),axis=0)
    blocked = np.zeros((len(xs),len(ys)),dtype=bool)
    for ix,iy,iz in obstacles:
        if abs(iz-zi)>steps:
            continue
        if steps==1:  # ROG-Map uses the full 3x3x3 neighbourhood for step 1.
            blocked |= (np.abs(xs[:,None]-ix)<=1) & (np.abs(ys-iy)<=1)
        else:
            blocked |= (xs[:,None]-ix)**2 + (ys-iy)**2 + (zi-iz)**2 <= steps**2
    columns = xs[~blocked.any(axis=1)]
    centre_col = math.floor(x/r)
    centres = (columns+.5)*r
    # An inflated-map free column can still be too close to a jamb for the
    # independent 0.45 m envelope. Test each surviving straight line in metres.
    margins = [cloud.clearance(np.array([cx,y-.6,z]),np.array([cx,y+.6,z]))-RADIUS
               for cx in centres]
    safe_columns = columns[np.asarray(margins)>0]
    return dict(width_m=width, nominal_open_m=round(width-2*side,6),
                centre_column_open=bool(centre_col in columns),
                centre_column_envelope_ok=bool(centre_col in safe_columns),
                straight_column_centres_x_m=np.round(centres,6).tolist(),
                column_envelope_margins_m=np.round(margins,6).tolist(),
                safe_column_centres_x_m=np.round((safe_columns+.5)*r,6).tolist(),
                nominal_envelope_margin_per_side_m=round(width/2-RADIUS,6))


def check(scene, resolution, steps):
    items, doors = catalog(scene)
    points, digest = truth(scene)
    cloud = Cloud(points)
    count = len(points)
    del points
    records = {}
    for code, item in items.items():
        path = approach(item)
        base, ceiling = (0.,2.94) if item['floor']==1 else (3.744,7.044)
        # Use the indoor vertical band also on the terrace to stay within the virtual map.
        height_ok = bool(np.all((path[:,2]>base+RADIUS) & (path[:,2]<ceiling-RADIUS)))
        if code in doors:
            height_ok &= path[-2,2]+RADIUS < base+(2.22 if item['floor']==1 else 2.34)
        clearances = [cloud.clearance(a,b) for a,b in zip(path,path[1:])]
        goal_d = cloud.clearance(path[-1],path[-1])
        door_d = None if item['door_pose'] is None else cloud.clearance(path[-2],path[-2])
        passed = bool(height_ok and min(clearances)>RADIUS and goal_d>RADIUS
                      and (door_d is None or door_d>RADIUS))
        entry = dict(height_ok=bool(height_ok), goal_min_m=round(goal_d,6),
                     door_min_m=None if door_d is None else round(door_d,6),
                     path_min_m=round(min(clearances),6),
                     segment_min_m=[round(d,6) for d in clearances],
                     path_xyz=path.tolist(), passed=passed)
        if code in VOCAL:
            result = vocal_passage(cloud,item,doors[code][2],resolution,steps)
            entry['inflation'] = result
            entry['passed'] &= result['centre_column_open'] and result['centre_column_envelope_ok']
        records[code] = entry
    return dict(sha256=digest,point_count=count,numbered_rooms=len(doors),
                goals=len(items),transitions=sum(i['door_pose'] is not None for i in items.values()),
                passed=all(r['passed'] for r in records.values()),rooms=records)


def main():
    res, steps = inflation_config()
    digests = fixture()
    result = {s:check(s,res,steps) for s in ('indoor','duplex')}
    risk = ('V101–V104 门宽 1.02 m。半径 0.45 m 的包络居中时单侧名义余量 0.06 m。'
            f'单侧膨胀 {res*steps:.2f} m 后名义通道宽 {1.02-2*res*steps:.2f} m。'
            '栅格量化和跟踪误差可能卡门。优先保留默认膨胀，沿门中心线低速验证。'
            '若实际占据图封门，先核查门框误占据与定位偏差，再决定是否做降一步仿真对照。')
    ok = all(s['passed'] for s in result.values())
    report = dict(passed=ok,frame='world',radius_m=RADIUS,files=digests,sample_ids=SAMPLE,
                  inflation=dict(resolution_m=res,step=steps,per_side_m=round(res*steps,6),
                                 risk=risk),scenes=result)
    print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    for name,scene in result.items():
        failed = [code for code,row in scene['rooms'].items() if not row['passed']]
        print(name, 'FAIL '+','.join(failed) if failed else 'PASS',
              scene['goals'],'goals,',scene['transitions'],'transitions',file=sys.stderr)
        for code in sorted(VOCAL):
            info = scene['rooms'][code]['inflation']
            print(code, '膨胀后直通列数',len(info['straight_column_centres_x_m']),
                  '满足包络的列中心 X (m)',info['safe_column_centres_x_m'],file=sys.stderr)
    print(risk,file=sys.stderr)
    return 0 if ok else 1


if __name__=='__main__':
    sys.exit(main())
