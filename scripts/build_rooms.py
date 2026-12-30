"""Generate the semantic catalog and a four-entry fixture from the two door schedules."""
import json
import math

from indoor_truth import SCENES, read_json

# First-floor XY reporting regions in zhiyi_indoor.py, in xmin,xmax,ymin,ymax order.
BOUNDS = {
    'A101': [-36.82,-26.1,7.3,21.6], 'A102': [-26.1,-15.4,7.3,21.6],
    'A103': [-15.4,-4.65,7.3,21.6], 'A104': [-36.82,-23.8,-10.4,3.7],
    'P101': [-.4,7.9,7.3,18], 'P102': [7.9,16.16,7.3,18],
    'P103': [16.16,24.42,7.3,18], 'P104': [24.42,32.72,7.3,18],
    'V101': [-.4,6.92,-4.2,3.7], 'V102': [6.92,14.24,-4.2,3.7],
    'V103': [18.08,25.4,-4.2,3.7], 'V104': [25.4,32.72,-4.2,3.7],
    'M101': [-.4,32.72,-16.74,-4.2]
}
NORTH = round(math.pi/2, 9)
BOTH = ['indoor', 'duplex']


def names(code):
    special = {
        'M101': ('合奏厅', ['合奏室', '合奏教室', '乐团排练厅', 'M101合奏厅']),
        'A201': ('人体写生室', ['写生室', '写生教室', 'A201画室', '人体写生室 A201']),
        'A202': ('版画工作室', ['版画室', '版画教室', 'A202画室', '版画工作室 A202']),
        'S201': ('雕塑室', ['雕塑教室', '雕塑工作室', 'S201雕塑室']),
    }
    if code in special:
        return special[code]
    label, alt = {'A': ('画室','美术教室'), 'P': ('琴房','钢琴房'),
                  'V': ('声乐室','声乐教室'), 'D': ('舞蹈室','舞蹈教室')}[code[0]]
    number = int(code[-1])
    cn = '一二三四'[number-1]
    return f'{label} {code}', [f'{code}{label}', f'{cn}号{label}', f'{number}号{label}',
                              f'{code}{alt}', f'{alt}{code}']


def build():
    lower = read_json(SCENES/'zhiyi_indoor_doors.json')
    full = read_json(SCENES/'zhiyi_duplex_doors.json')
    if (set(lower) != set(BOUNDS) or set(full) != set(lower) | {'A201','A202','D201','D202','S201'}
            or any(full[key] != value for key, value in lower.items())):
        raise ValueError('Unexpected door inventory or inconsistent shared entrances')
    entries = {}
    entries['LOBBY'] = dict(id='LOBBY', scene=BOTH, name='入口大厅',
                            aliases=['大厅','门厅','入口展厅','西翼入口展厅','起点'],
                            floor=1, door_pose=None, goal_pose=[-16,3.48,1.35,NORTH])
    for code, (x,y,width,sign) in full.items():
        if sign not in (-1,1) or width <= 0:
            raise ValueError(f'Invalid door specification for {code}')
        first = code in lower
        name, aliases = names(code)
        z = 1.35 if first else 5.094
        x = round(x,6)
        entries[code] = dict(id=code, scene=BOTH if first else ['duplex'], name=name,
                             aliases=aliases, floor=1 if first else 2,
                             door_pose=[x,y,z,sign*NORTH],
                             goal_pose=[x,round(y+1.5*sign,6),z,sign*NORTH])
        if first:
            entries[code]['bounds'] = BOUNDS[code]
    # East exit on the north side of the stairwell, not the centre of the facade.
    entries['TERRACE'] = dict(id='TERRACE', scene=['duplex'], name='二楼露台',
                              aliases=['露台','东侧露台','二层露台','室外平台','二楼室外平台'],
                              floor='outdoor', door_pose=[33.2,-3.98,5.094,0],
                              goal_pose=[38.56,-3.98,5.094,0])
    return entries


def write(name, entries):
    data = dict(frame='world', pose_order=['x','y','z','yaw'], units=['m','m','m','rad'],
                rooms=entries)
    (SCENES/name).write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')


if __name__=='__main__':
    catalog = build()
    write('zhiyi_rooms.json', catalog)
    write('zhiyi_rooms_sample.json', {key:catalog[key] for key in ('LOBBY','A101','M101','V101')})
