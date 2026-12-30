"""Offline-only geometry shared by the room checker and evaluator."""
import hashlib
import json
import math
import unicodedata
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SCENES = ROOT/'scenes'


def read_json(path):
    def distinct(pairs):
        data = dict(pairs)
        if len(data)!=len(pairs):
            raise ValueError(f'Duplicate key in {path}')
        return data
    return json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=distinct)


def truth(scene):
    path = SCENES/f'zhiyi_{scene}.pcd'
    expected = {line.split()[1]:line.split()[0] for line in
                (ROOT/'docker/maps.sha256').read_text().splitlines()}
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024**2), b''):
            digest.update(block)
        if digest.hexdigest()!=expected['scenes/'+path.name]:
            raise ValueError(f'Check Git LFS or scene version for {path}')
        stream.seek(0)
        fields = {}
        for line in stream:
            if line.startswith(b'#'):
                continue
            key, value = line.decode().strip().split(maxsplit=1)
            fields[key] = value
            if key=='DATA':
                break
        if fields['FIELDS']!='x y z' or fields['DATA']!='binary':
            raise ValueError('Expected binary XYZ')
        points = np.fromfile(stream, '<f4').reshape(-1,3)
        if len(points)!=int(fields['POINTS']) or not np.isfinite(points).all():
            raise ValueError('Invalid XYZ samples')
        return points, digest.hexdigest()


def normalize(text):
    return ''.join(unicodedata.normalize('NFKC', text).casefold().split())


def pose(value, label):
    if (not isinstance(value,list) or len(value)!=4 or
            any(type(v) not in (int,float) or not math.isfinite(v) for v in value)
            or abs(value[3])>math.pi):
        raise ValueError(f'Invalid [x,y,z,yaw] for {label}')
    return np.array(value, dtype=float)


def catalog(scene):
    """Select by scene. Validate semantic fields and correspondence to the door schedule."""
    if scene not in ('indoor','duplex'):
        raise ValueError(f'Unknown scene {scene}')
    table = read_json(SCENES/'zhiyi_rooms.json')
    doors = read_json(SCENES/f'zhiyi_{scene}_doors.json')
    lower = {f'{letter}10{i}' for letter in 'APV' for i in range(1,5)} | {'M101'}
    full = lower | {'A201','A202','D201','D202','S201'}
    if (table['frame']!='world' or table['pose_order']!=['x','y','z','yaw']
            or table['units']!=['m','m','m','rad']
            or set(table['rooms'])!=full | {'LOBBY','TERRACE'}
            or set(doors)!=(lower if scene=='indoor' else full)):
        raise ValueError(f'Schema, room or door inventory mismatch for {scene}')
    selected, lookup = {}, {}
    for code, item in table['rooms'].items():
        first = code in lower or code=='LOBBY'
        floor = 1 if first else ('outdoor' if code=='TERRACE' else 2)
        scenes = ['indoor','duplex'] if first else ['duplex']
        if (item['id']!=code or item['scene']!=scenes or item['floor']!=floor
                or type(item['floor'])!=type(floor) or not isinstance(item['aliases'],list)
                or not item['aliases']):
            raise ValueError(f'Invalid metadata for {code}')
        if scene not in scenes:
            continue
        for key in [code,item['name'],*item['aliases']]:
            if not isinstance(key,str) or not normalize(key):
                raise ValueError(f'Invalid name for {code}')
            owner = lookup.setdefault(normalize(key),code)
            if owner!=code:
                raise ValueError(f'Ambiguous name {key} for {code} and {owner}')
        goal = pose(item['goal_pose'],code+' goal')
        if code=='LOBBY':
            if item['door_pose'] is not None or not np.allclose(
                    goal,[-16,3.48,1.35,math.pi/2],rtol=0,atol=1e-6):
                raise ValueError('Lobby must match the simulator spawn')
        else:
            door = pose(item['door_pose'],code+' door')
            if code=='TERRACE':
                if (not np.allclose(door,[33.2,-3.98,5.094,0],rtol=0,atol=1e-6)
                        or not (33.78<goal[0]<42 and -17.36<goal[1]<-2.82)):
                    raise ValueError('Expected east exit and a goal on the terrace')
            else:
                x,y,width,sign = doors[code]
                z = 1.35 if first else 5.094
                if (sign not in (-1,1) or width<=0 or
                        not np.allclose(door,[x,y,z,sign*math.pi/2],rtol=0,atol=1e-6) or
                        not np.allclose(goal,[x,y+1.5*sign,z,sign*math.pi/2],rtol=0,atol=1e-6)):
                    raise ValueError(f'{code} inconsistent with {scene} entrance')
                if first:
                    a,b,c,d = item['bounds']
                    if not (a<x<b and c<goal[1]<d):
                        raise ValueError(f'{code} goal outside reporting region')
        selected[code] = item
    return selected, doors


def rooms(scene):
    """Only numbered rooms contribute to per-room coverage metrics."""
    entries, doors = catalog(scene)
    for code in doors:
        yield code, entries[code]
