"""Read only the little-endian, uncompressed ROS1 trial recordings produced here."""
from io import BytesIO
from struct import unpack_from
from types import SimpleNamespace
import numpy as np
from headon import sample_plan


def uint(b,i=0):
    return unpack_from('<I',b,i)[0]


def timestamp(b,i):
    sec,ns=unpack_from('<II',b,i)
    return sec+ns*1.e-9


def records(stream):
    while (size:=stream.read(4)):
        hdr=stream.read(uint(size))
        fields={}
        i=0
        while i<len(hdr):
            n=uint(hdr,i)
            i+=4
            k,v=hdr[i:i+n].split(b'=',1)
            fields[k]=v
            i+=n
        yield fields,stream.read(uint(stream.read(4)))


def messages(path):
    names={}
    with path.open('rb') as bag:
        if bag.readline()!=b'#ROSBAG V2.0\n':
            raise ValueError('ROS1 bag required')
        for d,b in records(bag):
            if d[b'op']!=b'\x05':
                continue
            if d[b'compression']!=b'none':
                raise ValueError('Compressed bags not supported')
            for h,payload in records(BytesIO(b)):
                if h[b'op']==b'\x07':
                    names[h[b'conn']]=h[b'topic'].decode()
                if h[b'op']==b'\x02':
                    yield names[h[b'conn']],payload,timestamp(h[b'time'],0)


def header(b):
    return timestamp(b,4),16+uint(b,12)


def xyz(b,i):
    height,width,n=unpack_from('<III',b,i)
    i+=12
    fields={}
    for _ in range(n):
        k=uint(b,i)
        fields[b[i+4:i+4+k]]=unpack_from('<IB',b,i+4+k)
        i+=k+13
    step=uint(b,i+1)
    if height!=1 or b[i] or [fields[k] for k in (b'x',b'y',b'z')]!=[(0,7),(4,7),(8,7)]:
        raise ValueError('unsupported point cloud layout')
    return np.ndarray((width,3),'<f4',buffer=b,offset=i+13,strides=(step,4))


def polynomial(b,i):
    _,typ,_,n,order,_=unpack_from('<6I',b,i)
    if not typ&2 or not n:
        return None
    i+=24+8+16
    def array():
        nonlocal i
        size=uint(b,i)
        i+=4
        data=np.frombuffer(b,'<f8',size,i)
        i+=size*8
        return data
    array()
    array()
    start=timestamp(b,i)
    i+=8
    return sample_plan(SimpleNamespace(type=typ,POSITION_TRAJ=2,piece_num_pos=n,order_pos=order,
                       start_WT_pos=SimpleNamespace(to_sec=lambda:start),
                       coef_pos_x=array(),coef_pos_y=array(),coef_pos_z=array(),time_pos=array()))
