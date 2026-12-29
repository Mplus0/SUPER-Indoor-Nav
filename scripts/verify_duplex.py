"""Check both storeys using only the finished XYZ map and the door schedule."""
from pathlib import Path
import numpy as np
import json

base=Path(__file__).resolve().parents[1]/'scenes'
with (base/'zhiyi_duplex.pcd').open('rb') as f:
    header={}
    while 'DATA' not in header:
        k,v=f.readline().decode().strip().split(' ',1)
        header[k]=v
    p=np.fromfile(f,dtype='<f4').reshape(-1,3)
assert header['FIELDS']=='x y z' and header['DATA']=='binary' and header['VERSION']=='0.7'
assert len(p)==int(header['WIDTH'])==int(header['POINTS']) and np.isfinite(p).all()
print(len(p),'points',p.min(0),p.max(0))
assert (p.min(0)>=[-38.51,-37.01,-2.01]).all() and (p.max(0)<=[46.01,23.01,7.05]).all()

# Spatial bins for checking every route against the 5 cm point cloud.
keys=np.empty(len(p),dtype=np.uint32)
bins={}
for j in range(0,len(p),500000):
    part=p[j:j+500000]
    x,y,z=np.floor(part.astype(float)*20).astype(np.int32).T
    keys[j:j+len(part)]=((x+800)*1300+(y+800))*210+z+50
keys.sort()
assert (keys[1:]!=keys[:-1]).all()
del keys
cell=(np.floor(p[:,0]/4).astype(int)+12)*32+np.floor(p[:,1]/4).astype(int)+12
idx=np.argsort(cell)
sorted_cells=cell[idx]
for k in np.unique(cell):
    bins[k]=p[idx[np.searchsorted(sorted_cells,k):np.searchsorted(sorted_cells,k+1)]]
del cell,idx,sorted_cells

def nearby(lo,hi):
    pieces=[bins[k*32+l] for k in range(int(lo[0]//4)+12,int(hi[0]//4)+13)
            for l in range(int(lo[1]//4)+12,int(hi[1]//4)+13) if k*32+l in bins]
    q=np.concatenate(pieces)
    return q[((q>=lo)&(q<=hi)).all(axis=1)]

def segment(a,b):
    # Axis-aligned expanded cross section, with an additional vertical
    # allowance for the slope over the fore/aft half-length of the vehicle.
    d=np.subtract(b,a)
    assert abs(d[0]*d[1])<1e-6
    q=nearby(np.minimum(a,b)-.35,np.maximum(a,b)+.35)
    if len(q) and d[2] and (d[0] or d[1]):
        i=np.argmax(abs(d[:2]))
        slope=d[2]/d[i]
        q=q[abs(q[:,2]-a[2]-slope*(q[:,i]-a[i]))<=.35*(1+abs(slope))]
    assert not len(q),(a,b,len(q),q[:3])

def stair(x,y):
    return [(x,y,1.35),(x,y-3.72,3.222),(x,y-5.28,3.222),(x,y-9,5.094)]
west=stair(-12.48,2.55)
east=stair(31.1,-5.34)
U=5.094
start=(-16,3.48,1.35)
top=[(-12.48,-8.1,U),(-8.3,-8.1,U),(-8.3,1.29,U),(27.9,1.29,U),(27.9,-3.98,U)]
outdoor=[start,(-12.48,3.48,1.35),*west,*top,(38.56,-3.98,U),(38.56,-21.4,U),
         (38.56,-30.10,1.63),(38.56,-32.6,1.63),(-16,-32.6,1.63),(-16,-6,1.35),start]
internal=[start,(-16,5.5,1.35),(16.16,5.5,1.35),(16.16,-4.79,1.35),(31.1,-4.79,1.35),
          *east,(31.10,-15.52,U),(27.9,-15.52,U),*reversed(top),*reversed(west),(-12.48,3.48,1.35),start]
for name,route in [('exterior',outdoor),('interior',internal)]:
    for a,b in zip(route,route[1:]):segment(a,b)
    print(name,'closed route',round(np.linalg.norm(np.diff(route,axis=0),axis=1).sum(),2),'m')

doors=json.loads((base/'zhiyi_duplex_doors.json').read_text())
assert len(doors)==18
segment((-35.5,5.5,1.35),(31,5.5,1.35))
for code,(x,y,w,s) in doors.items():
    z,cy=(1.35,5.5) if code[1]=='1' else (U,1.29)
    segment((x,cy,z),(x,y+1.5*s,z))
    frame=nearby([x-w/2+.012,y-.112,z-1.24],[x+w/2-.012,y+.112,z+.85])
    assert not len(frame),(code,frame[:3])
for x,y in [(-12.48,2.55),(31.1,-5.34)]:
    for i in range(24):
        yy=y-.31*(i+.5)-(1.56 if i>=12 else 0)
        z=(i+1)*.156
        assert len(nearby([x-.14,yy-.10,z-.02],[x+.14,yy+.10,z+.02]))>4
for i in range(21):
    y=-3.2*(9.404-(i+.5)*.388/3)
    z=3.2*(-.016+1.186*(i+1)/21)
    assert len(nearby([38.4,y-.12,z-.02],[38.72,y+.12,z+.02]))>4
print('18 entrances, 48 interior and 21 exterior treads verified.')
(base/'zhiyi_duplex_routes.json').write_text(json.dumps(dict(interior=internal,exterior=outdoor),indent=2))

# Require continuous support along the two upper corridors, through the
# facade threshold and onto the outdoor landing. Check bins, not spacing
# between arbitrary representatives of adjacent occupied cells.
def support(a,b):
    lo=np.minimum(a,b)-.09
    hi=np.maximum(a,b)+.09
    q=nearby([*lo,3.728],[*hi,3.76])
    axis=np.argmax(hi-lo)
    cells=np.floor(q[:,axis].astype(float)*20)
    expected=np.arange(np.ceil((lo[axis]+.09)*20),np.floor((hi[axis]-.09)*20))
    missing=np.setdiff1d(expected,cells)
    assert not len(missing),(a,b,missing[:10])
for a,b in [((-12.48,-8.1),(-8.3,-8.1)),((-8.3,-8.1),(-8.3,1.29)),
            ((-8.3,1.29),(27.9,1.29)),((27.9,1.29),(27.9,-15.52)),
            ((27.9,-15.52),(31.10,-15.52)),((27.9,-3.98),(38.56,-3.98)),
            ((38.56,-3.98),(38.56,-21.4))]:
    support(a,b)
print('Upper floor and terrace support continuous.')
