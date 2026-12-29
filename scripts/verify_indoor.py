"""Full PCD readback and conservative fixed-height route checks (NumPy)."""
from pathlib import Path
import numpy as np, json

base=Path(__file__).resolve().parents[1]/'scenes'
doors=json.loads((base/'zhiyi_indoor_doors.json').read_text())
with (base/'zhiyi_indoor.pcd').open('rb') as f:
    hdr={}
    while 'DATA' not in hdr:
        k,v=f.readline().decode().strip().split(' ',1)
        hdr[k]=v
    p=np.fromfile(f,dtype='<f4').reshape(-1,3)
assert hdr['DATA']=='binary' and hdr['FIELDS']=='x y z' and hdr['VERSION']=='0.7'
assert len(p)==int(hdr['WIDTH'])==int(hdr['POINTS']) and np.isfinite(p).all()
print('XYZ bounds',p.min(0),p.max(0),'points',len(p))
q=np.floor(p.astype(float)*20).astype(int)
q-=q.min(0)
k=np.ravel_multi_index(q.T,q.max(0)+1)
k.sort()
assert np.all(k[:-1]!=k[1:])
# Check a square swept envelope of 0.60 m with an extra 5 cm sampling
# allowance on every side, including both legs from the west lobby.
x,y,z=p.T
band=np.abs(z-1.35)<=.35
def segment(a,b):
    lo=np.minimum(a,b)-.35
    hi=np.maximum(a,b)+.35
    bad=band & (x>=lo[0]) & (x<=hi[0]) & (y>=lo[1]) & (y<=hi[1])
    assert not bad.any(),(a,b,p[bad][:5])
segment((-16,-6),(-16,5.5))
segment((-35.5,5.5),(31,5.5))
assert len(doors)==13
for name,(a,b,w,s) in doors.items():
    segment((a,5.5),(a,b+s*1.5))
    frame=(abs(x-a)<w/2-.01)&(abs(y-b)<.115)&(z>.10)&(z<2.21)
    assert not frame.any(),(name,p[frame][:4])
    print(name,'clear',w,'m')
for h in [0,2.94]:
    for row in (109,110):
        mask=(np.floor(y.astype(float)*20)==row)&(abs(z-h)<.003)
        cells=np.floor(x[mask].astype(float)*20)
        missing=np.setdiff1d(np.arange(-710,620),cells)
        assert missing.size==0,(h,row,missing)
print('Through corridor, ceiling, floor and 13 entries passed at Z=1.35 m.')
