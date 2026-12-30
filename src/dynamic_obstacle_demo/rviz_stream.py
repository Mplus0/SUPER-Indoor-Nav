"""Render only the trial's private Xvfb framebuffer. Stream JPEG frames over docker exec."""
from pathlib import Path
import os
import struct
import subprocess as sp
import sys
import time
import cv2
import numpy as np

here=Path(__file__).parent
out=Path(sys.argv[1])
env=dict(os.environ,ROS_HOME=str(out),HOME=str(out),DISABLE_ROS1_EOL_WARNINGS='1')
for name,cmd in [('markers',['python3','-B',str(here/'display.py')]),
                 ('rviz',['rviz','-d',str(here/'corridor.rviz')])]:
    with (out/(name+'.log')).open('w') as log:
        child=sp.Popen(cmd,env=env,stdout=log,stderr=sp.STDOUT)
    if name=='markers':
        markers=child

with (out/'Xvfb_screen0').open('rb') as f:
    h=struct.unpack('>25I',f.read(100))
    offset=h[0]+h[19]*12
    w,height,stride=h[4],h[5],h[12]
    if (w,height,h[7],h[11])!=(1280,800,0,32):
        raise RuntimeError('Unexpected XWD framebuffer format '+str(h))
    while child.poll() is None and markers.poll() is None:
        t=time.monotonic()
        f.seek(offset)
        data=f.read(height*stride)
        frame=np.frombuffer(data,dtype=np.uint8).reshape(height,stride)[:,:4*w].reshape(height,w,4)
        ok,buf=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,92])
        if ok:
            sys.stdout.buffer.write(struct.pack('<Id',len(buf),t))
            sys.stdout.buffer.write(buf)
            sys.stdout.buffer.flush()
        time.sleep(max(.001,.1-time.monotonic()+t))
raise RuntimeError('RViz or marker node exited')
