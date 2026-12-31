"""Display live RViz frames on Windows and save a local H.264 capture."""
from pathlib import Path
import struct
import subprocess as sp
import sys
import cv2
import imageio_ffmpeg as ff
import numpy as np

cid,folder,mode,show=sys.argv[1:]
folder=Path(folder)
out='/ws/corridor/view-'+folder.name+'-'+mode
script='mkdir -p "$1" && exec xvfb-run -a -s "-screen 0 1280x800x24 -nolisten tcp -fbdir $1" python3 -B /project/src/dynamic_obstacle_demo/rviz_stream.py "$1"'
p=sp.Popen(['docker','exec','-e','CORRIDOR_CASE='+mode,cid,'bash','/project/docker/nav.sh','exec',
            'bash','-c',script,'viewer',out],stdout=sp.PIPE)
encoder=ff.write_frames(str(folder/(mode+'-rviz.mp4')),(1280,800),fps=10,
    pix_fmt_in='bgr24',codec='libx264',quality=8,output_params=['-movflags','+faststart'])
encoder.send(None)
first=None
count=0
try:
    while True:
        header=p.stdout.read(12)
        if not header:
            break
        size,t=struct.unpack('<Id',header)
        if not 0<size<5000000:
            raise RuntimeError('invalid RViz frame header')
        data=p.stdout.read(size)
        if len(data)!=size:
            break
        frame=cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)
        if first is None:
            if frame.std()<12 or not np.any((frame[:,:,0]>200)&(frame[:,:,2]<100)):
                continue
            first=t
            (folder/(mode+'-capture.txt')).write_text(str(first))
            (folder/(mode+'-rviz.ready')).touch()
        while count <= round((t-first)*10):
            encoder.send(frame.tobytes())
            count+=1
        if show=='live':
            cv2.imshow('SUPER | RViz - Corridor',frame)
            if cv2.waitKey(1)==27:
                cv2.destroyAllWindows()
                show='record'
finally:
    encoder.close()
    p.stdout.close()
    p.wait()
    print('Recorded',count,'frames',flush=True)
if count<10:
    raise RuntimeError('RViz did not render')
