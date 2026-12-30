"""Stop at the mapped turn and demand positive lidar visibility before launch."""
import numpy as np

# Mapped egress point one metre above the end of the divider in the XY view.
EXIT=(-14.55,5.85,1.35)


def view_clear(eye,points):
    if not len(points) or not np.isfinite(points).all():
        return False
    x,y,z=points.T
    # A vertical return in the conflict zone vetoes departure, even unclassified.
    if np.any((x>-14.65)&(x<-12.30)&(y>4.24)&(y<6.36)&(z>.25)&(z<2.0)):
        return False
    # A beam ending beyond the lane is free-space evidence up to that plane.
    rays=points[x>-12.30]-eye
    if not len(rays):
        return False
    section=eye+rays*((-13.35-eye[0])/rays[:,0])[:,None]
    hits=section[(section[:,2]>.4)&(section[:,2]<1.85),1]
    return bool(np.all(np.histogram(hits,bins=[5.05,5.35,5.65,5.95])[0]>=2))


def static_mask(points,tracks):
    """Separate transient cylinder returns from the persistent map during a stop.
    The independent stop and swept-body checks always see the original cloud.
    """
    x,y,z=points.T
    keep=np.ones(len(x),bool)
    for cx,cy,_ in tracks:
        if -14.6<cx<-12.3 and 4.58<cy<6.55:
            d2=(x-cx)**2+(y-cy)**2
            keep &= ~((z>=-.02)&(z<=1.73)&(d2<=.36**2))
    return keep


def padded_tip():
    """Static planning margin only. The actual wall and raw lidar remain unmodified."""
    from encounters import WALL_X, WALL_END
    x,y,z=np.meshgrid(np.linspace(WALL_X-.10,WALL_X+.10,4),
                      np.linspace(WALL_END,WALL_END+.23,5),np.linspace(.10,2.5,31))
    return np.column_stack((x.ravel(),y.ravel(),z.ravel()))


class TurnGate:
    def __init__(self):
        self.since=self.last=None
        self.frames=0

    def ready(self,t,clear):
        if self.last is None or not 0<t-self.last<=.55 or not clear:
            self.since=None
            self.frames=0
        self.last=t
        if not clear:
            return False
        if self.since is None:
            self.since=t
        self.frames+=1
        return self.frames>=4 and t-self.since>=1.00
