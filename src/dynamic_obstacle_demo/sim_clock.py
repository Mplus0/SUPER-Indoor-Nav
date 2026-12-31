"""Optional ROS simulation time for repeatable visualization on a pausing host."""
import time
import sys
import rospy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

rospy.init_node('corridor_clock',disable_rostime=True)
if not rospy.get_param('/use_sim_time',False):
    raise RuntimeError('requires /use_sim_time')
pub=rospy.Publisher('/clock',Clock,queue_size=1)
def freeze(msg):
    print('INTERLOCK',msg.data,flush=True)
    rospy.signal_shutdown('simulation guard')
guard=rospy.Subscriber('/corridor/interlock',String,freeze,queue_size=1)
tick=0
period=.018 if '--slow-clock' in sys.argv else .009
start=time.monotonic()
prev=start
while not rospy.is_shutdown():
    # Fixed simulation ticks. Never catch up a host pause with a single large jump.
    now=time.monotonic()
    if now-prev>.10:
        print('Host gap %.3f s at tick %d'%(now-prev,tick),flush=True)
    prev=now
    pub.publish(Clock(clock=rospy.Time(1000+tick//200,(tick%200)*5000000)))
    tick+=1
    if tick%1000==0:
        print('Sim %.2f s, monotonic %.2f s'%(tick*.005,now-start),flush=True)
    time.sleep(period)
