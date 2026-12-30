"""Integration test for scripts/keyboard.sh check, on an isolated ROS master."""
import json
import math
import time

from nav_msgs.msg import Odometry
from python_qt_binding import QtCore as C, QtGui as G, QtWidgets as W
import rospy

from src.nav_targets.ros1 import read_odom, ODOM
from .panel import Panel, Qt
from .scene import CHASE, FPV, ORBIT, MAP


def main():
    rospy.init_node('keyboard_check', anonymous=True, disable_signals=True)
    if rospy.get_param('/perfect_drone/planner_enabled', None) is not False:
        raise RuntimeError('Expected planner:=false')
    app = W.QApplication([])
    p = Panel()
    p.show()
    p.activateWindow()

    def spin(seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            app.processEvents()
            time.sleep(.004)

    def key(code, down=True):
        kind = C.QEvent.KeyPress if down else C.QEvent.KeyRelease
        app.sendEvent(p, G.QKeyEvent(kind, code, Qt.NoModifier))

    def status(expected):
        data = p.last[1]
        if not p.active() or data['state'] != expected:
            raise RuntimeError('Expected %s, got %s' % (expected, data))
        return data['xyz']

    def view(expected):
        deadline = time.monotonic()+6
        while time.monotonic() < deadline:
            spin(.04)
            if p.renderer.error:
                raise RuntimeError(p.renderer.error)
            if p.mode != expected:
                raise RuntimeError('Unexpected camera selection')
            if expected == MAP:
                return
            frame = p.renderer.frame
            if frame and frame[1] == expected and frame[0][::10,::10,:3].std() > 8:
                return
        raise RuntimeError('No valid frame from selected view')

    try:
        spin(1.2)
        view(CHASE)
        for code, mode in ((Qt.Key_3, ORBIT), (Qt.Key_4, MAP), (Qt.Key_1, CHASE)):
            key(code)
            key(code, False)
            view(mode)
        start = status('hover')
        if not p.isActiveWindow() or math.dist(start, (3.26, 5.50, 1.35)) > .02:
            raise RuntimeError('Need active V101 test window at corridor spawn')
        key(Qt.Key_W)
        spin(.65)
        key(Qt.Key_2)
        key(Qt.Key_2, False)
        spin(.75)
        key(Qt.Key_W, False)
        view(FPV)
        spin(.35)
        approach = status('hover')
        if not 1.0 < start[1]-approach[1] < 1.8:
            raise RuntimeError('Unexpected forward travel')
        key(Qt.Key_W)
        spin(1.5)
        key(Qt.Key_Space)
        spin(.35)
        stop = status('estop')
        key(Qt.Key_1)
        key(Qt.Key_1, False)
        view(CHASE)
        key(Qt.Key_Space, False)
        key(Qt.Key_Return)
        spin(.25)
        if status('estop') != stop or stop[1] >= 3.35:
            raise RuntimeError('Unexpected reset, drift or missed door')
        key(Qt.Key_Return, False)
        key(Qt.Key_W, False)
        spin(.25)
        key(Qt.Key_Return)
        spin(.16)
        key(Qt.Key_Return, False)
        spin(.25)
        status('hover')
        key(Qt.Key_Shift)
        key(Qt.Key_S)
        spin(.35)
        status('flying')
        p.timer.stop()
        spin(.55)
        lost = status('timeout')
        p.timer.start(40)
        spin(.30)
        if status('neutral') != lost:
            raise RuntimeError('Motion resumed with keys held')
        key(Qt.Key_S, False)
        key(Qt.Key_Shift, False)
        spin(.30)
        status('hover')
        msg = rospy.wait_for_message(ODOM, Odometry, timeout=2)
        pose = read_odom(msg)
        v = msg.twist.twist.linear
        if math.dist((pose.x, pose.y, pose.z), lost) > .01 or math.hypot(v.x, v.y, v.z) > .01:
            raise RuntimeError('Hover unconfirmed')
        print(json.dumps(dict(result='PASS', start=start, release=approach, stop=stop, timeout=lost)))
    finally:
        p.close()
        rospy.signal_shutdown('check complete')


if __name__ == '__main__':
    main()
