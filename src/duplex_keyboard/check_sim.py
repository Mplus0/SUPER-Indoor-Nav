"""Integration test for scripts/keyboard.sh check, on an isolated ROS master."""
import json
import math
import time

from nav_msgs.msg import Odometry
from python_qt_binding import QtCore as C, QtGui as G, QtWidgets as W
import rospy

from src.nav_targets.ros1 import read_odom, ODOM
from .panel import Panel, Qt, PAD_X, PAD_Y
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

    def mouse(kind, dx=0, dy=0):
        scale = min(p.width()/1200., p.height()/744.)
        pos = C.QPointF(p.width()/2+(PAD_X+dx-600)*scale, p.height()/2+(PAD_Y+dy-372)*scale)
        button = Qt.NoButton if kind == C.QEvent.MouseMove else Qt.LeftButton
        buttons = Qt.NoButton if kind == C.QEvent.MouseButtonRelease else Qt.LeftButton
        app.sendEvent(p, G.QMouseEvent(kind, pos, button, buttons, Qt.NoModifier))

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

        # V101 faces -Y. Right-forward must move towards -X and -Y.
        press, move, release = C.QEvent.MouseButtonPress, C.QEvent.MouseMove, C.QEvent.MouseButtonRelease
        mouse(press)
        mouse(move, 3, -3)
        spin(.18)
        if math.dist(status('hover'), lost) > .01:
            raise RuntimeError('Joystick center drift')
        mouse(move, 30, -40)
        key(Qt.Key_R)
        key(Qt.Key_D)
        spin(.55)
        diagonal = status('flying')
        dx, dy, dz = [a-b for a,b in zip(diagonal, lost)]
        if not (dx < -.06 and dy < -.08 and dz > .10 and abs(dx/dy-.75) < .05):
            raise RuntimeError('Unexpected stick vector or missing climb: %s' % diagonal)
        mouse(release, -300, -150)
        spin(.30)
        climb = status('flying')
        if math.dist(climb[:2], diagonal[:2]) > .09 or climb[2]-diagonal[2] < .06:
            raise RuntimeError('Release did not isolate vertical movement')
        key(Qt.Key_R, False)
        spin(.26)
        status('hover')
        key(Qt.Key_D, False)
        p.resize(980, 700)
        key(Qt.Key_3)
        key(Qt.Key_3, False)
        orbit = p.orbit
        mouse(press)
        mouse(move, -45, 40)
        key(Qt.Key_F)
        spin(.38)
        descent = status('flying')
        if not (descent[2] < climb[2] and descent[0] > climb[0] and p.orbit == orbit):
            raise RuntimeError('Stick descent or orbit isolation failed')
        app.sendEvent(p, G.QFocusEvent(C.QEvent.FocusOut))
        spin(.30)
        hold = status('hover')
        mouse(move, 0, -100)
        spin(.20)
        if math.dist(status('hover'), hold) > .01:
            raise RuntimeError('Stick resumed after focus loss')
        mouse(release)
        key(Qt.Key_F, False)
        mouse(press, 0, 40)
        key(Qt.Key_Space)
        spin(.23)
        key(Qt.Key_Space, False)
        key(Qt.Key_Return)
        spin(.20)
        status('estop')
        key(Qt.Key_Return, False)
        mouse(release)
        spin(.18)
        key(Qt.Key_Return)
        spin(.16)
        key(Qt.Key_Return, False)
        spin(.25)
        status('hover')
        print(json.dumps(dict(result='PASS', start=start, release=approach, stop=stop,
                              timeout=lost, stick=diagonal, climb=climb, descent=descent, hold=hold)))
    finally:
        p.close()
        rospy.signal_shutdown('check complete')


if __name__ == '__main__':
    main()
