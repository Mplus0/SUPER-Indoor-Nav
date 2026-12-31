"""Local Qt joystick, keyboard and instruments. Never publishes position commands."""
from collections import deque
import json
import math
from pathlib import Path
import time

import numpy as np
from python_qt_binding import QtCore as C, QtGui as G, QtWidgets as W
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from src.duplex_route.planner import Grid
from src.nav_targets.ros1 import ODOM, read_odom
from .scene import Renderer, CHASE, FPV, ORBIT, MAP, WIDTH, HEIGHT
from .control import KEYS, STATUS, stick_axes

Qt = C.Qt
ACCENT, TEXT, MUTED = '#45e1be', '#eff6fc', '#9eb6cd'
AMBER, RED = '#ffbf63', '#ff776e'
NAMES = {'hover': '悬停', 'flying': '飞行中', 'neutral': '请松开摇杆和按键',
         'estop': '急停锁定', 'reset': '已复位', 'timeout': '输入超时',
         'blocked': '地图限位', 'height': '高度限位', 'odom': '里程计超时',
         'offline': '等待控制器'}
PAIRS = ('WS', 'AD', 'RF', 'QE')
PAD_X, PAD_Y, PAD_R = 1024, 486, 84
LOOKUP = {ord(k): k for k in 'WASDQERF'}
LOOKUP.update({Qt.Key_Shift: 'Shift', Qt.Key_Space: 'Space',
               Qt.Key_Return: 'Enter', Qt.Key_Enter: 'Enter'})


def axes(keys):
    return [int(a in keys)-int(b in keys) for a, b in PAIRS]


class Panel(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('致艺楼  ·  手动飞行   |   SUPER Indoor Nav')
        self.resize(1200, 744)
        self.setMinimumSize(840, 522)
        self.setFocusPolicy(Qt.StrongFocus)
        self.grid = Grid()
        self.keys = set()
        self.stick = None
        self.stop_pending = False
        self.last = (0., None)
        self.trail = deque(maxlen=1800)
        self.mode = CHASE
        self.orbit = (0., .4, 1.75)
        self.drag = None
        self.show_trail = True
        self.renderer = Renderer(self.grid)
        self.pose = None
        self.odom_sub = rospy.Subscriber(ODOM, Odometry, self.odometry, queue_size=1)
        self.pub = rospy.Publisher(KEYS, Joy, queue_size=1, tcp_nodelay=True)
        self.sub = rospy.Subscriber(STATUS, String, self.receive, queue_size=1)
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.zoom = 20

    def odometry(self, msg):
        self.pose = (time.monotonic(), read_odom(msg))

    def receive(self, msg):
        self.last = (time.monotonic(), json.loads(msg.data))

    def active(self):
        return time.monotonic()-self.last[0] < .5

    def send(self):
        if rospy.is_shutdown():
            return
        msg = Joy()
        msg.header.stamp = rospy.Time.now()
        msg.axes = axes(self.keys)
        if self.stick is not None:
            msg.axes[:2] = self.stick
        msg.buttons = [int('Shift' in self.keys), int(self.stop_pending or 'Space' in self.keys),
                       int('Enter' in self.keys)]
        self.pub.publish(msg)

    def tick(self):
        if rospy.is_shutdown():
            self.close()
            return
        if not self.active() or not self.isActiveWindow():
            self.clear_inputs()
        if self.active():
            record = self.last[1]
            if record['locked']:
                self.stop_pending = False
            xyz = record['xyz']
            if not self.trail or math.dist(self.trail[-1], xyz) >= .025:
                self.trail.append(xyz)
        self.send()
        pose = self.pose
        if pose and self.active() and time.monotonic()-pose[0] < .35:
            o = pose[1]
            self.renderer.request = ((o.x,o.y,o.z), o.yaw, self.mode, self.orbit)
        else:
            self.renderer.request = None
        self.update()

    def set_view(self, mode):
        if mode == ORBIT and self.last[1]:
            self.orbit = (self.last[1]['yaw']-.52, .38, 1.85)
        self.mode = mode
        self.drag = None

    def clear_inputs(self):
        self.keys.clear()
        self.stick = self.drag = None

    def panel_point(self, event):
        scale = min(self.width()/1200., self.height()/744.)
        x = (event.x()-self.width()/2)/scale+600
        y = (event.y()-self.height()/2)/scale+372
        return x, y

    def move_stick(self, x, y):
        self.stick = stick_axes((x-PAD_X)/PAD_R, (y-PAD_Y)/PAD_R)
        self.update()

    def mousePressEvent(self, event):
        if event.button() != Qt.LeftButton:
            return
        x, y = self.panel_point(event)
        if 248 <= x < 848 and 17 <= y < 62:
            self.set_view(int((x-248)//150)+1)
        elif math.hypot(x-PAD_X, y-PAD_Y) <= PAD_R:
            if self.active() and not self.last[1]['locked'] and not self.stop_pending:
                self.keys.difference_update('WASD')
                self.move_stick(x, y)
                self.send()
        elif self.mode == ORBIT and 24 <= x < 856 and 88 <= y < 600:
            self.drag = event.pos()

    def mouseMoveEvent(self, event):
        if not event.buttons() & Qt.LeftButton:
            self.end_drag()
        elif self.stick is not None:
            # Publish on the 40 ms heartbeat, independent of mouse polling rate.
            self.move_stick(*self.panel_point(event))
        elif self.drag is not None and self.mode == ORBIT:
            d = event.pos()-self.drag
            self.drag = event.pos()
            yaw, pitch, radius = self.orbit
            self.orbit = (yaw-d.x()*.009, max(-.9, min(1.35, pitch+d.y()*.007)), radius)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.end_drag()

    def end_drag(self):
        self.drag = None
        if self.stick is not None:
            self.stick = None
            self.send()
            self.update()

    def wheelEvent(self, event):
        if self.mode == ORBIT:
            yaw, pitch, radius = self.orbit
            self.orbit = (yaw,pitch,max(.7,min(7.,radius-event.angleDelta().y()/500.)))

    def keyPressEvent(self, e):
        if e.isAutoRepeat():
            return
        if e.key() == Qt.Key_Escape:
            self.close()
        elif Qt.Key_1 <= e.key() <= Qt.Key_4:
            self.set_view(e.key()-Qt.Key_0)
        elif e.key() == Qt.Key_T:
            self.show_trail = not self.show_trail
        elif e.key() == Qt.Key_M:
            self.zoom = 20 if self.zoom == 40 else 40
        elif e.key() in LOOKUP:
            key = LOOKUP[e.key()]
            if self.stick is not None and key in 'WASD':
                return
            if key == 'Enter' and (self.keys - {'Shift'} or self.stick is not None):
                return
            if key == 'Space':
                self.stop_pending = True
            self.keys.add(key)
            self.send()

    def keyReleaseEvent(self, e):
        if not e.isAutoRepeat():
            self.keys.discard(LOOKUP.get(e.key()))
            self.send()

    def event(self, event):
        if event.type() in (C.QEvent.FocusOut, C.QEvent.WindowDeactivate,
                            C.QEvent.UngrabMouse, C.QEvent.Hide) and hasattr(self, 'pub'):
            self.clear_inputs()
            self.send()
        return super().event(event)

    def closeEvent(self, event):
        self.timer.stop()
        self.clear_inputs()
        self.send()
        self.odom_sub.unregister()
        self.renderer.close()
        event.accept()

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        p.fillRect(self.rect(), G.QColor('#081420'))
        scale = min(self.width()/1200., self.height()/744.)
        p.translate((self.width()-1200*scale)/2, (self.height()-744*scale)/2)
        p.scale(scale, scale)

        def box(x, y, w, h, bg, radius=12):
            p.setPen(Qt.NoPen)
            p.setBrush(G.QColor(bg))
            p.drawRoundedRect(C.QRectF(x, y, w, h), radius, radius)

        def label(x, y, w, text, size=16, color=TEXT, bold=False, align=Qt.AlignLeft):
            font = G.QFont('Microsoft YaHei')
            font.setPixelSize(size)
            font.setBold(bold)
            p.setFont(font)
            p.setPen(G.QColor(color))
            p.drawText(C.QRectF(x, y, w, 36), int(Qt.AlignVCenter | align), str(text))

        data = self.last[1]
        state = data['state'] if self.active() else 'offline'
        color = (RED if state in ('estop', 'odom') else
                 ACCENT if state in ('hover', 'flying', 'reset') else AMBER)
        box(24, 24, 5, 32, ACCENT, 2)
        label(43, 21, 205, '致艺楼  /  手动飞行', 20, TEXT, True)
        box(248, 16, 600, 47, '#112637')
        for idx, title in enumerate(('第三人称', '第一人称', '环绕观察', '俯视地图')):
            x0 = 248+150*idx
            active = self.mode == idx+1
            if active:
                box(x0+3, 19, 144, 41, '#185046', 9)
            label(x0, 21, 150, f'{idx+1}   {title}', 16, ACCENT if active else MUTED,
                  active, Qt.AlignCenter)
        label(883, 21, 122, 'DUPLEX   /   01', 14, MUTED, True)
        box(1001, 19, 175, 41, '#162d40')
        label(1001, 21, 175, '●   '+NAMES[state], 16, color, True, Qt.AlignCenter)

        def map_view(left, top, w, h, step):
            x,y,z = data['xyz']
            ix, iy, iz = np.floor((data['xyz']-self.grid.origin)/self.grid.step).astype(int)
            a, b = w//(2*step), h//(2*step)
            nz, ny, nx = self.grid.cells.shape
            x0, x1 = max(0, ix-a), min(nx, ix+a)
            y0, y1 = max(0, iy-b), min(ny, iy+b)
            if not 0<=iz<nz or x0>=x1 or y0>=y1:
                return
            cells = np.zeros((2*b, 2*a), dtype=np.uint8)
            cells[y0-iy+b:y1-iy+b, x0-ix+a:x1-ix+a] = self.grid.cells[iz, y0:y1, x0:x1]
            pixels = np.array([[7,20,33],[34,67,87],[170,202,219]],np.uint8)[cells[::-1]]
            image = G.QImage(pixels.data, 2*a, 2*b, 6*a, G.QImage.Format_RGB888)
            p.save()
            p.setClipRect(left, top, w, h)
            p.drawImage(C.QRectF(left,top,w,h), image)
            zoom = step/self.grid.step
            cx = left+w/2+(x-(self.grid.origin[0]+self.grid.step*ix))*zoom
            cy = top+h/2-(y-(self.grid.origin[1]+self.grid.step*iy))*zoom
            p.setPen(G.QPen(G.QColor('#456279'), .65))
            for k in range(-24,25,2):
                p.drawLine(C.QLineF(cx+k*zoom,top,cx+k*zoom,top+h))
                p.drawLine(C.QLineF(left,cy+k*zoom,left+w,cy+k*zoom))
            if self.show_trail:
                path = G.QPainterPath()
                for i,(tx,ty,_) in enumerate(self.trail):
                    (path.moveTo if not i else path.lineTo)(cx+(tx-x)*zoom,cy-(ty-y)*zoom)
                p.setPen(G.QPen(G.QColor(AMBER), 3))
                p.setBrush(Qt.NoBrush)
                p.drawPath(path)
            p.translate(cx,cy)
            p.rotate(-math.degrees(data['yaw']))
            p.setPen(G.QPen(G.QColor('#091922'),2))
            p.setBrush(G.QColor(ACCENT))
            p.drawPolygon(G.QPolygonF([C.QPointF(i,j) for i,j in [(14,0),(-10,-9),(-5,0),(-10,9)]]))
            p.restore()

        box(24, 82, 832, 516, '#102334')
        box(872, 82, 304, 251, '#102334')
        label(890, 88, 190, '小地图   ·   北 ↑', 15, TEXT, True)
        label(1010, 88, 148, 'M  缩放   T  轨迹', 13, MUTED, False, Qt.AlignRight)
        frame = self.renderer.frame
        if data:
            map_view(880, 125, 288, 176, self.zoom//10)
        label(890, 298, 136, '▲  机头', 13, ACCENT)
        label(1008, 298, 150, '━  航迹' if self.show_trail else '轨迹已隐藏',
              13, AMBER, False, Qt.AlignRight)
        if data and (self.mode == MAP or self.renderer.error):
            map_view(24,84,832,512,self.zoom//5)
            if self.renderer.error:
                box(44, 102, 345, 39, '#132a39')
                label(56,103,330,'三维不可用，已切回地图。请重新编译。',15,AMBER)
        elif data and frame:
            buffer, actual, stamp = frame
            image = G.QImage(buffer.data, WIDTH, HEIGHT, 4*WIDTH, G.QImage.Format_RGBA8888)
            p.drawImage(C.QRectF(24,84,WIDTH,HEIGHT),image.mirrored())
            if actual == FPV:
                p.setPen(G.QPen(G.QColor(255,255,255,210), 2))
                for sign in [-1,1]:
                    p.drawLine(440+sign*6,340,440+sign*16,340)
                    p.drawLine(440,340+sign*6,440,340+sign*16)
            caption = ''
            if not self.active() or time.monotonic()-stamp>1.:
                caption='画面中断，请松开摇杆和按键'
            elif actual == FPV and self.mode != FPV:
                caption='靠近障碍，临时切为机载视角'
            elif self.mode == ORBIT:
                caption='鼠标拖动旋转  ·  滚轮调整距离'
            if caption:
                box(44,544,274,38,'#102334')
                label(44,545,274,caption,15,TEXT,False,Qt.AlignCenter)
        else:
            label(24,320,832,'正在载入三维场景…',19,MUTED,True,Qt.AlignCenter)

        if data:
            x,y,z = data['xyz']
            speed = data['speed']
            for j,(k,v) in enumerate([('X   /   m', f'{x:.2f}'), ('Y   /   m', f'{y:.2f}'),
                                     ('高度   /   m', f'{z:.2f}'), ('航向角', f"{math.degrees(data['yaw']):.0f}°"),
                                     ('速度   /   m/s', '—' if speed is None else f'{speed:.2f}')]):
                px = 24+j*168
                box(px,610,160,108,'#102334')
                label(px+18,619,130,k,14,MUTED)
                label(px+18,656,132,v,27,TEXT,True)
        box(872,345,304,373,'#102334')
        label(890,352,130,'平面摇杆',16,TEXT,True)
        forward, left = self.stick if self.stick is not None else axes(self.keys)[:2]
        strength = math.hypot(forward, left)
        power = min(1., strength)
        ink = RED if state == 'estop' else ACCENT
        desc = f'推量  {power:.0%}' if self.stick is not None or power else '按住左键拖动'
        label(1008,352,150,desc,14,ink,True,Qt.AlignRight)

        p.save()
        p.translate(PAD_X, PAD_Y)
        center = C.QPointF(0,0)
        p.setPen(G.QPen(G.QColor('#386079'), 1.5))
        p.setBrush(G.QColor('#091b2a'))
        p.drawEllipse(center, PAD_R, PAD_R)
        p.setBrush(Qt.NoBrush)
        p.setPen(G.QPen(G.QColor('#224156'), 1))
        p.drawEllipse(center, 45, 45)
        for i in range(36):
            p.setPen(G.QPen(G.QColor('#6897a7' if i%9 == 0 else '#355365'), 2))
            p.drawLine(0, 78, 0, 69 if i%9 == 0 else 74)
            p.rotate(10)
        for dx,dy,title in ((0,-56,'前'),(0,56,'后'),(-56,0,'左'),(56,0,'右')):
            label(dx-14,dy-18,28,title,13,MUTED,False,Qt.AlignCenter)
        tip = C.QPointF(-left,-forward) * ((PAD_R-18)/max(1.,strength))
        if power:
            p.setPen(G.QPen(G.QColor(ink), 4, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(center, tip)
        p.setPen(G.QPen(G.QColor(ink), 2))
        p.setBrush(G.QColor('#214758'))
        p.drawEllipse(tip, 17, 17)
        p.setPen(Qt.NoPen)
        p.setBrush(G.QColor(ink))
        p.drawEllipse(tip, 7, 7)
        p.restore()

        def cap(x,y,w,key):
            down = key in self.keys
            color = RED if key == 'Space' else TEXT
            box(x,y,w,25,ACCENT if down else '#253e53',6)
            label(x,y-6,w,key,13,'#081420' if down else color,True,Qt.AlignCenter)

        for x,key,desc in ((888,'R','上升'), (1116,'F','下降')):
            cap(x,460,44,key)
            label(x,484,44,desc,14,TEXT,False,Qt.AlignCenter)
        for i,(keys,desc) in enumerate((('WASD','平移'), ('QE','转向'),
                                        (['Shift'],'慢速'), (['Space'],'急停'),
                                        (['Enter'],'复位'), (['Esc'],'退出'))):
            x, y = 888+(i%2)*154, 583+(i//2)*32
            w = 64 if len(keys)==1 else 29 if len(keys)==2 else 21
            for j,key in enumerate(keys):
                cap(x+j*(w+3),y,w,key)
            label(x+(98 if len(keys)==4 else 70),y-6,46,desc,14,RED if i==3 else MUTED)
        if state == 'estop':
            hint = '松开摇杆与按键，再按 Enter 解锁'
        elif state == 'blocked':
            hint = '净空不足，请退回或转向'
        elif not self.isActiveWindow():
            hint = '点击窗口后使用摇杆和键盘'
        else:
            hint = '向上推为机头方向  ·  松手回中'
        label(880,676,288,hint,14,color,False,Qt.AlignCenter)
        p.end()


def main():
    rospy.init_node('duplex_keys', anonymous=True, disable_signals=True)
    app = W.QApplication([])
    if Path('/tmp/font.ttc').exists():
        G.QFontDatabase.addApplicationFont('/tmp/font.ttc')
    panel = Panel()
    panel.show()
    app.exec_()
    rospy.signal_shutdown('keyboard closed')


if __name__ == '__main__':
    main()
