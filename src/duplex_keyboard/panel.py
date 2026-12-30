"""Local Qt keyboard and instrument panel. Never publishes position commands."""
from collections import deque
import json
import math
from pathlib import Path
import time

import numpy as np
from python_qt_binding import QtCore as C, QtGui as G, QtWidgets as W
import rospy
from sensor_msgs.msg import Joy
from std_msgs.msg import String

from src.duplex_route.planner import Grid
from .control import KEYS, STATUS

Qt = C.Qt
ACCENT, TEXT, MUTED = '#45e1be', '#eff6fc', '#9eb6cd'
AMBER, RED = '#ffbf63', '#ff776e'
NAMES = {'hover': '悬停', 'flying': '飞行中', 'neutral': '请松开按键',
         'estop': '急停锁定', 'reset': '已复位', 'timeout': '输入超时',
         'blocked': '地图限位', 'height': '高度限位', 'odom': '里程计超时',
         'offline': '等待控制器'}
PAIRS = ('WS', 'AD', 'RF', 'QE')
LOOKUP = {ord(k): k for k in 'WASDQERF'}
LOOKUP.update({Qt.Key_Shift: 'Shift', Qt.Key_Space: 'Space',
               Qt.Key_Return: 'Enter', Qt.Key_Enter: 'Enter'})


def axes(keys):
    return [int(a in keys)-int(b in keys) for a, b in PAIRS]


class Panel(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('致艺楼  ·  手动飞行   |   SUPER Indoor Nav')
        self.resize(1120, 704)
        self.setMinimumSize(840, 528)
        self.setFocusPolicy(Qt.StrongFocus)
        self.grid = Grid()
        self.keys = set()
        self.stop_pending = False
        self.last = (0., None)
        self.trail = deque(maxlen=1800)
        self.pub = rospy.Publisher(KEYS, Joy, queue_size=1, tcp_nodelay=True)
        self.sub = rospy.Subscriber(STATUS, String, self.receive, queue_size=1)
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.zoom = 40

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
        msg.buttons = [int('Shift' in self.keys), int(self.stop_pending or 'Space' in self.keys),
                       int('Enter' in self.keys)]
        self.pub.publish(msg)

    def tick(self):
        if rospy.is_shutdown():
            self.close()
            return
        if not self.active() or not self.isActiveWindow():
            self.keys.clear()
        if self.active():
            record = self.last[1]
            if record['locked']:
                self.stop_pending = False
            xyz = record['xyz']
            if not self.trail or math.dist(self.trail[-1], xyz) >= .025:
                self.trail.append(xyz)
        self.send()
        self.update()

    def keyPressEvent(self, e):
        if e.isAutoRepeat():
            return
        if e.key() == Qt.Key_Escape:
            self.close()
        elif e.key() == Qt.Key_M:
            self.zoom = 20 if self.zoom == 40 else 40
        elif e.key() in LOOKUP:
            key = LOOKUP[e.key()]
            if key == 'Enter' and self.keys - {'Shift'}:
                return
            if key == 'Space':
                self.stop_pending = True
            self.keys.add(key)
            self.send()

    def keyReleaseEvent(self, e):
        if not e.isAutoRepeat():
            self.keys.discard(LOOKUP.get(e.key()))
            self.send()

    def focusOutEvent(self, event):
        self.keys.clear()
        self.send()
        super().focusOutEvent(event)

    def closeEvent(self, event):
        self.timer.stop()
        self.keys.clear()
        self.send()
        event.accept()

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        p.fillRect(self.rect(), G.QColor('#081420'))
        scale = min(self.width()/1120., self.height()/704.)
        p.translate((self.width()-1120*scale)/2, (self.height()-704*scale)/2)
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
        box(30, 26, 5, 32, ACCENT, 2)
        label(50, 23, 306, '致艺楼   /   手动飞行', 24, TEXT, True)
        label(335, 25, 400, 'DUPLEX     ·     ROS 1     /     PERFECT DRONE', 14, MUTED, True)
        box(903, 20, 187, 43, '#162d40')
        label(903, 23, 187, '●   '+NAMES[state], 17, color, True, Qt.AlignCenter)
        box(30, 84, 708, 472, '#102334')
        label(50, 92, 290, '人工扫描图   /   当前高度切片', 16, TEXT, True)
        label(340, 92, 376, '北 ↑     ·     M 切换缩放     ·     0.10 m 栅格', 14, MUTED, False, Qt.AlignRight)
        if data:
            x, y, z = data['xyz']
            yaw = data['yaw']
            ix, iy, iz = np.floor((data['xyz']-self.grid.origin)/.1).astype(int)
            # Render only the visible slice; unknown stays dark outside map bounds.
            step = self.zoom // 10
            a, b = 336//step, 184//step
            x0, x1 = max(0, ix-a), min(1000, ix+a)
            y0, y1 = max(0, iy-b), min(700, iy+b)
            cells = np.zeros((2*b, 2*a), dtype=np.uint8)
            cells[y0-iy+b:y1-iy+b, x0-ix+a:x1-ix+a] = self.grid.cells[iz, y0:y1, x0:x1]
            pixels = np.array([[7, 20, 33], [33, 64, 83], [170, 202, 219]], np.uint8)[cells[::-1]]
            image = G.QImage(pixels.data, 2*a, 2*b, 6*a, G.QImage.Format_RGB888)
            p.save()
            p.setClipRect(48, 135, 672, 368)
            p.drawImage(C.QRectF(48, 135, 672, 368), image)
            cx = 384 + (x - (self.grid.origin[0]+.1*ix))*self.zoom
            cy = 319 - (y - (self.grid.origin[1]+.1*iy))*self.zoom
            p.setPen(G.QPen(G.QColor('#426279'), .7))
            for k in range(-18, 19, 2):
                p.drawLine(C.QLineF(cx+k*self.zoom, 135, cx+k*self.zoom, 503))
                p.drawLine(C.QLineF(48, cy+k*self.zoom, 720, cy+k*self.zoom))
            path = G.QPainterPath()
            for i, (tx, ty, _) in enumerate(self.trail):
                (path.moveTo if not i else path.lineTo)(cx+(tx-x)*self.zoom, cy-(ty-y)*self.zoom)
            p.setPen(G.QPen(G.QColor(AMBER), 3))
            p.setBrush(Qt.NoBrush)
            p.drawPath(path)
            p.translate(cx, cy)
            p.rotate(-math.degrees(yaw))
            p.setPen(G.QPen(G.QColor('#091922'), 2))
            p.setBrush(G.QColor(ACCENT))
            p.drawPolygon(G.QPolygonF([C.QPointF(i, j) for i,j in [(18, 0), (-12, -11), (-6, 0), (-12, 11)]]))
            p.restore()
            speed = data['speed']
            for j, (k, v) in enumerate([('X   /   m', f'{x:.2f}'), ('Y   /   m', f'{y:.2f}'),
                                        ('高度   /   m', f'{z:.2f}'), ('航向角', f'{math.degrees(yaw):.0f}°'),
                                        ('速度   /   m/s', '—' if speed is None else f'{speed:.2f}')]):
                px = 30+j*143
                box(px, 570, 136, 101, '#102334')
                label(px+16, 578, 119, k, 14, MUTED)
                label(px+16, 614, 119, v, 25, TEXT, True)
        label(50, 510, 250, '▲  机头方向', 14, ACCENT)
        label(178, 510, 194, '━  手动航迹', 14, AMBER)
        label(350, 510, 370, '浅色为障碍   ·   深色为未知区', 14, MUTED, False, Qt.AlignRight)
        box(756, 84, 334, 587, '#102334')
        label(780, 100, 290, '键盘控制', 20, TEXT, True)
        label(780, 140, 300, '按住移动，松开悬停。机头为前方。', 15, MUTED)
        rows = [('W','S','前进   /   后退'),('A','D','左移   /   右移'),
                ('Q','E','左转   /   右转'),('R','F','上升   /   下降'),
                ('Shift','','精细移动   ×0.3'),('Space','','急停并锁定'),('Enter','','原地复位')]
        for i, (first, second, desc) in enumerate(rows):
            top = 195+i*53
            for j, key in enumerate((first,second)):
                if not key:
                    continue
                wide = 99 if not second else 46
                left = 780+j*53
                down = key in self.keys
                ink = RED if first == 'Space' else TEXT
                box(left, top, wide, 39, ACCENT if down else '#253e53', 7)
                label(left, top+1, wide, key, 16, '#081420' if down else ink, True, Qt.AlignCenter)
            label(903, top+1, 174, desc, 16, ink)
        if state == 'estop':
            hint = '松开移动键，再按 Enter 解锁'
        elif state == 'blocked':
            hint = '前方净空不足，请退回或转向'
        elif not self.isActiveWindow():
            hint = '点击窗口后使用键盘'
        else:
            hint = '限速 1.0 m/s    ·    机体坐标系'
        label(780, 574, 300, hint, 15, color)
        label(780, 616, 295, 'Esc  退出     /     手动独占模式', 14, MUTED)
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
