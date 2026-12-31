"""Read-only 3D monitor for the existing duplex navigation task."""
from collections import deque
import ctypes as ct
import hashlib
import json
import math
from pathlib import Path
import signal
import threading
import time

import numpy as np
import rospy
from python_qt_binding import QtCore as C, QtGui as G, QtWidgets as W
from std_srvs.srv import Trigger

from src.zhiyi_mapping.src.zhiyi_mapping.grid import OCCUPIED, centres, load_grid
from .semantic_ui import AVOIDANCE
from .targets import ROOT, ROOMS, room_rows

V = G.QVector3D
Qt = C.Qt
STATES = dict(idle="等待选房", planning="规划中", flying="导航中", arrived="已到达",
              failed="导航失败", recovering="正在恢复", pausing="正在暂停", paused="已暂停",
              changing="切换目标", cancelling="取消中", cancelled="已取消")
SERVICE = "/duplex_nav/get_status"
STALE_AFTER_S = 1.5
GL = ct.CDLL("libGL.so.1")
DEPTH_TEST, PROGRAM_POINT_SIZE = 0x0B71, 0x8642

# Cut away the ceiling and the near wall. Retain both storeys during the ascent.
VERTEX = """
#version 120
attribute vec3 xyz;
uniform mat4 vp;
uniform vec3 drone;
uniform float scale;
varying vec3 tint;
void main() {
    vec4 clip = vp * vec4(xyz, 1.);
    gl_Position = clip;
    float dz = xyz.z - drone.z;
    if (dz > 1.18 || dz < -4.1 || clip.w < 2.0)
        gl_Position = vec4(2., 2., 2., 1.);
    gl_PointSize = clamp(scale / max(clip.w, 1.), 1., 21.);
    float level = xyz.z >= 3.68 ? 3.744 : 0.;
    float h = clamp((xyz.z - level) / 2.5, 0., 1.);
    vec3 base = mix(vec3(.18,.35,.46), vec3(.67,.86,.94), sqrt(h));
    if (level > 0.) base *= vec3(.76,1.1,1.);
    float dist = length(xyz.xy - drone.xy);
    tint = mix(vec3(.035,.085,.13), base, 1. - smoothstep(3., 14., dist));
}
"""
FRAGMENT = """
#version 120
varying vec3 tint;
void main() { gl_FragColor = vec4(tint, 1.); }
"""


def read_status():
    """One-way data flow. Only the GUI thread owns the trail and OpenGL objects."""
    get_status = rospy.ServiceProxy(SERVICE, Trigger)
    while not rospy.is_shutdown():
        try:
            reply = get_status()
            if reply.success:
                yield json.loads(reply.message)
        except (rospy.ROSException, rospy.ServiceException, OSError, ValueError):
            time.sleep(.5)
        time.sleep(.08)


def xyz(pose):
    return V(pose["x"], pose["y"], pose["z"])


def cloud(digest):
    # Use only a local map with the exact digest reported by the running service.
    for name in ("guided", "manual"):
        path = ROOT / "maps" / ("duplex_" + name) / "grid.npz"
        if path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() == digest:
            indices = np.argwhere(load_grid(path) == OCCUPIED)[:, ::-1]
            return np.ascontiguousarray(centres(indices), dtype=np.float32)
    return np.empty((0, 3), np.float32)


class View(W.QOpenGLWidget):
    snapshot = C.Signal(dict)
    modes = ("斜俯跟拍", "机尾跟拍", "垂直俯视")

    def __init__(self):
        super().__init__()
        self.setWindowTitle("SUPER  |  Duplex 3D")
        self.resize(1120, 740)
        self.setMinimumSize(850, 560)
        self.rooms = list(room_rows(json.loads(ROOMS.read_text(encoding="utf8")), "duplex"))
        self.trail = deque(maxlen=2400)
        self.task = {}
        self.digest = None
        self.mode = 0
        self.last_status_at = time.monotonic()
        self.last_pose_at = None
        self.pose_stamp = None
        self.snapshot.connect(self.receive)
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.update)
        self.timer.start(100)
        self.button = W.QPushButton(self.modes[0] + "   ↻", self)
        self.button.setStyleSheet("color:#d8efff;background:#17384d;border:1px solid #38627b;"
                                  "border-radius:6px;padding:8px 14px;font-size:15px")
        self.button.setCursor(Qt.PointingHandCursor)
        self.button.clicked.connect(self.cycle)

    def cycle(self):
        self.mode = (self.mode + 1) % len(self.modes)
        self.button.setText(self.modes[self.mode] + "   ↻")
        self.update()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.button.setGeometry(self.width()-162, 20, 138, 38)

    def receive(self, task):
        now = self.last_status_at = time.monotonic()
        stamp = task["stamp"]
        if (task["task_id"] != self.task.get("task_id")
                or (stamp is not None and self.pose_stamp is not None and stamp < self.pose_stamp)):
            self.trail.clear()

        # Task state can change without a new odometry sample.
        if not task["pose"] or stamp is None:
            self.trail.clear()
            self.last_pose_at = self.pose_stamp = None
        elif stamp != self.pose_stamp:
            self.last_pose_at, self.pose_stamp = now, stamp
            point = xyz(task["pose"])
            if not self.trail or (point-self.trail[-1]).length() > .025:
                self.trail.append(point)
        self.task = task
        self.update()

    def data_health(self):
        now = time.monotonic()
        if now - self.last_status_at > STALE_AFTER_S:
            return "服务断开"
        if self.last_pose_at is None:
            return "等待位姿"
        if now - self.last_pose_at > STALE_AFTER_S:
            return "位姿陈旧"
        return ""

    def initializeGL(self):
        self.shader = G.QOpenGLShaderProgram(self)
        for kind, code in [(G.QOpenGLShader.Vertex, VERTEX), (G.QOpenGLShader.Fragment, FRAGMENT)]:
            if not self.shader.addShaderFromSourceCode(kind, code):
                raise RuntimeError(self.shader.log())
        if not self.shader.link():
            raise RuntimeError(self.shader.log())
        self.buffer = G.QOpenGLBuffer()
        self.buffer.create()
        self.digest = None
        GL.glClearColor(*(ct.c_float(c) for c in (.035, .085, .13, 1)))

    def draw_map(self, vp, drone):
        self.buffer.bind()
        if self.digest != self.task["grid_sha256"]:
            self.digest = self.task["grid_sha256"]
            points = cloud(self.digest)
            self.count = len(points)
            self.buffer.allocate(points.tobytes(), points.nbytes)
        self.shader.bind()
        self.shader.setUniformValue("vp", vp)
        self.shader.setUniformValue("drone", drone)
        self.shader.setUniformValue("scale", float(self.height() * self.devicePixelRatioF() * .091))
        self.shader.enableAttributeArray("xyz")
        self.shader.setAttributeBuffer("xyz", 0x1406, 0, 3)  # GL_FLOAT
        GL.glEnable(DEPTH_TEST)
        GL.glEnable(PROGRAM_POINT_SIZE)
        GL.glDrawArrays(0, 0, self.count)  # GL_POINTS
        GL.glDisable(PROGRAM_POINT_SIZE)
        GL.glDisable(DEPTH_TEST)
        self.shader.disableAttributeArray("xyz")
        self.shader.release()
        self.buffer.release()

    def paintGL(self):
        p = G.QPainter(self)
        p.beginNativePainting()
        GL.glClear(0x4100)  # colour and depth
        pose = self.task.get("pose")
        if pose:
            drone = xyz(pose)
            yaw = pose["yaw"]
            ahead = V(math.cos(yaw), math.sin(yaw), 0)
            up = V(0, 0, 1)
            offset = (V(3, -6, 5), -3.6*ahead + 1.8*up, V(0, -.01, 12))[self.mode]
            vp = G.QMatrix4x4()
            vp.perspective(56, self.width()/self.height(), .15, 35)
            vp.lookAt(drone + offset, drone, up)
            self.draw_map(vp, drone)
        p.endNativePainting()
        p.setRenderHint(G.QPainter.Antialiasing)
        if pose:
            self.overlay(p, vp, drone, ahead)
        self.hud(p)
        p.end()

    def overlay(self, p, vp, drone, ahead):
        def project(v):
            clip = vp * G.QVector4D(v, 1.)
            if clip.w() > .2:
                return C.QPointF((1+clip.x()/clip.w())*self.width()/2,
                                 (1-clip.y()/clip.w())*self.height()/2)

        path = G.QPainterPath()
        previous = None
        for pos in self.trail:
            pt = project(pos)
            if pt is not None:
                (path.lineTo if previous is not None else path.moveTo)(pt)
            previous = pt
        p.setPen(G.QPen(G.QColor("#ffb552"), 3))
        p.drawPath(path)
        if self.task["target"]:
            goal = project(xyz(self.task["target"]))
            if goal is not None:
                p.setPen(G.QPen(G.QColor("#60ffbf"), 3))
                p.drawEllipse(goal, 23, 23)
                p.drawEllipse(goal, 6, 6)

        # Project the four rotor hubs, nose and frame in world coordinates.
        right = V(ahead.y(), -ahead.x(), 0)
        center = project(drone)
        for i in (-1, 1):
            for j in (-1, 1):
                hub = drone + .19*(i*ahead+j*right)
                p.setPen(G.QPen(G.QColor("#091a27"), 7))
                p.drawLine(center, project(hub))
                p.setPen(G.QPen(G.QColor("#eafaff"), 2))
                p.setBrush(G.QColor(13, 43, 60, 180))
                p.drawPolygon(G.QPolygonF([project(hub+.135*V(math.cos(a), math.sin(a), 0))
                                           for a in np.arange(0, math.tau, .2)]))
        p.setBrush(G.QColor("#53f5c1"))
        p.setPen(G.QPen(G.QColor("#091a27"), 2))
        p.drawPolygon(G.QPolygonF([project(drone+.25*ahead), project(drone-.14*ahead+.13*right),
                                   center, project(drone-.14*ahead-.13*right)]))

    def hud(self, p):
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, 80, G.QColor("#0a1b29"))
        p.fillRect(0, h-74, w, 74, G.QColor("#0a1b29"))

        def label(x, y, text, size=16, color="#d8efff"):
            font = p.font()
            font.setPixelSize(size)
            p.setFont(font)
            p.setPen(G.QColor(color))
            p.drawText(x, y, text)

        label(24, 29, "SUPER    /    DUPLEX     •     3D", 14, "#8eb7ce")
        health = self.data_health()
        if not self.task:
            label(24, 60, "导航服务无响应" if health == "服务断开" else "等待导航服务与实时位姿…", 19)
            return
        t = self.task
        target = t["target"]
        name = "未选择目标"
        if target:
            pos = [target[k] for k in "xyz"]
            matches = [r for r in self.rooms if math.dist(pos, r["goal_pose"][:3]) < .001]
            name = "  ".join(f"{v:.2f}" for v in pos) + " m"
            if len(matches) == 1:
                name = f"{matches[0]['id']}   {matches[0]['name']}"
        label(24, 60, name, 23)
        failed = t["state"] == "failed"
        state = ("" if failed else health) or STATES.get(t["state"], t["state"])
        label(w-464, 30, f"任务 {t['task_id']}    /    {t['waypoint_index']} · {t['waypoint_count']}",
              14, "#8eb7ce")
        label(w-464, 60, state, 21, "#ffa879" if health or failed else "#53f5c1")
        if t["error_m"] is not None:
            label(w-338, 59, f"误差 {t['error_m']:.3f} m")
        message = " · ".join(part for part in (health if failed else "", t["reason"]) if part)
        if not message and not health and not failed:
            message = AVOIDANCE.get(t.get("avoidance"), "")
        pose = t["pose"]
        if not message and pose and not self.count:
            message = "本地没有匹配的地图，仅显示轨迹"
        if message:
            bg = "#103b43" if t.get("avoidance")=="monitoring" and not failed else "#462e25"
            p.fillRect(0, 80, w, 40, G.QColor(bg))
            label(24, 106, message, 16, "#ffc491")
        if pose:
            for i, (key, value) in enumerate([("X", pose["x"]), ("Y", pose["y"]),
                                             ("高度 Z", pose["z"]), ("速度", t["speed_mps"])]):
                x = 24 + i*(w//5)
                label(x, h-47, key, 14, "#8eb7ce")
                label(x, h-18, f"{value:.3f} m" + ("/s" if i==3 else ""), 20)
        label(w-143, h-44, "━   实测航迹", 15, "#ffb552")
        label(w-143, h-18, "◎   目标位置", 15, "#53f5c1")


def main():
    rospy.init_node("semantic_view", anonymous=True, disable_signals=True, disable_rosout=True)
    app = W.QApplication([])
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    if Path("/tmp/view.ttc").is_file():
        families = G.QFontDatabase.applicationFontFamilies(G.QFontDatabase.addApplicationFont("/tmp/view.ttc"))
        if families:
            app.setFont(G.QFont(families[0]))
    view = View()
    view.show()

    def poll():
        for task in read_status():
            view.snapshot.emit(task)

    threading.Thread(target=poll, daemon=True).start()
    app.exec_()
    rospy.signal_shutdown("viewer closed")


if __name__ == "__main__":
    main()
