"""
3D 姿态可视化组件 — 实时显示 IMU 姿态角。

支持两种后端:
  - PyQtGraph OpenGL (GLViewWidget) — 流畅 3D 渲染
  - Matplotlib 3D 嵌入 Qt — 降级方案 (仅用于缺少 OpenGL 时)
"""
import math
import numpy as np
from typing import Optional

HAS_OPENGL = False
HAS_MPL3D = False

try:
    import pyqtgraph as pg
    import pyqtgraph.opengl as gl
    HAS_OPENGL = True
except ImportError:
    pass

if not HAS_OPENGL:
    try:
        from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
        from matplotlib.figure import Figure
        HAS_MPL3D = True
    except ImportError:
        pass

from PyQt5 import QtCore, QtWidgets, QtGui


class Attitude3DWidget(QtWidgets.QWidget):
    """3D 姿态可视化"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._body_items = []

        if HAS_OPENGL:
            self._build_opengl()
        elif HAS_MPL3D:
            self._build_matplotlib()
        else:
            self._build_placeholder()

    def _build_opengl(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self._gl_view = gl.GLViewWidget()
        self._gl_view.setBackgroundColor('#1A1A2E')

        axis = gl.GLAxisItem(size=QtGui.QVector3D(3, 3, 3))
        self._gl_view.addItem(axis)

        grid = gl.GLGridItem(size=QtGui.QVector3D(10, 10, 1))
        grid.setSpacing(1, 1)
        grid.setColor('#333333')
        self._gl_view.addItem(grid)

        body = gl.GLBoxItem(size=QtGui.QVector3D(1.2, 0.6, 0.3))
        body.setColor('#4ECDC4')
        body.translate(-0.6, -0.3, -0.15)
        self._body_items.append(body)
        self._gl_view.addItem(body)

        roll_bar = gl.GLBoxItem(size=QtGui.QVector3D(0.08, 0.7, 0.04))
        roll_bar.setColor('#FFE66D')
        roll_bar.translate(-0.04, -0.35, -0.02)
        self._body_items.append(roll_bar)
        self._gl_view.addItem(roll_bar)

        self._gl_view.setCameraPosition(distance=7, elevation=25, azimuth=-40)

        self._angle_label = QtWidgets.QLabel()
        self._angle_label.setAlignment(QtCore.Qt.AlignCenter)
        self._angle_label.setStyleSheet(
            'color: white; font-size: 13px; font-family: monospace; '
            'background: #0A0A1A; padding: 4px;')
        self._angle_label.setText('R: 0.0°  P: 0.0°  Y: 0.0°')
        layout.addWidget(self._angle_label)

    def _build_matplotlib(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self._fig = Figure(figsize=(4, 4), facecolor='#1A1A2E')
        self._ax = self._fig.add_subplot(111, projection='3d')
        self._ax.set_facecolor('#1A1A2E')
        self._ax.set_xlim(-3, 3); self._ax.set_ylim(-3, 3); self._ax.set_zlim(-3, 3)
        self._ax.set_xlabel('X', color='#AAA')
        self._ax.set_ylabel('Y', color='#AAA')
        self._ax.set_zlabel('Z', color='#AAA')
        self._ax.tick_params(colors='#AAA')

        self._canvas = FigureCanvasQTAgg(self._fig)
        layout.addWidget(self._canvas)

        self._angle_label = QtWidgets.QLabel('R: 0.0°  P: 0.0°  Y: 0.0°')
        self._angle_label.setAlignment(QtCore.Qt.AlignCenter)
        self._angle_label.setStyleSheet(
            'color: white; font-size: 13px; font-family: monospace; '
            'background: #0A0A1A; padding: 4px;')
        layout.addWidget(self._angle_label)

    def _build_placeholder(self):
        layout = QtWidgets.QVBoxLayout(self)
        lbl = QtWidgets.QLabel(
            '3D 姿态可视化\n\n需要安装以下之一:\n'
            '  pip install pyqtgraph\n'
            '  pip install matplotlib')
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet('color: #888; font-size: 13px;')
        layout.addWidget(lbl)

        self._angle_label = QtWidgets.QLabel('R: 0.0°  P: 0.0°  Y: 0.0°')
        self._angle_label.setAlignment(QtCore.Qt.AlignCenter)
        self._angle_label.setStyleSheet(
            'color: white; font-size: 14px; font-family: monospace;')
        layout.addWidget(self._angle_label)

    def set_attitude(self, roll: float, pitch: float, yaw: float):
        """设置姿态角 (度)"""
        self._roll = roll
        self._pitch = pitch
        self._yaw = yaw

        self._angle_label.setText(
            f'Roll: {roll:7.2f}°  Pitch: {pitch:7.2f}°  Yaw: {yaw:7.2f}°')

        if HAS_OPENGL and hasattr(self, '_gl_view') and self._body_items:
            self._update_opengl()

    def _update_opengl(self):
        """更新 OpenGL 模型旋转"""
        r, p, y = map(math.radians, (self._roll, self._pitch, self._yaw))
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)
        cy, sy = math.cos(y), math.sin(y)

        Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
        Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)

        R = Rz @ Ry @ Rx
        tf = np.eye(4, dtype=np.float64)
        tf[:3, :3] = R

        for item in self._body_items:
            item.resetTransform()
            item.setTransform(QtGui.QMatrix4x4(*tf.T.flatten()))
