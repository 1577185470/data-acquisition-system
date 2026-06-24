"""
4 通道实时波形显示组件 (PyQtGraph)

通道布局:
  Ch1 - 加速度 (accel_x, accel_y, accel_z)
  Ch2 - 角速度 (gyro_x, gyro_y, gyro_z)
  Ch3 - 姿态角 (roll, pitch, yaw)
  Ch4 - 电机状态 (速度, 电流, 占空比)

若 pyqtgraph 未安装则自动降级为数值显示模式。
"""
import numpy as np
from collections import deque
from typing import Dict

try:
    import pyqtgraph as pg
    HAS_PYQTGRAPH = True
except ImportError:
    HAS_PYQTGRAPH = False

from PyQt5 import QtCore, QtWidgets

HISTORY_LEN = 500


class WaveformWidget(QtWidgets.QWidget):
    """4 通道实时波形显示"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._time_buf = deque(maxlen=HISTORY_LEN)
        self._data_buf: Dict[str, deque] = {}

        if HAS_PYQTGRAPH:
            self._build_pyqtgraph()
        else:
            self._build_fallback()

    def _build_fallback(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(4, 4, 4, 4)

        title = QtWidgets.QLabel("pyqtgraph 未安装 - 显示原始数据值\npip install pyqtgraph")
        title.setAlignment(QtCore.Qt.AlignCenter)
        title.setStyleSheet("color: #FFA500; font-size: 13px; font-weight: bold;")
        layout.addWidget(title)

        self._fallback_labels: Dict[str, QtWidgets.QLabel] = {}

        groups = [
            ("IMU 加速度", [("accel_x", "m/s2"), ("accel_y", "m/s2"), ("accel_z", "m/s2")]),
            ("IMU 角速度", [("gyro_x", "deg/s"), ("gyro_y", "deg/s"), ("gyro_z", "deg/s")]),
            ("姿态角", [("roll", "deg"), ("pitch", "deg"), ("yaw", "deg")]),
            ("电机状态", [("speed", "m/s"), ("current", "A"), ("duty", "%")]),
        ]

        for group_name, fields in groups:
            group_box = QtWidgets.QGroupBox(group_name)
            group_box.setStyleSheet(
                "QGroupBox { color: #3DAEE9; font-weight: bold; border: 1px solid #555; "
                "border-radius: 4px; margin-top: 8px; padding-top: 14px; }")
            g_layout = QtWidgets.QGridLayout(group_box)
            for i, (name, unit) in enumerate(fields):
                g_layout.addWidget(QtWidgets.QLabel("%s:" % name), i, 0)
                lbl = QtWidgets.QLabel("--")
                lbl.setStyleSheet("color: #00FF88; font-family: monospace; font-size: 14px;")
                g_layout.addWidget(lbl, i, 1)
                g_layout.addWidget(QtWidgets.QLabel(unit), i, 2)
                self._fallback_labels[name] = lbl
            layout.addWidget(group_box)
        layout.addStretch()

    def _build_pyqtgraph(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self._win = pg.GraphicsLayoutWidget()
        self._win.setBackground("#1A1A2E")

        colors = {
            "accel_x": "#FF6B6B", "accel_y": "#4ECDC4", "accel_z": "#FFE66D",
            "gyro_x": "#FF6B6B", "gyro_y": "#4ECDC4", "gyro_z": "#FFE66D",
            "roll": "#FF6B6B", "pitch": "#4ECDC4", "yaw": "#FFE66D",
            "speed": "#FF6B6B", "current": "#4ECDC4", "duty": "#FFE66D",
        }
        ls = {"color": "#CCC", "font-size": "11px"}

        self._p1 = self._win.addPlot(row=0, col=0)
        self._p1.setTitle("加速度", color="#EEE", size="13pt")
        self._p1.setLabel("left", "accel", units="m/s2", **ls)
        self._p1.showGrid(x=True, y=True, alpha=0.15)
        self._p1.setYRange(-5, 15)
        self._curves_accel = {}
        for name in ["accel_x", "accel_y", "accel_z"]:
            self._curves_accel[name] = self._p1.plot(
                pen=pg.mkPen(color=colors[name], width=1.2), name=name)
        self._p1.addLegend(offset=(-10, 5), brush="#222222AA")

        self._p2 = self._win.addPlot(row=1, col=0)
        self._p2.setTitle("角速度", color="#EEE", size="13pt")
        self._p2.setLabel("left", "gyro", units="deg/s", **ls)
        self._p2.showGrid(x=True, y=True, alpha=0.15)
        self._p2.setYRange(-100, 100)
        self._curves_gyro = {}
        for name in ["gyro_x", "gyro_y", "gyro_z"]:
            self._curves_gyro[name] = self._p2.plot(
                pen=pg.mkPen(color=colors[name], width=1.2), name=name)

        self._p3 = self._win.addPlot(row=2, col=0)
        self._p3.setTitle("姿态角", color="#EEE", size="13pt")
        self._p3.setLabel("left", "angle", units="deg", **ls)
        self._p3.showGrid(x=True, y=True, alpha=0.15)
        self._p3.setYRange(-180, 360)
        self._curves_angle = {}
        for name in ["roll", "pitch", "yaw"]:
            self._curves_angle[name] = self._p3.plot(
                pen=pg.mkPen(color=colors[name], width=1.2), name=name)

        self._p4 = self._win.addPlot(row=3, col=0)
        self._p4.setTitle("电机状态", color="#EEE", size="13pt")
        self._p4.setLabel("bottom", "Time", units="s", **ls)
        self._p4.showGrid(x=True, y=True, alpha=0.15)
        self._p4.setYRange(0, 15)
        self._curves_motor = {}
        for name in ["speed", "current", "duty"]:
            self._curves_motor[name] = self._p4.plot(
                pen=pg.mkPen(color=colors[name], width=1.2), name=name)
        self._p4.addLegend(offset=(-10, 5), brush="#222222AA")

        layout.addWidget(self._win)

        self._data_buf = {
            name: deque(maxlen=HISTORY_LEN)
            for name in ["accel_x", "accel_y", "accel_z",
                         "gyro_x", "gyro_y", "gyro_z",
                         "roll", "pitch", "yaw",
                         "speed", "current", "duty"]
        }

    def update_data(self, data):
        """从 CombinedData 更新波形缓冲区"""
        t = data.imu.timestamp if data.imu.timestamp > 0 else 0

        if HAS_PYQTGRAPH and self._data_buf:
            self._time_buf.append(t)
            self._data_buf["accel_x"].append(data.imu.accel_x)
            self._data_buf["accel_y"].append(data.imu.accel_y)
            self._data_buf["accel_z"].append(data.imu.accel_z)
            self._data_buf["gyro_x"].append(data.imu.gyro_x)
            self._data_buf["gyro_y"].append(data.imu.gyro_y)
            self._data_buf["gyro_z"].append(data.imu.gyro_z)
            self._data_buf["roll"].append(data.imu.roll)
            self._data_buf["pitch"].append(data.imu.pitch)
            self._data_buf["yaw"].append(data.imu.yaw)
            self._data_buf["speed"].append(data.encoder.speed)
            self._data_buf["current"].append(data.motor.current)
            self._data_buf["duty"].append(data.motor.duty)
        elif hasattr(self, "_fallback_labels"):
            values_map = {
                "accel_x": "%.3f" % data.imu.accel_x,
                "accel_y": "%.3f" % data.imu.accel_y,
                "accel_z": "%.3f" % data.imu.accel_z,
                "gyro_x": "%.2f" % data.imu.gyro_x,
                "gyro_y": "%.2f" % data.imu.gyro_y,
                "gyro_z": "%.2f" % data.imu.gyro_z,
                "roll": "%.2f" % data.imu.roll,
                "pitch": "%.2f" % data.imu.pitch,
                "yaw": "%.2f" % data.imu.yaw,
                "speed": "%.3f" % data.encoder.speed,
                "current": "%.3f" % data.motor.current,
                "duty": "%.2f" % data.motor.duty,
            }
            for name, lbl in self._fallback_labels.items():
                if name in values_map:
                    lbl.setText(values_map[name])

    def redraw(self):
        """重新渲染所有波形曲线"""
        if not HAS_PYQTGRAPH or not self._data_buf or len(self._time_buf) < 2:
            return

        t_arr = np.array(list(self._time_buf))
        for name, curve in self._curves_accel.items():
            curve.setData(t_arr, np.array(list(self._data_buf[name])))
        for name, curve in self._curves_gyro.items():
            curve.setData(t_arr, np.array(list(self._data_buf[name])))
        for name, curve in self._curves_angle.items():
            curve.setData(t_arr, np.array(list(self._data_buf[name])))
        for name, curve in self._curves_motor.items():
            curve.setData(t_arr, np.array(list(self._data_buf[name])))
