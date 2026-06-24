"""
上位机主窗口 - 组合波形显示、3D 姿态可视化和控制面板。

三种启动模式:
  1. python run_app.py                -> 内置模拟器 (零依赖)
  2. python run_app.py --tcp          -> 连接 TCP 模拟器
  3. python run_app.py --csv data.csv -> CSV 数据回放
"""
import sys
import os
import csv
import time
from typing import Optional

sys.path.insert(0, "E:/AI/projects/data-acquisition-system")

from PyQt5 import QtCore, QtWidgets
from host_app.data_source import DataSource
from host_app.waveform_widget import WaveformWidget, HAS_PYQTGRAPH
from host_app.attitude_3d import Attitude3DWidget, HAS_OPENGL, HAS_MPL3D
from host_app.track_view import TrackView


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, source: DataSource, record_csv: Optional[str] = None):
        super().__init__()
        self._source = source
        self._record_path = record_csv
        self._csv_file: Optional[object] = None
        self._csv_writer: Optional[object] = None
        self._running = True
        self._frame_count = 0

        self._setup_ui()
        self._start_timer()
        self._init_recording()

    def _setup_ui(self):
        self.setWindowTitle("Data Acquisition & Real-time Visualization")
        self.setMinimumSize(1280, 800)
        self.setStyleSheet("background-color: #0D0D1A;")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        main_layout = QtWidgets.QHBoxLayout(central)
        main_layout.setContentsMargins(6, 6, 6, 6)

        # ---- Left: Waveforms ----
        left_panel = QtWidgets.QWidget()
        left_layout = QtWidgets.QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0, 0, 0, 0)

        title_bar = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("Real-time Data Acquisition System")
        title.setStyleSheet("color: white; font-size: 18px; font-weight: bold;")
        title_bar.addWidget(title)
        title_bar.addStretch()

        backend_info = "PyQtGraph" if HAS_PYQTGRAPH else "Text Mode"
        opengl_info = ""
        if HAS_OPENGL:
            opengl_info = " + OpenGL"
        elif HAS_MPL3D:
            opengl_info = " + MPL3D"
        tech = QtWidgets.QLabel("%s%s | %s" % (backend_info, opengl_info, self._source.name))
        tech.setStyleSheet("color: #888; font-size: 11px;")
        title_bar.addWidget(tech)
        left_layout.addLayout(title_bar)

        # ---- Tab widget: Waveform / Track ----
        self._tab_widget = QtWidgets.QTabWidget()
        self._tab_widget.setStyleSheet(
            "QTabWidget::pane { border: 1px solid #333; background: #0D0D1A; }"
            "QTabBar::tab { color: #888; background: #1A1A2E; padding: 6px 16px; "
            "border: 1px solid #333; border-bottom: none; }"
            "QTabBar::tab:selected { color: #3DAEE9; background: #0D0D1A; "
            "border-bottom: 2px solid #3DAEE9; }")

        self._waveform = WaveformWidget()
        self._tab_widget.addTab(self._waveform, "Waveform")

        self._track_view = TrackView()
        self._tab_widget.addTab(self._track_view, "Track")

        left_layout.addWidget(self._tab_widget, stretch=3)

        # Status bar
        status_bar = QtWidgets.QHBoxLayout()
        self._fps_label = QtWidgets.QLabel("FPS: --")
        self._fps_label.setStyleSheet(
            "color: #00FF88; font-family: monospace; font-size: 13px;")
        status_bar.addWidget(self._fps_label)
        self._frame_label = QtWidgets.QLabel("Frames: 0")
        self._frame_label.setStyleSheet(
            "color: #888; font-family: monospace; font-size: 13px;")
        status_bar.addWidget(self._frame_label)
        status_bar.addStretch()

        self._record_label = QtWidgets.QLabel("")
        self._record_label.setStyleSheet("color: #FF6B6B; font-size: 11px;")
        status_bar.addWidget(self._record_label)

        self._pause_btn = QtWidgets.QPushButton("Pause")
        self._pause_btn.setFixedWidth(70)
        self._pause_btn.setStyleSheet(
            "QPushButton { color: white; background: #333; border: 1px solid #555; "
            "border-radius: 4px; padding: 4px; }"
            "QPushButton:hover { background: #444; }"
            "QPushButton:checked { background: #E74C3C; border-color: #E74C3C; }")
        self._pause_btn.setCheckable(True)
        self._pause_btn.toggled.connect(self._toggle_pause)
        status_bar.addWidget(self._pause_btn)

        left_layout.addLayout(status_bar)
        main_layout.addWidget(left_panel, stretch=7)

        # ---- Right: 3D + Data Panel ----
        right_panel = QtWidgets.QWidget()
        right_panel.setFixedWidth(380)
        right_layout = QtWidgets.QVBoxLayout(right_panel)
        right_layout.setContentsMargins(4, 0, 0, 0)

        self._attitude = Attitude3DWidget()
        self._attitude.setMinimumHeight(350)
        right_layout.addWidget(self._attitude, stretch=1)

        data_group = QtWidgets.QGroupBox("Live Data")
        data_group.setStyleSheet(
            "QGroupBox { color: #3DAEE9; font-weight: bold; border: 1px solid #333; "
            "border-radius: 4px; margin-top: 12px; padding-top: 16px; }")
        dg_layout = QtWidgets.QGridLayout(data_group)

        fields = [
            ("Accel X/Y/Z", ["accel_x", "accel_y", "accel_z"], "m/s2"),
            ("Gyro X/Y/Z", ["gyro_x", "gyro_y", "gyro_z"], "deg/s"),
            ("R/P/Y", ["roll", "pitch", "yaw"], "deg"),
            ("Speed", ["speed"], "m/s"),
            ("Current", ["current"], "A"),
            ("Duty", ["duty"], "%"),
        ]

        self._data_labels = {}
        row = 0
        for label, keys, unit in fields:
            dg_layout.addWidget(QtWidgets.QLabel("%s:" % label), row, 0)
            for ki, key in enumerate(keys):
                lbl = QtWidgets.QLabel("--")
                lbl.setStyleSheet(
                    "color: #00FF88; font-family: monospace; font-size: 12px;")
                dg_layout.addWidget(lbl, row, 1 + ki)
                self._data_labels[key] = lbl
            dg_layout.addWidget(QtWidgets.QLabel(unit), row, 1 + len(keys))
            row += 1

        right_layout.addWidget(data_group)
        right_layout.addStretch()
        main_layout.addWidget(right_panel)

    def _start_timer(self):
        self._data_timer = QtCore.QTimer()
        self._data_timer.timeout.connect(self._tick)
        self._data_timer.start(10)  # 100Hz data refresh

        self._draw_timer = QtCore.QTimer()
        self._draw_timer.timeout.connect(self._redraw_tick)
        self._draw_timer.start(33)  # ~30Hz visual redraw

        self._last_fps_update = time.perf_counter()
        self._fps_frame_count = 0

    def _tick(self):
        if not self._running:
            return

        data = self._source.read()
        if data is None:
            return

        self._frame_count += 1
        self._fps_frame_count += 1

        self._waveform.update_data(data)
        self._attitude.set_attitude(data.imu.roll, data.imu.pitch, data.imu.yaw)
        self._track_view.update_track(
            data.imu.yaw, data.encoder.speed, data.imu.gyro_z,
            data.motor.current, data.motor.duty, data.motor.temperature,
            data.imu.timestamp)

        self._csv_write(data)

        values = {
            "accel_x": data.imu.accel_x, "accel_y": data.imu.accel_y,
            "accel_z": data.imu.accel_z, "gyro_x": data.imu.gyro_x,
            "gyro_y": data.imu.gyro_y, "gyro_z": data.imu.gyro_z,
            "roll": data.imu.roll, "pitch": data.imu.pitch, "yaw": data.imu.yaw,
            "speed": data.encoder.speed, "current": data.motor.current,
            "duty": data.motor.duty,
        }
        for key, lbl in self._data_labels.items():
            if key in values:
                lbl.setText("%.2f" % values[key])

        now = time.perf_counter()
        if now - self._last_fps_update >= 1.0:
            fps = self._fps_frame_count / (now - self._last_fps_update)
            self._fps_label.setText("FPS: %.0f" % fps)
            self._frame_label.setText("Frames: %d" % self._frame_count)
            self._last_fps_update = now
            self._fps_frame_count = 0

    def _redraw_tick(self):
        if self._running:
            self._waveform.redraw()

    def _csv_write(self, data):
        if self._csv_writer is None:
            return
        self._csv_writer.writerow({
            "accel_x": data.imu.accel_x, "accel_y": data.imu.accel_y,
            "accel_z": data.imu.accel_z, "gyro_x": data.imu.gyro_x,
            "gyro_y": data.imu.gyro_y, "gyro_z": data.imu.gyro_z,
            "roll": data.imu.roll, "pitch": data.imu.pitch, "yaw": data.imu.yaw,
            "speed": data.encoder.speed, "position": data.encoder.position,
            "distance": data.encoder.distance,
            "current": data.motor.current, "voltage": data.motor.voltage,
            "duty": data.motor.duty, "temperature": data.motor.temperature,
            "timestamp": data.imu.timestamp,
        })

    def _toggle_pause(self, checked: bool):
        self._running = not checked
        self._pause_btn.setText("Resume" if checked else "Pause")

    def _init_recording(self):
        if self._record_path is None:
            return
        fieldnames = [
            "accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z",
            "roll", "pitch", "yaw", "speed", "position", "distance",
            "current", "voltage", "duty", "temperature", "timestamp",
        ]
        self._csv_file = open(self._record_path, "w", newline="", encoding="utf-8")
        self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=fieldnames)
        self._csv_writer.writeheader()
        self._record_label.setText("REC: %s" % os.path.basename(self._record_path))

    def closeEvent(self, event):
        self._running = False
        self._source.close()
        if self._csv_file:
            self._csv_file.close()
        event.accept()
