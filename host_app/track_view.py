"""
赛道仿真与轨迹追踪组件 (PyQtGraph 2D 俯视图)

功能:
  1. 赛道绘制 (椭圆环形赛道, 含内外边界)
  2. 小车实时位置标记 (三角形箭头, 朝向 = yaw)
  3. 历史轨迹尾迹 (渐变色, 最新的深色, 旧的淡出)
  4. 速度/参数实时对比面板 (当前值 vs 参考值 vs 偏差)

数据来源: CombinedData (imu.yaw = 朝向, encoder.speed = 速度)
位置解算: 航位推算法 (Dead Reckoning)
  dx = speed * cos(yaw_rad) * dt
  dy = speed * sin(yaw_rad) * dt
"""
import math
import numpy as np
from collections import deque
from typing import Optional, Tuple

try:
    import pyqtgraph as pg
    HAS_PYQTGRAPH = True
except ImportError:
    HAS_PYQTGRAPH = False

from PyQt5 import QtCore, QtWidgets, QtGui


TRACK_SCALE = 3.0       # 赛道缩放系数


class TrackView(QtWidgets.QWidget):
    """赛道仿真俯视图 + 参数对比面板"""

    def __init__(self, parent=None):
        super().__init__(parent)

        # 触发赛道生成 (首次调用时运行模拟器预计算)
        self._ensure_track_ready()

        # 航位推算状态 — 起点对齐赛道起点
        self._x = float(self._TRACK_START_X)
        self._y = float(self._TRACK_START_Y)
        self._last_ts = 0.0    # 上一帧时间戳 (dt 计算)
        self._initialized = False

        # 当前轨迹 (无限累积, 一整圈完成后归档到历史)
        self._trail_x = []
        self._trail_y = []

        # 历史轨迹 (所有已完成圈的数据全保留, 合并为一条曲线渲染)
        self._history_x = []
        self._history_y = []
        self._prev_yaw = 0.0

        if HAS_PYQTGRAPH:
            self._build_pyqtgraph()
        else:
            self._build_fallback()

    # ================================================================
    # 赛道几何 — 由模拟器运动模型预计算生成, 保证路径与赛道重合
    #
    # 原理:
    #   模拟器的 yaw 和 speed 是确定性的 (由 phase 驱动)。
    #   用同一套航位推算公式跑完一整圈, 轨迹就是赛道中心线。
    #   这样实时小车永远行驶在赛道上。
    #
    # 一圈定义: yaw 从 0 到 360 度
    #   模拟器中 yaw = phase * 15.0 → phase 需从 0 到 24.0
    #   每帧 phase += 0.01 → 一圈 = 2400 帧
    # ================================================================
    _TRACK_CENTER_X = None   # 延迟生成, 首次使用时计算
    _TRACK_CENTER_Y = None
    _TRACK_OUTER_X = None
    _TRACK_OUTER_Y = None
    _TRACK_INNER_X = None
    _TRACK_INNER_Y = None
    _TRACK_START_X = 0.0     # 起点 X (生成后覆盖)
    _TRACK_START_Y = 0.0     # 起点 Y

    @classmethod
    def _ensure_track_ready(cls):
        """触发赛道生成 (幂等 — 多次调用只执行一次)"""
        cls._generate_track()

    @classmethod
    def _generate_track(cls):
        """用模拟器的运动模型预计算赛道(仅首次调用时执行)"""
        if cls._TRACK_CENTER_X is not None:
            return  # 已生成, 直接复用

        from simulator.sensor_simulator import SensorSimulator
        sim = SensorSimulator()

        x, y = 0.0, 0.0
        last_ts = 0.0
        trail_x, trail_y = [], []

        for _ in range(2400):     # 2400 帧 = 一圈
            cd = sim.generate_combined()
            ts = cd.imu.timestamp
            if last_ts > 0:
                dt = ts - last_ts
                if 0 < dt < 1.0:
                    rad = math.radians(cd.imu.yaw)
                    x += cd.encoder.speed * math.cos(rad) * dt * TRACK_SCALE
                    y += cd.encoder.speed * math.sin(rad) * dt * TRACK_SCALE
                    trail_x.append(x)
                    trail_y.append(y)
            last_ts = ts

        if trail_x:
            trail_x.append(trail_x[0])
            trail_y.append(trail_y[0])

        arr_x = np.array(trail_x)
        arr_y = np.array(trail_y)

        cls._TRACK_CENTER_X = arr_x
        cls._TRACK_CENTER_Y = arr_y
        cls._TRACK_START_X = arr_x[0]
        cls._TRACK_START_Y = arr_y[0]

        cls._TRACK_OUTER_X, cls._TRACK_OUTER_Y = cls._compute_boundary(arr_x, arr_y, +1.0)
        cls._TRACK_INNER_X, cls._TRACK_INNER_Y = cls._compute_boundary(arr_x, arr_y, -1.0)

    @staticmethod
    def _compute_boundary(cx, cy, offset_m):
        """沿中心线法向量偏移生成边界 (滑动窗口法向量, 防止突变)"""
        n = len(cx)
        ox, oy = np.zeros(n), np.zeros(n)
        window = 5  # 平滑窗口

        for i in range(n):
            i_prev = max(0, i - window)
            i_next = min(n - 1, i + window)
            dx = cx[i_next] - cx[i_prev]
            dy = cy[i_next] - cy[i_prev]
            length = math.sqrt(dx**2 + dy**2) + 1e-9
            nx = -dy / length    # 左法向量 X
            ny = dx / length     # 左法向量 Y
            ox[i] = cx[i] + offset_m * nx
            oy[i] = cy[i] + offset_m * ny

        return ox, oy

    @classmethod
    def track_centerline(cls):
        """赛道中心线 — 由模拟器运动模型生成"""
        cls._generate_track()
        return cls._TRACK_CENTER_X, cls._TRACK_CENTER_Y

    @classmethod
    def track_boundary(cls, offset_m: float):
        """赛道边界 — +1.0=外环, -1.0=内环"""
        cls._generate_track()
        if offset_m > 0:
            return cls._TRACK_OUTER_X, cls._TRACK_OUTER_Y
        return cls._TRACK_INNER_X, cls._TRACK_INNER_Y

    # ================================================================
    # pyqtgraph 模式
    # ================================================================
    def _build_pyqtgraph(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # ---- 绘图区域 ----
        self._plot = pg.PlotItem()
        self._plot.setTitle("赛道仿真 (俯视图)", color="#EEE", size="13pt")
        self._plot.setLabel("left", "Y", units="m")
        self._plot.setLabel("bottom", "X", units="m")
        self._plot.showGrid(x=True, y=True, alpha=0.10)
        self._plot.setAspectLocked(True)          # X/Y 等比例

        # 赛道中心线 (由模拟器运动模型生成, 灰色虚线)
        tx, ty = self.track_centerline()

        # 根据赛道实际范围自适应视图
        margin = 3.0
        self._plot.setXRange(
            float(np.min(tx)) - margin, float(np.max(tx)) + margin)
        self._plot.setYRange(
            float(np.min(ty)) - margin, float(np.max(ty)) + margin)
        self._track_line = self._plot.plot(
            tx, ty, pen=pg.mkPen(color="#555555", width=1.5,
                                  style=QtCore.Qt.DashLine))

        # 赛道内外边界 (2m 宽赛道, 半宽 1m)
        ox, oy = self.track_boundary(+1.0)
        self._outer_bound = self._plot.plot(
            ox, oy, pen=pg.mkPen(color="#444444", width=0.8))
        ix, iy = self.track_boundary(-1.0)
        self._inner_bound = self._plot.plot(
            ix, iy, pen=pg.mkPen(color="#444444", width=0.8))

        # 历史轨迹 (半透明暗橙 — 所有已完成圈)
        self._history_curve = self._plot.plot(
            [], [], pen=pg.mkPen(color="#FF8C0050", width=1.5))

        # 当前轨迹 (亮橙实线 — 当前这一圈)
        self._trail_curve = self._plot.plot(
            [], [], pen=pg.mkPen(color="#FF8C00", width=2.8), name="Live")

        # 图例
        self._plot.addLegend(offset=(5, 5), brush="#1A1A2ECC")

        # 起点标记 (红色圆点, 对齐赛道实际起点)
        self._start_marker = self._plot.plot(
            [self._TRACK_START_X], [self._TRACK_START_Y], pen=None, symbol='o',
            symbolPen=pg.mkPen(color="#FF6B6B", width=2),
            symbolBrush="#FF6B6B", symbolSize=10)

        # 小车位置标记 (黄色三角形)
        self._car_marker = self._plot.plot(
            [self._x], [self._y], pen=None, symbol='t1',
            symbolPen=pg.mkPen(color="#FFE66D", width=2),
            symbolBrush="#FFE66D", symbolSize=18)

        # 朝向指示线 (从小车向前延伸)
        self._heading_line = self._plot.plot(
            [self._x, self._x], [self._y, self._y],
            pen=pg.mkPen(color="#FFE66D", width=3))

        self._gv = pg.GraphicsLayoutWidget()
        self._gv.setBackground("#1A1A2E")
        self._gv.addItem(self._plot, row=0, col=0)
        layout.addWidget(self._gv, stretch=3)

        # ---- 参数对比面板 (底部横排6组) ----
        panel = QtWidgets.QWidget()
        panel.setStyleSheet("background: #0D0D1A;")
        panel_layout = QtWidgets.QHBoxLayout(panel)
        panel_layout.setContentsMargins(4, 2, 4, 2)

        self._param_labels: dict = {}
        params = [
            ("speed",   "车速",     "m/s",   "1.50"),
            ("yaw",     "朝向",     "deg",   "--"),
            ("gyro_z",  "横摆角速度", "deg/s", "0"),
            ("current", "电机电流",  "A",     "0.80"),
            ("duty",    "占空比",    "%",     "55"),
            ("temp",    "温度",      "C",     "45"),
        ]
        for key, label, unit, ref in params:
            row_w = QtWidgets.QWidget()
            row_l = QtWidgets.QHBoxLayout(row_w)
            row_l.setContentsMargins(0, 0, 0, 0)

            name_lbl = QtWidgets.QLabel("%s:" % label)
            name_lbl.setStyleSheet("color: #888; font-size: 10px;")
            name_lbl.setFixedWidth(55)

            val_lbl = QtWidgets.QLabel("--")
            val_lbl.setStyleSheet(
                "color: #00FF88; font-family: monospace; "
                "font-size: 13px; font-weight: bold;")
            val_lbl.setFixedWidth(55)
            val_lbl.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)

            ref_lbl = QtWidgets.QLabel("ref:%s" % ref)
            ref_lbl.setStyleSheet("color: #666; font-size: 9px;")
            ref_lbl.setFixedWidth(55)

            unit_lbl = QtWidgets.QLabel(unit)
            unit_lbl.setStyleSheet("color: #555; font-size: 9px;")
            unit_lbl.setFixedWidth(25)

            row_l.addWidget(name_lbl)
            row_l.addWidget(val_lbl)
            row_l.addWidget(ref_lbl)
            row_l.addWidget(unit_lbl)

            self._param_labels[key] = (val_lbl, ref_lbl, ref)
            panel_layout.addWidget(row_w)

        # 清除历史轨迹按钮
        clear_btn = QtWidgets.QPushButton("Clear")
        clear_btn.setFixedWidth(55)
        clear_btn.setStyleSheet(
            "QPushButton { color: #FF6B6B; background: #1A1A2E; "
            "border: 1px solid #FF6B6B; border-radius: 3px; padding: 3px; "
            "font-size: 10px; }"
            "QPushButton:hover { background: #FF6B6B; color: white; }")
        clear_btn.clicked.connect(self.clear_history)
        panel_layout.addWidget(clear_btn)

        layout.addWidget(panel)

    # ================================================================
    # 降级模式
    # ================================================================
    def _build_fallback(self):
        layout = QtWidgets.QVBoxLayout(self)
        lbl = QtWidgets.QLabel("Track View\nRequires pyqtgraph")
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet("color: #888; font-size: 13px;")
        layout.addWidget(lbl)

    # ================================================================
    # 核心: 航位推算法 (Dead Reckoning) 更新小车位置
    # ================================================================
    def update_track(self, yaw_deg: float, speed: float, gyro_z: float,
                     current: float, duty: float, temperature: float,
                     timestamp: float):
        """每帧调用: 由朝向+速度计算位置, 更新赛道图+参数面板"""

        # ---- 步骤1: 位置解算 ----
        if self._initialized:
            dt = timestamp - self._last_ts
            if 0 < dt < 1.0:             # dt 合理性保护 (防止跳帧)
                rad = math.radians(yaw_deg)
                self._x += speed * math.cos(rad) * dt * TRACK_SCALE
                self._y += speed * math.sin(rad) * dt * TRACK_SCALE
        else:
            self._initialized = True

        self._last_ts = timestamp

        # ---- 步骤2: 跨圈检测 ----
        # yaw 从 >300 跳到 <60 → 完成一整圈 → 归档当前轨迹到历史(无限保留)
        if self._initialized and self._prev_yaw > 300 and yaw_deg < 60:
            if len(self._trail_x) > 10:
                self._history_x.extend(self._trail_x)
                self._history_y.extend(self._trail_y)
            self._trail_x.clear()
            self._trail_y.clear()
        self._prev_yaw = yaw_deg

        # ---- 步骤3: 轨迹记录 ----
        self._trail_x.append(self._x)
        self._trail_y.append(self._y)

        # ---- 步骤4: 更新图形 ----
        if HAS_PYQTGRAPH and hasattr(self, "_car_marker"):
            self._car_marker.setData([self._x], [self._y])

            # 朝向箭头
            rad = math.radians(yaw_deg)
            ax = self._x + 1.5 * math.cos(rad)
            ay = self._y + 1.5 * math.sin(rad)
            self._heading_line.setData([self._x, ax], [self._y, ay])

            # 当前轨迹
            if len(self._trail_x) >= 2:
                self._trail_curve.setData(self._trail_x, self._trail_y)

            # 历史轨迹 (所有已完成圈合并)
            if self._history_x:
                self._history_curve.setData(self._history_x, self._history_y)

        # ---- 步骤4: 参数对比面板 ----
        if hasattr(self, "_param_labels"):
            updates = {
                "speed":   "%.2f"  % speed,
                "yaw":     "%.1f"  % yaw_deg,
                "gyro_z":  "%.1f"  % gyro_z,
                "current": "%.2f"  % current,
                "duty":    "%.0f"  % (duty * 100),
                "temp":    "%.1f"  % temperature,
            }
            for key, (val_lbl, ref_lbl, ref_val) in self._param_labels.items():
                if key in updates:
                    val_lbl.setText(updates[key])
                    # 与参考值比较, 偏差超阈值变色
                    try:
                        cur = float(updates[key])
                        ref = float(ref_val)
                        if ref != 0 and key != "yaw":
                            dev = abs(cur - ref) / abs(ref)
                            if dev > 0.3:
                                color = "#FF6B6B"     # 红色警告 >30%
                            elif dev > 0.15:
                                color = "#FFE66D"     # 黄色注意 >15%
                            else:
                                color = "#00FF88"     # 绿色正常
                            val_lbl.setStyleSheet(
                                "color: %s; font-family: monospace; "
                                "font-size: 13px; font-weight: bold;" % color)
                    except (ValueError, ZeroDivisionError):
                        pass

    def clear_history(self):
        """清除全部历史轨迹 (当前圈+已完成圈)"""
        self._trail_x.clear()
        self._trail_y.clear()
        self._history_x.clear()
        self._history_y.clear()
        # 重置位置到起点
        self._x = float(self._TRACK_START_X)
        self._y = float(self._TRACK_START_Y)
        self._initialized = False

    def reset(self):
        """重置轨迹和位置 (切换数据源时调用)"""
        self._x = float(self._TRACK_START_X)
        self._y = float(self._TRACK_START_Y)
        self._last_ts = 0.0
        self._initialized = False
        self._prev_yaw = 0.0
        self._trail_x.clear()
        self._trail_y.clear()
        self._history_x.clear()
        self._history_y.clear()
