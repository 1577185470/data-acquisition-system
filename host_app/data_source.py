"""
数据源抽象层 - 支持 4 种数据获取模式。

  1. BuiltInSimulator - 内置模拟器 (零依赖, 开箱即用)
  2. TcpSource        - 连接 TCP 模拟器 (测试二进制协议链路)
  3. SerialSource     - 连接真实 STM32 USB-CDC (硬件模式)
  4. CsvReplaySource  - CSV 文件回放 (离线分析)

上层 host_app 只依赖这个抽象接口, 不需要关心数据来源。
"""
import sys
import os
import csv
import socket
import time
from abc import ABC, abstractmethod
from typing import Optional

sys.path.insert(0, "E:/AI/projects/data-acquisition-system")

from shared.protocol import (
    CombinedData, IMUData, EncoderData, MotorData,
    FrameParser, pack_ack,
)
from simulator.sensor_simulator import SensorSimulator


class DataSource(ABC):
    """数据源抽象基类"""

    @abstractmethod
    def open(self) -> bool:
        ...

    @abstractmethod
    def read(self) -> Optional[CombinedData]:
        ...

    @abstractmethod
    def close(self):
        ...

    @property
    @abstractmethod
    def name(self) -> str:
        ...


class BuiltInSimulator(DataSource):
    """内置模拟器 - 直接调用 SensorSimulator, 零网络依赖"""

    def __init__(self, rate: float = 100.0, profile: str = "oval"):
        self._sim = SensorSimulator(profile=profile)
        self._rate = rate
        self._interval = 1.0 / rate
        self._last_time = 0.0

    @property
    def name(self) -> str:
        return "内置模拟器 (%d Hz)" % int(self._rate)

    def open(self) -> bool:
        self._sim.reset()
        self._last_time = time.perf_counter()
        return True

    def read(self) -> Optional[CombinedData]:
        now = time.perf_counter()
        if now - self._last_time < self._interval:
            return None
        self._last_time = now
        return self._sim.generate_combined()

    def close(self):
        pass


class TcpSource(DataSource):
    """TCP 数据源 - 连接外部模拟器进程"""

    def __init__(self, host: str = "127.0.0.1", port: int = 9999):
        self._host = host
        self._port = port
        self._sock: Optional[socket.socket] = None
        self._parser = FrameParser()
        self._connected = False

    @property
    def name(self) -> str:
        return "TCP %s:%d" % (self._host, self._port)

    def open(self) -> bool:
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._sock.settimeout(3.0)
            self._sock.connect((self._host, self._port))
            self._sock.settimeout(0.01)
            self._connected = True
            return True
        except (ConnectionRefusedError, socket.timeout) as e:
            print("[TcpSource] 连接失败: %s" % str(e))
            return False

    def read(self) -> Optional[CombinedData]:
        if not self._connected or self._sock is None:
            return None
        try:
            raw = self._sock.recv(8192)
            if not raw:
                self._connected = False
                return None
            frames = self._parser.feed(raw)
            for f in frames:
                result = self._parser.decode_combined(f)
                if result is not None:
                    if f.seq_id % 100 == 0:
                        try:
                            self._sock.sendall(pack_ack(f.seq_id))
                        except Exception:
                            pass
                    return result
        except (socket.timeout, BlockingIOError):
            pass
        except (ConnectionResetError, BrokenPipeError, OSError):
            self._connected = False
        return None

    def close(self):
        if self._sock:
            self._sock.close()
            self._sock = None
            self._connected = False

    @property
    def stats(self):
        return {
            "total_frames": self._parser.total_frames,
            "errors": self._parser.error_count,
            "last_seq": self._parser.last_valid_seq,
        }


class SerialSource(DataSource):
    """串口数据源 - 连接真实 STM32 USB-CDC (需 pyserial)"""

    def __init__(self, port: str = "COM3", baudrate: int = 12000000):
        self._port_name = port
        self._baudrate = baudrate
        self._ser = None
        self._parser = FrameParser()

    @property
    def name(self) -> str:
        return "串口 %s" % self._port_name

    def open(self) -> bool:
        try:
            import serial
            self._ser = serial.Serial(self._port_name, self._baudrate, timeout=0.01)
            return True
        except ImportError:
            print("[SerialSource] pyserial 未安装: pip install pyserial")
            return False
        except Exception as e:
            print("[SerialSource] 打开失败: %s" % str(e))
            return False

    def read(self) -> Optional[CombinedData]:
        if self._ser is None:
            return None
        try:
            raw = self._ser.read(8192)
            if raw:
                frames = self._parser.feed(raw)
                for f in frames:
                    result = self._parser.decode_combined(f)
                    if result is not None:
                        return result
        except Exception:
            pass
        return None

    def close(self):
        if self._ser:
            self._ser.close()
            self._ser = None


class CsvReplaySource(DataSource):
    """CSV 回放数据源 - 从文件读取历史数据"""

    CSV_FIELDS = [
        "accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z",
        "roll", "pitch", "yaw", "speed", "position", "distance",
        "current", "voltage", "duty", "temperature", "timestamp",
    ]

    def __init__(self, filepath: str, rate: float = 100.0):
        self._filepath = filepath
        self._rate = rate
        self._interval = 1.0 / rate
        self._rows = []
        self._index = 0
        self._last_time = 0.0

    @property
    def name(self) -> str:
        return "回放: %s" % os.path.basename(self._filepath)

    def open(self) -> bool:
        if not os.path.exists(self._filepath):
            print("[CsvReplay] 文件不存在: %s" % self._filepath)
            return False
        self._rows = []
        with open(self._filepath, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            for row in reader:
                cd = CombinedData(
                    imu=IMUData(
                        accel_x=float(row["accel_x"]), accel_y=float(row["accel_y"]),
                        accel_z=float(row["accel_z"]), gyro_x=float(row["gyro_x"]),
                        gyro_y=float(row["gyro_y"]), gyro_z=float(row["gyro_z"]),
                        roll=float(row["roll"]), pitch=float(row["pitch"]),
                        yaw=float(row["yaw"]), timestamp=float(row["timestamp"]),
                    ),
                    encoder=EncoderData(
                        speed=float(row["speed"]), position=float(row["position"]),
                        distance=float(row["distance"]), timestamp=float(row["timestamp"]),
                    ),
                    motor=MotorData(
                        current=float(row["current"]), voltage=float(row["voltage"]),
                        duty=float(row["duty"]), temperature=float(row["temperature"]),
                        timestamp=float(row["timestamp"]),
                    ),
                )
                self._rows.append(cd)
        self._index = 0
        self._last_time = time.perf_counter()
        print("[CsvReplay] 已加载 %d 帧数据" % len(self._rows))
        return True

    def read(self) -> Optional[CombinedData]:
        if self._index >= len(self._rows):
            return None
        now = time.perf_counter()
        if now - self._last_time < self._interval:
            return None
        self._last_time = now
        data = self._rows[self._index]
        self._index = (self._index + 1) % len(self._rows)
        return data

    def close(self):
        self._rows.clear()
        self._index = 0
