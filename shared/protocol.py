"""
二进制帧通信协议 — 硬件无关，可脱离 STM32 独立测试。

帧格式 (大端序):
| SOF(2B) | SeqID(4B) | Type(1B) | Length(2B) | Payload(NB) | CRC16(2B) |
| 0xA55A  | uint32    | msg_type | uint16     | data        | MODBUS CRC|

消息类型:
  0x01 IMU      — 加速度计 + 陀螺仪 + 姿态角 (44B)
  0x02 Encoder  — 速度 + 位置 + 里程 (16B)
  0x03 Motor    — 电流 + 电压 + 占空比 + 温度 (20B)
  0x10 Combined — 三传感器合一帧 (80B)，高速传输模式
  0xFF ACK      — 确认帧 (4B payload)
"""
import struct
from dataclasses import dataclass, field
from typing import Tuple, Optional, List

SOF = b'\xA5\x5A'
SOF_INT = 0xA55A
FRAME_HEADER_SIZE = 9  # SOF(2) + SeqID(4) + Type(1) + Length(2)
CRC_SIZE = 2
FRAME_OVERHEAD = FRAME_HEADER_SIZE + CRC_SIZE  # 11 bytes

MSG_IMU = 0x01
MSG_ENCODER = 0x02
MSG_MOTOR = 0x03
MSG_COMBINED = 0x10
MSG_ACK = 0xFF

_crc_table = None


def _make_crc_table():
    global _crc_table
    if _crc_table is not None:
        return
    _crc_table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
        _crc_table.append(crc)


def crc16(data: bytes) -> int:
    """CRC-16/MODBUS"""
    _make_crc_table()
    crc = 0xFFFF
    for b in data:
        idx = (crc ^ b) & 0xFF
        crc = (crc >> 8) ^ _crc_table[idx]
    return crc


@dataclass
class IMUData:
    """IMU 传感器数据 (10×float32 = 40B)"""
    accel_x: float = 0.0
    accel_y: float = 0.0
    accel_z: float = 0.0
    gyro_x: float = 0.0
    gyro_y: float = 0.0
    gyro_z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    timestamp: float = 0.0

    def pack(self) -> bytes:
        return struct.pack('>ffffffffff', self.accel_x, self.accel_y, self.accel_z,
                           self.gyro_x, self.gyro_y, self.gyro_z,
                           self.roll, self.pitch, self.yaw, self.timestamp)

    @classmethod
    def unpack(cls, data: bytes) -> 'IMUData':
        return cls(*struct.unpack('>ffffffffff', data[:40]))


@dataclass
class EncoderData:
    """编码器数据 (4×float32 = 16B)"""
    speed: float = 0.0
    position: float = 0.0
    distance: float = 0.0
    timestamp: float = 0.0

    def pack(self) -> bytes:
        return struct.pack('>ffff', self.speed, self.position, self.distance, self.timestamp)

    @classmethod
    def unpack(cls, data: bytes) -> 'EncoderData':
        return cls(*struct.unpack('>ffff', data[:16]))


@dataclass
class MotorData:
    """电机状态数据 (5×float32 = 20B)"""
    current: float = 0.0
    voltage: float = 0.0
    duty: float = 0.0
    temperature: float = 0.0
    timestamp: float = 0.0

    def pack(self) -> bytes:
        return struct.pack('>fffff', self.current, self.voltage, self.duty,
                           self.temperature, self.timestamp)

    @classmethod
    def unpack(cls, data: bytes) -> 'MotorData':
        return cls(*struct.unpack('>fffff', data[:20]))


@dataclass
class CombinedData:
    """复合传感器帧 (80B payload)"""
    imu: IMUData = field(default_factory=IMUData)
    encoder: EncoderData = field(default_factory=EncoderData)
    motor: MotorData = field(default_factory=MotorData)

    def pack(self) -> bytes:
        return self.imu.pack() + self.encoder.pack() + self.motor.pack()

    @classmethod
    def unpack(cls, data: bytes) -> 'CombinedData':
        return cls(
            imu=IMUData.unpack(data[0:40]),
            encoder=EncoderData.unpack(data[40:56]),
            motor=MotorData.unpack(data[56:76]),
        )


@dataclass
class Frame:
    """解析后的帧"""
    seq_id: int
    msg_type: int
    payload: bytes
    crc_ok: bool


def pack_frame(seq_id: int, msg_type: int, payload: bytes) -> bytes:
    """将数据打包为二进制帧"""
    header = struct.pack('>HIBH', SOF_INT, seq_id, msg_type, len(payload))
    body = header + payload
    crc = crc16(body)
    return body + struct.pack('<H', crc)


def pack_imu(seq_id: int, data: IMUData) -> bytes:
    return pack_frame(seq_id, MSG_IMU, data.pack())


def pack_encoder(seq_id: int, data: EncoderData) -> bytes:
    return pack_frame(seq_id, MSG_ENCODER, data.pack())


def pack_motor(seq_id: int, data: MotorData) -> bytes:
    return pack_frame(seq_id, MSG_MOTOR, data.pack())


def pack_combined(seq_id: int, data: CombinedData) -> bytes:
    return pack_frame(seq_id, MSG_COMBINED, data.pack())


def pack_ack(seq_id: int) -> bytes:
    return pack_frame(0, MSG_ACK, struct.pack('>I', seq_id))


class FrameParser:
    """流式帧解析器 — 处理粘包/断帧/错位恢复"""

    def __init__(self):
        self._buf = bytearray()
        self.last_valid_seq = -1
        self.error_count = 0
        self.total_frames = 0

    def feed(self, data: bytes) -> List[Frame]:
        """输入原始字节流，返回解析好的 Frame 列表"""
        self._buf.extend(data)
        frames = []

        while True:
            if len(self._buf) < FRAME_OVERHEAD:
                break

            pos = self._buf.find(b'\xA5\x5A')
            if pos == -1:
                self._buf.clear()
                break
            if pos > 0:
                del self._buf[:pos]

            if len(self._buf) < FRAME_OVERHEAD:
                break

            sof, seq_id, msg_type, payload_len = struct.unpack_from(
                '>HIBH', self._buf, 0)
            total_len = FRAME_HEADER_SIZE + payload_len + CRC_SIZE

            if payload_len > 2048:  # 异常长度，丢弃帧头重来
                del self._buf[:2]
                self.error_count += 1
                continue

            if len(self._buf) < total_len:
                break

            body = self._buf[:FRAME_HEADER_SIZE + payload_len]
            crc_received = struct.unpack_from(
                '<H', self._buf, FRAME_HEADER_SIZE + payload_len)[0]
            crc_calc = crc16(bytes(body))
            crc_ok = (crc_received == crc_calc)

            if crc_ok:
                self.last_valid_seq = seq_id
            else:
                self.error_count += 1

            self.total_frames += 1
            frames.append(Frame(
                seq_id=seq_id,
                msg_type=msg_type,
                payload=bytes(self._buf[FRAME_HEADER_SIZE:FRAME_HEADER_SIZE + payload_len]),
                crc_ok=crc_ok,
            ))

            del self._buf[:total_len]

        return frames

    def decode_imu(self, frame: Frame) -> Optional[IMUData]:
        if frame.msg_type == MSG_IMU and frame.crc_ok:
            return IMUData.unpack(frame.payload)
        return None

    def decode_encoder(self, frame: Frame) -> Optional[EncoderData]:
        if frame.msg_type == MSG_ENCODER and frame.crc_ok:
            return EncoderData.unpack(frame.payload)
        return None

    def decode_motor(self, frame: Frame) -> Optional[MotorData]:
        if frame.msg_type == MSG_MOTOR and frame.crc_ok:
            return MotorData.unpack(frame.payload)
        return None

    def decode_combined(self, frame: Frame) -> Optional[CombinedData]:
        if frame.msg_type == MSG_COMBINED and frame.crc_ok:
            return CombinedData.unpack(frame.payload)
        return None
