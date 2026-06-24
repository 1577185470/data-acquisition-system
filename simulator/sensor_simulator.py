"""
传感器数据模拟器 - 三套运动模式, 可切换。

模式:
  oval    - 椭圆绕圈 (平滑正弦转向, 典型智能车赛道)
  figure8 - 八字漂移 (周期性左右交替, 数据波动大)
  sprint  - 冲刺赛道 (长直道+急弯+加速爆发, 数据最激烈)

调用:
  sim = SensorSimulator(profile="figure8")
  cd = sim.generate_combined()
"""
import math
import time
import random
from shared.protocol import IMUData, EncoderData, MotorData, CombinedData

PROFILES = ("oval", "figure8", "sprint")


class SensorSimulator:
    """多传感器数据模拟器 - 支持多种赛道运动模式"""

    def __init__(self, profile: str = "oval"):
        if profile not in PROFILES:
            raise ValueError("Unknown profile: %s (choose %s)" % (profile, PROFILES))
        self._profile = profile
        self._t0 = time.time()
        self._phase = 0.0

    def elapsed(self) -> float:
        return time.time() - self._t0

    def reset(self):
        self._t0 = time.time()
        self._phase = 0.0

    def _add_noise(self, val: float, scale: float = 0.02) -> float:
        return val + random.gauss(0, scale * abs(val) + 0.001)

    # ================================================================
    # Oval: 椭圆绕圈 (原版, 平滑转弯)
    # ================================================================
    def _oval_turn(self) -> float:
        return math.sin(self._phase * 0.5)

    def _oval_speed(self) -> float:
        return abs(1.5 + 0.5 * math.cos(self._phase * 0.3) + random.gauss(0, 0.05))

    def _oval_pitch(self) -> float:
        return 1.5 * math.sin(self._phase * 0.2)

    # ================================================================
    # Figure8: 八字漂移 (低频+高频叠加, 大幅左右摆动)
    # ================================================================
    def _figure8_turn(self) -> float:
        return (0.7 * math.sin(self._phase * 1.0) +
                0.3 * math.sin(self._phase * 2.5))

    def _figure8_speed(self) -> float:
        return abs(2.5 - 2.0 * abs(self._figure8_turn()) + random.gauss(0, 0.08))

    def _figure8_pitch(self) -> float:
        return 3.0 * math.sin(self._phase * 0.8)

    # ================================================================
    # Sprint: 冲刺赛道 (长直道+急弯+加速爆发)
    # ================================================================
    def _sprint_turn(self) -> float:
        base = math.sin(self._phase * 0.3)
        sharp = math.tanh(math.sin(self._phase * 0.7) * 3.0)
        return 0.3 * base + 0.7 * sharp

    def _sprint_speed(self) -> float:
        turn_abs = abs(self._sprint_turn())
        if turn_abs < 0.3:
            burst = 1.0 if math.sin(self._phase * 1.5) > 0.7 else 0.0
            speed = 1.5 + 1.5 * (1.0 - turn_abs) + burst * 0.5
        else:
            speed = 1.0 - 0.5 * turn_abs
        return abs(speed + random.gauss(0, 0.06))

    def _sprint_pitch(self) -> float:
        return 5.0 * abs(self._sprint_turn()) * math.sin(self._phase * 1.5)

    # ================================================================
    # 统一接口
    # ================================================================
    def generate_imu(self) -> IMUData:
        t = self.elapsed()
        self._phase += 0.01

        if self._profile == "figure8":
            turn, pitch = self._figure8_turn(), self._figure8_pitch()
        elif self._profile == "sprint":
            turn, pitch = self._sprint_turn(), self._sprint_pitch()
        else:
            turn, pitch = self._oval_turn(), self._oval_pitch()

        return IMUData(
            accel_x=self._add_noise(0.3 * math.cos(self._phase * 0.3) + 0.5),
            accel_y=self._add_noise(turn * 2.5),
            accel_z=self._add_noise(9.81 + pitch * 0.3),
            gyro_x=self._add_noise(pitch * 5.0),
            gyro_y=self._add_noise(0.01),
            gyro_z=self._add_noise(turn * 40.0),
            roll=self._add_noise(turn * 4.0),
            pitch=self._add_noise(pitch),
            yaw=self._add_noise(self._phase * 15.0 % 360.0),
            timestamp=t,
        )

    def generate_encoder(self) -> EncoderData:
        t = self.elapsed()
        if self._profile == "figure8":
            speed = self._figure8_speed()
        elif self._profile == "sprint":
            speed = self._sprint_speed()
        else:
            speed = self._oval_speed()
        return EncoderData(
            speed=self._add_noise(speed, 0.01),
            position=self._add_noise(self._phase * 2.0),
            distance=self._add_noise(self._phase * 2.0 * 0.05),
            timestamp=t,
        )

    def generate_motor(self) -> MotorData:
        t = self.elapsed()
        if self._profile == "figure8":
            turn = abs(self._figure8_turn())
            speed = self._figure8_speed()
        elif self._profile == "sprint":
            turn = abs(self._sprint_turn())
            speed = self._sprint_speed()
        else:
            turn = abs(self._oval_turn())
            speed = self._oval_speed()

        load = 1.0 + 0.7 * turn
        return MotorData(
            current=self._add_noise(0.8 * load + random.gauss(0, 0.03)),
            voltage=self._add_noise(11.8),
            duty=self._add_noise(min(0.95, 0.3 + 0.5 * (speed / 3.0))),
            temperature=self._add_noise(35.0 + 15.0 * load),
            timestamp=t,
        )

    def generate_combined(self) -> CombinedData:
        return CombinedData(
            imu=self.generate_imu(),
            encoder=self.generate_encoder(),
            motor=self.generate_motor(),
        )
