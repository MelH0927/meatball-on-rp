"""IMU 介面。

James 用 SparkFun BNO086，晶片內建姿態融合，直接讀 rotation vector 換成 pitch/roll（度）。
你們的 IMU 不一樣，所以這裡把 IMU 抽象成一個 read() → (pitch_deg, roll_deg)：
  - 回傳的 pitch/roll 必須符合 James 的定義（見 config.py 的說明），
    軸向/正負號的對應由 apply_axis_mapping() 統一處理。
  - 沒有新資料時回傳 None，主迴圈會沿用上一筆（James 原版也是這樣）。

要加你們的 IMU：
  1. 寫一個 class，實作 read_raw() → (pitch_deg, roll_deg) 或 None
  2. 在 make_imu() 加一行
  3. 如果 IMU 只吐原始 accel/gyro（沒有內建融合），可以直接用下面的 ComplementaryFilter
"""
import math

from . import config as C


def apply_axis_mapping(pitch, roll):
    if C.IMU_SWAP_PITCH_ROLL:
        pitch, roll = roll, pitch
    return pitch * C.IMU_PITCH_SIGN, roll * C.IMU_ROLL_SIGN


class IMUBase:
    def read_raw(self):
        raise NotImplementedError

    def read(self):
        r = self.read_raw()
        if r is None:
            return None
        return apply_axis_mapping(*r)


class FakeIMU(IMUBase):
    """永遠回傳水平。不接 IMU 時用來測：遙控 → 平衡 PID → 混輪 → 三輪方向對不對。"""

    def __init__(self):
        self.pitch = 0.0
        self.roll = 0.0

    def read_raw(self):
        return self.pitch, self.roll


class ComplementaryFilter:
    """給「只有原始 accel/gyro」的 IMU 用的簡單融合。

    angle = alpha * (angle + gyro_rate * dt) + (1 - alpha) * accel_angle
    alpha 越大越信任 gyro（反應快但會飄），越小越信任 accel（不飄但會被震動干擾）。
    """

    def __init__(self, alpha=0.98):
        self.alpha = alpha
        self.pitch = None
        self.roll = None

    def update(self, ax, ay, az, gx_dps, gy_dps, dt):
        acc_roll = math.degrees(math.atan2(ay, az))
        acc_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
        if self.pitch is None:            # 第一筆直接用 accel
            self.pitch, self.roll = acc_pitch, acc_roll
        else:
            a = self.alpha
            self.roll = a * (self.roll + gx_dps * dt) + (1 - a) * acc_roll
            self.pitch = a * (self.pitch + gy_dps * dt) + (1 - a) * acc_pitch
        return self.pitch, self.roll


class MPU6050IMU(IMUBase):
    """範例實作：MPU-6050（I2C）+ ComplementaryFilter。

    如果你們不是用 MPU-6050，把這個 class 當模板改暫存器即可。
    需要：sudo apt install python3-smbus2（或 pip install smbus2），並在 raspi-config 開 I2C。
    """

    def __init__(self, bus=1, addr=0x68, dt=C.LOOP_PERIOD_S):
        from smbus2 import SMBus
        self.bus = SMBus(bus)
        self.addr = addr
        self.dt = dt
        self.bus.write_byte_data(addr, 0x6B, 0x00)   # PWR_MGMT_1：喚醒
        self.bus.write_byte_data(addr, 0x1A, 0x03)   # CONFIG：DLPF ~44 Hz
        self.bus.write_byte_data(addr, 0x1B, 0x00)   # GYRO_CONFIG：±250 dps
        self.bus.write_byte_data(addr, 0x1C, 0x00)   # ACCEL_CONFIG：±2 g
        self.filter = ComplementaryFilter(alpha=0.98)

    @staticmethod
    def _s16(hi, lo):
        v = (hi << 8) | lo
        return v - 65536 if v & 0x8000 else v

    def read_raw(self):
        d = self.bus.read_i2c_block_data(self.addr, 0x3B, 14)
        ax, ay, az = (self._s16(d[i], d[i + 1]) / 16384.0 for i in (0, 2, 4))
        gx, gy = (self._s16(d[i], d[i + 1]) / 131.0 for i in (8, 10))
        return self.filter.update(ax, ay, az, gx, gy, self.dt)


def make_imu():
    if C.IMU_TYPE == "fake":
        return FakeIMU()
    if C.IMU_TYPE == "mpu6050":
        return MPU6050IMU(C.IMU_I2C_BUS, C.IMU_I2C_ADDR)
    # if C.IMU_TYPE == "你們的型號":
    #     return YourIMU(...)
    raise ValueError(f"未知的 IMU_TYPE: {C.IMU_TYPE}")
