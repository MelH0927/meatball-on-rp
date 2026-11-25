"""平衡控制（外環）—— James Robot004.ino loop() 中「不屬於單一輪子」的部分，逐行移植。

step() 每 10 ms 呼叫一次，輸入 IMU 角度 + 遙控狀態，輸出三輪目標轉速。
三輪的速度 PID（James PID1~3）在 STM32 上跑，不在這裡。

除了「停用時清平衡 PID」（可關），其餘邏輯與原版一致，包括原版的小怪癖：
  - rotVel 在原版是在算完 Setpoint3「之後」才更新，所以旋轉指令晚一個 tick 生效
  - rotVel 只在 motorEnable == 1 時更新
"""
from dataclasses import dataclass

from . import config as C
from .pid import PID

# 原版沒有：馬達停用時，平衡 PID 的積分（Ki=150）會一直累積，
# 一開馬達就是飽和的輸出 → 暴衝。True = 停用期間持續清零
RESET_BALANCE_PID_WHILE_DISABLED = True


def motion_filter(new_value, filtered, k=20):
    """James 的 filter(prevValue, currentValue, filter)。
    原版呼叫方式是 filter(新值, 舊的濾波值, 20)，參數名稱取反了，
    實際效果 = (新值 + 舊值*20) / 21，也就是一階低通、新值權重 1/21。"""
    return (new_value + filtered * k) / (k + 1)


@dataclass
class ControlOutput:
    setpoints: tuple          # (左輪, 右輪, 後輪) 目標轉速，counts/10ms —— James Setpoint1/2/3
    motor_enable: int         # James motorEnable
    pitch: float
    roll: float
    sp_x: float               # James Setpoint4
    sp_y: float               # James Setpoint5
    vel_x: int                # James velX（= Output4 截斷）
    vel_y: int                # James velY（= Output5 截斷）


class BalanceController:
    def __init__(self):
        dt, lim = C.LOOP_PERIOD_S, C.BAL_OUT_LIMIT
        self.pid_x = PID(C.BAL_X_KP, C.BAL_X_KI, C.BAL_X_KD, dt, -lim, lim)   # James PID4
        self.pid_y = PID(C.BAL_Y_KP, C.BAL_Y_KI, C.BAL_Y_KD, dt, -lim, lim)   # James PID5
        self.pid_x.reset(0.0)
        self.pid_y.reset(0.0)
        self.motor_enable = 0
        self.pot1_filtered = 0.0
        self.pot2_filtered = 0.0
        self.rot_vel = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.reset_while_disabled = RESET_BALANCE_PID_WHILE_DISABLED

    def force_disable(self):
        """安全機制觸發時呼叫；需要再按一次 enable 才會恢復"""
        self.motor_enable = 0

    def step(self, imu_reading, remote):
        # ** READ IMU DATA **（沒有新資料就沿用上一筆，跟原版一樣）
        if imu_reading is not None:
            self.pitch, self.roll = imu_reading

        # read remote buttons for motor enable
        if remote.but2 == 0:
            self.motor_enable = 0
        elif remote.but1 == 0:
            self.motor_enable = 1

        # 機身 trim（原版：analogRead 兩顆可變電阻）
        trim1 = remote.trim1_deg
        trim2 = remote.trim2_deg

        # remote joystick scaling to degrees
        pot1_scaled = remote.pot1 / 500
        pot2_scaled = remote.pot2 / 500 if remote.but1 == 1 else 0.0

        self.pot1_filtered = motion_filter(pot1_scaled, self.pot1_filtered)
        self.pot2_filtered = motion_filter(pot2_scaled, self.pot2_filtered)

        if self.reset_while_disabled and self.motor_enable == 0:
            self.pid_x.reset(-self.pitch)
            self.pid_y.reset(self.roll)

        # PID4：balancing X - sideways（IMU pitch）
        input4 = -self.pitch
        sp4 = trim1 + self.pot2_filtered
        out4 = self.pid_x.compute(sp4, input4)

        # PID5：balancing Y - front/back（IMU roll）
        input5 = self.roll
        sp5 = trim2 + self.pot1_filtered
        out5 = self.pid_y.compute(sp5, input5)

        vel_y = int(out5)      # C 的 double → int：往 0 截斷，Python int() 相同
        vel_x = int(out4)

        # 混輪（三輪的目標轉速）
        sp1 = vel_y - vel_x                    # wheel 0 - 左
        sp2 = vel_y + vel_x                    # wheel 1 - 右
        sp3 = (vel_x / 1.5) - self.rot_vel     # wheel 2 - 後

        # rotation axis —— 原版放在 motorEnable 區塊、算完 Setpoint3 之後
        if self.motor_enable == 1:
            self.rot_vel = remote.pot2 / 20 if remote.but1 == 0 else 0.0

        return ControlOutput((sp1, sp2, sp3), self.motor_enable, self.pitch, self.roll,
                             sp4, sp5, vel_x, vel_y)
