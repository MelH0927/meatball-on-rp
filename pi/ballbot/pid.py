"""與 Arduino PID_v1 (v1.2.1) 在 James 用法下等價的 PID。

James 的用法：DIRECT、P_ON_E、SetSampleTime(10)、輸出限制 ±255。
PID_v1 的特性照抄：
  - derivative on measurement（對量測值微分）
  - 積分項（outputSum）與輸出都夾在限制內（anti-windup）
  - ki = Ki * dt、kd = Kd / dt
差別：每次呼叫 compute() 就算一次（呼叫端負責固定週期），不自己看時間。
"""


class PID:
    def __init__(self, kp, ki, kd, dt, out_min, out_max):
        self.dt = dt
        self.out_min = out_min
        self.out_max = out_max
        self._kp = self._ki = self._kd = 0.0
        self.set_tunings(kp, ki, kd)
        self._output_sum = 0.0
        self._last_input = 0.0

    def set_tunings(self, kp, ki, kd):
        if kp < 0 or ki < 0 or kd < 0:   # 與 PID_v1::SetTunings 相同
            return False
        self._kp = kp
        self._ki = ki * self.dt
        self._kd = kd / self.dt
        return True

    def _clamp(self, v):
        return self.out_max if v > self.out_max else (self.out_min if v < self.out_min else v)

    def reset(self, current_input, output=0.0):
        """對應 PID_v1::Initialize()"""
        self._output_sum = self._clamp(output)
        self._last_input = current_input

    def compute(self, setpoint, current_input):
        error = setpoint - current_input
        d_input = current_input - self._last_input
        self._output_sum = self._clamp(self._output_sum + self._ki * error)
        out = self._kp * error              # 運算順序刻意跟 PID_v1 一樣
        out += self._output_sum - self._kd * d_input
        out = self._clamp(out)
        self._last_input = current_input
        return out
