// 與 Arduino PID_v1 (Brett Beauregard v1.2.1) 在 James 用法下數學上等價的 PID：
//   - DIRECT、P_ON_E（proportional on error）
//   - derivative on measurement（對量測值微分，不是對 error）
//   - 積分項與輸出都夾在 [outMin, outMax]
//   - SampleTime 固定 10 ms → ki = Ki*dt, kd = Kd/dt
// 差別：不自己看 millis()，由呼叫端保證每個控制週期呼叫一次 compute()；
//       另外多一個 reset()，讓 enable/watchdog 時可以把積分清掉。
#pragma once

class WheelPID {
 public:
  WheelPID(double Kp, double Ki, double Kd, double dt_s, double outMin, double outMax)
      : dt(dt_s), outMin(outMin), outMax(outMax) {
    setTunings(Kp, Ki, Kd);
  }

  // 與 PID_v1::SetTunings 相同：任何一個是負數就整組忽略，回傳 false
  bool setTunings(double Kp, double Ki, double Kd) {
    if (Kp < 0 || Ki < 0 || Kd < 0) return false;
    kp = Kp;
    ki = Ki * dt;
    kd = Kd / dt;
    return true;
  }

  // 對應 PID_v1::Initialize()（SetMode MANUAL -> AUTOMATIC 時會呼叫）
  void reset(double input, double output = 0) {
    outputSum = clamp(output);
    lastInput = input;
  }

  double compute(double setpoint, double input) {
    double error = setpoint - input;
    double dInput = input - lastInput;
    outputSum = clamp(outputSum + ki * error);
    double out = kp * error;                 // 運算順序刻意跟 PID_v1 一樣
    out += outputSum - kd * dInput;
    out = clamp(out);
    lastInput = input;
    return out;
  }

 private:
  double clamp(double v) const { return v > outMax ? outMax : (v < outMin ? outMin : v); }
  double dt, outMin, outMax;
  double kp = 0, ki = 0, kd = 0;
  double outputSum = 0, lastInput = 0;
};
