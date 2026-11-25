"""遙控輸入。

James 用另一顆 ESP32 + 搖桿，透過 ESP-NOW 送 (pot1, pot2, but1, but2)。
這裡改成在 Pi 上直接讀，但輸出維持 James 的語意，讓 controller.py 可以照抄原版邏輯：
  pot1, pot2 : 搖桿值，已扣中心、已套 ±50 dead-band（James OnDataRecv 的處理）
  but1, but2 : 1 = 放開、0 = 按下（James 的按鈕是 INPUT_PULLUP）
      but2 按下 → 關馬達；but1 按下 → 開馬達，且按住時 pot2 改成控制旋轉
  trim1_deg, trim2_deg : 取代 James 機身上的兩顆 trim 可變電阻
"""
import sys
import threading
from dataclasses import dataclass

from . import config as C


@dataclass
class RemoteState:
    pot1: int = 0
    pot2: int = 0
    but1: int = 1
    but2: int = 1
    trim1_deg: float = C.TRIM1_DEG
    trim2_deg: float = C.TRIM2_DEG
    quit: bool = False


def deadband(v):
    """James OnDataRecv 裡的 dead-band，逐字照抄"""
    if v > C.STICK_DEADBAND:
        return v - C.STICK_DEADBAND
    if v < -C.STICK_DEADBAND:
        return v + C.STICK_DEADBAND
    return 0


def _clamp_stick(v):
    return max(-C.STICK_FULL_SCALE, min(C.STICK_FULL_SCALE, v))


class NullRemote:
    """什麼都不做（測試用）"""

    def __init__(self):
        self.state = RemoteState()

    def read(self):
        return self.state

    def close(self):
        pass


class KeyboardRemote:
    """從 SSH 終端機用鍵盤控制。

      e        : 開馬達（模擬按一下 but1）
      空白 / x : 關馬達（模擬按一下 but2）
      w / s    : 前後搖桿 +/-（pot1）
      a / d    : 側向搖桿 -/+（pot2）
      c        : 搖桿回中
      r        : 切換旋轉模式（模擬按住 but1；此時 a/d 控制旋轉）
      i / k    : 前後 trim +/-（trim2）
      j / l    : 側向 trim -/+（trim1）
      q        : 結束程式
    注意：鍵盤的搖桿值不會自己彈回中間，要按 c。
    """

    HELP = "e=開 空白/x=關 w/s/a/d=搖桿 c=回中 r=旋轉模式 i/k/j/l=trim q=離開"

    def __init__(self):
        import termios
        import tty
        self._termios = termios
        self._fd = sys.stdin.fileno()
        self._old = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)              # 不用按 Enter；Ctrl-C 仍然有效
        self._lock = threading.Lock()
        self._raw1 = 0
        self._raw2 = 0
        self._rot_mode = False
        self._pulse_but1 = False
        self._pulse_but2 = False
        self._trim1 = C.TRIM1_DEG
        self._trim2 = C.TRIM2_DEG
        self._quit = False
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()
        print(self.HELP)

    def _run(self):
        step, tstep = C.KEYBOARD_STICK_STEP, C.TRIM_STEP_DEG
        while True:
            ch = sys.stdin.read(1)
            if not ch:
                return
            with self._lock:
                if ch == "e":
                    self._pulse_but1 = True
                elif ch in (" ", "x"):
                    self._pulse_but2 = True
                elif ch == "w":
                    self._raw1 = _clamp_stick(self._raw1 + step)
                elif ch == "s":
                    self._raw1 = _clamp_stick(self._raw1 - step)
                elif ch == "d":
                    self._raw2 = _clamp_stick(self._raw2 + step)
                elif ch == "a":
                    self._raw2 = _clamp_stick(self._raw2 - step)
                elif ch == "c":
                    self._raw1 = self._raw2 = 0
                elif ch == "r":
                    self._rot_mode = not self._rot_mode
                    print(f"\r旋轉模式: {'ON' if self._rot_mode else 'OFF'}")
                elif ch in "ikjl":
                    if ch == "i":
                        self._trim2 += tstep
                    elif ch == "k":
                        self._trim2 -= tstep
                    elif ch == "l":
                        self._trim1 += tstep
                    else:
                        self._trim1 -= tstep
                    print(f"\rtrim1(側向)={self._trim1:+.2f}°  trim2(前後)={self._trim2:+.2f}°")
                elif ch == "q":
                    self._quit = True

    def read(self):
        with self._lock:
            but1 = 0 if (self._pulse_but1 or self._rot_mode) else 1
            but2 = 0 if self._pulse_but2 else 1
            self._pulse_but1 = self._pulse_but2 = False
            return RemoteState(deadband(self._raw1), deadband(self._raw2), but1, but2,
                               self._trim1, self._trim2, self._quit)

    def close(self):
        self._termios.tcsetattr(self._fd, self._termios.TCSADRAIN, self._old)


class GamepadRemote:
    """藍牙 / USB 手把（python3-evdev）。按鈕、軸的對應在 config.py 設定。
    十字鍵：上下調 trim2（前後）、左右調 trim1（側向）。
    """

    def __init__(self):
        import evdev
        from evdev import ecodes
        self._ec = ecodes
        dev = None
        if C.GAMEPAD_DEVICE:
            dev = evdev.InputDevice(C.GAMEPAD_DEVICE)
        else:
            for path in evdev.list_devices():
                d = evdev.InputDevice(path)
                if ecodes.EV_ABS in d.capabilities():
                    dev = d
                    break
        if dev is None:
            raise RuntimeError("找不到手把；先用 bluetoothctl 配對，或在 config.py 指定 GAMEPAD_DEVICE")
        print(f"手把：{dev.name} ({dev.path})")
        self.dev = dev
        self._axis1 = ecodes.ecodes[C.GAMEPAD_AXIS_POT1]
        self._axis2 = ecodes.ecodes[C.GAMEPAD_AXIS_POT2]
        self._btn1 = ecodes.ecodes[C.GAMEPAD_BTN1]
        self._btn2 = ecodes.ecodes[C.GAMEPAD_BTN2]
        self._info = {a: dev.absinfo(a) for a in (self._axis1, self._axis2)}
        self._lock = threading.Lock()
        self._v = {self._axis1: 0.0, self._axis2: 0.0}
        self._b1 = 1
        self._b2 = 1
        self._trim1 = C.TRIM1_DEG
        self._trim2 = C.TRIM2_DEG
        self._t = threading.Thread(target=self._run, daemon=True)
        self._t.start()

    def _norm(self, axis, value):
        info = self._info[axis]
        mid = (info.max + info.min) / 2
        half = (info.max - info.min) / 2
        return max(-1.0, min(1.0, (value - mid) / half)) if half else 0.0

    def _run(self):
        ec = self._ec
        for ev in self.dev.read_loop():
            with self._lock:
                if ev.type == ec.EV_ABS and ev.code in self._v:
                    self._v[ev.code] = self._norm(ev.code, ev.value)
                elif ev.type == ec.EV_ABS and ev.code == ec.ABS_HAT0Y and ev.value:
                    self._trim2 -= ev.value * C.TRIM_STEP_DEG     # 上 = -1
                elif ev.type == ec.EV_ABS and ev.code == ec.ABS_HAT0X and ev.value:
                    self._trim1 += ev.value * C.TRIM_STEP_DEG
                elif ev.type == ec.EV_KEY and ev.code == self._btn1:
                    self._b1 = 0 if ev.value else 1
                elif ev.type == ec.EV_KEY and ev.code == self._btn2:
                    self._b2 = 0 if ev.value else 1

    def read(self):
        with self._lock:
            v1 = self._v[self._axis1] * (-1 if C.GAMEPAD_INVERT_POT1 else 1)
            v2 = self._v[self._axis2] * (-1 if C.GAMEPAD_INVERT_POT2 else 1)
            raw1 = int(round(v1 * C.STICK_FULL_SCALE))
            raw2 = int(round(v2 * C.STICK_FULL_SCALE))
            return RemoteState(deadband(raw1), deadband(raw2), self._b1, self._b2,
                               self._trim1, self._trim2, False)

    def close(self):
        pass


def make_remote():
    if C.REMOTE_TYPE == "keyboard":
        return KeyboardRemote()
    if C.REMOTE_TYPE == "gamepad":
        return GamepadRemote()
    if C.REMOTE_TYPE == "none":
        return NullRemote()
    raise ValueError(f"未知的 REMOTE_TYPE: {C.REMOTE_TYPE}")
