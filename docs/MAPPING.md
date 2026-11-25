# Robot004.ino → 新架構 對照表

行號 = James 原版 `Code/Robot004/Robot004.ino`。
「STM32」= `stm32/WheelController/`，「Pi」= `pi/ballbot/`。

## 1. 原版每一段搬到哪裡

| Robot004.ino | 行號 | 做什麼 | 新位置 | 改了什麼 |
|---|---|---|---|---|
| `PID1` / `PID2` / `PID3` | 4–23 | 三輪速度 PID（3.5 / 0.5 / 0.05） | STM32 `wheel_pid.h`（`WheelPID`）+ `WheelController.ino` 的 `DEFAULT_KP/KI/KD`；Pi `config.py` 的 `WHEEL_KP/KI/KD`（啟動時用 `SET_GAINS` 送過去） | 三個變成「三顆 STM32 各一個」。數學與 PID_v1 相同 |
| `PID4` / `PID5` | 25–37 | 平衡 PID（19 / 150 / 0.3） | Pi `config.py` 的 `BAL_X_*`、`BAL_Y_*`；`controller.py` 的 `pid_x`、`pid_y`；`pid.py` | 改用 Python 版 PID（與 PID_v1 等價） |
| `#include <ESP32Servo.h>` | 39 | （原版沒用到） | 刪除 | — |
| BNO08x 宣告、腳位 | 41–46 | IMU | Pi `imu.py` | 抽象成 `read() → (pitch, roll)`，換 IMU 只要加一個 class |
| `struct_message`、ESP-NOW | 48–59 | 遙控資料格式 | Pi `remote.py` 的 `RemoteState` | 不用 ESP-NOW，改成鍵盤（SSH）或手把 |
| 全域變數 `pot*`、`but*`、`trim*`、`pitch`、`roll` | 61–79 | | Pi `remote.py`（`RemoteState`）、`controller.py` | |
| 編碼器腳位、`encoderXPos` | 81–96 | | STM32 `ENC_A_PIN`、`ENC_B_PIN`、`encoderPos` | 每顆 STM32 只有一組 |
| `motorXVel`、`velX`、`velY` | 98–103 | | STM32 `motorVel`；Pi `ControlOutput.vel_x/vel_y` | |
| `OnDataRecv()` | 119–157 | 搖桿扣中心值、±50 dead-band | Pi `remote.py` 的 `deadband()` + 各 Remote class | 邏輯逐字照抄 |
| `setup()`：PID 設定 | 163–181 | `SetSampleTime(10)`、±255 | STM32 `WheelPID(...)` 建構子；Pi `BalanceController.__init__` | 固定 dt = 10 ms |
| `setup()`：編碼器 `attachInterrupt` | 183–197 | | STM32 `setup()` | |
| `setup()`：馬達腳位 | 199–204 | 26/27、25/33、32/5 | STM32 `PWM_IN1_PIN`、`PWM_IN2_PIN` | 每顆 STM32 只有一組 |
| `setup()`：trim pot 腳位 | 206–207 | | Pi `config.py` 的 `TRIM1_DEG`、`TRIM2_DEG` | Pi 沒有 ADC → 改成設定值 + 鍵盤 i/k/j/l 或手把十字鍵微調 |
| `setup()`：WiFi / ESP-NOW | 209–220 | | Pi `remote.make_remote()` | |
| `setup()`：IMU 初始化 | 222–228 | | Pi `imu.make_imu()` | |
| `setReports()` | 234–242 | 開 rotation vector | Pi `imu.py`（各 IMU class 的 `__init__`） | 看你們的 IMU |
| `loop()` 10 ms 計時 | 247–249 | | STM32 `loop()`（`previousMillis`）；Pi `main.py`（`next_tick`） | 兩邊各自計時，不同步 |
| 讀 IMU | 252–264 | rotation vector → 度 | Pi `imu.read()` → `controller.step()` 開頭 | 多了 `apply_axis_mapping()` 對軸向 |
| 測編碼器腳位（註解掉的） | 266–287 | | Pi `tools/wheel_test.py` | 變成獨立工具 |
| 按鈕 → `motorEnable` | 289–295 | | Pi `controller.step()` | 照抄；結果放在 CMD 的 `ENABLE` bit 送出 |
| 讀 trim pot | 298–303 | | Pi `RemoteState.trim1_deg / trim2_deg` | |
| 算輪速 `encPos - encPosPrev` | 305–314 | | STM32 `controlTick()` | 每顆只算自己那一輪 |
| debug `Serial.print` | 316–356 | | Pi `main.py` 終端機狀態列 + `--log` CSV；`wheel_test.py` | |
| 搖桿縮放 `/500` + `filter()` | 358–368 | | Pi `controller.step()` + `motion_filter()` | |
| `PID4`、`PID5` Compute | 370–379 | 傾角 → `velX`、`velY` | Pi `controller.step()` | |
| 混輪 `Setpoint1/2/3` | 383, 387, 391 | `velY∓velX`、`velX/1.5 - rotVel` | Pi `controller.step()` → CMD 的 `setpoint` | |
| `Input1/2/3`、`PID1/2/3.Compute()` | 384–393 | | STM32 `controlTick()` 的 `pid.compute(setpoint, motorVel)` | |
| 輸出 PWM（三個 if/else 區塊） | 397–448 | `analogWrite` 給 IBT-4 | STM32 `writeMotor()` | 三段一樣的程式變成一個函式 |
| `rotVel`（按住 but1 旋轉） | 427–433 | | Pi `controller.step()` 結尾 | 照抄，包括原版「晚一拍生效」的寫法 |
| 停馬達 | 451–458 | | STM32 `controlTick()`（`ENABLE = 0` 或 watchdog） | |
| `filter()` | 465–468 | | Pi `motion_filter()` | 註明原版參數名稱取反 |
| 編碼器 ISR ×6 | 471–616 | ×4 解碼 | STM32 `doEncoderA()`、`doEncoderB()` | 一顆只需要兩個 ISR |

## 2. 原版沒有、新加的東西

| 新東西 | 位置 | 為什麼 |
|---|---|---|
| 通訊協定（CMD / SET_GAINS / STATUS） | `docs/PROTOCOL.md`、`protocol.h`、`protocol.py` | 原版是同一顆晶片，不需要通訊 |
| Pi ↔ STM32 串列連線 | Pi `wheel_link.py` | |
| Watchdog（100 ms） | STM32 `controlTick()` | Pi 當機或線鬆掉時讓馬達自己停 |
| Enable 時清 PID 積分 | STM32 `controlTick()`；Pi `RESET_BALANCE_PID_WHILE_DISABLED` | 原版停用時積分照樣累積（平衡 PID 的 Ki = 150），一開就暴衝 |
| STATUS 逾時保護 | Pi `main.py` | 任一顆 STM32 沒回應 → 全停 |
| 傾角保護（30°） | Pi `main.py`、`config.MAX_TILT_DEG` | 倒了就停 |
| 開迴路模式 | CMD `OPEN_LOOP` bit；`wheel_test.py --mode pwm` | bring-up 時確認馬達、編碼器方向 |
| `ENCODER_INVERT`、`MOTOR_INVERT` | STM32 設定 | 接線方向不同時不用改線 |
| IMU 軸向對應 | `config.IMU_SWAP_PITCH_ROLL`、`IMU_*_SIGN` | 你們的 IMU 跟 BNO086 的安裝方向、軸定義不同 |

## 3. 行為上跟原版刻意不同的地方

只有這三點會讓實際行為跟原版不一樣，其他都經過測試確認一模一樣（見 `tests/`）：

1. **停用時 PID 會清零**（三輪 PID 在 STM32、平衡 PID 在 Pi）。原版停用時 PID 照常積分。
   - Pi 端可以把 `controller.py` 的 `RESET_BALANCE_PID_WHILE_DISABLED` 改成 `False`，改回原版行為。
2. **多了三個安全停機條件**：watchdog、STATUS 逾時、傾角保護。
3. **trim 從可變電阻改成設定值**，可用鍵盤或手把即時調整。
