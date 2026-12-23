"""貢丸 Pi 端設定。所有可調參數都集中在這裡。"""

# ---------------------------------------------------------------------------
# 時序
# ---------------------------------------------------------------------------
LOOP_PERIOD_S = 0.010          # James: 每 10 ms 一次；改了平衡 PID 參數要重調

# ---------------------------------------------------------------------------
# 三顆 STM32 的 UART（id 0 = 左、1 = 右、2 = 後，對應 James motor 1/2/3）
# Pi 5 在 /boot/firmware/config.txt 開啟，例如：
#   dtoverlay=uart0-pi5   -> GPIO14(TX)/15(RX)  -> /dev/ttyAMA0
#   dtoverlay=uart2-pi5   -> GPIO4(TX)/5(RX)    -> /dev/ttyAMA2
#   dtoverlay=uart4-pi5   -> GPIO12(TX)/13(RX)  -> /dev/ttyAMA4
# 實際裝置名稱開機後用 `ls /dev/ttyAMA*` 確認。I2C(GPIO2/3) 留給 IMU。
# ---------------------------------------------------------------------------
WHEEL_PORTS = {
    0: "/dev/ttyAMA0",
    1: "/dev/ttyAMA2",
    2: "/dev/ttyAMA4",
}
BAUD = 115200
STATUS_TIMEOUT_S = 0.10        # 任一輪超過這麼久沒回 STATUS → 全部停

# 輪速 PID（在 STM32 上跑，Pi 啟動時用 SET_GAINS 送過去）—— James PID1~3
WHEEL_KP = 3.5
WHEEL_KI = 0.5
WHEEL_KD = 0.05

# ---------------------------------------------------------------------------
# 平衡 PID —— James PID4（側向，IMU pitch）、PID5（前後，IMU roll）
# ---------------------------------------------------------------------------
BAL_X_KP, BAL_X_KI, BAL_X_KD = 19.0, 150.0, 0.3   # PID4
BAL_Y_KP, BAL_Y_KI, BAL_Y_KD = 19.0, 150.0, 0.3   # PID5
BAL_OUT_LIMIT = 255.0

# 傾角保護（原版沒有）：任一軸超過這個角度就全部停。設 None 關閉
MAX_TILT_DEG = 30.0

# ---------------------------------------------------------------------------
# IMU
#   "fake"    : 永遠回傳 0°（不接 IMU 測搖桿 → 輪子方向用）
#   "icm20948": 我們的 GY-ICM20948V2（I2C + complementary filter）
#   "mpu6050" : 範例實作（I2C + complementary filter）
# ---------------------------------------------------------------------------
IMU_TYPE = "fake"
IMU_I2C_BUS = 1
IMU_I2C_ADDR = None      # None = 自動找 0x68 / 0x69

# 把你們 IMU 的軸對應到 James BNO086 的 pitch/roll 定義：
#   James 的 pitch：側向傾斜（程式裡 Input4 = pitch * -1）
#   James 的 roll ：前後傾斜（程式裡 Input5 = roll）
# 驗證方式：見 README「IMU 軸向」一節
IMU_SWAP_PITCH_ROLL = False
IMU_PITCH_SIGN = +1
IMU_ROLL_SIGN = +1

# ---------------------------------------------------------------------------
# 機身上的 trim（James 用兩顆可變電阻；Pi 沒有 ADC，所以改成設定值 + 鍵盤微調）
# 單位：度。James: trimPotScaled = (analogRead - 2000) / 250 → 約 ±8°
# ---------------------------------------------------------------------------
TRIM1_DEG = 0.0    # 側向平衡點（James trimPot1 → Setpoint4）
TRIM2_DEG = 0.0    # 前後平衡點（James trimPot2 → Setpoint5）
TRIM_STEP_DEG = 0.1

# ---------------------------------------------------------------------------
# 遙控
#   "keyboard": 從 SSH 終端機用鍵盤控制（預設，最好 debug）
#   "gamepad" : 藍牙/USB 手把（需要 python3-evdev）
# ---------------------------------------------------------------------------
REMOTE_TYPE = "keyboard"

# 搖桿輸出換算成 James 原本的「ADC 減掉中心值」尺度（ESP32 ADC 0~4095，中心約 1950）
STICK_FULL_SCALE = 1900
STICK_DEADBAND = 50            # James: ±50 dead-band
KEYBOARD_STICK_STEP = 200      # 鍵盤每按一次搖桿值變化量

# 手把設定（用 `python3 -m evdev.evtest` 看你的手把事件名稱）
GAMEPAD_DEVICE = None          # None = 自動找第一個有搖桿的裝置；或填 "/dev/input/event4"
GAMEPAD_AXIS_POT1 = "ABS_Y"    # James pot1：前後
GAMEPAD_AXIS_POT2 = "ABS_X"    # James pot2：側向（按住 but1 時改成旋轉）
GAMEPAD_INVERT_POT1 = True     # 多數手把往前推是負值
GAMEPAD_INVERT_POT2 = False
GAMEPAD_BTN1 = "BTN_SOUTH"     # James but1（上面的鈕）：enable + 旋轉 shift
GAMEPAD_BTN2 = "BTN_EAST"      # James but2（下面的鈕）：disable

# ---------------------------------------------------------------------------
# Log
# ---------------------------------------------------------------------------
PRINT_EVERY_N_TICKS = 20       # 每 N 個 tick 在終端機印一次狀態（20 = 每 0.2 s）
