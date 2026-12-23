# 貢丸 — Pi 5 + 3×STM32 版控制程式

從 James Bruton 的 Mini Ballbot `Code/Robot004/Robot004.ino`（ESP32 單檔）拆成：

- **Pi 5**：平衡外環。讀 IMU、跑平衡 PID、混輪、接遙控，每 10 ms 送三輪目標轉速。
- **STM32 ×3**：輪速內環。每顆管一顆馬達，讀編碼器、跑速度 PID、輸出 PWM 給 IBT-4。

```
meatball_port/
├── README.md                ← 你在這裡
├── docs/
│   ├── PROTOCOL.md          ← Pi ↔ STM32 通訊協定（兩端都要遵守的介面）
│   └── MAPPING.md           ← Robot004.ino 每一段對應到新程式的哪裡
├── stm32/WheelController/   ← Arduino IDE 直接開這個資料夾
│   ├── WheelController.ino
│   ├── protocol.h
│   └── wheel_pid.h
├── pi/
│   ├── requirements.txt
│   ├── ballbot/             ← python3 -m ballbot.main
│   │   ├── config.py        ← 所有參數都在這
│   │   ├── main.py          ← 主迴圈 + 安全機制
│   │   ├── controller.py    ← 平衡控制（原版邏輯）
│   │   ├── pid.py  protocol.py  wheel_link.py  imu.py  remote.py
│   └── tools/wheel_test.py  ← 單輪 bring-up / 調參工具
└── tests/run_all.sh         ← 在電腦上跑等價性測試（不需要硬體）
```

> 建議把整個 `meatball_port/` 搬進你們的 GitHub repo。
> 這個資料夾可以獨立成 repo。唯一碰到外部檔案的是 `tests/` 裡兩個「與 James 原版比對」的測試：需要 `Robot004.ino`，放到 `tests/reference/` 或用 `ROBOT004=路徑 bash run_all.sh` 指定；找不到時會自動跳過，其他測試照跑。

---

## STM32

1. 在 Arduino IDE 安裝 STM32duino：Boards Manager 搜 **"STM32 MCU based boards"**。
2. 打開 `stm32/WheelController/WheelController.ino`。
3. **每燒一顆前，改檔案最上面的 `MOTOR_ID`**：

   | MOTOR_ID | 輪子 | James 原版 |
   |---|---|---|
   | 0 | 左 | MOTOR 1、腳位 26/27 |
   | 1 | 右 | MOTOR 2、腳位 25/33 |
   | 2 | 後 | MOTOR 3、腳位 32/5 |

   建議在板子上貼標籤。

4. 預設接線（以 Blue Pill 為例；板子不同就改 `#define`）：

   | STM32 | 接到 |
   |---|---|
   | PA0 | 編碼器 A（黃線） |
   | PA1 | 編碼器 B（白線） |
   | 3.3V / GND | 編碼器電源（藍線 / 綠線）。**PA0、PA1 不耐 5V，編碼器要吃 3.3V** |
   | PB8 | IBT-4 IN1 |
   | PB9 | IBT-4 IN2 |
   | PA9 (TX) | Pi 的 RX |
   | PA10 (RX) | Pi 的 TX |
   | GND | Pi GND、IBT-4 GND（**全部共地**） |

> 如果你們馬達同學測試時用的是 STM32CubeIDE 而不是 Arduino：邏輯都在 `controlTick()`、`writeMotor()`、`handlePacket()` 三個函式，搬到 `main.c` 改用 HAL 即可。`protocol.h`、`wheel_pid.h` 不依賴 Arduino，可以直接用。

## Pi 5

```bash
sudo apt install python3-serial python3-smbus2 python3-evdev   # 或 pip install -r pi/requirements.txt
```

在 `/boot/firmware/config.txt` 加入以下設定，然後重開機：

```
dtoverlay=uart0-pi5    # GPIO14 TX / GPIO15 RX → 左輪
dtoverlay=uart2-pi5    # GPIO4  TX / GPIO5  RX → 右輪
dtoverlay=uart4-pi5    # GPIO12 TX / GPIO13 RX → 後輪
dtparam=i2c_arm=on     # IMU
```

- `sudo raspi-config` → Interface → Serial Port：**login shell 選 No、hardware 選 Yes**。不然 GPIO14/15 會被 console 佔走。
- 重開後用 `ls /dev/ttyAMA*` 確認裝置名稱，和 `config.py` 的 `WHEEL_PORTS` 對上。

執行：

```bash
cd pi
python3 -m ballbot.main --dry-run          # 不接 STM32，只看 IMU / 遙控 / 三輪 setpoint
python3 -m ballbot.main --log run.csv      # 正式跑，順便記錄
```

預設是鍵盤遙控（從 SSH 就能用）：

| 鍵 | 功能 |
|---|---|
| `e` | 開馬達 |
| 空白 / `x` | 關馬達 |
| `w` / `s` / `a` / `d` | 搖桿 |
| `c` | 搖桿回中 |
| `r` | 旋轉模式 |
| `i` / `k` / `j` / `l` | 調 trim |
| `q` | 離開 |

---

## Bring-up 順序（照這個順序，不要跳）

| # | 做什麼 | 怎麼做 | 通過標準 |
|---|---|---|---|
| 1 | 單輪通訊 | 一顆 STM32 接到 Pi，**輪子懸空**，執行 `python3 -m tools.wheel_test --id 0 --mode pwm --value 0` | 有收到 STATUS（沒收到時工具會提示檢查哪裡） |
| 2 | 方向 | `--mode pwm --value 80` | 輪子轉向正確（不對 → `MOTOR_INVERT`），`vel` 是正的（不對 → `ENCODER_INVERT`）。**這步沒過不准做下一步** |
| 3 | 輪速閉迴路 | `--mode vel --value 20 --csv step.csv` | 穩態 vel ≈ 20；畫 step.csv 看 overshoot |
| 4 | Watchdog | 跑步驟 2 時拔掉 Pi TX 線 | 0.1 s 內停 |
| 5 | 三輪 + 混輪 | 機身架在 `stand.stl` 上，`IMU_TYPE = "fake"`，跑 main，按 `e`、`w` | `w`：左右輪同號、後輪 ≈ 0；`d`：左右輪反號、後輪跟著轉 |
| 6 | IMU 軸向 | 換成真的 IMU，`--dry-run`，手動傾斜機身 | 側傾 → 只有 pitch 變；前後傾 → 只有 roll 變。反了就設 `IMU_SWAP_PITCH_ROLL` |
| 7 | IMU 正負號 | 上球，**有人扶著**、手放在 `x` 上，按 `e` | 輪子要往傾倒的方向追（把球推回身體下方）。如果是越推越倒，翻轉那一軸的 `IMU_*_SIGN` |
| 8 | 調參 | 從 James 的參數開始，`--log` 記錄、畫圖 | — |

---

## 跟原版行為不同的地方

詳見 `docs/MAPPING.md` 第 3 節。簡單說：

- 停用時 PID 會清零。
- 多了 watchdog、STATUS 逾時、傾角三個安全停機條件。
- trim 改成設定值，可用鍵盤或手把即時調。

## 測試

`tests/run_all.sh` 會在電腦上做三件事：

- 把 James 原版程式和新程式（Pi + 協定 + STM32 韌體）用 mock 編譯起來，給同樣的輸入，比對三輪輸出的 PWM。
- 測 watchdog、CRC、錯 ID 等異常狀況。
- 用假的 STM32 實跑 Pi 主迴圈。

改了 `controller.py`、`WheelController.ino` 或協定之後，跑一次確認沒弄壞。需要 g++ 和 python3。

## 還需要你們決定 / 補上的

- [x] **IMU**：GY-ICM20948V2，`imu.py` 的 `ICM20948IMU`（`IMU_TYPE = "icm20948"`）。單獨測：`cd pi && python3 -m ballbot.imu`。
- [ ] **STM32 板型**：腳位預設是 Blue Pill，請確認和你們手上的板子一致。
- [ ] **Pi 的 UART 腳位**：如果 GPIO 被其他東西佔了，改 overlay 和 `WHEEL_PORTS`。
- [ ] **遙控**：要用手把的話設 `REMOTE_TYPE = "gamepad"`，並對好按鈕名稱（`python3 -m evdev.evtest`）。
