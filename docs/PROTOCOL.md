# 貢丸 Pi ↔ STM32 通訊協定 v1

> 這份文件是 Pi 端（`pi/ballbot/protocol.py`）和 STM32 端（`stm32/WheelController/protocol.h`）共同遵守的介面。
> **改協定 = 同一個 PR 裡同時改這份文件 + 兩端程式碼 + `PROTOCOL_VERSION`。** 只改一邊一定會出事。

## 1. 架構

```
            UART (3.3V TTL, 115200 8N1)
         ┌──────────────► STM32 #0  ──► IBT-4 ──► 左輪  (James: motor 1 / wheel 0)
Pi 5 ────┼──────────────► STM32 #1  ──► IBT-4 ──► 右輪  (James: motor 2 / wheel 1)
         └──────────────► STM32 #2  ──► IBT-4 ──► 後輪  (James: motor 3 / wheel 2)
```

- 每顆 STM32 各自佔用 Pi 的一組 UART，**點對點**，不共用匯流排。
- 線：Pi TX → STM32 RX、Pi RX ← STM32 TX、**GND 一定要共地**。兩邊都是 3.3V 邏輯，直接接即可。
- Pi 是 master：只有 Pi 主動送，STM32 只在收到合法封包後回覆。

## 2. 分工（誰負責哪一層控制）

| 層 | 在哪跑 | 週期 | 內容 |
|---|---|---|---|
| 外環（平衡） | Pi | 10 ms | 讀 IMU → PID4/PID5 → 混輪 → 三輪目標轉速 |
| 內環（輪速） | 每顆 STM32 | 10 ms（自己的 timer，不跟 Pi 同步） | 讀編碼器 → 算轉速 → PID → PWM 給 IBT-4 |

STM32 永遠用「最近一次收到的目標值」跑自己的 10 ms 迴圈。

## 3. 單位（沿用 James 原版，所以他的 PID 參數可以直接當起點）

| 量 | 單位 | 備註 |
|---|---|---|
| 輪速（setpoint / 量測值） | **encoder counts / 10 ms** | ×4 解碼（A、B 兩相的上升＋下降緣都算），與原版相同 |
| PWM | **-255 ~ +255** | 正負代表方向 |
| 編碼器位置 | counts（int32，累計） | |
| PID 增益 | 跟 Arduino `PID_v1` 一樣：Kp、Ki（每秒）、Kd（秒） | 內部換算 ki = Ki·0.01、kd = Kd/0.01 |

> ⚠️ 如果 STM32 的控制週期改成不是 10 ms，「counts / 10 ms」的意義就變了，Pi 端的平衡 PID 參數也要跟著重調。

## 4. 封包格式（所有多位元組欄位 = little-endian）

```
+------+------+------+------+-------------------+------+
| 0xAA | 0x55 | TYPE | LEN  |  PAYLOAD (LEN 位元組) | CRC8 |
+------+------+------+------+-------------------+------+
```

- `CRC8`：多項式 0x07、初始值 0x00、不反射、不 XOR 輸出（CRC-8/SMBUS）。計算範圍 = `TYPE`、`LEN`、`PAYLOAD`（不含 0xAA 0x55）。
- 接收端用狀態機找 `0xAA 0x55`；CRC 錯、LEN 不符合該 TYPE、或 LEN > 32 → 丟掉整包，重新找 header。
- `float` = IEEE-754 32-bit。

### 4.1 `CMD`（Pi → STM32）TYPE = `0x01`，LEN = 8

| offset | 型別 | 欄位 | 說明 |
|---|---|---|---|
| 0 | u8 | `id` | 目標輪子 ID（0 左、1 右、2 後）。**跟 STM32 自己的 ID 不同就忽略，不回覆** |
| 1 | u8 | `seq` | 序號，每包 +1（0–255 循環），STM32 原樣回傳 |
| 2 | u8 | `flags` | bit0 `ENABLE`：1 = 允許馬達出力<br>bit1 `OPEN_LOOP`：1 = `setpoint` 直接當 PWM 用（繞過 PID，bring-up 測方向用）<br>其他 bit 保留，填 0 |
| 3 | u8 | reserved | 填 0 |
| 4 | float | `setpoint` | 閉迴路：目標輪速（counts/10ms）；開迴路：PWM（-255~255） |

總長 13 bytes，115200 baud 約 1.1 ms。

### 4.2 `SET_GAINS`（Pi → STM32）TYPE = `0x02`，LEN = 16

| offset | 型別 | 欄位 | 說明 |
|---|---|---|---|
| 0 | u8 | `id` | 同上 |
| 1 | u8 | `seq` | 同上 |
| 2 | u16 | reserved | 填 0 |
| 4 | float | `kp` | |
| 8 | float | `ki` | 每秒（PID_v1 慣例） |
| 12 | float | `kd` | 秒（PID_v1 慣例） |

- 收到後立刻生效，並把該輪 PID 的積分項清零。
- 負數增益 → 整包忽略（與 PID_v1 `SetTunings` 行為相同），但仍回覆 STATUS。
- 不存 flash，重開機回到韌體預設值（= James 原版 3.5 / 0.5 / 0.05）。Pi 程式啟動時會送一次。

### 4.3 `STATUS`（STM32 → Pi）TYPE = `0x81`，LEN = 16

每收到一包「ID 相符且合法」的 `CMD` 或 `SET_GAINS`，**立刻**回一包。

> 內容是**最近一個已完成的 10 ms 控制週期**的快照（所有欄位來自同一拍）。
> 所以剛送出的 CMD，效果要到下一包 STATUS 才看得到（最多晚 10 ms）。
> 例如 watchdog 剛恢復的第一包回覆仍會帶 `WATCHDOG = 1`，屬正常。

| offset | 型別 | 欄位 | 說明 |
|---|---|---|---|
| 0 | u8 | `id` | 這顆 STM32 的 ID |
| 1 | u8 | `seq` | 回傳觸發這包的 `seq` |
| 2 | u8 | `flags` | bit0 `DRIVING`：目前真的有在出力（enable 且沒被 watchdog 擋）<br>bit1 `WATCHDOG`：watchdog 目前是觸發狀態<br>bit2 `OPEN_LOOP`：該拍是以開迴路模式出力<br>bit3 `GAINS_REJECTED`：上一包 SET_GAINS 被拒絕 |
| 3 | u8 | `proto_ver` | 韌體的 `PROTOCOL_VERSION`（目前 = 1） |
| 4 | i32 | `enc_pos` | 該拍的累計編碼器位置（已套用 `ENCODER_INVERT`） |
| 8 | i16 | `vel` | 最近一個 10 ms 週期的輪速（counts/10ms） |
| 10 | i16 | `pwm` | 最近一個週期實際輸出的 PWM（-255~255，**套用 `MOTOR_INVERT` 之前**的值） |
| 12 | float | `setpoint` | 該拍使用的 setpoint |

總長 21 bytes，約 1.8 ms。

## 5. 時序

```
Pi (每 10 ms)                        STM32 #k
────────────                         ─────────
讀 IMU、算平衡
送 CMD(id=0) ──────────────────────► 收到 → 更新 setpoint/enable → 回 STATUS
送 CMD(id=1) ──────► …               （同時自己每 10 ms 跑一次輪速 PID）
送 CMD(id=2) ──────► …
收上一輪的 STATUS（非阻塞）
```

- Pi 每個 10 ms tick 對三顆各送一包 `CMD`。
- 三組 UART 各自獨立，所以三包是平行傳的，不會互相拖慢。
- Pi 讀 STATUS 是非阻塞的：拿到什麼用什麼，這一輪沒收到也不卡住控制迴圈。

## 6. 安全機制

| 機制 | 在哪 | 行為 |
|---|---|---|
| **Watchdog** | STM32 | 超過 `WATCHDOG_MS = 100` ms 沒收到 ID 相符的合法 `CMD` → PWM 歸零、PID 清零、`WATCHDOG` flag = 1。收到下一包合法 `CMD` 就自動恢復，但仍要 `ENABLE` = 1 才會出力 |
| **Enable 上升緣清 PID** | STM32 | 從不出力 → 出力的那一刻，把 PID 積分清零，避免累積的積分讓輪子暴衝 |
| **STATUS 逾時** | Pi | 任一顆超過 `STATUS_TIMEOUT_S = 0.1` s 沒回 STATUS → 三顆全部送 `ENABLE = 0`，並印警告 |
| **傾角保護** | Pi | 傾角超過 `MAX_TILT_DEG`（預設 30°）→ 三顆全部 `ENABLE = 0`（倒了就停，原版沒有這個） |

## 7. 驗證清單（bring-up 時照著做）

1. 用 `pi/tools/wheel_test.py --mode pwm --value 80`（開迴路）確認：
   - 輪子轉的方向 = 預期方向，不對就改 STM32 的 `MOTOR_INVERT`。
   - `vel` 是**正數**，不對就改 `ENCODER_INVERT`。
   - **這兩個沒對好就開閉迴路，會正回授，輪子直接衝到全速。**
2. 用 `--mode vel --value 20` 確認閉迴路追得到 20 counts/10ms。
3. 拔掉 UART 線，確認 0.1 s 內馬達停下（watchdog）。
4. 送錯的 `id`，確認不會回覆、也不會動。

## 8. 版本紀錄

| 版本 | 日期 | 變更 |
|---|---|---|
| 1 | 2026-11-25 | 初版，從 James Bruton `Robot004.ino` 拆分 |
