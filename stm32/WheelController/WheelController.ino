// =====================================================================
//  貢丸 WheelController —— 單輪速度控制韌體（STM32，Arduino / STM32duino）
//
//  從 James Bruton Robot004.ino 拆出「內環」：編碼器 → 輪速 → PID → PWM 給 IBT-4。
//  三顆 STM32 燒同一份程式，只差 MOTOR_ID（和必要時的 INVERT 設定）。
//  通訊協定見 docs/PROTOCOL.md。
//
//  環境：Arduino IDE + STM32duino core（Boards Manager 搜 "STM32 MCU based boards"）
//  預設腳位以 Blue Pill (STM32F103C8) 為例，其他板子改下面的 PIN 設定即可。
// =====================================================================
#include "protocol.h"
#include "wheel_pid.h"

// ---------------------- 每顆板子燒錄前要改的設定 ----------------------
#define MOTOR_ID        0   // 0 = 左輪(James motor 1)、1 = 右輪(motor 2)、2 = 後輪(motor 3)
#define ENCODER_INVERT  0   // 開迴路正 PWM 時 vel 是負的 → 改成 1
#define MOTOR_INVERT    0   // 正 PWM 時輪子轉反了 → 改成 1

// ---------------------- 腳位 ----------------------
// 編碼器：James 文件說編碼器吃 3.3V（藍線），PA0/PA1 不耐 5V，請維持 3.3V 供電
#define ENC_A_PIN    PA0    // James: encoder0PinA (13)  黃線
#define ENC_B_PIN    PA1    // James: encoder0PinB (14)  白線
// IBT-4 的兩個輸入腳，必須是可輸出硬體 PWM 的腳
#define PWM_IN1_PIN  PB8    // James 左輪: 26   （輸出為正時 = 0）
#define PWM_IN2_PIN  PB9    // James 左輪: 27   （輸出為正時 = PWM）
// 接 Pi 的 UART（USART1）
#define PI_RX_PIN    PA10   // 接 Pi 的 TX
#define PI_TX_PIN    PA9    // 接 Pi 的 RX

// ---------------------- 參數 ----------------------
#define PI_BAUD            115200
#define CONTROL_PERIOD_MS  10      // 與 James 相同；改了會改變 counts/10ms 的意義
#define WATCHDOG_MS        100
#define PWM_FREQ_HZ        1000    // ESP32 analogWrite 預設也是 1 kHz；之後可試 20 kHz 降低噪音
#define PWM_LIMIT          255

// James 原版的輪速 PID 預設值（PID1~3 全部一樣）
#define DEFAULT_KP 3.5
#define DEFAULT_KI 0.5
#define DEFAULT_KD 0.05

// =====================================================================

HardwareSerial PiSerial(PI_RX_PIN, PI_TX_PIN);
PacketParser parser;
WheelPID pid(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, CONTROL_PERIOD_MS / 1000.0, -PWM_LIMIT, PWM_LIMIT);

volatile long encoderPos = 0;      // James: encoder0Pos
long encoderPosPrev = 0;           // James: encoder0PosPrev
int motorVel = 0;                  // James: motor0Vel
int pwmOut = 0;                    // 最近一次輸出（INVERT 前）

// 從 Pi 收到的指令
float setpoint = 0;                // James: Setpoint1（由 Pi 算好送來）
bool cmdEnable = false;            // James: motorEnable
bool cmdOpenLoop = false;
uint32_t lastCmdMs = 0;
bool everGotCmd = false;
bool gainsRejected = false;

bool driving = false;              // 上一週期是否有出力（偵測 enable 上升緣用）
// STATUS 回報的是「最近一個已完成的控制週期」的快照，所有欄位來自同一拍
long tickPos = 0;
float tickSetpoint = 0;
bool tickOpenLoop = false;
bool watchdogTripped = true;       // 開機時還沒收到指令，視為 watchdog 狀態
uint32_t previousMillis = 0;

// ---------------------------------------------------------------------
// 編碼器 ISR —— 與 James doEncoder0A / doEncoder0B 完全相同（×4 解碼）
// 一顆 STM32 只管一顆馬達，中斷負擔很小，所以先維持原版寫法方便對照。
// ---------------------------------------------------------------------
void doEncoderA() {
  if (digitalRead(ENC_A_PIN) == HIGH) {
    if (digitalRead(ENC_B_PIN) == LOW) encoderPos = encoderPos + 1;   // CW
    else                               encoderPos = encoderPos - 1;   // CCW
  } else {
    if (digitalRead(ENC_B_PIN) == HIGH) encoderPos = encoderPos + 1;
    else                                encoderPos = encoderPos - 1;
  }
}

void doEncoderB() {
  if (digitalRead(ENC_B_PIN) == HIGH) {
    if (digitalRead(ENC_A_PIN) == HIGH) encoderPos = encoderPos + 1;
    else                                encoderPos = encoderPos - 1;
  } else {
    if (digitalRead(ENC_A_PIN) == LOW) encoderPos = encoderPos + 1;
    else                               encoderPos = encoderPos - 1;
  }
}

// ---------------------------------------------------------------------
// 輸出到 IBT-4 —— 與 James 的 analogWrite(26/27, ...) 區塊相同邏輯
// ---------------------------------------------------------------------
void writeMotor(int out) {
  if (MOTOR_INVERT) out = -out;
  if (out > 0) {
    analogWrite(PWM_IN1_PIN, 0);
    analogWrite(PWM_IN2_PIN, out);
  } else if (out < 0) {
    analogWrite(PWM_IN1_PIN, -out);
    analogWrite(PWM_IN2_PIN, 0);
  } else {
    analogWrite(PWM_IN1_PIN, 0);
    analogWrite(PWM_IN2_PIN, 0);
  }
}

long readEncoder() {
  long p = encoderPos;               // 32-bit 讀取在 Cortex-M 上是 atomic
  return ENCODER_INVERT ? -p : p;
}

// ---------------------------------------------------------------------
// 通訊
// ---------------------------------------------------------------------
void sendStatus(uint8_t seq) {
  uint8_t p[PKT_STATUS_LEN] = {0};
  uint8_t flags = 0;
  if (driving)         flags |= ST_FLAG_DRIVING;
  if (watchdogTripped) flags |= ST_FLAG_WATCHDOG;
  if (tickOpenLoop)    flags |= ST_FLAG_OPEN_LOOP;
  if (gainsRejected)   flags |= ST_FLAG_GAINS_REJECTED;
  p[0] = MOTOR_ID;
  p[1] = seq;
  p[2] = flags;
  p[3] = PROTOCOL_VERSION;
  wr_i32(&p[4], (int32_t)tickPos);
  wr_i16(&p[8], (int16_t)motorVel);
  wr_i16(&p[10], (int16_t)pwmOut);
  wr_f32(&p[12], tickSetpoint);

  uint8_t frame[5 + PKT_STATUS_LEN];
  uint8_t n = build_frame(frame, PKT_STATUS, p, PKT_STATUS_LEN);
  PiSerial.write(frame, n);
}

void handlePacket() {
  const uint8_t *p = parser.payload;
  if (p[0] != MOTOR_ID) return;      // 不是給我的：忽略、不回覆

  if (parser.type == PKT_CMD) {
    uint8_t flags = p[2];
    float sp = rd_f32(&p[4]);
    if (sp != sp) sp = 0;            // NaN 防呆
    setpoint = sp;
    cmdEnable = flags & CMD_FLAG_ENABLE;
    cmdOpenLoop = flags & CMD_FLAG_OPEN_LOOP;
    lastCmdMs = millis();
    everGotCmd = true;
    sendStatus(p[1]);
  } else if (parser.type == PKT_SET_GAINS) {
    bool ok = pid.setTunings(rd_f32(&p[4]), rd_f32(&p[8]), rd_f32(&p[12]));
    gainsRejected = !ok;
    if (ok) pid.reset(motorVel);
    sendStatus(p[1]);
  }
}

void pollSerial() {
  while (PiSerial.available()) {
    if (parser.feed((uint8_t)PiSerial.read())) handlePacket();
  }
}

// ---------------------------------------------------------------------
// 10 ms 控制週期 —— 對應 James loop() 裡 wheel 0 的部分
// ---------------------------------------------------------------------
void controlTick(uint32_t now) {
  // James: motor0Vel = encoder0Pos - encoder0PosPrev;
  long pos = readEncoder();
  motorVel = (int)(pos - encoderPosPrev);
  encoderPosPrev = pos;

  // Watchdog：Pi 太久沒講話就停
  watchdogTripped = !everGotCmd || (now - lastCmdMs > WATCHDOG_MS);
  bool shouldDrive = cmdEnable && !watchdogTripped;

  // enable 上升緣：清掉積分，避免一開就暴衝（原版沒有，這是新增的保護）
  if (shouldDrive && !driving) pid.reset(motorVel);
  driving = shouldDrive;

  if (!shouldDrive) {
    pid.reset(motorVel);
    pwmOut = 0;
  } else if (cmdOpenLoop) {
    float v = setpoint;
    if (v > PWM_LIMIT) v = PWM_LIMIT;
    if (v < -PWM_LIMIT) v = -PWM_LIMIT;
    pwmOut = (int)v;
    pid.reset(motorVel);
  } else {
    // James: Setpoint1 = ...; Input1 = motor0Vel; PID1.Compute();
    double out = pid.compute(setpoint, motorVel);
    pwmOut = (int)out;               // James 把 double 直接丟進 analogWrite → 一樣是截斷
  }
  writeMotor(pwmOut);

  tickPos = pos;
  tickSetpoint = setpoint;
  tickOpenLoop = cmdOpenLoop && shouldDrive;

#ifdef LED_BUILTIN
  digitalWrite(LED_BUILTIN, driving ? LOW : HIGH);   // Blue Pill 的 PC13 LED 是 active-low
#endif
}

void setup() {
  PiSerial.begin(PI_BAUD);

  pinMode(ENC_A_PIN, INPUT);
  pinMode(ENC_B_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), doEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B_PIN), doEncoderB, CHANGE);

  pinMode(PWM_IN1_PIN, OUTPUT);
  pinMode(PWM_IN2_PIN, OUTPUT);
  analogWriteResolution(8);
  analogWriteFrequency(PWM_FREQ_HZ);
  writeMotor(0);

#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
#endif

  encoderPosPrev = readEncoder();
  pid.reset(0);
  previousMillis = millis();
}

void loop() {
  pollSerial();

  uint32_t now = millis();
  if (now - previousMillis >= CONTROL_PERIOD_MS) {   // James: 每 10 ms 跑一次
    previousMillis = now;
    controlTick(now);
  }
}
