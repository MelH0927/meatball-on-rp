// 貢丸 Pi <-> STM32 通訊協定 v1
// 規格見 docs/PROTOCOL.md —— 改這裡一定要同步改文件和 pi/ballbot/protocol.py
#pragma once
#include <stdint.h>
#include <string.h>

#define PROTOCOL_VERSION 1

#define PKT_SYNC0 0xAA
#define PKT_SYNC1 0x55
#define PKT_MAX_PAYLOAD 32

// 封包類型
#define PKT_CMD       0x01   // Pi -> STM32, LEN 8
#define PKT_SET_GAINS 0x02   // Pi -> STM32, LEN 16
#define PKT_STATUS    0x81   // STM32 -> Pi, LEN 16

#define PKT_CMD_LEN       8
#define PKT_SET_GAINS_LEN 16
#define PKT_STATUS_LEN    16

// CMD flags
#define CMD_FLAG_ENABLE    0x01
#define CMD_FLAG_OPEN_LOOP 0x02

// STATUS flags
#define ST_FLAG_DRIVING        0x01
#define ST_FLAG_WATCHDOG       0x02
#define ST_FLAG_OPEN_LOOP      0x04
#define ST_FLAG_GAINS_REJECTED 0x08

// CRC-8/SMBUS: poly 0x07, init 0x00
static inline uint8_t crc8_update(uint8_t crc, uint8_t b) {
  crc ^= b;
  for (uint8_t i = 0; i < 8; i++) {
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

static inline uint8_t expected_len(uint8_t type) {
  switch (type) {
    case PKT_CMD:       return PKT_CMD_LEN;
    case PKT_SET_GAINS: return PKT_SET_GAINS_LEN;
    case PKT_STATUS:    return PKT_STATUS_LEN;
    default:            return 0xFF;   // 未知類型
  }
}

// 小工具：little-endian 讀寫（Cortex-M 本身就是 LE，但用 memcpy 避免對齊問題）
static inline float   rd_f32(const uint8_t *p) { float v;   memcpy(&v, p, 4); return v; }
static inline int32_t rd_i32(const uint8_t *p) { int32_t v; memcpy(&v, p, 4); return v; }
static inline void    wr_f32(uint8_t *p, float v)   { memcpy(p, &v, 4); }
static inline void    wr_i32(uint8_t *p, int32_t v) { memcpy(p, &v, 4); }
static inline void    wr_i16(uint8_t *p, int16_t v) { memcpy(p, &v, 2); }

// 逐位元組餵進來的接收狀態機。feed() 回傳 true 代表收到一包完整且 CRC 正確的封包
class PacketParser {
 public:
  uint8_t type = 0;
  uint8_t len = 0;
  uint8_t payload[PKT_MAX_PAYLOAD];
  uint32_t crc_errors = 0;

  bool feed(uint8_t b) {
    switch (state) {
      case S_SYNC0:
        if (b == PKT_SYNC0) state = S_SYNC1;
        break;
      case S_SYNC1:
        if (b == PKT_SYNC1) state = S_TYPE;
        else if (b != PKT_SYNC0) state = S_SYNC0;   // 連續兩個 0xAA 時留在 SYNC1
        break;
      case S_TYPE:
        type = b; crc = crc8_update(0, b); state = S_LEN;
        break;
      case S_LEN:
        len = b; crc = crc8_update(crc, b); idx = 0;
        if (len != expected_len(type) || len > PKT_MAX_PAYLOAD) { state = S_SYNC0; break; }
        state = (len == 0) ? S_CRC : S_PAYLOAD;
        break;
      case S_PAYLOAD:
        payload[idx++] = b; crc = crc8_update(crc, b);
        if (idx >= len) state = S_CRC;
        break;
      case S_CRC:
        state = S_SYNC0;
        if (b == crc) return true;
        crc_errors++;
        break;
    }
    return false;
  }

 private:
  enum { S_SYNC0, S_SYNC1, S_TYPE, S_LEN, S_PAYLOAD, S_CRC } state = S_SYNC0;
  uint8_t idx = 0;
  uint8_t crc = 0;
};

// 組一包完整的 frame 到 out（長度 = 5 + len），回傳總長
static inline uint8_t build_frame(uint8_t *out, uint8_t type, const uint8_t *payload, uint8_t len) {
  out[0] = PKT_SYNC0; out[1] = PKT_SYNC1; out[2] = type; out[3] = len;
  uint8_t crc = crc8_update(crc8_update(0, type), len);
  for (uint8_t i = 0; i < len; i++) { out[4 + i] = payload[i]; crc = crc8_update(crc, payload[i]); }
  out[4 + len] = crc;
  return 5 + len;
}
