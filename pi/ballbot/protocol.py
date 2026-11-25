"""貢丸 Pi <-> STM32 通訊協定 v1（規格見 docs/PROTOCOL.md）。

改這裡一定要同步改 docs/PROTOCOL.md 和 stm32/WheelController/protocol.h。
"""
import struct
from dataclasses import dataclass

PROTOCOL_VERSION = 1

SYNC0, SYNC1 = 0xAA, 0x55
MAX_PAYLOAD = 32

PKT_CMD = 0x01
PKT_SET_GAINS = 0x02
PKT_STATUS = 0x81

_LEN = {PKT_CMD: 8, PKT_SET_GAINS: 16, PKT_STATUS: 16}

CMD_FLAG_ENABLE = 0x01
CMD_FLAG_OPEN_LOOP = 0x02

ST_FLAG_DRIVING = 0x01
ST_FLAG_WATCHDOG = 0x02
ST_FLAG_OPEN_LOOP = 0x04
ST_FLAG_GAINS_REJECTED = 0x08

_CMD_FMT = "<BBBBf"           # id, seq, flags, reserved, setpoint
_GAINS_FMT = "<BBHfff"        # id, seq, reserved, kp, ki, kd
_STATUS_FMT = "<BBBBihhf"     # id, seq, flags, proto_ver, enc_pos, vel, pwm, setpoint


def crc8(data: bytes) -> int:
    """CRC-8/SMBUS：poly 0x07、init 0x00"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def build_frame(pkt_type: int, payload: bytes) -> bytes:
    body = bytes([pkt_type, len(payload)]) + payload
    return bytes([SYNC0, SYNC1]) + body + bytes([crc8(body)])


def encode_cmd(wheel_id: int, seq: int, setpoint: float, enable: bool, open_loop: bool = False) -> bytes:
    flags = (CMD_FLAG_ENABLE if enable else 0) | (CMD_FLAG_OPEN_LOOP if open_loop else 0)
    return build_frame(PKT_CMD, struct.pack(_CMD_FMT, wheel_id, seq & 0xFF, flags, 0, float(setpoint)))


def encode_set_gains(wheel_id: int, seq: int, kp: float, ki: float, kd: float) -> bytes:
    return build_frame(PKT_SET_GAINS, struct.pack(_GAINS_FMT, wheel_id, seq & 0xFF, 0, kp, ki, kd))


@dataclass
class Status:
    id: int
    seq: int
    flags: int
    proto_ver: int
    enc_pos: int
    vel: int
    pwm: int
    setpoint: float

    @property
    def driving(self):
        return bool(self.flags & ST_FLAG_DRIVING)

    @property
    def watchdog(self):
        return bool(self.flags & ST_FLAG_WATCHDOG)

    @property
    def open_loop(self):
        return bool(self.flags & ST_FLAG_OPEN_LOOP)

    @property
    def gains_rejected(self):
        return bool(self.flags & ST_FLAG_GAINS_REJECTED)


def encode_status(s: Status) -> bytes:
    """STM32 端才會用到；放這裡給測試 / 模擬器用"""
    return build_frame(PKT_STATUS, struct.pack(_STATUS_FMT, s.id, s.seq, s.flags, s.proto_ver,
                                               s.enc_pos, s.vel, s.pwm, s.setpoint))


class PacketParser:
    """逐位元組狀態機，行為與 protocol.h 的 PacketParser 相同。

    feed(data) 回傳這次解出的 (type, payload) list。
    """

    def __init__(self):
        self._state = 0
        self._type = 0
        self._len = 0
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes):
        out = []
        for b in data:
            st = self._state
            if st == 0:
                if b == SYNC0:
                    self._state = 1
            elif st == 1:
                if b == SYNC1:
                    self._state = 2
                elif b != SYNC0:
                    self._state = 0
            elif st == 2:
                self._type = b
                self._state = 3
            elif st == 3:
                self._len = b
                self._buf = bytearray()
                if _LEN.get(self._type) != b or b > MAX_PAYLOAD:
                    self._state = 0
                else:
                    self._state = 5 if b == 0 else 4
            elif st == 4:
                self._buf.append(b)
                if len(self._buf) >= self._len:
                    self._state = 5
            elif st == 5:
                self._state = 0
                if b == crc8(bytes([self._type, self._len]) + self._buf):
                    out.append((self._type, bytes(self._buf)))
                else:
                    self.crc_errors += 1
        return out


def decode_status(payload: bytes) -> Status:
    return Status(*struct.unpack(_STATUS_FMT, payload))


def decode_cmd(payload: bytes):
    """回傳 (id, seq, flags, setpoint)；給測試 / 模擬器用"""
    wid, seq, flags, _, sp = struct.unpack(_CMD_FMT, payload)
    return wid, seq, flags, sp
