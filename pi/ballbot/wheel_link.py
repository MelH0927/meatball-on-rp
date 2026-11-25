"""Pi 端跟一顆 STM32 的串列連線。"""
import time

from . import protocol as P


class WheelLink:
    def __init__(self, wheel_id, port=None, baud=115200, ser=None):
        """ser：可以塞一個假的 serial 物件（測試用）；不給就開真的 port。"""
        self.id = wheel_id
        self.port = port
        if ser is None:
            import serial  # pip install pyserial
            ser = serial.Serial(port, baud, timeout=0)
            ser.reset_input_buffer()
        self.ser = ser
        self.parser = P.PacketParser()
        self.seq = 0
        self.status = None              # 最近一次收到的 protocol.Status
        self.last_status_time = None    # time.monotonic()
        self.sent = 0
        self.received = 0
        self.wrong_id = 0
        self.version_warned = False

    def _next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def send_cmd(self, setpoint, enable, open_loop=False):
        self.ser.write(P.encode_cmd(self.id, self._next_seq(), setpoint, enable, open_loop))
        self.sent += 1

    def send_gains(self, kp, ki, kd):
        self.ser.write(P.encode_set_gains(self.id, self._next_seq(), kp, ki, kd))
        self.sent += 1

    def poll(self, now=None):
        """非阻塞：把目前收到的位元組全部吃掉，更新 self.status。回傳這次解出的 Status list。"""
        n = self.ser.in_waiting
        if not n:
            return []
        got = []
        for pkt_type, payload in self.parser.feed(self.ser.read(n)):
            if pkt_type != P.PKT_STATUS:
                continue
            st = P.decode_status(payload)
            if st.id != self.id:
                # 線插錯 port 了（例如左輪的板子接到右輪的 UART）
                self.wrong_id += 1
                continue
            if st.proto_ver != P.PROTOCOL_VERSION and not self.version_warned:
                print(f"[wheel {self.id}] 警告：韌體協定版本 {st.proto_ver} ≠ Pi 端 {P.PROTOCOL_VERSION}")
                self.version_warned = True
            self.status = st
            self.last_status_time = time.monotonic() if now is None else now
            self.received += 1
            got.append(st)
        return got

    def is_stale(self, now, timeout):
        return self.last_status_time is None or (now - self.last_status_time) > timeout

    def close(self):
        try:
            # 離開前送一包 disable，不依賴 watchdog
            self.send_cmd(0.0, enable=False)
            self.ser.flush()
        finally:
            self.ser.close()
