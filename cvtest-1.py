from typing import List
import sys
import time
import struct
import signal
from dataclasses import dataclass
from typing import Optional, Callable, List
import serial

HEAD0, HEAD1 = 0xA5, 0x5A
MAX_PAYLOAD = 64
CMD_ECONTROL_DATA = 0x01
CMD_HEARTBEAT     = 0x02

ECONTROL_FMT  = '<IBBBBhhhhhHH'
ECONTROL_SIZE = struct.calcsize(ECONTROL_FMT)
assert ECONTROL_SIZE == 22, f"EControlData 应为 22 字节, 实际 {ECONTROL_SIZE}"


def crc8(data: bytes) -> int:
    c = 0x00
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else (c << 1) & 0xFF
    return c

@dataclass
class EcontrolData:
    timestamp_ms: int = 0
    mode: int = 0
    enemy_color: int = 0
    match_state: int = 0
    reserved: int = 0
    gimbal_yaw_cdeg: int = 0
    gimbal_pitch_cdeg: int = 0
    chassis_vx: int = 0
    chassis_vy: int = 0
    chassis_wz: int = 0
    shot_heat: int = 0
    bullet_speed: int = 0

    @classmethod
    def unpack(cls, payload: bytes) -> "EcontrolData":
        if len(payload) != ECONTROL_SIZE:
            raise ValueError(f"payload 长度 {len(payload)} != {ECONTROL_SIZE}")
        return cls(*struct.unpack(ECONTROL_FMT, payload))

    def pack(self) -> bytes:
        return struct.pack(
            ECONTROL_FMT,
            self.timestamp_ms, self.mode, self.enemy_color,
            self.match_state, self.reserved,
            self.gimbal_yaw_cdeg, self.gimbal_pitch_cdeg,
            self.chassis_vx, self.chassis_vy, self.chassis_wz,
            self.shot_heat, self.bullet_speed,
        )

    def __str__(self) -> str:
        modes  = {0: "Idle", 1: "AutoAim", 2: "SmallBuff", 3: "BigBuff"}
        matchs = {0: "Init", 1: "Run", 2: "Pause", 3: "End"}
        return (
            f"mode={modes.get(self.mode, '?')} "
            f"color={'Blue' if self.enemy_color else 'Red'} "
            f"match={matchs.get(self.match_state, '?')} "
            f"gimbal=({self.gimbal_yaw_cdeg/100:.2f}, "
            f"{self.gimbal_pitch_cdeg/100:.2f})° "
            f"chassis=({self.chassis_vx}, {self.chassis_vy}, "
            f"{self.chassis_wz/100:.2f}) "
            f"heat={self.shot_heat} v0={self.bullet_speed}"
        )

class Packet:
    def __init__(self, cmd_id: int, payload: bytes = b""):
        self.cmd_id = cmd_id
        self.payload = bytes(payload)

    def encode(self) -> bytes:
        h = bytes([HEAD0, HEAD1, len(self.payload) & 0xFF, self.cmd_id])
        body = h + self.payload
        return body + bytes([crc8(body)])

class PacketParser:
    def __init__(self):
        self._state = "HEAD0"
        self._len = 0
        self._cmd = 0
        self._payload = bytearray()
        self._raw = bytearray()
        self._ready: List["Packet"] = []
        self.ok_count = 0
        self.err_count = 0

    def feed(self,data: bytes) -> None:
        print("FEED:",data.hex(" "))
        for b in data:
            self._process_byte(b)

    def take_packets(self) -> List["Packet"]:
        out=self._ready 
        self._ready=[]
        return out

    def _process_byte(self, b: int) -> None:
        print(f"state={self._state}, byte=0x{b:02X}, len={self._len}")
        s = self._state
        if s == "HEAD0":
            if b == HEAD0: self._state = "HEAD1"
        elif s == "HEAD1":
            if b == HEAD1: self._state = "LEN"
            elif b == HEAD0: self._state = "HEAD1"   # A5 A5 5A 重同步
            else: self._state = "HEAD0"
        elif s == "LEN":
            if b == 0 or b > MAX_PAYLOAD:
                self._state = "HEAD0"; return
            self._len = b
            self._raw = bytearray([HEAD0, HEAD1, b])
            self._state = "CMD"
        elif s == "CMD":
            self._cmd = b
            self._raw.append(b)
            self._payload = bytearray()
            self._state = "DATA"
        elif s == "DATA":
            self._payload.append(b)
            self._raw.append(b)
            if len(self._payload) >= self._len:
                self._state = "CRC"
        elif s == "CRC":
            if b == crc8(bytes(self._raw)):
                self._ready.append(Packet(self._cmd, bytes(self._payload)))
                self.ok_count += 1
            else:
                self.err_count += 1
            self._state = "HEAD0"

class SerialPort:
    def __init__(self, device: str, baudrate: int = 115200):
        self.device = device
        self.baudrate = baudrate
        self._ser: Optional[serial.Serial] = None

    def open(self) -> bool:
        try:
            self._ser = serial.Serial(
                port=self.device, baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0, write_timeout=0.1,
            )
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
            return True
        except serial.SerialException as e:
            print(f"[SerialPort] 打开失败: {e}", file=sys.stderr)
            self._ser = None
            return False

    def close(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()
        self._ser = None

    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def read(self, size: int = 256) -> bytes:
        if not self.is_open():
            return b""

        try:
           n = self._ser.in_waiting
           if n > 0:
                return self._ser.read(min(n, size))
           return b""
        except serial.SerialException:
            return b""

    def write(self, data: bytes) -> int:
        if not self.is_open(): return -1
        try:
            return self._ser.write(data)
        except serial.SerialException:
            return -1

    def __enter__(self):
        self.open(); return self

    def __exit__(self, *args):
        self.close()

class EcontrolReceiver:
    def __init__(self, port: SerialPort,
                 on_data: Optional[Callable[[EcontrolData], None]] = None,
                 print_interval_ms: int = 500,
                 timeout_ms: int = 500):
        self.port = port
        self.parser = PacketParser()
        self.on_data = on_data
        self.print_interval_ms = print_interval_ms
        self.timeout_ms = timeout_ms

        self._last_data: Optional[EcontrolData] = None
        self._last_rx_mono: Optional[float] = None
        self._last_print_mono = 0.0
        self._was_alive = False
        self.rx_data_count = 0
        self.rx_heartbeat_count = 0
        self.rx_timeout_count = 0

    def poll(self) -> int:
        raw = self.port.read(256)
        if  raw: 
            print("RAW:", raw.hex(" "))
            self.parser.feed(raw)
        hit = 0
        for pkt in self.parser.take_packets():
            if pkt.cmd_id == CMD_ECONTROL_DATA and len(pkt.payload) == ECONTROL_SIZE:
                try:
                    d = EcontrolData.unpack(pkt.payload)
                except ValueError as e:
                    print(f"[Receiver] 数据错误: {e}", file=sys.stderr)
                    continue
                self._last_data = d
                self._last_rx_mono = time.monotonic()
                self.rx_data_count += 1
                hit += 1
                if self.on_data:
                    self.on_data(d)
            elif pkt.cmd_id == CMD_HEARTBEAT:
                self._last_rx_mono = time.monotonic()
                self.rx_heartbeat_count += 1
        return hit

    def tick(self) -> None:
        now = time.monotonic()

        alive = self.is_alive()
        if self._was_alive and not alive:
            print("[EControl] 链路断开 (超时)", flush=True)
            self.rx_timeout_count += 1
        elif not self._was_alive and alive:
            print("[EControl] 链路建立", flush=True)
        self._was_alive = alive

        if (now - self._last_print_mono) * 1000 >= self.print_interval_ms:
            self._print_stats()
            self._last_print_mono = now

    def is_alive(self) -> bool:
        if self._last_rx_mono is None: return False
        return (time.monotonic() - self._last_rx_mono) * 1000 < self.timeout_ms

    @property
    def last_data(self) -> Optional[EcontrolData]:
        return self._last_data

    @property
    def crc_err(self) -> int:
        return self.parser.err_count

    def _print_stats(self) -> None:
        alive = "OK" if self.is_alive() else "LOST"
        head = (
            f"[EC->Vision] link={alive} "
            f"data={self.rx_data_count} hb={self.rx_heartbeat_count} "
            f"crc_err={self.crc_err} timeout={self.rx_timeout_count}"
        )
        if self._last_data is None:
            print(f"{head} | (暂无数据)", flush=True)
        else:
            print(f"{head} | {self._last_data}", flush=True)

    def __str__(self) -> str:
        return (f"EcontrolReceiver(data={self.rx_data_count}, "
                f"hb={self.rx_heartbeat_count}, "
                f"crc_err={self.crc_err})")

class VisionState:
    def __init__(self):
        self.gimbal_yaw = 0.0
        self.gimbal_pitch = 0.0
        self.mode = 0
        self.enemy_color = 0
        self.bullet_speed = 0
        self.chassis_vx = 0
        self.chassis_vy = 0

    def update(self, d: EcontrolData) -> None:
        self.gimbal_yaw   = d.gimbal_yaw_cdeg / 100.0
        self.gimbal_pitch = d.gimbal_pitch_cdeg / 100.0
        self.mode         = d.mode
        self.enemy_color  = d.enemy_color
        self.bullet_speed = d.bullet_speed
        self.chassis_vx   = d.chassis_vx
        self.chassis_vy   = d.chassis_vy

_running = True
def _on_signal(signum, frame):
    global _running
    _running = False


def main():
    dev  = sys.argv[1] if len(sys.argv) > 1 else "COM4"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    signal.signal(signal.SIGINT, _on_signal)

    port = SerialPort(dev, baud)
    if not port.open():
        print(f"打开 {dev} 失败", file=sys.stderr)
        return 1

    state = VisionState()

    def on_data(d: EcontrolData):
        state.update(d)

    receiver = EcontrolReceiver(port, on_data=on_data,
                                print_interval_ms=500, timeout_ms=500)
    print(f"EcontrolReceiver on {dev} @ {baud}, Ctrl+C 退出", flush=True)

    try:
        while _running:
            receiver.poll()
            receiver.tick()
            time.sleep(0.005)
    finally:
        port.close()
        print(f"结束. {receiver}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
