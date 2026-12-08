import struct
import sys
import threading
import time
from datetime import datetime
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD = 115200
LOG_PATH = "/tmp/cam_watch.log"

HEADER = b"\xAB\xCD\xFF"
CMD_HOME = 0x70
CMD_GOTO = 0x71
ACK_DONE = 0x72
ACK_ERROR = 0x73
CMD_STATUS = 0x74
ACK_STATUS = 0x75

ERROR_NAMES = {
    0x01: "NOT_HOMED",
    0x02: "BUSY",
    0x03: "BAD_TARGET",
    0x04: "TIMEOUT",
    0x05: "STALL",
    0x06: "WRONG_WAY",
    0x07: "LIMIT_MISS",
}

STATE_NAMES = {
    0: "M_IDLE",
    1: "M_HOMING",
    2: "M_HOMING_BRAKE",
    3: "M_KICK",
    4: "M_PRIMARY",
    5: "M_AOV_APPROACH",
    6: "M_BRAKE",
    7: "M_SETTLING",
    8: "M_DONE",
    9: "M_ERROR",
}


class MotorTester:
    def __init__(self, port: str, baud: int) -> None:
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.05
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.ser.reset_input_buffer()

        self.tx_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.ack_event = threading.Event()
        self.last_ack: tuple[int, int] | None = None

        self.last_snapshot: tuple[int, int, int, int] | None = None
        self.last_status_line = "No status received yet"
        self.inline_live = False  # Toggle with 'live' command

        self.log_file = open(LOG_PATH, "w", buffering=1)
        self._log(f"=== Connected to {port} @ {baud} ===")

        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self.rx_thread.start()
        self.poll_thread.start()

    def _log(self, msg: str, force_stdout: bool = False) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        line = f"[{ts}] {msg}"
        self.log_file.write(line + "\n")
        if force_stdout or self.inline_live:
            print(f"\r{line}")

    def send_frame(self, cmd: int, payload: bytes = b"", quiet: bool = False) -> None:
        length = 1 + len(payload)
        frame = HEADER + bytes([length, cmd]) + payload
        if not quiet:
            self._log(f"TX -> {frame.hex(' ').upper()}", force_stdout=True)
        with self.tx_lock:
            self.ser.write(frame)
            self.ser.flush()

    def send_and_wait(self, cmd: int, payload: bytes = b"", timeout_s: float = 6.0) -> tuple[bool, int]:
        self.ack_event.clear()
        self.last_ack = None
        self.send_frame(cmd, payload, quiet=False)
        if not self.ack_event.wait(timeout_s):
            self._log("RX <- TIMEOUT waiting for ESP32 ACK", force_stdout=True)
            return False, -1
        ack_cmd, val = self.last_ack
        return (ack_cmd == ACK_DONE), val

    def _poll_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                self.send_frame(CMD_STATUS, quiet=True)
            except serial.SerialException:
                break
            time.sleep(0.10)  # 10 Hz live telemetry polling

    def _rx_loop(self) -> None:
        buf = bytearray()
        while not self.stop_event.is_set():
            try:
                chunk = self.ser.read(64)
            except serial.SerialException:
                break
            if not chunk:
                continue
            buf.extend(chunk)
            while True:
                idx = buf.find(HEADER)
                if idx == -1:
                    if len(buf) > 2:
                        del buf[:-2]
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < 5:
                    break
                frame_len = buf[3]
                if frame_len == 0 or frame_len > 64:
                    del buf[:3]
                    continue
                total_len = 4 + frame_len
                if len(buf) < total_len:
                    break
                pkt = bytes(buf[:total_len])
                del buf[:total_len]
                self._handle_packet(pkt)

    def _handle_packet(self, pkt: bytes) -> None:
        cmd = pkt[4]
        if cmd == ACK_STATUS and len(pkt) >= 12:
            st, cur_pos, flags, enc = struct.unpack("<BBBi", pkt[5:12])
            snap = (st, cur_pos, flags, enc)
            st_name = STATE_NAMES.get(st, f"STATE_{st}")
            homed = (flags & 0x01) != 0
            lim = (flags & 0x02) != 0
            status_str = f"state={st_name:<14} pos={cur_pos} enc={enc:<5d} homed={int(homed)} lim={int(lim)}"
            self.last_status_line = status_str
            # Log only when encoder count, state, position, or limit switch changes
            if snap != self.last_snapshot:
                self.last_snapshot = snap
                self._log(status_str, force_stdout=False)

        elif cmd == ACK_DONE:
            val = pkt[5] if len(pkt) > 5 else 0
            self._log(f"RX <- ACK_CAM_DONE (pos={val}, angle={val * 45} deg)", force_stdout=True)
            self.last_ack = (ACK_DONE, val)
            self.ack_event.set()

        elif cmd == ACK_ERROR:
            val = pkt[5] if len(pkt) > 5 else 0
            name = ERROR_NAMES.get(val, "UNKNOWN")
            self._log(f"RX <- ACK_CAM_ERROR (0x{val:02X}: {name})", force_stdout=True)
            self.last_ack = (ACK_ERROR, val)
            self.ack_event.set()

    def close(self) -> None:
        self.stop_event.set()
        self.ser.close()
        self.log_file.close()


def main() -> None:
    tester = MotorTester(PORT, BAUD)
    print(f"Live telemetry logging to {LOG_PATH}")
    print(f"Open a 2nd terminal and run:  tail -f {LOG_PATH}")
    print("Commands: home (h) | 0..7 | sweep | ccw | status (s) | live | quit (q)")

    try:
        while True:
            raw = input("\ncam> ").strip().lower()
            if raw in ("q", "quit", "exit"):
                break
            elif raw in ("h", "home"):
                tester.send_and_wait(CMD_HOME, timeout_s=7.0)
            elif raw.isdigit() and 0 <= int(raw) <= 7:
                tester.send_and_wait(CMD_GOTO, bytes([int(raw)]), timeout_s=5.0)
            elif raw == "sweep":
                ok, _ = tester.send_and_wait(CMD_HOME, timeout_s=7.0)
                if not ok:
                    continue
                for pos in list(range(1, 8)) + [0]:
                    time.sleep(1.0)
                    ok, _ = tester.send_and_wait(CMD_GOTO, bytes([pos]), timeout_s=5.0)
                    if not ok:
                        break
            elif raw == "ccw":
                for pos in (4, 2):
                    ok, _ = tester.send_and_wait(CMD_GOTO, bytes([pos]), timeout_s=5.0)
                    if not ok:
                        break
                    time.sleep(1.0)
            elif raw in ("s", "status"):
                print(f"CURRENT -> {tester.last_status_line}")
            elif raw == "live":
                tester.inline_live = not tester.inline_live
                print(f"Inline live stdout printing: {'ON' if tester.inline_live else 'OFF'}")
            else:
                print("Valid inputs: home (h) | 0..7 | sweep | ccw | status (s) | live | quit (q)")
    finally:
        tester.close()


if __name__ == "__main__":
    main()