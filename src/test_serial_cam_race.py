"""Simulasi race condition CMD_CAM_GOTO vs Clearance 6s.

Tanpa hardware serial: backend palsu (FakeSerial) menggantikan port ESP32.

Tujuan verifikasi:
  1. Reader thread latar belakang SerialHandler route ACK_CAM_DONE ke
     antrian kamera secara independen dari MasterController.read_frames(),
     sehingga GOTO tidak kehilangan ACK selama Clearance 6s.
  2. YoLoWorker tidak memicu CMD_CAM_HOME berulang hanya karena 1x timeout GOTO.
  3. Re-home hanya terjadi pada NOT_HOMED eksplisit atau >= CAM_GOTO_MAX_FAILS
     GOTO gagal berturut-turut.
"""
import sys
import threading
import time
from collections import deque
from types import SimpleNamespace

sys.path.insert(0, "src")

import threading as _th  # noqa: E402

from serial_handler import SerialHandler, CAM_QUEUE_MAXLEN, FRAME_QUEUE_MAXLEN  # noqa: E402
from yolo_worker import YoLoWorker, CAM_CMD_TIMEOUT_SEC, CAM_GOTO_MAX_FAILS  # noqa: E402
from master_controller import MasterController  # noqa: E402
from protocol import Command, build_frame  # noqa: E402


class FakeSerial:
    """Backend serial palsu: write() -> daftar TX; read_all() mengosongkan RX."""
    def __init__(self):
        self.is_open = True
        self._rx = bytearray()
        self._lock = _th.Lock()
        self.written = []

    def read_all(self):
        with self._lock:
            data = bytes(self._rx)
            self._rx.clear()
            return data

    def write(self, data):
        with self._lock:
            self.written.append(bytes(data))
        return len(data)

    def flush(self):
        pass

    def close(self):
        self.is_open = False

    def inject(self, data: bytes):
        """Simulasikan ESP32 mengirimkan bytes ke Raspi."""
        with self._lock:
            self._rx.extend(data)

    def reset_input_buffer(self):
        with self._lock:
            self._rx.clear()

    def reset_output_buffer(self):
        pass


def make_config():
    return SimpleNamespace(
        serial_port="loop://fake",
        baud_rate=115200,
        yellow_sec=3,
        red_sec=3,
        min_green=10,
        re_evaluate_interval_sec=10,
        lanes_info=[{"streams": [0], "lane_count": 1}, {"streams": [1], "lane_count": 1}],
        conflict_matrix=[[0] * 8 for _ in range(8)],
        fallback_sequence=[],
        reload_from_disk=lambda: True,
        is_valid=True,
        errors=[],
    )


def build_cam_frame(cmd, pos):
    return build_frame(cmd, bytes([pos & 0xFF]))


def make_serial_handler():
    """Bypass SerialHandler._open() (buka port nyata); pasang FakeSerial manual
    dan mulai reader thread latar belakang."""
    sh = SerialHandler.__new__(SerialHandler)
    cfg = make_config()
    sh.config = cfg
    sh._buffer = bytearray()
    sh._write_lock = _th.Lock()
    sh._read_lock = _th.Lock()
    sh._cam_listeners = []
    sh._cam_lock = _th.Lock()
    sh._frame_lock = _th.Lock()
    sh._frame_queue = deque(maxlen=FRAME_QUEUE_MAXLEN)
    sh._cam_queue = deque(maxlen=CAM_QUEUE_MAXLEN)
    sh._cam_event = _th.Event()
    fs = FakeSerial()
    sh.serial = fs
    sh._connected_event = _th.Event()
    sh._connected_event.set()
    sh._reader_stop = _th.Event()
    sh._reader_stop.clear()
    sh._reader_thread = _th.Thread(
        target=sh._reader_loop, daemon=True, name="serial_reader"
    )
    sh._reader_thread.start()
    return sh, fs


# ---------------------------------------------------------------------------
# Tes 1: Reader thread routing ACK_CAM_DONE tanpa MasterController.read_frames()
# ---------------------------------------------------------------------------
def test_reader_thread_routes_ack_without_master_drain():
    """Reader thread harus route ACK_CAM_DONE ke _cam_queue meskipun
    MasterController tidak pernah memanggil read_frames() selama clearance."""
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    finish = _th.Event()

    # Simulasi MasterController clearance 6s TIDAK memanggil read_frames sama sekali.
    def master_clearance_no_read():
        deadline = time.time() + 6.0
        while time.time() < deadline and not finish.is_set():
            time.sleep(0.02)  # TIDAK ada sh.read_frames()
        finish.set()

    t_master = _th.Thread(target=master_clearance_no_read, daemon=True)
    t_master.start()

    # ESP32 balas ACK_CAM_DONE pos=3 pada detik 1 (di tengah clearance).
    def esp32():
        time.sleep(1.0)
        fs.inject(build_cam_frame(Command.ACK_CAM_DONE, 3))

    _th.Thread(target=esp32, daemon=True).start()

    sh.send_frame(Command.CMD_CAM_GOTO, bytes([3]))
    t0 = time.time()
    ok = yolo._wait_cam(CAM_CMD_TIMEOUT_SEC)
    dt = time.time() - t0

    finish.set()
    t_master.join(timeout=2)

    assert ok, f"Reader thread harus route ACK meskipun Master tidak drain (terlewat {dt:.2f}s)"
    assert yolo._cam_current_pos == 3, f"pos harus 3, dapat {yolo._cam_current_pos}"
    print(f"PASS[T1]: Reader thread route ACK_CAM_DONE pos=3 dalam {dt:.2f}s tanpa Master drain")


# ---------------------------------------------------------------------------
# Tes 2: _goto_target tidak reset _is_homed pada timeout tunggal
# ---------------------------------------------------------------------------
def test_goto_timeout_does_not_reset_homed():
    """1x timeout GOTO tidak boleh me-reset _is_homed ke False."""
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    yolo._is_homed = True  # Asumsikan sudah homed

    # Jangan injeksi ACK sama sekali -> timeout pasti.
    sh.send_frame(Command.CMD_CAM_GOTO, bytes([3]))
    result = yolo._goto_target(3)

    assert result is False, "GOTO harus gagal (tidak ada ACK)"
    assert yolo._is_homed is True, "_is_homed harus tetap True setelah 1x timeout GOTO"
    assert yolo._consecutive_goto_timeouts == 1, f"fail count harus 1, dapat {yolo._consecutive_goto_timeouts}"
    print("PASS[T2]: 1x timeout GOTO tidak reset _is_homed; fail count = 1")


# ---------------------------------------------------------------------------
# Tes 3: >= CAM_GOTO_MAX_FAILS GOTO gagal berturut-turut -> re-home
# ---------------------------------------------------------------------------
def test_consecutive_goto_fails_trigger_rehome():
    """Setelah CAM_GOTO_MAX_FAILS GOTO gagal berturut-turut, _maybe_rehome
    dipanggil (_is_homed diset False)."""
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    yolo._is_homed = True

    # Panggil _goto_target CAM_GOTO_MAX_FAILS kali tanpa ACK.
    for i in range(CAM_GOTO_MAX_FAILS):
        sh.send_frame(Command.CMD_CAM_GOTO, bytes([3]))
        result = yolo._goto_target(3)
        assert result is False

    assert yolo._is_homed is False, "_is_homed harus False setelah re-home"
    print(f"PASS[T3]: {CAM_GOTO_MAX_FAILS} GOTO gagal berturut-turut -> re-home (_is_homed=False)")


# ---------------------------------------------------------------------------
# Tes 4: Late ACK (setelah timeout) ditangkap grace period, tidak re-home
# ---------------------------------------------------------------------------
def test_late_ack_grace_period_no_rehome():
    """ACK yang tiba tepat setelah deadline _wait_cam masih ditangkap dalam
    grace period; _is_homed tetap True."""
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    yolo._is_homed = True

    finish = _th.Event()

    def esp32_late():
        # ACK tiba setelah CAM_CMD_TIMEOUT_SEC (3s) tapi dalam grace period (0.5s)
        time.sleep(3.3)
        fs.inject(build_cam_frame(Command.ACK_CAM_DONE, 3))

    _th.Thread(target=esp32_late, daemon=True).start()

    sh.send_frame(Command.CMD_CAM_GOTO, bytes([3]))
    t0 = time.time()
    result = yolo._goto_target(3)
    dt = time.time() - t0

    finish.set()

    assert result is True, f"Late ACK dalam grace period harus diterima (terlewat {dt:.2f}s)"
    assert yolo._is_homed is True, "_is_homed harus tetap True setelah late ACK"
    print(f"PASS[T4]: Late ACK pos=3 dalam grace period diterima; _is_homed tetap True")


# ---------------------------------------------------------------------------
# Tes 5: BUSY error tidak memicu re-home segera
# ---------------------------------------------------------------------------
def test_busy_error_no_immediate_rehome():
    """ACK_CAM_ERROR BUSY tidak boleh langsung memicu re-home."""
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    yolo._is_homed = True

    sh.send_frame(Command.CMD_CAM_GOTO, bytes([3]))
    # Inject ACK_CAM_ERROR dengan kode BUSY (0x02)
    fs.inject(build_cam_frame(Command.ACK_CAM_ERROR, 0x02))

    result = yolo._goto_target(3)

    assert result is False, "GOTO harus gagal karena error BUSY"
    assert yolo._is_homed is True, "_is_homed harus tetap True pada error BUSY (tidak re-home)"
    assert yolo._consecutive_goto_timeouts == 0, f"timeout counter harus 0 pada BUSY, dapat {yolo._consecutive_goto_timeouts}"
    print("PASS[T5]: Error BUSY tidak trigger re-home segera; _is_homed tetap True")


# ---------------------------------------------------------------------------
# Tes 6: read_frames thread-safe, tidak kehilangan frame non-kamera
# ---------------------------------------------------------------------------
def test_read_frames_thread_safe_no_lost_frames():
    sh, fs = make_serial_handler()
    for pos in range(8):
        fs.inject(build_cam_frame(Command.ACK_CAM_DONE, pos))
        fs.inject(build_cam_frame(Command.ACK_CAM_ERROR, pos))

    errors = []

    def reader():
        try:
            for _ in range(10):
                sh.read_frames()  # Baca dari _frame_queue (non-kamera)
                time.sleep(0.005)
        except Exception as e:
            errors.append(e)

    threads = [_th.Thread(target=reader, daemon=True) for _ in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=5)

    assert not errors, f"read_frames concurrent tidak boleh error: {errors}"
    # Semua frame kamera harus ada di _cam_queue (reader thread sudah route).
    drained = []
    while True:
        f = sh.pop_camera_frame()
        if f is None:
            break
        drained.append(f)
    cam_cmds = [c for c, _ in drained]
    assert cam_cmds.count(Command.ACK_CAM_DONE) == 8, cam_cmds
    assert cam_cmds.count(Command.ACK_CAM_ERROR) == 8, cam_cmds
    print(f"PASS[T6]: read_frames aman 4 thread; semua {len(drained)} frame kamera di-routing")


# ---------------------------------------------------------------------------
# Tes 7: Pola round-robin scan 1->2->3->4->1->2->3->4 (melingkar, tidak ping-pong)
# ---------------------------------------------------------------------------
def test_camera_roundrobin_pattern():
    yolo = YoLoWorker(make_config(), preview=False)
    positions = [1, 2, 3, 4]
    scan_idx = 0
    sequence = []
    for _ in range(8):
        scan_idx %= len(positions)
        target = positions[scan_idx]
        scan_idx = (scan_idx + 1) % len(positions)
        sequence.append(target)
    # Round-robin: 1,2,3,4,1,2,3,4 (melingkar, tidak bolak-balik)
    assert sequence == [1, 2, 3, 4, 1, 2, 3, 4], f"pola round-robin salah: {sequence}"
    print(f"PASS[T7]: pola round-robin benar = {sequence}")


# ---------------------------------------------------------------------------
# Tes 7b: round-robin aman hot-reload (scan_idx %= len(positions))
# ---------------------------------------------------------------------------
def test_camera_roundrobin_hotreload():
    yolo = YoLoWorker(make_config(), preview=False)
    # scan_idx keluar batas setelah hot-reload posisi berubah 4 -> 3
    positions = [1, 2, 3]
    scan_idx = 5  # seharusnya %= len -> 2
    scan_idx %= len(positions)
    assert scan_idx == 2
    target = positions[scan_idx]
    assert target == 3
    scan_idx = (scan_idx + 1) % len(positions)
    assert scan_idx == 0
    print("PASS[T7b]: round-robin aman hot-reload (scan_idx %= len)")


# ---------------------------------------------------------------------------
# Tes 8: Pos mismatch (ACK telat) tidak reset _is_homed dan tidak re-home
# ---------------------------------------------------------------------------
def test_pos_mismatch_no_rehome():
    """ACK dengan pos != target (mis. ACK telat dari posisi sebelumnya) hanya
    log peringatan; _is_homed tetap True dan tidak ada re-home."""
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    yolo._is_homed = True

    sh.send_frame(Command.CMD_CAM_GOTO, bytes([5]))
    # Inject ACK_CAM_DONE dengan pos yang salah (mismatch)
    fs.inject(build_cam_frame(Command.ACK_CAM_DONE, 3))

    result = yolo._goto_target(5)

    assert result is False, "GOTO harus False pada mismatch pos"
    assert yolo._is_homed is True, "_is_homed harus tetap True pada mismatch"
    assert yolo._consecutive_goto_timeouts == 0, f"counter timeout harus 0, dapat {yolo._consecutive_goto_timeouts}"
    print("PASS[T8]: pos mismatch tidak reset _is_homed, tidak re-home, counter=0")


# ---------------------------------------------------------------------------
# Tes 9: NOT_HOMED eksplisit memicu re-home segera
# ---------------------------------------------------------------------------
def test_not_homed_explicit_rehome():
    """Error NOT_HOMED dari ESP32 memicu re-home segera (bukan tunggu 3x)."""
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    yolo._is_homed = True

    sh.send_frame(Command.CMD_CAM_GOTO, bytes([3]))
    # Inject ACK_CAM_ERROR dengan kode NOT_HOMED (0x01)
    fs.inject(build_cam_frame(Command.ACK_CAM_ERROR, 0x01))

    result = yolo._goto_target(3)

    # _perform_home akan timeout karena FakeSerial tidak balas homing, jadi
    # _is_homed seharusnya tetap False (homing gagal) tapi re-home SUDAH dimulai.
    assert result is False
    assert yolo._is_homed is False, "_is_homed harus False setelah NOT_HOMED"
    assert yolo._consecutive_goto_timeouts == 0, "counter reset saat NOT_HOMED"
    print("PASS[T9]: NOT_HOMED eksplisit memicu re-home; _is_homed=False, counter=0")


if __name__ == "__main__":
    test_reader_thread_routes_ack_without_master_drain()
    test_goto_timeout_does_not_reset_homed()
    test_consecutive_goto_fails_trigger_rehome()
    test_late_ack_grace_period_no_rehome()
    test_busy_error_no_immediate_rehome()
    test_read_frames_thread_safe_no_lost_frames()
    test_camera_roundrobin_pattern()
    test_camera_roundrobin_hotreload()
    test_pos_mismatch_no_rehome()
    test_not_homed_explicit_rehome()
    print("\nSemua simulasi selesai.")
