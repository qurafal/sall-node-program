"""Simulasi race condition CMD_CAM_GOTO vs Clearance 6s.

Tanpa hardware serial: backend palsu (FakeSerial) menggantikan port ESP32.

Tujuan verifikasi:
  1. ACK_CAM_DONE yang tiba selama Clearance 6s di-routing oleh
     SerialHandler.read_frames() ke antrian kamera saat MasterController
     memanggil _drain_serial_frames(), sehingga YoLoWorker tidak kehilangan ACK.
  2. YoLoWorker tidak memicu CMD_CAM_HOME berulang hanya karena ACK tertunda
     (deteksi ACK telat vs tidak pernah dibaca).
"""
import sys
import threading
import time
from collections import deque
from types import SimpleNamespace

sys.path.insert(0, "src")

import threading as _th  # noqa: E402  (dibutuhkan untuk membuat SerialHandler manual)

from serial_handler import SerialHandler, CAM_QUEUE_MAXLEN  # noqa: E402
from yolo_worker import YoLoWorker, CAM_CMD_TIMEOUT_SEC  # noqa: E402
from master_controller import MasterController  # noqa: E402
from protocol import Command, build_frame  # noqa: E402


class FakeSerial:
    """Backend serial palsu: write() -> antrian TX; read_all() mengosongkan RX."""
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
    """Bypass SerialHandler._open() (buka port nyata); pasang FakeSerial manual."""
    sh = SerialHandler.__new__(SerialHandler)
    cfg = make_config()
    sh.config = cfg
    sh._buffer = bytearray()
    sh._write_lock = _th.Lock()
    sh._read_lock = _th.Lock()
    sh._cam_listeners = []
    sh._cam_lock = _th.Lock()
    sh._cam_queue = deque(maxlen=CAM_QUEUE_MAXLEN)
    sh._cam_event = _th.Event()
    fs = FakeSerial()
    sh.serial = fs
    sh._connected_event = _th.Event()
    sh._connected_event.set()
    return sh, fs


# ---------------------------------------------------------------------------
# Tes 1 (BUG): Clearance loop TIDAK memanggil read_frames -> ACK tertahan
# di buffer, YoLoWorker timeout meski ESP32 sudah balas. Reproduksi gejala.
# ---------------------------------------------------------------------------
def test_goto_during_clearance_without_drain_times_out():
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    finish = _th.Event()

    # Simulasi MasterController clearance 6s TANPA drain (perilaku lama/bug).
    def master_clearance_no_drain():
        deadline = time.time() + 6.0
        while time.time() < deadline and not finish.is_set():
            # sengaja TIDAK memanggil sh.read_frames()
            time.sleep(0.02)
        finish.set()

    t_master = _th.Thread(target=master_clearance_no_drain, daemon=True)
    t_master.start()

    # Simulasi ESP32 balas ACK_CAM_DONE pos=3 pada detik 1 (di tengah clearance).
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

    # Bukti gejala: ACK sudah ada di buffer (ESP32 balas), tapi tidak pernah
    # dibaca selama clearance -> _wait_cam False (kehilangan ACK).
    assert not ok, "BUG harus muncul: GOTO timeout karena ACK tidak dibaca selama clearance"
    # Setelah clearance, MasterController baru membaca dan ACK tertangkap antrian.
    sh.read_frames()
    assert sh.pop_camera_frame() is not None, "ACK seharusnya masih ada di antrian setelah dibaca"
    print(f"PASS[BUG]: GOTO timeout (no drain) selama Clearance 6s; ACK pos=3 ditemukan setelah drain")


# ---------------------------------------------------------------------------
# Tes 2 (FIX): Clearance loop memanggil drain -> ACK di-routing, GOTO sukses.
# ---------------------------------------------------------------------------
def test_goto_during_clearance_with_drain_succeeds():
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    finish = _th.Event()

    # Simulasi MasterController clearance 6s DENGAN drain (_drain_serial_frames).
    def master_clearance_with_drain():
        deadline = time.time() + 6.0
        while time.time() < deadline and not finish.is_set():
            sh.read_frames()  # drain: meng-route frame kamera ke antrian kamera
            time.sleep(0.02)
        finish.set()

    t_master = _th.Thread(target=master_clearance_with_drain, daemon=True)
    t_master.start()

    # Simulasi ESP32 balas ACK_CAM_DONE pos=3 pada detik 1 (di tengah clearance).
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

    assert ok, f"FIX: GOTO harus dapat ACK selama Clearance (terlewat {dt:.2f}s)"
    assert yolo._cam_current_pos == 3, f"pos harus 3, dapat {yolo._cam_current_pos}"
    print(f"PASS[FIX]: GOTO selama Clearance 6s mendapat ACK_CAM_DONE pos=3 dalam {dt:.2f}s")


# ---------------------------------------------------------------------------
# Tes 3 (REQ 3): ACK telat datang -> _wait_cam menangkap lewat antrian,
# tidak memicu re-home sembarangan.
# ---------------------------------------------------------------------------
def test_late_ack_captured_no_blind_rehome():
    sh, fs = make_serial_handler()
    yolo = YoLoWorker(make_config(), preview=False)
    yolo.attach_serial(sh)

    finish = _th.Event()

    def master_clearance_with_drain():
        deadline = time.time() + 6.0
        while time.time() < deadline and not finish.is_set():
            sh.read_frames()
            time.sleep(0.02)
        finish.set()

    t_master = _th.Thread(target=master_clearance_with_drain, daemon=True)
    t_master.start()

    sh.send_frame(Command.CMD_CAM_GOTO, bytes([3]))

    # ESP32 balas ACK pada detik 3.2s: tepat setelah window _wait_cam (3s)
    # tapi masih dalam clearance, sehingga masuk antrian kamera.
    def esp32_late():
        time.sleep(3.2)
        fs.inject(build_cam_frame(Command.ACK_CAM_DONE, 3))

    _th.Thread(target=esp32_late, daemon=True).start()

    t0 = time.time()
    ok = yolo._wait_cam(CAM_CMD_TIMEOUT_SEC)
    dt = time.time() - t0

    finish.set()
    t_master.join(timeout=2)

    # Setelah timeout 3s, ACK (tiba 3.2s) sudah tertangkap antrian oleh drain.
    # _wait_cam harus mengembalikan True via late-ACK check (pop_camera_frame).
    assert ok, f"late ACK harus ditangkap _wait_cam agar tidak re-home sembarangan (terlewat {dt:.2f}s)"
    print(f"PASS[REQ3]: late ACK (pos=3) ditangkap _wait_cam setelah timeout; tidak re-home sembarangan")


# ---------------------------------------------------------------------------
# Tes 4 (REQ 1): read_frames atomik di lock; dua pemanggilan bersamaan tidak
# rusak buffer / kehilangan frame.
# ---------------------------------------------------------------------------
def test_read_frames_thread_safe_no_lost_frames():
    sh, fs = make_serial_handler()
    # Isi RX dengan banyak frame kamera bergantian.
    for pos in range(8):
        fs.inject(build_cam_frame(Command.ACK_CAM_DONE, pos))
        fs.inject(build_cam_frame(Command.ACK_CAM_ERROR, pos))

    errors = []

    def reader():
        try:
            for _ in range(10):
                sh.read_frames()
                time.sleep(0.005)
        except Exception as e:  # noqa: BLE001
            errors.append(e)

    threads = [_th.Thread(target=reader, daemon=True) for _ in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(timeout=5)

    assert not errors, f"read_frames concurrent tidak boleh error: {errors}"
    # Semua frame kamera harus ter-routing ke antrian kamera (tidak hilang karena race).
    drained = []
    while True:
        f = sh.pop_camera_frame()
        if f is None:
            break
        drained.append(f)
    cam_cmds = [c for c, _ in drained]
    assert cam_cmds.count(Command.ACK_CAM_DONE) == 8, cam_cmds
    assert cam_cmds.count(Command.ACK_CAM_ERROR) == 8, cam_cmds
    print(f"PASS[REQ1]: read_frames aman diakses 4 thread bersamaan; semua {len(drained)} frame kamera di-routing ke antrian")


if __name__ == "__main__":
    test_goto_during_clearance_without_drain_times_out()
    test_goto_during_clearance_with_drain_succeeds()
    test_late_ack_captured_no_blind_rehome()
    test_read_frames_thread_safe_no_lost_frames()
    print("\nSemua simulasi selesai.")
