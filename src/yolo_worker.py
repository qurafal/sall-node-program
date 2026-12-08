import random
import threading
import time

from config import ConfigManager
from protocol import Command, decode_cam_error


def inferFrame(frame) -> tuple[int, int, int]:
    # TODO: Hubungkan ke model YOLO
    return 0, 0, 0


# --- Camera pipeline tuning constants ---
CAM_CMD_TIMEOUT_SEC = 3.0     # berapa lama menunggu ACK_CAM_DONE/ERROR
CAM_REHOME_RETRIES = 3        # percobaan homing saat startup
CAM_COOLDOWN_SEC = 0.4        # jeda singkat setelah error mekanis
CAM_SETTLE_SEC = 0.15         # jeda sebelum capture
CAM_GRAB_COUNT = 4            # jumlah grab() untuk buang frame basi


class YoLoWorker:
    def __init__(self, config_mgr: ConfigManager):
        self.config = config_mgr
        self._stop_event = threading.Event()
        self._thread = None
        self._last_invalid_warn = 0.0
        # Snapshot thread-safe untuk get_stream_counts() saat mode kamera
        self._last_stream_counts = {}
        self._counts_lock = threading.Lock()
        # State siklus motor / ACK kamera
        self._cam_event = threading.Event()
        self._cam_current_pos = None
        self._cam_error = None
        self._cap = None
        self._cam_attached_serial = None
        self._tick()

    def start(self):
        self._thread = threading.Thread(target=self._run, name="yolo_worker", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=self.config.yolo_poll_interval_sec + 1)
        self._release_cap()

    # ---------- Serial attach (camera ACK demux) ----------
    def attach_serial(self, serial):
        self._cam_attached_serial = serial
        register = getattr(serial, "register_camera_listener", None)
        if callable(register):
            try:
                register(self._on_cam_frame)
            except Exception:
                pass

    def detach_serial(self):
        self._cam_attached_serial = None

    def _on_cam_frame(self, cmd: int, payload: bytes):
        if cmd == Command.ACK_CAM_DONE:
            if payload:
                self._cam_current_pos = payload[0]
            else:
                self._cam_current_pos = None
            self._cam_error = None
        elif cmd == Command.ACK_CAM_ERROR:
            code = payload[0] if payload else 0
            self._cam_error = decode_cam_error(code)
        else:
            return
        self._cam_event.set()

    # ---------- Helpers posisi kamera ----------
    def _camera_positions(self, lanes_info):
        positions = []
        for entry in lanes_info or []:
            streams = entry.get("streams", []) if isinstance(entry, dict) else []
            if streams:
                pos = streams[0]
                if pos not in positions:
                    positions.append(pos)
        positions.sort()
        return positions

    def _streams_for_pos(self, lanes_info, pos):
        streams = []
        for entry in lanes_info or []:
            if not isinstance(entry, dict):
                continue
            entry_streams = entry.get("streams", [])
            if entry_streams and entry_streams[0] == pos:
                for sid in entry_streams:
                    if sid not in streams:
                        streams.append(sid)
        return streams

    def _send_cam(self, cmd: int, payload: bytes = b"") -> bool:
        ser = self._cam_attached_serial
        if ser is None:
            return False
        try:
            ser.send_frame(cmd, payload)
            return True
        except Exception:
            return False

    def _release_cap(self):
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None

    # ---------- Public snapshot ----------
    def get_stream_counts(self) -> dict:
        if self.config.enable_camera_yolo:
            with self._counts_lock:
                return dict(self._last_stream_counts)
        return self._legacy_stream_counts()

    def _legacy_stream_counts(self) -> dict:
        stream_counts = {}
        lanes_info = getattr(self.config, "lanes_info", []) if hasattr(self.config, "lanes_info") else []
        seen = []
        if lanes_info:
            for entry in lanes_info:
                for sid in entry.get("streams", []):
                    if sid not in seen:
                        seen.append(sid)
        if not seen:
            lanes = getattr(self.config, "lanes", {}) or {}
            seen = list(lanes.keys()) if isinstance(lanes, dict) else []
        for sid in seen:
            if random.random() > 0.8:
                stream_counts[f"S{sid}"] = {"car": 0, "motorcycle": 0, "truck": 0}
            else:
                stream_counts[f"S{sid}"] = {
                    "car": random.randint(0, 15),
                    "motorcycle": random.randint(0, 30),
                    "truck": random.randint(0, 3),
                }
        return stream_counts

    def get_dummy_vehicles(self) -> dict:
        return self.get_stream_counts()

    # ---------- Main loop ----------
    def _run(self):
        while not self._stop_event.is_set():
            try:
                self.config.reload_if_changed()
            except Exception:
                pass
            if self.config.enable_camera_yolo:
                self._camera_loop()
            else:
                self._legacy_loop()
            # Jika loop keluar karena flag berubah, lanjut iterasi berikutnya
            if self._stop_event.wait(0.2):
                break

    def _legacy_loop(self):
        while not self._stop_event.wait(self.config.yolo_poll_interval_sec):
            if self.config.enable_camera_yolo:
                return
            self._tick()

    def _dummy_loop(self):
        """Fallback saat kamera tidak tersedia: tetap hasilkan counts dummy
        (random) ke snapshot agar MasterController tetap berjalan."""
        while not self._stop_event.wait(self.config.yolo_poll_interval_sec):
            if not self.config.enable_camera_yolo:
                return
            try:
                self.config.reload_if_changed()
            except Exception:
                pass
            data = self._legacy_stream_counts()
            with self._counts_lock:
                self._last_stream_counts = data

    def _tick(self):
        self.config.reload_if_changed()
        if not self.config.is_valid:
            now = time.time()
            if now - self._last_invalid_warn >= 10:
                self._last_invalid_warn = now
                print(f"[YOLO][WARN] Konfigurasi tidak valid, mempertahankan "
                      f"siklus terakhir: {self.config.errors}")
            return
        data = self.get_stream_counts()
        with self._counts_lock:
            self._last_stream_counts = data

    # ---------- Camera loop ----------
    def _home_camera(self) -> bool:
        for attempt in range(1, CAM_REHOME_RETRIES + 1):
            if self._stop_event.is_set():
                return False
            self._cam_event.clear()
            self._cam_error = None
            self._cam_current_pos = None
            if not self._send_cam(Command.CMD_CAM_HOME):
                print("[YOLO][CAM][WARN] serial belum terhubung untuk CMD_CAM_HOME")
                return False
            if self._cam_event.wait(CAM_CMD_TIMEOUT_SEC):
                if self._cam_error is None and self._cam_current_pos == 0:
                    return True
                print(f"[YOLO][CAM] homing attempt {attempt}/{CAM_REHOME_RETRIES} "
                      f"pos={self._cam_current_pos} err={self._cam_error}")
            else:
                print(f"[YOLO][CAM][WARN] homing timeout attempt {attempt}/{CAM_REHOME_RETRIES}")
            time.sleep(0.1)
        print("[YOLO][CAM][WARN] homing gagal, melanjutkan dengan posisi saat ini")
        return False

    def _camera_loop(self):
        # 1. Lazy import cv2 + buka capture
        try:
            import cv2
        except Exception as e:
            print(f"[YOLO][CAM][WARN] cv2 tidak tersedia ({e}); fallback ke mode dummy")
            self._dummy_loop()
            return
        try:
            cap = cv2.VideoCapture(self.config.camera_index)
        except Exception as e:
            print(f"[YOLO][CAM][WARN] gagal membuat VideoCapture ({e}); fallback dummy")
            self._dummy_loop()
            return
        if not cap.isOpened():
            print(f"[YOLO][CAM][WARN] kamera index {self.config.camera_index} gagal dibuka; "
                  f"fallback dummy")
            try:
                cap.release()
            except Exception:
                pass
            self._dummy_loop()
            return
        self._cap = cap

        lanes_info = self.config.lanes_info
        positions = self._camera_positions(lanes_info)
        if not positions:
            print("[YOLO][CAM][WARN] tidak ada posisi kamera dari lanes_info; fallback dummy")
            self._release_cap()
            self._dummy_loop()
            return

        print(f"[YOLO][CAM] mode kamera aktif, posisi={positions}")
        self._home_camera()

        i = 0
        try:
            while not self._stop_event.is_set():
                # Hot-reload: keluar bila flag dimatikan
                try:
                    self.config.reload_if_changed()
                except Exception:
                    pass
                if not self.config.enable_camera_yolo:
                    print("[YOLO][CAM] enable_camera_yolo=false; keluar loop kamera")
                    return
                lanes_info = self.config.lanes_info
                positions = self._camera_positions(lanes_info)
                if not positions:
                    print("[YOLO][CAM][WARN] posisi hilang setelah reload; keluar loop kamera")
                    return
                i = i % len(positions)
                target = positions[i]

                # 2. Kirim CMD_CAM_GOTO & tunggu ACK
                self._cam_event.clear()
                self._cam_error = None
                self._cam_current_pos = None
                if not self._send_cam(Command.CMD_CAM_GOTO, bytes([target & 0xFF])):
                    print("[YOLO][CAM][WARN] serial tidak tersedia saat GOTO; re-home")
                    self._home_camera()
                    time.sleep(CAM_COOLDOWN_SEC)
                    continue

                got = self._cam_event.wait(CAM_CMD_TIMEOUT_SEC)
                if not got:
                    print(f"[YOLO][CAM][WARN] timeout GOTO target={target}; re-home")
                    self._home_camera()
                    time.sleep(CAM_COOLDOWN_SEC)
                    continue
                if self._cam_error is not None:
                    self._recover_cam_error(self._cam_error, target)
                    continue
                if self._cam_current_pos != target:
                    print(f"[YOLO][CAM][WARN] pos mismatch target={target} "
                          f"current={self._cam_current_pos}; re-home")
                    self._home_camera()
                    time.sleep(CAM_COOLDOWN_SEC)
                    continue

                # 3. Capture + infer
                time.sleep(CAM_SETTLE_SEC)
                for _ in range(CAM_GRAB_COUNT):
                    try:
                        cap.grab()
                    except Exception:
                        pass
                try:
                    ret, frame = cap.read()
                except Exception:
                    ret, frame = False, None
                if not ret or frame is None:
                    print(f"[YOLO][CAM][WARN] capture gagal pada pos {target}")
                    i = (i + 1) % len(positions)
                    continue

                motor, car, truk = inferFrame(frame)
                counts = {"car": car, "motorcycle": motor, "truck": truk}
                streams = self._streams_for_pos(lanes_info, target)
                with self._counts_lock:
                    for sid in streams:
                        self._last_stream_counts[f"S{sid}"] = dict(counts)
                print(f"[YOLO][CAM] pos={target} streams={streams} counts={counts}")

                i = (i + 1) % len(positions)
        finally:
            self._release_cap()

    def _recover_cam_error(self, err_name: str, target: int):
        if err_name == "BUSY":
            print(f"[YOLO][CAM] error BUSY pada target={target}; tunggu lalu ulangi")
            time.sleep(0.25)
            return
        if err_name == "NOT_HOMED":
            print(f"[YOLO][CAM] error NOT_HOMED pada target={target}; re-home")
            self._home_camera()
            return
        if err_name == "BAD_TARGET":
            print(f"[YOLO][CAM][WARN] error BAD_TARGET target={target}; cooldown + re-home")
            time.sleep(CAM_COOLDOWN_SEC)
            self._home_camera()
            return
        # TIMEOUT / STALL / WRONG_WAY / LIMIT_MISS / UNKNOWN(...)
        print(f"[YOLO][CAM][WARN] error {err_name} pada target={target}; cooldown + re-home")
        time.sleep(CAM_COOLDOWN_SEC)
        self._home_camera()