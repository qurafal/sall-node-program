import base64
import os
import random
import threading
import time
import numpy as np

from config import ConfigManager
from protocol import Command, decode_cam_error

MODEL_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "models", "vehicle-emergency.pt")
)
CONF_THRESHOLD = 0.40
IOU_THRESHOLD = 0.45
IMG_SIZE = 640
DEVICE = "cpu"

ENABLE_CAMERA_YOLO = True
CAMERA_INDEX = None
SCAN_MODE = "NEXT_RED"  # "NEXT_RED" (1 jalur merah berikutnya) atau "ALL_RED"

POS_TO_DIR = {0: "N", 1: "NE", 2: "E", 3: "SE", 4: "S", 5: "SW", 6: "W", 7: "NW"}

CLASS_MOTORCYCLE = 0
CLASS_CAR = 1
CLASS_BIG_VEHICLE = 2
CLASS_EMERGENCY = 3

EMERGENCY_CONF_THRESHOLD = 0.30
CAM_SCAN_INTERVAL_SEC = 0.5

CLASS_NAMES = {
    CLASS_MOTORCYCLE: "motorcycle",
    CLASS_CAR: "car",
    CLASS_BIG_VEHICLE: "big_vehicle",
    CLASS_EMERGENCY: "emergency",
}

PREVIEW_COLORS = {
    CLASS_MOTORCYCLE: (0, 255, 255),
    CLASS_CAR: (0, 255, 0),
    CLASS_BIG_VEHICLE: (0, 165, 255),
    CLASS_EMERGENCY: (0, 0, 255),
}

_model = None
_model_lock = threading.Lock()


_CLASS_NAME_MAP = {
    "motorcycle": CLASS_MOTORCYCLE,
    "car": CLASS_CAR,
    "bus": CLASS_BIG_VEHICLE,
    "truck": CLASS_BIG_VEHICLE,
    "ambulance": CLASS_EMERGENCY,
    "firetruck": CLASS_EMERGENCY,
    "police": CLASS_EMERGENCY,
}


def _map_class_name(raw_name: str):
    name = str(raw_name).strip().lower()
    return _CLASS_NAME_MAP.get(name)


def _load_model():
    global _model
    with _model_lock:
        if _model is not None:
            return _model
        print(f"[YOLO] Memuat model {MODEL_PATH} (tunggu ~15-30 detik di CPU Raspi)...", flush=True)
        try:
            from ultralytics import YOLO
        except Exception as e:
            print(f"[YOLO][WARN] ultralytics tidak tersedia ({e}); fallback dummy", flush=True)
            return None
        if not os.path.isfile(MODEL_PATH):
            print(f"[YOLO][WARN] file model tidak ditemukan di {MODEL_PATH}", flush=True)
            return None
        try:
            _model = YOLO(MODEL_PATH)
            print(f"[YOLO] Model siap: {MODEL_PATH} | classes={getattr(_model, 'names', {})}", flush=True)
        except Exception as e:
            print(f"[YOLO][WARN] gagal memuat model {MODEL_PATH} ({e})", flush=True)
            _model = None
        return _model


def inferFrameWithBoxes(frame) -> tuple[tuple[int, int, int, int], list[dict]]:
    counts = [0, 0, 0, 0]
    detections: list[dict] = []
    if frame is None or getattr(frame, "size", 0) == 0:
        return (0, 0, 0, 0), detections
    model = _load_model()
    if model is None:
        return (0, 0, 0, 0), detections
    try:
        results = model.predict(
            frame,
            conf=CONF_THRESHOLD,
            iou=IOU_THRESHOLD,
            imgsz=IMG_SIZE,
            device=DEVICE,
            verbose=False,
        )
    except Exception as e:
        print(f"[YOLO][WARN] inferensi gagal ({e})", flush=True)
        return (0, 0, 0, 0), detections

    names_map = getattr(model, "names", {}) or {}
    for r in results or []:
        boxes = getattr(r, "boxes", None)
        if boxes is None:
            continue
        cls_list = getattr(boxes, "cls", None)
        if cls_list is None:
            continue
        xyxy = getattr(boxes, "xyxy", None)
        confs = getattr(boxes, "conf", None)
        try:
            cls_values = cls_list.tolist()
            xy_values = xyxy.tolist() if xyxy is not None else [None] * len(cls_values)
            conf_values = confs.tolist() if confs is not None else [None] * len(cls_values)
            for c, box, conf in zip(cls_values, xy_values, conf_values):
                cid = int(c)
                raw_name = names_map.get(cid, str(cid)) if isinstance(names_map, dict) else (
                    names_map[cid] if 0 <= cid < len(names_map) else str(cid)
                )
                logical = _map_class_name(raw_name)
                if logical is None:
                    continue
                if logical == CLASS_EMERGENCY and (conf is None or float(conf) < EMERGENCY_CONF_THRESHOLD):
                    continue
                counts[logical] += 1
                detections.append(
                    {
                        "name": raw_name,
                        "cls": logical,
                        "box": [float(v) for v in box] if box is not None else None,
                        "conf": float(conf) if conf is not None else 0.0,
                    }
                )
        except Exception:
            continue
    return (counts[0], counts[1], counts[2], counts[3]), detections


def inferFrame(frame) -> tuple[int, int, int]:
    (motor, car, truk, _emg), _ = inferFrameWithBoxes(frame)
    return motor, car, truk


def _draw_preview(
    frame, stream_idx: int, motor: int, car: int, truk: int, emergency: int, detections: list[dict]
) -> np.ndarray:
    import cv2

    vis = frame.copy()
    h, w = vis.shape[:2]
    bar_h = 84
    overlay = vis.copy()
    cv2.rectangle(overlay, (0, 0), (w, bar_h), (24, 24, 24), -1)
    cv2.addWeighted(overlay, 0.6, vis, 0.4, 0.0, vis)
    now = time.time()
    ts = time.strftime("%H:%M:%S") + f".{int(now * 1000) % 1000:03d}"
    lines = [
        f"Stream: S{stream_idx} ({stream_idx * 45} deg)",
        f"Capture: {ts}",
        f"motor: {motor} | car: {car} | big: {truk} | emergency: {emergency}",
    ]
    for i, text in enumerate(lines):
        cv2.putText(
            vis, text, (10, 22 + i * 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
            (255, 255, 255), 1, cv2.LINE_AA,
        )
    for det in detections:
        box = det.get("box")
        if box is None:
            continue
        x1 = max(0, min(int(box[0]), w - 1))
        y1 = max(0, min(int(box[1]), h - 1))
        x2 = max(x1 + 1, min(int(box[2]), w - 1))
        y2 = max(y1 + 1, min(int(box[3]), h - 1))
        color = PREVIEW_COLORS.get(det.get("cls"), (255, 255, 255))
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        label = f"{det.get('name', '?')} {det.get('conf', 0.0):.2f}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cy = max(y1 - 6, th + 6)
        cv2.rectangle(vis, (x1, cy - th - 4), (x1 + tw + 4, cy), color, -1)
        cv2.putText(
            vis, label, (x1 + 2, cy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA
        )
    return vis


def _encode_jpeg_b64(frame, max_width: int = 640, quality: int = 75) -> tuple[str | None, int, int]:
    import cv2

    h, w = frame.shape[:2]
    img = frame
    if w > max_width:
        scale = max_width / float(w)
        img = cv2.resize(frame, (max_width, max(1, int(h * scale))), interpolation=cv2.INTER_AREA)
        h, w = img.shape[:2]
    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        return None, w, h
    return base64.b64encode(buf.tobytes()).decode("ascii"), w, h


CAM_CMD_TIMEOUT_SEC = 7.0
CAM_HOME_TIMEOUT_SEC = 5.0
CAM_REHOME_RETRIES = 2
CAM_COOLDOWN_SEC = 0.4
CAM_SETTLE_SEC = 0.20
CAM_GRAB_COUNT = 5
CAM_GOTO_MAX_FAILS = 3
# Grace period (detik) untuk menunggu ACK kamera yang tiba tepat setelah
# deadline utama (mis. MasterController baru membaca serial setelah Clearance
# 6s selesai). Mencegah re-home sembarangan hanya karena ACK terlambat.
CAM_LATE_ACK_GRACE_SEC = 0.5


class YoLoWorker:
    def __init__(self, config_mgr: ConfigManager, preview: bool = False):
        self.config = config_mgr
        self.preview = bool(preview)
        self._stop_event = threading.Event()
        self._thread = None
        self._last_invalid_warn = 0.0
        self._last_stream_counts = {}
        self._counts_lock = threading.Lock()
        self._preview_lock = threading.Lock()
        self._latest_preview_frame = None

        # Snapshot gambar base64 untuk dikirim ke dashboard web (key: "N"|"E"|"S"|"W")
        self._snapshots_lock = threading.Lock()
        self._camera_snapshots: dict[str, dict] = {}

        self._cam_event = threading.Event()
        self._cam_current_pos = None
        self._cam_error = None
        self._is_homed = False
        self._consecutive_goto_timeouts = 0
        self._cap = None
        self._cam_attached_serial = None

        self._scan_event = threading.Event()
        self._scan_lock = threading.Lock()
        self._pending_scan_targets: list[int] = []
        self._last_active_key = None
        self._last_scanned_pos: int | None = None
        self._pos_last_scan_ts: dict[int, float] = {}
        self._emergency_callback = None

    def start(self):
        self._thread = threading.Thread(target=self._run, name="yolo_worker", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        self._scan_event.set()
        if self._thread is not None:
            self._thread.join(timeout=self.config.yolo_poll_interval_sec + 2)
        self._release_cap()

    def set_emergency_callback(self, cb):
        self._emergency_callback = cb

    def get_camera_snapshots(self) -> dict[str, dict]:
        with self._snapshots_lock:
            return {k: dict(v) for k, v in self._camera_snapshots.items()}

    def notify_phase_change(self, active_streams: list[int]):
        # No-op: scan sekarang berjalan round-robin kontinu, tidak dibatasi
        # oleh pergantian fase lampu. Dipertahankan agar pemanggilan dari
        # MasterController tidak error.
        active_key = tuple(sorted(int(s) for s in (active_streams or [])))
        print(f"[YOLO][SCAN] notify_phase_change (no-op, round-robin aktif) active={active_key}", flush=True)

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
        if cmd not in (Command.ACK_CAM_DONE, Command.ACK_CAM_ERROR):
            return
        self._apply_cam_frame(cmd, payload)
        self._cam_event.set()

    def _apply_cam_frame(self, cmd: int, payload: bytes):
        """Terapkan frame kamera ke state internal (_cam_current_pos / _cam_error).

        Dipakai baik oleh _on_cam_frame (via SerialHandler.read_frames) maupun
        oleh _wait_cam (frame yang diambil dari antrian kamera SerialHandler).
        """
        if cmd == Command.ACK_CAM_DONE:
            self._cam_current_pos = payload[0] if payload else None
            self._cam_error = None
        elif cmd == Command.ACK_CAM_ERROR:
            code = payload[0] if payload else 0
            self._cam_error = decode_cam_error(code)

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

    def _wait_cam(self, timeout: float) -> bool:
        """Tunggu ACK kamera hingga timeout (plus grace period untuk ACK telat).

        Mengembalikan True jika frame kamera diterima sebelum deadline, TERUSCA
        jika ACK tiba terlambat dalam grace period (mis. MasterController baru
        membaca serial setelah Clearance 6s selesai). Frame yang diterima
        diterapkan ke state internal (_cam_current_pos / _cam_error).

        False hanya jika ACK benar-benar tidak pernah terbaca — caller tidak
        perlu memicu CMD_CAM_HOME berulang-ulang hanya karena kehilangan ACK.
        """
        ser = self._cam_attached_serial
        if ser is None:
            return bool(self._cam_event.wait(timeout))
        frame = ser.wait_camera_frame(timeout)
        if frame is not None:
            self._apply_cam_frame(frame[0], frame[1])
            return True
        # Grace period: tunggu sejenak lagi untuk ACK yang tiba tepat setelah
        # deadline utama (terjadi saat MasterController baru drain serial
        # setelah Clearance selesai).
        if CAM_LATE_ACK_GRACE_SEC > 0:
            frame = ser.wait_camera_frame(CAM_LATE_ACK_GRACE_SEC)
            if frame is not None:
                self._apply_cam_frame(frame[0], frame[1])
                print(
                    f"[YOLO][CAM][INFO] ACK kamera tiba terlambat (dalam grace "
                    f"period); tidak memicu re-home sembarangan",
                    flush=True,
                )
                return True
        print(f"[YOLO][CAM][WARN] ACK kamera tidak pernah terbaca dalam {timeout}s", flush=True)
        return False

    def _open_usb_camera(self, cv2):
        candidates = [CAMERA_INDEX] if CAMERA_INDEX is not None else list(range(10))
        for idx in candidates:
            for backend in (cv2.CAP_V4L2, cv2.CAP_ANY):
                cap = None
                try:
                    cap = cv2.VideoCapture(idx, backend)
                    if not cap.isOpened():
                        cap.release()
                        continue
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    ok_frame = False
                    for _ in range(3):
                        ret, frm = cap.read()
                        if ret and frm is not None and getattr(frm, "size", 0) > 0:
                            ok_frame = True
                            break
                        time.sleep(0.05)
                    if ok_frame:
                        print(f"[YOLO][CAM] Kamera USB terbuka di /dev/video{idx}", flush=True)
                        return cap
                    cap.release()
                except Exception:
                    if cap is not None:
                        try:
                            cap.release()
                        except Exception:
                            pass
        return None

    def _release_cap(self):
        if self._cap is not None:
            try:
                self._cap.release()
            except Exception:
                pass
            self._cap = None

    def get_stream_counts(self) -> dict:
        if ENABLE_CAMERA_YOLO:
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
            stream_counts[f"S{sid}"] = {
                "car": random.randint(0, 8),
                "motorcycle": random.randint(0, 15),
                "truck": random.randint(0, 2),
                "emergency": 0,
            }
        return stream_counts

    def get_dummy_vehicles(self) -> dict:
        return self.get_stream_counts()

    def _set_preview_frame(self, vis):
        with self._preview_lock:
            self._latest_preview_frame = np.ascontiguousarray(vis.copy())

    def get_preview_frame(self):
        with self._preview_lock:
            frame = self._latest_preview_frame
            self._latest_preview_frame = None
            return frame

    def _run(self):
        while not self._stop_event.is_set():
            try:
                self.config.reload_if_changed()
            except Exception:
                pass
            if ENABLE_CAMERA_YOLO:
                self._camera_loop()
            else:
                self._legacy_loop()
            if self._stop_event.wait(0.2):
                break

    def refresh_config(self):
        try:
            self.config.reload_if_changed()
        except Exception:
            pass
        lanes_info = getattr(self.config, "lanes_info", []) or []
        positions = set(self._camera_positions(lanes_info))
        valid_dirs = {POS_TO_DIR[p] for p in positions if p in POS_TO_DIR}
        with self._snapshots_lock:
            for k in list(self._camera_snapshots.keys()):
                if k not in valid_dirs:
                    del self._camera_snapshots[k]
        with self._scan_lock:
            self._last_active_key = None
            self._last_scanned_pos = None
            self._pos_last_scan_ts = {p: ts for p, ts in self._pos_last_scan_ts.items() if p in positions}

    def _legacy_loop(self):
        while not self._stop_event.wait(self.config.yolo_poll_interval_sec):
            if ENABLE_CAMERA_YOLO:
                return
            self._tick()

    def _dummy_loop(self):
        while not self._stop_event.wait(self.config.yolo_poll_interval_sec):
            if not ENABLE_CAMERA_YOLO:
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
                print(f"[YOLO][WARN] Konfigurasi tidak valid: {self.config.errors}")
            return
        data = self.get_stream_counts()
        with self._counts_lock:
            self._last_stream_counts = data

    def _perform_home(self) -> bool:
        ser = self._cam_attached_serial
        if ser is None or not getattr(ser, "is_open", False):
            return False

        for attempt in range(1, CAM_REHOME_RETRIES + 1):
            if self._stop_event.is_set():
                return False
            self._cam_event.clear()
            self._cam_error = None
            self._cam_current_pos = None
            if not self._send_cam(Command.CMD_CAM_HOME):
                return False
            if self._wait_cam(CAM_HOME_TIMEOUT_SEC):
                if self._cam_error is None and self._cam_current_pos == 0:
                    self._is_homed = True
                    print("[YOLO][CAM] homing selesai (ACK_CAM_DONE pos=0)", flush=True)
                    return True
                print(f"[YOLO][CAM] homing attempt {attempt}/{CAM_REHOME_RETRIES} "
                      f"pos={self._cam_current_pos} err={self._cam_error}", flush=True)
            else:
                print(f"[YOLO][CAM][WARN] homing timeout attempt {attempt}/{CAM_REHOME_RETRIES}", flush=True)
            time.sleep(0.1)
        self._is_homed = False
        print("[YOLO][CAM][WARN] motor tidak merespons homing; kamera tetap akan capture langsung", flush=True)
        return False

    def _goto_target(self, target: int) -> bool:
        self._cam_event.clear()
        self._cam_error = None
        self._cam_current_pos = None
        if not self._send_cam(Command.CMD_CAM_GOTO, bytes([target & 0xFF])):
            self._consecutive_goto_timeouts += 1
            print(f"[YOLO][CAM][WARN] gagal mengirim CMD_CAM_GOTO target={target} "
                  f"(timeout={self._consecutive_goto_timeouts}/{CAM_GOTO_MAX_FAILS})", flush=True)
            if self._consecutive_goto_timeouts >= CAM_GOTO_MAX_FAILS and self._cam_error != "BUSY":
                self._maybe_rehome(target)
            return False

        got = self._wait_cam(CAM_CMD_TIMEOUT_SEC)
        if not got:
            self._consecutive_goto_timeouts += 1
            print(f"[YOLO][CAM][WARN] timeout GOTO target={target}; tetap capture langsung "
                  f"(timeout={self._consecutive_goto_timeouts}/{CAM_GOTO_MAX_FAILS})", flush=True)
            if self._consecutive_goto_timeouts >= CAM_GOTO_MAX_FAILS and self._cam_error != "BUSY":
                self._maybe_rehome(target)
            return False

        if self._cam_error is not None:
            if self._cam_error == "NOT_HOMED":
                self._is_homed = False
                self._consecutive_goto_timeouts = 0
                if self._perform_home():
                    self._cam_event.clear()
                    self._cam_error = None
                    self._cam_current_pos = None
                    if not self._send_cam(Command.CMD_CAM_GOTO, bytes([target & 0xFF])):
                        return False
                    got = self._wait_cam(CAM_CMD_TIMEOUT_SEC)
                    if got and self._cam_error is None and self._cam_current_pos == target:
                        self._is_homed = True
                        self._consecutive_goto_timeouts = 0
                        return True
            else:
                # BUSY / STALL / dst.: jangan segera re-home.
                print(f"[YOLO][CAM][WARN] error kamera {self._cam_error} pada GOTO target={target}",
                      flush=True)
            return False

        if self._cam_current_pos == target:
            self._is_homed = True
            self._consecutive_goto_timeouts = 0
            return True

        # ACK diterima tapi posisi mismatch (kemungkinan ACK telat dari posisi
        # sebelumnya). Jangan reset _is_homed dan jangan trigger re-home;
        # cukup log peringatan dan capture langsung pada posisi saat ini.
        print(f"[YOLO][CAM][WARN] pos mismatch target={target} got={self._cam_current_pos} expected={target}",
              flush=True)
        return False

    def _maybe_rehome(self, target: int):
        """Re-home hanya jika motor tidak BUSY dan timeout berturut-turut >= limit.

        Dipanggil setelah sekumpulan GOTO timeout agar tidak memicu homing
        berulang hanya karena 1x timeout ACK (mis. selama Clearance 6s).
        """
        if self._cam_error == "BUSY":
            print(f"[YOLO][CAM] motor BUSY pada target={target}; jeda sebelum re-home",
                  flush=True)
            return
        self._is_homed = False
        self._consecutive_goto_timeouts = 0
        print(f"[YOLO][CAM] memulai re-home setelah {CAM_GOTO_MAX_FAILS} GOTO timeout "
              f"berturut-turut (target={target})", flush=True)
        self._perform_home()

    def _capture_once_at(self, cap, lanes_info, target: int):
        # Gerakkan motor bila terpasang; bila motor tidak merespons, tetap capture dari USB
        if self._is_homed:
            if not self._goto_target(target):
                # _goto_target sudah menangani _maybe_rehome; cukup capture langsung.
                pass
        elif self._perform_home():
            self._goto_target(target)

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
            print(f"[YOLO][CAM][WARN] capture gagal pada pos={target}", flush=True)
            return

        (motor, car, truk, emergency), detections = inferFrameWithBoxes(frame)
        total = motor + car + truk + emergency
        counts_payload = {
            "motorcycle": motor,
            "car": car,
            "truck": truk,
            "emergency": emergency,
        }

        streams = self._streams_for_pos(lanes_info, target)
        with self._scan_lock:
            self._last_scanned_pos = int(target)
            self._pos_last_scan_ts[int(target)] = time.time()
        with self._counts_lock:
            for sid in streams:
                self._last_stream_counts[f"S{sid}"] = dict(counts_payload)

        # Log update counts per posisi target (debug)
        counts_summary = ", ".join(
            f"S{sid}: m={self._last_stream_counts[f'S{sid}']['motorcycle']}, "
            f"c={self._last_stream_counts[f'S{sid}']['car']}, "
            f"b={self._last_stream_counts[f'S{sid}']['truck']}, "
            f"e={self._last_stream_counts[f'S{sid}']['emergency']}"
            for sid in streams
        )
        print(
            f"[YOLO][S{streams[0] if streams else target}] counts @ pos={target} | {counts_summary}",
            flush=True,
        )

        # Render bounding box ke gambar lalu simpan snapshot untuk web Live Cameras
        try:
            vis = _draw_preview(frame, target, motor, car, truk, emergency, detections)
            b64_img, out_w, out_h = _encode_jpeg_b64(vis)
            dir_key = POS_TO_DIR.get(int(target), "N")
            if b64_img:
                with self._snapshots_lock:
                    self._camera_snapshots[dir_key] = {
                        "dir": dir_key,
                        "pos": int(target),
                        "streams": list(streams),
                        "image": b64_img,
                        "width": out_w,
                        "height": out_h,
                        "boxes": detections,
                        "count": int(total),
                        "counts": dict(counts_payload),
                        "captured_at": time.strftime("%H:%M:%S"),
                        "ts": time.time(),
                    }
            if self.preview:
                self._set_preview_frame(vis)
        except Exception as e:
            print(f"[YOLO][WARN] gagal encode snapshot web: {e}", flush=True)

        # Konfirmasi emergency: jika frame pertama mendeteksi emergency > 0,
        # ambil frame tambahan di posisi yang sama dan jalankan inference ulang.
        # Panggil callback hanya jika konfirmasi juga mendeteksi emergency > 0.
        if emergency > 0 and callable(self._emergency_callback):
            # Buang buffer frame lama dengan 2-3x grab sebelum read konfirmasi
            for _ in range(3):
                try:
                    cap.grab()
                except Exception:
                    pass
            try:
                ret2, frame2 = cap.read()
            except Exception:
                ret2, frame2 = False, None

            confirmed_emergency = 0
            confirmed_detections = []
            if ret2 and frame2 is not None:
                (m2, c2, t2, e2), det2 = inferFrameWithBoxes(frame2)
                confirmed_emergency = e2
                confirmed_detections = det2

            if confirmed_emergency > 0:
                # Log detail emergency terkonfirmasi: nama kelas mentah, confidence, stream
                emg_details = []
                for det in confirmed_detections:
                    if det.get("cls") == CLASS_EMERGENCY:
                        emg_details.append(
                            f"{det.get('name', '?')} conf={det.get('conf', 0.0):.2f}"
                        )
                print(
                    f"[YOLO][EMERGENCY] Konfirmasi emergency @ pos={target} "
                    f"streams={streams} | detail={'; '.join(emg_details)}",
                    flush=True,
                )
                try:
                    self._emergency_callback(streams)
                except Exception:
                    pass
            else:
                print(
                    f"[YOLO][EMERGENCY] Deteksi awal emergency @ pos={target} "
                    f"tidak dikonfirmasi pada frame kedua (diabaikan)",
                    flush=True,
                )

    def _camera_loop(self):
        try:
            import cv2
        except Exception as e:
            print(f"[YOLO][CAM][WARN] cv2 tidak tersedia ({e}); fallback ke mode dummy", flush=True)
            self._dummy_loop()
            return

        cap = self._open_usb_camera(cv2)
        if cap is None:
            print("[YOLO][CAM][WARN] kamera USB gagal dibuka (pastikan Cheese ditutup); fallback dummy", flush=True)
            self._dummy_loop()
            return
        self._cap = cap

        _load_model()

        print("[YOLO][CAM] mode ping-pong scan aktif", flush=True)
        self._perform_home()

        scan_idx = 0
        scan_dir = 1  # 1 = maju, -1 = mundur (ping-pong)
        try:
            while not self._stop_event.is_set():
                # Ambil posisi terbaru dari config setiap iterasi (aman untuk hot-reload)
                lanes_info = getattr(self.config, "lanes_info", []) or []
                positions = self._camera_positions(lanes_info)
                if not positions:
                    print("[YOLO][CAM][WARN] tidak ada posisi kamera dari lanes_info; fallback dummy", flush=True)
                    self._release_cap()
                    self._dummy_loop()
                    return

                target, scan_idx, scan_dir = self._next_scan_target(
                    positions, scan_idx, scan_dir
                )

                if not ENABLE_CAMERA_YOLO:
                    return

                self._capture_once_at(cap, lanes_info, target)

                # Jeda antar posisi agar CPU dan bus serial tidak terlalu padat;
                # gunakan stop_event.wait agar shutdown responsif.
                if self._stop_event.wait(CAM_SCAN_INTERVAL_SEC):
                    break
        finally:
            self._release_cap()

    def _next_scan_target(self, positions: list[int], scan_idx: int, scan_dir: int):
        """Hitung target ping-pong berikutnya dan state yang diperbarui.

        Pola: 1 -> 3 -> 5 -> 7 -> 5 -> 3 -> 1 (tidak melintasi >360 derajat).
        Aman terhadap hot-reload: jika scan_idx keluar batas, reset ke awal.
        Jika hanya ada <= 1 posisi, tetap di posisi tersebut.
        """
        n = len(positions)
        if n <= 1:
            return positions[0], 0, 1
        if scan_idx < 0 or scan_idx >= n:
            scan_idx = 0
            scan_dir = 1
        # Target sekarang = posisi di scan_idx (jangan melompat ke index berikutnya
        # di pemanggilan pertama), lalu maju/mundur (ping-pong).
        target = positions[scan_idx]
        next_idx = scan_idx + scan_dir
        if next_idx >= n:
            next_idx = n - 2
            scan_dir = -1
        elif next_idx < 0:
            next_idx = 1
            scan_dir = 1
        return target, next_idx, scan_dir

    def _recover_cam_error(self, err_name: str, target: int):
        if err_name == "BUSY":
            time.sleep(0.25)
            return
        print(f"[YOLO][CAM][WARN] error motor {err_name} pada target={target}", flush=True)
        time.sleep(CAM_COOLDOWN_SEC)