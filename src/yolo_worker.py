import random
import threading
import time
import numpy as np

from config import ConfigManager
from protocol import Command, decode_cam_error

MODEL_PATH = "yolo11n.pt"
CONF_THRESHOLD = 0.40
IOU_THRESHOLD = 0.45
IMG_SIZE = 640
DEVICE = "cpu"

# Kamera / YOLO (didefinisikan di kode, bukan dari config.json)
ENABLE_CAMERA_YOLO = True
CAMERA_INDEX = 2

CLASS_MOTORCYCLE = 0
CLASS_CAR = 1
CLASS_BIG_VEHICLE = 2

CLASS_NAMES = {
    CLASS_MOTORCYCLE: "motorcycle",
    CLASS_CAR: "car",
    CLASS_BIG_VEHICLE: "big_vehicle",
}

PREVIEW_COLORS = {
    CLASS_MOTORCYCLE: (0, 255, 255),   # yellow
    CLASS_CAR: (0, 255, 0),            # green
    CLASS_BIG_VEHICLE: (0, 165, 255),  # orange
}

COCO_TO_LOGICAL_CLASS: dict[int, int] = {
    3: CLASS_MOTORCYCLE,
    2: CLASS_CAR,
    5: CLASS_BIG_VEHICLE,
    7: CLASS_BIG_VEHICLE,
}
TARGET_COCO_IDS: list[int] = list(COCO_TO_LOGICAL_CLASS.keys())

_model = None
_model_lock = threading.Lock()


def _load_model():
    global _model
    with _model_lock:
        if _model is not None:
            return _model
        try:
            from ultralytics import YOLO
        except Exception as e:
            print(f"[YOLO][WARN] ultralytics tidak tersedia ({e}); fallback dummy")
            return None
        try:
            _model = YOLO(MODEL_PATH)
        except Exception as e:
            print(f"[YOLO][WARN] gagal memuat model {MODEL_PATH} ({e}); fallback dummy")
            _model = None
        return _model


def inferFrame(frame) -> tuple[int, int, int]:
    if frame is None or getattr(frame, "size", 0) == 0:
        return 0, 0, 0
    model = _load_model()
    if model is None:
        return 0, 0, 0
    try:
        results = model.predict(
            frame,
            classes=TARGET_COCO_IDS,
            conf=CONF_THRESHOLD,
            iou=IOU_THRESHOLD,
            imgsz=IMG_SIZE,
            device=DEVICE,
            verbose=False,
        )
    except Exception as e:
        print(f"[YOLO][WARN] inferensi gagal ({e}); fallback dummy")
        return 0, 0, 0
    counts = [0, 0, 0]
    for r in results or []:
        boxes = getattr(r, "boxes", None)
        if boxes is None:
            continue
        cls_list = getattr(boxes, "cls", None)
        if cls_list is None:
            continue
        try:
            for c in cls_list.tolist():
                logical = COCO_TO_LOGICAL_CLASS.get(int(c))
                if logical is not None:
                    counts[logical] += 1
        except Exception:
            continue
    return counts[0], counts[1], counts[2]


def inferFrameWithBoxes(frame) -> tuple[tuple[int, int, int], list[dict]]:
    counts = [0, 0, 0]
    detections: list[dict] = []
    if frame is None or getattr(frame, "size", 0) == 0:
        return (0, 0, 0), detections
    model = _load_model()
    if model is None:
        return (0, 0, 0), detections
    try:
        results = model.predict(
            frame,
            classes=TARGET_COCO_IDS,
            conf=CONF_THRESHOLD,
            iou=IOU_THRESHOLD,
            imgsz=IMG_SIZE,
            device=DEVICE,
            verbose=False,
        )
    except Exception as e:
        print(f"[YOLO][WARN] inferensi gagal ({e}); fallback dummy")
        return (0, 0, 0), detections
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
                logical = COCO_TO_LOGICAL_CLASS.get(int(c))
                if logical is None:
                    continue
                counts[logical] += 1
                detections.append(
                    {
                        "name": CLASS_NAMES[logical],
                        "cls": logical,
                        "box": [float(v) for v in box] if box is not None else None,
                        "conf": float(conf) if conf is not None else 0.0,
                    }
                )
        except Exception:
            continue
    return tuple(counts), detections


def _draw_preview(frame, stream_idx: int, motor: int, car: int, truk: int, detections: list[dict]) -> np.ndarray:
    import cv2

    vis = frame.copy()
    h, w = vis.shape[:2]
    bar_h = 78
    overlay = vis.copy()
    cv2.rectangle(overlay, (0, 0), (w, bar_h), (24, 24, 24), -1)
    cv2.addWeighted(overlay, 0.6, vis, 0.4, 0.0, vis)
    now = time.time()
    ts = time.strftime("%H:%M:%S") + f".{int(now * 1000) % 1000:03d}"
    lines = [
        f"Stream: S{stream_idx} ({stream_idx * 45} deg)",
        f"Capture: {ts}",
        f"motorcycle: {motor} | car: {car} | big_vehicle: {truk}",
    ]
    for i, text in enumerate(lines):
        cv2.putText(
            vis,
            text,
            (10, 22 + i * 22),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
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


# --- Camera pipeline tuning constants ---
CAM_CMD_TIMEOUT_SEC = 3.0     # berapa lama menunggu ACK_CAM_DONE/ERROR
CAM_HOME_TIMEOUT_SEC = 7.0    # batas tunggu ACK_CAM_DONE untuk CMD_CAM_HOME
CAM_REHOME_RETRIES = 3        # percobaan homing saat startup
CAM_COOLDOWN_SEC = 0.4        # jeda singkat setelah error mekanis
CAM_SETTLE_SEC = 0.15         # jeda sebelum capture
CAM_GRAB_COUNT = 4            # jumlah grab() untuk buang frame basi


class YoLoWorker:
    def __init__(self, config_mgr: ConfigManager, preview: bool = False):
        self.config = config_mgr
        self.preview = bool(preview)
        self._stop_event = threading.Event()
        self._thread = None
        self._last_invalid_warn = 0.0
        # Snapshot thread-safe untuk get_stream_counts() saat mode kamera
        self._last_stream_counts = {}
        self._counts_lock = threading.Lock()
        # Single-slot preview buffer (diisi di worker thread, dibaca di main thread)
        self._preview_lock = threading.Lock()
        self._latest_preview_frame = None
        # State siklus motor / ACK kamera
        self._cam_event = threading.Event()
        self._cam_current_pos = None
        self._cam_error = None
        # Homing status kamera (diset True hanya setelah ACK_CAM_DONE pos=0 diterima).
        self._is_homed = False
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

    def _set_preview_frame(self, vis):
        with self._preview_lock:
            self._latest_preview_frame = np.ascontiguousarray(vis.copy())

    def get_preview_frame(self):
        with self._preview_lock:
            frame = self._latest_preview_frame
            self._latest_preview_frame = None
            return frame

    # ---------- Main loop ----------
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
            # Jika loop keluar karena flag berubah, lanjut iterasi berikutnya
            if self._stop_event.wait(0.2):
                break

    def refresh_config(self):
        """Hot-reload hook dipanggil MasterController saat konfigurasi berubah."""
        try:
            self.config.reload_if_changed()
        except Exception:
            pass

    def _legacy_loop(self):
        while not self._stop_event.wait(self.config.yolo_poll_interval_sec):
            if ENABLE_CAMERA_YOLO:
                return
            self._tick()

    def _dummy_loop(self):
        """Fallback saat kamera tidak tersedia: tetap hasilkan counts dummy
        (random) ke snapshot agar MasterController tetap berjalan."""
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
                print(f"[YOLO][WARN] Konfigurasi tidak valid, mempertahankan "
                      f"siklus terakhir: {self.config.errors}")
            return
        data = self.get_stream_counts()
        with self._counts_lock:
            self._last_stream_counts = data

    # ---------- Camera loop ----------
    def _perform_home(self) -> bool:
        """Blokir hingga ESP32 melaporkan ACK_CAM_DONE (pos 0) untuk CMD_CAM_HOME.

        Mengembalikan True (dan hanya saat itu menyet _is_homed = True) jika
        ACK_CAM_DONE diterima. Menunggu serial siak terlebih dahulu sehingga
        perintah tidak pernah dikirim sebelum SerialHandler selesai membuka
        port (tidak ada CMD_CAM_HOME sebelum ESP32 siap).
        """
        # Tunggu hingga serial siap (port terbuka) sebelum mengirim perintah apa pun.
        while not self._stop_event.is_set():
            ser = self._cam_attached_serial
            if ser is not None and getattr(ser, "is_open", False):
                break
            time.sleep(0.05)
        if self._stop_event.is_set():
            return False

        for attempt in range(1, CAM_REHOME_RETRIES + 1):
            if self._stop_event.is_set():
                return False
            self._cam_event.clear()
            self._cam_error = None
            self._cam_current_pos = None
            if not self._send_cam(Command.CMD_CAM_HOME):
                print("[YOLO][CAM][WARN] serial belum terhubung untuk CMD_CAM_HOME")
                time.sleep(0.1)
                continue
            if self._cam_event.wait(CAM_HOME_TIMEOUT_SEC):
                if self._cam_error is None and self._cam_current_pos == 0:
                    self._is_homed = True
                    print("[YOLO][CAM] homing selesai (ACK_CAM_DONE pos=0)")
                    return True
                print(f"[YOLO][CAM] homing attempt {attempt}/{CAM_REHOME_RETRIES} "
                      f"pos={self._cam_current_pos} err={self._cam_error}")
            else:
                print(f"[YOLO][CAM][WARN] homing timeout attempt {attempt}/{CAM_REHOME_RETRIES}")
            time.sleep(0.1)
        self._is_homed = False
        print("[YOLO][CAM][WARN] homing gagal, posisi belum diketahui")
        return False

    def _goto_target(self, target: int) -> bool:
        """Kirim CMD_CAM_GOTO ke ``target`` dan tunggu ACK_CAM_DONE.

        Mengembalikan True hanya jika ACK_CAM_DONE diterima dengan
        ``current_pos == target``. Jika ESP32 membalas NOT_HOMED (0x01), status
        ``_is_homed`` di-Update, pesan spesifik dicatat, homing dilakukan, dan
        GOTO untuk target yang sama dikirim sekali lagi sebelum mengembalikan
        hasilnya. Error selain NOT_HOMED dibiarkan untuk diproses pemanggil.
        """
        self._cam_event.clear()
        self._cam_error = None
        self._cam_current_pos = None
        if not self._send_cam(Command.CMD_CAM_GOTO, bytes([target & 0xFF])):
            self._is_homed = False
            return False

        got = self._cam_event.wait(CAM_CMD_TIMEOUT_SEC)
        if not got:
            print(f"[YOLO][CAM][WARN] timeout GOTO target={target}; re-home")
            self._is_homed = False
            return False

        if self._cam_error is not None:
            if self._cam_error == "NOT_HOMED":
                self._is_homed = False
                print(f"[YOLO][CAM] error NOT_HOMED pada target={target}; executing CMD_CAM_HOME...")
                if self._perform_home():
                    # Ulangi GOTO untuk target yang sama setelah homing selesai.
                    self._cam_event.clear()
                    self._cam_error = None
                    self._cam_current_pos = None
                    if not self._send_cam(Command.CMD_CAM_GOTO, bytes([target & 0xFF])):
                        return False
                    got = self._cam_event.wait(CAM_CMD_TIMEOUT_SEC)
                    if not got:
                        print(f"[YOLO][CAM][WARN] timeout GOTO target={target} setelah re-home")
                        self._is_homed = False
                        return False
                    if self._cam_error is not None:
                        self._is_homed = False
                        return False
                    if self._cam_current_pos == target:
                        self._is_homed = True
                        return True
                    print(f"[YOLO][CAM][WARN] pos mismatch target={target} "
                          f"current={self._cam_current_pos} setelah re-home")
                    self._is_homed = False
                    return False
            # Error selain NOT_HOMED: biarkan caller/_recover_cam_error tangani.
            return False

        if self._cam_current_pos == target:
            self._is_homed = True
            return True
        print(f"[YOLO][CAM][WARN] pos mismatch target={target} "
              f"current={self._cam_current_pos}; re-home")
        self._is_homed = False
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
            cap = cv2.VideoCapture(CAMERA_INDEX)
        except Exception as e:
            print(f"[YOLO][CAM][WARN] gagal membuat VideoCapture ({e}); fallback dummy")
            self._dummy_loop()
            return
        if not cap.isOpened():
            print(f"[YOLO][CAM][WARN] kamera index {CAMERA_INDEX} gagal dibuka; "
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
        self._perform_home()

        i = 0
        try:
            while not self._stop_event.is_set():
                # Hot-reload: keluar bila flag dimatikan
                try:
                    self.config.reload_if_changed()
                except Exception:
                    pass
                if not ENABLE_CAMERA_YOLO:
                    print("[YOLO][CAM] kamera dinonaktifkan; keluar loop kamera")
                    return
                lanes_info = self.config.lanes_info
                positions = self._camera_positions(lanes_info)
                if not positions:
                    print("[YOLO][CAM][WARN] posisi hilang setelah reload; keluar loop kamera")
                    return
                i = i % len(positions)
                target = positions[i]

                # 2. Pastikan kamera ter-home sebelum perintah gerak.
                if not self._is_homed:
                    print(f"[YOLO][CAM] kamera belum ter-home pada target={target}; executing CMD_CAM_HOME...")
                    if not self._perform_home():
                        time.sleep(CAM_COOLDOWN_SEC)
                        continue

                # 3. Kirim CMD_CAM_GOTO & tunggu ACK (dengan recovery otomatis NOT_HOMED).
                if not self._goto_target(target):
                    # _goto_target sudah mencatat NOT_HOMED & melakukan re-home;
                    # error selain NOT_HOMED ditangani oleh _recover_cam_error.
                    if self._cam_error not in (None, "NOT_HOMED"):
                        self._recover_cam_error(self._cam_error, target)
                    time.sleep(CAM_COOLDOWN_SEC)
                    continue
                self._is_homed = True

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

                (motor, car, truk), detections = inferFrameWithBoxes(frame)
                counts_payload = {
                    "motorcycle": motor,
                    "car": car,
                    "truck": truk,
                }
                streams = self._streams_for_pos(lanes_info, target)
                with self._counts_lock:
                    for sid in streams:
                        self._last_stream_counts[f"S{sid}"] = dict(counts_payload)
                for sid in streams:
                    print(f"[YOLO][S{sid}] motorcycle : {motor}, car : {car}, big_vehicle : {truk}", flush=True)
                if self.preview:
                    try:
                        vis = _draw_preview(frame, target, motor, car, truk, detections)
                        self._set_preview_frame(vis)
                    except Exception:
                        pass

                i = (i + 1) % len(positions)
        finally:
            self._release_cap()

    def _recover_cam_error(self, err_name: str, target: int):
        if err_name == "BUSY":
            print(f"[YOLO][CAM] error BUSY pada target={target}; tunggu lalu ulangi")
            time.sleep(0.25)
            return
        if err_name == "NOT_HOMED":
            self._is_homed = False
            print(f"[YOLO][CAM] error NOT_HOMED pada target={target}; executing CMD_CAM_HOME...")
            self._perform_home()
            return
        if err_name == "BAD_TARGET":
            print(f"[YOLO][CAM][WARN] error BAD_TARGET target={target}; cooldown + re-home")
            time.sleep(CAM_COOLDOWN_SEC)
            self._perform_home()
            return
        # TIMEOUT / STALL / WRONG_WAY / LIMIT_MISS / UNKNOWN(...)
        print(f"[YOLO][CAM][WARN] error {err_name} pada target={target}; cooldown + re-home")
        time.sleep(CAM_COOLDOWN_SEC)
        self._perform_home()