import threading
import time
import psutil
from enum import Enum

import serial

from protocol import (
    Command,
    MasterState,
    ManualColor,
    build_frame,
    encode_init,
    encode_set_stream,
    pack_conflict_matrix,
)


POLL_INTERVAL_SEC = 0.02
RECONNECT_DELAY_SEC = 2.0

# Default-off: set True to enable raw serial TX/RX byte dumps for debugging.
DEBUG_SERIAL = False

# Clearance guard margin to absorb OS scheduling / ESP32 millis() drift so the slave
# is guaranteed to have reached DISABLED_RED before Fase 2 (GREEN) begins.
CLEARANCE_GUARD_SEC = 0.15

# Bounded retry on ACK_REJECTED when granting GREEN in STREAM_TRANSITION Fase 2.
TRANSITION_MAX_ATTEMPTS = 3
TRANSITION_RETRY_INTERVAL_SEC = 0.2
# After this many consecutive failed transition cycles, escalate to FAULT.
TRANSITION_MAX_CONSECUTIVE_FAILURES = 2

# Emergency preemption configuration
EMERGENCY_PREEMPT_DURATION_SEC = 15
EMERGENCY_COOLDOWN_SEC = 15.0


class AckStatus(Enum):
    MATCHED = "matched"
    REJECTED = "rejected"
    TIMEOUT = "timeout"
    NO_SERIAL = "no_serial"
    ERROR = "error"


class MasterController:
    def __init__(self, config_mgr, serial_handler_factory=None, yolo_worker=None, command_processor=None):
        self.config = config_mgr
        self.serial = None
        self._serial_factory = serial_handler_factory
        self.yolo_worker = yolo_worker
        self.command_processor = command_processor
        if self.yolo_worker is not None and hasattr(self.yolo_worker, "set_emergency_callback"):
            self.yolo_worker.set_emergency_callback(self._on_emergency_detected)
        self.state = MasterState.INIT_CLOUD
        self._running = True
        self._lock = threading.Lock()
        self.streams = {}  # stream_id (0-7) -> info, keyed by Physical sid
        self.active_streams = set()  # Stream IDs present across config["lanes"]
        self.stream_lane_count = {}  # sid -> lane_count dari config["lanes"]
        self.conflict_matrix = [[0] * 8 for _ in range(8)]  # 8x8
        self.active_set = []
        self.min_green = getattr(config_mgr, "min_green", 10)
        self._state_entered_at = time.time()
        self._last_heartbeat = 0.0
        self._last_re_evaluate = 0.0
        self._last_min_green_warn = 0.0
        self.ambulance_detected = False
        # stream yang benar-benar sedang GREEN di sisi slave (authority untuk
        # menentukan perlu-tidaknya RED/GREEN ulang saat transisi)
        self.green_streams = set()
        # track active stream end times
        self.stream_expires = {}  # stream_id -> expires_at
        # look-ahead state
        self.next_active_set = []
        self.next_streams_info = {}
        self._lookahead_computed = False
        self._current_phase_active = []
        # active set sebelum re_evaluate() menimpanya (untuk fase RED)
        self._prev_active_before_transition = []
        # Track consecutive failed transition cycles for escalation
        self._consecutive_transition_failures = 0
        # hot-reload
        self._pending_config_reload = False
        self._reload_lock = threading.Lock()
        self._config_generation = getattr(config_mgr, "generation", 0)
        self._last_config_check = 0.0
        try:
            self.re_evaluate_interval_sec = float(config_mgr.re_evaluate_interval_sec)
        except Exception:
            self.re_evaluate_interval_sec = 10.0
        try:
            self.min_green = int(config_mgr.min_green)
        except Exception:
            self.min_green = 10
        # Next-active-set override (thread-safe via self._lock):
        # {"streams": list[int], "duration_sec": int|None, "immediate": bool}
        self._forced_next_set: dict | None = None

        # Seed per-stream state from config["lanes"]
        self._refresh_streams_from_config()

        # --- Manual / Preemption / Test Lamps state ---
        self._requested_mode: str | None = None  # "AUTO" or "MANUAL"
        self._requested_preemption: dict | None = None  # {"streams": [], "duration_sec": int|None}
        self._emergency_cooldown: dict[tuple[int, ...], float] = {}  # target_key -> last_trigger_time
        self._requested_resync = False
        self._preempt_streams: list[int] = []
        self._preempt_duration_sec: int | None = None
        self._preempt_start_time: float = 0.0
        self._preempt_phase = "IDLE"  # IDLE, CLEARING, HOLDING, EXITING
        # Lamp shadow tracker: stream_id -> "RED"|"YELLOW"|"GREEN"|"OFF"
        self._lamp_colors: dict[int, str] = {i: "OFF" for i in range(8)}
        # Activity logs for telemetry
        self._activity_logs: list[str] = []
        self._max_logs = 20
        # Test lamps state
        self._test_lamps_active = False
        self._test_lamps_stream = 0
        self._test_lamps_color_idx = 0
        self._test_lamps_last_step = 0.0
        self._test_lamps_step_ms = 500

    def _log_activity(self, msg: str):
        timestamp = time.strftime("%H:%M:%S")
        self._activity_logs.append(f"[{timestamp}] {msg}")
        if len(self._activity_logs) > self._max_logs:
            self._activity_logs = self._activity_logs[-self._max_logs:]

    def _on_emergency_detected(self, streams):
        if not streams:
            print("[MASTER][EMERGENCY] Trigger diabaikan: streams kosong", flush=True)
            return

        # State guard: tidak boleh memicu preemption dari state ini
        forbidden = (
            MasterState.MANUAL,
            MasterState.INIT_CLOUD,
            MasterState.INIT_HARDWARE,
            MasterState.FAULT,
            MasterState.PREEMPTION,
        )
        if self.state in forbidden:
            print(
                f"[MASTER][EMERGENCY] Trigger diabaikan (state guard): state={self.state.value}, "
                f"streams={[f'S{s}' for s in streams]}",
                flush=True,
            )
            return

        # Cooldown per kombinasi stream target
        now = time.monotonic()
        target_key = tuple(sorted(set(int(s) for s in streams)))
        last = self._emergency_cooldown.get(target_key, 0.0)
        if now - last < EMERGENCY_COOLDOWN_SEC:
            print(
                f"[MASTER][EMERGENCY] Trigger diabaikan (cooldown): streams={[f'S{s}' for s in target_key]} "
                f"sisa {EMERGENCY_COOLDOWN_SEC - (now - last):.1f}s",
                flush=True,
            )
            return

        # Conflict filter: hapus stream yang saling konflik dalam satu set preemption
        filtered = []
        for sid in target_key:
            conflict = False
            for other in filtered:
                if 0 <= sid < 8 and 0 <= other < 8:
                    if self.conflict_matrix[sid][other] or self.conflict_matrix[other][sid]:
                        conflict = True
                        break
            if conflict:
                print(
                    f"[MASTER][EMERGENCY] Stream S{sid} difilter (konflik) dari preemption set",
                    flush=True,
                )
            else:
                filtered.append(sid)

        if not filtered:
            print(
                f"[MASTER][EMERGENCY] Trigger diabaikan (conflict filter): semua stream konflik, "
                f"streams={[f'S{s}' for s in target_key]}",
                flush=True,
            )
            return

        # Tulis cooldown hanya saat benar-benar request preemption
        self._emergency_cooldown[target_key] = now

        print(
            f"[MASTER][EMERGENCY] Kendaraan darurat terkonfirmasi pada {[f'S{s}' for s in filtered]} "
            f"-> memicu preemption",
            flush=True,
        )
        self.trigger_preemption(filtered, EMERGENCY_PREEMPT_DURATION_SEC)

    def _update_lamp_color(self, stream_id: int, color: str):
        if 0 <= stream_id <= 7:
            self._lamp_colors[stream_id] = color

    def _update_lamp_colors_from_manual(self, stream_id: int, color_value: int):
        color_map = {
            ManualColor.RED: "RED",
            ManualColor.YELLOW: "YELLOW",
            ManualColor.GREEN: "GREEN",
            ManualColor.OFF: "OFF",
        }
        self._update_lamp_color(stream_id, color_map.get(color_value, "RED"))

    def _update_lamp_colors_auto_transition(self, outgoing: set, targets: list, y_sec: int):
        target_set = set(targets)
        for sid in outgoing:
            self._update_lamp_color(sid, "YELLOW")
        for sid in target_set:
            self._update_lamp_color(sid, "GREEN")
        for sid in range(8):
            if sid not in outgoing and sid not in target_set:
                self._update_lamp_color(sid, "OFF")

    @property
    def serial_connected(self):
        return self.serial is not None and self.serial.is_open

    def stop(self):
        self._running = False

    def request_config_reload(self):
        with self._reload_lock:
            self._pending_config_reload = True
        print("[MASTER] Config reload requested")

    def _consume_reload_request(self) -> bool:
        with self._reload_lock:
            if self._pending_config_reload:
                self._pending_config_reload = False
                return True
        return False

    def _refresh_runtime_from_config(self):
        try:
            self.min_green = int(self.config.min_green)
        except Exception:
            pass
        try:
            self.re_evaluate_interval_sec = float(self.config.re_evaluate_interval_sec)
        except Exception:
            pass

    def _refresh_streams_from_config(self):
        """Bangun active_streams & stream_lane_count dari config["lanes"], lalu seed self.streams per sid.

        self.streams tetap dict[int, dict] keyed by Physical sid (0..7) — tidak pernah dikompak
        menjadi list, sehingga ID non-contig tetap aman dari IndexError.
        """
        active = set()
        lane_count_map = {}
        try:
            lanes_info = self.config.lanes_info or []
        except Exception:
            lanes_info = []
        for entry in lanes_info:
            try:
                lc = int(entry.get("lane_count", 1))
            except Exception:
                lc = 1
            if lc < 1:
                lc = 1
            for sid_raw in entry.get("streams", []):
                try:
                    sid = int(sid_raw)
                except Exception:
                    continue
                if 0 <= sid <= 7:
                    active.add(sid)
                    lane_count_map[sid] = lc
        self.active_streams = active
        self.stream_lane_count = lane_count_map
        # Seed self.streams keyed by sid, mempertahankan queue/green_time/max_wait dari entry lama
        new_streams = {}
        for sid in active:
            prev = self.streams.get(sid, {})
            new_streams[sid] = {
                "queue": prev.get("queue", 0),
                "lane_count": lane_count_map.get(sid, 1),
                "max_wait": prev.get("max_wait", 0),
                "green_time": prev.get("green_time"),
            }
        self.streams = new_streams

    def _enabled_mask(self) -> int:
        """Bitmask stream yang diizinkan menyala dari daftar active_streams (0..7)."""
        mask = 0
        for sid in self.active_streams:
            try:
                mask |= (1 << int(sid)) & 0xFF
            except Exception:
                continue
        return mask & 0xFF

    def _send_heartbeat_keepalive(self):
        try:
            self._send(Command.CMD_HEARTBEAT, clear_rx=False)
            self._last_heartbeat = time.time()
            return True
        except Exception as e:
            print(f"[MASTER][ERR] heartbeat during reload: {e}")
            return False

    def _perform_config_reload(self):
        print("[MASTER][RELOAD] Memulai prosedur hot-reload konfigurasi")
        with self._lock:
            self._forced_next_set = None
        affected = sorted(set(self.active_set) | set(self.green_streams))
        if affected:
            print(f"[MASTER][RELOAD] Mematikan stream aktif: {[f'S{s}' for s in affected]}")
            for sid in affected:
                try:
                    self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x00]))
                    st = self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
                    if st != AckStatus.MATCHED:
                        print(f"[MASTER][RELOAD] ACK RED S{sid}: {st.value}")
                except Exception as e:
                    print(f"[MASTER][RELOAD][ERR] Gagal RED S{sid}: {e}")
                    self._enter(MasterState.FAULT)
                    return
            self.green_streams.clear()
            self.stream_expires.clear()
            self.active_set = []
            self.next_active_set = []
            self._prev_active_before_transition = []

            try:
                y_sec = int(self.config.yellow_sec)
                r_sec = int(self.config.red_sec)
            except Exception:
                y_sec, r_sec = 0, 0
            clearance = max(0, y_sec + r_sec)
            if clearance > 0:
                print(f"[MASTER][RELOAD] Menunggu clearance aman {clearance}s (y={y_sec}, r={r_sec}) dengan heartbeat")
                deadline = time.time() + clearance
                while self._running:
                    now = time.time()
                    if now - self._last_heartbeat >= 1.0:
                        if not self._send_heartbeat_keepalive():
                            self._enter(MasterState.FAULT)
                            return
                    self._drain_serial_frames()
                    rem = deadline - now
                    if rem <= 0:
                        break
                    time.sleep(min(0.05, rem))
        else:
            self.green_streams.clear()
            self.stream_expires.clear()
            self.active_set = []
            self.next_active_set = []
            self._prev_active_before_transition = []

        try:
            ok = self.config.reload_from_disk()
        except Exception as e:
            print(f"[MASTER][RELOAD][ERR] Exception reload config: {e}")
            ok = False
        if not ok:
            print(f"[MASTER][RELOAD][ERR] Reload gagal/invalid: {getattr(self.config, 'errors', [])}")
            self._enter(MasterState.FAULT)
            return

        self._refresh_runtime_from_config()
        self._refresh_streams_from_config()
        self.load_cloud_config()
        self._config_generation = getattr(self.config, "generation", self._config_generation)
        self._reset_phase_state()
        self._lookahead_computed = False
        if self.yolo_worker is not None and hasattr(self.yolo_worker, "refresh_config"):
            try:
                self.yolo_worker.refresh_config()
            except Exception:
                pass

        try:
            self._send(Command.CMD_RESYNC)
        except Exception:
            pass
        print("[MASTER][RELOAD] Konfigurasi diterapkan, transisi ke INIT_HARDWARE")
        self._enter(MasterState.INIT_HARDWARE)

    # ---------- Cloud ----------
    def load_cloud_config(self):
        cfg = {}
        try:
            cfg = getattr(self.config, "fetch_cloud", lambda: {})()
        except Exception:
            cfg = {}

        streams_raw = cfg.get("streams", {}) if isinstance(cfg, dict) else {}
        cloud_by_sid = {}
        try:
            if isinstance(streams_raw, list):
                stream_list_ordered = streams_raw
            elif isinstance(streams_raw, dict):
                items = []
                for k, v in streams_raw.items():
                    try:
                        if isinstance(k, str) and k.startswith(('0x', '0X')):
                            ik = int(k, 16)
                        elif isinstance(k, str):
                            ik = int(k)
                        elif isinstance(k, int):
                            ik = k
                        else:
                            continue
                        items.append((ik, v))
                    except Exception:
                        continue
                items.sort(key=lambda x: x[0])
                stream_list_ordered = [v for _, v in items]
            else:
                stream_list_ordered = []
        except Exception:
            stream_list_ordered = []

        for idx, item in enumerate(stream_list_ordered[:8]):
            if isinstance(item, dict):
                cloud_by_sid[idx] = {
                    "queue": int(item.get("queue", 0)),
                    "max_wait": float(item.get("max_wait", item.get("max_wait_time", 0))),
                }

        # Pastikan seed dari config["lanes"] sudah ada (lane_count dari config menang)
        if not self.stream_lane_count:
            self._refresh_streams_from_config()
        # Overlay cloud queue/max_wait pada stream aktif; jangan tambahkan sid non-aktif sebagai aktif
        for sid in list(self.streams.keys()):
            cloud = cloud_by_sid.get(sid)
            if cloud:
                s = self.streams[sid]
                s["queue"] = cloud.get("queue", s.get("queue", 0))
                s["max_wait"] = cloud.get("max_wait", s.get("max_wait", 0))
        self.streams = {
            sid: dict(self.streams.get(sid, {
                "queue": 0,
                "lane_count": self.stream_lane_count.get(sid, 1),
                "max_wait": 0,
                "green_time": None,
            })) for sid in self.active_streams
        }

        cm_raw = cfg.get("conflict_matrix", {}) if isinstance(cfg, dict) else {}
        matrix = [[0] * 8 for _ in range(8)]
        try:
            if isinstance(cm_raw, (list, tuple)) and len(cm_raw) == 8:
                for i in range(8):
                    row = cm_raw[i]
                    if isinstance(row, (list, tuple, bytes)):
                        for j in range(min(8, len(row))):
                            val = row[j]
                            if isinstance(val, bool):
                                matrix[i][j] = 1 if val else 0
                            elif isinstance(val, int):
                                matrix[i][j] = 1 if val != 0 else 0
                            else:
                                matrix[i][j] = 0
                    elif isinstance(row, int):
                        for j in range(8):
                            matrix[i][j] = 1 if (row & (1 << j)) else 0
            elif isinstance(cm_raw, dict):
                for k, v in cm_raw.items():
                    try:
                        if isinstance(k, str) and k.startswith(('0x', '0X')):
                            i = int(k, 16)
                        elif isinstance(k, str):
                            i = int(k)
                        elif isinstance(k, int):
                            i = k
                        else:
                            continue
                        if not (0 <= i < 8):
                            continue
                        if isinstance(v, (list, set, tuple)):
                            for nk in v:
                                try:
                                    if isinstance(nk, str) and nk.startswith(('0x', '0X')):
                                        j = int(nk, 16)
                                    elif isinstance(nk, str):
                                        j = int(nk)
                                    elif isinstance(nk, int):
                                        j = nk
                                    else:
                                        continue
                                    if 0 <= j < 8 and j != i:
                                        matrix[i][j] = 1
                                        matrix[j][i] = 1
                                except Exception:
                                    continue
                        elif isinstance(v, int):
                            for j in range(8):
                                if v & (1 << j):
                                    matrix[i][j] = 1
                                    matrix[j][i] = 1
                    except Exception:
                        continue
        except Exception:
            matrix = [[0] * 8 for _ in range(8)]
        self.conflict_matrix = matrix
        try:
            if hasattr(self.config, 'validate_lanes_conflicts'):
                self.config.validate_lanes_conflicts(self.conflict_matrix)
        except Exception:
            pass

        try:
            self.min_green = int(cfg.get("min_green", self.config.min_green))
        except Exception:
            try:
                self.min_green = int(self.config.min_green)
            except Exception:
                pass
        try:
            self.re_evaluate_interval_sec = float(cfg.get("re_evaluate_interval_sec", self.config.re_evaluate_interval_sec))
        except Exception:
            try:
                self.re_evaluate_interval_sec = float(self.config.re_evaluate_interval_sec)
            except Exception:
                pass

    # ---------- RE_EVALUATE ----------
    def priority_score(self, stream_id):
        if stream_id not in self.streams:
            return 0.0
        s = self.streams[stream_id]
        lane_count = max(1, self.stream_lane_count.get(stream_id, s.get("lane_count", 1)))
        queue = s.get("queue", 0)
        max_wait = s.get("max_wait", 0)
        return (queue / lane_count * 1.0) + (max_wait * 0.5)

    def re_evaluate(self):
        stream_counts = {}
        if self.yolo_worker is not None:
            try:
                stream_counts = self.yolo_worker.get_stream_counts()
            except Exception:
                stream_counts = {}

        min_g = self.min_green
        try:
            max_extra = int(getattr(self.config, "max_extra_green", 40))
        except Exception:
            max_extra = 40
        try:
            headway = float(getattr(self.config, "saturation_headway_sec", 2.1))
        except Exception:
            headway = 2.1

        now_t = time.time()
        last_t = getattr(self, "_last_wait_update", now_t)
        dt = max(1.0, now_t - last_t)
        self._last_wait_update = now_t
        prev_active_set = set(self._prev_active_before_transition)

        for sid in self.streams:
            s = self.streams[sid]
            counts = stream_counts.get(f"S{sid}", {"car": 0, "motorcycle": 0, "truck": 0, "emergency": 0})
            emg = int(counts.get("emergency", 0))
            pcu = (counts.get("car", 0) * 1.0
                   + counts.get("motorcycle", 0) * 0.3
                   + counts.get("truck", 0) * 2.5
                   + emg * 5.0)
            lane_count = max(1, self.stream_lane_count.get(sid, s.get("lane_count", 1)))
            s["queue"] = pcu
            s["emergency"] = emg
            if sid in prev_active_set:
                s["max_wait"] = 0.0
            else:
                s["max_wait"] = float(s.get("max_wait", 0.0)) + dt
            green_t = (pcu / lane_count) * headway
            s["green_time"] = max(min_g, min(min_g + max_extra, green_t))

        stream_ids = sorted(self.streams.keys(), key=lambda s: self.priority_score(s), reverse=True)
        active = []
        for sid in stream_ids:
            conflict = False
            for sel in active:
                if 0 <= sid < 8 and 0 <= sel < 8:
                    if self.conflict_matrix[sid][sel] == 1 or self.conflict_matrix[sel][sid] == 1:
                        conflict = True
                        break
            if not conflict:
                active.append(sid)
        self.active_set = active
        if active:
            main_sid = active[0]
            main_gt = self.streams.get(main_sid, {}).get("green_time")
            if main_gt is not None:
                for sid in active:
                    if sid in self.streams:
                        self.streams[sid]["green_time"] = main_gt
        print(f"[MASTER][RE_EVALUATE] Active set: {[f'S{s}' for s in active]}" + (f" (shared green_time={main_gt}s)" if active and main_gt is not None else ""))
        return active

    def _compute_lookahead(self):
        try:
            current_active = list(self.active_set)
            next_set = self.re_evaluate()
            self.next_active_set = list(next_set)
            self._lookahead_computed = True
            self._current_phase_active = current_active
            print(f"[MASTER][LOOKAHEAD] Computed next active set: {[f'S{s}' for s in self.next_active_set]}")
        except Exception as e:
            print(f"[MASTER][LOOKAHEAD][ERR] {e}")
            self._lookahead_computed = False
            self.next_active_set = []

    def _run_immediate_override(self, green_streams: list[int], y_sec: int, r_sec: int):
        for sid in sorted(green_streams):
            if not self._running:
                return
            try:
                self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x00]))  # RED
                st = self._wait_ack(Command.ACK_TRANSITION, timeout=2.0)
                self.green_streams.discard(sid)
                self.stream_expires.pop(sid, None)
                self._update_lamp_color(sid, "RED")
                if st == AckStatus.MATCHED:
                    print(f"[MASTER][IMMEDIATE] S{sid} RED acknowledged")
                else:
                    print(f"[MASTER][IMMEDIATE] S{sid} RED ACK {st.value}")
            except Exception as e:
                print(f"[MASTER][IMMEDIATE][ERR] RED S{sid}: {e}")
            time.sleep(0.01)
        self.active_set = []
        self.green_streams.clear()
        self.stream_expires.clear()
        self.next_active_set = []
        self._lookahead_computed = False
        clearance = y_sec + r_sec
        if clearance > 0:
            print(f"[MASTER][IMMEDIATE] Clearance {clearance}s (y={y_sec}, r={r_sec}) dengan heartbeat")
            deadline = time.time() + clearance
            while self._running:
                now = time.time()
                if now - self._last_heartbeat >= 1.0:
                    if not self._send_heartbeat_keepalive():
                        return
                self._drain_serial_frames()
                rem = deadline - now
                if rem <= 0:
                    break
                time.sleep(min(0.05, rem))

    # ---------- Serial helpers ----------
    def _open_serial(self):
        try:
            if self._serial_factory:
                self.serial = self._serial_factory(self.config)
            else:
                from serial_handler import SerialHandler
                self.serial = SerialHandler(self.config)
        except Exception as e:
            print(f"[MASTER][WARN] serial open failed: {e}")
            self.serial = None
        if self.serial is not None and self.yolo_worker is not None and hasattr(self.yolo_worker, "attach_serial"):
            try:
                self.yolo_worker.attach_serial(self.serial)
            except Exception:
                pass
        # Register sebagai camera listener (log only) untuk memantau routing
        # frame kamera saat clearance, tanpa mengganggu listener YoLoWorker.
        if self.serial is not None and hasattr(self.serial, "register_camera_listener"):
            try:
                self.serial.register_camera_listener(self._on_cam_frame_log)
            except Exception:
                pass

    def _close_serial(self):
        if self.serial is not None:
            try:
                self.serial.close()
            except Exception:
                pass
        self.serial = None
        if self.yolo_worker is not None and hasattr(self.yolo_worker, "detach_serial"):
            try:
                self.yolo_worker.detach_serial()
            except Exception:
                pass

    def _send(self, cmd, payload=b"", clear_rx=False):
        if self.serial is None:
            raise RuntimeError("serial not connected")
        if clear_rx:
            clear = getattr(self.serial, "clear_rx_buffer", None)
            if callable(clear):
                clear()
        # Audit log: exact outgoing wire bytes for CMD_INIT / CMD_SET_STREAM.
        if DEBUG_SERIAL and cmd in (Command.CMD_INIT, Command.CMD_SET_STREAM):
            frame = build_frame(cmd, payload)
            cmd_name = "CMD_INIT" if cmd == Command.CMD_INIT else "CMD_SET_STREAM"
            print(f"[MASTER][TX] {cmd_name} frame[{len(frame)}]={frame.hex(' ')} "
                  f"payload[{len(payload)}]={payload.hex(' ') if payload else '(empty)'}")
            if cmd == Command.CMD_INIT and len(payload) >= 10:
                matrix_hex = payload[2:10].hex(' ')
                print(f"[MASTER][TX] CMD_INIT matrix[8]={matrix_hex} "
                      f"(y={payload[0]}, r={payload[1]}, fallback_bytes={payload[10:].hex(' ') or '(none)'})")
        self.serial.send_frame(cmd, payload)

    def _reset_phase_state(self):
        self.green_streams.clear()
        self.stream_expires.clear()
        self.active_set = []
        self._prev_active_before_transition = []
        # All streams OFF on phase reset; kirim OFF ke ESP32 agar lampu fisik tidak menyala
        for sid in range(8):
            self._update_lamp_color(sid, "OFF")
            try:
                if self.serial is not None:
                    self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x03]))
            except Exception:
                pass

    def _min_green_elapsed(self) -> bool:
        try:
            min_g = int(self.config.min_green)
        except Exception:
            min_g = 10
        now = time.time()
        for sid in self.active_set:
            expires = self.stream_expires.get(sid)
            if expires is None:
                continue
            green_t = self.streams.get(sid, {}).get("green_time", min_g)
            if now < (expires - green_t) + min_g:
                return False
        return True

    def _wait_ack(self, ack_cmd, timeout=None):
        deadline = None if timeout is None else time.time() + timeout
        while self._running:
            if self.serial is None:
                return AckStatus.NO_SERIAL
            try:
                frames = self.serial.read_frames()
            except Exception:
                return AckStatus.ERROR
            for cmd, payload in frames:
                if cmd == ack_cmd:
                    return AckStatus.MATCHED
                if cmd == Command.ACK_REJECTED:
                    return AckStatus.REJECTED
            if deadline is not None and time.time() > deadline:
                return AckStatus.TIMEOUT
            time.sleep(POLL_INTERVAL_SEC)
        return AckStatus.TIMEOUT

    def _wait_ack_keepalive(self, ack_cmd, timeout=None, hb_interval=1.0):
        deadline = None if timeout is None else time.time() + timeout
        while self._running:
            now = time.time()
            if now - self._last_heartbeat >= hb_interval:
                try:
                    self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                except Exception:
                    return AckStatus.ERROR
                self._last_heartbeat = now
            if self.serial is None:
                return AckStatus.NO_SERIAL
            try:
                frames = self.serial.read_frames()
            except Exception:
                return AckStatus.ERROR
            for cmd, payload in frames:
                if cmd == ack_cmd:
                    return AckStatus.MATCHED
                if cmd == Command.ACK_REJECTED:
                    return AckStatus.REJECTED
            if deadline is not None and time.time() > deadline:
                return AckStatus.TIMEOUT
            time.sleep(POLL_INTERVAL_SEC)
        return AckStatus.TIMEOUT

    def _drain_serial_frames(self):
        """Serap frame serial yang tersedia selama clearance/heartbeat.

        Reader thread latar belakang SerialHandler sudah route frame kamera
        ke _cam_queue secara independen; pemanggilan ini membantu membuang
        frame non-kamera basi dari _frame_queue dan memastikan tidak ada
        tumpukan di buffer serial. Dipanggil setiap 50ms selama Clearance.
        """
        if self.serial is None:
            return
        try:
            self.serial.read_frames()
        except Exception:
            pass

    def _on_cam_frame_log(self, cmd: int, payload: bytes):
        """Listener log-only untuk frame kamera (dipanggil reader thread).

        Memastikan ACK_CAM_DONE / ACK_CAM_ERROR yang tiba selama Clearance
        tercatat di log MasterController sebagai bukti routing berhasil.
        """
        if cmd == Command.ACK_CAM_DONE:
            pos = payload[0] if payload else None
            print(f"[MASTER][CLEARANCE] ACK_CAM_DONE diterima dan di-routing ke "
                  f"YoLoWorker (pos={pos})", flush=True)
        elif cmd == Command.ACK_CAM_ERROR:
            code = payload[0] if payload else 0
            print(f"[MASTER][CLEARANCE] ACK_CAM_ERROR diterima dan di-routing ke "
                  f"YoLoWorker (code=0x{code:02X})", flush=True)

    def _send_manual_set(self, stream_id: int, color: int) -> bool:
        """Send CMD_MANUAL_SET and wait for ACK_TRANSITION. Returns True on success."""
        payload = bytes([stream_id & 0xFF, color & 0xFF])
        try:
            self._send(Command.CMD_MANUAL_SET, payload)
            st = self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
            if st == AckStatus.MATCHED:
                self._update_lamp_colors_from_manual(stream_id, color)
                return True
            else:
                print(f"[MASTER][MANUAL] ACK_TRANSITION for S{stream_id}: {st.value}")
                return False
        except Exception as e:
            print(f"[MASTER][MANUAL][ERR] S{stream_id}: {e}")
            return False

    def _send_manual_set_broadcast(self, color: int) -> bool:
        """Send CMD_MANUAL_SET to all streams (0xFF) and wait for ACK_TRANSITION."""
        payload = bytes([0xFF, color & 0xFF])
        try:
            self._send(Command.CMD_MANUAL_SET, payload)
            st = self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
            if st == AckStatus.MATCHED:
                for sid in range(8):
                    self._update_lamp_colors_from_manual(sid, color)
                return True
            else:
                print(f"[MASTER][MANUAL] ACK_TRANSITION broadcast: {st.value}")
                return False
        except Exception as e:
            print(f"[MASTER][MANUAL][ERR] broadcast: {e}")
            return False

    def _send_all_red(self) -> bool:
        """Force ALL_RED across all streams 0..7 via CMD_SET_STREAM, waiting for each ACK_TRANSITION.

        Confirms the slave has no leftover GREEN/YELLOW stream from MANUAL mode so the
        conflict_matrix cannot reject subsequent GREEN grants during STREAM_TRANSITION.
        Internal lamp tracking is updated to match the acknowledged slave state.
        """
        print("[MASTER] ALL_RED: setting all streams 0..7 to RED")
        for sid in range(8):
            try:
                self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x00]))
                st = self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
                self.green_streams.discard(sid)
                self.stream_expires.pop(sid, None)
                self._update_lamp_color(sid, "RED")
                if st == AckStatus.MATCHED:
                    print(f"[MASTER][ALL_RED] S{sid} RED acknowledged")
                else:
                    print(f"[MASTER][ALL_RED] S{sid} RED ACK {st.value}")
                    return False
            except Exception as e:
                print(f"[MASTER][ALL_RED][ERR] S{sid}: {e}")
                return False
        return True

    def _exit_manual_mode(self, r_sec: int) -> bool:
        """Exit MANUAL mode safely: RESYNC + INIT + ALL_RED + clearance delay.

        1. CMD_RESYNC: tells the ESP32-S3 to leave manual-vs-auto mode tracking.
        2. CMD_INIT: re-loads the conflict matrix and yellow/red timing.
        3. ALL_RED (CMD_SET_STREAM x8): clears any leftover GREEN/YELLOW stream so no
           conflicting stream is still active on the slave.
        4. Wait standard clearance delay (y_sec + r_sec) with heartbeat keepalive.
        5. Confirm internal tracking matches slave (all streams RED).

        Returns True on full success; False if any step fails (stay in MANUAL).
        """
        print("[MASTER] Exiting MANUAL mode: RESYNC + INIT + ALL_RED + clearance")
        # 1. Mode reset / sync: tell ESP32-S3 to leave manual mode tracking
        try:
            self._send(Command.CMD_RESYNC)
            time.sleep(0.1)
        except Exception as e:
            print(f"[MASTER][ERR] CMD_RESYNC during manual exit: {e}")
            return False

        # 2. Re-initialize slave (re-load conflict matrix, yellow/red timing)
        y_sec = int(self.config.yellow_sec)
        r_sec_cfg = int(self.config.red_sec)
        fb = getattr(self.config, "fallback_sequence", [])
        enabled_mask = self._enabled_mask()
        payload = encode_init(y_sec, r_sec_cfg, self.conflict_matrix, fb, enabled_mask=enabled_mask)
        try:
            self._send(Command.CMD_INIT, payload)
            print(f"[MASTER] CMD_INIT y={y_sec} r={r_sec_cfg} enabled_mask=0x{enabled_mask:02X}")
            status = self._wait_ack(Command.ACK_INIT_OK, timeout=5.0)
            if status != AckStatus.MATCHED:
                print(f"[MASTER][ERR] INIT after RESYNC failed: {status.value}")
                return False
            print("[MASTER] Slave re-initialized successfully")
        except Exception as e:
            print(f"[MASTER][ERR] sending INIT after RESYNC: {e}")
            return False

        # 3. Force ALL_RED across all streams 0..7, wait for each ACK_TRANSITION
        if not self._send_all_red():
            print("[MASTER][ERR] ALL_RED failed during manual exit")
            return False

        # 4. Wait standard clearance delay (y_sec + r_sec) with heartbeat keepalive
        clearance = y_sec + r_sec_cfg
        if clearance > 0:
            print(f"[MASTER] Clearance {clearance}s (y={y_sec}, r={r_sec_cfg}) before AUTO re-evaluation")
            deadline = time.time() + clearance
            while self._running:
                nowh = time.time()
                if nowh - self._last_heartbeat >= 1.0:
                    try:
                        self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                    except Exception:
                        return False
                    self._last_heartbeat = nowh
                self._drain_serial_frames()
                rem = deadline - nowh
                if rem <= 0:
                    break
                time.sleep(min(0.05, rem))

        # Clearance guard margin: absorb clock drift so slave reaches DISABLED_RED
        # before any subsequent GREEN grant.
        guard_deadline = time.time() + CLEARANCE_GUARD_SEC
        while self._running and time.time() < guard_deadline:
            if time.time() - self._last_heartbeat >= 1.0:
                try:
                    self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                except Exception:
                    return False
                self._last_heartbeat = time.time()
            time.sleep(min(0.02, guard_deadline - time.time()))

        # 5. Confirm internal tracking matches the acknowledged slave state (all RED)
        self.green_streams.clear()
        self.stream_expires.clear()
        self.active_set = []
        self.next_active_set = []
        self._prev_active_before_transition = []
        self._lookahead_computed = False
        for sid in range(8):
            self._update_lamp_color(sid, "OFF")
        print("[MASTER] Manual exit complete: all streams OFF, ready for AUTO re-evaluation")
        return True

    # ---------- State transitions ----------
    def _enter(self, state):
        self.state = state
        self._state_entered_at = time.time()
        self._log_activity(f"State: {state}")
        print(f"[MASTER] -> {state}")

    def run(self):
        while self._running:
            try:
                if self._consume_reload_request():
                    self._perform_config_reload()
                    continue

                now = time.time()

                # Detect direct edits/uploads to data/config.json (e.g., scp/nano) as well as API reloads
                if now - self._last_config_check >= 1.0:
                    self._last_config_check = now
                    try:
                        if hasattr(self.config, "reload_if_changed"):
                            self.config.reload_if_changed()
                    except Exception:
                        pass
                    if getattr(self.config, "generation", self._config_generation) != self._config_generation:
                        print("[MASTER][RELOAD] Perubahan data/config.json terdeteksi di disk")
                        self._perform_config_reload()
                        continue

                # Process mode change requests
                with self._lock:
                    requested_mode = self._requested_mode
                    self._requested_mode = None

                if requested_mode == "MANUAL" and self.state != MasterState.MANUAL:
                    if self.state in (MasterState.RE_EVALUATE, MasterState.STREAM_TRANSITION, MasterState.ACTIVE_FLOW, MasterState.PREEMPTION):
                        print(f"[MASTER] Switching from {self.state} to MANUAL")
                        self.green_streams.clear()
                        self.stream_expires.clear()
                        self.active_set = []
                        self.next_active_set = []
                        self._lookahead_computed = False
                        self._enter(MasterState.MANUAL)
                    elif self.state == MasterState.FAULT:
                        pass

                elif requested_mode == "AUTO" and self.state == MasterState.MANUAL:
                    print("[MASTER] Switching from MANUAL to AUTO (neutralization)")
                    try:
                        r_sec = int(self.config.red_sec)
                    except Exception:
                        r_sec = 0
                    if self._exit_manual_mode(r_sec):
                        self._enter(MasterState.RE_EVALUATE)
                    else:
                        print("[MASTER][ERR] Manual exit failed, staying in MANUAL")

                # Process preemption requests
                with self._lock:
                    requested_preempt = self._requested_preemption
                    self._requested_preemption = None

                if requested_preempt is not None:
                    self._preempt_streams = requested_preempt.get("streams", [])
                    self._preempt_duration_sec = requested_preempt.get("duration_sec")
                    self._preempt_start_time = now
                    self._preempt_phase = "CLEARING"
                    self.ambulance_detected = False
                    if self.state != MasterState.PREEMPTION:
                        self._enter(MasterState.PREEMPTION)

                # Process resync request
                with self._lock:
                    if self._requested_resync:
                        self._requested_resync = False
                        if self.state in (MasterState.MANUAL, MasterState.PREEMPTION):
                            try:
                                r_sec = int(self.config.red_sec)
                            except Exception:
                                r_sec = 0
                            if self._exit_manual_mode(r_sec):
                                self._preempt_streams = []
                                self._preempt_duration_sec = None
                                self._preempt_phase = "IDLE"
                                self._enter(MasterState.RE_EVALUATE)
                            else:
                                print("[MASTER][ERR] Manual exit failed, staying in current state")
                        else:
                            try:
                                self._send(Command.CMD_RESYNC)
                                print("[MASTER] RESYNC sent")
                            except Exception as e:
                                print(f"[MASTER][ERR] RESYNC: {e}")

                # Heartbeat keepalive (skip until serial is connected and out of init/fault)
                if self.serial is not None and self.state not in (MasterState.INIT_CLOUD, MasterState.INIT_HARDWARE, MasterState.FAULT):
                    if now - self._last_heartbeat >= 1.0:
                        try:
                            self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                        except Exception:
                            self._enter(MasterState.FAULT)
                            continue
                        self._last_heartbeat = now

                if self.state == MasterState.INIT_CLOUD:
                    self.load_cloud_config()
                    self._enter(MasterState.INIT_HARDWARE)

                elif self.state == MasterState.INIT_HARDWARE:
                    if self.serial is None:
                        self._open_serial()
                        if self.serial is None:
                            time.sleep(RECONNECT_DELAY_SEC)
                            continue
                    y_sec = int(self.config.yellow_sec)
                    r_sec = int(self.config.red_sec)
                    fb = getattr(self.config, "fallback_sequence", [])
                    enabled_mask = self._enabled_mask()
                    payload = encode_init(y_sec, r_sec, self.conflict_matrix, fb, enabled_mask=enabled_mask)
                    print(f"[MASTER][INIT] CMD_INIT payload={len(payload)} bytes (y={y_sec}, r={r_sec}, enabled_mask=0x{enabled_mask:02X}, fallback_phases={len(fb) if isinstance(fb, list) else 0})")
                    try:
                        self._send(Command.CMD_INIT, payload)
                    except Exception as e:
                        print(f"[MASTER][ERR] send init: {e}")
                        self._close_serial()
                        self._enter(MasterState.FAULT)
                        continue
                    status = self._wait_ack(Command.ACK_INIT_OK, timeout=5.0)
                    if status == AckStatus.MATCHED:
                        self._reset_phase_state()
                        self._enter(MasterState.RE_EVALUATE)
                    elif status in (AckStatus.TIMEOUT, AckStatus.NO_SERIAL, AckStatus.ERROR):
                        print(f"[MASTER][INIT] ACK_INIT_OK {status.value}; retrying once")
                        try:
                            self._send(Command.CMD_INIT, payload)
                        except Exception as e:
                            print(f"[MASTER][ERR] send init retry: {e}")
                            self._enter(MasterState.FAULT)
                            continue
                        status2 = self._wait_ack(Command.ACK_INIT_OK, timeout=5.0)
                        if status2 == AckStatus.MATCHED:
                            self._reset_phase_state()
                            self._enter(MasterState.RE_EVALUATE)
                        else:
                            print(f"[MASTER][INIT] ACK_INIT_OK failed after retry: {status2.value}")
                            self._enter(MasterState.FAULT)
                    else:
                        print(f"[MASTER][INIT] ACK_INIT_OK {status.value}")
                        self._enter(MasterState.FAULT)

                elif self.state == MasterState.RE_EVALUATE:
                    self._prev_active_before_transition = list(self.active_set)
                    forced = None
                    with self._lock:
                        if self._forced_next_set is not None:
                            forced = self._forced_next_set
                            self._forced_next_set = None
                    if forced is not None:
                        streams = []
                        for s in (forced.get("streams") or []):
                            try:
                                sid = int(s)
                            except Exception:
                                continue
                            if 0 <= sid < 8 and sid not in streams:
                                streams.append(sid)
                        duration_sec = forced.get("duration_sec")
                        try:
                            min_g = int(self.config.min_green)
                        except Exception:
                            min_g = 10
                        if (
                            isinstance(duration_sec, bool)
                            or not isinstance(duration_sec, int)
                            or not (1 <= duration_sec <= 255)
                        ):
                            green_t = min_g
                        else:
                            green_t = duration_sec
                        self.active_set = streams
                        for sid in self.active_set:
                            if sid in self.streams:
                                self.streams[sid]["green_time"] = green_t
                        print(f"[MASTER][RE_EVALUATE] Override next active set: {[f'S{s}' for s in streams]} (green_time={green_t}s)")
                    else:
                        self.re_evaluate()
                    self._enter(MasterState.STREAM_TRANSITION)

                elif self.state == MasterState.STREAM_TRANSITION:
                    prev_active = set(self._prev_active_before_transition) | set(self.green_streams)
                    new_set = list(self.active_set)
                    try:
                        y_sec = int(self.config.yellow_sec)
                        r_sec = int(self.config.red_sec)
                    except Exception as e:
                        print(f"[MASTER][ERR] clearance config: {e}")
                        self._enter(MasterState.FAULT)
                        continue

                    outgoing = set()
                    for sid in prev_active:
                        if sid not in new_set:
                            outgoing.add(sid)
                            continue
                        for other in new_set:
                            if other == sid:
                                continue
                            if 0 <= sid < 8 and 0 <= other < 8:
                                if self.conflict_matrix[sid][other] or self.conflict_matrix[other][sid]:
                                    outgoing.add(sid)
                                    break

                    if outgoing:
                        print(f"[MASTER][TRANSITION] Fase 1/2 - RED untuk {[f'S{s}' for s in sorted(outgoing)]} "
                              f"(clearance y+r={y_sec + r_sec}s)")
                        self._update_lamp_colors_auto_transition(outgoing, new_set, y_sec)
                        for sid in sorted(outgoing):
                            try:
                                self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x00]))
                                st = self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
                                self.green_streams.discard(sid)
                                self.stream_expires.pop(sid, None)
                                self._update_lamp_color(sid, "RED")
                                if st == AckStatus.MATCHED:
                                    print(f"[MASTER][TRANSITION]   S{sid} RED acknowledged")
                                else:
                                    print(f"[MASTER][TRANSITION]   S{sid} RED ACK {st.value}")
                            except Exception as e:
                                print(f"[MASTER][ERR] outgoing RED {sid}: {e}")
                                self._enter(MasterState.FAULT)
                                break
                            time.sleep(0.01)
                        if self.state != MasterState.STREAM_TRANSITION:
                            continue

                        clearance = y_sec + r_sec
                        if clearance > 0:
                            deadline = time.time() + clearance
                            beats = 0
                            while self._running:
                                nowh = time.time()
                                if nowh - self._last_heartbeat >= 1.0:
                                    try:
                                        self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                                    except Exception as e:
                                        print(f"[MASTER][ERR] clearance heartbeat: {e}")
                                        self._enter(MasterState.FAULT)
                                        break
                                    self._last_heartbeat = nowh
                                    beats += 1
                                # Jaga agar frame kamera (ACK_CAM_DONE dst.) yang
                                # tiba selama Clearance di-routing ke antrian kamera
                                # (YoLoWorker) dan tidak tertahan di buffer, sehingga
                                # CMD_CAM_GOTO paralel tidak kehilangan ACK-nya.
                                self._drain_serial_frames()
                                rem = deadline - nowh
                                if rem <= 0:
                                    break
                                time.sleep(min(0.05, rem))
                            if self.state != MasterState.STREAM_TRANSITION:
                                continue
                            print(f"[MASTER][TRANSITION] Clearance {clearance}s selesai (heartbeat terkirim={beats})")
                            for sid in range(8):
                                self._update_lamp_color(sid, "OFF")

                            guard_deadline = time.time() + CLEARANCE_GUARD_SEC
                            while self._running and time.time() < guard_deadline:
                                if time.time() - self._last_heartbeat >= 1.0:
                                    try:
                                        self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                                    except Exception as e:
                                        print(f"[MASTER][ERR] guard heartbeat: {e}")
                                        self._enter(MasterState.FAULT)
                                        break
                                    self._last_heartbeat = time.time()
                                time.sleep(min(0.02, guard_deadline - time.time()))
                            if self.state != MasterState.STREAM_TRANSITION:
                                continue

                    already_green = [s for s in new_set if s in self.green_streams]
                    targets = [s for s in new_set if s not in self.green_streams]
                    if already_green:
                        print(f"[MASTER][TRANSITION] Sudah GREEN (skip): {[f'S{s}' for s in already_green]}")
                    print(f"[MASTER][TRANSITION] Fase 2/2 - GREEN untuk {[f'S{s}' for s in targets]}")
                    granted_any = False
                    for sid in targets:
                        green_t = self.streams.get(sid, {}).get("green_time")
                        if green_t is None:
                            green_t = self.min_green
                        s_info = self.streams.get(sid, {})
                        granted = False
                        for attempt in range(1, TRANSITION_MAX_ATTEMPTS + 1):
                            try:
                                print(f"[MASTER][TRANSITION]   -> S{sid} GREEN attempt {attempt}/{TRANSITION_MAX_ATTEMPTS} "
                                      f"for {green_t}s (queue={s_info.get('queue', 0)}, "
                                      f"lc={s_info.get('lane_count', 1)})")
                                self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x01]))
                                status = self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
                                if status == AckStatus.MATCHED:
                                    self.green_streams.add(sid)
                                    self.stream_expires[sid] = time.time() + green_t
                                    self._update_lamp_color(sid, "GREEN")
                                    granted = True
                                    granted_any = True
                                    print(f"[MASTER][TRANSITION]   S{sid} GREEN acknowledged")
                                    break
                                elif status == AckStatus.REJECTED:
                                    print(f"[MASTER][TRANSITION] ACK_REJECTED for S{sid} "
                                          f"(attempt {attempt}/{TRANSITION_MAX_ATTEMPTS}), "
                                          f"retrying in {TRANSITION_RETRY_INTERVAL_SEC}s...")
                                else:
                                    print(f"[MASTER][TRANSITION] ACK {status.value} for S{sid} "
                                          f"(attempt {attempt}/{TRANSITION_MAX_ATTEMPTS}), "
                                          f"retrying in {TRANSITION_RETRY_INTERVAL_SEC}s...")
                            except Exception as e:
                                print(f"[MASTER][ERR] stream transition attempt {attempt} S{sid}: {e}")
                            retry_deadline = time.time() + TRANSITION_RETRY_INTERVAL_SEC
                            while self._running and time.time() < retry_deadline:
                                if time.time() - self._last_heartbeat >= 1.0:
                                    try:
                                        self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                                    except Exception:
                                        break
                                    self._last_heartbeat = time.time()
                                time.sleep(min(0.02, retry_deadline - time.time()))
                        if not granted:
                            self.green_streams.discard(sid)
                            self.stream_expires.pop(sid, None)
                            self._update_lamp_color(sid, "RED")
                            print(f"[MASTER][TRANSITION]   S{sid} GREEN failed after "
                                  f"{TRANSITION_MAX_ATTEMPTS} attempts")
                        time.sleep(0.01)

                    self.active_set = [s for s in new_set if s in self.green_streams]
                    if not self.active_set:
                        print("[MASTER][TRANSITION] Tidak ada stream yang berhasil di-GREEN-kan")
                        self._consecutive_transition_failures += 1
                        print(f"[MASTER][TRANSITION] Consecutive transition failures: "
                              f"{self._consecutive_transition_failures}")
                        self._send_all_red()
                        if self._consecutive_transition_failures >= TRANSITION_MAX_CONSECUTIVE_FAILURES:
                            print("[MASTER][ERR] Recovery failed after consecutive transition failures; "
                                  "escalating to FAULT")
                            try:
                                self._send(Command.CMD_RESYNC)
                                time.sleep(0.1)
                            except Exception:
                                pass
                            self._enter(MasterState.FAULT)
                            continue
                        try:
                            y_sec = int(self.config.yellow_sec)
                            r_sec_cfg = int(self.config.red_sec)
                            fb = getattr(self.config, "fallback_sequence", [])
                            enabled_mask = self._enabled_mask()
                            payload = encode_init(y_sec, r_sec_cfg, self.conflict_matrix, fb, enabled_mask=enabled_mask)
                            print(f"[MASTER][RECOVERY] CMD_INIT y={y_sec} r={r_sec_cfg} enabled_mask=0x{enabled_mask:02X}")
                            self._send(Command.CMD_INIT, payload)
                            status = self._wait_ack(Command.ACK_INIT_OK, timeout=5.0)
                            if status != AckStatus.MATCHED:
                                print(f"[MASTER][ERR] Recovery INIT failed: {status.value}")
                                self._enter(MasterState.FAULT)
                                continue
                            self._send_all_red()
                        except Exception as e:
                            print(f"[MASTER][ERR] Recovery RESYNC+INIT failed: {e}")
                            self._enter(MasterState.FAULT)
                            continue
                        self._enter(MasterState.RE_EVALUATE)
                        self._last_heartbeat = time.time()
                        self._state_entered_at = time.time()
                        self._prev_active_before_transition = []
                        continue
                    self._consecutive_transition_failures = 0
                    active_now = set(self.active_set)
                    for sid in range(8):
                        self._update_lamp_color(sid, "GREEN" if sid in active_now else "RED")
                    if self.yolo_worker is not None and hasattr(self.yolo_worker, "notify_phase_change"):
                        self.yolo_worker.notify_phase_change(list(self.active_set))
                    self._enter(MasterState.ACTIVE_FLOW)
                    self._last_heartbeat = time.time()
                    self._last_re_evaluate = time.time()
                    self._state_entered_at = time.time()
                    self._prev_active_before_transition = []

                elif self.state == MasterState.ACTIVE_FLOW:
                    try:
                        frames = self.serial.read_frames() if self.serial is not None else []
                    except Exception:
                        frames = []
                    for cmd, _ in frames:
                        if cmd == Command.ACK_CLEARED:
                            self.green_streams.clear()
                            self.stream_expires.clear()
                            for sid in range(8):
                                self._update_lamp_color(sid, "OFF")
                            self._prev_active_before_transition = []
                            if self.next_active_set:
                                self.active_set = list(self.next_active_set)
                                self.next_active_set = []
                                self._enter(MasterState.STREAM_TRANSITION)
                            else:
                                self._enter(MasterState.RE_EVALUATE)
                            break
                    if self.state != MasterState.ACTIVE_FLOW:
                        continue

                    need_re_eval = False
                    if self.ambulance_detected:
                        self.ambulance_detected = False
                        print("[MASTER][ACTIVE] Ambulance detected - triggering re-evaluation")
                        need_re_eval = True
                    else:
                        for sid in list(self.active_set):
                            expires = self.stream_expires.get(sid)
                            if expires is not None and now >= expires:
                                try:
                                    print(f"[MASTER][ACTIVE] S{sid} expired - setting RED, triggering re-evaluation")
                                    self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x00]))
                                    st = self._wait_ack(Command.ACK_TRANSITION, timeout=1.0)
                                    if st != AckStatus.MATCHED:
                                        print(f"[MASTER][ACTIVE] RED ACK {st.value} for S{sid}")
                                    self.green_streams.discard(sid)
                                    self.stream_expires.pop(sid, None)
                                    self._update_lamp_color(sid, "RED")
                                except Exception:
                                    pass
                                need_re_eval = True
                                break
                            green_t = self.streams.get(sid, {}).get("green_time", 10)
                            s_info = self.streams.get(sid, {})
                            try:
                                min_g = int(self.config.min_green)
                            except Exception:
                                min_g = 10
                            if expires is not None and now > (expires - green_t + min_g) and s_info.get("queue", 0) == 0:
                                try:
                                    print(f"[MASTER][ACTIVE] S{sid} gap-out - setting RED, triggering re-evaluation")
                                    self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x00]))
                                    st = self._wait_ack(Command.ACK_TRANSITION, timeout=1.0)
                                    if st != AckStatus.MATCHED:
                                        print(f"[MASTER][ACTIVE] RED ACK {st.value} for S{sid}")
                                    self.green_streams.discard(sid)
                                    self.stream_expires.pop(sid, None)
                                    self._update_lamp_color(sid, "RED")
                                except Exception:
                                    pass
                                need_re_eval = True
                                break
                    if not need_re_eval and now - self._last_re_evaluate > self.re_evaluate_interval_sec:
                        if self.active_set and not self._min_green_elapsed():
                            if now - self._last_min_green_warn >= 2.0:
                                print(f"[MASTER][ACTIVE] Menunda re-evaluation periodik: min_green belum terpenuhi "
                                      f"(interval {self.re_evaluate_interval_sec}s sudah lewat)")
                                self._last_min_green_warn = now
                        else:
                            print(f"[MASTER][ACTIVE] Periodic re-evaluation (>{self.re_evaluate_interval_sec}s elapsed)")
                            need_re_eval = True
                    if need_re_eval:
                        self._enter(MasterState.RE_EVALUATE)
                        continue

                elif self.state == MasterState.MANUAL:
                    if self.command_processor:
                        commands = self.command_processor.get_pending_commands()
                        for cmd in commands:
                            if cmd["type"] == "MANUAL_SET":
                                self._send_manual_set(cmd["stream"], cmd["color"])
                        for cmd in self.command_processor.update_blink(now):
                            self._send_manual_set(cmd["stream"], cmd["color"])
                        for cmd in self.command_processor.update_test_lamps(now):
                            self._send_manual_set(cmd["stream"], cmd["color"])
                    time.sleep(POLL_INTERVAL_SEC)

                elif self.state == MasterState.PREEMPTION:
                    if self._preempt_phase == "CLEARING":
                        preempt_set = set(self._preempt_streams)
                        conflicting = set()
                        for sid in preempt_set:
                            for other in range(8):
                                if other != sid and (self.conflict_matrix[sid][other] or self.conflict_matrix[other][sid]):
                                    conflicting.add(other)
                        for sid in self.green_streams:
                            if sid not in preempt_set:
                                conflicting.add(sid)

                        if conflicting:
                            print(f"[MASTER][PREEMPTION] Clearing conflicting streams: {[f'S{s}' for s in sorted(conflicting)]}")
                            for sid in sorted(conflicting):
                                try:
                                    self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x00]))
                                    self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
                                    self.green_streams.discard(sid)
                                    self.stream_expires.pop(sid, None)
                                    self._update_lamp_color(sid, "RED")
                                except Exception as e:
                                    print(f"[MASTER][PREEMPTION][ERR] clearing S{sid}: {e}")
                            time.sleep(0.01)

                        try:
                            y_sec = int(self.config.yellow_sec)
                            r_sec = int(self.config.red_sec)
                        except Exception:
                            y_sec, r_sec = 0, 0
                        clearance = y_sec + r_sec
                        if clearance > 0:
                            print(f"[MASTER][PREEMPTION] Waiting clearance {clearance}s (y={y_sec}, r={r_sec})")
                            deadline = time.time() + clearance
                            while self._running:
                                nowh = time.time()
                                if nowh - self._last_heartbeat >= 1.0:
                                    try:
                                        self._send(Command.CMD_HEARTBEAT, clear_rx=False)
                                    except Exception as e:
                                        print(f"[MASTER][ERR] clearance heartbeat: {e}")
                                        self._enter(MasterState.FAULT)
                                        break
                                    self._last_heartbeat = nowh
                                self._drain_serial_frames()
                                rem = deadline - nowh
                                if rem <= 0:
                                    break
                                time.sleep(min(0.05, rem))

                        if self._preempt_streams:
                            print(f"[MASTER][PREEMPTION] Setting preempt streams GREEN: {[f'S{s}' for s in self._preempt_streams]}")
                            for sid in self._preempt_streams:
                                try:
                                    self._send(Command.CMD_SET_STREAM, bytes([sid & 0xFF, 0x01]))
                                    st = self._wait_ack_keepalive(Command.ACK_TRANSITION, timeout=2.0)
                                    if st == AckStatus.MATCHED:
                                        self.green_streams.add(sid)
                                        self.stream_expires[sid] = time.time() + (self._preempt_duration_sec or self.min_green)
                                        self._update_lamp_color(sid, "GREEN")
                                    else:
                                        print(f"[MASTER][PREEMPTION] GREEN ACK for S{sid}: {st.value}")
                                except Exception as e:
                                    print(f"[MASTER][PREEMPTION][ERR] GREEN S{sid}: {e}")
                            self._preempt_phase = "HOLDING"
                        else:
                            self._preempt_phase = "HOLDING"

                    elif self._preempt_phase == "HOLDING":
                        if self._preempt_streams and self._preempt_duration_sec is not None:
                            if now - self._preempt_start_time >= self._preempt_duration_sec:
                                print("[MASTER][PREEMPTION] Duration expired, exiting")
                                self._preempt_phase = "EXITING"

                    elif self._preempt_phase == "EXITING":
                        print("[MASTER][PREEMPTION] Exiting: neutralizing all streams")
                        try:
                            r_sec = int(self.config.red_sec)
                        except Exception:
                            r_sec = 0

                        if self._exit_manual_mode(r_sec):
                            self._preempt_streams = []
                            self._preempt_duration_sec = None
                            self._preempt_phase = "IDLE"
                            self.ambulance_detected = False
                            self._enter(MasterState.RE_EVALUATE)
                        else:
                            print("[MASTER][ERR] Preemption exit failed, staying in PREEMPTION")
                            self._preempt_phase = "HOLDING"

                    time.sleep(POLL_INTERVAL_SEC)

                elif self.state == MasterState.FAULT:
                    try:
                        if self.serial is not None:
                            self._send(Command.CMD_RESYNC)
                    except Exception:
                        pass
                    self._close_serial()
                    time.sleep(RECONNECT_DELAY_SEC)
                    print("[MASTER][FAULT] re-init slave via INIT_HARDWARE")
                    self._enter(MasterState.INIT_HARDWARE)

            except serial.SerialException as e:
                print(f"[MASTER][WARN] serial disconnect: {e}")
                self._close_serial()
                self._enter(MasterState.FAULT)
            except Exception as e:
                print(f"[MASTER][ERROR] {e}")
                self._enter(MasterState.FAULT)

    def shutdown(self):
        self.stop()
        self._close_serial()

    # public hooks
    def trigger_preemption(self, streams: list[int], duration_sec: int | None = None):
        # Hanya tulis pending request (dilindungi lock). Eksekusi perpindahan ke
        # PREEMPTION dilakukan oleh loop utama run() pada iterasi berikutnya.
        with self._lock:
            self._requested_preemption = {
                "streams": list(streams),
                "duration_sec": duration_sec,
            }

    def set_next_active_set(self, streams: list[int], duration_sec: int | None = None, immediate: bool = False) -> dict:
        payload = {
            "streams": list(streams),
            "duration_sec": duration_sec,
            "immediate": bool(immediate),
        }
        with self._lock:
            self._forced_next_set = payload
            state = self.state
            green_now = list(self.green_streams)
            try:
                y_sec = int(self.config.yellow_sec)
                r_sec = int(self.config.red_sec)
            except Exception:
                y_sec, r_sec = 0, 0
            do_immediate = bool(immediate) and state == MasterState.ACTIVE_FLOW and bool(green_now)
        if do_immediate:
            self._run_immediate_override(green_now, y_sec, r_sec)
            with self._lock:
                if self.state == MasterState.ACTIVE_FLOW:
                    self._enter(MasterState.RE_EVALUATE)
        return payload

    def get_next_active_set(self) -> dict | None:
        with self._lock:
            if self._forced_next_set is None:
                return None
            return dict(self._forced_next_set)

    def clear_next_active_set(self) -> bool:
        with self._lock:
            if self._forced_next_set is None:
                return False
            self._forced_next_set = None
            return True

    def get_telemetry_snapshot(self) -> dict:
        """Thread-safe telemetry snapshot for WebSocket broadcast."""
        with self._lock:
            # CPU & RAM
            try:
                cpu_temp = None
                # Try to read CPU temp on Raspberry Pi
                try:
                    with open("/sys/class/thermal/thermal_zone0/temp", "r") as f:
                        cpu_temp = int(f.read().strip()) / 1000.0
                except Exception:
                    pass
                ram = psutil.virtual_memory()
                ram_pct = ram.percent
            except Exception:
                cpu_temp = None
                ram_pct = 0.0
            
            # Stream info
            streams_info = []
            for sid in range(8):
                s = self.streams.get(sid, {})
                streams_info.append({
                    "id": sid,
                    "label": f"S{sid}",
                    "color": self._lamp_colors.get(sid, "RED"),
                    "lane_count": self.stream_lane_count.get(sid, 0),
                    "queue": s.get("queue", 0),
                })
            
            # Clearance remaining
            clearance_remaining = 0.0
            if self.state == MasterState.STREAM_TRANSITION:
                try:
                    y_sec = int(self.config.yellow_sec)
                    r_sec = int(self.config.red_sec)
                    clearance_remaining = max(0.0, y_sec + r_sec - (time.time() - self._state_entered_at))
                except Exception:
                    clearance_remaining = 0.0
            elif self.state == MasterState.PREEMPTION and self._preempt_phase == "CLEARING":
                try:
                    y_sec = int(self.config.yellow_sec)
                    r_sec = int(self.config.red_sec)
                    clearance_remaining = max(0.0, y_sec + r_sec - (time.time() - self._state_entered_at))
                except Exception:
                    clearance_remaining = 0.0
            
            return {
                "ts": time.time(),
                "master_state": self.state.value,
                "is_transitioning": self.state in (MasterState.STREAM_TRANSITION, MasterState.PREEMPTION),
                "clearance_remaining_sec": round(clearance_remaining, 1),
                "streams": streams_info,
                "conflict_matrix": self.conflict_matrix,
                "health": {
                    "cpu_temp": cpu_temp,
                    "ram_pct": ram_pct,
                    "esp32_online": self.serial_connected,
                },
                "logs": list(self._activity_logs),
            }