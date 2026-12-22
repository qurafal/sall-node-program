import json
import os
import math
import threading
import tempfile

CONFIG_FILE = os.path.join(os.path.dirname(__file__), '../data/config.json')
EXAMPLE_CONFIG_FILE = os.path.join(os.path.dirname(__file__), '../data/config_example.json')

REQUIRED_KEYS = [
    "min_green", "max_extra_green",
    "conflict_zone_meter", "vehicle_speed_kmh", "lanes",
    "serial_port",
    "saturation_headway_sec", "re_evaluate_interval_sec", "yolo_poll_interval_sec",
    "conflict_matrix",
]

MAX_CYCLE_STEPS = 8
NUM_STREAMS = 8
OPTIONAL_ROOT_KEYS = {"_ui_meta", "fallback_sequence", "baud_rate", "web_host", "web_port", "r_sec", "red_sec", "y_sec", "yellow_sec", "enable_camera_yolo", "camera_index"}

# Nilai durasi dikirim 1 byte (0..255) ke slave. Simpan peringatan yang sudah
# pernah dicetak supaya tidak spam log setiap kali properti diakses.
_CLAMP_WARNED = set()


def _clamp_u8(value, name: str) -> int:
    """Klem durasi ke 0..255 agar tidak wrap via '& 0xFF' saat packing."""
    try:
        v = int(value)
    except Exception:
        return 0
    if v < 0:
        key = (name, v)
        if key not in _CLAMP_WARNED:
            _CLAMP_WARNED.add(key)
            print(f"[CONFIG][WARN] {name}={v} di luar 0..255, diklem ke 0!")
        return 0
    if v > 255:
        key = (name, v)
        if key not in _CLAMP_WARNED:
            _CLAMP_WARNED.add(key)
            print(f"[CONFIG][WARN] {name}={v} di luar 0..255, diklem ke 255!")
        return 255
    return v


# EFSM/cloud config defaults
DEFAULT_INACTIVE_QUEUE_THRESHOLD = 5
DEFAULT_STARVATION_TOLERANCE = 30
DEFAULT_FALLBACK_SEQUENCE = []
DEFAULT_SATURATION_HEADWAY_SEC = 2.1
DEFAULT_RE_EVALUATE_INTERVAL_SEC = 10


def _parse_lanes(lanes, errors) -> tuple:
    """
    Parse lanes format: list of {"streams": [stream_id...], "lane_count": N}.
    Stream IDs are 0-indexed to match conflict_matrix (8x8 tetap kanonik).
    Jumlah lane group (port aktif) yang divalidasi: 1..NUM_STREAMS.
    Returns (lane_id_to_count: dict[int, int], lanes_info: list)
    """
    if lanes is None:
        return {}, []
    if not isinstance(lanes, list):
        errors.append("CRITICAL ERROR: 'lanes' harus berupa daftar [{'streams': [...], 'lane_count': N}, ...]!")
        return {}, []
    if not (1 <= len(lanes) <= NUM_STREAMS):
        errors.append(f"CRITICAL ERROR: 'lanes' harus memiliki 1..{NUM_STREAMS} entri (port aktif)!")
        return {}, []

    lane_id_to_count = {}
    lanes_info = []
    seen_streams = set()

    for idx, entry in enumerate(lanes):
        entry_prefix = f"entri lanes #{idx + 1}"
        if isinstance(entry, bool) or not isinstance(entry, dict):
            errors.append(
                f"CRITICAL ERROR: {entry_prefix} tidak valid: {entry!r} (harus objek {{'streams': [...], 'lane_count': N}})")
            continue

        raw_streams = entry.get("streams")
        if raw_streams is None or not isinstance(raw_streams, list) or len(raw_streams) < 1:
            errors.append(
                f"CRITICAL ERROR: {entry_prefix} 'streams' harus berupa daftar Stream ID yang tidak kosong.")
            continue

        raw_lane_count = entry.get("lane_count")
        if isinstance(raw_lane_count, bool) or not isinstance(raw_lane_count, int) or raw_lane_count < 1:
            errors.append(
                f"CRITICAL ERROR: {entry_prefix} 'lane_count' harus integer >= 1!")
            continue

        valid_stream_ids = []
        entry_ok = True
        for sid in raw_streams:
            if isinstance(sid, bool) or not isinstance(sid, int) or not (0 <= sid < NUM_STREAMS):
                errors.append(
                    f"CRITICAL ERROR: Stream ID '{sid}' tidak valid di {entry_prefix}! Hanya 0-{NUM_STREAMS - 1} yang diperbolehkan.")
                entry_ok = False
                continue
            if sid in seen_streams:
                errors.append(
                    f"CRITICAL ERROR: Duplikat stream ID {sid} di 'lanes'!")
                entry_ok = False
                continue
            seen_streams.add(sid)
            lane_id_to_count[sid] = raw_lane_count
            valid_stream_ids.append(sid)

        if not entry_ok:
            continue

        lanes_info.append({
            "streams": list(valid_stream_ids),
            "lane_count": raw_lane_count,
        })

    return lane_id_to_count, lanes_info


def _normalize_fallback_phases(raw_fb, conflict_matrix, errors):
    """Normalisasi & validasi fallback_sequence.
    Mengembalikan list [{'mask': int, 'duration_s': int}, ...] atau None jika error fatal.
    """
    if raw_fb is None:
        return []
    if not isinstance(raw_fb, list):
        errors.append("CRITICAL ERROR: 'fallback_sequence' harus berupa list.")
        return []

    phases = []
    for idx, entry in enumerate(raw_fb):
        mask = 0
        dur = 0
        active_ids = []
        try:
            if isinstance(entry, dict):
                if "mask" in entry:
                    mval = entry["mask"]
                    if isinstance(mval, bool) or not isinstance(mval, int):
                        errors.append(f"CRITICAL ERROR: Fallback phase #{idx} 'mask' harus integer.")
                        continue
                    mask = mval
                    for b in range(NUM_STREAMS):
                        if mask & (1 << b):
                            active_ids.append(b)
                else:
                    active = entry.get("active_streams", entry.get("streams", []))
                    if active is None:
                        active = []
                    if not isinstance(active, (list, tuple, set)):
                        errors.append(f"CRITICAL ERROR: Fallback phase #{idx} 'active_streams/streams' harus list.")
                        continue
                    for sid in active:
                        if isinstance(sid, bool) or not isinstance(sid, int) or not (0 <= sid < NUM_STREAMS):
                            errors.append(f"CRITICAL ERROR: Fallback phase #{idx} stream ID '{sid}' tidak valid (0-{NUM_STREAMS - 1}).")
                            continue
                        if sid in active_ids:
                            errors.append(f"CRITICAL ERROR: Fallback phase #{idx} duplikat stream ID {sid}.")
                            continue
                        active_ids.append(sid)
                        mask |= (1 << sid)
                dur_raw = entry.get("duration_s", entry.get("duration", 0))
            elif isinstance(entry, (list, tuple)) and len(entry) >= 2:
                first = entry[0]
                dur_raw = entry[1]
                if isinstance(first, bool):
                    errors.append(f"CRITICAL ERROR: Fallback phase #{idx} mask/streams tidak valid.")
                    continue
                elif isinstance(first, int):
                    mask = first
                    for b in range(NUM_STREAMS):
                        if mask & (1 << b):
                            active_ids.append(b)
                elif isinstance(first, (list, tuple, set)):
                    for sid in first:
                        if isinstance(sid, bool) or not isinstance(sid, int) or not (0 <= sid < NUM_STREAMS):
                            errors.append(f"CRITICAL ERROR: Fallback phase #{idx} stream ID '{sid}' tidak valid (0-{NUM_STREAMS - 1}).")
                            continue
                        if sid in active_ids:
                            errors.append(f"CRITICAL ERROR: Fallback phase #{idx} duplikat stream ID {sid}.")
                            continue
                        active_ids.append(sid)
                        mask |= (1 << sid)
                else:
                    errors.append(f"CRITICAL ERROR: Fallback phase #{idx} format tidak dikenali.")
                    continue
            else:
                errors.append(f"CRITICAL ERROR: Fallback phase #{idx} format tidak valid.")
                continue

            if isinstance(dur_raw, bool) or not isinstance(dur_raw, (int, float)):
                errors.append(f"CRITICAL ERROR: Fallback phase #{idx} duration tidak valid.")
                continue
            dur = int(dur_raw)
            if dur < 0 or dur > 255:
                errors.append(f"CRITICAL ERROR: Fallback phase #{idx} duration {dur} di luar rentang 0-255.")
                continue
            if mask < 0 or mask > 0xFF:
                errors.append(f"CRITICAL ERROR: Fallback phase #{idx} mask {mask} di luar rentang 0-255.")
                continue

            # conflict check within phase
            if isinstance(conflict_matrix, list) and len(conflict_matrix) == NUM_STREAMS:
                for i in range(len(active_ids)):
                    for j in range(i + 1, len(active_ids)):
                        s1 = active_ids[i]
                        s2 = active_ids[j]
                        try:
                            if conflict_matrix[s1][s2] == 1 or conflict_matrix[s2][s1] == 1:
                                errors.append(f"CRITICAL ERROR: Fallback sequence phase {idx} memiliki stream aktif konflik {s1} dan {s2}!")
                        except Exception:
                            pass

            phases.append({"mask": mask & 0xFF, "duration_s": dur})
        except Exception as e:
            errors.append(f"CRITICAL ERROR: Fallback phase #{idx} gagal diproses: {e}")
            continue

    return phases


def _validate_conflict_matrix(cm, errors):
    if cm is None:
        errors.append("CRITICAL ERROR: 'conflict_matrix' wajib ada!")
        return False
    if not isinstance(cm, list) or len(cm) != NUM_STREAMS:
        errors.append(f"CRITICAL ERROR: 'conflict_matrix' harus list {NUM_STREAMS}x{NUM_STREAMS}!")
        return False
    ok = True
    for i, row in enumerate(cm):
        if not isinstance(row, list) or len(row) != NUM_STREAMS:
            errors.append(f"CRITICAL ERROR: conflict_matrix baris {i} harus list panjang {NUM_STREAMS}!")
            ok = False
            continue
        for j, val in enumerate(row):
            if isinstance(val, bool):
                continue
            if not isinstance(val, int) or val not in (0, 1):
                errors.append(f"CRITICAL ERROR: conflict_matrix[{i}][{j}] harus 0/1!")
                ok = False
    return ok


def _validate_lanes_vs_conflict_matrix_strict(lanes_info, conflict_matrix, errors):
    """Cross-check lanes array against conflict_matrix to catch deadlocks. Strict (no mutation)."""
    if not lanes_info or not conflict_matrix:
        return
    try:
        for entry in lanes_info:
            stream_ids = entry.get("streams", [])
            if len(stream_ids) >= 2:
                for i in range(len(stream_ids)):
                    for j in range(i + 1, len(stream_ids)):
                        s1 = stream_ids[i]
                        s2 = stream_ids[j]
                        if 0 <= s1 < NUM_STREAMS and 0 <= s2 < NUM_STREAMS:
                            if conflict_matrix[s1][s2] == 1 or conflict_matrix[s2][s1] == 1:
                                errors.append(
                                    f"CRITICAL ERROR: Deadlock - stream {s1} dan {s2} berbagi lane fisik tetapi konflik di conflict_matrix!")
    except Exception:
        pass


def _validate_and_parse(raw: dict, strict_save: bool = False) -> tuple:
    """Validasi + parsing tanpa melempar exception.

    Mengembalikan (errors, lane_id_to_count, lanes_info, normalized_fallback).
    strict_save=True memberlakukan aturan rentang byte dan validasi fallback/matrix penuh.
    """
    errors = []
    if not isinstance(raw, dict):
        errors.append("CRITICAL ERROR: Konfigurasi harus berupa objek JSON!")
        return errors, {}, [], []

    for key in REQUIRED_KEYS:
        if key not in raw:
            errors.append(
                f"CRITICAL ERROR: Kunci '{key}' hilang dari konfigurasi! Hentikan sistem.")

    # Validate numeric/integer fields
    int_fields = ["min_green", "max_extra_green", "conflict_zone_meter", "vehicle_speed_kmh", "baud_rate"]
    for key in int_fields:
        if key in raw:
            try:
                if isinstance(raw[key], bool):
                    raise ValueError("bool")
                val = int(raw[key])
                if key == "baud_rate" and val <= 0:
                    errors.append(f"CRITICAL ERROR: '{key}' harus > 0!")
                elif key != "baud_rate" and val < 0:
                    errors.append(f"CRITICAL ERROR: '{key}' tidak boleh negatif!")
            except Exception:
                errors.append(f"CRITICAL ERROR: '{key}' harus berupa angka bulat!")

    # Validate yellow
    has_yellow = False
    y_val = None
    for k in ["y_sec", "yellow_sec"]:
        if k in raw:
            try:
                if isinstance(raw[k], bool):
                    raise ValueError("bool")
                v = int(raw[k])
                if v < 0:
                    errors.append(f"CRITICAL ERROR: '{k}' tidak boleh negatif!")
                elif v > 255:
                    errors.append(f"CRITICAL ERROR: '{k}'={v} di luar rentang 0-255!")
                else:
                    y_val = v
                has_yellow = True
                break
            except Exception:
                errors.append(f"CRITICAL ERROR: '{k}' harus berupa angka bulat!")
                has_yellow = True
                break
    if not has_yellow:
        errors.append("CRITICAL ERROR: Konfigurasi harus menyertakan durasi kuning (y_sec/yellow_sec)!")

    # Derive r_sec from conflict_zone_meter and vehicle_speed_kmh (fault intolerant)
    r_computed = None
    try:
        czm = raw.get("conflict_zone_meter")
        vsm = raw.get("vehicle_speed_kmh")
        if czm is None or vsm is None:
            errors.append("CRITICAL ERROR: 'conflict_zone_meter' dan 'vehicle_speed_kmh' diperlukan untuk menghitung r_sec!")
        else:
            if isinstance(czm, bool) or isinstance(vsm, bool):
                raise ValueError("bool")
            czm_i = int(czm)
            vsm_i = int(vsm)
            if czm_i < 0 or vsm_i <= 0:
                errors.append("CRITICAL ERROR: 'conflict_zone_meter' tidak boleh negatif dan 'vehicle_speed_kmh' harus > 0!")
            else:
                r_sec_calc = math.ceil(czm_i / (vsm_i / 3.6))
                if r_sec_calc < 0:
                    errors.append("CRITICAL ERROR: r_sec hasil kalkulasi negatif!")
                elif r_sec_calc > 255:
                    errors.append(f"CRITICAL ERROR: r_sec hasil kalkulasi ({r_sec_calc}) di luar rentang 0-255!")
                else:
                    r_computed = r_sec_calc
    except Exception as e:
        errors.append(f"CRITICAL ERROR: Gagal menghitung r_sec dari conflict_zone_meter/vehicle_speed_kmh: {e}")

    has_red = False
    for k in ["r_sec", "red_sec"]:
        if k in raw:
            try:
                if isinstance(raw[k], bool):
                    raise ValueError("bool")
                v = int(raw[k])
                if v < 0:
                    errors.append(f"CRITICAL ERROR: '{k}' tidak boleh negatif!")
                elif v > 255:
                    errors.append(f"CRITICAL ERROR: '{k}'={v} di luar rentang 0-255!")
                has_red = True
                break
            except Exception:
                errors.append(f"CRITICAL ERROR: '{k}' harus berupa angka bulat!")
                has_red = True
                break
    if not has_red and r_computed is None:
        errors.append("CRITICAL ERROR: Konfigurasi harus menyertakan durasi merah valid (r_sec/red_sec) atau kalkulasi r_sec harus berada di rentang 0-255!")

    # Validate serial_port
    if "serial_port" in raw:
        sp = raw["serial_port"]
        if not isinstance(sp, str) or sp.strip() == "":
            errors.append("CRITICAL ERROR: 'serial_port' harus berupa string tidak kosong!")

    # Validate required numeric params
    for key in ["saturation_headway_sec", "re_evaluate_interval_sec", "yolo_poll_interval_sec"]:
        if key in raw:
            try:
                if isinstance(raw[key], bool):
                    raise ValueError("bool")
                v = float(raw[key])
                if v <= 0:
                    errors.append(f"CRITICAL ERROR: '{key}' harus > 0!")
            except Exception:
                errors.append(f"CRITICAL ERROR: '{key}' harus berupa angka!")

    cm = raw.get("conflict_matrix")
    cm_ok = _validate_conflict_matrix(cm, errors)

    lane_id_to_count, lanes_info = _parse_lanes(raw.get("lanes"), errors)

    if cm_ok and lanes_info:
        _validate_lanes_vs_conflict_matrix_strict(lanes_info, cm, errors)

    normalized_fallback = _normalize_fallback_phases(raw.get("fallback_sequence"), cm if cm_ok else None, errors)

    # stash computed r for in-memory convenience if valid
    if r_computed is not None and not any("r_sec hasil kalkulasi" in e for e in errors):
        raw["_r_sec_computed"] = r_computed

    return errors, lane_id_to_count, lanes_info, normalized_fallback


class ConfigManager:
    def __init__(self, config_path: str = None):
        self.config_path = config_path or CONFIG_FILE
        self.config = {}
        self._valid = False
        self._errors = []
        self._lane_id_to_count = {}
        self._lanes_info = []
        self._normalized_fallback = []
        self._last_mtime = None
        self._generation = 0
        self._lock = threading.RLock()

        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                raw = json.load(f)
            self._last_mtime = os.path.getmtime(self.config_path)
        except FileNotFoundError:
            self._errors = [
                "CRITICAL ERROR: File config.json tidak ditemukan! "
                "Gunakan 'config init' pada CLI atau salin data/config_example.json."]
            return
        except (OSError, json.JSONDecodeError) as e:
            self._errors = [f"CRITICAL ERROR: Gagal membaca konfigurasi: {e}"]
            return

        errors, lane_id_to_count, lanes_info, normalized_fallback = _validate_and_parse(raw)
        self._errors = errors
        if errors:
            return
        with self._lock:
            self.config = raw
            self._lane_id_to_count = lane_id_to_count
            self._lanes_info = lanes_info
            self._normalized_fallback = normalized_fallback
            self._valid = True

    @property
    def is_valid(self) -> bool:
        with self._lock:
            return self._valid

    @property
    def generation(self) -> int:
        with self._lock:
            return self._generation

    @property
    def errors(self) -> list:
        with self._lock:
            return list(self._errors)

    def get_config_snapshot(self) -> dict:
        with self._lock:
            # return deep-ish copy safe for JSON (preserve optional root keys like _ui_meta; strip legacy 'streams')
            return json.loads(json.dumps({k: v for k, v in self.config.items() if k not in ("_r_sec_computed", "streams")}))

    def get_default_config(self) -> dict:
        try:
            if self.is_valid:
                return self.get_config_snapshot()
        except Exception:
            pass
        try:
            with open(EXAMPLE_CONFIG_FILE, 'r', encoding='utf-8') as f:
                raw = json.load(f)
            errors, _, _, _ = _validate_and_parse(json.loads(json.dumps(raw)))
            if not errors:
                return {k: v for k, v in raw.items() if k != "_r_sec_computed"}
        except Exception:
            pass
        return {}

    def fetch_cloud(self):
        """Fetch configuration from cloud (pluggable). Falls back to local config with EFSM fields."""
        cfg = {}
        try:
            with self._lock:
                local = dict(self.config)
            if isinstance(local, dict):
                streams = local.get("streams") or local.get("cloud_streams")
                conflict_matrix = local.get("conflict_matrix") or local.get("conflicts")
                if streams is not None:
                    cfg["streams"] = streams
                if conflict_matrix is not None:
                    cfg["conflict_matrix"] = conflict_matrix
                for k in ["min_green", "max_extra_green", "inactive_queue_threshold", "starvation_tolerance",
                          "yellow_sec", "red_sec", "y_sec", "r_sec",
                          "fallback_sequence", "saturation_headway_sec", "re_evaluate_interval_sec"]:
                    if k in local:
                        cfg[k] = local[k]
                if "yellow_sec" not in cfg and "y_sec" in local:
                    try:
                        cfg["yellow_sec"] = int(local["y_sec"])
                    except Exception:
                        pass
        except Exception:
            pass
        return cfg

    def _load_from_disk(self, force: bool = False) -> bool:
        try:
            mtime = os.path.getmtime(self.config_path)
        except OSError:
            return False
        if not force and self._last_mtime is not None and mtime <= self._last_mtime:
            return False
        self._last_mtime = mtime

        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                raw = json.load(f)
        except (OSError, json.JSONDecodeError) as e:
            with self._lock:
                self._valid = False
                self._errors = [f"CRITICAL ERROR: Gagal membaca konfigurasi: {e}"]
            return False

        errors, lane_id_to_count, lanes_info, normalized_fallback = _validate_and_parse(raw)
        with self._lock:
            self._errors = errors
            if errors:
                self._valid = False
                return False
            self.config = raw
            self._lane_id_to_count = lane_id_to_count
            self._lanes_info = lanes_info
            self._normalized_fallback = normalized_fallback
            self._valid = True
            self._generation += 1
        return True

    def reload_if_changed(self) -> bool:
        """Muat ulang config.json jika berubah. Mengembalikan True jika valid."""
        return self._load_from_disk(force=False)

    def reload_from_disk(self) -> bool:
        """Paksa muat ulang config.json dari disk."""
        return self._load_from_disk(force=True)

    def _atomic_write(self, data: dict, target_path: str) -> tuple:
        try:
            abs_target = os.path.abspath(target_path)
            dir_name = os.path.dirname(abs_target) or "."
            os.makedirs(dir_name, exist_ok=True)
            fd, tmp_path = tempfile.mkstemp(prefix='config.', suffix='.tmp', dir=dir_name)
            try:
                with os.fdopen(fd, 'w', encoding='utf-8') as f:
                    json.dump(data, f, indent=4, ensure_ascii=False)
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(tmp_path, abs_target)
            finally:
                if os.path.exists(tmp_path):
                    try:
                        os.remove(tmp_path)
                    except OSError:
                        pass
        except OSError as e:
            return False, [f"CRITICAL ERROR: Gagal menulis konfigurasi: {e}"]
        return True, []

    def save_config(self, raw_data: dict, target_path: str = None) -> tuple:
        """Validasi penuh dan simpan config secara atomik (replace penuh).

        Jika target_path menunjuk ke config kanonik runtime, state in-memory & mtime diperbarui
        agar reload/hot-reload konsisten.
        """
        if not isinstance(raw_data, dict):
            return False, ["CRITICAL ERROR: Payload konfigurasi harus berupa objek JSON!"]

        effective_target = target_path if target_path not in (None, "") else self.config_path
        abs_target = os.path.abspath(effective_target)

        # work on a copy to allow computed fields without mutating caller
        data = json.loads(json.dumps(raw_data))
        errors, lane_id_to_count, lanes_info, normalized_fallback = _validate_and_parse(data, strict_save=True)
        if errors:
            return False, errors

        ok, write_errors = self._atomic_write(raw_data, abs_target)
        if not ok:
            return False, write_errors

        canonical = os.path.abspath(self.config_path)
        if abs_target == canonical:
            try:
                mtime = os.path.getmtime(canonical)
            except OSError:
                mtime = None
            with self._lock:
                self.config = data
                self._lane_id_to_count = lane_id_to_count
                self._lanes_info = lanes_info
                self._normalized_fallback = normalized_fallback
                self._valid = True
                self._errors = []
                self._last_mtime = mtime
                self._generation += 1
        return True, []

    def update_config(self, new_data: dict) -> tuple:
        """Gabungkan perubahan, validasi, baru tulis ke file (kompatibilitas)."""
        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                base = json.load(f)
        except (OSError, json.JSONDecodeError):
            base = {}
        if not isinstance(base, dict):
            base = {}
        merged = dict(base)
        if isinstance(new_data, dict):
            merged.update(new_data)
        else:
            return False, ["CRITICAL ERROR: Data update harus berupa objek!"]
        return self.save_config(merged)

    def print_all_config(self):
        with self._lock:
            valid = self._valid
            errors = list(self._errors)
        print("\n=== STATUS KONFIGURASI NODE ===")
        if not valid:
            print("Status            : TIDAK VALID — sistem menunggu perbaikan")
            for err in errors:
                print(f"  - {err}")
            print("===============================\n")
            return
        print("Status            : valid")
        print(f"Min Green         : {self.min_green} detik")
        print(f"Max Extra Green   : {self.max_extra_green} detik")
        print(f"Yellow Sec        : {self.yellow_sec} detik")
        print(f"Red Sec           : {self.red_sec} detik")
        print(f"Conflict Zone     : {self.conflict_zone_meter} meter")
        print(f"Vehicle Speed     : {self.vehicle_speed_kmh} m/s")
        print(f"Lanes (ID->count) : {self.lanes}")
        print(f"Serial Port       : {self.serial_port}")
        print(f"Baud Rate         : {self.baud_rate}")
        print(f"YOLO Poll Interval: {self.yolo_poll_interval_sec} detik")
        print(f"Camera YOLO       : {'AKTIF' if self.enable_camera_yolo else 'nonaktif'} (index={self.camera_index})")
        print("===============================\n")

    @property
    def min_green(self) -> int:
        with self._lock:
            return int(self.config["min_green"])

    @property
    def max_extra_green(self) -> int:
        with self._lock:
            return int(self.config["max_extra_green"])

    @property
    def conflict_zone_meter(self) -> int:
        with self._lock:
            return int(self.config["conflict_zone_meter"])

    @property
    def vehicle_speed_kmh(self) -> int:
        with self._lock:
            return int(self.config["vehicle_speed_kmh"])

    @property
    def lanes_info(self) -> list:
        with self._lock:
            return [dict(entry, streams=list(entry.get("streams", []))) for entry in self._lanes_info]

    @property
    def lanes(self) -> dict:
        with self._lock:
            return dict(self._lane_id_to_count)

    def validate_lanes_conflicts(self, conflict_matrix):
        # runtime warning helper (non-mutating)
        errors = []
        with self._lock:
            lanes_info = [dict(e, streams=list(e.get("streams", []))) for e in self._lanes_info]
        _validate_lanes_vs_conflict_matrix_strict(lanes_info, conflict_matrix, errors)
        if errors:
            for err in errors:
                print(f"[CONFIG][WARN] {err}")
        return len(errors) == 0

    @property
    def starvation_tolerance(self) -> int:
        with self._lock:
            return int(self.config.get("starvation_tolerance", DEFAULT_STARVATION_TOLERANCE))

    @property
    def yellow_sec(self) -> int:
        with self._lock:
            if "y_sec" in self.config:
                v = int(self.config["y_sec"])
            elif "yellow_sec" in self.config:
                v = int(self.config["yellow_sec"])
            else:
                raise KeyError("yellow duration not found")
        return _clamp_u8(v, "yellow_sec")

    @property
    def red_sec(self) -> int:
        with self._lock:
            if "r_sec" in self.config:
                v = int(self.config["r_sec"])
            elif "red_sec" in self.config:
                v = int(self.config["red_sec"])
            elif "_r_sec_computed" in self.config:
                v = int(self.config["_r_sec_computed"])
            else:
                try:
                    czm = int(self.config["conflict_zone_meter"])
                    vsm = int(self.config["vehicle_speed_kmh"])
                    if vsm <= 0:
                        raise KeyError("vehicle_speed_kmh must be > 0")
                    v = int(math.ceil(czm / (vsm / 3.6)))
                except Exception:
                    raise KeyError("red duration not found")
        return _clamp_u8(v, "red_sec")

    @property
    def fallback_sequence(self) -> list:
        """Fase fallback ternormalisasi untuk payload init serial: [{'mask': int, 'duration_s': int}, ...]."""
        with self._lock:
            return [dict(p) for p in self._normalized_fallback]

    @property
    def saturation_headway_sec(self) -> float:
        with self._lock:
            return float(self.config["saturation_headway_sec"])

    @property
    def re_evaluate_interval_sec(self) -> float:
        with self._lock:
            return float(self.config["re_evaluate_interval_sec"])

    @property
    def serial_port(self) -> str:
        with self._lock:
            return str(self.config["serial_port"])

    @property
    def baud_rate(self) -> int:
        with self._lock:
            if "baud_rate" in self.config:
                return int(self.config["baud_rate"])
            return 115200

    @property
    def yolo_poll_interval_sec(self) -> float:
        with self._lock:
            return float(self.config["yolo_poll_interval_sec"])

    @property
    def enable_camera_yolo(self) -> bool:
        with self._lock:
            return bool(self.config.get("enable_camera_yolo", False))

    @property
    def camera_index(self) -> int:
        with self._lock:
            try:
                return int(self.config.get("camera_index", 0))
            except Exception:
                return 0
