# Dokumentasi Teknis — SALLL / SIGAP-LALIN Node Master

Dokumentasi lengkap arsitektur, state machine, protokol serial, skema konfigurasi, referensi API, logika adaptif YOLO, dan troubleshooting untuk Node Master (Raspberry Pi) dalam sistem lampu lalu lintas adaptif.

---

## 1. Arsitektur Sistem & Model Concurrency

### 1.1 Diagram Alur Data

```
+---------------------+      UART (115200, 8N1)      +----------------------+
|   Raspberry Pi      | <============================> |   ESP32-S3 (slave)   |
|                     |  AB CD FF LEN CMD PAYLOAD    |                      |
|  +---------------+  |                              |  +---------------+   |
|  | yolo_worker   |──┼─(counts per stream)─────────►|  | stream exec   |   |
|  | (daemon th.)  |  |  random simulated counts     |  | FSM (green/   |   |
|  +---------------+  |                              |  |  red/all-red) |   |
|         |           |                              |  | watchdog 5s   |   |
|         v           |                              |  +---------------+   |
|  +---------------+  |                              +----------------------+
|  | master_ctrl   |──┼─ CMD_SET_STREAM / HEARTBEAT  |
|  | (main loop)   |  |                              |
|  +---------------+  |                              |
|         |           |                              |
|         v           |                              |
|  +---------------+  |                              |
|  | web_server    |◄─┼─ HTTP API (FastAPI/uvicorn)  |
|  | (daemon th.)  |  |  /api/config, /api/control/* |
|  +---------------+  |                              |
|         |           |                              |
+---------|-----------+                              |
          v                                          |
+---------------------+                              |
|   data/config.json  |                              |
|   (ConfigManager)   |                              |
+---------------------+                              |
          ^                                          |
          |                                          |
    POST /api/config  ───────────────────────────────┘  (hot-reload trigger)
```

### 1.2 Model Concurrency

| Komponen | Thread | Daemon | Tanggung Jawab |
|----------|--------|--------|----------------|
| Main loop (`master_controller.run`) | Main | N/A | State machine, serial I/O, transisi state |
| Web server (`uvicorn` via `WebServerThread`) | Thread `web_server` | **daemon=True** | HTTP API, tidak membajak signal handler (`install_signal_handlers` dinonaktifkan) |
| YOLO worker | Thread `yolo_worker` | **daemon=True** | Polling hitungan kendaraan per stream, reload config jika berubah |

Semua akses baca/tulis ke state bersama dilindungi dengan lock:

- `ConfigManager._lock = threading.RLock()` — melindungi `config`, `is_valid`, `errors`, dan semua properti (`min_green`, `conflict_matrix`, `streams`, dst).
- `MasterController._lock = threading.Lock()` — melindungi `_forced_next_set` (Next Active Set Override).
- `MasterController._reload_lock = threading.Lock()` — melindungi `_pending_config_reload` (hot-reload).
- `SerialHandler._write_lock = threading.Lock()` — melindungi tulisan serial (write + flush).
- `SerialHandler._cam_lock = threading.Lock()` — melindungi daftar listener kamera (ACK_CAM_DONE/ERROR demux ke YoLoWorker).

`cli.py` tidak ada di repositori ini (tidak ada CLI terpisah; konfigurasi melalui `/api/config` dan berkas `data/config.json`).

---

## 2. Master State Machine

### 2.1 States

| State | Deskripsi |
|-------|-----------|
| `INIT_CLOUD` | Muat konfigurasi dari cloud (fallback ke lokal) |
| `INIT_HARDWARE` | Buka serial, kirim `CMD_INIT` (matrix, y_sec, r_sec, fallback), tunggu `ACK_INIT_OK` |
| `RE_EVALUATE` | Pilih active set hijau berikutnya (adaptif YOLO atau override paksa) |
| `STREAM_TRANSITION` | RED stream keluar + clearance all-red, lalu GREEN stream masuk |
| `ACTIVE_FLOW` | Fase hijau berjalan; heartbeat 1s; cek expiry / gap-out / periodic re-eval |
| `PREEMPTION` | Preemption darurat (dipanggil via `trigger_preemption()`) |
| `FAULT` | Error fatal; coba resync dan kembali ke `INIT_HARDWARE` |

### 2.2 Alur Transisi Utama

```
INIT_CLOUD ──load_cloud_config──► INIT_HARDWARE
INIT_HARDWARE ──CMD_INIT + ACK_INIT_OK──► RE_EVALUATE
RE_EVALUATE ──re_evaluate() / override──► STREAM_TRANSITION
STREAM_TRANSITION ──RED+clearance+GREEN──► ACTIVE_FLOW
ACTIVE_FLOW ──expiry/gap-out/periodic/ambulance──► RE_EVALUATE
FAULT ──resync──► INIT_HARDWARE
```

### 2.3 Hot-Reload Konfigurasi

1. `POST /api/config` menyimpan config baru ke `data/config.json` (atomic write).
2. `request_config_reload()` set `_pending_config_reload = True` (dijaga `_reload_lock`).
3. Main loop consumes flag di awal setiap iterasi (`_consume_reload_request`).
4. `_perform_config_reload()`:
   - **Bersihkan** `_forced_next_set = None` (hindari indeks stream konfigurasi lama terbawa ke baru).
   - Quiesce: matikan semua stream hijau (`CMD_SET_STREAM(sid, 0x00)`).
   - Tunggu clearance `y_sec + r_sec` dengan `CMD_HEARTBEAT` setiap 1,0 s.
   - Reload config dari disk (`reload_from_disk`).
   - Terapkan ke runtime (`_refresh_runtime_from_config`, yolo `refresh_config`).
   - Kirim `CMD_RESYNC`, transisi ke `INIT_HARDWARE`.

### 2.4 Next Active Set Override

#### Alur Queued (`immediate=false`)

1. Web UI `POST /api/control/next-set` → `MasterController.set_next_active_set(streams, duration_sec, immediate=False)`.
2. Payload disimpan ke `_forced_next_set` (dijaga `_lock`).
3. Pada siklus `RE_EVALUATE` berikutnya, override diambil dan dikosongkan secara atomik:
   - `streams` jadi `active_set` berikutnya.
   - `duration_sec` digunakan jika valid (1–255), otherwise fallback `min_green`.
   - Seleksi adaptif YOLO **dilewati** untuk siklus ini.
4. STREAM_TRANSITION + ACTIVE_FLOW menjalankan fase hijau override.
5. Setelah siklus selesai, sistem otomatis kembali ke mode adaptif YOLO normal.

#### Alur Immediate (`immediate=true`)

1. Hanya berlaku jika state saat ini `ACTIVE_FLOW` dan ada stream hijau yang berjalan (`green_streams` non-kosong).
2. `set_next_active_set` menyimpan payload, lalu panggil `_run_immediate_override`:
   - Setiap stream hijau aktif di-RED (`CMD_SET_STREAM(sid, 0x00)`), tunggu `ACK_TRANSITION`.
   - `active_set`, `green_streams`, `stream_expires`, `next_active_set` dibersihkan.
   - Tunggu clearance `y_sec + r_sec` dengan `CMD_HEARTBEAT` setiap 1,0 s (hindari watchdog ESP32 5s).
3. Setelah clearance, transisi ke `RE_EVALUATE` → override segera dijalankan.

#### Validasi Keamanan Override

- `streams` wajib list integer unik, non-kosong, `0 <= sid < len(config.streams)`.
- Setiap pasangan `(i, j)` dalam `streams` dicek terhadap `config.conflict_matrix`; jika ada nilai `1` (konflik), permintaan ditolak dengan HTTP 400.
- `duration_sec` opsional; jika disertakan harus integer 1–255.

---

## 3. Spesifikasi Protokol Serial Biner

### 3.1 Format Frame

```
Byte 0-2: HEADER  = 0xAB 0xCD 0xFF
Byte 3:   LEN     = 1 + len(payload)  (1..64)
Byte 4:   CMD
Byte 5..: PAYLOAD (len = LEN - 1)
```

Slave menolak `LEN == 0` atau `LEN > 64`. Parser stateful hanya mengonsumsi byte ketika frame lengkap tersedia.

### 3.2 Tabel Command & ACK (Pi → ESP32 / ESP32 → Pi)

| Hex | Arahan | Nama | Payload | Keterangan |
|-----|--------|------|---------|------------|
| 0x10 | Pi→Slave | CMD_INIT | `[Y_SEC, R_SEC, MATRIX(8), FB phases...]` | Inisialisasi |
| 0x11 | Slave→Pi | ACK_INIT_OK | — | Init diterima |
| 0x30 | Pi→Slave | CMD_SET_STREAM | `[StreamID, TargetState]` | 0x01=GREEN, 0x00=RED |
| 0x31 | Slave→Pi | ACK_TRANSITION | — | Transisi selesai |
| 0x32 | — | ACK_CLEARED | — | Definisi enum, **tidak dipancarkan slave** saat ini |
| 0xFF | Slave→Pi | ACK_REJECTED | — | Transisi ditolak (conflict / SID tidak valid / state tidak valid) |
| 0x40 | Pi→Slave | CMD_HEARTBEAT | — | Keep-alive (reset watchdog 5s) |
| 0x50 | Pi→Slave | CMD_RESYNC | — | Pemulihan / resync |
| 0x70 | Pi→Slave | CMD_CAM_HOME | — | Homing kamera ke limit switch (pos 0) |
| 0x71 | Pi→Slave | CMD_CAM_GOTO | `[target_pos 0..7]` | Gerak kamera ke posisi target |
| 0x72 | Slave→Pi | ACK_CAM_DONE | `[current_pos]` | Kamera selesai bergerak |
| 0x73 | Slave→Pi | ACK_CAM_ERROR | `[error_code]` | Error motor kamera (0x01–0x07) |
| 0x01–0x07 | — | CamErrorCode | — | NOT_HOMED, BUSY, BAD_TARGET, TIMEOUT, STALL, WRONG_WAY, LIMIT_MISS |

### 3.3 Payload CMD_INIT

| Offset | Field | Ukuran | Keterangan |
|--------|-------|--------|------------|
| 0 | Y_SEC | 1 byte | Durasi kuning (detik) |
| 1 | R_SEC | 1 byte | Durasi all-red (detik) |
| 2–9 | MATRIX | 8 bytes | Byte K = conflict mask stream K (bit N = stream N konflik) |
| 10+ | Fallback phases | `[MASK, SEC]` pasang | Fase fallback dinamik |

### 3.4 Mekanisme Retry / Timeout

- `CMD_INIT`: satu kali retry terbatas pada timeout / no_serial / error; `FAULT` jika gagal kedua kalinya.
- `ACK_TRANSITION` per stream: timeout 2,0 s dengan heartbeat keep-alive.
- Expiry / gap-out di `ACTIVE_FLOW`: timeout 1,0 s, error tidak menghentikan mesin (dicatat saja).
- Heartbeat setiap 1,0 s di `ACTIVE_FLOW` dan selama clearance agar watchdog 5 detik ESP32 tidak memicu `FALLBACK_CYCLE`.

### 3.5 Konfigurasi No-Auto-Reset UART

`serial_handler._open()`:
- `dtr = False`, `rts = False` **sebelum** `.open()` (hindari toggle DTR/RTS yang me-reset ESP32).
- Setelah open, ulangi `dtr = False`, `rts = False`.
- POSIX: `termios.HUPCL` dinonaktifkan via `tcsetattr` (hindari reset saat proses Python ditutup/restart).
- `OPEN_SETTLE_SEC = 0.2` detik settle minimal setelah open.
- Buffer input/output dibuang sebelum dan setelah settle.

---

## 4. Skema Data Konfigurasi (`data/config.json`)

### 4.1 Flat Schema

| Field | Tipe | Wajib | Deskripsi |
|-------|------|-------|-----------|
| `min_green` | int | Ya | Durasi hijau minimal (detik) |
| `max_extra_green` | int | Ya | Durasi hijau ekstra maksimum (detik) |
| `y_sec` / `yellow_sec` | int | Ya | Durasi kuning clearance (detik, 0–255) |
| `conflict_zone_meter` | int | Ya | Jarak zona konflik (meter) |
| `vehicle_speed_kmh` | int | Ya | Kecepatan kendaraan (km/h) |
| `saturation_headway_sec` | float | Ya | Headway saturasi per lane (detik) |
| `re_evaluate_interval_sec` | float | Ya | Interval re-evaluasi periodik (detik) |
| `yolo_poll_interval_sec` | float | Ya | Interval polling YOLO (detik) |
| `enable_camera_yolo` | bool | Tidak | Aktifkan mode kamera (default False) |
| `camera_index` | int | Tidak | Index kamera OpenCV (default 0) |
| `lanes` | list[list[int]] | Ya | Grup lane: `[stream_id, ...]` per entri, 1–8 entri |
| `streams` | list[dict] | Ya | 1–8 entri, masing-masing butuh `lane_count` > 0 |
| `conflict_matrix` | list[list[int]] | Ya | Matriks 8×8 (0/1), simetris disarankan |
| `fallback_sequence` | list | Tidak | Fase fallback `[{"active_streams":[...],"duration_s":N}, ...]` |
| `serial_port` | str | Ya | Port serial (contoh `COM8`, `/dev/ttyUSB0`) |
| `baud_rate` | int | Tidak | Baud rate (default 115200) |
| `_ui_meta` | dict | Tidak | Metadata UI (dipertahankan, tidak diproses mesin) |
| `_r_sec_computed` | int | Tidak | Hasil perhitungan internal `r_sec` (disimpan config) |

### 4.2 Aturan Matriks Konflik 8×8

- Harus berupa list 8 baris, masing-masing list panjang 8.
- Setiap sel harus `0` atau `1` (boolean tidak diterima sebagai data matrix).
- `conflict_matrix[i][j] == 1` berarti stream `i` dan `j` **tidak boleh hijau bersamaan**.
- Divisualisasikan di CMD_INIT sebagai 8 byte mask (bit N = stream N konflik dengan stream byte-idx).

### 4.3 Perhitungan `r_sec`

```
r_sec = ceil(conflict_zone_meter / (vehicle_speed_kmh / 3.6))
```

Contoh: `conflict_zone_meter=150`, `vehicle_speed_kmh=36`:
- `36 km/h = 10 m/s`
- `r_sec = ceil(150 / 10) = 15 detik`

Hasil disimpan ke `_r_sec_computed` jika valid (0–255). Jika `r_sec` / `red_sec` disediakan secara eksplisit, nilai itu dipakai.

### 4.4 Fungsi `_ui_meta`

Kunci root opsional yang dipertahankan dalam snapshot konfigurasi (`get_config_snapshot`) untuk keperluan frontend, tetapi **tidak** diproses oleh logika mesin master.

### 4.5 Mekanisme Atomic Save

`ConfigManager.save_config()`:
1. Tulis ke berkas `.tmp` di folder tujuan.
2. `json.dump(..., indent=4, ensure_ascii=False)`.
3. `f.flush()` + `os.fsync(f.fileno())`.
4. `os.replace(tmp_path, abs_target)` (ganti atomik).
5. Jika target adalah config kanonik runtime, perbarui state in-memory + mtime agar reload konsisten.

---

## 5. Referensi Lengkap REST API

Semua response berupa JSON. Base path: `/api/`.

### 5.1 `GET /api/config`

Mengembalikan konfigurasi live dari `data/config.json`.

- **200 OK**: isi berkas config.
- **200 OK** (config tidak ditemukan): default config dari contoh.
- **500**: gagal membaca/parse berkas.

### 5.2 `POST /api/config`

Body JSON: objek konfigurasi lengkap.

- **200 OK**: `{"status":"ok","message":"Config saved and reload triggered"}` — config disimpan + hot-reload dipicu.
- **400 Bad Request**: `{"status":"error","errors":[...]}` — validasi gagal.
- **503**: controller tidak tersedia.

Contoh payload:
```json
{
    "min_green": 10,
    "max_extra_green": 40,
    "y_sec": 3,
    "conflict_zone_meter": 150,
    "vehicle_speed_kmh": 36,
    "lanes": [[0,1],[2,3],[4,5],[6,7]],
    "streams": [{"lane_count": 2}, ... x8],
    "conflict_matrix": [[0]*8, ... x8],
    "serial_port": "COM8",
    "baud_rate": 115200
}
```

Validasi matriks konflik diterapkan ketat (`_validate_conflict_matrix`): matriks harus 8×8, setiap sel 0/1.

### 5.3 `GET /api/control/next-set`

Mengembalikan status override yang sedang menunggu.

- **200 OK**: `{"status":"ok","pending": {"streams":[...],"duration_sec":N|null,"immediate":bool}}` atau `{"status":"ok","pending":null}` jika tidak ada.
- **503**: controller tidak tersedia.

### 5.4 `POST /api/control/next-set`

Body JSON: `{"streams":[0,4],"duration_sec":20,"immediate":false}`.

- **200 OK**: `{"status":"ok","message":"Override next active set telah disimpan","override":{...}}`
- **400 Bad Request**: `{"status":"error","errors":[...]}` — validasi gagal (streams kosong/duplikat/di luar rentang, pasangan konflik di matrix, duration_sec tidak valid).
- **500**: exception internal controller.
- **503**: controller tidak tersedia.

Validasi:
1. `streams` wajib list integer unik, non-kosong.
2. Setiap `sid`: `0 <= sid < len(config.streams)`.
3. Setiap pasangan `(i,j)`: `conflict_matrix[i][j]` dan `conflict_matrix[j][i]` harus tidak keduanya `1`.
4. `duration_sec` opsional: integer 1–255 jika disertakan.

### 5.5 `DELETE /api/control/next-set`

Batalkan override yang masih mengantre.

- **200 OK**: `{"status":"ok","cleared": true/false}` — `true` jika override dibersihkan, `false` jika tidak ada yang menunggu.
- **503**: controller tidak tersedia.

---

## 6. Logika Adaptif YOLO & Kalkulasi Durasi Hijau

### 6.1 Pemetaan Deteksi ke Streams / Lanes

`yolo_worker.get_stream_counts()`:

- **Mode legacy (default, `enable_camera_yolo=false`):** baca `config.lanes_info`, kumpulkan stream ID, hasilkan hitungan acak `{"car": 0–15, "motorcycle": 0–30, "truck": 0–3}` (prob. 20% kosong). Snapshot disimpan di `_last_stream_counts`.
- **Mode kamera (`enable_camera_yolo=true`):**
  - Lazy import `cv2`; jika gagal atau `cap` gagal dibuka → fallback dummy (counts acak tetap diproduksi, sistem tetap boot).
  - `_camera_positions(lanes_info)` mengambil `streams[0]` tiap entri → daftar posisi motor yang dikunjungi (mis. `[0,2,4,6]`).
  - `_streams_for_pos(lanes_info, pos)` mengumpulkan semua `streams` dari entri yang `streams[0]==pos` (mis. pos 0 → `[0,1]`).
  - Satu capture per posisi di-fan-out ke semua stream yang berbagi posisi itu.
  - `inferFrame(frame)` mengembalikan `(motor, car, truck)` (placeholder; integrasi model YOLO nyata di luar lingkup).
  - Snapshot thread-safe di bawah `_counts_lock`; `get_stream_counts()` mengembalikan copy snapshot.
  - Siklus: `CMD_CAM_HOME` (homing), lalu loop `CMD_CAM_GOTO(target)` → tunggu `ACK_CAM_DONE/ERROR` (timeout 3s) → settle 0,15s + grab → infer → update snapshot → lanjut posisi berikutnya.
  - Recovery per `ACK_CAM_ERROR`: `NOT_HOMED`→re-home; `BUSY`→sleep 0,25s tanpa re-home; `BAD_TARGET`/`TIMEOUT`/`STALL`/`WRONG_WAY`/`LIMIT_MISS`/`UNKNOWN`→cooldown + re-home. Loop tetap hidup.
  - Toggle `enable_camera_yolo` ke false saat runtime → release capture, masuk legacy.

### 6.2 Perhitungan PCU & Durasi Hijau (`re_evaluate`)

Untuk setiap stream:
```
pcu = cars * 1.0 + motorcycles * 0.3 + trucks * 2.5
queue = pcu
green_t = (pcu / lane_count) * saturation_headway_sec
green_t = clamp(green_t, min_green, min_green + max_extra_green)
```

### 6.3 Seleksi Active Set (Greedy Non-Conflict)

1. Urutkan stream menurun menurut `priority_score = (queue / lane_count * 1.0) + (max_wait * 0.5)`.
2. Pilih secara bersamaan (greedy): stream masuk ke `active_set` jika tidak konflik dengan stream yang sudah dipilih (cek `conflict_matrix` kedua arah).
3. **Equalize green time**: semua stream dalam `active_set` adopsi `green_time` stream prioritas tertinggi.

### 6.4 Kondisi Gap-Out & Expiry (`ACTIVE_FLOW`)

Tiap detik (heartbeat):
- **Expiry**: jika `now >= stream.expires_at` → set RED, picu `RE_EVALUATE`.
- **Gap-out**: jika `now > (expires - green_t + min_green)` dan `queue == 0` → set RED, picu `RE_EVALUATE`.
- **Periodic**: jika `now - last_re_evaluate > re_evaluate_interval_sec` → picu `RE_EVALUATE` (kecuali min_green belum terpenuhi).
- **Emergency**: ambulance terdeteksi → kill conflicting streams, picu `RE_EVALUATE`.

### 6.5 Staggered Start

Semua stream dalam `active_set` dimulai T=0 secara bersamaan. Stagger muncul hanya pada end time (expires_at) yang berbeda-beda berdasarkan green_time masing-masing.

---

## 7. Troubleshooting Operasional

### 7.1 Port 80 Terkendala Izin (`PermissionError`)

**Gejala:** `[WEB][WARN] Gagal bind ke 0.0.0.0:80 (permission denied ...)`.

**Solusi:**
- Beri kemampuan bind port <1024 tanpa root:
  ```bash
  sudo setcap 'cap_net_bind_service=+ep' $(which python3)
  ```
- Atau gunakan port non-privilegi:
  ```bash
  WEB_PORT=8080 python src/main.py
  ```
- Web server gagal tidak mematikan controller; API hanya tidak tersedia.

### 7.2 Port Serial Sibuk / Tidak Ditemukan

**Gejala:** `serial open failed` atau port tidak bisa dibuka.

**Solusi:**
- Pastikan `serial_port` di `data/config.json` benar (`COM8` Windows, `/dev/ttyUSB0` Linux).
- Linux: tambahkan user ke grup `dialout`:
  ```bash
  sudo usermod -a -G dialout $USER
  ```
  (log out & login kembali).
- Pastikan tidak ada program lain yang membuka port yang sama.

### 7.3 Gagal Sinkronisasi dengan Slave (`ACK_INIT_OK` Timeout)

**Gejala:** Mesin terjebak di `INIT_HARDWARE` / `FAULT`.

**Solusi:**
- Pastikan ESP32-S3 sudah di-flash firmware slave yang kompatibel.
- Pastikan baud rate cocok (`115200` default).
- Periksa kabel UART (TX/RX tidak terbalik, GND bersama).
- `CMD_INIT` mencoba satu kali retry otomatis; jika tetap gagal, mesin ke `FAULT` dan mencoba resync tiap 2 detik.

### 7.4 Watchdog ESP32 Memicu `FALLBACK_CYCLE`

**Gejala:** Slave kembali ke fallback cycle secara prematur.

**Penyebab:** Gap heartbeat > 5 detik selama clearance atau transisi.

**Penanganan Kode:** Master mengirim `CMD_HEARTBEAT` setiap 1,0 s selama `_wait_ack_keepalive` dan clearance (`_run_immediate_override`, `_perform_config_reload`). Pastikan UART tidak tersendat oleh traffic lain.

### 7.5 Config Tidak Valid (`data/config.json`)

**Gejala:** Mesin menunggu di `INIT_CLOUD` dengan pesan `Konfigurasi tidak valid`.

**Solusi:**
- Periksa `data/config.json` terhadap template `data/config_example.json`.
- Pastikan `conflict_matrix` 8×8 dengan nilai 0/1 saja.
- Pastikan `lanes` memiliki 1–8 entri dan stream ID dalam rentang 0–7.
- Pastikan `streams` memiliki 1–8 entri dengan `lane_count` > 0.
- Edit berkas, simpan; `ConfigManager` akan `reload_if_changed` otomatis.

---

*Dokumen ini mencerminkan implementasi kode aktual di `src/`. Untuk panduan cepat setup, lihat `README.md`.*
