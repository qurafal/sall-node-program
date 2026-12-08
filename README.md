# Smart Traffic Light — Stream-Based Staggered Controller (SALLL / SIGAP-LALIN)

Raspberry Pi (master Node) + ESP32-S3 (slave) adaptive traffic-light controller. The master owns all green timers in RAM and sends state-change commands to the slave over a custom binary UART protocol. A FastAPI HTTP API lets the Web UI queue or force the next active stream set without touching ESP32 firmware.

## Architecture

```
┌────────────────────────────┐   Serial (115200)   ┌──────────────────────────┐
│  Raspberry Pi (master)     │   AB CD FF LEN CMD   │  ESP32-S3 (slave)        │
│  - yolo_worker            │ ── CMD_INIT ───────► │  - stream executor       │
│  - master_controller      │ ── CMD_SET_STREAM ─► │  - conflict enforcement  │
│  - web_server (FastAPI)   │ ── CMD_HEARTBEAT ───► │  - watchdog              │
│  - RE_EVALUATE logic      │ ◄── ACK_... ──────── │                          │
└────────────────────────────┘                      └──────────────────────────┘
```

## Project Structure

| Path | Purpose |
|------|---------|
| `src/main.py` | Entrypoint: loads config, starts YOLO worker, master controller, web server |
| `src/master_controller.py` | Master state machine (RE_EVALUATE, STREAM_TRANSITION, ACTIVE_FLOW, …) + Next Active Set Override |
| `src/serial_handler.py` | UART wrapper + frame parser; no-auto-reset open (`dtr=False`, `rts=False`) |
| `src/yolo_worker.py` | Per-stream vehicle-count provider: dummy/random legacy mode OR camera-based YOLO pipeline (motor sweep + inferFrame) |
| `src/protocol.py` | Command/ACK enums, frame build/parse; includes camera commands `CMD_CAM_HOME/GOTO`, `ACK_CAM_DONE/ERROR` |
| `src/config.py` | `ConfigManager`: JSON validation, hot-reload, atomic save |
| `src/web_server.py` | FastAPI app + `WebServerThread`; `/api/config`, `/api/control/next-set` |
| `data/config_example.json` | Config template (copy to `data/config.json` to run) |
| `data/config.json` | Live runtime config (gitignored; created at setup) |
| `web/dist/` | Frontend SPA build (copied here for serving) |
| `requirements.txt` | Python dependencies |

## Stream Model

- **8 streams** (Stream 0–7), renumbered from cloud config order
- Streams are non-conflicting groups that may run in parallel when allowed by the conflict matrix
- **Staggered start**: all selected non-conflicting streams start at T=0 simultaneously; stagger appears in end times only
- **Equalized green time**: all streams in one phase adopt the highest-priority stream's green time
- Conflict matrix is 8×8 where `conflict_matrix[i][j] == 1` means stream `i` conflicts with stream `j`

## Serial Protocol

Frame: `0xAB 0xCD 0xFF <LEN> <CMD> <PAYLOAD...>` (`LEN = 1 + len(payload)`)

| Hex | Command | Payload | Description |
|-----|---------|---------|-------------|
| 0x10 | CMD_INIT | `[Y_SEC, R_SEC, MATRIX(8), FB phases...]` | Initialize |
| 0x30 | CMD_SET_STREAM | `[Stream ID, Target State]` | 0x01=GREEN, 0x00=RED |
| 0x40 | CMD_HEARTBEAT | — | Keep-alive (resets slave watchdog) |
| 0x50 | CMD_RESYNC | — | Recovery/resync |
| 0x70 | CMD_CAM_HOME | — | Homing kamera ke limit switch (pos 0) |
| 0x71 | CMD_CAM_GOTO | `[target_pos 0..7]` | Gerak kamera ke posisi target |
| 0x72 | ACK_CAM_DONE | `[current_pos]` | Kamera selesai bergerak |
| 0x73 | ACK_CAM_ERROR | `[error_code]` | Error motor kamera (0x01–0x07) |
| 0x11 | ACK_INIT_OK | — | Init acknowledged |
| 0x31 | ACK_TRANSITION | — | Transition completed |
| 0xFF | ACK_REJECTED | — | Transition rejected |

## Master States

```
INIT_CLOUD → INIT_HARDWARE → RE_EVALUATE → STREAM_TRANSITION → ACTIVE_FLOW
                                                                ↖FAULT ↗
                                                                PREEMPTION
```

## Next Active Set Override

The Web UI can schedule or force the next green stream set via HTTP (no firmware change):

- `POST /api/control/next-set` — `{"streams":[0,4],"duration_sec":20,"immediate":false}`
- `GET /api/control/next-set` — `{"pending": {...}}`
- `DELETE /api/control/next-set` — cancel queued override

When `immediate=true` and streams are green in `ACTIVE_FLOW`, the master immediately sets them to RED, waits the full `y_sec + r_sec` clearance (heartbeat every 1s), then applies the override on the next cycle.

## Configuration (`data/config.json`)

```json
{
    "min_green": 10,
    "max_extra_green": 40,
    "y_sec": 3,
    "conflict_zone_meter": 150,
    "vehicle_speed_kmh": 36,
    "saturation_headway_sec": 2.1,
    "re_evaluate_interval_sec": 10,
    "lanes": [[0,1],[2,3],[4,5],[6,7]],
    "streams": [{"lane_count": 2}, ... x8],
    "conflict_matrix": [[0]*8, ... x8],
    "fallback_sequence": [{"active_streams":[0,1,2,3],"duration_s":30}],
    "serial_port": "COM8",
    "baud_rate": 115200,
    "yolo_poll_interval_sec": 2,
    "enable_camera_yolo": true,
    "camera_index": 0
}
```

`r_sec` (all-red clearance) is derived from `conflict_zone_meter / (vehicle_speed_kmh / 3.6)`.

## Installation & OS Permissions

```bash
# 1. Create venv and install dependencies
python -m venv .venv
# Windows:
.venv\Scripts\activate
# Linux/macOS:
source .venv/bin/activate
pip install -r requirements.txt

# 2. Copy config template
cp data/config_example.json data/config.json
# Edit data/config.json (set serial_port, conflict matrix, etc.)

# 3. Serial port access (Linux): add user to dialout
sudo usermod -a -G dialout $USER
# Log out and back in for group change to take effect

# 4. Port 80 bind (Linux, if not root): grant CAP_NET_BIND_SERVICE
sudo setcap 'cap_net_bind_service=+ep' $(which python3)
# Or use a non-privileged port: WEB_PORT=8080 python src/main.py
```

## Running

```bash
python src/main.py
```

The master boots, waits for a valid `data/config.json`, starts the YOLO worker and HTTP API, then runs the state machine. Web server failure (port in use, permission denied) does not stop the controller.

## Deploying the Web Frontend

Build the frontend SPA and copy its output into `web/dist/` so `web_server.py` can serve it:

```bash
# Example (adjust to your frontend toolchain):
cd web
npm run build
cp -r dist/* ../web/dist/   # or copy the built dist folder to web/dist/
```

The SPA fallback serves `index.html` for non-API routes; API routes under `/api/` are handled by FastAPI.

## Endpoint Summary

| Method | Endpoint | Description |
|--------|----------|-------------|
| GET | `/api/config` | Return live config JSON |
| POST | `/api/config` | Save + validate config, trigger hot-reload |
| GET | `/api/control/next-set` | Return pending next-active-set override |
| POST | `/api/control/next-set` | Schedule/force next green stream set |
| DELETE | `/api/control/next-set` | Cancel queued override |

See `DOCUMENTATION.md` for full technical reference.
