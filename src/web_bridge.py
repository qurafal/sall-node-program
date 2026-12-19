import json
import os
import threading
import asyncio
from typing import Set

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, FileResponse
from fastapi.staticfiles import StaticFiles
from fastapi.middleware.cors import CORSMiddleware
import uvicorn

from config import CONFIG_FILE, EXAMPLE_CONFIG_FILE


def _read_json_file(path):
    try:
        with open(path, 'r', encoding='utf-8') as f:
            return json.load(f), None
    except FileNotFoundError:
        return None, ("not_found", f"{os.path.basename(path)} tidak ditemukan")
    except (OSError, json.JSONDecodeError) as e:
        return None, ("invalid", f"Gagal membaca {os.path.basename(path)}: {e}")


def _get_default_config(config_mgr):
    try:
        if config_mgr is not None:
            if hasattr(config_mgr, "get_default_config"):
                cfg = config_mgr.get_default_config()
                if isinstance(cfg, dict) and cfg:
                    return cfg
            if getattr(config_mgr, "is_valid", False) and hasattr(config_mgr, "get_config_snapshot"):
                cfg = config_mgr.get_config_snapshot()
                if isinstance(cfg, dict):
                    return cfg
    except Exception:
        pass
    data, err = _read_json_file(EXAMPLE_CONFIG_FILE)
    if err is None and isinstance(data, dict):
        return data
    return {}


class ConnectionManager:
    def __init__(self):
        self.active_connections: Set[WebSocket] = set()
        self._lock = threading.Lock()

    async def connect(self, websocket: WebSocket):
        await websocket.accept()
        with self._lock:
            self.active_connections.add(websocket)

    def disconnect(self, websocket: WebSocket):
        with self._lock:
            self.active_connections.discard(websocket)

    async def broadcast(self, message: dict):
        with self._lock:
            connections = list(self.active_connections)
        if not connections:
            return

        async def _send_one(conn: WebSocket):
            try:
                await asyncio.wait_for(conn.send_json(message), timeout=1.5)
            except Exception:
                self.disconnect(conn)
                try:
                    await conn.close()
                except Exception:
                    pass

        await asyncio.gather(*(_send_one(c) for c in connections), return_exceptions=True)


def create_app(config_mgr, controller=None, command_processor=None):
    app = FastAPI(title="SALL Node Web Bridge")

    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"],
        allow_credentials=True,
        allow_methods=["*"],
        allow_headers=["*"],
    )

    manager = ConnectionManager()

    @app.get("/api/config")
    async def get_config():
        data, err = _read_json_file(CONFIG_FILE)
        if err is not None:
            code, _msg = err
            if code == "not_found":
                return JSONResponse(status_code=200, content=_get_default_config(config_mgr))
            return JSONResponse(status_code=500, content={"status": "error", "error": err[1]})
        return JSONResponse(status_code=200, content=data)

    @app.post("/api/config")
    async def post_config(request: Request):
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        if not isinstance(payload, dict):
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload konfigurasi harus berupa objek JSON."]})

        try:
            target_path = getattr(config_mgr, "config_path", CONFIG_FILE)
            ok, errors = config_mgr.save_config(payload, target_path)
        except TypeError:
            ok, errors = config_mgr.save_config(payload)
        if not ok:
            return JSONResponse(status_code=400, content={"status": "error", "errors": errors})

        if controller is not None and hasattr(controller, "request_config_reload"):
            try:
                controller.request_config_reload()
            except Exception as e:
                return JSONResponse(status_code=200, content={
                    "status": "ok",
                    "message": "Config saved but reload trigger failed",
                    "warning": str(e),
                })
        await manager.broadcast({"type": "config", "data": config_mgr.get_config_snapshot()})
        return JSONResponse(status_code=200, content={"status": "ok", "message": "Config saved and reload triggered"})

    def _ctrl():
        if controller is None or not hasattr(controller, "set_next_active_set"):
            return None
        return controller

    @app.post("/api/control/next-set")
    async def post_next_set(request: Request):
        ctrl = _ctrl()
        if ctrl is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Master controller tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        if not isinstance(payload, dict):
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload konfigurasi harus berupa objek JSON."]})

        errors = []
        streams = payload.get("streams")
        if not isinstance(streams, list) or len(streams) == 0:
            errors.append("'streams' harus berupa list integer yang tidak kosong.")
        else:
            for s in streams:
                if isinstance(s, bool) or not isinstance(s, int):
                    errors.append("Semua elemen 'streams' harus berupa integer.")
                    break
            if not errors and len(set(streams)) != len(streams):
                errors.append("'streams' tidak boleh memiliki duplikasi.")

        if not errors:
            config = getattr(config_mgr, "config", {}) or {}
            for s in streams:
                if not (0 <= s <= 7):
                    errors.append(f"Stream ID {s} di luar rentang 0..7.")
                    break

        if not errors:
            cm = config.get("conflict_matrix")
            if isinstance(cm, list) and all(isinstance(row, list) for row in cm):
                for a in range(len(streams)):
                    for b in range(a + 1, len(streams)):
                        si, sj = streams[a], streams[b]
                        try:
                            if cm[si][sj] == 1 or cm[sj][si] == 1:
                                errors.append(f"Stream {si} dan {sj} bersinggungan (conflict_matrix=1), tidak boleh aktif bersama.")
                                break
                        except Exception:
                            errors.append(f"Conflict matrix tidak mencakup stream {si} atau {sj}.")
                            break
                    if errors:
                        break
            else:
                errors.append("Conflict matrix konfigurasi tidak tersedia atau tidak valid.")

        if errors:
            return JSONResponse(status_code=400, content={"status": "error", "errors": errors})

        duration_sec = payload.get("duration_sec")
        if duration_sec is not None:
            if (
                isinstance(duration_sec, bool)
                or not isinstance(duration_sec, int)
                or not (1 <= duration_sec <= 255)
            ):
                return JSONResponse(status_code=400, content={"status": "error", "errors": ["'duration_sec' harus berupa integer dalam rentang 1..255."]})

        immediate = bool(payload.get("immediate", False))
        try:
            result = ctrl.set_next_active_set(list(streams), duration_sec=duration_sec, immediate=immediate)
        except Exception as e:
            return JSONResponse(status_code=500, content={"status": "error", "errors": [str(e)]})

        return JSONResponse(status_code=200, content={
            "status": "ok",
            "message": "Override next active set telah disimpan",
            "override": result,
        })

    @app.get("/api/control/next-set")
    async def get_next_set():
        ctrl = _ctrl()
        if ctrl is None or not hasattr(ctrl, "get_next_active_set"):
            return JSONResponse(status_code=503, content={"status": "error", "error": "Master controller tidak tersedia."})
        pending = ctrl.get_next_active_set()
        return JSONResponse(status_code=200, content={"status": "ok", "pending": pending})

    @app.delete("/api/control/next-set")
    async def delete_next_set():
        ctrl = _ctrl()
        if ctrl is None or not hasattr(ctrl, "clear_next_active_set"):
            return JSONResponse(status_code=503, content={"status": "error", "error": "Master controller tidak tersedia."})
        cleared = ctrl.clear_next_active_set()
        return JSONResponse(status_code=200, content={"status": "ok", "cleared": cleared})

    def _cp():
        return command_processor

    @app.post("/api/mode")
    async def post_mode(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        result = cp.process_command("SET_MODE", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/manual/set")
    async def post_manual_set(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        result = cp.process_command("MANUAL_SET", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/manual/batch")
    async def post_manual_batch(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        result = cp.process_command("MANUAL_BATCH", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/manual/all")
    async def post_manual_all(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        result = cp.process_command("MANUAL_ALL", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/manual/blink")
    async def post_manual_blink(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        result = cp.process_command("MANUAL_BLINK", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/emergency")
    async def post_emergency(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            payload = {}
        result = cp.process_command("EMERGENCY_ALL_RED", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/preempt")
    async def post_preempt(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa JSON valid."]})
        result = cp.process_command("PREEMPT_STREAM", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/hw/resync")
    async def post_resync(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        result = cp.process_command("RESYNC_HW", {})
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.post("/api/hw/test")
    async def post_test(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = await request.json()
        except Exception:
            payload = {}
        result = cp.process_command("TEST_LAMPS", payload)
        return JSONResponse(status_code=200 if result["ok"] else 400, content=result)

    @app.get("/api/status")
    async def get_status():
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        result = cp.process_command("GET_STATUS", {})
        return JSONResponse(status_code=200 if result["ok"] else 500, content=result)

    @app.get("/api/logs")
    async def get_logs(request: Request):
        cp = _cp()
        if cp is None:
            return JSONResponse(status_code=503, content={"status": "error", "error": "Command processor tidak tersedia."})
        try:
            payload = dict(request.query_params)
            payload = {k: int(v) if v.isdigit() else v for k, v in payload.items()}
        except Exception:
            payload = {}
        result = cp.process_command("GET_LOGS", payload)
        return JSONResponse(status_code=200 if result["ok"] else 500, content=result)
    @app.get("/api/cameras")
    async def get_cameras():
        yolo = getattr(controller, "yolo_worker", None) if controller is not None else None
        if yolo is None or not hasattr(yolo, "get_camera_snapshots"):
            return JSONResponse(status_code=200, content={"ok": True, "data": {}})
        return JSONResponse(status_code=200, content={"ok": True, "data": yolo.get_camera_snapshots()})

    # ---------- WebSocket ----------
    async def _handle_ws(websocket: WebSocket):
        await manager.connect(websocket)
        try:
            if config_mgr is not None and hasattr(config_mgr, "get_config_snapshot"):
                await websocket.send_json({"type": "config", "data": config_mgr.get_config_snapshot()})
            if controller is not None and hasattr(controller, "get_telemetry_snapshot"):
                await websocket.send_json({"type": "telemetry", **controller.get_telemetry_snapshot()})
            yolo = getattr(controller, "yolo_worker", None) if controller is not None else None
            if yolo is not None and hasattr(yolo, "get_camera_snapshots"):
                for snap in yolo.get_camera_snapshots().values():
                    await websocket.send_json(snap)

            while True:
                data = await websocket.receive_json()
                if not isinstance(data, dict):
                    continue
                action = data.get("action")
                request_id = data.get("request_id")
                if action:
                    cp = _cp()
                    if cp:
                        result = cp.process_command(action, data)
                        resp = {"type": "response", "action": action, **result}
                        if request_id is not None:
                            resp["request_id"] = request_id
                        await websocket.send_json(resp)
                        if action == "UPDATE_CONFIG" and result.get("ok"):
                            await manager.broadcast({"type": "config", "data": result.get("data")})
        except WebSocketDisconnect:
            manager.disconnect(websocket)
        except Exception as e:
            manager.disconnect(websocket)
            print(f"[WEB][WS] Error: {e}")

    @app.websocket("/ws")
    async def websocket_endpoint(websocket: WebSocket):
        await _handle_ws(websocket)

    @app.websocket("/ws/")
    async def websocket_endpoint_slash(websocket: WebSocket):
        await _handle_ws(websocket)

    @app.websocket("/")
    async def websocket_endpoint_root(websocket: WebSocket):
        await _handle_ws(websocket)

    async def telemetry_broadcast():
        last_cam_ts = {}
        while True:
            await asyncio.sleep(0.5)
            if controller and hasattr(controller, "get_telemetry_snapshot"):
                try:
                    snapshot = controller.get_telemetry_snapshot()
                    await manager.broadcast({"type": "telemetry", **snapshot})
                except Exception as e:
                    print(f"[WEB][WS] Broadcast error: {e}")
            yolo = getattr(controller, "yolo_worker", None) if controller is not None else None
            if yolo is not None and hasattr(yolo, "get_camera_snapshots"):
                try:
                    snaps = yolo.get_camera_snapshots()
                    for dir_key, snap in snaps.items():
                        ts = snap.get("ts")
                        if ts and last_cam_ts.get(dir_key) != ts:
                            last_cam_ts[dir_key] = ts
                            await manager.broadcast(snap)
                except Exception as e:
                    print(f"[WEB][WS] Camera broadcast error: {e}")

    @app.on_event("startup")
    async def startup_event():
        asyncio.create_task(telemetry_broadcast())

    # Serve SPA dari /home/rahmat/matkul-proyek-telematika/dist atau ../web/dist
    candidate_dists = [
        "/home/rahmat/matkul-proyek-telematika/dist",
        os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'web', 'dist')),
    ]
    dist_dir = next((d for d in candidate_dists if os.path.isdir(d)), candidate_dists[0])
    index_path = os.path.join(dist_dir, 'index.html')

    if os.path.isdir(dist_dir):
        assets_dir = os.path.join(dist_dir, 'assets')
        if os.path.isdir(assets_dir):
            try:
                app.mount('/assets', StaticFiles(directory=assets_dir), name='assets')
            except Exception:
                pass

        @app.get("/{full_path:path}")
        async def spa_fallback(full_path: str):
            if full_path.startswith("api/") or full_path == "api":
                return JSONResponse(status_code=404, content={"status": "error", "error": "Not found"})
            candidate = os.path.abspath(os.path.join(dist_dir, full_path))
            try:
                if full_path and os.path.commonpath([dist_dir, candidate]) == dist_dir and os.path.isfile(candidate):
                    return FileResponse(candidate)
            except Exception:
                pass
            if os.path.isfile(index_path):
                return FileResponse(index_path)
            return JSONResponse(status_code=404, content={"status": "error", "error": "SPA build belum tersedia"})

    return app


class WebBridge:
    def __init__(self, config_mgr, controller=None, command_processor=None, host='0.0.0.0', port=8000):
        self.config_mgr = config_mgr
        self.controller = controller
        self.command_processor = command_processor
        self.host = host
        self.port = int(port)
        self._thread = None
        self._server = None
        self._started = False
        self._start_error = None

    def _log_bind_error(self, err: Exception):
        is_perm = isinstance(err, PermissionError)
        is_in_use = False
        if isinstance(err, OSError):
            if getattr(err, 'errno', None) in (98, 10048):
                is_in_use = True
            msg = str(err).lower()
            if 'address already in use' in msg or 'only one usage of each socket address' in msg:
                is_in_use = True
        if is_perm or is_in_use:
            reason = "permission denied (port memerlukan privilege)" if is_perm else "address already in use"
            print(f"[WEB][WARN] Gagal bind ke {self.host}:{self.port} ({reason}): {err}. HTTP API dinonaktifkan, MasterController tetap berjalan.")
        else:
            print(f"[WEB][WARN] Gagal memulai web server di {self.host}:{self.port}: {err}. HTTP API dinonaktifkan, MasterController tetap berjalan.")

    def start(self):
        try:
            app = create_app(self.config_mgr, self.controller, self.command_processor)
            config = uvicorn.Config(
                app=app,
                host=self.host,
                port=self.port,
                log_level="info",
                access_log=False,
            )
            self._server = uvicorn.Server(config)
            try:
                self._server.install_signal_handlers = lambda: None
            except Exception:
                pass
        except (PermissionError, OSError) as e:
            self._start_error = str(e)
            self._log_bind_error(e)
            self._server = None
            return False
        except Exception as e:
            self._start_error = str(e)
            print(f"[WEB][WARN] Gagal inisialisasi web server: {e}. HTTP API dinonaktifkan, MasterController tetap berjalan.")
            self._server = None
            return False

        def _run():
            try:
                self._server.run()
            except (PermissionError, OSError) as e:
                self._log_bind_error(e)
            except Exception as e:
                print(f"[WEB][ERR] Server berhenti: {e}. MasterController tetap berjalan.")

        self._thread = threading.Thread(target=_run, name="web_bridge", daemon=True)
        self._thread.start()
        self._started = True
        print(f"[WEB] Web Bridge berjalan di http://{self.host}:{self.port}")
        return True

    def stop(self):
        if self._server is not None:
            try:
                self._server.should_exit = True
                self._server.force_exit = True
            except Exception:
                pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)