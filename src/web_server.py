import json
import os
import threading
import errno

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
    # Prioritas: snapshot in-memory valid, lalu contoh tervalidasi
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


def create_app(config_mgr, controller=None):
    try:
        from fastapi import FastAPI, Request
        from fastapi.responses import JSONResponse, FileResponse
        from fastapi.staticfiles import StaticFiles
    except Exception as e:
        raise RuntimeError(f"FastAPI tidak tersedia: {e}")

    app = FastAPI(title="SALL Node Config API")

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

        # Simpan ke config kanonik runtime
        try:
            target_path = getattr(config_mgr, "config_path", CONFIG_FILE)
            ok, errors = config_mgr.save_config(payload, target_path)
        except TypeError:
            # kompatibilitas bila signature lama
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
        return JSONResponse(status_code=200, content={"status": "ok", "message": "Config saved and reload triggered"})

    # ---------- Next Active Set Override ----------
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
            return JSONResponse(status_code=400, content={"status": "error", "errors": ["Payload harus berupa objek JSON."]})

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
            streams_cfg = config.get("streams", [])
            n = len(streams_cfg) if isinstance(streams_cfg, list) else 0
            for s in streams:
                if not (0 <= s < n):
                    errors.append(f"Stream ID {s} di luar rentang aktif (0-{max(n - 1, 0)}).")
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

    # Serve SPA from web/dist if present, with non-API fallback to index.html
    dist_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'web', 'dist'))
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
            # Jangan ganggu API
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


class WebServerThread:
    def __init__(self, config_mgr, controller=None, host='0.0.0.0', port=80):
        self.config_mgr = config_mgr
        self.controller = controller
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
            if getattr(err, 'errno', None) in (errno.EADDRINUSE, 98, 10048):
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
            import uvicorn
        except Exception as e:
            self._start_error = f"uvicorn tidak tersedia: {e}"
            print(f"[WEB][WARN] {self._start_error}. HTTP API dinonaktifkan, MasterController tetap berjalan.")
            return False
        try:
            app = create_app(self.config_mgr, self.controller)
            config = uvicorn.Config(
                app=app,
                host=self.host,
                port=self.port,
                log_level="info",
                access_log=False,
            )
            self._server = uvicorn.Server(config)
            # Jangan membajak signal handler (SIGINT/SIGTERM) thread utama
            try:
                self._server.install_signal_handlers = lambda: None  # type: ignore[attr-defined]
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

        self._thread = threading.Thread(target=_run, name="web_server", daemon=True)
        self._thread.start()
        self._started = True
        print(f"[WEB] HTTP API config berjalan di http://{self.host}:{self.port}")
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

