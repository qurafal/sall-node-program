import queue
import threading
import json
import os
from typing import Any, Dict, List, Optional, Union

from protocol import Command, ManualColor, MasterState


class CommandProcessor:
    def __init__(self, master_controller):
        self.master = master_controller
        self._cmd_queue: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self._blink_enabled = False
        self._blink_streams: List[int] = []
        self._blink_interval_ms = 500
        self._blink_state: Dict[int, bool] = {}
        self._test_lamps_enabled = False
        self._test_lamps_step = 0
        self._test_lamps_stream = 0
        self._test_lamps_color = 0
        self._test_lamps_step_ms = 500
        self._last_test_lamps_time = 0.0

    def _validate_stream(self, stream: int) -> bool:
        return isinstance(stream, int) and 0 <= stream <= 7

    def _validate_color(self, color: str) -> Optional[int]:
        color_map = {
            "RED": ManualColor.RED,
            "YELLOW": ManualColor.YELLOW,
            "GREEN": ManualColor.GREEN,
            "OFF": ManualColor.OFF,
        }
        return color_map.get(color.upper())

    def _validate_streams_list(self, streams: List[int]) -> bool:
        if not isinstance(streams, list):
            return False
        for s in streams:
            if not self._validate_stream(s):
                return False
        return len(set(streams)) == len(streams)

    def process_command(self, action: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        try:
            if action == "SET_MODE":
                return self._cmd_set_mode(payload)
            elif action == "MANUAL_SET":
                return self._cmd_manual_set(payload)
            elif action == "MANUAL_BATCH":
                return self._cmd_manual_batch(payload)
            elif action == "MANUAL_ALL":
                return self._cmd_manual_all(payload)
            elif action == "MANUAL_BLINK":
                return self._cmd_manual_blink(payload)
            elif action == "EMERGENCY_ALL_RED":
                return self._cmd_emergency_all_red(payload)
            elif action == "PREEMPT_STREAM":
                return self._cmd_preempt_stream(payload)
            elif action == "GET_CONFIG":
                return self._cmd_get_config()
            elif action == "UPDATE_CONFIG":
                return self._cmd_update_config(payload)
            elif action == "RESYNC_HW":
                return self._cmd_resync_hw()
            elif action == "TEST_LAMPS":
                return self._cmd_test_lamps(payload)
            elif action == "GET_STATUS":
                return self._cmd_get_status()
            elif action == "GET_LOGS":
                return self._cmd_get_logs(payload)
            else:
                return {"ok": False, "message": f"Unknown action: {action}", "data": None}
        except Exception as e:
            return {"ok": False, "message": f"Internal error: {str(e)}", "data": None}

    def _cmd_set_mode(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        mode = payload.get("mode", "").upper()
        if mode not in ("AUTO", "MANUAL"):
            return {"ok": False, "message": "mode must be 'AUTO' or 'MANUAL'", "data": None}
        
        with self._lock:
            self.master._requested_mode = mode
        
        return {"ok": True, "message": f"Mode change to {mode} requested", "data": {"mode": mode}}

    def _cmd_manual_set(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if self.master.state != MasterState.MANUAL:
            return {"ok": False, "message": "MANUAL_SET only allowed in MANUAL mode", "data": None}
        
        stream = payload.get("stream")
        color_str = payload.get("color", "").upper()
        
        if not self._validate_stream(stream):
            return {"ok": False, "message": "stream must be integer 0..7", "data": None}
        
        color = self._validate_color(color_str)
        if color is None:
            return {"ok": False, "message": "color must be RED, YELLOW, GREEN, or OFF", "data": None}
        
        cmd_data = {
            "type": "MANUAL_SET",
            "stream": stream,
            "color": color,
        }
        self._cmd_queue.put(cmd_data)
        
        return {"ok": True, "message": f"Manual set queued: S{stream}={color_str}", "data": {"stream": stream, "color": color_str}}

    def _cmd_manual_batch(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if self.master.state != MasterState.MANUAL:
            return {"ok": False, "message": "MANUAL_BATCH only allowed in MANUAL mode", "data": None}
        
        items = payload.get("items", [])
        if not isinstance(items, list) or len(items) == 0:
            return {"ok": False, "message": "items must be non-empty list", "data": None}
        
        validated = []
        for item in items:
            stream = item.get("stream")
            color_str = item.get("color", "").upper()
            
            if not self._validate_stream(stream):
                return {"ok": False, "message": f"Invalid stream: {stream}", "data": None}
            
            color = self._validate_color(color_str)
            if color is None:
                return {"ok": False, "message": f"Invalid color: {color_str}", "data": None}
            
            validated.append({"stream": stream, "color": color, "color_str": color_str})
        
        for item in validated:
            self._cmd_queue.put({
                "type": "MANUAL_SET",
                "stream": item["stream"],
                "color": item["color"],
            })
        
        return {"ok": True, "message": f"Manual batch queued: {len(validated)} items", "data": {"items": [{"stream": i["stream"], "color": i["color_str"]} for i in validated]}}

    def _cmd_manual_all(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if self.master.state != MasterState.MANUAL:
            return {"ok": False, "message": "MANUAL_ALL only allowed in MANUAL mode", "data": None}
        
        color_str = payload.get("color", "").upper()
        color = self._validate_color(color_str)
        if color is None:
            return {"ok": False, "message": "color must be RED, YELLOW, GREEN, or OFF", "data": None}
        
        for stream in range(8):
            self._cmd_queue.put({
                "type": "MANUAL_SET",
                "stream": stream,
                "color": color,
            })
        
        return {"ok": True, "message": f"Manual all queued: all streams = {color_str}", "data": {"color": color_str}}

    def _cmd_manual_blink(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if self.master.state != MasterState.MANUAL:
            return {"ok": False, "message": "MANUAL_BLINK only allowed in MANUAL mode", "data": None}
        
        enabled = payload.get("enabled", False)
        streams = payload.get("streams", [])
        interval_ms = payload.get("interval_ms", 500)
        
        if not isinstance(enabled, bool):
            return {"ok": False, "message": "enabled must be boolean", "data": None}
        
        if not self._validate_streams_list(streams):
            return {"ok": False, "message": "streams must be list of unique integers 0..7", "data": None}
        
        if not isinstance(interval_ms, int) or interval_ms < 100:
            return {"ok": False, "message": "interval_ms must be integer >= 100", "data": None}
        
        with self._lock:
            self._blink_enabled = enabled
            self._blink_streams = streams
            self._blink_interval_ms = interval_ms
            if enabled:
                self._blink_state = {s: False for s in streams}
            else:
                self._blink_state = {}
        
        return {"ok": True, "message": f"Manual blink {'enabled' if enabled else 'disabled'}", "data": {"enabled": enabled, "streams": streams, "interval_ms": interval_ms}}

    def _cmd_emergency_all_red(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        with self._lock:
            self.master._requested_preemption = {
                "streams": [],
                "duration_sec": None,
            }
        
        return {"ok": True, "message": "Emergency all-red requested (enters PREEMPTION)", "data": None}

    def _cmd_preempt_stream(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        streams = payload.get("streams", [])
        duration_sec = payload.get("duration_sec")
        
        if not self._validate_streams_list(streams):
            return {"ok": False, "message": "streams must be list of unique integers 0..7", "data": None}
        
        if duration_sec is not None:
            if not isinstance(duration_sec, int) or not (1 <= duration_sec <= 255):
                return {"ok": False, "message": "duration_sec must be integer 1..255", "data": None}
        
        with self._lock:
            self.master._requested_preemption = {
                "streams": streams,
                "duration_sec": duration_sec,
            }
        
        return {"ok": True, "message": f"Preemption requested for streams {streams}", "data": {"streams": streams, "duration_sec": duration_sec}}

    def _cmd_get_config(self) -> Dict[str, Any]:
        try:
            config = self.master.config.get_config_snapshot()
            return {"ok": True, "message": "Config retrieved", "data": config}
        except Exception as e:
            return {"ok": False, "message": f"Failed to get config: {e}", "data": None}

    def _cmd_update_config(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        try:
            raw_cfg = payload.get("config") if isinstance(payload.get("config"), dict) else payload
            clean_cfg = {k: v for k, v in raw_cfg.items() if k not in ("action", "request_id")}
            target_path = getattr(self.master.config, "config_path", None)
            ok, errors = self.master.config.save_config(clean_cfg, target_path)
            if not ok:
                return {"ok": False, "message": "Config validation failed", "data": {"errors": errors}}

            if hasattr(self.master, "request_config_reload"):
                self.master.request_config_reload()

            return {
                "ok": True,
                "message": "Config saved and reload triggered",
                "data": self.master.config.get_config_snapshot(),
            }
        except Exception as e:
            return {"ok": False, "message": f"Failed to update config: {e}", "data": None}

    def _cmd_resync_hw(self) -> Dict[str, Any]:
        try:
            with self._lock:
                self.master._requested_resync = True
            return {"ok": True, "message": "Hardware resync requested", "data": None}
        except Exception as e:
            return {"ok": False, "message": f"Failed to request resync: {e}", "data": None}

    def _cmd_test_lamps(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if self.master.state != MasterState.MANUAL:
            return {"ok": False, "message": "TEST_LAMPS only allowed in MANUAL mode", "data": None}
        
        enabled = payload.get("enabled", False)
        step_ms = payload.get("step_ms", 500)
        
        if not isinstance(enabled, bool):
            return {"ok": False, "message": "enabled must be boolean", "data": None}
        
        if not isinstance(step_ms, int) or step_ms < 100:
            return {"ok": False, "message": "step_ms must be integer >= 100", "data": None}
        
        with self._lock:
            self._test_lamps_enabled = enabled
            self._test_lamps_step = 0
            self._test_lamps_stream = 0
            self._test_lamps_color = 0
            self._test_lamps_step_ms = step_ms
            self._last_test_lamps_time = 0.0
        
        return {"ok": True, "message": f"Test lamps {'started' if enabled else 'stopped'}", "data": {"enabled": enabled, "step_ms": step_ms}}

    def _cmd_get_status(self) -> Dict[str, Any]:
        try:
            snapshot = self.master.get_telemetry_snapshot()
            return {"ok": True, "message": "Status retrieved", "data": snapshot}
        except Exception as e:
            return {"ok": False, "message": f"Failed to get status: {e}", "data": None}

    def _cmd_get_logs(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        try:
            limit = payload.get("limit", 20)
            if not isinstance(limit, int) or limit < 1:
                limit = 20
            logs = getattr(self.master, "_activity_logs", [])[-limit:]
            return {"ok": True, "message": "Logs retrieved", "data": {"logs": logs}}
        except Exception as e:
            return {"ok": False, "message": f"Failed to get logs: {e}", "data": None}

    def get_pending_commands(self) -> List[Dict[str, Any]]:
        commands = []
        try:
            while True:
                cmd = self._cmd_queue.get_nowait()
                commands.append(cmd)
        except queue.Empty:
            pass
        return commands

    def get_blink_state(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "enabled": self._blink_enabled,
                "streams": list(self._blink_streams),
                "interval_ms": self._blink_interval_ms,
                "state": dict(self._blink_state),
            }

    def update_blink(self, current_time: float) -> List[Dict[str, Any]]:
        with self._lock:
            if not self._blink_enabled or not self._blink_streams:
                return []
            
            elapsed = (current_time - getattr(self, "_last_blink_time", 0)) * 1000
            if elapsed < self._blink_interval_ms:
                return []
            
            self._last_blink_time = current_time
            commands = []
            for stream in self._blink_streams:
                self._blink_state[stream] = not self._blink_state.get(stream, False)
                color = ManualColor.YELLOW if self._blink_state[stream] else ManualColor.OFF
                commands.append({
                    "type": "MANUAL_SET",
                    "stream": stream,
                    "color": color,
                })
            return commands

    def get_test_lamps_state(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "enabled": self._test_lamps_enabled,
                "step": self._test_lamps_step,
                "stream": self._test_lamps_stream,
                "color": self._test_lamps_color,
                "step_ms": self._test_lamps_step_ms,
            }

    def update_test_lamps(self, current_time: float) -> List[Dict[str, Any]]:
        with self._lock:
            if not self._test_lamps_enabled:
                return []
            
            elapsed = (current_time - self._last_test_lamps_time) * 1000
            if elapsed < self._test_lamps_step_ms:
                return []
            
            self._last_test_lamps_time = current_time
            commands = []
            
            color_sequence = [ManualColor.RED, ManualColor.YELLOW, ManualColor.GREEN]
            color_names = ["RED", "YELLOW", "GREEN"]
            
            stream = self._test_lamps_stream
            color_idx = self._test_lamps_color
            
            commands.append({
                "type": "MANUAL_SET",
                "stream": stream,
                "color": color_sequence[color_idx],
            })
            
            self._test_lamps_color += 1
            if self._test_lamps_color >= 3:
                self._test_lamps_color = 0
                self._test_lamps_stream += 1
                if self._test_lamps_stream >= 8:
                    self._test_lamps_stream = 0
                    self._test_lamps_enabled = False
            
            return commands