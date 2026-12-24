#!/usr/bin/env python3
"""ESP32-S3 气体监测服务器：托管网页 + 接收设备上报 + 下发控制指令。"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

PORT = int(os.environ.get("PORT", "18080"))
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
UI_PATH = os.path.join(BASE_DIR, "index.html")
STATE_PATH = os.path.join(BASE_DIR, "state.json")

DEVICE_TOKEN = "gasalarm-s3-9f3c2a"
DEVICE_TIMEOUT = 15.0
EVENT_CAP = 32
BUCKET_CAP = 60
SAVE_INTERVAL = 30.0

LOCK = threading.Lock()
STATE = {
    "report": None,
    "received_at": 0.0,
    "commands": [],
    "events": [],
    "buckets": {},
    "last_save": 0.0,
}


def load_snapshot():
    try:
        with open(STATE_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
        events = data.get("events")
        buckets = data.get("buckets")
        if isinstance(events, list):
            STATE["events"] = events[-EVENT_CAP:]
        if isinstance(buckets, dict):
            STATE["buckets"] = buckets
    except Exception:
        pass


def save_snapshot_locked():
    tmp = STATE_PATH + ".tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"events": STATE["events"], "buckets": STATE["buckets"]}, f)
        os.replace(tmp, STATE_PATH)
        STATE["last_save"] = time.time()
    except Exception:
        pass


def maybe_save_locked(now):
    if now - STATE["last_save"] >= SAVE_INTERVAL:
        save_snapshot_locked()


def add_bucket_locked(now, payload):
    try:
        pct = float(payload.get("pct") or 0.0)
    except Exception:
        pct = 0.0
    minute = int(now // 60 * 60)
    key = str(minute)
    bucket = STATE["buckets"].get(key)
    if bucket is None:
        bucket = {"epoch": minute, "sum": 0.0, "count": 0, "peak": 0.0}
        STATE["buckets"][key] = bucket
    bucket["sum"] += pct
    bucket["count"] += 1
    if pct > bucket["peak"]:
        bucket["peak"] = pct
    if len(STATE["buckets"]) > BUCKET_CAP:
        keys = sorted(STATE["buckets"].keys(), key=lambda k: int(k))
        for old in keys[:-BUCKET_CAP]:
            STATE["buckets"].pop(old, None)


def add_event_locked(now, payload):
    event = {
        "epoch": int(now),
        "boot": payload.get("boot", 0),
        "second": int(payload.get("uptimeSeconds") or 0),
        "raw": payload.get("raw", 0),
        "pct": payload.get("pct", 0),
        "reason": payload.get("reason", 0),
    }
    STATE["events"].append(event)
    if len(STATE["events"]) > EVENT_CAP:
        STATE["events"] = STATE["events"][-EVENT_CAP:]
    save_snapshot_locked()


def build_history_locked():
    buckets = []
    keys = sorted(STATE["buckets"].keys(), key=lambda k: int(k))[-BUCKET_CAP:]
    for key in keys:
        b = STATE["buckets"][key]
        count = b.get("count") or 0
        mean = (b.get("sum") or 0.0) / count if count else 0.0
        buckets.append({
            "epoch": int(b.get("epoch") or int(key)),
            "uptime": 0,
            "mean": round(mean, 1),
            "peak": round(float(b.get("peak") or 0.0), 1),
        })
    report = STATE["report"] or {}
    events = []
    for e in STATE["events"]:
        events.append({
            "epoch": int(e.get("epoch") or 0),
            "boot": e.get("boot", 0),
            "second": e.get("second", 0),
            "raw": e.get("raw", 0),
            "pct": e.get("pct", 0),
            "reason": e.get("reason", 0),
        })
    return {
        "ok": True,
        "boot": report.get("boot", 0),
        "samples": report.get("samples", 0),
        "alarms": report.get("alarms", 0),
        "alarmSeconds": report.get("alarmSeconds", 0),
        "events": events,
        "buckets": buckets,
        "current": {
            "raw": report.get("raw", 0),
            "pct": report.get("pct", 0),
            "reason": report.get("reason", 0),
            "alarm": bool(report.get("alarm")),
        },
        "now": int(time.time()),
    }


def handle_report(payload):
    if payload.get("token") != DEVICE_TOKEN:
        return None, 403
    with LOCK:
        now = time.time()
        prev = STATE["report"]
        try:
            alarms = int(payload.get("alarms") or 0)
        except Exception:
            alarms = 0
        prev_alarms = int(prev.get("alarms") or 0) if prev else 0
        if prev is not None and alarms > prev_alarms:
            for _ in range(min(alarms - prev_alarms, 5)):
                add_event_locked(now, payload)
        STATE["report"] = payload
        STATE["received_at"] = now
        add_bucket_locked(now, payload)
        cmds = []
        for item in STATE["commands"]:
            age = now - item.get("ts", 0)
            limit = 30 if item.get("kind") in ("test", "mute") else 600
            if age <= limit:
                cmds.append(item.get("cmd", ""))
        STATE["commands"] = []
        maybe_save_locked(now)
        return {"ok": True, "commands": cmds, "epoch": int(now)}, 200


def enqueue(kind, cmd):
    with LOCK:
        STATE["commands"].append({"kind": kind, "cmd": cmd, "ts": time.time()})


def valid_config(smoke, high, hyst, zero, full):
    return (1 <= zero < full and 1024 <= full <= 4095 and
            1 <= hyst < smoke < high <= 4095)


class Handler(BaseHTTPRequestHandler):
    server_version = "GasAlarm/1.0"
    protocol_version = "HTTP/1.1"
    timeout = 15

    def handle(self):
        try:
            super().handle()
        except (ConnectionResetError, BrokenPipeError, TimeoutError):
            pass

    def log_message(self, fmt, *args):
        path = getattr(self, "path", "")
        if path in ("/api/state", "/api/history", "/api/device/report", "/", "/favicon.ico"):
            return
        super().log_message(fmt, *args)

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, ensure_ascii=False, separators=(",", ":"))
        data = body.encode("utf-8") if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.close_connection = True
        self.end_headers()
        try:
            self.wfile.write(data)
        except Exception:
            pass

    def _json(self, code, obj):
        self._send(code, obj)

    def _error(self, code, message):
        self._json(code, {"ok": False, "error": message})

    def _read_body(self):
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except Exception:
            length = 0
        if length <= 0 or length > 65536:
            return b""
        return self.rfile.read(length)

    def _form(self):
        raw = self._read_body().decode("utf-8", "replace")
        return parse_qs(raw, keep_blank_values=True)

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/" or path == "/index.html":
            try:
                with open(UI_PATH, "rb") as f:
                    self._send(200, f.read(), "text/html; charset=utf-8")
            except Exception:
                self._error(500, "ui_missing")
            return
        if path == "/api/state":
            with LOCK:
                report = STATE["report"]
                age = time.time() - STATE["received_at"]
                if report is None or age > DEVICE_TIMEOUT:
                    self._error(503, "device offline")
                    return
                data = {k: v for k, v in report.items() if k != "token"}
            self._json(200, data)
            return
        if path == "/api/history":
            with LOCK:
                data = build_history_locked()
            self._json(200, data)
            return
        if path == "/favicon.ico":
            self._send(204, b"", "image/x-icon")
            return
        self._error(404, "not found")

    def do_POST(self):
        path = urlparse(self.path).path
        if path == "/api/device/report":
            body = self._read_body()
            try:
                payload = json.loads(body.decode("utf-8", "replace"))
                if not isinstance(payload, dict):
                    raise ValueError
            except Exception:
                self._error(400, "bad json")
                return
            result, code = handle_report(payload)
            if code != 200:
                self._error(code, "forbidden")
                return
            self._json(200, result)
            return

        form = self._form()
        if path == "/api/config":
            try:
                vals = [int(form[k][0]) for k in ("smoke", "high", "hysteresis", "zero", "full")]
            except Exception:
                self._error(400, "invalid_values")
                return
            smoke, high, hyst, zero, full = vals
            if not valid_config(smoke, high, hyst, zero, full):
                self._error(400, "invalid_range")
                return
            enqueue("config", "config:%d:%d:%d:%d:%d" % (smoke, high, hyst, zero, full))
            self._json(200, {"ok": True})
            return
        if path == "/api/mute":
            enabled = (form.get("enabled", ["0"])[0] in ("1", "true", "True"))
            enqueue("mute", "mute:1" if enabled else "mute:0")
            self._json(200, {"ok": True, "muteSeconds": 60 if enabled else 0})
            return
        if path == "/api/test":
            enqueue("test", "test")
            self._json(200, {"ok": True, "testSeconds": 3})
            return
        if path == "/api/time":
            self._json(200, {"ok": True, "epoch": int(time.time())})
            return
        if path == "/api/reset":
            enqueue("reset", "reset")
            with LOCK:
                STATE["events"] = []
                STATE["buckets"] = {}
                save_snapshot_locked()
            self._json(200, {"ok": True})
            return
        self._error(404, "not found")


class Server(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def handle_error(self, request, client_address):
        pass


def main():
    load_snapshot()
    srv = Server(("0.0.0.0", PORT), Handler)
    print("GasAlarm server on 0.0.0.0:%d" % PORT, flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
