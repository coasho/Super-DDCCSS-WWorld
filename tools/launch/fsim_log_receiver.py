#!/usr/bin/env python3
"""Hardened HTTP diagnostic log receiver for Super-DDCCSS-WWorld.

Listens on 127.0.0.1:18446 behind Caddy (`https://45.62.126.137:8444/fsim/upload-log`).
Accepts complete ZIP diagnostic bundles (summary.json, perf_frames.csv, stutter_events.json,
viewer.log, python_live_console.log, runtime_events.log, optional crash minidumps), validates
authentication token, size cap, ZIP integrity, and per-IP rate limits, stores atomically into
FSIM_LOG_DIR, appends a structured entry to index.jsonl, and enforces retention quotas.
"""

from __future__ import annotations

import datetime as dt
import hashlib
import hmac
import io
import json
import os
import re
import secrets
import sys
import threading
import time
import zipfile
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

LISTEN_HOST = os.environ.get("FSIM_LOG_HOST", "127.0.0.1")
LISTEN_PORT = int(os.environ.get("FSIM_LOG_PORT", "18446"))
LOG_DIR = Path(os.environ.get("FSIM_LOG_DIR", "/srv/fsim-logs"))
AUTH_TOKEN = os.environ.get("FSIM_LOG_TOKEN", "")
MAX_BYTES = int(os.environ.get("FSIM_LOG_MAX_BYTES", str(16 * 1024 * 1024)))
MAX_FILES = int(os.environ.get("FSIM_LOG_MAX_FILES", "300"))
MAX_TOTAL_BYTES = int(os.environ.get("FSIM_LOG_MAX_TOTAL_BYTES", str(1024 * 1024 * 1024)))
RATE_PER_HOUR = int(os.environ.get("FSIM_LOG_RATE_PER_HOUR", "40"))

SAFE_TOKEN_RE = re.compile(r"[^A-Za-z0-9._-]+")
_LOCK = threading.Lock()
_RATE_BUCKETS: dict[str, deque[float]] = {}


def _sanitize(val: str, limit: int = 48) -> str:
    cleaned = SAFE_TOKEN_RE.sub("_", (val or "").strip())
    return cleaned[:limit] or "unknown"


def _allow_ip(ip: str) -> bool:
    now = time.monotonic()
    cutoff = now - 3600.0
    with _LOCK:
        q = _RATE_BUCKETS.setdefault(ip, deque())
        while q and q[0] < cutoff:
            q.popleft()
        if len(q) >= RATE_PER_HOUR:
            return False
        q.append(now)
        if len(_RATE_BUCKETS) > 4096:
            stale = [k for k, v in _RATE_BUCKETS.items() if not v or v[-1] < cutoff]
            for k in stale:
                del _RATE_BUCKETS[k]
        return True


def _prune_old_bundles() -> None:
    bundles = sorted(
        (p for p in LOG_DIR.iterdir() if p.is_file() and p.suffix in (".zip", ".json") and p.name != "index.jsonl"),
        key=lambda p: p.stat().st_mtime,
    )
    total = sum(p.stat().st_size for p in bundles)
    while bundles and (len(bundles) > MAX_FILES or total > MAX_TOTAL_BYTES):
        oldest = bundles.pop(0)
        try:
            sz = oldest.stat().st_size
            oldest.unlink()
            total -= sz
        except OSError:
            pass


def _extract_zip_summary(raw: bytes) -> dict:
    info: dict = {}
    with zipfile.ZipFile(io.BytesIO(raw), "r") as zf:
        names = zf.namelist()
        info["entries"] = names[:40]
        if "summary.json" in names:
            zi = zf.getinfo("summary.json")
            if zi.file_size <= 512 * 1024:
                data = zf.read("summary.json")
                parsed = json.loads(data.decode("utf-8", errors="replace"))
                if isinstance(parsed, dict):
                    info["summary"] = parsed
    return info


class LogHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args) -> None:
        ts = dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        sys.stderr.write(f"[{ts}] {self.address_string()} - {fmt % args}\n")
        sys.stderr.flush()

    def _send_json(self, status: int, payload: dict) -> None:
        raw = (json.dumps(payload, ensure_ascii=False) + "\n").encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _client_ip(self) -> str:
        xri = self.headers.get("X-Real-IP", "").strip()
        if xri:
            return xri
        xff = self.headers.get("X-Forwarded-For", "").strip()
        if xff:
            return xff.split(",")[0].strip()
        return self.client_address[0] if self.client_address else "unknown"

    def do_GET(self) -> None:
        if self.path in ("/healthz", "/fsim/upload-log/healthz"):
            self._send_json(200, {"ok": True, "service": "fsim-log-receiver"})
            return
        self._send_json(404, {"ok": False, "error": "not_found"})

    def do_POST(self) -> None:
        if self.path not in ("/fsim/upload-log", "/upload-log"):
            self._send_json(404, {"ok": False, "error": "not_found"})
            return

        if AUTH_TOKEN:
            supplied = self.headers.get("X-Fsim-Log-Token", "")
            if not hmac.compare_digest(supplied, AUTH_TOKEN):
                self._send_json(401, {"ok": False, "error": "unauthorized"})
                return

        ip = self._client_ip()
        if not _allow_ip(ip):
            self._send_json(429, {"ok": False, "error": "rate_limited"})
            return

        try:
            content_len = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            self._send_json(400, {"ok": False, "error": "invalid_content_length"})
            return

        if content_len <= 0:
            self._send_json(400, {"ok": False, "error": "empty_body"})
            return
        if content_len > MAX_BYTES:
            self._send_json(413, {"ok": False, "error": "payload_too_large", "maxBytes": MAX_BYTES})
            return

        body = self.rfile.read(content_len)
        if len(body) != content_len:
            self._send_json(400, {"ok": False, "error": "truncated_body"})
            return

        ctype = (self.headers.get("Content-Type") or "").lower()
        is_zip = body[:4] == b"PK\x03\x04" or "zip" in ctype
        extracted: dict = {}
        ext = ".zip" if is_zip else ".json"

        if is_zip:
            try:
                extracted = _extract_zip_summary(body)
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": f"invalid_zip: {exc}"})
                return
        else:
            try:
                parsed = json.loads(body.decode("utf-8"))
                if isinstance(parsed, dict):
                    extracted = {"summary": parsed}
            except Exception as exc:
                self._send_json(400, {"ok": False, "error": f"invalid_json: {exc}"})
                return

        now_utc = dt.datetime.now(dt.timezone.utc)
        stamp = now_utc.strftime("%Y%m%d-%H%M%S")
        trigger = _sanitize(self.headers.get("X-Fsim-Trigger") or extracted.get("summary", {}).get("trigger", "manual"), 24)
        ver = _sanitize(self.headers.get("X-Fsim-Version") or extracted.get("summary", {}).get("version", "0.0.0"), 32)
        rand_hex = secrets.token_hex(3)
        bundle_id = f"{stamp}-{trigger}-{ver}-{rand_hex}"
        sha256_hex = hashlib.sha256(body).hexdigest().upper()

        LOG_DIR.mkdir(parents=True, exist_ok=True)
        out_path = LOG_DIR / f"{bundle_id}{ext}"
        tmp_path = LOG_DIR / f".{bundle_id}{ext}.tmp"

        summary_obj = extracted.get("summary") if isinstance(extracted.get("summary"), dict) else {}
        perf = summary_obj.get("perf") if isinstance(summary_obj.get("perf"), dict) else {}
        index_record = {
            "receivedAtUtc": now_utc.strftime("%Y-%m-%dT%H:%M:%SZ"),
            "bundleId": bundle_id,
            "file": out_path.name,
            "bytes": len(body),
            "sha256": sha256_hex,
            "clientIp": ip,
            "trigger": trigger,
            "version": summary_obj.get("version", ver),
            "releaseId": summary_obj.get("releaseId", ""),
            "gitCommit": summary_obj.get("gitCommit", ""),
            "scenario": summary_obj.get("activeScenarioId", ""),
            "gpu": summary_obj.get("gpu", ""),
            "userNote": str(summary_obj.get("userNote", ""))[:240],
            "fpsP50": perf.get("fpsP50"),
            "fpsP1": perf.get("fpsP1"),
            "frameMsP99": perf.get("frameMsP99"),
            "frameMsMax": perf.get("frameMsMax"),
            "hitchCount100ms": perf.get("hitchCount100ms"),
            "hitchCount250ms": perf.get("hitchCount250ms"),
            "rssMb": perf.get("rssMb"),
            "entries": extracted.get("entries", []),
        }

        with _LOCK:
            tmp_path.write_bytes(body)
            tmp_path.replace(out_path)
            with (LOG_DIR / "index.jsonl").open("a", encoding="utf-8") as fp:
                fp.write(json.dumps(index_record, ensure_ascii=False) + "\n")
            _prune_old_bundles()

        self._send_json(
            200,
            {
                "ok": True,
                "bundleId": bundle_id,
                "bytes": len(body),
                "sha256": sha256_hex,
                "receivedAtUtc": index_record["receivedAtUtc"],
            },
        )


def main() -> int:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    server = ThreadingHTTPServer((LISTEN_HOST, LISTEN_PORT), LogHandler)
    sys.stderr.write(
        f"[fsim-log-receiver] listening on http://{LISTEN_HOST}:{LISTEN_PORT} -> {LOG_DIR}\n"
    )
    sys.stderr.flush()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
