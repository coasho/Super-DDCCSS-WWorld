"""Unit tests for hot-update delta selection and diagnostic log receiver service."""

from __future__ import annotations

import importlib.util
import io
import json
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
import zipfile
from http.server import ThreadingHTTPServer
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


class HotUpdateAndLogReceiverTests(unittest.TestCase):
    def test_hotpatch_delta_selection(self) -> None:
        pub = _load_module("fsim_publish_release", REPO_ROOT / "tools" / "launch" / "publish_release.py")
        prev = {
            "bin/flightsim-viewer.exe": "AAA",
            "share/flightsim/aircraft/f16c/f16c.glb": "BBB",
            "share/flightsim/aircraft/f22a/f22a.glb": "CCC",
            "runtime/python/python313.dll": "DDD",
        }
        cur = {
            "bin/flightsim-viewer.exe": "AAA",
            "share/flightsim/aircraft/f16c/f16c.glb": "BBB_NEW",
            "share/flightsim/aircraft/f22a/f22a.glb": "CCC",
            "runtime/python/python313.dll": "DDD",
            "config/version.json": "EEE",
        }
        self.assertTrue(pub.is_hotpatch_file("bin/flightsim-viewer.exe", prev, cur))
        self.assertTrue(pub.is_hotpatch_file("config/version.json", prev, cur))
        # Changed aircraft model is automatically pulled into incremental hotpatch!
        self.assertTrue(pub.is_hotpatch_file("share/flightsim/aircraft/f16c/f16c.glb", prev, cur))
        # Unchanged large assets stay out of hotpatch!
        self.assertFalse(pub.is_hotpatch_file("share/flightsim/aircraft/f22a/f22a.glb", prev, cur))
        self.assertFalse(pub.is_hotpatch_file("runtime/python/python313.dll", prev, cur))

    def test_log_receiver_auth_zip_and_index(self) -> None:
        recv = _load_module("fsim_log_receiver_test", REPO_ROOT / "tools" / "launch" / "fsim_log_receiver.py")
        with tempfile.TemporaryDirectory() as td:
            recv.LOG_DIR = Path(td)
            recv.AUTH_TOKEN = "unit_test_secret_token"
            recv._RATE_BUCKETS.clear()

            srv = ThreadingHTTPServer(("127.0.0.1", 0), recv.LogHandler)
            port = srv.server_address[1]
            t = threading.Thread(target=srv.serve_forever, daemon=True)
            t.start()
            try:
                base = f"http://127.0.0.1:{port}"
                # Health check
                with urllib.request.urlopen(f"{base}/healthz", timeout=5) as r:
                    self.assertEqual(r.status, 200)
                    self.assertTrue(json.loads(r.read().decode("utf-8"))["ok"])

                # Build valid diagnostic zip
                buf = io.BytesIO()
                with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
                    zf.writestr(
                        "summary.json",
                        json.dumps({
                            "version": "1.0.1",
                            "trigger": "manual",
                            "activeScenarioId": "runway_and_midair_impact",
                            "gpu": "RTX 5070 Ti",
                            "userNote": "unit test note",
                            "perf": {"fpsP50": 144.0, "fpsP1": 92.0, "frameMsP99": 10.8, "hitchCount250ms": 0},
                        }),
                    )
                    zf.writestr("viewer.log", "[info] test line\n")
                zip_bytes = buf.getvalue()

                # Unauthorized rejected with 401
                req_bad = urllib.request.Request(
                    f"{base}/fsim/upload-log",
                    data=zip_bytes,
                    headers={"Content-Type": "application/zip", "X-Fsim-Log-Token": "wrong"},
                    method="POST",
                )
                with self.assertRaises(urllib.error.HTTPError) as ctx:
                    urllib.request.urlopen(req_bad, timeout=5)
                self.assertEqual(ctx.exception.code, 401)

                # Valid upload accepted with 200 and indexed in index.jsonl
                req_ok = urllib.request.Request(
                    f"{base}/fsim/upload-log",
                    data=zip_bytes,
                    headers={
                        "Content-Type": "application/zip",
                        "X-Fsim-Log-Token": "unit_test_secret_token",
                        "X-Fsim-Trigger": "manual",
                        "X-Fsim-Version": "1.0.1",
                    },
                    method="POST",
                )
                with urllib.request.urlopen(req_ok, timeout=5) as r:
                    self.assertEqual(r.status, 200)
                    resp = json.loads(r.read().decode("utf-8"))
                    self.assertTrue(resp["ok"])
                    bundle_id = resp["bundleId"]
                    self.assertTrue((Path(td) / f"{bundle_id}.zip").is_file())

                index_lines = (Path(td) / "index.jsonl").read_text(encoding="utf-8").strip().splitlines()
                self.assertEqual(len(index_lines), 1)
                rec = json.loads(index_lines[0])
                self.assertEqual(rec["bundleId"], bundle_id)
                self.assertEqual(rec["scenario"], "runway_and_midair_impact")
                self.assertEqual(rec["fpsP50"], 144.0)
            finally:
                srv.shutdown()
                srv.server_close()
                t.join(timeout=3)


if __name__ == "__main__":
    unittest.main()
