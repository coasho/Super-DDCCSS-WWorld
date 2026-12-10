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
            "bin/libJSBSim.dll": "JSB1",
            "share/flightsim/clouds/cumulus.bin": "CLD1",
            "share/flightsim/aircraft/f16c/f16c.glb": "BBB",
            "share/flightsim/aircraft/f22a/f22a.glb": "CCC",
            "runtime/python/python313.dll": "DDD",
        }
        cur = {
            "bin/flightsim-viewer.exe": "AAA_NEW",
            "bin/libJSBSim.dll": "JSB1",
            "share/flightsim/clouds/cumulus.bin": "CLD1",
            "share/flightsim/aircraft/f16c/f16c.glb": "BBB_NEW",
            "share/flightsim/aircraft/f22a/f22a.glb": "CCC",
            "runtime/python/python313.dll": "DDD",
            "config/version.json": "EEE",
        }
        # Changed binaries/assets and release metadata are included.
        self.assertTrue(pub.is_hotpatch_file("bin/flightsim-viewer.exe", prev, cur))
        self.assertTrue(pub.is_hotpatch_file("config/version.json", prev, cur))
        self.assertTrue(pub.is_hotpatch_file("config/file-index.json", prev, cur))
        self.assertTrue(pub.is_hotpatch_file("share/flightsim/aircraft/f16c/f16c.glb", prev, cur))
        # Unchanged DLLs, clouds, aircraft, and Python runtime stay out of the delta!
        self.assertFalse(pub.is_hotpatch_file("bin/libJSBSim.dll", prev, cur))
        self.assertFalse(pub.is_hotpatch_file("share/flightsim/clouds/cumulus.bin", prev, cur))
        self.assertFalse(pub.is_hotpatch_file("share/flightsim/aircraft/f22a/f22a.glb", prev, cur))
        self.assertFalse(pub.is_hotpatch_file("runtime/python/python313.dll", prev, cur))

    def test_file_sync_objects_dedup_and_manifest_integrity(self) -> None:
        import gzip
        import hashlib

        pub = _load_module("fsim_publish_release", REPO_ROOT / "tools" / "launch" / "publish_release.py")
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            stage = root / "stage"
            objs = root / "objects"
            out_dir = root / "rel"
            out_dir.mkdir(parents=True)
            (stage / "bin").mkdir(parents=True)
            (stage / "dup").mkdir(parents=True)
            (stage / "config").mkdir(parents=True)

            (stage / "bin" / "app.bin").write_bytes(b"identical-binary-content" * 200)
            (stage / "dup" / "copy.bin").write_bytes(b"identical-binary-content" * 200)
            (stage / "config" / "version.json").write_text('{"version":"1.1.16"}\n', encoding="utf-8")

            cur_index = {
                f.relative_to(stage).as_posix(): pub.sha256_file(f)
                for f in sorted(stage.rglob("*"))
                if f.is_file()
            }
            meta = pub.build_file_sync_objects(
                stage,
                cur_index,
                objs,
                out_dir,
                release_id="1.1.16-unit",
                version="1.1.16",
                build_number=2026121003,
            )
            # 3 files but only 2 unique content-addressed objects (deduplicated!).
            self.assertEqual(meta["fileCount"], 3)
            self.assertEqual(meta["uniqueObjectCount"], 2)
            self.assertEqual(meta["compressedNew"], 2)

            gz_manifest = out_dir / "file-manifest.json.gz"
            self.assertEqual(pub.sha256_file(gz_manifest), meta["manifestSha256"])
            doc = json.loads(gzip.decompress(gz_manifest.read_bytes()).decode("utf-8"))
            self.assertEqual(doc["schemaVersion"], 2)
            self.assertEqual(doc["objectBasePath"], "objects")
            self.assertEqual(len(doc["files"]), 3)

            for entry in doc["files"]:
                low = entry["sha256"].lower()
                obj_file = objs / low[:2] / f"{low}.gz"
                self.assertTrue(obj_file.is_file())
                self.assertEqual(obj_file.stat().st_size, entry["gzBytes"])
                self.assertEqual(pub.sha256_file(obj_file), entry["gzSha256"])
                raw = gzip.decompress(obj_file.read_bytes())
                self.assertEqual(len(raw), entry["rawBytes"])
                self.assertEqual(hashlib.sha256(raw).hexdigest().upper(), entry["sha256"])

            # Second run reuses 100% of cached objects without recompressing.
            meta2 = pub.build_file_sync_objects(
                stage,
                cur_index,
                objs,
                out_dir,
                release_id="1.1.16-unit",
                version="1.1.16",
                build_number=2026121003,
            )
            self.assertEqual(meta2["compressedNew"], 0)
            self.assertEqual(meta2["reusedCached"], 2)
            self.assertEqual(meta2["manifestSha256"], meta["manifestSha256"])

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
