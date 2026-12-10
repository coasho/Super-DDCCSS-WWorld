"""End-to-end tests for the built-in Live Scenario MCP system:
  - tools/mcp/fsim_mcp_server.py (stdio NDJSON + Content-Length + HTTP proxy)
  - src/applications/viewer/ViewerControlServer.{h,cpp} (compiled & exercised live over HTTP /mcp, /api/status, /api/command)

Covers:
  - MCP JSON-RPC 2.0 handshake (initialize, notifications/initialized, ping, tools/list, tools/call)
  - Full Live Scenario CRUD: create -> list -> get -> update -> run_live -> child runs -> replay/delete child run -> delete
  - Strict zero-orphan replay invariant (orphan .fsrec files without scenario.py are never listed or runnable)
  - Dynamic 35-aircraft platform catalog (with factual boom/drogue/none refueling hardware) & 6 USN/PLAN carrier presets
  - fsim.live_scenario Python API guide + AST syntax validation
  - Embedded C++ ViewerControlServer thread-safe pollPendingCommand / completeCommand round-trip + stdio transparent proxy
"""

from __future__ import annotations

import http.client
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
import urllib.error
import urllib.request

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
MCP_SERVER = REPO_ROOT / "tools" / "mcp" / "fsim_mcp_server.py"
VIEWER_SERVER_CPP = REPO_ROOT / "src" / "applications" / "viewer" / "ViewerControlServer.cpp"
JSON_CPP = REPO_ROOT / "src" / "foundation" / "core" / "Json.cpp"

EXPECTED_TOOLS = {
    "scenario_list",
    "scenario_get",
    "scenario_create",
    "scenario_update",
    "scenario_delete",
    "scenario_list_files",
    "scenario_read_file",
    "scenario_write_file",
    "scenario_delete_file",
    "scenario_run_live",
    "live_sim_control",
    "scenario_replay_child_run",
    "scenario_delete_child_run",
    "catalog_platforms",
    "catalog_carriers",
    "get_python_api_guide",
}

SAMPLE_SCENARIO_V1 = textwrap.dedent(
    '''\
    """Unit test Live Scenario."""

    SCENARIO_META = {
        "title": "福建舰实时弹射测试",
        "description": "实时 6-DOF 电磁弹射与回收测试想定。",
        "tags": ["carrier", "cv18", "unittest"],
        "origin_lat": 22.0,
        "origin_lon": 115.0,
        "local_solar_hour": 14.5,
        "weather": "few",
        "sea_state": 3,
        "default_view": "realistic",
    }


    def setup(sim):
        sim.add_carrier("CV-18", lat=22.0, lon=115.0, heading_deg=30.0, speed_ms=12.0, sea_state=3)
        sim.add_aircraft("shark-1", "jsbsim:fa18c", "blue", 22.001, 115.001, 30.0, 30.0, 72.0)


    def on_step(sim, t, dt):
        pass


    def on_command(sim, cmd):
        return {"ok": True, "cmd": cmd}
    '''
)

SAMPLE_SCENARIO_V2 = textwrap.dedent(
    '''\
    SCENARIO_META = {
        "title": "福建舰实时弹射测试 (修订版)",
        "description": "更新为战术视图与四级海况。",
        "tags": ("carrier", "cv18", "tacview"),
        "origin_lat": 21.8,
        "origin_lon": 115.4,
        "local_solar_hour": 16.0,
        "weather": "scattered",
        "sea_state": 4,
        "default_view": "tacview",
    }


    def setup(sim):
        sim.add_carrier("CV-18", lat=21.8, lon=115.4, heading_deg=45.0, speed_ms=13.5, sea_state=4)
    '''
)


def _run_mcp_session_ndjson(
    requests: list[dict],
    extra_args: list[str] | None = None,
    env_extra: dict[str, str] | None = None,
) -> list[dict]:
    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    if env_extra:
        env.update(env_extra)
    stdin_payload = "".join(json.dumps(req, ensure_ascii=False) + "\n" for req in requests)
    cmd = [sys.executable, "-B", str(MCP_SERVER), "--repo-root", str(REPO_ROOT)]
    if extra_args:
        cmd.extend(extra_args)
    proc = subprocess.run(
        cmd,
        input=stdin_payload.encode("utf-8"),
        capture_output=True,
        check=False,
        timeout=15,
        env=env,
    )
    if proc.returncode != 0:
        raise AssertionError(f"MCP server exited {proc.returncode}: {proc.stderr.decode('utf-8', 'replace')}")
    lines = [ln.strip() for ln in proc.stdout.decode("utf-8").splitlines() if ln.strip()]
    return [json.loads(ln) for ln in lines]


def _run_mcp_session_content_length(
    requests: list[dict],
    extra_args: list[str] | None = None,
) -> list[dict]:
    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    chunks: list[bytes] = []
    for req in requests:
        body = json.dumps(req, ensure_ascii=False).encode("utf-8")
        chunks.append(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii") + body)
    cmd = [sys.executable, "-B", str(MCP_SERVER), "--repo-root", str(REPO_ROOT)]
    if extra_args:
        cmd.extend(extra_args)
    proc = subprocess.run(
        cmd,
        input=b"".join(chunks),
        capture_output=True,
        check=False,
        timeout=15,
        env=env,
    )
    if proc.returncode != 0:
        raise AssertionError(f"MCP server exited {proc.returncode}: {proc.stderr.decode('utf-8', 'replace')}")

    buf = proc.stdout
    out: list[dict] = []
    pos = 0
    while pos < len(buf):
        sep = buf.find(b"\r\n\r\n", pos)
        if sep < 0:
            break
        hdr = buf[pos:sep].decode("ascii")
        length = 0
        for line in hdr.split("\r\n"):
            if line.lower().startswith("content-length:"):
                length = int(line.split(":", 1)[1].strip())
        body_start = sep + 4
        body_end = body_start + length
        out.append(json.loads(buf[body_start:body_end].decode("utf-8")))
        pos = body_end
    return out


def _http_json(url: str, method: str = "GET", payload: Any = None, extra_headers: dict[str, str] | None = None):
    data = None if payload is None else json.dumps(payload, ensure_ascii=False).encode("utf-8")
    headers = {"Accept": "application/json"}
    if data is not None:
        headers["Content-Type"] = "application/json; charset=utf-8"
    if extra_headers:
        headers.update(extra_headers)
    req = urllib.request.Request(url, data=data, method=method, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=5.0) as resp:
            raw = resp.read().decode("utf-8")
            return resp.status, dict(resp.headers), (json.loads(raw) if raw.strip() else None)
    except urllib.error.HTTPError as exc:
        raw = exc.read().decode("utf-8", "replace")
        try:
            body = json.loads(raw) if raw.strip() else None
        except ValueError:
            body = raw
        return exc.code, dict(exc.headers), body


def _plant_child_run(scenarios_dir: Path, scenario_id: str, run_id: str, seed: int = 42, duration_s: float = 18.5) -> Path:
    runs_dir = scenarios_dir / scenario_id / "runs"
    runs_dir.mkdir(parents=True, exist_ok=True)
    fsrec = runs_dir / f"{run_id}.fsrec"
    fsrec.write_bytes(b"FSREC_MOCK_DERIVED_RUN")
    (runs_dir / f"{run_id}.run.json").write_text(
        json.dumps(
            {
                "scenario_id": scenario_id,
                "run_id": run_id,
                "created_at": "2026-12-05T14:40:00Z",
                "seed": seed,
                "duration_s": duration_s,
                "script_sha256": "deadbeef",
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    (runs_dir / f"{run_id}.carriers.json").write_text("{}", encoding="utf-8")
    (runs_dir / f"{run_id}.tact").write_bytes(b"TACT")
    return fsrec


class TestFsimMcpServerHeadless(unittest.TestCase):
    def test_initialize_tools_catalogs_and_python_guide_over_stdio(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            responses = _run_mcp_session_ndjson(
                [
                    {
                        "jsonrpc": "2.0",
                        "id": 1,
                        "method": "initialize",
                        "params": {"protocolVersion": "2025-06-18", "clientInfo": {"name": "unittest", "version": "1.0"}},
                    },
                    {"jsonrpc": "2.0", "method": "notifications/initialized"},
                    {"jsonrpc": "2.0", "id": 2, "method": "ping"},
                    {"jsonrpc": "2.0", "id": 3, "method": "tools/list"},
                    {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "catalog_platforms", "arguments": {}}},
                    {
                        "jsonrpc": "2.0",
                        "id": 5,
                        "method": "tools/call",
                        "params": {"name": "catalog_platforms", "arguments": {"refuel_hardware": "boom"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 6,
                        "method": "tools/call",
                        "params": {"name": "catalog_platforms", "arguments": {"refuel_hardware": "drogue"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 7,
                        "method": "tools/call",
                        "params": {"name": "catalog_carriers", "arguments": {}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 8,
                        "method": "tools/call",
                        "params": {"name": "catalog_carriers", "arguments": {"navy": "PLAN"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 9,
                        "method": "tools/call",
                        "params": {"name": "get_python_api_guide", "arguments": {"topic": "all"}},
                    },
                ],
                extra_args=["--scenarios-dir", tmp, "--headless-only"],
            )
        by_id = {r["id"]: r for r in responses}

        self.assertEqual(by_id[1]["result"]["protocolVersion"], "2025-06-18")
        self.assertEqual(by_id[1]["result"]["serverInfo"]["name"], "fsim-mcp-server")
        self.assertEqual(by_id[2]["result"], {})

        tools = by_id[3]["result"]["tools"]
        self.assertEqual({t["name"] for t in tools}, EXPECTED_TOOLS)

        # Platform catalog: all 35 aircraft with factual refueling hardware & carrier classes.
        plat_data = by_id[4]["result"]["structuredContent"]
        self.assertEqual(plat_data["total_catalog"], 35)
        self.assertEqual(plat_data["count"], 35)
        by_ac = {row["id"]: row for row in plat_data["platforms"]}
        self.assertEqual(by_ac["f15c"]["refuel_hardware"], "boom")
        self.assertEqual(by_ac["f35a"]["refuel_hardware"], "boom")
        self.assertEqual(by_ac["fa18c"]["refuel_hardware"], "drogue")
        self.assertEqual(by_ac["j20a"]["refuel_hardware"], "drogue")
        self.assertEqual(by_ac["su27s"]["refuel_hardware"], "none")
        self.assertEqual(by_ac["kc135r"]["refuel_hardware"], "none")
        self.assertTrue(by_ac["kc135r"]["tanker_capable"])
        self.assertIn("boom", by_ac["kc135r"]["tanker_methods"])
        self.assertTrue(by_ac["kc46a"]["tanker_capable"])
        self.assertIn("boom", by_ac["kc46a"]["tanker_methods"])
        self.assertIn("drogue", by_ac["kc46a"]["tanker_methods"])
        self.assertTrue(by_ac["fa18c"]["carrier_capable"])
        self.assertFalse(by_ac["f16c"]["carrier_capable"])

        boom_ids = {row["id"] for row in by_id[5]["result"]["structuredContent"]["platforms"]}
        drogue_ids = {row["id"] for row in by_id[6]["result"]["structuredContent"]["platforms"]}
        self.assertIn("f15c", boom_ids)
        self.assertIn("f35a", boom_ids)
        self.assertNotIn("fa18c", boom_ids)
        self.assertIn("fa18c", drogue_ids)
        self.assertIn("ea18g", drogue_ids)
        self.assertNotIn("f35a", drogue_ids)

        # All 6 US/Chinese carrier presets.
        car_data = by_id[7]["result"]["structuredContent"]
        self.assertEqual(car_data["total_presets"], 6)
        car_by_id = {c["id"]: c for c in car_data["carriers"]}
        self.assertEqual(set(car_by_id.keys()), {"CV-16", "CV-17", "CV-18", "CVN-68", "CVN-76", "CVN-78"})
        self.assertEqual(car_by_id["CV-16"]["ski_jump_exit_angle_deg"], 14.0)
        self.assertEqual(car_by_id["CV-17"]["ski_jump_exit_angle_deg"], 12.0)
        self.assertEqual(car_by_id["CV-18"]["catapult_count"], 3)
        self.assertEqual(car_by_id["CV-18"]["launch_system"], "emals")
        self.assertEqual(car_by_id["CVN-78"]["catapult_count"], 4)
        self.assertEqual(car_by_id["CVN-78"]["wire_count"], 3)
        self.assertEqual(car_by_id["CVN-68"]["wire_count"], 4)

        plan_ids = {c["id"] for c in by_id[8]["result"]["structuredContent"]["carriers"]}
        self.assertEqual(plan_ids, {"CV-16", "CV-17", "CV-18"})

        # Python API guide + example script.
        guide = by_id[9]["result"]["structuredContent"]
        self.assertEqual(guide["sdk_module"], "fsim.live_scenario")
        self.assertIn("SCENARIO_META", guide["example_scenario_py"])
        self.assertIn("def setup(sim):", guide["example_scenario_py"])

    def test_full_crud_lifecycle_and_zero_orphan_rule(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            sdir = Path(tmp)
            # Plant orphan replays that MUST NEVER be exposed or runnable.
            (sdir / "orphan_top.fsrec").write_bytes(b"ORPHAN")
            orphan_dir = sdir / "orphan_no_script" / "runs"
            orphan_dir.mkdir(parents=True)
            (orphan_dir / "stray_run.fsrec").write_bytes(b"ORPHAN")

            # Step 1: Reject bad syntax, missing setup(), traversal id; then create valid scenario.
            r1 = _run_mcp_session_content_length(
                [
                    {
                        "jsonrpc": "2.0",
                        "id": 1,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {"id": "broken_syntax", "python_code": "def setup(sim:\n    pass\n"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 2,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {"id": "missing_setup", "python_code": "SCENARIO_META = {'title': 'No Setup'}\n"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 3,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {"id": "../escape", "python_code": SAMPLE_SCENARIO_V1},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 4,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {"id": "fujian_test", "python_code": SAMPLE_SCENARIO_V1},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 5,
                        "method": "tools/call",
                        "params": {"name": "scenario_list", "arguments": {}},
                    },
                ],
                extra_args=["--scenarios-dir", str(sdir), "--headless-only"],
            )
            by_id = {r["id"]: r["result"] for r in r1}
            self.assertTrue(by_id[1]["isError"])
            self.assertIn("SyntaxError", by_id[1]["structuredContent"]["error"])
            self.assertFalse((sdir / "broken_syntax").exists())
            self.assertTrue(by_id[2]["isError"])
            self.assertIn("def setup", by_id[2]["structuredContent"]["error"])
            self.assertTrue(by_id[3]["isError"])
            self.assertFalse(by_id[4]["isError"])
            self.assertTrue((sdir / "fujian_test" / "main.py").is_file())
            self.assertEqual(by_id[4]["structuredContent"]["entry_file"], "main.py")

            # Zero orphans exposed in scenario_list!
            sc_list = by_id[5]["structuredContent"]
            self.assertEqual(sc_list["count"], 1)
            self.assertEqual(sc_list["scenarios"][0]["id"], "fujian_test")
            self.assertEqual(sc_list["scenarios"][0]["title"], "福建舰实时弹射测试")
            self.assertEqual(sc_list["scenarios"][0]["derived_run_count"], 0)

            # Plant two derived child runs strictly under fujian_test/runs/
            _plant_child_run(sdir, "fujian_test", "run_001", seed=42, duration_s=12.5)
            _plant_child_run(sdir, "fujian_test", "run_002", seed=99, duration_s=24.0)

            # Step 2: get, reject bad update (preserving original), valid update, run headless,
            # reject orphan replay, delete one child run, then delete whole scenario (zero orphans left).
            r2 = _run_mcp_session_ndjson(
                [
                    {
                        "jsonrpc": "2.0",
                        "id": 10,
                        "method": "tools/call",
                        "params": {"name": "scenario_get", "arguments": {"scenario_id": "fujian_test"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 11,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_update",
                            "arguments": {"scenario_id": "fujian_test", "python_code": "def setup(:\n"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 12,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_update",
                            "arguments": {"scenario_id": "fujian_test", "python_code": SAMPLE_SCENARIO_V2},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 13,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_run_live",
                            "arguments": {"scenario_id": "fujian_test", "seed": 101},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 14,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_replay_child_run",
                            "arguments": {"scenario_id": "orphan_no_script", "run_id": "stray_run"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 15,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_delete_child_run",
                            "arguments": {"scenario_id": "fujian_test", "run_id": "run_001"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 16,
                        "method": "tools/call",
                        "params": {"name": "scenario_get", "arguments": {"scenario_id": "fujian_test"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 17,
                        "method": "tools/call",
                        "params": {"name": "scenario_delete", "arguments": {"scenario_id": "fujian_test"}},
                    },
                ],
                extra_args=["--scenarios-dir", str(sdir), "--headless-only"],
            )
            by_id2 = {r["id"]: r["result"] for r in r2}

            got = by_id2[10]["structuredContent"]
            self.assertEqual(got["derived_run_count"], 2)
            self.assertEqual({r["run_id"] for r in got["derived_runs"]}, {"run_001", "run_002"})
            self.assertIn("def setup(sim):", got["python_code"])

            # Bad update rejected; valid update succeeded.
            self.assertTrue(by_id2[11]["isError"])
            self.assertFalse(by_id2[12]["isError"])
            self.assertEqual(by_id2[12]["structuredContent"]["metadata"]["default_view"], "tacview")
            self.assertEqual(by_id2[12]["structuredContent"]["metadata"]["sea_state"], 4)

            # Headless run_live returns clean structured result (never errors on valid script).
            self.assertFalse(by_id2[13]["isError"])
            self.assertEqual(by_id2[13]["structuredContent"]["scenario_id"], "fujian_test")

            # Orphan replay rejected explicitly.
            self.assertTrue(by_id2[14]["isError"])
            self.assertIn("orphan", by_id2[14]["structuredContent"]["error"].lower())

            # Deleting child run removes .fsrec + sidecars while keeping run_002 & scenario.py.
            self.assertFalse(by_id2[15]["isError"])
            self.assertGreaterEqual(by_id2[15]["structuredContent"]["removed_files"], 4)
            self.assertFalse((sdir / "fujian_test" / "runs" / "run_001.fsrec").exists())
            self.assertFalse((sdir / "fujian_test" / "runs" / "run_001.carriers.json").exists())
            self.assertEqual(by_id2[16]["structuredContent"]["derived_run_count"], 1)

            # Deleting scenario removes entire folder including remaining child run_002 (zero orphans!).
            self.assertFalse(by_id2[17]["isError"])
            self.assertEqual(by_id2[17]["structuredContent"]["deleted_child_runs"], 1)
            self.assertFalse((sdir / "fujian_test").exists())

    def test_describe_and_offline_live_sim_control(self) -> None:
        proc = subprocess.run(
            [sys.executable, "-B", str(MCP_SERVER), "--repo-root", str(REPO_ROOT), "--describe"],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        desc = json.loads(proc.stdout)
        self.assertEqual({t["name"] for t in desc["tools"]}, EXPECTED_TOOLS)

        with tempfile.TemporaryDirectory() as tmp:
            responses = _run_mcp_session_ndjson(
                [
                    {
                        "jsonrpc": "2.0",
                        "id": 1,
                        "method": "tools/call",
                        "params": {"name": "live_sim_control", "arguments": {"action": "status"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 2,
                        "method": "tools/call",
                        "params": {"name": "live_sim_control", "arguments": {"action": "pause"}},
                    },
                ],
                extra_args=["--scenarios-dir", tmp, "--headless-only"],
            )
            by_id = {r["id"]: r["result"] for r in responses}
            self.assertFalse(by_id[1]["isError"])
            self.assertFalse(by_id[1]["structuredContent"]["viewer_online"])
            self.assertEqual(by_id[1]["structuredContent"]["live_status"]["mode"], "offline")
            self.assertTrue(by_id[2]["isError"])
            self.assertIn("not running", by_id[2]["structuredContent"]["error"])

    def test_multifile_project_mcp_tools_blank_earth_and_guards(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            sdir = Path(tmp)
            # Plant a legacy scenario.py project to verify backward compatibility alongside main.py
            legacy_dir = sdir / "legacy_demo"
            legacy_dir.mkdir(parents=True)
            (legacy_dir / "scenario.py").write_text(SAMPLE_SCENARIO_V1, encoding="utf-8")

            responses = _run_mcp_session_ndjson(
                [
                    # 1. Create blank empty-Earth scenario by omitting python_code
                    {
                        "jsonrpc": "2.0",
                        "id": 1,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {"id": "blank_earth", "title": "空地球演练"},
                        },
                    },
                    # 2. Atomic multi-file scenario creation in a single MCP call
                    {
                        "jsonrpc": "2.0",
                        "id": 2,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {
                                "id": "multi_fleet",
                                "python_code": SAMPLE_SCENARIO_V1,
                                "files": {
                                    "carriers/fleet.py": "SPEED_MS = 12.5\n",
                                    "params.json": '{"sea_state": 3}\n',
                                },
                            },
                        },
                    },
                    # 3. Atomic create rejects bad submodule syntax without creating directory
                    {
                        "jsonrpc": "2.0",
                        "id": 3,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {
                                "id": "bad_atomic",
                                "files": {"carriers/bad.py": "def broken(:\n"},
                            },
                        },
                    },
                    # 4. scenario_list_files / scenario_read_file / scenario_write_file / scenario_delete_file
                    {
                        "jsonrpc": "2.0",
                        "id": 4,
                        "method": "tools/call",
                        "params": {"name": "scenario_list_files", "arguments": {"scenario_id": "multi_fleet"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 5,
                        "method": "tools/call",
                        "params": {"name": "scenario_read_file", "arguments": {"scenario_id": "multi_fleet", "path": "carriers/fleet.py"}},
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 6,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_write_file",
                            "arguments": {"scenario_id": "multi_fleet", "path": "weather.py", "content": "WIND = 6.0\n"},
                        },
                    },
                    # 5. Path traversal, runs/, .codex, bad syntax, and entry-script deletion refusals
                    {
                        "jsonrpc": "2.0",
                        "id": 7,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_write_file",
                            "arguments": {"scenario_id": "multi_fleet", "path": "../escape.py", "content": "x=1\n"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 8,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_write_file",
                            "arguments": {"scenario_id": "multi_fleet", "path": "runs/hack.py", "content": "x=1\n"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 9,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_write_file",
                            "arguments": {"scenario_id": "multi_fleet", "path": ".codex/secret.py", "content": "x=1\n"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 10,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_delete_file",
                            "arguments": {"scenario_id": "multi_fleet", "path": "main.py"},
                        },
                    },
                    {
                        "jsonrpc": "2.0",
                        "id": 11,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_delete_file",
                            "arguments": {"scenario_id": "multi_fleet", "path": "carriers/fleet.py"},
                        },
                    },
                    # 6. Legacy scenario.py project listing
                    {
                        "jsonrpc": "2.0",
                        "id": 12,
                        "method": "tools/call",
                        "params": {"name": "scenario_list_files", "arguments": {"scenario_id": "legacy_demo"}},
                    },
                ],
                extra_args=["--scenarios-dir", str(sdir), "--headless-only"],
            )
            by_id = {r["id"]: r["result"] for r in responses}

            self.assertFalse(by_id[1]["isError"], by_id[1])
            self.assertEqual(by_id[1]["structuredContent"]["entry_file"], "main.py")
            blank_src = (sdir / "blank_earth" / "main.py").read_text(encoding="utf-8")
            self.assertIn("def setup(sim):\n    pass", blank_src)

            self.assertFalse(by_id[2]["isError"], by_id[2])
            self.assertEqual(by_id[2]["structuredContent"]["files"], ["main.py", "carriers/fleet.py", "params.json"])

            self.assertTrue(by_id[3]["isError"])
            self.assertFalse((sdir / "bad_atomic").exists())

            self.assertEqual(by_id[4]["structuredContent"]["files"], ["main.py", "carriers/fleet.py", "params.json"])
            self.assertEqual(by_id[5]["structuredContent"]["content"], "SPEED_MS = 12.5\n")
            self.assertFalse(by_id[6]["isError"])
            self.assertIn("weather.py", by_id[6]["structuredContent"]["files"])

            for err_id in (7, 8, 9, 10):
                self.assertTrue(by_id[err_id]["isError"], f"expected error for request {err_id}")

            self.assertFalse(by_id[11]["isError"])
            self.assertNotIn("carriers/fleet.py", by_id[11]["structuredContent"]["files"])
            self.assertFalse((sdir / "multi_fleet" / "carriers").exists())

            self.assertFalse(by_id[12]["isError"])
            self.assertEqual(by_id[12]["structuredContent"]["entry_file"], "scenario.py")
            self.assertEqual(by_id[12]["structuredContent"]["files"], ["scenario.py"])


class TestEmbeddedCppViewerControlServer(unittest.TestCase):
    """Compiles the real C++ ViewerControlServer.{h,cpp} into a lightweight mock-Viewer host
    and verifies native Streamable HTTP `/mcp`, `/api/status`, `/api/command`, `pollPendingCommand` /
    `completeCommand` synchronization, AND transparent stdio proxy from `fsim_mcp_server.py`."""

    @staticmethod
    def _find_cxx() -> str | None:
        return shutil.which("g++") or shutil.which("clang++")

    def test_embedded_cpp_server_http_mcp_and_stdio_proxy(self) -> None:
        cxx = self._find_cxx()
        if cxx is None:
            self.skipTest("No C++20 compiler (g++/clang++) in PATH to compile ViewerControlServer harness")

        harness_cpp = textwrap.dedent(
            r"""
            #include "applications/viewer/ViewerControlServer.h"
            #include "foundation/core/Json.h"

            #include <atomic>
            #include <chrono>
            #include <csignal>
            #include <cstdio>
            #include <filesystem>
            #include <string>
            #include <thread>

            namespace {
            std::atomic<bool> gStop{false};
            void handleSig(int) { gStop.store(true); }
            }

            int main(int argc, char** argv) {
                if (argc < 3) return 2;
                std::signal(SIGINT, handleSig);
                std::signal(SIGTERM, handleSig);

                fsim::app::ViewerControlConfig cfg;
                if (cfg.commandTimeoutMs != 12000) {
                    std::fprintf(stderr, "unexpected default commandTimeoutMs: %d\n", cfg.commandTimeoutMs);
                    return 4;
                }
                cfg.port = 0; // ephemeral loopback port
                cfg.useEnvPortOverride = false;
                cfg.repoRoot = argv[1];
                cfg.scenariosDir = argv[2];
                cfg.commandTimeoutMs = 3000;
                cfg.notifyTimeoutMs = 1500;

                fsim::app::ViewerControlServer server;
                std::string err;
                if (!server.start(cfg, &err)) {
                    std::fprintf(stderr, "start failed: %s\n", err.c_str());
                    return 3;
                }

                fsim::app::LiveRunStatusSnapshot st;
                st.mode = "idle";
                st.viewMode = "realistic";
                st.weather = "few";
                st.seaState = 3;
                st.localSolarHour = 14.2;
                st.entities = {"shark-1", "viper-1"};
                st.entityCount = 2;
                server.setLiveRunStatusSnapshot(st);

                std::printf("READY %u\n", static_cast<unsigned>(server.boundPort()));
                std::fflush(stdout);

                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(14);
                int reloadCount = 0;
                int stepTotal = 0;

                while (!gStop.load() && std::chrono::steady_clock::now() < deadline) {
                    fsim::app::ViewerControlCommand cmd;
                    while (server.pollPendingCommand(cmd)) {
                        fsim::core::Json ack;
                        ack.set("ok", true).set("kind", fsim::app::viewerCommandKindName(cmd.kind));

                        switch (cmd.kind) {
                        case fsim::app::ViewerCommandKind::ReloadScenarioRegistry:
                            ++reloadCount;
                            server.setScenarioListSnapshot(
                                fsim::app::ViewerControlServer::scanScenariosDirectory(cfg.scenariosDir, st.activeScenarioId));
                            ack.set("reload_count", reloadCount).set("scenario_id", cmd.scenarioId);
                            break;
                        case fsim::app::ViewerCommandKind::RunLiveScenario:
                            st.mode = "live";
                            st.activeScenarioId = cmd.scenarioId;
                            st.activeScenarioTitle = cmd.scenarioId;
                            st.activeChildRunId.clear();
                            st.seed = cmd.seed >= 0 ? cmd.seed : 12345;
                            st.recordingDerivedReplay = cmd.recordDerivedReplay;
                            st.paused = false;
                            st.simTimeS = 0.25;
                            if (!cmd.viewMode.empty()) st.viewMode = cmd.viewMode;
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("mode", "live").set("seed", static_cast<double>(st.seed));
                            break;
                        case fsim::app::ViewerCommandKind::ReplayChildRun:
                            st.mode = "child_replay";
                            st.activeScenarioId = cmd.scenarioId;
                            st.activeChildRunId = cmd.childRunId;
                            st.activeFsrecPath = cmd.fsrecPath;
                            st.paused = false;
                            if (!cmd.viewMode.empty()) st.viewMode = cmd.viewMode;
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("mode", "child_replay").set("run_id", cmd.childRunId);
                            break;
                        case fsim::app::ViewerCommandKind::StopSession:
                            st.mode = "idle";
                            st.activeScenarioId.clear();
                            st.activeChildRunId.clear();
                            st.activeFsrecPath.clear();
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("mode", "idle");
                            break;
                        case fsim::app::ViewerCommandKind::PauseResume:
                            st.paused = (cmd.action == "pause");
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("paused", st.paused);
                            break;
                        case fsim::app::ViewerCommandKind::StepFrame:
                            stepTotal += cmd.stepCount;
                            st.simTimeS += 0.016 * cmd.stepCount;
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("step_total", stepTotal);
                            break;
                        case fsim::app::ViewerCommandKind::RestartNewSeed:
                            st.seed = cmd.seed >= 0 ? cmd.seed : (st.seed + 1);
                            st.simTimeS = 0.0;
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("seed", static_cast<double>(st.seed));
                            break;
                        case fsim::app::ViewerCommandKind::FollowEntity:
                            st.followSlot = cmd.followSlot >= 0 ? cmd.followSlot : 0;
                            st.followEntityName = cmd.followEntity.empty() ? "shark-1" : cmd.followEntity;
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("follow_entity", st.followEntityName);
                            break;
                        case fsim::app::ViewerCommandKind::SetViewMode:
                            st.viewMode = cmd.viewMode;
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("view_mode", st.viewMode);
                            break;
                        case fsim::app::ViewerCommandKind::SetEnvironment:
                            if (!cmd.weather.empty()) st.weather = cmd.weather;
                            if (cmd.seaState >= 0) st.seaState = cmd.seaState;
                            if (cmd.localSolarHour >= 0.0) st.localSolarHour = cmd.localSolarHour;
                            server.setLiveRunStatusSnapshot(st);
                            ack.set("weather", st.weather).set("sea_state", st.seaState).set("local_solar_hour", st.localSolarHour);
                            break;
                        case fsim::app::ViewerCommandKind::ForwardScenarioCommand:
                            ack.set("forwarded", cmd.scenarioCommand).set("target_entity", cmd.targetEntity);
                            break;
                        default:
                            break;
                        }
                        server.completeCommand(cmd.commandId, ack.dump());
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }

                server.stop();
                return 0;
            }
            """
        )

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            sdir = tmp_path / "scenarios"
            sdir.mkdir()
            harness_src = tmp_path / "harness.cpp"
            harness_bin = tmp_path / ("viewer_mcp_harness.exe" if os.name == "nt" else "viewer_mcp_harness")
            harness_src.write_text(harness_cpp, encoding="utf-8")

            compile_cmd = [
                cxx,
                "-std=c++20",
                "-O0",
                "-Wall",
                "-Wextra",
                f"-I{REPO_ROOT / 'include'}",
                f"-I{REPO_ROOT / 'src'}",
                str(harness_src),
                str(VIEWER_SERVER_CPP),
                str(JSON_CPP),
                "-o",
                str(harness_bin),
            ]
            if os.name == "nt":
                compile_cmd.append("-lws2_32")
            else:
                compile_cmd.append("-pthread")

            env = os.environ.copy()
            env.setdefault("TMP", str(tmp_path))
            env.setdefault("TEMP", str(tmp_path))
            comp = subprocess.run(compile_cmd, capture_output=True, text=True, timeout=20, env=env, check=False)
            self.assertEqual(comp.returncode, 0, f"C++ compile failed:\n{comp.stderr}\n{comp.stdout}")

            proc = subprocess.Popen(
                [str(harness_bin), str(REPO_ROOT), str(sdir)],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                env=env,
            )
            try:
                assert proc.stdout is not None
                ready_line = proc.stdout.readline().strip()
                self.assertTrue(ready_line.startswith("READY "), f"Unexpected harness output: {ready_line!r}")
                port = int(ready_line.split()[1])
                base_url = f"http://127.0.0.1:{port}"
                mcp_url = f"{base_url}/mcp"

                # 1. GET /api/status, GET /mcp (JSON vs SSE 405), OPTIONS /mcp (204)
                code, _hdrs, st = _http_json(f"{base_url}/api/status")
                self.assertEqual(code, 200)
                self.assertTrue(st["online"])
                self.assertEqual(st["mcp_endpoint"], mcp_url)

                code, _hdrs, info = _http_json(mcp_url, method="GET")
                self.assertEqual(code, 200)
                self.assertEqual(info["transport"], "streamable-http")

                code, _hdrs, _ = _http_json(mcp_url, method="GET", extra_headers={"Accept": "text/event-stream"})
                self.assertEqual(code, 405)

                code, _hdrs, _ = _http_json(mcp_url, method="OPTIONS")
                self.assertEqual(code, 204)

                # Plant orphan .fsrec files and verify C++ server never exposes or runs them.
                (sdir / "stray_top.fsrec").write_bytes(b"ORPHAN")
                orphan_runs = sdir / "orphan_cpp" / "runs"
                orphan_runs.mkdir(parents=True)
                (orphan_runs / "stray.fsrec").write_bytes(b"ORPHAN")

                _, _, cpp_bad_syntax = _http_json(
                    mcp_url,
                    method="POST",
                    payload={
                        "jsonrpc": "2.0",
                        "id": 90,
                        "method": "tools/call",
                        "params": {"name": "scenario_create", "arguments": {"id": "bad_py", "python_code": "def setup(:\n"}},
                    },
                )
                self.assertTrue(cpp_bad_syntax["result"]["isError"])
                self.assertFalse((sdir / "bad_py").exists())

                _, _, cpp_orphan_replay = _http_json(
                    mcp_url,
                    method="POST",
                    payload={
                        "jsonrpc": "2.0",
                        "id": 91,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_replay_child_run",
                            "arguments": {"scenario_id": "orphan_cpp", "run_id": "stray"},
                        },
                    },
                )
                self.assertTrue(cpp_orphan_replay["result"]["isError"])
                self.assertIn("orphan", cpp_orphan_replay["result"]["structuredContent"]["error"].lower())

                # JSON-RPC batch request on C++ POST /mcp
                code, _hdrs, batch_resp = _http_json(
                    mcp_url,
                    method="POST",
                    payload=[
                        {"jsonrpc": "2.0", "id": 92, "method": "ping"},
                        {"jsonrpc": "2.0", "method": "notifications/initialized"},
                        {"jsonrpc": "2.0", "id": 93, "method": "tools/call", "params": {"name": "scenario_list", "arguments": {}}},
                    ],
                )
                self.assertEqual(code, 200)
                self.assertEqual(len(batch_resp), 2)
                self.assertEqual(batch_resp[1]["result"]["structuredContent"]["count"], 0)

                # 2. Native Streamable HTTP MCP handshake + notifications/initialized -> 202
                code, hdrs, init_resp = _http_json(
                    mcp_url,
                    method="POST",
                    payload={
                        "jsonrpc": "2.0",
                        "id": 1,
                        "method": "initialize",
                        "params": {"protocolVersion": "2025-03-26"},
                    },
                )
                self.assertEqual(code, 200)
                self.assertEqual(init_resp["result"]["protocolVersion"], "2025-03-26")
                self.assertTrue(any(k.lower() == "mcp-session-id" for k in hdrs))

                code, _hdrs, notif_body = _http_json(
                    mcp_url,
                    method="POST",
                    payload={"jsonrpc": "2.0", "method": "notifications/initialized"},
                )
                self.assertEqual(code, 202)
                self.assertIsNone(notif_body)

                # 3. tools/list + catalog_platforms + catalog_carriers + get_python_api_guide directly from C++!
                code, _hdrs, list_resp = _http_json(
                    mcp_url,
                    method="POST",
                    payload={"jsonrpc": "2.0", "id": 2, "method": "tools/list"},
                )
                self.assertEqual(code, 200)
                self.assertEqual({t["name"] for t in list_resp["result"]["tools"]}, EXPECTED_TOOLS)

                _, _, plat_resp = _http_json(
                    mcp_url,
                    method="POST",
                    payload={
                        "jsonrpc": "2.0",
                        "id": 3,
                        "method": "tools/call",
                        "params": {"name": "catalog_platforms", "arguments": {"include_details": False}},
                    },
                )
                plat_cpp = plat_resp["result"]["structuredContent"]
                self.assertEqual(plat_cpp["total_catalog"], 35)
                cpp_by_ac = {p["id"]: p for p in plat_cpp["platforms"]}
                self.assertEqual(cpp_by_ac["f35a"]["refuel_hardware"], "boom")
                self.assertEqual(cpp_by_ac["fa18c"]["refuel_hardware"], "drogue")
                self.assertEqual(cpp_by_ac["su27s"]["refuel_hardware"], "none")

                _, _, car_resp = _http_json(
                    mcp_url,
                    method="POST",
                    payload={
                        "jsonrpc": "2.0",
                        "id": 4,
                        "method": "tools/call",
                        "params": {"name": "catalog_carriers", "arguments": {}},
                    },
                )
                self.assertEqual(car_resp["result"]["structuredContent"]["total_presets"], 6)

                # 4. Full CRUD + live_sim_control + child replay directly over C++ POST /mcp
                _, _, create_resp = _http_json(
                    mcp_url,
                    method="POST",
                    payload={
                        "jsonrpc": "2.0",
                        "id": 5,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {
                                "id": "cpp_live_cv18",
                                "python_code": SAMPLE_SCENARIO_V1,
                                "run_immediately": True,
                                "seed": 77,
                                "record_derived_replay": True,
                                "view_mode": "realistic",
                            },
                        },
                    },
                )
                c_data = create_resp["result"]["structuredContent"]
                self.assertFalse(create_resp["result"]["isError"], c_data)
                self.assertTrue(c_data["created"])
                self.assertTrue(c_data["viewer_notified"])
                self.assertTrue(c_data["run_result"]["started"])
                self.assertEqual(c_data["run_result"]["live_status"]["mode"], "live")
                self.assertEqual(c_data["run_result"]["live_status"]["seed"], 77)

                # Exercise live_sim_control actions through C++ promise/future loop
                for idx, (act, params) in enumerate(
                    [
                        ("pause", {}),
                        ("step", {"steps": 3}),
                        ("resume", {}),
                        ("follow_entity", {"entity": "viper-1"}),
                        ("set_view_mode", {"view_mode": "tacview"}),
                        ("set_environment", {"weather": "overcast", "sea_state": 5, "local_solar_hour": 17.5}),
                        ("send_scenario_command", {"command": "launch_alert", "entity": "shark-1"}),
                        ("restart_new_seed", {"seed": 888}),
                    ],
                    start=10,
                ):
                    _, _, ctrl_resp = _http_json(
                        mcp_url,
                        method="POST",
                        payload={
                            "jsonrpc": "2.0",
                            "id": idx,
                            "method": "tools/call",
                            "params": {"name": "live_sim_control", "arguments": {"action": act, "params": params}},
                        },
                    )
                    self.assertFalse(ctrl_resp["result"]["isError"], ctrl_resp)

                # Verify /api/command REST bridge works too
                code, _, rest_resp = _http_json(
                    f"{base_url}/api/command",
                    method="POST",
                    payload={"action": "status"},
                )
                self.assertEqual(code, 200)
                self.assertTrue(rest_resp["ok"])
                live_st = rest_resp["result"]["live_status"]
                self.assertEqual(live_st["view_mode"], "tacview")
                self.assertEqual(live_st["weather"], "overcast")
                self.assertEqual(live_st["sea_state"], 5)
                self.assertEqual(live_st["follow_entity"], "viper-1")
                self.assertEqual(live_st["seed"], 888)

                # Verify Transfer-Encoding: chunked POST /mcp works on C++ server!
                chunk_body = json.dumps({"jsonrpc": "2.0", "id": 99, "method": "ping"}).encode("utf-8")
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.putrequest("POST", "/mcp")
                conn.putheader("Content-Type", "application/json")
                conn.putheader("Transfer-Encoding", "chunked")
                conn.endheaders()
                conn.send(f"{len(chunk_body):x}\r\n".encode("ascii") + chunk_body + b"\r\n0\r\n\r\n")
                chunk_resp = conn.getresponse()
                self.assertEqual(chunk_resp.status, 200)
                self.assertEqual(json.loads(chunk_resp.read().decode("utf-8"))["result"], {})
                conn.close()

                # Plant a derived child run under cpp_live_cv18/runs/ and proxy EVERYTHING via stdio fsim_mcp_server.py!
                _plant_child_run(sdir, "cpp_live_cv18", "run_child_a", seed=77, duration_s=15.0)
                stdio_proxied = _run_mcp_session_ndjson(
                    [
                        {"jsonrpc": "2.0", "id": 201, "method": "tools/call", "params": {"name": "scenario_list", "arguments": {}}},
                        {
                            "jsonrpc": "2.0",
                            "id": 202,
                            "method": "tools/call",
                            "params": {
                                "name": "scenario_replay_child_run",
                                "arguments": {"scenario_id": "cpp_live_cv18", "run_id": "run_child_a", "view_mode": "realistic"},
                            },
                        },
                        {
                            "jsonrpc": "2.0",
                            "id": 203,
                            "method": "tools/call",
                            "params": {"name": "live_sim_control", "arguments": {"action": "status"}},
                        },
                        {
                            "jsonrpc": "2.0",
                            "id": 204,
                            "method": "tools/call",
                            "params": {
                                "name": "scenario_update",
                                "arguments": {
                                    "scenario_id": "cpp_live_cv18",
                                    "python_code": SAMPLE_SCENARIO_V2,
                                    "restart_live": True,
                                },
                            },
                        },
                        {
                            "jsonrpc": "2.0",
                            "id": 205,
                            "method": "tools/call",
                            "params": {"name": "scenario_delete", "arguments": {"scenario_id": "cpp_live_cv18"}},
                        },
                    ],
                    extra_args=["--scenarios-dir", str(sdir), "--viewer-url", base_url],
                )
                p_by_id = {r["id"]: r["result"] for r in stdio_proxied}

                # Proxied scenario_list reports viewer_online=True and active scenario!
                self.assertTrue(p_by_id[201]["structuredContent"]["viewer_online"])
                self.assertEqual(p_by_id[201]["structuredContent"]["active_scenario_id"], "cpp_live_cv18")

                # Proxied scenario_replay_child_run switched Viewer into child_replay mode!
                self.assertFalse(p_by_id[202]["isError"], p_by_id[202])
                self.assertTrue(p_by_id[202]["structuredContent"]["replaying"])
                self.assertEqual(p_by_id[203]["structuredContent"]["live_status"]["mode"], "child_replay")
                self.assertEqual(p_by_id[203]["structuredContent"]["live_status"]["active_child_run_id"], "run_child_a")

                # Proxied scenario_update(restart_live=True) switched Viewer back to live mode!
                self.assertFalse(p_by_id[204]["isError"], p_by_id[204])
                self.assertTrue(p_by_id[204]["structuredContent"]["viewer_notified"])
                self.assertEqual(p_by_id[204]["structuredContent"]["run_result"]["live_status"]["mode"], "live")

                # Proxied scenario_delete stopped session, deleted folder + child runs, and notified Viewer!
                self.assertFalse(p_by_id[205]["isError"], p_by_id[205])
                self.assertTrue(p_by_id[205]["structuredContent"]["viewer_notified"])
                self.assertEqual(p_by_id[205]["structuredContent"]["deleted_child_runs"], 1)
                self.assertFalse((sdir / "cpp_live_cv18").exists())

                # 5. Embedded C++ multi-file project CRUD + blank empty-Earth create + stdio proxy + crash-guard test!
                _, _, blank_cpp = _http_json(
                    mcp_url,
                    method="POST",
                    payload={
                        "jsonrpc": "2.0",
                        "id": 301,
                        "method": "tools/call",
                        "params": {
                            "name": "scenario_create",
                            "arguments": {
                                "id": "cpp_multifile",
                                "title": "多文件航母工程",
                                "files": {"carriers/fleet.py": "SPEED = 13.0\n", "params.json": '{"sea_state": 3}\n'},
                            },
                        },
                    },
                )
                self.assertFalse(blank_cpp["result"]["isError"], blank_cpp)
                self.assertEqual(blank_cpp["result"]["structuredContent"]["entry_file"], "main.py")
                self.assertEqual(
                    blank_cpp["result"]["structuredContent"]["files"],
                    ["main.py", "carriers/fleet.py", "params.json"],
                )

                # Proxy multi-file CRUD tools over stdio -> C++ embedded ViewerControlServer
                mf_proxied = _run_mcp_session_ndjson(
                    [
                        {"jsonrpc": "2.0", "id": 310, "method": "tools/call", "params": {"name": "scenario_list_files", "arguments": {"scenario_id": "cpp_multifile"}}},
                        {"jsonrpc": "2.0", "id": 311, "method": "tools/call", "params": {"name": "scenario_read_file", "arguments": {"scenario_id": "cpp_multifile", "path": "carriers/fleet.py"}}},
                        {"jsonrpc": "2.0", "id": 312, "method": "tools/call", "params": {"name": "scenario_write_file", "arguments": {"scenario_id": "cpp_multifile", "path": "weather.py", "content": "WIND = 5.0\n"}}},
                        {"jsonrpc": "2.0", "id": 313, "method": "tools/call", "params": {"name": "scenario_write_file", "arguments": {"scenario_id": "cpp_multifile", "path": "runs/evil.py", "content": "x = 1\n"}}},
                        {"jsonrpc": "2.0", "id": 314, "method": "tools/call", "params": {"name": "scenario_delete_file", "arguments": {"scenario_id": "cpp_multifile", "path": "main.py"}}},
                        {"jsonrpc": "2.0", "id": 315, "method": "tools/call", "params": {"name": "scenario_delete_file", "arguments": {"scenario_id": "cpp_multifile", "path": "carriers/fleet.py"}}},
                    ],
                    extra_args=["--scenarios-dir", str(sdir), "--viewer-url", base_url],
                )
                mf_by_id = {r["id"]: r["result"] for r in mf_proxied}
                self.assertEqual(mf_by_id[310]["structuredContent"]["files"], ["main.py", "carriers/fleet.py", "params.json"])
                self.assertEqual(mf_by_id[311]["structuredContent"]["content"], "SPEED = 13.0\n")
                self.assertFalse(mf_by_id[312]["isError"])
                self.assertTrue(mf_by_id[312]["structuredContent"]["viewer_notified"])
                self.assertTrue(mf_by_id[313]["isError"])
                self.assertTrue(mf_by_id[314]["isError"])
                self.assertFalse(mf_by_id[315]["isError"])
                self.assertTrue(mf_by_id[315]["structuredContent"]["viewer_notified"])
                self.assertEqual(mf_by_id[315]["structuredContent"]["files"], ["main.py", "params.json", "weather.py"])

                # 6. Malformed JSON-RPC field types MUST return clean errors and NEVER crash C++ server (0x20474343)!
                for bad_id, bad_payload in (
                    (401, {"jsonrpc": "2.0", "id": 401, "method": "tools/call", "params": {"name": 12345}}),
                    (402, {"jsonrpc": 2.0, "id": 402, "method": 999}),
                    (403, {"jsonrpc": "2.0", "id": 403, "method": "initialize", "params": {"protocolVersion": 123}}),
                ):
                    code, _hdrs, err_resp = _http_json(mcp_url, method="POST", payload=bad_payload)
                    self.assertEqual(code, 200, f"server crashed or bad status on {bad_id}: {err_resp}")
                    self.assertTrue("error" in err_resp or "result" in err_resp)

                # Confirm C++ server is still alive and healthy after malformed inputs
                code, _hdrs, ping_after = _http_json(
                    mcp_url,
                    method="POST",
                    payload={"jsonrpc": "2.0", "id": 404, "method": "ping"},
                )
                self.assertEqual(code, 200)
                self.assertEqual(ping_after["result"], {})

                # DELETE /mcp closes Streamable HTTP session cleanly
                code, _hdrs, del_resp = _http_json(mcp_url, method="DELETE")
                self.assertEqual(code, 200)
                self.assertTrue(del_resp["closed"])
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=2)
                if proc.stdout is not None:
                    proc.stdout.close()
                if proc.stderr is not None:
                    proc.stderr.close()

    def test_live_python_runner_stop_never_deadlocks_on_inherited_pipe(self) -> None:
        if os.name != "nt":
            self.skipTest("LivePythonRunner Win32 pipe cancellation test is Windows-only")
        cxx = self._find_cxx()
        if cxx is None:
            self.skipTest("No C++20 compiler (g++/clang++) in PATH to compile LivePythonRunner harness")

        runner_cpp = REPO_ROOT / "src" / "applications" / "viewer" / "LivePythonRunner.cpp"
        log_cpp = REPO_ROOT / "src" / "foundation" / "core" / "Log.cpp"
        paths_cpp = REPO_ROOT / "src" / "foundation" / "platform" / "Platform.cpp"

        harness_cpp = textwrap.dedent(
            r"""
            #include "applications/viewer/LivePythonRunner.h"

            #include <chrono>
            #include <cstdio>
            #include <filesystem>
            #include <fstream>
            #include <string>
            #include <thread>

            int main(int argc, char** argv) {
                if (argc < 4) return 2;
                const std::filesystem::path pyExe = argv[1];
                const std::filesystem::path mockRunner = argv[2];
                const std::filesystem::path scenarioDir = argv[3];

                // 1. Validate openExternalEditor rejects missing paths cleanly without crashing
                std::string edName, edErr;
                if (fsim::app::LivePythonRunner::openExternalEditor(scenarioDir / "nonexistent_dir", edName, edErr)) {
                    std::fprintf(stderr, "expected openExternalEditor to reject missing path\n");
                    return 3;
                }

                // 2. Spawn mock runner that prints and sleeps (ignoring stop); verify stop() returns promptly (< 1.5s)
                fsim::app::LivePythonRunner runner;
                fsim::app::LivePythonLaunchConfig cfg;
                cfg.scenarioId = "deadlock_guard";
                cfg.scriptPath = scenarioDir / "main.py";
                cfg.scenariosDir = scenarioDir.parent_path();
                cfg.repoRoot = scenarioDir.parent_path().parent_path();
                cfg.pythonExecutable = pyExe;
                cfg.runnerScript = mockRunner;
                cfg.seed = 42;

                std::string err;
                if (!runner.start(cfg, err)) {
                    std::fprintf(stderr, "runner.start failed: %s\n", err.c_str());
                    return 4;
                }

                std::this_thread::sleep_for(std::chrono::milliseconds(150));
                std::string console;
                bool isErr = false;
                runner.consoleSnapshot(console, isErr);

                const auto t0 = std::chrono::steady_clock::now();
                runner.stop(200);
                const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - t0).count();

                std::printf("STOP_MS %lld\n", static_cast<long long>(elapsedMs));
                if (elapsedMs > 2000) {
                    std::fprintf(stderr, "LivePythonRunner::stop() stalled (%lld ms)\n", static_cast<long long>(elapsedMs));
                    return 5;
                }
                return 0;
            }
            """
        )

        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            sc_dir = tmp_path / "scenarios" / "deadlock_guard"
            sc_dir.mkdir(parents=True)
            (sc_dir / "main.py").write_text("SCENARIO_META = {'title': 'x'}\ndef setup(sim): pass\n", encoding="utf-8")
            mock_runner = tmp_path / "mock_runner.py"
            mock_runner.write_text(
                "import time, sys\nprint('MOCK_STARTED', flush=True)\ntime.sleep(30)\n",
                encoding="utf-8",
            )
            harness_src = tmp_path / "runner_harness.cpp"
            harness_bin = tmp_path / "runner_harness.exe"
            harness_src.write_text(harness_cpp, encoding="utf-8")

            compile_cmd = [
                cxx,
                "-std=c++20",
                "-O0",
                "-Wall",
                "-Wextra",
                "-Werror",
                f"-I{REPO_ROOT / 'include'}",
                f"-I{REPO_ROOT / 'src'}",
                str(harness_src),
                str(runner_cpp),
                str(JSON_CPP),
                str(log_cpp),
                str(paths_cpp),
                "-o",
                str(harness_bin),
                "-lws2_32",
                "-lwinmm",
                "-lgdi32",
                "-lcomdlg32",
            ]
            env = os.environ.copy()
            env.setdefault("TMP", str(tmp_path))
            env.setdefault("TEMP", str(tmp_path))
            comp = subprocess.run(compile_cmd, capture_output=True, text=True, timeout=20, env=env, check=False)
            self.assertEqual(comp.returncode, 0, f"LivePythonRunner compile failed:\n{comp.stderr}\n{comp.stdout}")

            run = subprocess.run(
                [str(harness_bin), sys.executable, str(mock_runner), str(sc_dir)],
                capture_output=True,
                text=True,
                timeout=10,
                env=env,
                check=False,
            )
            self.assertEqual(run.returncode, 0, f"LivePythonRunner stop test failed:\nstdout={run.stdout}\nstderr={run.stderr}")
            self.assertIn("STOP_MS ", run.stdout)


if __name__ == "__main__":
    unittest.main()
