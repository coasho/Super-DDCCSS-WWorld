"""End-to-end JSON-RPC 2.0 stdio tests for tools/mcp/fsim_mcp_server.py."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
MCP_SERVER = REPO_ROOT / "tools" / "mcp" / "fsim_mcp_server.py"
SCENARIOS_DIR = REPO_ROOT / "scenarios"


def _detect_python_sdk_dir() -> Path | None:
    candidates: list[Path] = []
    if os.environ.get("FSIM_PYTHON_DIR"):
        candidates.append(Path(os.environ["FSIM_PYTHON_DIR"]))
    candidates.extend([
        REPO_ROOT / "build" / "ucrt64-release" / "python",
        REPO_ROOT / "build" / "ucrt64-headless" / "python",
    ])
    for c in candidates:
        if (c / "fsim" / "_native.pyd").is_file() or (c / "fsim" / "_native.so").is_file():
            return c
    return None


def _run_mcp_session_ndjson(requests: list[dict], env_extra: dict[str, str] | None = None) -> list[dict]:
    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    if env_extra:
        env.update(env_extra)
    stdin_payload = "".join(json.dumps(req, ensure_ascii=False) + "\n" for req in requests)
    proc = subprocess.run(
        [sys.executable, "-B", str(MCP_SERVER), "--repo-root", str(REPO_ROOT)],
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


def _run_mcp_session_content_length(requests: list[dict]) -> list[dict]:
    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    chunks: list[bytes] = []
    for req in requests:
        body = json.dumps(req, ensure_ascii=False).encode("utf-8")
        chunks.append(f"Content-Length: {len(body)}\r\n\r\n".encode("ascii") + body)
    proc = subprocess.run(
        [sys.executable, "-B", str(MCP_SERVER), "--repo-root", str(REPO_ROOT)],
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


class TestFsimMcpServer(unittest.TestCase):
    def test_initialize_tools_list_and_catalog_over_stdio(self) -> None:
        responses = _run_mcp_session_ndjson([
            {
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": {"protocolVersion": "2024-11-05", "clientInfo": {"name": "unittest", "version": "1.0"}},
            },
            {"jsonrpc": "2.0", "method": "notifications/initialized"},
            {"jsonrpc": "2.0", "id": 2, "method": "ping"},
            {"jsonrpc": "2.0", "id": 3, "method": "tools/list"},
            {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "fsim_list_aircraft", "arguments": {}}},
            {
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {"name": "fsim_list_aircraft", "arguments": {"carrier_capable": True}},
            },
            {
                "jsonrpc": "2.0",
                "id": 6,
                "method": "tools/call",
                "params": {"name": "fsim_list_aircraft", "arguments": {"tanker_capable": True}},
            },
            {"jsonrpc": "2.0", "id": 7, "method": "tools/call", "params": {"name": "fsim_list_scenarios", "arguments": {}}},
        ])
        by_id = {r["id"]: r for r in responses}

        # 1. initialize
        init_res = by_id[1]["result"]
        self.assertEqual(init_res["protocolVersion"], "2024-11-05")
        self.assertEqual(init_res["serverInfo"]["name"], "fsim-mcp-server")
        self.assertIn("tools", init_res["capabilities"])

        # 2. ping
        self.assertEqual(by_id[2]["result"], {})

        # 3. tools/list
        tools = by_id[3]["result"]["tools"]
        tool_names = {t["name"] for t in tools}
        self.assertEqual(
            tool_names,
            {
                "fsim_list_aircraft",
                "fsim_list_scenarios",
                "fsim_author_scenario",
                "fsim_run_scenario",
                "fsim_viewer_launch_args",
            },
        )

        # 4. fsim_list_aircraft (all 35 aircraft)
        ac_res = by_id[4]["result"]
        self.assertFalse(ac_res["isError"])
        ac_data = ac_res["structuredContent"]
        self.assertEqual(ac_data["total_catalog"], 35)
        self.assertEqual(ac_data["count"], 35)
        by_ac = {row["id"]: row for row in ac_data["aircraft"]}
        self.assertTrue(by_ac["fa18c"]["carrier_capable"])
        self.assertEqual(by_ac["fa18c"]["carrier_class"], "catobar")
        self.assertTrue(by_ac["ea18g"]["carrier_capable"])
        self.assertFalse(by_ac["f16c"]["carrier_capable"])
        self.assertTrue(by_ac["kc135r"]["tanker_capable"])
        self.assertIn("boom", by_ac["kc135r"]["refuel_methods"])
        self.assertTrue(by_ac["kc46a"]["tanker_capable"])
        self.assertIn("boom", by_ac["kc46a"]["refuel_methods"])
        self.assertIn("drogue", by_ac["kc46a"]["refuel_methods"])
        self.assertTrue(by_ac["e3g"]["awacs_relay"])
        self.assertTrue(by_ac["c130j"]["airdrop_capable"])

        # 5. carrier_capable filter
        carrier_ids = {row["id"] for row in by_id[5]["result"]["structuredContent"]["aircraft"]}
        self.assertIn("fa18c", carrier_ids)
        self.assertIn("ea18g", carrier_ids)
        self.assertNotIn("f16c", carrier_ids)

        # 6. tanker_capable filter
        tanker_ids = {row["id"] for row in by_id[6]["result"]["structuredContent"]["aircraft"]}
        self.assertEqual(tanker_ids, {"kc135r", "kc46a"})

        # 7. fsim_list_scenarios
        sc_data = by_id[7]["result"]["structuredContent"]
        self.assertEqual(sc_data["count"], 9)
        sc_by_id = {s["id"]: s for s in sc_data["scenarios"]}
        self.assertEqual(sc_by_id["carrier_case1_ops"]["carrier_count"], 1)
        self.assertEqual(sc_by_id["plan_carrier_strike_group"]["carrier_count"], 3)
        self.assertEqual(sc_by_id["fujian_cv18_emals_ops"]["carrier_count"], 1)
        self.assertEqual(sc_by_id["usn_nimitz_ford_duel_ops"]["carrier_count"], 2)
        self.assertTrue(sc_by_id["tanker_refuel_wing"]["has_tanker"])
        self.assertTrue(sc_by_id["bvr_4v4_awacs_ew"]["has_awacs"])
        self.assertTrue(sc_by_id["carrier_case1_ops"]["title_zh"])
        self.assertTrue(sc_by_id["carrier_case1_ops"]["title_en"])

    def test_content_length_framing_and_viewer_args(self) -> None:
        responses = _run_mcp_session_content_length([
            {"jsonrpc": "2.0", "id": 10, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}},
            {
                "jsonrpc": "2.0",
                "id": 11,
                "method": "tools/call",
                "params": {
                    "name": "fsim_viewer_launch_args",
                    "arguments": {
                        "target": "recordings/demo.fsrec",
                        "view_mode": "tacview",
                        "overlays": "all",
                        "speed": 1.0,
                        "fullscreen": True,
                    },
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 12,
                "method": "tools/call",
                "params": {
                    "name": "fsim_viewer_launch_args",
                    "arguments": {"target": "tanker_refuel_wing", "view_mode": "realistic", "overlays": "none"},
                },
            },
            {
                "jsonrpc": "2.0",
                "id": 13,
                "method": "tools/call",
                "params": {"name": "fsim_viewer_launch_args", "arguments": {"view_mode": "realistic"}},
            },
        ])
        by_id = {r["id"]: r for r in responses}

        r11 = by_id[11]["result"]["structuredContent"]
        self.assertEqual(r11["target_kind"], "replay")
        self.assertEqual(r11["view_mode"], "tacview")
        self.assertIn("--replay", r11["argv"])
        self.assertIn("tacview", r11["argv"])
        self.assertIn("--fullscreen", r11["argv"])

        r12 = by_id[12]["result"]["structuredContent"]
        self.assertEqual(r12["target_kind"], "scenario")
        self.assertIn("--scenario", r12["argv"])
        self.assertTrue(any("04_tanker_refuel_wing.json" in a for a in r12["argv"]))

        r13 = by_id[13]["result"]["structuredContent"]
        self.assertEqual(r13["target_kind"], "hub")
        self.assertIn("--hub", r13["argv"])

    def test_author_scenario_valid_and_invalid(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_path = Path(tmp) / "authored_bvr.json"
            responses = _run_mcp_session_ndjson([
                {
                    "jsonrpc": "2.0",
                    "id": 20,
                    "method": "tools/call",
                    "params": {
                        "name": "fsim_author_scenario",
                        "arguments": {
                            "id": "mcp_authored_bvr",
                            "title_zh": "MCP 自动编排超视距对抗",
                            "title_en": "MCP Authored BVR Duel",
                            "summary_zh": "由 MCP AI 代理生成的双机编队测试。",
                            "recommended_view_mode": "tacview",
                            "duration_s": 90.0,
                            "weather_preset": "clear",
                            "aircraft": [
                                {
                                    "callsign": "blue-1",
                                    "type": "f16c",
                                    "side": "blue",
                                    "latitude_deg": 37.6,
                                    "longitude_deg": -122.5,
                                    "altitude_msl_m": 8000.0,
                                    "heading_deg": 90.0,
                                    "airspeed_ms": 250.0,
                                    "fuel_fraction": 0.8,
                                    "behavior": "bvr_patrol",
                                },
                                {
                                    "callsign": "red-1",
                                    "type": "jsbsim:su27s",
                                    "side": "red",
                                    "latitude_deg": 37.6,
                                    "longitude_deg": -122.1,
                                    "altitude_msl_m": 8000.0,
                                    "heading_deg": 270.0,
                                    "airspeed_ms": 250.0,
                                    "fuel_fraction": 0.8,
                                    "behavior": "bvr_patrol",
                                },
                            ],
                            "save_path": str(out_path),
                        },
                    },
                },
                {
                    "jsonrpc": "2.0",
                    "id": 21,
                    "method": "tools/call",
                    "params": {
                        "name": "fsim_author_scenario",
                        "arguments": {
                            "id": "bad_aircraft_type",
                            "aircraft": [
                                {
                                    "callsign": "ufo-1",
                                    "type": "jsbsim:fictional_ufo",
                                    "side": "blue",
                                    "latitude_deg": 37.6,
                                    "longitude_deg": -122.5,
                                    "altitude_msl_m": 5000.0,
                                    "airspeed_ms": 200.0,
                                    "fuel_fraction": 0.8,
                                    "behavior": "none",
                                }
                            ],
                        },
                    },
                },
            ])
            by_id = {r["id"]: r for r in responses}
            ok_data = by_id[20]["result"]["structuredContent"]
            self.assertTrue(ok_data["valid"], ok_data["errors"])
            self.assertEqual(ok_data["spec"]["aircraft"][0]["type"], "jsbsim:f16c")
            self.assertTrue(out_path.is_file())
            loaded = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertEqual(loaded["id"], "mcp_authored_bvr")

            bad_data = by_id[21]["result"]["structuredContent"]
            self.assertFalse(bad_data["valid"])
            self.assertTrue(any("35-aircraft catalog" in e for e in bad_data["errors"]))

    def test_run_scenario_headless_over_stdio(self) -> None:
        sdk_dir = _detect_python_sdk_dir()
        if sdk_dir is None:
            self.skipTest("Native fsim._native extension not staged in this worktree")

        with tempfile.TemporaryDirectory() as tmp:
            rec_path = Path(tmp) / "mcp_run_carrier.fsrec"
            responses = _run_mcp_session_ndjson(
                [
                    {
                        "jsonrpc": "2.0",
                        "id": 30,
                        "method": "tools/call",
                        "params": {
                            "name": "fsim_run_scenario",
                            "arguments": {
                                "scenario": "carrier_case1_ops",
                                "steps": 25,
                                "record_path": str(rec_path),
                                "weather_override": "clear",
                                "python_path": str(sdk_dir),
                            },
                        },
                    }
                ],
                env_extra={"FSIM_PYTHON_DIR": str(sdk_dir)},
            )
            res = responses[0]["result"]
            self.assertFalse(res["isError"], res["content"])
            data = res["structuredContent"]
            self.assertEqual(data["scenario_id"], "carrier_case1_ops")
            self.assertEqual(data["steps_run"], 25)
            self.assertGreater(data["sim_time"], 0.2)
            self.assertEqual(len(data["carriers"]), 1)
            self.assertEqual(data["carriers"][0]["name"], "CVN-78 Gerald R. Ford")
            self.assertTrue(rec_path.is_file())
            self.assertIn("carriers", data["sidecars"])
            self.assertIn("viewer_launch_hint", data)
            self.assertIn("--replay", data["viewer_launch_hint"]["argv"])


if __name__ == "__main__":
    unittest.main()
