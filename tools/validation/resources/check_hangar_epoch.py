"""Verify that every Hangar aircraft's published liquid/model provenance matches current repo generator sources.

Fast sub-second stdlib check covering all aircraft designs under aircraft/*/*.toml (excluding stores).
Prevents generator edits (e.g., breakup.py, jsbsim.py, pipeline.py, liquid.py, vulnerability.py) from
leaving checked-in aircraft products at a stale producer epoch while only a single design (c172) is rebuilt in CI.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re


TRACKED_PRODUCER_PATHS = {
    "producer": "tools/models/hangar/hangar/liquid.py",
    "geometry_body": "tools/models/hangar/hangar/geometry/body.py",
    "geometry_aircraft_engine": "tools/models/hangar/hangar/geometry/aircraft.py",
    "native_engine_order": "tools/models/hangar/hangar/jsbsim.py",
    "execution_resources": "tools/models/hangar/hangar/resources.py",
    "exclusion_method": "tools/models/hangar/hangar/vulnerability.py",
    "native_partition_method": "tools/models/hangar/hangar/shape/breakup.py",
}

NORMAL_STAGE_BY_NAME = {
    "pipeline.py": "tools/models/hangar/hangar/pipeline.py",
    "__init__.py": "tools/models/hangar/hangar/rotorcraft/__init__.py",
}


def _allowed(path: Path) -> Path:
    path = Path(path)
    if any(part.casefold() == ".codex" for part in path.parts):
        raise ValueError("excluded path")
    return path


def _sha256(path: Path) -> str:
    return hashlib.sha256(_allowed(path).read_bytes()).hexdigest()


def _aircraft_designs(root: Path) -> list[Path]:
    aircraft_root = _allowed(root / "aircraft")
    out = []
    for folder in sorted(aircraft_root.iterdir()):
        if folder.name.casefold() == ".codex" or not folder.is_dir():
            continue
        toml = folder / f"{folder.name}.toml"
        if not toml.is_file():
            continue
        text = toml.read_text(encoding="utf-8", errors="replace")
        if re.search(r"^\s*card\s*=", text, re.M) or re.search(r'^\s*category\s*=\s*"(missile|store)"', text, re.M):
            continue
        out.append(folder)
    return out


def audit_repo(root: Path) -> dict:
    root = _allowed(root)
    designs = _aircraft_designs(root)
    if not designs:
        raise ValueError("no aircraft designs discovered under aircraft/")
    expected_hashes = {role: _sha256(root / rel) for role, rel in TRACKED_PRODUCER_PATHS.items()}
    stage_hashes = {name: _sha256(root / rel) for name, rel in NORMAL_STAGE_BY_NAME.items()}

    stale = []
    for folder in designs:
        name = folder.name
        liquid_path = folder / f"{name}.liquid-v1.json"
        if not liquid_path.is_file():
            stale.append({"aircraft": name, "mismatches": [f"missing {liquid_path.name}"]})
            continue
        doc = json.loads(liquid_path.read_text(encoding="utf-8"))
        sources = doc.get("sources")
        if not isinstance(sources, list) or not sources:
            stale.append({"aircraft": name, "mismatches": ["missing sources provenance"]})
            continue
        mismatches = []
        for entry in sources:
            role = entry.get("role", "")
            src_name = entry.get("path", "")
            recorded = entry.get("sha256", "")
            if role in expected_hashes:
                if recorded != expected_hashes[role]:
                    mismatches.append(f"{role} ({src_name})")
            elif role == "normal_model_stage":
                if src_name not in stage_hashes or recorded != stage_hashes[src_name]:
                    mismatches.append(f"{role} ({src_name})")
            elif role == "design":
                dp = folder / src_name
                if not dp.is_file() or _sha256(dp) != recorded:
                    mismatches.append(f"design ({src_name})")
            elif role == "glb":
                gp = folder / src_name
                if not gp.is_file() or _sha256(gp) != recorded:
                    mismatches.append(f"glb ({src_name})")
        if mismatches:
            stale.append({"aircraft": name, "mismatches": mismatches})

    return {
        "passed": len(stale) == 0,
        "checked": len(designs),
        "stale_count": len(stale),
        "stale": stale,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[3])
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()
    result = audit_repo(args.repo)
    if args.output is not None:
        target = _allowed(args.output)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps({"passed": result["passed"], "checked": result["checked"], "stale_count": result["stale_count"]}))
    for row in result["stale"]:
        print(f"STALE {row['aircraft']}: {', '.join(row['mismatches'])}")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
