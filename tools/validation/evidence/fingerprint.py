"""Fail-closed evidence fingerprinting for build, staged test inputs, and CTest metadata (HC-44).

Enforces:
- Pre-descent exclusion of `.codex` (and build/VCS noise) before any filesystem traversal.
- Explicit Git pathspec exclusions `:(exclude)**/.codex/**` before tracked filenames return.
- Complete coverage of staged product artifacts, ALL native test executables, example plugins,
  staged Python packages/extensions, and full CTest command/property metadata.
"""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import subprocess
from typing import Iterable


ALWAYS_EXCLUDED_DIRS = frozenset({".codex", ".git", "__pycache__"})
EXECUTABLE_SUFFIXES = frozenset({".exe", ".dll", ".pyd", ".so", ".dylib"})


def _reject_excluded_root(path: Path) -> Path:
    resolved = Path(path)
    if any(part.casefold() == ".codex" for part in resolved.parts):
        raise ValueError(f"refused excluded path: {resolved}")
    return resolved


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def walk_files_pruned(root: Path, *, extra_excluded_dirs: Iterable[str] = ()) -> list[Path]:
    """Return sorted relative file paths under `root`, pruning excluded dirs BEFORE descent."""
    root = _reject_excluded_root(root)
    if not root.is_dir():
        return []
    excluded = {d.casefold() for d in ALWAYS_EXCLUDED_DIRS} | {d.casefold() for d in extra_excluded_dirs}
    found: list[Path] = []
    for dirpath, dirnames, filenames in os.walk(root, topdown=True, followlinks=False):
        # Prune in-place before os.walk descends into any excluded directory.
        dirnames[:] = sorted(d for d in dirnames if d.casefold() not in excluded)
        base = Path(dirpath)
        for name in sorted(filenames):
            if name.casefold() == ".codex":
                continue
            found.append((base / name).relative_to(root))
    found.sort(key=lambda p: p.as_posix())
    return found


def list_git_tracked(repo: Path) -> list[str]:
    """List tracked repository paths with `.codex` excluded at the Git query boundary."""
    repo = _reject_excluded_root(repo)
    cmd = [
        "git",
        "-C",
        str(repo),
        "-c",
        "core.quotepath=false",
        "ls-files",
        "--",
        ".",
        ":(exclude).codex",
        ":(exclude).codex/**",
        ":(exclude)**/.codex",
        ":(exclude)**/.codex/**",
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"git ls-files failed ({proc.returncode}): {proc.stderr.strip()}")
    paths: list[str] = []
    for line in proc.stdout.splitlines():
        norm = line.strip().replace("\\", "/")
        if not norm:
            continue
        if any(part.casefold() == ".codex" for part in norm.split("/")):
            raise RuntimeError(f"excluded path leaked from git query: {norm}")
        paths.append(norm)
    paths.sort()
    return paths


def digest_tree(root: Path, *, predicate=None) -> dict:
    """Hash every matching file under `root` in deterministic POSIX-sorted order."""
    root = _reject_excluded_root(root)
    entries: dict[str, str] = {}
    h = hashlib.sha256()
    for rel in walk_files_pruned(root):
        if predicate is not None and not predicate(root / rel, rel):
            continue
        key = rel.as_posix()
        digest = _sha256_file(root / rel)
        entries[key] = digest
        h.update(key.encode("utf-8"))
        h.update(b"\0")
        h.update(digest.encode("ascii"))
        h.update(b"\n")
    return {"count": len(entries), "sha256": h.hexdigest(), "files": entries}


def _is_native_binary(path: Path, rel: Path) -> bool:
    if path.suffix.lower() in EXECUTABLE_SUFFIXES:
        return True
    if os.name != "nt" and os.access(path, os.X_OK):
        return True
    return False


def _is_python_staged(path: Path, rel: Path) -> bool:
    return path.suffix.lower() in {".py", ".pyd", ".so", ".dll", ".json", ".toml"}


def digest_ctest_inventory(inventory: dict) -> dict:
    """Digest full CTest inventory including every test's command and properties (HC-44)."""
    if not isinstance(inventory, dict):
        raise ValueError("CTest inventory must be a JSON object")
    tests = inventory.get("tests")
    if not isinstance(tests, list) or not tests:
        raise ValueError("CTest inventory must contain a non-empty 'tests' list")

    canonical_rows = []
    seen_names: set[str] = set()
    for idx, entry in enumerate(tests):
        if not isinstance(entry, dict):
            raise ValueError(f"CTest entry {idx} must be an object")
        name = entry.get("name")
        command = entry.get("command")
        properties = entry.get("properties")
        if not isinstance(name, str) or not name:
            raise ValueError(f"CTest entry {idx} missing non-empty string 'name'")
        if name in seen_names:
            raise ValueError(f"duplicate CTest name: {name}")
        seen_names.add(name)
        if not isinstance(command, list) or not command or not all(isinstance(c, str) for c in command):
            raise ValueError(f"CTest entry '{name}' missing non-empty string list 'command'")
        if not isinstance(properties, list):
            raise ValueError(f"CTest entry '{name}' missing list 'properties'")
        props_map = {}
        for p in properties:
            if not isinstance(p, dict) or not isinstance(p.get("name"), str) or "value" not in p:
                raise ValueError(f"CTest entry '{name}' has malformed property entry")
            props_map[p["name"]] = p["value"]
        canonical_rows.append({"name": name, "command": command, "properties": props_map})

    canonical_rows.sort(key=lambda r: r["name"])
    payload = json.dumps(canonical_rows, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return {
        "test_count": len(canonical_rows),
        "sha256": hashlib.sha256(payload).hexdigest(),
    }


def capture_build_fingerprint(build_dir: Path, ctest_inventory: dict) -> dict:
    """Capture a complete fail-closed fingerprint covering product, tests, plugins, Python, and CTest."""
    build_dir = _reject_excluded_root(build_dir)
    if not build_dir.is_dir():
        raise ValueError(f"build directory does not exist: {build_dir}")

    sections = {
        "product_bin": digest_tree(build_dir / "bin"),
        "test_executables": digest_tree(build_dir / "tests", predicate=_is_native_binary),
        "example_plugins": digest_tree(build_dir / "examples", predicate=_is_native_binary),
        "staged_python": digest_tree(build_dir / "python", predicate=_is_python_staged),
        "ctest_inventory": digest_ctest_inventory(ctest_inventory),
    }
    combined = hashlib.sha256(
        json.dumps(
            {k: v["sha256"] for k, v in sections.items()},
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
    ).hexdigest()
    return {
        "schema": "fsim.evidence.fingerprint.v2",
        "overall_sha256": combined,
        "sections": sections,
    }
