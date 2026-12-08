#!/usr/bin/env python3
"""Build, package, and publish standalone online-map releases + incremental hotpatches
for Super-DDCCSS-WWorld to the Caddy release server (default: 45.62.126.137:8444/fsim/).

Usage examples:
  # Local dry-run package (no SSH upload):
  python tools/launch/publish_release.py --version 1.0.1 --notes "Initial OTA release" --local-only

  # Package & publish to 45.62.126.137:
  python tools/launch/publish_release.py --version 1.0.1 --notes "新增热更新与完整诊断日志自动/手动上传"
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
import urllib.request
import zipfile
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / "build" / "ucrt64-release"
UCRT_BIN = Path("D:/ENV/DevLanguages/Cpp/msys2/ucrt64/bin")
CA_BUNDLE = Path("D:/ENV/DevLanguages/Cpp/msys2/ucrt64/etc/ssl/certs/ca-bundle.crt")
PY_SRC = Path("D:/ENV/python/3.13")

PKG_NAME = "Super-DDCCSS-WWorld-win64-online"
DEFAULT_MANIFEST_URL = "https://45.62.126.137:8444/fsim/manifest.json"
DEFAULT_UPLOAD_LOG_URL = "https://45.62.126.137:8444/fsim/upload-log"

WIN_SYS_DLLS = {
    "advapi32.dll", "bcrypt.dll", "bcryptprimitives.dll", "cfgmgr32.dll", "comctl32.dll",
    "comdlg32.dll", "crypt32.dll", "d3d11.dll", "d3d12.dll", "dbghelp.dll", "dnsapi.dll",
    "dwmapi.dll", "dxgi.dll", "gdi32.dll", "gdiplus.dll", "imm32.dll", "iphlpapi.dll", "kernel32.dll",
    "kernelbase.dll", "msvcrt.dll", "netapi32.dll", "normaliz.dll", "ntdll.dll", "ole32.dll",
    "oleaut32.dll", "opengl32.dll", "powrprof.dll", "psapi.dll", "rpcrt4.dll", "secur32.dll",
    "setupapi.dll", "shell32.dll", "shlwapi.dll", "ucrtbase.dll", "user32.dll", "userenv.dll",
    "uxtheme.dll", "version.dll", "vulkan-1.dll", "winhttp.dll", "winmm.dll", "wldap32.dll",
    "ws2_32.dll", "wsock32.dll", "ncrypt.dll", "cryptbase.dll", "sechost.dll", "combase.dll",
    "shcore.dll", "propsys.dll", "winspool.drv", "msimg32.dll", "mpr.dll", "avrt.dll",
    "dxva2.dll", "mfplat.dll", "dwrite.dll", "d2d1.dll", "wtsapi32.dll", "dbgcore.dll",
}

DLL_NAME_RE = re.compile(r"DLL Name:\s*(\S+)", re.IGNORECASE)

# Always included in fast incremental hotpatch archives (typical code/UI/scenario/shader delta).
HOTPATCH_ALWAYS_PREFIXES = (
    "bin/flightsim-viewer.exe",
    "bin/flightsim-demo.exe",
    "bin/libfsim.dll",
    "bin/libfsim_vision.dll",
    "bin/libJSBSim.dll",
    "python/fsim/",
    "scenarios/",
    "tools/arena/",
    "share/flightsim/clouds/",
    "share/flightsim/ui/",
    "share/flightsim/config/",
    "share/flightsim/payloads/",
    "share/flightsim/stores/",
    "share/flightsim/equipment_models.json",
    "config/version.json",
    "config/ca-bundle.crt",
    "Super-DDCCSS-WWorld.exe",
    "README.txt",
)


def is_windows_sys_dll(name: str) -> bool:
    low = name.lower()
    return low in WIN_SYS_DLLS or low.startswith("api-ms-win-") or low.startswith("ext-ms-win-")


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(1024 * 1024)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest().upper()


def git_short_commit() -> str:
    res = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short=7", "HEAD"],
                         capture_output=True, text=True, check=False)
    return res.stdout.strip() or "0000000"


def scan_dll_deps(entry_binaries: list[Path], search_dirs: list[Path]) -> list[Path]:
    objdump = UCRT_BIN / "objdump.exe"
    visited: set[str] = set()
    found: dict[str, Path] = {}
    queue: deque[Path] = deque(entry_binaries)
    while queue:
        cur = queue.popleft()
        res = subprocess.run([str(objdump), "-p", str(cur)], capture_output=True, text=True, check=False)
        for m in DLL_NAME_RE.finditer(res.stdout):
            dll = m.group(1)
            low = dll.lower()
            if low in visited or is_windows_sys_dll(low):
                continue
            visited.add(low)
            for d in search_dirs:
                cand = d / dll
                if cand.is_file():
                    found[low] = cand
                    queue.append(cand)
                    break
    return sorted(found.values(), key=lambda p: p.name.lower())


def copy_tree_filtered(src: Path, dst: Path, *, exclude_dirs: set[str] | None = None,
                       exclude_exts: set[str] | None = None) -> None:
    exclude_dirs = exclude_dirs or set()
    exclude_exts = exclude_exts or set()
    for root_dir, dirnames, filenames in os.walk(src):
        dirnames[:] = [d for d in dirnames if d not in exclude_dirs]
        rel = Path(root_dir).relative_to(src)
        out_dir = dst / rel
        out_dir.mkdir(parents=True, exist_ok=True)
        for fn in filenames:
            p = Path(root_dir) / fn
            if p.suffix.lower() in exclude_exts:
                continue
            shutil.copy2(p, out_dir / fn)


def dir_size_mb(p: Path) -> float:
    return sum(f.stat().st_size for f in p.rglob("*") if f.is_file()) / (1024 * 1024)


def stage_online_package(stage_dir: Path, *, version: str, release_id: str, build_number: int,
                         git_commit: str, published_utc: str, manifest_url: str, upload_log_url: str) -> dict[str, str]:
    if stage_dir.exists():
        shutil.rmtree(stage_dir)
    stage_dir.mkdir(parents=True, exist_ok=True)

    # 1. Core executables & NVIDIA Flow + transitive DLL dependencies
    bin_dst = stage_dir / "bin"
    bin_dst.mkdir(parents=True, exist_ok=True)
    seed_bins = [
        BUILD / "bin" / "flightsim-viewer.exe",
        BUILD / "bin" / "flightsim-demo.exe",
        BUILD / "bin" / "libfsim.dll",
    ]
    if (BUILD / "bin" / "libfsim_vision.dll").is_file():
        seed_bins.append(BUILD / "bin" / "libfsim_vision.dll")
    for p in seed_bins:
        shutil.copy2(p, bin_dst / p.name)
    flow_dlls = sorted((BUILD / "bin").glob("nvflow*.dll"))
    for p in flow_dlls:
        shutil.copy2(p, bin_dst / p.name)
    pyd_seeds = [BUILD / "python" / "fsim" / "_native.pyd"]
    if (BUILD / "python" / "fsim" / "_vision.pyd").is_file():
        pyd_seeds.append(BUILD / "python" / "fsim" / "_vision.pyd")
    for d in scan_dll_deps(seed_bins + flow_dlls + pyd_seeds, [BUILD / "bin", UCRT_BIN]):
        if d.name.lower().startswith("python3"):
            continue
        dst_f = bin_dst / d.name
        if not dst_f.exists():
            shutil.copy2(d, dst_f)
    print(f"  [1/7] bin/: {len(list(bin_dst.iterdir()))} files, {dir_size_mb(bin_dst):.1f} MB")

    # 2. Deduplicated share/flightsim/ asset tree
    share_dst = stage_dir / "share" / "flightsim"
    copy_tree_filtered(BUILD / "share" / "flightsim", share_dst, exclude_dirs={"__pycache__"})
    for sub in ("aircraft", "engine", "systems"):
        copy_tree_filtered(ROOT / "third_party" / "jsbsim" / sub, share_dst / "jsbsim" / sub)
    if (ROOT / "examples" / "simulation" / "scenarios").is_dir():
        copy_tree_filtered(ROOT / "examples" / "simulation" / "scenarios", share_dst / "scenarios")
    if (ROOT / "assets" / "ui" / "thumbs").is_dir():
        copy_tree_filtered(ROOT / "assets" / "ui" / "thumbs", share_dst / "ui" / "thumbs")
    if (ROOT / "assets" / "ui" / "app_icon.ico").is_file():
        (share_dst / "ui").mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / "assets" / "ui" / "app_icon.ico", share_dst / "ui" / "app_icon.ico")
    print(f"  [2/7] share/flightsim/: {dir_size_mb(share_dst):.1f} MB")

    # 3. Online maps/ (ocean mask + cloud texture only, omitting 2.25 GB offline tiles)
    maps_dst = stage_dir / "maps"
    (maps_dst / "ocean").mkdir(parents=True, exist_ok=True)
    (maps_dst / "clouds").mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT / "assets" / "maps" / "ocean" / "gebco-ocean-2arcmin.png",
                 maps_dst / "ocean" / "gebco-ocean-2arcmin.png")
    shutil.copy2(ROOT / "assets" / "maps" / "clouds" / "earth-clouds-8192.png",
                 maps_dst / "clouds" / "earth-clouds-8192.png")
    if (ROOT / "assets" / "config" / "maps.README.md").is_file():
        shutil.copy2(ROOT / "assets" / "config" / "maps.README.md", maps_dst / "README.md")
    print(f"  [3/7] maps/ (online-ready): {dir_size_mb(maps_dst):.1f} MB")

    # 4. Configuration: viewer.json + version.json + OpenSSL CA bundle
    cfg_dst = stage_dir / "config"
    cfg_dst.mkdir(parents=True, exist_ok=True)
    viewer_cfg = {
        "_comment": [
            "Online-map standalone configuration for Super-DDCCSS-WWorld.",
            "Satellite imagery (ArcGIS World Imagery) and 3D elevation (AWS Terrarium)",
            "are streamed on demand over HTTPS and cached locally in ../maps."
        ],
        "window": {"fullscreen": True, "msaa": 4, "fovDeg": 30, "maxFps": 0},
        "map": {
            "imagery": "satellite",
            "elevation": "terrarium",
            "maxLevel": 17,
            "elevationMaxLevel": 15,
            "offline": False,
            "tileCache": "../maps",
        },
        "camera": {"zoomToCursor": True},
        "clouds": "scattered",
        "update": {
            "manifestUrl": manifest_url,
            "autoCheck": True,
        },
        "diagnostics": {
            "uploadUrl": upload_log_url,
            "autoUpload": True,
        },
    }
    (cfg_dst / "viewer.json").write_text(json.dumps(viewer_cfg, indent=2) + "\n", encoding="utf-8")

    version_cfg = {
        "version": version,
        "releaseId": release_id,
        "buildNumber": build_number,
        "gitCommit": git_commit,
        "publishedAtUtc": published_utc,
        "channel": "stable",
        "manifestUrl": manifest_url,
    }
    (cfg_dst / "version.json").write_text(json.dumps(version_cfg, indent=2) + "\n", encoding="utf-8")
    shutil.copy2(CA_BUNDLE, cfg_dst / "ca-bundle.crt")
    print(f"  [4/7] config/: viewer.json + version.json (v{version} #{build_number}) + ca-bundle.crt")

    # 5. Live Python Scenarios + Scenario Runner + clean Python SDK
    scenarios_dst = stage_dir / "scenarios"
    copy_tree_filtered(ROOT / "scenarios", scenarios_dst, exclude_dirs={"runs", "__pycache__"}, exclude_exts={".pyc"})
    runner_dst = stage_dir / "tools" / "arena"
    runner_dst.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT / "tools" / "arena" / "scenario_runner.py", runner_dst / "scenario_runner.py")

    py_sdk_dst = stage_dir / "python" / "fsim"
    copy_tree_filtered(ROOT / "python" / "fsim", py_sdk_dst,
                       exclude_dirs={"__pycache__", "bin", "share"}, exclude_exts={".pyc"})
    shutil.copy2(BUILD / "python" / "fsim" / "_native.pyd", py_sdk_dst / "_native.pyd")
    if (BUILD / "python" / "fsim" / "_vision.pyd").is_file():
        shutil.copy2(BUILD / "python" / "fsim" / "_vision.pyd", py_sdk_dst / "_vision.pyd")
    print(f"  [5/7] scenarios/ + python/fsim/: {dir_size_mb(scenarios_dst) + dir_size_mb(py_sdk_dst):.1f} MB")

    # 6. Portable CPython 3.13 + NumPy
    py_rt = stage_dir / "runtime" / "python"
    py_rt.mkdir(parents=True, exist_ok=True)
    for fn in ("python.exe", "pythonw.exe", "python3.dll", "python313.dll",
               "vcruntime140.dll", "vcruntime140_1.dll", "LICENSE.txt"):
        p = PY_SRC / fn
        if p.is_file():
            shutil.copy2(p, py_rt / fn)
    dlls_dst = py_rt / "DLLs"
    dlls_dst.mkdir(parents=True, exist_ok=True)
    skip_dll_prefixes = ("_tkinter", "tcl", "tk", "zlib1")
    for p in (PY_SRC / "DLLs").iterdir():
        if p.is_file() and p.suffix.lower() in (".pyd", ".dll", ".cat") and not p.name.lower().startswith(skip_dll_prefixes):
            shutil.copy2(p, dlls_dst / p.name)
    copy_tree_filtered(
        PY_SRC / "Lib", py_rt / "Lib",
        exclude_dirs={"site-packages", "test", "tests", "tkinter", "idlelib", "turtledemo",
                      "ensurepip", "__pycache__", "lib2to3"},
        exclude_exts={".pyc", ".pyo", ".pdb"},
    )
    sp_dst = py_rt / "Lib" / "site-packages"
    sp_dst.mkdir(parents=True, exist_ok=True)
    copy_tree_filtered(
        PY_SRC / "Lib" / "site-packages" / "numpy", sp_dst / "numpy",
        exclude_dirs={"tests", "__pycache__", "f2py", "distutils", "doc", "typing"},
        exclude_exts={".pyc", ".pyo", ".a", ".lib", ".h"},
    )
    if (PY_SRC / "Lib" / "site-packages" / "numpy.libs").is_dir():
        copy_tree_filtered(PY_SRC / "Lib" / "site-packages" / "numpy.libs", sp_dst / "numpy.libs")
    print(f"  [6/7] runtime/python/: {dir_size_mb(py_rt):.1f} MB")

    # 7. Native Root EXE Launcher & Chinese README (no .cmd launcher!)
    launcher_bin = BUILD / "bin" / "Super-DDCCSS-WWorld.exe"
    if not launcher_bin.is_file():
        raise FileNotFoundError(f"Missing native root launcher executable: {launcher_bin}")
    shutil.copy2(launcher_bin, stage_dir / "Super-DDCCSS-WWorld.exe")
    (stage_dir / "README.txt").write_text(
        f"Super-DDCCSS-WWorld 独立绿色版（在线地图 + 热更新版） v{version}\n"
        "=============================================================\n\n"
        "【快速启动】\n"
        "1. 解压本压缩包到任意目录（建议使用不含中文/空格的路径）。\n"
        "2. 直接双击根目录 Super-DDCCSS-WWorld.exe 即可启动（无需命令行）。\n"
        "3. 目标电脑无需安装 Python、MSYS2 或任何开发运行库。\n\n"
        "【在线地图与软件内一键下载离线地图包】\n"
        "- 默认配置为在线流式加载 ArcGIS 高清卫星影像与 AWS Terrarium 3D 高程地形。\n"
        "- 浏览过的瓦片会自动缓存到本地 maps\\ 目录，后续访问更流畅。\n"
        "- 如需免联网/秒加载完整预设区域高清卫星图与 3D 地形，可直接点击软件顶栏右侧「下载地图」按钮，\n"
        "  在应用内一键流式下载、校验 SHA-256 并自动解压安装 2.27 GB 离线地图包（也可手动下载）：\n"
        "  https://45.62.126.137:8444/fsim/Super-DDCCSS-WWorld-offline-maps-pack.zip\n\n"
        "【自动检查更新与手动热更新】\n"
        "- 启动软件后会自动联网检查最新版本；如有更新，顶栏右侧会高亮提示「● 更新 vX.Y.Z」。\n"
        "- 点击版本号按钮可查看更新日志，点击「立即热更新」将自动下载增量包、校验 SHA-256 并平滑重启升级。\n"
        "- 热更新会自动保留本地 maps\\ 地图缓存、录像回放与 config\\viewer.json 个人配置。\n\n"
        "【完整诊断日志上报】\n"
        "- 点击顶栏右侧「日志」按钮可查看实时帧率 / 1% Low / P99 帧时 / 卡顿统计，支持一键上传完整诊断包并获取日志编号。\n"
        "- 默认在检测到上次崩溃转储、场景脚本异常或严重卡顿时自动异步上传诊断包（可在「日志」弹窗内随时开关）。\n\n"
        "【硬件要求】\n"
        "- 64 位 Windows 10 / 11，支持 Vulkan 1.3 的独立显卡及最新驱动，建议 16 GB+ 内存。\n",
        encoding="utf-8",
    )
    print(f"  [7/7] staged total: {dir_size_mb(stage_dir):.1f} MB")

    # Compute file SHA-256 index for incremental delta detection on future releases
    file_index: dict[str, str] = {}
    for f in sorted(stage_dir.rglob("*")):
        if f.is_file():
            rel = f.relative_to(stage_dir).as_posix()
            file_index[rel] = sha256_file(f)
    return file_index


def is_hotpatch_file(rel_posix: str, baseline_indexes: list[dict[str, str]], cur_index: dict[str, str]) -> bool:
    for pref in HOTPATCH_ALWAYS_PREFIXES:
        if pref.endswith("/"):
            if rel_posix.startswith(pref):
                return True
        elif rel_posix == pref:
            return True
    cur_sha = cur_index.get(rel_posix)
    for idx in baseline_indexes:
        if idx.get(rel_posix) != cur_sha:
            return True
    return False


def build_zip_full(stage_dir: Path, zip_path: Path) -> None:
    if zip_path.exists():
        zip_path.unlink()
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for f in sorted(stage_dir.rglob("*")):
            if f.is_file():
                arc = f"{PKG_NAME}/{f.relative_to(stage_dir).as_posix()}"
                zf.write(f, arc)


def build_zip_hotpatch(stage_dir: Path, zip_path: Path, baseline_indexes: list[dict[str, str]],
                       cur_index: dict[str, str]) -> int:
    if zip_path.exists():
        zip_path.unlink()
    count = 0
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for f in sorted(stage_dir.rglob("*")):
            if not f.is_file():
                continue
            rel = f.relative_to(stage_dir).as_posix()
            if is_hotpatch_file(rel, baseline_indexes, cur_index):
                zf.write(f, rel)
                count += 1
    return count


def fetch_remote_manifest(ssh_target: str, remote_dir: str) -> dict:
    res = subprocess.run(
        ["ssh", "-o", "BatchMode=yes", ssh_target, f"cat {remote_dir}/manifest.json 2>/dev/null || true"],
        capture_output=True, text=True, check=False,
    )
    manifest: dict = {"schemaVersion": 1, "product": "Super-DDCCSS-WWorld", "channel": "stable", "releases": []}
    if res.returncode == 0 and res.stdout.strip():
        try:
            manifest = json.loads(res.stdout)
        except Exception as exc:
            print(f"[warn] could not parse existing remote manifest: {exc}")
    return manifest


def fetch_eligible_baseline_indexes(
    ssh_target: str,
    remote_dir: str,
    manifest: dict,
    min_hotpatch_build: int,
) -> tuple[list[dict[str, str]], str]:
    """Fetch file-index.json for EVERY release eligible to hotpatch to the new version
    (all releases with buildNumber >= min_hotpatch_build plus the persisted baseline).
    Diffing against the union of all eligible prior releases guarantees that skipping
    intermediate versions NEVER drops new/updated aircraft, VLM, store, or DLL files.
    """
    ordered_ids: list[str] = []
    oldest_eligible_id = ""
    oldest_eligible_build: int | None = None

    for r in manifest.get("releases", []):
        rid = str(r.get("releaseId") or "")
        bnum = int(r.get("buildNumber", 0))
        if not rid or bnum < min_hotpatch_build:
            continue
        if rid not in ordered_ids:
            ordered_ids.append(rid)
        if oldest_eligible_build is None or bnum < oldest_eligible_build:
            oldest_eligible_build = bnum
            oldest_eligible_id = rid

    saved_base = str(manifest.get("hotpatchBaselineReleaseId") or "")
    if saved_base and saved_base not in ordered_ids:
        ordered_ids.append(saved_base)
    if saved_base:
        oldest_eligible_id = saved_base

    indexes: list[dict[str, str]] = []
    for rid in ordered_ids:
        idx_res = subprocess.run(
            ["ssh", "-o", "BatchMode=yes", ssh_target,
             f"cat {remote_dir}/releases/{rid}/file-index.json 2>/dev/null || true"],
            capture_output=True, text=True, check=False,
        )
        if idx_res.returncode == 0 and idx_res.stdout.strip():
            try:
                indexes.append(json.loads(idx_res.stdout))
            except Exception as exc:
                print(f"[warn] could not parse file-index.json for {rid}: {exc}")
    return indexes, oldest_eligible_id


def main() -> int:
    ap = argparse.ArgumentParser(description="Package & publish Super-DDCCSS-WWorld online release + hotpatch.")
    ap.add_argument("--version", default="1.0.1", help="Semantic version string, e.g. 1.0.1")
    ap.add_argument("--build-number", type=int, default=0, help="Monotonic integer build number (auto if 0)")
    ap.add_argument("--notes", default="常规功能更新与体验优化", help="Release notes shown to users")
    ap.add_argument("--require-full", action="store_true",
                    help="Force older clients below this buildNumber to download the full package instead of hotpatch")
    ap.add_argument("--host", default="45.62.126.137")
    ap.add_argument("--user", default="root")
    ap.add_argument("--remote-dir", default="/srv/fsim-releases")
    ap.add_argument("--manifest-url", default=DEFAULT_MANIFEST_URL)
    ap.add_argument("--upload-log-url", default=DEFAULT_UPLOAD_LOG_URL)
    ap.add_argument("--local-only", action="store_true", help="Stage & build ZIPs locally without uploading")
    args = ap.parse_args()

    t0 = time.perf_counter()
    ssh_target = f"{args.user}@{args.host}"
    now_utc = dt.datetime.now(dt.timezone.utc)
    published_utc = now_utc.strftime("%Y-%m-%dT%H:%M:%SZ")
    git_commit = git_short_commit()

    remote_manifest: dict = {"schemaVersion": 1, "product": "Super-DDCCSS-WWorld", "channel": "stable", "releases": []}
    if not args.local_only:
        print(f"=== Fetching existing manifest from {ssh_target}:{args.remote_dir} ===")
        remote_manifest = fetch_remote_manifest(ssh_target, args.remote_dir)

    prev_max_build = 0
    prev_min_hot = 0
    for r in remote_manifest.get("releases", []):
        prev_max_build = max(prev_max_build, int(r.get("buildNumber", 0)))
        prev_min_hot = max(prev_min_hot, int(r.get("minHotpatchBuild", 0)))

    default_build = int(now_utc.strftime("%Y%m%d")) * 100 + 1
    build_number = args.build_number if args.build_number > 0 else max(default_build, prev_max_build + 1)
    min_hotpatch_build = build_number if args.require_full else (prev_min_hot if prev_min_hot > 0 else (default_build - 1))
    release_id = f"{args.version}-{now_utc.strftime('%Y%m%d-%H%M%S')}-{git_commit}"

    baseline_indexes: list[dict[str, str]] = []
    hotpatch_baseline_id = release_id
    if not args.local_only and not args.require_full:
        baseline_indexes, detected_base_id = fetch_eligible_baseline_indexes(
            ssh_target, args.remote_dir, remote_manifest, min_hotpatch_build
        )
        if detected_base_id:
            hotpatch_baseline_id = detected_base_id
        print(f"  Cumulative hotpatch diffing against {len(baseline_indexes)} eligible prior release(s) "
              f"(minHotpatchBuild={min_hotpatch_build}, baseline={hotpatch_baseline_id})")

    out_root = BUILD / "package"
    stage_dir = out_root / PKG_NAME
    rel_out_dir = out_root / "releases" / release_id
    rel_out_dir.mkdir(parents=True, exist_ok=True)

    print(f"=== Staging release {release_id} (v{args.version}, build #{build_number}) ===")
    cur_index = stage_online_package(
        stage_dir,
        version=args.version,
        release_id=release_id,
        build_number=build_number,
        git_commit=git_commit,
        published_utc=published_utc,
        manifest_url=args.manifest_url,
        upload_log_url=args.upload_log_url,
    )

    full_zip = rel_out_dir / f"{PKG_NAME}-{release_id}.zip"
    hot_zip = rel_out_dir / f"fsim-hotpatch-{release_id}.zip"
    index_json = rel_out_dir / "file-index.json"
    index_json.write_text(json.dumps(cur_index, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    print("=== Building full standalone ZIP & cumulative hotpatch ZIP ===")
    build_zip_full(stage_dir, full_zip)
    hot_count = build_zip_hotpatch(stage_dir, hot_zip, baseline_indexes, cur_index)

    # Keep convenience latest local ZIP beside stage_dir
    shutil.copy2(full_zip, out_root / f"{PKG_NAME}.zip")

    full_sha = sha256_file(full_zip)
    full_bytes = full_zip.stat().st_size
    hot_sha = sha256_file(hot_zip)
    hot_bytes = hot_zip.stat().st_size

    print(f"  Full ZIP    : {full_zip.name} ({full_bytes / (1024*1024):.1f} MB) SHA256={full_sha[:16]}...")
    print(f"  Hotpatch ZIP: {hot_zip.name} ({hot_bytes / (1024*1024):.1f} MB, {hot_count} files) SHA256={hot_sha[:16]}...")

    release_entry = {
        "releaseId": release_id,
        "version": args.version,
        "buildNumber": build_number,
        "publishedAtUtc": published_utc,
        "gitCommit": git_commit,
        "notes": args.notes,
        "minHotpatchBuild": min_hotpatch_build,
        "hotpatch": {
            "path": f"releases/{release_id}/{hot_zip.name}",
            "sha256": hot_sha,
            "bytes": hot_bytes,
        },
        "full": {
            "path": f"releases/{release_id}/{full_zip.name}",
            "sha256": full_sha,
            "bytes": full_bytes,
        },
    }

    existing_releases = [r for r in remote_manifest.get("releases", []) if r.get("releaseId") != release_id]
    new_manifest = {
        "schemaVersion": 1,
        "product": "Super-DDCCSS-WWorld",
        "channel": "stable",
        "updatedAtUtc": published_utc,
        "latestReleaseId": release_id,
        "hotpatchBaselineReleaseId": hotpatch_baseline_id,
        "releases": [release_entry] + existing_releases[:14],
    }
    if "offlineMapsPack" in remote_manifest:
        new_manifest["offlineMapsPack"] = remote_manifest["offlineMapsPack"]
    manifest_local = rel_out_dir / "manifest.json"
    manifest_local.write_text(json.dumps(new_manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    if args.local_only:
        print(f"=== Local-only staging complete in {time.perf_counter() - t0:.1f}s ===")
        print(f"  Manifest: {manifest_local}")
        return 0

    print(f"=== Uploading release {release_id} to {ssh_target}:{args.remote_dir} ===")
    remote_rel_dir = f"{args.remote_dir}/releases/{release_id}"
    subprocess.run(["ssh", "-o", "BatchMode=yes", ssh_target, f"mkdir -p {remote_rel_dir}"], check=True)
    for local_f in (hot_zip, full_zip, index_json):
        print(f"  scp -> {local_f.name} ({local_f.stat().st_size / (1024*1024):.1f} MB)...")
        subprocess.run(
            ["scp", "-o", "BatchMode=yes", str(local_f), f"{ssh_target}:{remote_rel_dir}/{local_f.name}"],
            check=True,
        )
    subprocess.run(
        ["scp", "-o", "BatchMode=yes", str(manifest_local), f"{ssh_target}:{args.remote_dir}/manifest.json.tmp"],
        check=True,
    )
    finalize_cmd = (
        f"chown -R root:caddy {remote_rel_dir} {args.remote_dir}/manifest.json.tmp && "
        f"chmod 755 {remote_rel_dir} && chmod 644 {remote_rel_dir}/* {args.remote_dir}/manifest.json.tmp && "
        f"mv -f {args.remote_dir}/manifest.json.tmp {args.remote_dir}/manifest.json && "
        f"ln -sfn releases/{release_id}/{full_zip.name} {args.remote_dir}/Super-DDCCSS-WWorld-win64-online-latest.zip"
    )
    subprocess.run(["ssh", "-o", "BatchMode=yes", ssh_target, finalize_cmd], check=True)

    # Verify live HTTPS endpoint
    print(f"=== Verifying public HTTPS manifest: {args.manifest_url} ===")
    with urllib.request.urlopen(args.manifest_url, timeout=15) as resp:
        live_doc = json.loads(resp.read().decode("utf-8"))
        assert live_doc.get("latestReleaseId") == release_id, f"manifest mismatch: {live_doc.get('latestReleaseId')}"

    base_url = args.manifest_url.rsplit("/", 1)[0]
    print(f"=== Published successfully in {time.perf_counter() - t0:.1f}s ===")
    print(f"  Manifest    : {args.manifest_url}")
    print(f"  Hotpatch URL: {base_url}/{release_entry['hotpatch']['path']}")
    print(f"  Full ZIP URL: {base_url}/{release_entry['full']['path']}")
    print(f"  Latest Alias: {base_url}/Super-DDCCSS-WWorld-win64-online-latest.zip")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
