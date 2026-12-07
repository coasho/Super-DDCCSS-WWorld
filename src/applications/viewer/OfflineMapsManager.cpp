#include "applications/viewer/OfflineMapsManager.h"

#include "applications/viewer/HotUpdater.h"
#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Http.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <sstream>
#include <vector>

#ifdef _WIN32
#    ifndef WIN32_LEAN_AND_MEAN
#        define WIN32_LEAN_AND_MEAN
#    endif
#    include <windows.h>
#endif

namespace fsim::app {

namespace {

std::string toUpperAscii(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

bool readFileText(const std::filesystem::path& p, std::string& out) {
    std::ifstream in(p, std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    if (out.size() >= 3u &&
        static_cast<unsigned char>(out[0]) == 0xEFu &&
        static_cast<unsigned char>(out[1]) == 0xBBu &&
        static_cast<unsigned char>(out[2]) == 0xBFu) {
        out.erase(0, 3);
    }
    return true;
}

std::string utcNowIso8601() {
    const std::time_t now = std::time(nullptr);
    std::tm tmUtc{};
#ifdef _WIN32
    gmtime_s(&tmUtc, &now);
#else
    gmtime_r(&now, &tmUtc);
#endif
    char buf[32];
    std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", &tmUtc);
    return std::string(buf);
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8u);
    for (char ch : s) {
        switch (ch) {
            case '\\': out += "\\\\"; break;
            case '"': out += "\\\""; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default: out.push_back(ch); break;
        }
    }
    return out;
}

std::uint64_t queryFreeDiskBytes(const std::filesystem::path& dir) {
    std::error_code ec;
    std::filesystem::path probe = dir;
    while (!probe.empty() && !std::filesystem::exists(probe, ec)) {
        const auto parent = probe.parent_path();
        if (parent == probe) break;
        probe = parent;
    }
    if (probe.empty()) return 0;
    const auto sp = std::filesystem::space(probe, ec);
    return ec ? 0u : static_cast<std::uint64_t>(sp.available);
}

/// Fast bounded presence probe (< 3 ms): returns true when both DEM and satellite caches
/// already contain a substantial pre-downloaded offline tile hierarchy.
bool detectPrepopulatedLocalMaps(const std::filesystem::path& mapsDir) {
    std::error_code ec;
    auto countDirsCapped = [&](const std::filesystem::path& p, std::size_t cap) -> std::size_t {
        if (!std::filesystem::is_directory(p, ec)) return 0u;
        std::size_t n = 0;
        for (const auto& entry : std::filesystem::directory_iterator(p, ec)) {
            if (ec) break;
            if (entry.is_directory(ec)) {
                if (++n >= cap) break;
            }
        }
        return n;
    };
    const auto dem14 = mapsDir / "s3.amazonaws.com" / "elevation-tiles-prod" / "terrarium" / "14";
    const auto dem15 = mapsDir / "s3.amazonaws.com" / "elevation-tiles-prod" / "terrarium" / "15";
    const auto img14 = mapsDir / "server.arcgisonline.com" / "ArcGIS" / "rest" / "services" / "World_Imagery" / "MapServer" / "tile" / "14";
    const std::size_t demBuckets = std::max(countDirsCapped(dem14, 40u), countDirsCapped(dem15, 40u));
    const std::size_t imgBuckets = countDirsCapped(img14, 40u);
    return demBuckets >= 30u && imgBuckets >= 30u;
}

#ifdef _WIN32
std::string quotePsSingle(const std::string& s) {
    std::string out = "'";
    for (char c : s) {
        if (c == '\'') out += "''";
        else out.push_back(c);
    }
    out += "'";
    return out;
}

bool runHiddenProcessStreamingProgress(const std::wstring& cmdLine,
                                       const std::atomic<bool>& cancelFlag,
                                       std::uint32_t maxSeconds,
                                       const std::function<void(std::uint64_t, std::uint64_t)>& onProgress,
                                       std::string* error) {
    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE hRead = nullptr;
    HANDLE hWrite = nullptr;
    if (!CreatePipe(&hRead, &hWrite, &sa, 0)) {
        if (error) *error = "CreatePipe failed (" + std::to_string(GetLastError()) + ")";
        return false;
    }
    SetHandleInformation(hRead, HANDLE_FLAG_INHERIT, 0);

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW | STARTF_USESTDHANDLES;
    si.wShowWindow = SW_HIDE;
    si.hStdOutput = hWrite;
    si.hStdError = hWrite;
    si.hStdInput = nullptr;

    PROCESS_INFORMATION pi{};
    std::wstring mutableCmd = cmdLine;
    const BOOL created = CreateProcessW(nullptr, mutableCmd.data(), nullptr, nullptr, TRUE,
                                        CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi);
    // Parent must close write end immediately so EOF is observed when child exits.
    CloseHandle(hWrite);
    if (!created) {
        CloseHandle(hRead);
        if (error) *error = "CreateProcessW failed (" + std::to_string(GetLastError()) + ")";
        return false;
    }

    const auto startTime = std::chrono::steady_clock::now();
    std::string pending;
    std::string lastErrorLine;
    bool cancelled = false;
    bool timedOut = false;

    auto consumeLines = [&](bool flushTail) {
        std::size_t pos = 0;
        while (true) {
            const std::size_t nl = pending.find('\n', pos);
            if (nl == std::string::npos) break;
            std::string line = pending.substr(pos, nl - pos);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            pos = nl + 1u;

            unsigned long long done = 0, total = 0;
            if (std::sscanf(line.c_str(), "PROG %llu %llu", &done, &total) == 2) {
                if (onProgress) onProgress(static_cast<std::uint64_t>(done), static_cast<std::uint64_t>(total));
            } else if (!line.empty()) {
                lastErrorLine = line;
            }
        }
        if (pos > 0) pending.erase(0, pos);
        if (flushTail && !pending.empty()) {
            std::string line = pending;
            pending.clear();
            if (!line.empty() && line.back() == '\r') line.pop_back();
            unsigned long long done = 0, total = 0;
            if (std::sscanf(line.c_str(), "PROG %llu %llu", &done, &total) == 2) {
                if (onProgress) onProgress(static_cast<std::uint64_t>(done), static_cast<std::uint64_t>(total));
            } else if (!line.empty()) {
                lastErrorLine = line;
            }
        }
    };

    char buf[4096];
    for (;;) {
        if (cancelFlag.load(std::memory_order_relaxed)) {
            cancelled = true;
            TerminateProcess(pi.hProcess, 1);
            break;
        }
        const auto elapsedS = std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::steady_clock::now() - startTime).count();
        if (elapsedS > static_cast<long long>(maxSeconds)) {
            timedOut = true;
            TerminateProcess(pi.hProcess, 1);
            break;
        }

        DWORD avail = 0;
        if (PeekNamedPipe(hRead, nullptr, 0, nullptr, &avail, nullptr) && avail > 0) {
            DWORD got = 0;
            if (ReadFile(hRead, buf, std::min<DWORD>(avail, sizeof(buf)), &got, nullptr) && got > 0) {
                pending.append(buf, got);
                consumeLines(false);
                continue;
            }
        }

        const DWORD waitRes = WaitForSingleObject(pi.hProcess, 40);
        if (waitRes == WAIT_OBJECT_0) {
            // Drain any remaining bytes from pipe after process exits.
            for (;;) {
                DWORD rem = 0;
                if (!PeekNamedPipe(hRead, nullptr, 0, nullptr, &rem, nullptr) || rem == 0) break;
                DWORD got = 0;
                if (!ReadFile(hRead, buf, std::min<DWORD>(rem, sizeof(buf)), &got, nullptr) || got == 0) break;
                pending.append(buf, got);
            }
            consumeLines(true);
            break;
        }
    }

    DWORD exitCode = 1;
    if (!cancelled && !timedOut) {
        GetExitCodeProcess(pi.hProcess, &exitCode);
    }
    CloseHandle(hRead);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);

    if (cancelled) {
        if (error) *error = "cancelled";
        return false;
    }
    if (timedOut) {
        if (error) *error = "extraction timed out";
        return false;
    }
    if (exitCode != 0) {
        if (error) {
            *error = !lastErrorLine.empty()
                ? lastErrorLine
                : ("extractor exited with code " + std::to_string(exitCode));
        }
        return false;
    }
    return true;
}
#endif

} // namespace

OfflineMapsManager::OfflineMapsManager() = default;

OfflineMapsManager::~OfflineMapsManager() {
    cancelFlag_.store(true, std::memory_order_relaxed);
    joinWorker();
}

void OfflineMapsManager::joinWorker() {
    if (worker_.joinable()) {
        worker_.join();
    }
}

void OfflineMapsManager::configure(const OfflineMapsConfig& cfg) {
    std::lock_guard<std::mutex> lock(mu_);
    cfg_ = cfg;
    snap_.mapsDir = cfg_.mapsDir.string();
    refreshLocalStateLocked();
}

void OfflineMapsManager::refreshLocalStateLocked() {
    std::error_code ec;
    snap_.freeDiskBytes = queryFreeDiskBytes(cfg_.mapsDir);
    snap_.installedLocally = false;
    snap_.installedMarkerMatch = false;
    snap_.installedSha256.clear();
    snap_.installedAtUtc.clear();
    snap_.installedFileCount = 0;

    const auto marker = cfg_.mapsDir / ".offline_maps_pack.json";
    if (std::filesystem::is_regular_file(marker, ec)) {
        std::string txt;
        if (readFileText(marker, txt)) {
            try {
                const auto doc = core::Json::parse(txt, marker.string());
                snap_.installedSha256 = toUpperAscii(doc.string("sha256", ""));
                snap_.installedAtUtc = doc.string("installedAtUtc", "");
                snap_.installedFileCount = static_cast<std::uint64_t>(std::max(0.0, doc.number("fileCount", 0.0)));
                if (!snap_.installedSha256.empty() || snap_.installedFileCount > 0) {
                    snap_.installedLocally = true;
                }
            } catch (const std::exception& e) {
                LOG_WARN("maps") << "ignoring malformed .offline_maps_pack.json: " << e.what();
            }
        }
    }

    if (!snap_.installedLocally && detectPrepopulatedLocalMaps(cfg_.mapsDir)) {
        snap_.installedLocally = true;
    }

    if (snap_.hasRemotePack && !snap_.remoteSha256.empty() && !snap_.installedSha256.empty()) {
        snap_.installedMarkerMatch = (snap_.installedSha256 == snap_.remoteSha256);
    }
}

void OfflineMapsManager::checkPackAsync(bool isAuto) {
    if (busy_.exchange(true, std::memory_order_acq_rel)) return;
    joinWorker();
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = OfflineMapsState::Checking;
        snap_.errorMessage.clear();
        snap_.statusMessage = isAuto ? "正在检查离线地图资源..." : "正在刷新离线地图清单...";
    }
    worker_ = std::thread([this, isAuto]() { checkWorker(isAuto); });
}

void OfflineMapsManager::checkWorker(bool isAuto) {
    if (isAuto) {
        // Stagger slightly behind HotUpdater startup check so first frame renders smoothly.
        for (int i = 0; i < 15; ++i) {
            if (cancelFlag_.load(std::memory_order_relaxed)) {
                busy_.store(false, std::memory_order_release);
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    std::string url;
    {
        std::lock_guard<std::mutex> lock(mu_);
        url = cfg_.manifestUrl;
    }

    std::vector<std::uint8_t> body;
    std::string err;
    if (!platform::httpGet(url, body, &err, 10000)) {
        std::lock_guard<std::mutex> lock(mu_);
        refreshLocalStateLocked();
        if (snap_.installedLocally) {
            snap_.state = OfflineMapsState::Installed;
            snap_.statusMessage = "本地离线地图缓存已就绪（离线状态）";
            snap_.errorMessage.clear();
        } else {
            snap_.state = OfflineMapsState::Error;
            snap_.statusMessage = "无法获取离线地图清单";
            snap_.errorMessage = err;
        }
        busy_.store(false, std::memory_order_release);
        return;
    }

    try {
        const std::string text(reinterpret_cast<const char*>(body.data()), body.size());
        const auto doc = core::Json::parse(text, "manifest.json");
        const auto& pack = doc.child("offlineMapsPack");

        std::lock_guard<std::mutex> lock(mu_);
        snap_.hasRemotePack = false;
        snap_.remoteUrl.clear();
        snap_.remoteSha256.clear();
        snap_.remoteBytes = 0;
        snap_.remoteFileCount = 0;
        snap_.remoteUpdatedAtUtc.clear();

        if (pack.isObject()) {
            const std::string rawUrl = pack.string("url", "");
            const std::string rawPath = pack.string("path", "");
            const std::string resolved = !rawUrl.empty()
                ? rawUrl
                : (rawPath.empty() ? std::string() : HotUpdater::resolveUrl(url, rawPath));
            if (!resolved.empty()) {
                snap_.hasRemotePack = true;
                snap_.remoteUrl = resolved;
                snap_.remoteSha256 = toUpperAscii(pack.string("sha256", ""));
                snap_.remoteBytes = static_cast<std::uint64_t>(std::max(0.0, pack.number("bytes", 0.0)));
                snap_.remoteFileCount = static_cast<std::uint64_t>(std::max(0.0, pack.number("fileCount", 0.0)));
                snap_.remoteUpdatedAtUtc = pack.string("updatedAtUtc", "");
            }
        }

        refreshLocalStateLocked();
        snap_.errorMessage.clear();
        if (!snap_.hasRemotePack) {
            snap_.state = snap_.installedLocally ? OfflineMapsState::Installed : OfflineMapsState::Idle;
            snap_.statusMessage = snap_.installedLocally ? "本地离线地图已就绪" : "服务端暂未发布离线地图包";
        } else if (snap_.installedMarkerMatch) {
            snap_.state = OfflineMapsState::Installed;
            snap_.statusMessage = "离线高清地图包已安装（校验一致）";
        } else if (snap_.installedLocally && !snap_.installedSha256.empty() && !snap_.remoteSha256.empty() &&
                   snap_.installedSha256 != snap_.remoteSha256) {
            snap_.state = OfflineMapsState::UpdateAvailable;
            snap_.statusMessage = "发现新版离线高清地图包，可点击更新";
        } else if (snap_.installedLocally) {
            snap_.state = OfflineMapsState::Installed;
            snap_.statusMessage = "检测到本地已有高清地图缓存（可按需重下补齐）";
        } else {
            snap_.state = OfflineMapsState::NotInstalled;
            snap_.statusMessage = "未安装离线地图包（当前为在线流式加载）";
        }
    } catch (const std::exception& e) {
        std::lock_guard<std::mutex> lock(mu_);
        refreshLocalStateLocked();
        snap_.state = OfflineMapsState::Error;
        snap_.statusMessage = "解析离线地图清单失败";
        snap_.errorMessage = e.what();
    }

    busy_.store(false, std::memory_order_release);
}

bool OfflineMapsManager::startDownloadAndInstallAsync() {
    if (busy_.exchange(true, std::memory_order_acq_rel)) return false;
    joinWorker();
    cancelFlag_.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = OfflineMapsState::Downloading;
        snap_.downloadedBytes = 0;
        snap_.totalBytes = snap_.remoteBytes;
        snap_.speedBytesPerSec = 0.0;
        snap_.verifiedBytes = 0;
        snap_.extractedFiles = 0;
        snap_.totalFiles = snap_.remoteFileCount;
        snap_.errorMessage.clear();
        snap_.statusMessage = "正在准备下载离线高清地图包...";
    }
    worker_ = std::thread([this]() { installWorker(); });
    return true;
}

void OfflineMapsManager::cancelActiveTask() {
    cancelFlag_.store(true, std::memory_order_relaxed);
}

OfflineMapsSnapshot OfflineMapsManager::snapshot() const {
    std::lock_guard<std::mutex> lock(mu_);
    return snap_;
}

bool OfflineMapsManager::extractMapsPackStreaming(const std::filesystem::path& zipPath,
                                                  const std::filesystem::path& mapsDir,
                                                  const std::filesystem::path& pythonExe,
                                                  const std::atomic<bool>& cancelFlag,
                                                  const std::function<void(std::uint64_t, std::uint64_t)>& onProgress,
                                                  std::string* error) {
#ifndef _WIN32
    (void)zipPath; (void)mapsDir; (void)pythonExe; (void)cancelFlag; (void)onProgress;
    if (error) *error = "offline maps extraction is supported on Windows";
    return false;
#else
    std::error_code ec;
    std::filesystem::create_directories(mapsDir, ec);
    const auto tmpDir = mapsDir / ".download";
    std::filesystem::create_directories(tmpDir, ec);

    // Prefer bundled portable Python zipfile (native ZIP64 + cached dir creation + live progress).
    if (!pythonExe.empty() && std::filesystem::is_regular_file(pythonExe, ec)) {
        const auto pyHelper = tmpDir / "extract_maps.py";
        {
            std::ofstream f(pyHelper, std::ios::binary | std::ios::trunc);
            f << "import os, shutil, sys, zipfile\n"
                 "zf_path = os.path.abspath(sys.argv[1])\n"
                 "out_dir = os.path.abspath(sys.argv[2])\n"
                 "os.makedirs(out_dir, exist_ok=True)\n"
                 "made_dirs = {out_dir}\n"
                 "with zipfile.ZipFile(zf_path, 'r') as zf:\n"
                 "    infos = [i for i in zf.infolist() if not i.is_dir()]\n"
                 "    total = len(infos)\n"
                 "    print(f'PROG 0 {total}', flush=True)\n"
                 "    done = 0\n"
                 "    for info in infos:\n"
                 "        raw = info.filename.replace('\\\\', '/').lstrip('/')\n"
                 "        if not raw:\n"
                 "            done += 1\n"
                 "            continue\n"
                 "        if raw.lower().startswith('maps/'):\n"
                 "            rel = raw[5:]\n"
                 "        else:\n"
                 "            rel = raw\n"
                 "        if not rel or '..' in rel.split('/'):\n"
                 "            raise RuntimeError(f'unsafe zip entry: {raw}')\n"
                 "        target = os.path.normpath(os.path.join(out_dir, *rel.split('/')))\n"
                 "        if os.path.commonpath([out_dir, target]) != out_dir:\n"
                 "            raise RuntimeError(f'zip-slip blocked: {raw}')\n"
                 "        parent = os.path.dirname(target)\n"
                 "        if parent not in made_dirs:\n"
                 "            os.makedirs(parent, exist_ok=True)\n"
                 "            made_dirs.add(parent)\n"
                 "        # Skip already-present identical-size tiles (fast resume & avoids locked ocean/clouds clash)\n"
                 "        try:\n"
                 "            if os.path.isfile(target) and os.path.getsize(target) == info.file_size:\n"
                 "                done += 1\n"
                 "                if done % 250 == 0 or done == total:\n"
                 "                    print(f'PROG {done} {total}', flush=True)\n"
                 "                continue\n"
                 "        except OSError:\n"
                 "            pass\n"
                 "        try:\n"
                 "            tmp_target = target + '.fsim_tmp'\n"
                 "            with zf.open(info, 'r') as src, open(tmp_target, 'wb') as dst:\n"
                 "                shutil.copyfileobj(src, dst, 262144)\n"
                 "            os.replace(tmp_target, target)\n"
                 "        except PermissionError:\n"
                 "            # Tolerate currently mapped static files (e.g. ocean/clouds texture in use)\n"
                 "            try:\n"
                 "                if os.path.exists(target + '.fsim_tmp'):\n"
                 "                    os.remove(target + '.fsim_tmp')\n"
                 "            except OSError:\n"
                 "                pass\n"
                 "        done += 1\n"
                 "        if done % 250 == 0 or done == total:\n"
                 "            print(f'PROG {done} {total}', flush=True)\n";
        }
        const std::wstring cmd =
            L"\"" + pythonExe.wstring() + L"\" -u \"" + pyHelper.wstring() + L"\" \"" +
            zipPath.wstring() + L"\" \"" + mapsDir.wstring() + L"\"";
        const bool ok = runHiddenProcessStreamingProgress(cmd, cancelFlag, 1500u, onProgress, error);
        std::filesystem::remove(pyHelper, ec);
        return ok;
    }

    // Fallback: PowerShell + .NET ZipFile streaming extractor
    const auto psHelper = tmpDir / "extract_maps.ps1";
    {
        std::ofstream f(psHelper, std::ios::binary | std::ios::trunc);
        f << "\xEF\xBB\xBF"
          << "$ErrorActionPreference = 'Stop'\n"
          << "Add-Type -AssemblyName System.IO.Compression.FileSystem\n"
          << "$zipPath = " << quotePsSingle(zipPath.string()) << "\n"
          << "$dest = [System.IO.Path]::GetFullPath(" << quotePsSingle(mapsDir.string()) << ")\n"
          << "$zf = [System.IO.Compression.ZipFile]::OpenRead($zipPath)\n"
          << "try {\n"
          << "  $entries = @($zf.Entries | Where-Object { -not ($_.FullName.EndsWith('/') -or $_.FullName.EndsWith('\\\\')) })\n"
          << "  $total = $entries.Count\n"
          << "  $done = 0\n"
          << "  $made = New-Object 'System.Collections.Generic.HashSet[string]' ([System.StringComparer]::OrdinalIgnoreCase)\n"
          << "  Write-Output ('PROG 0 ' + $total)\n"
          << "  foreach ($e in $entries) {\n"
          << "    $rel = $e.FullName -replace '\\\\','/'\n"
          << "    if ($rel.StartsWith('maps/', [System.StringComparison]::OrdinalIgnoreCase)) { $rel = $rel.Substring(5) }\n"
          << "    $full = [System.IO.Path]::GetFullPath((Join-Path $dest $rel))\n"
          << "    if (-not $full.StartsWith($dest, [System.StringComparison]::OrdinalIgnoreCase)) { throw ('zip-slip blocked: ' + $e.FullName) }\n"
          << "    $parent = [System.IO.Path]::GetDirectoryName($full)\n"
          << "    if ($parent -and $made.Add($parent)) { [System.IO.Directory]::CreateDirectory($parent) | Out-Null }\n"
          << "    if ([System.IO.File]::Exists($full) -and ((Get-Item -LiteralPath $full).Length -eq $e.Length)) {\n"
          << "      $done++; if (($done % 250 -eq 0) -or ($done -eq $total)) { Write-Output ('PROG ' + $done + ' ' + $total) }; continue\n"
          << "    }\n"
          << "    try { [System.IO.Compression.ZipFileExtensions]::ExtractToFile($e, $full, $true) } catch {}\n"
          << "    $done++; if (($done % 250 -eq 0) -or ($done -eq $total)) { Write-Output ('PROG ' + $done + ' ' + $total) }\n"
          << "  }\n"
          << "} finally { $zf.Dispose() }\n";
    }
    const std::wstring cmd =
        L"powershell.exe -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File \"" + psHelper.wstring() + L"\"";
    const bool ok = runHiddenProcessStreamingProgress(cmd, cancelFlag, 1500u, onProgress, error);
    std::filesystem::remove(psHelper, ec);
    return ok;
#endif
}

void OfflineMapsManager::installWorker() {
    std::string manifestUrl, packUrl, expectedSha;
    std::uint64_t expectedBytes = 0, expectedFiles = 0;
    std::filesystem::path mapsDir, pythonExe;
    bool needManifest = false;

    {
        std::lock_guard<std::mutex> lock(mu_);
        manifestUrl = cfg_.manifestUrl;
        packUrl = snap_.remoteUrl;
        expectedSha = snap_.remoteSha256;
        expectedBytes = snap_.remoteBytes;
        expectedFiles = snap_.remoteFileCount;
        mapsDir = cfg_.mapsDir;
        pythonExe = cfg_.pythonExecutable;
        needManifest = !snap_.hasRemotePack || packUrl.empty();
    }

    // Fetch manifest on demand if the user clicked download before auto-check completed.
    if (needManifest) {
        std::vector<std::uint8_t> body;
        std::string err;
        if (!platform::httpGet(manifestUrl, body, &err, 10000)) {
            std::lock_guard<std::mutex> lock(mu_);
            snap_.state = OfflineMapsState::Error;
            snap_.statusMessage = "获取离线地图下载地址失败";
            snap_.errorMessage = err;
            busy_.store(false, std::memory_order_release);
            return;
        }
        try {
            const std::string text(reinterpret_cast<const char*>(body.data()), body.size());
            const auto doc = core::Json::parse(text, "manifest.json");
            const auto& pack = doc.child("offlineMapsPack");
            if (pack.isObject()) {
                const std::string rawUrl = pack.string("url", "");
                const std::string rawPath = pack.string("path", "");
                packUrl = !rawUrl.empty()
                    ? rawUrl
                    : (rawPath.empty() ? std::string() : HotUpdater::resolveUrl(manifestUrl, rawPath));
                expectedSha = toUpperAscii(pack.string("sha256", ""));
                expectedBytes = static_cast<std::uint64_t>(std::max(0.0, pack.number("bytes", 0.0)));
                expectedFiles = static_cast<std::uint64_t>(std::max(0.0, pack.number("fileCount", 0.0)));
                std::lock_guard<std::mutex> lock(mu_);
                snap_.hasRemotePack = !packUrl.empty();
                snap_.remoteUrl = packUrl;
                snap_.remoteSha256 = expectedSha;
                snap_.remoteBytes = expectedBytes;
                snap_.remoteFileCount = expectedFiles;
                snap_.remoteUpdatedAtUtc = pack.string("updatedAtUtc", "");
                snap_.totalBytes = expectedBytes;
                snap_.totalFiles = expectedFiles;
            }
        } catch (const std::exception& e) {
            std::lock_guard<std::mutex> lock(mu_);
            snap_.state = OfflineMapsState::Error;
            snap_.statusMessage = "解析离线地图清单失败";
            snap_.errorMessage = e.what();
            busy_.store(false, std::memory_order_release);
            return;
        }
    }

    if (packUrl.empty()) {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = OfflineMapsState::Error;
        snap_.statusMessage = "服务端暂未提供离线地图包";
        snap_.errorMessage = "manifest.json 缺少 offlineMapsPack 字段";
        busy_.store(false, std::memory_order_release);
        return;
    }

    // Check free disk space: need ~2x zip size + 256 MB buffer (zip + extracted tiles coexist briefly).
    const std::uint64_t freeBytes = queryFreeDiskBytes(mapsDir);
    const std::uint64_t neededBytes = expectedBytes > 0
        ? (expectedBytes * 2u + (256ULL << 20))
        : (5ULL << 30);
    if (freeBytes > 0 && freeBytes < neededBytes) {
        char buf[192];
        std::snprintf(buf, sizeof buf, "磁盘空间不足：需约 %.1f GB 可用空间，当前剩余 %.1f GB",
                      static_cast<double>(neededBytes) / (1024.0 * 1024.0 * 1024.0),
                      static_cast<double>(freeBytes) / (1024.0 * 1024.0 * 1024.0));
        std::lock_guard<std::mutex> lock(mu_);
        snap_.freeDiskBytes = freeBytes;
        snap_.state = OfflineMapsState::Error;
        snap_.statusMessage = "目标磁盘可用空间不足";
        snap_.errorMessage = buf;
        busy_.store(false, std::memory_order_release);
        return;
    }

    std::error_code ec;
    const auto dlDir = mapsDir / ".download";
    std::filesystem::create_directories(dlDir, ec);
    const auto zipDest = dlDir / "offline-maps-pack.zip";

    // 1. Streaming HTTPS Download
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.freeDiskBytes = freeBytes;
        snap_.state = OfflineMapsState::Downloading;
        snap_.statusMessage = "正在流式下载离线高清地图包...";
    }
    const auto tStart = std::chrono::steady_clock::now();
    std::string err;
    const bool dlOk = platform::httpDownloadToFile(
        packUrl,
        zipDest,
        [&](std::uint64_t got, std::uint64_t total) {
            const double sec = std::max(0.05, std::chrono::duration<double>(
                std::chrono::steady_clock::now() - tStart).count());
            std::lock_guard<std::mutex> lock(mu_);
            snap_.downloadedBytes = got;
            if (total > 0) snap_.totalBytes = total;
            snap_.speedBytesPerSec = static_cast<double>(got) / sec;
        },
        &cancelFlag_,
        &err,
        15000,
        60000);

    if (!dlOk) {
        std::filesystem::remove(zipDest, ec);
        std::lock_guard<std::mutex> lock(mu_);
        refreshLocalStateLocked();
        if (cancelFlag_.load(std::memory_order_relaxed)) {
            snap_.state = snap_.installedLocally ? OfflineMapsState::Installed : OfflineMapsState::NotInstalled;
            snap_.statusMessage = "已取消离线地图下载";
            snap_.errorMessage.clear();
        } else {
            snap_.state = OfflineMapsState::Error;
            snap_.statusMessage = "下载离线地图包失败";
            snap_.errorMessage = err;
            LOG_ERROR("maps") << "offline maps download failed (" << packUrl << "): " << err;
        }
        busy_.store(false, std::memory_order_release);
        return;
    }

    // 2. Streaming SHA-256 Verification
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = OfflineMapsState::Verifying;
        snap_.verifiedBytes = 0;
        snap_.statusMessage = "正在校验 2.27 GB 地图包 SHA-256 完整性...";
    }
    std::string actualSha;
    std::uint64_t lastReportedVerify = 0;
    const bool shaOk = HotUpdater::sha256FileHexWithProgress(
        zipDest,
        actualSha,
        [&](std::uint64_t done, std::uint64_t total) {
            if (done == total || done >= lastReportedVerify + (4ULL << 20)) {
                lastReportedVerify = done;
                std::lock_guard<std::mutex> lock(mu_);
                snap_.verifiedBytes = done;
                if (total > 0) snap_.totalBytes = total;
            }
        },
        &cancelFlag_,
        &err);

    if (!shaOk) {
        std::filesystem::remove(zipDest, ec);
        std::lock_guard<std::mutex> lock(mu_);
        refreshLocalStateLocked();
        if (cancelFlag_.load(std::memory_order_relaxed)) {
            snap_.state = snap_.installedLocally ? OfflineMapsState::Installed : OfflineMapsState::NotInstalled;
            snap_.statusMessage = "已取消离线地图校验";
            snap_.errorMessage.clear();
        } else {
            snap_.state = OfflineMapsState::Error;
            snap_.statusMessage = "SHA-256 校验失败";
            snap_.errorMessage = err;
        }
        busy_.store(false, std::memory_order_release);
        return;
    }

    if (!expectedSha.empty() && toUpperAscii(actualSha) != toUpperAscii(expectedSha)) {
        std::filesystem::remove(zipDest, ec);
        std::lock_guard<std::mutex> lock(mu_);
        refreshLocalStateLocked();
        snap_.state = OfflineMapsState::Error;
        snap_.statusMessage = "地图包 SHA-256 校验不匹配，已删除损坏文件";
        snap_.errorMessage = "expected " + expectedSha.substr(0, 16) + "... got " + actualSha.substr(0, 16) + "...";
        LOG_ERROR("maps") << "offline maps SHA-256 mismatch! expected=" << expectedSha << " actual=" << actualSha;
        busy_.store(false, std::memory_order_release);
        return;
    }

    // 3. Streaming Extraction directly into mapsDir with live per-file progress
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = OfflineMapsState::Extracting;
        snap_.extractedFiles = 0;
        if (expectedFiles > 0) snap_.totalFiles = expectedFiles;
        snap_.statusMessage = "校验通过，正在解压安装瓦片至 maps/ 目录...";
    }
    std::uint64_t finalFileCount = expectedFiles;
    const bool extOk = extractMapsPackStreaming(
        zipDest,
        mapsDir,
        pythonExe,
        cancelFlag_,
        [&](std::uint64_t done, std::uint64_t total) {
            finalFileCount = total;
            std::lock_guard<std::mutex> lock(mu_);
            snap_.extractedFiles = done;
            if (total > 0) snap_.totalFiles = total;
        },
        &err);

    // Always delete temporary 2.27 GiB ZIP after extraction attempt to reclaim disk space.
    std::filesystem::remove(zipDest, ec);
    std::filesystem::remove(dlDir, ec);

    if (!extOk) {
        std::lock_guard<std::mutex> lock(mu_);
        refreshLocalStateLocked();
        if (cancelFlag_.load(std::memory_order_relaxed)) {
            snap_.state = snap_.installedLocally ? OfflineMapsState::Installed : OfflineMapsState::NotInstalled;
            snap_.statusMessage = "已取消离线地图解压（已写入瓦片保留在 maps/）";
            snap_.errorMessage.clear();
        } else {
            snap_.state = OfflineMapsState::Error;
            snap_.statusMessage = "解压离线地图包失败";
            snap_.errorMessage = err;
            LOG_ERROR("maps") << "offline maps extraction failed: " << err;
        }
        busy_.store(false, std::memory_order_release);
        return;
    }

    // 4. Write installation receipt marker into maps/.offline_maps_pack.json
    const std::string installedAt = utcNowIso8601();
    const auto marker = mapsDir / ".offline_maps_pack.json";
    {
        std::ofstream mf(marker, std::ios::binary | std::ios::trunc);
        if (mf) {
            mf << "{\n"
               << "  \"sha256\": \"" << jsonEscape(toUpperAscii(actualSha)) << "\",\n"
               << "  \"bytes\": " << expectedBytes << ",\n"
               << "  \"fileCount\": " << finalFileCount << ",\n"
               << "  \"installedAtUtc\": \"" << jsonEscape(installedAt) << "\",\n"
               << "  \"url\": \"" << jsonEscape(packUrl) << "\"\n"
               << "}\n";
        }
    }

    {
        std::lock_guard<std::mutex> lock(mu_);
        refreshLocalStateLocked();
        snap_.state = OfflineMapsState::Installed;
        snap_.errorMessage.clear();
        char okBuf[160];
        std::snprintf(okBuf, sizeof okBuf, "离线高清地图包安装完成（共 %llu 个瓦片，已自动清理临时压缩包）",
                      static_cast<unsigned long long>(finalFileCount));
        snap_.statusMessage = okBuf;
    }
    LOG_INFO("maps") << "offline maps pack installed cleanly into " << mapsDir.string()
                     << " (" << finalFileCount << " files, sha256=" << actualSha.substr(0, 16) << "...)";
    busy_.store(false, std::memory_order_release);
}

} // namespace fsim::app
