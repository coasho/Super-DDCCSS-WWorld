#include "applications/viewer/ScenarioPackage.h"

#include "applications/viewer/ViewerControlServer.h"
#include "foundation/core/Json.h"
#include "foundation/core/Log.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <sstream>
#include <string_view>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#endif

namespace fsim::app {

namespace {

constexpr std::size_t kMaxPackageFiles = 512u;
constexpr std::uint64_t kMaxPackageTotalBytes = 64ull * 1024ull * 1024ull;
constexpr std::size_t kMaxZipEntries = 1024u;
constexpr std::uint64_t kMaxZipUncompressedBytes = 128ull * 1024ull * 1024ull;
constexpr std::uint64_t kMaxStandalonePyBytes = 4ull * 1024ull * 1024ull;
constexpr std::uint16_t kZipUtf8Flag = 0x0800u;

std::string toLowerAscii(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

#ifdef _WIN32
std::string wideToUtf8(const std::wstring& ws) {
    if (ws.empty()) return {};
    const int needed = ::WideCharToMultiByte(CP_UTF8, 0, ws.data(), static_cast<int>(ws.size()),
                                             nullptr, 0, nullptr, nullptr);
    if (needed <= 0) return {};
    std::string out(static_cast<std::size_t>(needed), '\0');
    ::WideCharToMultiByte(CP_UTF8, 0, ws.data(), static_cast<int>(ws.size()),
                          out.data(), needed, nullptr, nullptr);
    return out;
}

std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return {};
    const int needed = ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    if (needed <= 0) return {};
    std::wstring out(static_cast<std::size_t>(needed), L'\0');
    ::MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), out.data(), needed);
    return out;
}
#endif

std::string pathToUtf8(const std::filesystem::path& p) {
#ifdef _WIN32
    return wideToUtf8(p.wstring());
#else
    return p.string();
#endif
}

std::filesystem::path utf8ToPath(const std::string& s) {
#ifdef _WIN32
    return std::filesystem::path(utf8ToWide(s));
#else
    return std::filesystem::path(s);
#endif
}

std::string utcIsoNow() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm utc{};
#ifdef _WIN32
    gmtime_s(&utc, &tt);
#else
    gmtime_r(&tt, &utc);
#endif
    char buf[32]{};
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
                  utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday,
                  utc.tm_hour, utc.tm_min, utc.tm_sec);
    return buf;
}

std::string makeTempToken() {
    static std::atomic<std::uint64_t> counter{1u};
    const auto ticks = static_cast<std::uint64_t>(
        std::chrono::steady_clock::now().time_since_epoch().count());
    const std::uint64_t seq = counter.fetch_add(1u, std::memory_order_relaxed);
    char buf[64]{};
    std::snprintf(buf, sizeof(buf), "%llu_%llu",
                  static_cast<unsigned long long>(ticks),
                  static_cast<unsigned long long>(seq));
    return buf;
}

struct ScopedTempDir {
    std::filesystem::path path;
    ~ScopedTempDir() {
        if (!path.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(path, ec);
        }
    }
};

std::filesystem::path createTempDir(const std::string& prefix, std::string& outError) {
    std::error_code ec;
    std::filesystem::path base = std::filesystem::temp_directory_path(ec);
    if (ec || base.empty()) {
        base = std::filesystem::current_path(ec);
    }
    const std::filesystem::path dir = base / (prefix + "_" + makeTempToken());
    std::filesystem::create_directories(dir, ec);
    if (ec) {
        outError = "无法创建临时目录：" + ec.message();
        return {};
    }
    return dir;
}

bool readBinaryFile(const std::filesystem::path& p, std::string& out) {
    std::ifstream in(p, std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return !in.bad();
}

bool writeBinaryFileAtomic(const std::filesystem::path& target, const std::string& bytes, std::string& outError) {
    std::error_code ec;
    if (target.has_parent_path()) {
        std::filesystem::create_directories(target.parent_path(), ec);
        if (ec) {
            outError = "创建目录失败：" + ec.message();
            return false;
        }
    }
    const std::filesystem::path tmp = target.parent_path() / (target.filename().wstring() + L".fsim_tmp");
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) {
            outError = "无法写入文件：" + pathToUtf8(target);
            return false;
        }
        if (!bytes.empty()) {
            out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        }
        out.flush();
        if (!out.good()) {
            outError = "写入文件失败：" + pathToUtf8(target);
            std::filesystem::remove(tmp, ec);
            return false;
        }
    }
    std::filesystem::remove(target, ec);
    ec.clear();
    std::filesystem::rename(tmp, target, ec);
    if (ec) {
        std::filesystem::copy_file(tmp, target, std::filesystem::copy_options::overwrite_existing, ec);
        std::error_code rmEc;
        std::filesystem::remove(tmp, rmEc);
        if (ec) {
            outError = "保存目标文件失败：" + ec.message();
            return false;
        }
    }
    return true;
}

// IEEE 802.3 CRC-32 for standard ZIP entries
std::uint32_t crc32Compute(const std::uint8_t* data, std::size_t size) noexcept {
    static const std::array<std::uint32_t, 256> kTable = []() {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t i = 0; i < 256u; ++i) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1u)) : (c >> 1u);
            }
            t[i] = c;
        }
        return t;
    }();
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < size; ++i) {
        crc = kTable[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8u);
    }
    return crc ^ 0xFFFFFFFFu;
}

void writeU16Le(std::ostream& os, std::uint16_t v) {
    const char b[2] = {static_cast<char>(v & 0xFFu), static_cast<char>((v >> 8u) & 0xFFu)};
    os.write(b, 2);
}

void writeU32Le(std::ostream& os, std::uint32_t v) {
    const char b[4] = {
        static_cast<char>(v & 0xFFu),
        static_cast<char>((v >> 8u) & 0xFFu),
        static_cast<char>((v >> 16u) & 0xFFu),
        static_cast<char>((v >> 24u) & 0xFFu),
    };
    os.write(b, 4);
}

std::uint16_t readU16Le(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8u);
}

std::uint32_t readU32Le(const std::uint8_t* p) noexcept {
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8u) |
           (static_cast<std::uint32_t>(p[2]) << 16u) |
           (static_cast<std::uint32_t>(p[3]) << 24u);
}

/// Validate a ZIP entry name against Zip-Slip traversal, absolute paths, drive letters, and NUL bytes.
bool isSafeArchiveEntryPath(const std::string& rawName, std::string& normalizedPosixOut) {
    normalizedPosixOut.clear();
    if (rawName.empty() || rawName.size() > 512u) return false;
    std::string norm = rawName;
    for (char& c : norm) {
        if (c == '\0' || static_cast<unsigned char>(c) < 0x20u) return false;
        if (c == '\\') c = '/';
    }
    if (norm.front() == '/' || norm.find(':') != std::string::npos) return false;

    std::vector<std::string> segments;
    std::size_t pos = 0;
    while (pos <= norm.size()) {
        const std::size_t slash = norm.find('/', pos);
        const std::string seg = (slash == std::string::npos) ? norm.substr(pos) : norm.substr(pos, slash - pos);
        if (!seg.empty()) {
            if (seg == "." || seg == "..") return false;
            segments.push_back(seg);
        }
        if (slash == std::string::npos) break;
        pos = slash + 1u;
    }
    if (segments.empty()) return false;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        if (i > 0) normalizedPosixOut.push_back('/');
        normalizedPosixOut += segments[i];
    }
    return true;
}

#ifdef _WIN32
bool runHiddenProcess(const std::wstring& cmdLine, DWORD timeoutMs, DWORD* exitCodeOut, std::string* error) {
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW;
    si.wShowWindow = SW_HIDE;
    PROCESS_INFORMATION pi{};
    std::wstring mutableCmd = cmdLine;
    if (!::CreateProcessW(nullptr, mutableCmd.data(), nullptr, nullptr, FALSE,
                          CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) {
        if (error) *error = "CreateProcessW failed (" + std::to_string(::GetLastError()) + ")";
        return false;
    }
    const DWORD waitRes = ::WaitForSingleObject(pi.hProcess, timeoutMs);
    DWORD code = 1u;
    if (waitRes == WAIT_OBJECT_0) {
        ::GetExitCodeProcess(pi.hProcess, &code);
    } else {
        ::TerminateProcess(pi.hProcess, 1u);
        if (error) *error = "archive helper timed out";
    }
    ::CloseHandle(pi.hThread);
    ::CloseHandle(pi.hProcess);
    if (exitCodeOut) *exitCodeOut = code;
    return waitRes == WAIT_OBJECT_0 && code == 0u;
}

std::string quotePsSingle(const std::string& s) {
    std::string out = "'";
    for (char c : s) {
        if (c == '\'') out += "''";
        else out.push_back(c);
    }
    out.push_back('\'');
    return out;
}

bool packDirToZipWithPython(const std::filesystem::path& pythonExe,
                            const std::filesystem::path& sourceDir,
                            const std::filesystem::path& outZip) {
    std::error_code ec;
    if (pythonExe.empty() || !std::filesystem::is_regular_file(pythonExe, ec)) return false;
    const auto helper = sourceDir.parent_path() / ("_fsim_pack_" + makeTempToken() + ".py");
    {
        std::ofstream f(helper, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f << "import sys, zipfile\n"
             "from pathlib import Path\n"
             "src = Path(sys.argv[1]).resolve()\n"
             "out = Path(sys.argv[2]).resolve()\n"
             "with zipfile.ZipFile(out, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:\n"
             "    for p in sorted(src.rglob('*')):\n"
             "        if p.is_file() and not p.is_symlink():\n"
             "            zf.write(p, p.relative_to(src).as_posix())\n";
    }
    const std::wstring cmd =
        L"\"" + pythonExe.wstring() + L"\" \"" + helper.wstring() + L"\" \"" +
        sourceDir.wstring() + L"\" \"" + outZip.wstring() + L"\"";
    DWORD code = 1u;
    const bool ok = runHiddenProcess(cmd, 60000u, &code, nullptr);
    std::filesystem::remove(helper, ec);
    return ok && std::filesystem::is_regular_file(outZip, ec);
}

bool extractZipSafelyWithPython(const std::filesystem::path& pythonExe,
                                const std::filesystem::path& zipPath,
                                const std::filesystem::path& destDir,
                                std::string& outError) {
    std::error_code ec;
    if (pythonExe.empty() || !std::filesystem::is_regular_file(pythonExe, ec)) return false;
    const auto helper = destDir.parent_path() / ("_fsim_unpack_" + makeTempToken() + ".py");
    {
        std::ofstream f(helper, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        f << "import stat, sys, zipfile\n"
             "from pathlib import Path\n"
             "zf_path = Path(sys.argv[1]).resolve()\n"
             "out_dir = Path(sys.argv[2]).resolve()\n"
             "max_entries = 1024\n"
             "max_bytes = 128 * 1024 * 1024\n"
             "with zipfile.ZipFile(zf_path, 'r') as zf:\n"
             "    infos = zf.infolist()\n"
             "    if len(infos) > max_entries:\n"
             "        raise RuntimeError('too many archive entries')\n"
             "    total = 0\n"
             "    for info in infos:\n"
             "        name = info.filename.replace('\\\\', '/')\n"
             "        if not name or name.startswith('/') or ':' in name:\n"
             "            raise RuntimeError(f'unsafe zip entry: {name}')\n"
             "        if '..' in Path(name).parts:\n"
             "            raise RuntimeError(f'zip-slip blocked: {name}')\n"
             "        mode = (info.external_attr >> 16) & 0xFFFF\n"
             "        if stat.S_ISLNK(mode):\n"
             "            raise RuntimeError(f'symlink entry blocked: {name}')\n"
             "        total += max(0, int(info.file_size))\n"
             "        if total > max_bytes:\n"
             "            raise RuntimeError('archive exceeds size limit')\n"
             "        target = (out_dir / name).resolve()\n"
             "        if target != out_dir and out_dir not in target.parents:\n"
             "            raise RuntimeError(f'zip-slip blocked: {name}')\n"
             "    written = 0\n"
             "    for info in infos:\n"
             "        name = info.filename.replace('\\\\', '/')\n"
             "        if name.endswith('/'):\n"
             "            (out_dir / name).mkdir(parents=True, exist_ok=True)\n"
             "            continue\n"
             "        target = (out_dir / name).resolve()\n"
             "        target.parent.mkdir(parents=True, exist_ok=True)\n"
             "        with zf.open(info, 'r') as src, open(target, 'wb') as dst:\n"
             "            while True:\n"
             "                chunk = src.read(65536)\n"
             "                if not chunk:\n"
             "                    break\n"
             "                written += len(chunk)\n"
             "                if written > max_bytes:\n"
             "                    raise RuntimeError('archive decompressed size exceeds limit')\n"
             "                dst.write(chunk)\n";
    }
    const std::wstring cmd =
        L"\"" + pythonExe.wstring() + L"\" \"" + helper.wstring() + L"\" \"" +
        zipPath.wstring() + L"\" \"" + destDir.wstring() + L"\"";
    DWORD code = 1u;
    std::string procErr;
    const bool ok = runHiddenProcess(cmd, 60000u, &code, &procErr);
    std::filesystem::remove(helper, ec);
    if (!ok) {
        outError = procErr.empty() ? "归档解压校验失败（可能损坏或包含非法路径）" : procErr;
    }
    return ok;
}

bool extractZipSafelyWithPowerShell(const std::filesystem::path& zipPath,
                                    const std::filesystem::path& destDir,
                                    std::string& outError) {
    std::error_code ec;
    const auto helper = destDir.parent_path() / ("_fsim_unpack_" + makeTempToken() + ".ps1");
    {
        std::ofstream f(helper, std::ios::binary | std::ios::trunc);
        if (!f) {
            outError = "无法写入 PowerShell 解压脚本";
            return false;
        }
        f << "\xEF\xBB\xBF"
          << "$ErrorActionPreference = 'Stop'\n"
          << "Add-Type -AssemblyName System.IO.Compression.FileSystem\n"
          << "$zipPath = " << quotePsSingle(pathToUtf8(zipPath)) << "\n"
          << "$dest = [System.IO.Path]::GetFullPath(" << quotePsSingle(pathToUtf8(destDir)) << ")\n"
          << "$destPrefix = $dest.TrimEnd('\\','/') + [System.IO.Path]::DirectorySeparatorChar\n"
          << "$zf = [System.IO.Compression.ZipFile]::OpenRead($zipPath)\n"
          << "try {\n"
          << "  if ($zf.Entries.Count -gt 1024) { throw 'too many entries' }\n"
          << "  [int64]$total = 0\n"
          << "  foreach ($e in $zf.Entries) {\n"
          << "    $raw = $e.FullName -replace '\\\\','/'\n"
          << "    if ([string]::IsNullOrEmpty($raw) -or $raw.StartsWith('/') -or $raw.Contains(':') -or $raw.Contains('..')) { throw ('unsafe zip path: ' + $e.FullName) }\n"
          << "    $full = [System.IO.Path]::GetFullPath((Join-Path $dest $e.FullName))\n"
          << "    if (-not ($full.Equals($dest, [System.StringComparison]::OrdinalIgnoreCase) -or $full.StartsWith($destPrefix, [System.StringComparison]::OrdinalIgnoreCase))) { throw ('zip-slip blocked: ' + $e.FullName) }\n"
          << "    $total += $e.Length\n"
          << "    if ($total -gt 134217728) { throw 'archive too large' }\n"
          << "  }\n"
          << "  foreach ($e in $zf.Entries) {\n"
          << "    $full = [System.IO.Path]::GetFullPath((Join-Path $dest $e.FullName))\n"
          << "    if ($e.FullName.EndsWith('/') -or $e.FullName.EndsWith('\\\\')) { New-Item -ItemType Directory -Path $full -Force | Out-Null; continue }\n"
          << "    $parent = Split-Path -Parent $full\n"
          << "    if ($parent) { New-Item -ItemType Directory -Path $parent -Force | Out-Null }\n"
          << "    [System.IO.Compression.ZipFileExtensions]::ExtractToFile($e, $full, $true)\n"
          << "  }\n"
          << "} finally { $zf.Dispose() }\n";
    }
    const std::wstring cmd =
        L"powershell.exe -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File \"" + helper.wstring() + L"\"";
    DWORD code = 1u;
    std::string procErr;
    const bool ok = runHiddenProcess(cmd, 60000u, &code, &procErr);
    std::filesystem::remove(helper, ec);
    if (!ok) {
        outError = procErr.empty() ? "归档解压校验失败（可能损坏或包含非法路径）" : procErr;
    }
    return ok;
}
#endif

bool hasZipHeaderSignature(const std::filesystem::path& zipPath) {
    std::ifstream in(zipPath, std::ios::binary);
    if (!in) return false;
    char sig[4]{};
    in.read(sig, 4);
    if (in.gcount() < 4) return false;
    return sig[0] == 'P' && sig[1] == 'K' &&
           ((sig[2] == 0x03 && sig[3] == 0x04) ||
            (sig[2] == 0x05 && sig[3] == 0x06) ||
            (sig[2] == 0x07 && sig[3] == 0x08));
}

bool parsePackageManifest(const std::filesystem::path& manifestPath, ScenarioPackageManifest& out) {
    std::string text;
    if (!readBinaryFile(manifestPath, text) || text.empty()) return false;
    try {
        const core::Json doc = core::Json::parse(text, "fsim_scenario_package.json");
        if (!doc.isObject()) return false;
        out.schemaVersion = static_cast<int>(doc.number("schemaVersion", 1.0));
        out.format = doc.string("format", "fsim.scenario.package.v1");
        out.scenarioId = doc.string("scenarioId", "");
        out.title = doc.string("title", "");
        out.entryFile = doc.string("entryFile", "main.py");
        out.exportedAtUtc = doc.string("exportedAtUtc", "");
        out.appVersion = doc.string("appVersion", "");
        return true;
    } catch (...) {
        return false;
    }
}

/// Resolve the scenario project content root inside a staging or dropped directory.
bool resolveContentRoot(const std::filesystem::path& rootDir,
                        const std::string& fallbackSlugHint,
                        std::filesystem::path& contentRootOut,
                        std::string& preferredIdOut,
                        std::string& manifestTitleOut,
                        std::string& outError) {
    std::error_code ec;
    auto inspectCandidate = [&](const std::filesystem::path& candDir, const std::string& dirNameHint) -> bool {
        const std::filesystem::path manifestPath = candDir / "fsim_scenario_package.json";
        const std::filesystem::path filesDir = candDir / "files";
        if (std::filesystem::is_regular_file(manifestPath, ec) && std::filesystem::is_directory(filesDir, ec)) {
            ScenarioPackageManifest mf{};
            if (parsePackageManifest(manifestPath, mf)) {
                if (!ViewerControlServer::resolveEntryScript(filesDir).empty()) {
                    contentRootOut = filesDir;
                    preferredIdOut = !mf.scenarioId.empty() ? mf.scenarioId : dirNameHint;
                    manifestTitleOut = mf.title;
                    return true;
                }
            }
        }
        if (!ViewerControlServer::resolveEntryScript(candDir).empty()) {
            contentRootOut = candDir;
            preferredIdOut = dirNameHint;
            manifestTitleOut.clear();
            return true;
        }
        return false;
    };

    if (inspectCandidate(rootDir, fallbackSlugHint)) {
        return true;
    }

    // Unwrap a single top-level directory (e.g. Explorer "Compress to ZIP" of scenarios/<id>/).
    std::vector<std::filesystem::path> topDirs;
    for (const auto& ent : std::filesystem::directory_iterator(rootDir, ec)) {
        if (ent.is_symlink(ec)) continue;
        const std::string name = pathToUtf8(ent.path().filename());
        if (name.empty() || name.front() == '.' || name == "__MACOSX" || name == "__pycache__") continue;
        if (ent.is_directory(ec)) {
            topDirs.push_back(ent.path());
        }
    }
    if (topDirs.size() == 1u) {
        const std::string innerHint = pathToUtf8(topDirs.front().filename());
        if (inspectCandidate(topDirs.front(), innerHint)) {
            return true;
        }
    }

    outError = "场景包缺少入口脚本（main.py 或 scenario.py）";
    return false;
}

/// Copy all validated project files from `contentRoot` into a new unique directory under `scenariosDir`.
bool installValidatedProjectDir(const std::filesystem::path& contentRoot,
                                const std::filesystem::path& scenariosDir,
                                const std::string& preferredIdRaw,
                                const std::string& manifestTitle,
                                ScenarioImportResult& outResult,
                                std::string& outError) {
    std::error_code ec;
    const std::filesystem::path entryScript = ViewerControlServer::resolveEntryScript(contentRoot);
    if (entryScript.empty()) {
        outError = "场景缺少入口脚本（main.py 或 scenario.py）";
        return false;
    }

    const std::vector<std::string> files = ViewerControlServer::listProjectFiles(contentRoot);
    if (files.empty()) {
        outError = "场景中未找到可导入的项目文件";
        return false;
    }
    if (files.size() > kMaxPackageFiles) {
        outError = "场景文件数量超过上限（最多 512 个文件）";
        return false;
    }

    std::uint64_t totalBytes = 0u;
    for (const std::string& rel : files) {
        std::string normRel;
        if (!ViewerControlServer::isSafeProjectRelativePath(rel, normRel)) {
            outError = "包含非法项目路径：" + rel;
            return false;
        }
        const std::filesystem::path srcFile = contentRoot / utf8ToPath(normRel);
        if (std::filesystem::is_symlink(srcFile, ec) || !std::filesystem::is_regular_file(srcFile, ec)) {
            outError = "非法或缺失的项目文件：" + normRel;
            return false;
        }
        totalBytes += std::filesystem::file_size(srcFile, ec);
        if (totalBytes > kMaxPackageTotalBytes) {
            outError = "场景总大小超过上限（64 MB）";
            return false;
        }
    }

    std::filesystem::create_directories(scenariosDir, ec);
    if (ec) {
        outError = "无法创建 scenarios 目录：" + ec.message();
        return false;
    }

    const std::string cleanPreferred = sanitizeScenarioIdSlug(preferredIdRaw, "imported_scenario");
    bool renamed = false;
    const std::string finalId = allocateUniqueScenarioId(scenariosDir, cleanPreferred, &renamed);
    if (!ViewerControlServer::isValidScenarioId(finalId)) {
        outError = "无法生成合法的场景 ID";
        return false;
    }

    // Stage inside scenariosDir with a hidden temp prefix so final rename is atomic on the same volume.
    ScopedTempDir installStage{scenariosDir / (".fsim_import_stage_" + makeTempToken())};
    std::filesystem::create_directories(installStage.path, ec);
    if (ec) {
        outError = "无法创建导入暂存目录：" + ec.message();
        return false;
    }

    for (const std::string& rel : files) {
        std::string normRel;
        if (!ViewerControlServer::isSafeProjectRelativePath(rel, normRel)) continue;
        const std::filesystem::path srcFile = contentRoot / utf8ToPath(normRel);
        const std::filesystem::path dstFile = installStage.path / utf8ToPath(normRel);
        if (dstFile.has_parent_path()) {
            std::filesystem::create_directories(dstFile.parent_path(), ec);
            if (ec) {
                outError = "创建子目录失败：" + ec.message();
                return false;
            }
        }
        std::filesystem::copy_file(srcFile, dstFile, std::filesystem::copy_options::overwrite_existing, ec);
        if (ec) {
            outError = "复制文件失败（" + normRel + "）：" + ec.message();
            return false;
        }
    }
    std::filesystem::create_directories(installStage.path / "runs", ec);

    const std::filesystem::path finalDir = scenariosDir / finalId;
    ec.clear();
    std::filesystem::rename(installStage.path, finalDir, ec);
    if (ec) {
        outError = "安装场景目录失败：" + ec.message();
        return false;
    }
    installStage.path.clear(); // ownership transferred to finalDir

    const std::string entryName = pathToUtf8(entryScript.filename());
    std::string entrySource;
    (void)readBinaryFile(finalDir / utf8ToPath(entryName), entrySource);
    LiveScenarioSnapshot meta{};
    (void)ViewerControlServer::parseScenarioMetaFromSource(entrySource, finalId, meta);

    outResult.scenarioId = finalId;
    outResult.originalScenarioId = cleanPreferred;
    outResult.title = !meta.title.empty() ? meta.title : (!manifestTitle.empty() ? manifestTitle : finalId);
    outResult.entryFile = entryName;
    outResult.installedDir = finalDir;
    outResult.fileCount = files.size();
    outResult.renamedForCollision = renamed;
    return true;
}

} // namespace

std::string sanitizeScenarioIdSlug(const std::string& raw, const std::string& fallback) {
    std::string slug;
    slug.reserve(48u);
    bool lastSep = true;
    for (char rawCh : raw) {
        const auto ch = static_cast<unsigned char>(rawCh);
        if ((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9')) {
            slug.push_back(static_cast<char>(ch));
            lastSep = false;
        } else if (ch >= 'A' && ch <= 'Z') {
            slug.push_back(static_cast<char>(ch - 'A' + 'a'));
            lastSep = false;
        } else if (ch == '_' || ch == '-' || ch == ' ' || ch == '.') {
            if (!lastSep && !slug.empty()) {
                slug.push_back(ch == '-' ? '-' : '_');
                lastSep = true;
            }
        }
        if (slug.size() >= 48u) break;
    }
    while (!slug.empty() && (slug.back() == '_' || slug.back() == '-')) {
        slug.pop_back();
    }
    if (slug.empty() || !std::isalnum(static_cast<unsigned char>(slug.front()))) {
        slug = fallback;
    }
    if (slug.size() > 48u) {
        slug.resize(48u);
        while (!slug.empty() && (slug.back() == '_' || slug.back() == '-')) slug.pop_back();
    }
    if (!ViewerControlServer::isValidScenarioId(slug)) {
        return "imported_scenario";
    }
    return slug;
}

std::string allocateUniqueScenarioId(const std::filesystem::path& scenariosDir,
                                     const std::string& preferredId,
                                     bool* renamedOut) {
    const std::string base = sanitizeScenarioIdSlug(preferredId, "imported_scenario");
    std::error_code ec;
    if (!std::filesystem::exists(scenariosDir / base, ec)) {
        if (renamedOut) *renamedOut = false;
        return base;
    }
    for (int suffix = 2; suffix < 10000; ++suffix) {
        const std::string cand = base + "_" + std::to_string(suffix);
        if (ViewerControlServer::isValidScenarioId(cand) &&
            !std::filesystem::exists(scenariosDir / cand, ec)) {
            if (renamedOut) *renamedOut = true;
            return cand;
        }
    }
    if (renamedOut) *renamedOut = true;
    return base + "_" + makeTempToken().substr(0, 8);
}

bool isSupportedScenarioImportPath(const std::filesystem::path& path) noexcept {
    std::error_code ec;
    if (path.empty() || !std::filesystem::exists(path, ec)) return false;
    if (std::filesystem::is_directory(path, ec)) return true;
    if (!std::filesystem::is_regular_file(path, ec)) return false;
    const std::string ext = toLowerAscii(pathToUtf8(path.extension()));
    return ext == ".fsimscene" || ext == ".zip" || ext == ".py";
}

bool writeUncompressedZipFromDir(const std::filesystem::path& sourceDir,
                                 const std::filesystem::path& outZipPath,
                                 std::string& outError) {
    struct Entry {
        std::string name;
        std::uint32_t crc = 0u;
        std::uint32_t size = 0u;
        std::uint32_t offset = 0u;
    };

    std::error_code ec;
    std::vector<std::filesystem::path> files;
    for (const auto& ent : std::filesystem::recursive_directory_iterator(sourceDir, ec)) {
        if (ec) break;
        if (ent.is_symlink(ec) || !ent.is_regular_file(ec)) continue;
        files.push_back(ent.path());
    }
    std::sort(files.begin(), files.end());

    if (outZipPath.has_parent_path()) {
        std::filesystem::create_directories(outZipPath.parent_path(), ec);
    }
    std::ofstream out(outZipPath, std::ios::binary | std::ios::trunc);
    if (!out) {
        outError = "无法创建输出场景包文件：" + pathToUtf8(outZipPath);
        return false;
    }

    std::vector<Entry> entries;
    entries.reserve(files.size());
    for (const auto& fp : files) {
        const std::filesystem::path relPath = std::filesystem::relative(fp, sourceDir, ec);
        if (ec) continue;
        std::string relUtf8 = pathToUtf8(relPath);
        std::replace(relUtf8.begin(), relUtf8.end(), '\\', '/');
        std::string safeRel;
        if (!isSafeArchiveEntryPath(relUtf8, safeRel)) continue;

        std::string data;
        if (!readBinaryFile(fp, data)) {
            outError = "读取待打包文件失败：" + safeRel;
            return false;
        }
        if (data.size() > 0xFFFFFFFFu) {
            outError = "单个文件超过 ZIP 大小限制：" + safeRel;
            return false;
        }
        Entry e{};
        e.name = safeRel;
        e.size = static_cast<std::uint32_t>(data.size());
        e.crc = crc32Compute(reinterpret_cast<const std::uint8_t*>(data.data()), data.size());
        e.offset = static_cast<std::uint32_t>(out.tellp());

        writeU32Le(out, 0x04034B50u); // Local file header signature
        writeU16Le(out, 20u);         // Version needed (2.0)
        writeU16Le(out, kZipUtf8Flag);
        writeU16Le(out, 0u);          // Method = STORE
        writeU16Le(out, 0u);          // Mod time
        writeU16Le(out, 0u);          // Mod date
        writeU32Le(out, e.crc);
        writeU32Le(out, e.size);
        writeU32Le(out, e.size);
        writeU16Le(out, static_cast<std::uint16_t>(e.name.size()));
        writeU16Le(out, 0u);          // Extra length
        out.write(e.name.data(), static_cast<std::streamsize>(e.name.size()));
        if (!data.empty()) {
            out.write(data.data(), static_cast<std::streamsize>(data.size()));
        }
        entries.push_back(std::move(e));
    }

    const std::uint32_t cdOffset = static_cast<std::uint32_t>(out.tellp());
    for (const auto& e : entries) {
        writeU32Le(out, 0x02014B50u); // Central directory header signature
        writeU16Le(out, 20u);         // Version made by
        writeU16Le(out, 20u);         // Version needed
        writeU16Le(out, kZipUtf8Flag);
        writeU16Le(out, 0u);          // STORE
        writeU16Le(out, 0u);
        writeU16Le(out, 0u);
        writeU32Le(out, e.crc);
        writeU32Le(out, e.size);
        writeU32Le(out, e.size);
        writeU16Le(out, static_cast<std::uint16_t>(e.name.size()));
        writeU16Le(out, 0u);          // Extra
        writeU16Le(out, 0u);          // Comment
        writeU16Le(out, 0u);          // Disk start
        writeU16Le(out, 0u);          // Internal attrs
        writeU32Le(out, 0u);          // External attrs
        writeU32Le(out, e.offset);
        out.write(e.name.data(), static_cast<std::streamsize>(e.name.size()));
    }
    const std::uint32_t cdSize = static_cast<std::uint32_t>(out.tellp()) - cdOffset;

    writeU32Le(out, 0x06054B50u); // End of central directory
    writeU16Le(out, 0u);
    writeU16Le(out, 0u);
    writeU16Le(out, static_cast<std::uint16_t>(entries.size()));
    writeU16Le(out, static_cast<std::uint16_t>(entries.size()));
    writeU32Le(out, cdSize);
    writeU32Le(out, cdOffset);
    writeU16Le(out, 0u);
    out.flush();
    if (!out.good()) {
        outError = "写入场景包时发生 I/O 错误";
        return false;
    }
    return true;
}

bool extractUncompressedZipSafely(const std::filesystem::path& zipPath,
                                  const std::filesystem::path& destDir,
                                  std::string& outError) {
    std::string raw;
    if (!readBinaryFile(zipPath, raw) || raw.size() < 22u) {
        outError = "无法读取场景包文件或文件过小";
        return false;
    }
    const auto* bytes = reinterpret_cast<const std::uint8_t*>(raw.data());
    const std::size_t len = raw.size();

    // Locate End of Central Directory (search backwards within max 64 KB comment window).
    const std::size_t minSearch = (len > 65557u) ? (len - 65557u) : 0u;
    std::size_t eocdPos = std::string::npos;
    for (std::size_t pos = len - 22u;; --pos) {
        if (readU32Le(bytes + pos) == 0x06054B50u) {
            const std::uint16_t commentLen = readU16Le(bytes + pos + 20u);
            if (pos + 22u + commentLen == len) {
                eocdPos = pos;
                break;
            }
        }
        if (pos == minSearch) break;
    }
    if (eocdPos == std::string::npos) {
        outError = "无效的 ZIP 归档目录结构";
        return false;
    }

    const std::uint16_t totalEntries = readU16Le(bytes + eocdPos + 10u);
    const std::uint32_t cdSize = readU32Le(bytes + eocdPos + 12u);
    const std::uint32_t cdOffset = readU32Le(bytes + eocdPos + 16u);
    if (totalEntries > kMaxZipEntries ||
        static_cast<std::uint64_t>(cdOffset) + static_cast<std::uint64_t>(cdSize) > len) {
        outError = "场景包条目超限或归档结构损坏";
        return false;
    }

    struct ParsedEntry {
        std::string safeRel;
        bool isDir = false;
        std::uint32_t crc = 0u;
        std::uint32_t size = 0u;
        std::uint32_t localOffset = 0u;
    };

    std::vector<ParsedEntry> parsed;
    parsed.reserve(totalEntries);
    std::size_t cursor = cdOffset;
    std::uint64_t totalUncompressed = 0u;
    for (std::uint16_t i = 0; i < totalEntries; ++i) {
        if (cursor + 46u > len || readU32Le(bytes + cursor) != 0x02014B50u) {
            outError = "归档中央目录损坏";
            return false;
        }
        const std::uint16_t method = readU16Le(bytes + cursor + 10u);
        const std::uint32_t crc = readU32Le(bytes + cursor + 16u);
        const std::uint32_t compSize = readU32Le(bytes + cursor + 20u);
        const std::uint32_t uncompSize = readU32Le(bytes + cursor + 24u);
        const std::uint16_t nameLen = readU16Le(bytes + cursor + 28u);
        const std::uint16_t extraLen = readU16Le(bytes + cursor + 30u);
        const std::uint16_t commentLen = readU16Le(bytes + cursor + 32u);
        const std::uint32_t extAttr = readU32Le(bytes + cursor + 38u);
        const std::uint32_t localOff = readU32Le(bytes + cursor + 42u);
        if (cursor + 46u + nameLen + extraLen + commentLen > len) {
            outError = "归档条目长度越界";
            return false;
        }
        const std::string rawName(reinterpret_cast<const char*>(bytes + cursor + 46u), nameLen);
        cursor += 46u + nameLen + extraLen + commentLen;

        // Reject Unix symlinks (S_IFLNK = 0120000).
        const std::uint16_t unixMode = static_cast<std::uint16_t>((extAttr >> 16u) & 0xFFFFu);
        if ((unixMode & 0xF000u) == 0xA000u) {
            outError = "场景包包含不允许的符号链接条目";
            return false;
        }

        const bool isDir = (!rawName.empty() && (rawName.back() == '/' || rawName.back() == '\\'));
        std::string safeRel;
        if (!isSafeArchiveEntryPath(rawName, safeRel)) {
            outError = "已拦截不安全的归档路径：" + rawName;
            return false;
        }
        if (method != 0u) {
            outError = "ARCHIVE_NEEDS_DEFLATE";
            return false;
        }
        if (compSize != uncompSize) {
            outError = "归档条目大小不一致";
            return false;
        }
        totalUncompressed += uncompSize;
        if (totalUncompressed > kMaxZipUncompressedBytes) {
            outError = "归档解压后总大小超过 128 MB 上限";
            return false;
        }
        parsed.push_back(ParsedEntry{std::move(safeRel), isDir, crc, uncompSize, localOff});
    }

    std::error_code ec;
    std::filesystem::create_directories(destDir, ec);
    for (const auto& pe : parsed) {
        const std::filesystem::path targetPath = destDir / utf8ToPath(pe.safeRel);
        if (pe.isDir) {
            std::filesystem::create_directories(targetPath, ec);
            continue;
        }
        if (static_cast<std::uint64_t>(pe.localOffset) + 30u > len ||
            readU32Le(bytes + pe.localOffset) != 0x04034B50u) {
            outError = "本地文件头损坏：" + pe.safeRel;
            return false;
        }
        const std::uint16_t lNameLen = readU16Le(bytes + pe.localOffset + 26u);
        const std::uint16_t lExtraLen = readU16Le(bytes + pe.localOffset + 28u);
        const std::uint64_t dataPos = static_cast<std::uint64_t>(pe.localOffset) + 30u + lNameLen + lExtraLen;
        if (dataPos + pe.size > len) {
            outError = "归档文件数据截断：" + pe.safeRel;
            return false;
        }
        const std::uint32_t actualCrc = crc32Compute(bytes + dataPos, pe.size);
        if (actualCrc != pe.crc) {
            outError = "归档 CRC32 校验失败：" + pe.safeRel;
            return false;
        }
        if (targetPath.has_parent_path()) {
            std::filesystem::create_directories(targetPath.parent_path(), ec);
        }
        std::ofstream out(targetPath, std::ios::binary | std::ios::trunc);
        if (!out) {
            outError = "无法解压写入文件：" + pe.safeRel;
            return false;
        }
        if (pe.size > 0u) {
            out.write(reinterpret_cast<const char*>(bytes + dataPos), static_cast<std::streamsize>(pe.size));
        }
        if (!out.good()) {
            outError = "解压写入失败：" + pe.safeRel;
            return false;
        }
    }
    return true;
}

bool exportScenarioPackage(const std::filesystem::path& scenariosDir,
                           const std::string& scenarioId,
                           const std::filesystem::path& outputPackagePath,
                           const std::filesystem::path& pythonExe,
                           const std::string& appVersion,
                           ScenarioExportResult& outResult,
                           std::string& outError) {
    outResult = ScenarioExportResult{};
    outError.clear();

    if (!ViewerControlServer::isValidScenarioId(scenarioId)) {
        outError = "非法场景 ID：" + scenarioId;
        return false;
    }
    if (outputPackagePath.empty()) {
        outError = "输出路径不能为空";
        return false;
    }

    std::error_code ec;
    const std::filesystem::path srcDir = scenariosDir / scenarioId;
    if (!std::filesystem::is_directory(srcDir, ec)) {
        outError = "场景目录不存在：" + scenarioId;
        return false;
    }
    const std::filesystem::path entryScript = ViewerControlServer::resolveEntryScript(srcDir);
    if (entryScript.empty()) {
        outError = "场景缺少入口脚本（main.py 或 scenario.py）";
        return false;
    }

    const std::vector<std::string> files = ViewerControlServer::listProjectFiles(srcDir);
    if (files.empty()) {
        outError = "场景目录中没有可导出的项目文件";
        return false;
    }
    if (files.size() > kMaxPackageFiles) {
        outError = "场景文件数量超过上限（最多 512 个）";
        return false;
    }

    std::uint64_t totalBytes = 0u;
    for (const std::string& rel : files) {
        std::string normRel;
        if (!ViewerControlServer::isSafeProjectRelativePath(rel, normRel)) continue;
        const std::filesystem::path fp = srcDir / utf8ToPath(normRel);
        if (std::filesystem::is_regular_file(fp, ec)) {
            totalBytes += std::filesystem::file_size(fp, ec);
        }
        if (totalBytes > kMaxPackageTotalBytes) {
            outError = "场景源文件总大小超过导出上限（64 MB）";
            return false;
        }
    }

    const std::string entryName = pathToUtf8(entryScript.filename());
    std::string entrySource;
    (void)readBinaryFile(entryScript, entrySource);
    LiveScenarioSnapshot meta{};
    (void)ViewerControlServer::parseScenarioMetaFromSource(entrySource, scenarioId, meta);
    const std::string displayTitle = !meta.title.empty() ? meta.title : scenarioId;

    ScopedTempDir stage{createTempDir("fsim_scen_export", outError)};
    if (stage.path.empty()) return false;

    const std::filesystem::path filesRoot = stage.path / "files";
    std::filesystem::create_directories(filesRoot, ec);
    if (ec) {
        outError = "创建导出暂存目录失败：" + ec.message();
        return false;
    }

    std::size_t copiedCount = 0u;
    for (const std::string& rel : files) {
        std::string normRel;
        if (!ViewerControlServer::isSafeProjectRelativePath(rel, normRel)) continue;
        const std::filesystem::path srcFile = srcDir / utf8ToPath(normRel);
        if (!std::filesystem::is_regular_file(srcFile, ec) || std::filesystem::is_symlink(srcFile, ec)) continue;
        const std::filesystem::path dstFile = filesRoot / utf8ToPath(normRel);
        if (dstFile.has_parent_path()) {
            std::filesystem::create_directories(dstFile.parent_path(), ec);
        }
        std::filesystem::copy_file(srcFile, dstFile, std::filesystem::copy_options::overwrite_existing, ec);
        if (ec) {
            outError = "暂存导出文件失败（" + normRel + "）：" + ec.message();
            return false;
        }
        ++copiedCount;
    }

    core::Json manifest;
    manifest.set("schemaVersion", 1);
    manifest.set("format", "fsim.scenario.package.v1");
    manifest.set("scenarioId", scenarioId);
    manifest.set("title", displayTitle);
    manifest.set("entryFile", entryName);
    manifest.set("exportedAtUtc", utcIsoNow());
    manifest.set("appVersion", appVersion.empty() ? std::string("unknown") : appVersion);
    if (!writeBinaryFileAtomic(stage.path / "fsim_scenario_package.json", manifest.dump() + "\n", outError)) {
        return false;
    }

    if (outputPackagePath.has_parent_path()) {
        std::filesystem::create_directories(outputPackagePath.parent_path(), ec);
    }
    const std::filesystem::path tmpZip =
        stage.path.parent_path() / ("_fsim_export_out_" + makeTempToken() + ".fsimscene");

    bool packed = false;
#ifdef _WIN32
    if (!pythonExe.empty()) {
        packed = packDirToZipWithPython(pythonExe, stage.path, tmpZip);
    }
#else
    (void)pythonExe;
#endif
    if (!packed) {
        if (!writeUncompressedZipFromDir(stage.path, tmpZip, outError)) {
            return false;
        }
    }

    std::filesystem::remove(outputPackagePath, ec);
    ec.clear();
    std::filesystem::rename(tmpZip, outputPackagePath, ec);
    if (ec) {
        ec.clear();
        std::filesystem::copy_file(tmpZip, outputPackagePath, std::filesystem::copy_options::overwrite_existing, ec);
        std::error_code rmEc;
        std::filesystem::remove(tmpZip, rmEc);
        if (ec) {
            outError = "写入目标场景包失败：" + ec.message();
            return false;
        }
    }

    outResult.packagePath = outputPackagePath;
    outResult.scenarioId = scenarioId;
    outResult.title = displayTitle;
    outResult.fileCount = copiedCount;
    outResult.packageBytes = std::filesystem::file_size(outputPackagePath, ec);
    LOG_INFO("scenario") << "Exported scenario package: id=" << scenarioId
                         << " files=" << copiedCount
                         << " bytes=" << outResult.packageBytes
                         << " path=" << pathToUtf8(outputPackagePath);
    return true;
}

bool importScenarioPackage(const std::filesystem::path& sourcePath,
                           const std::filesystem::path& scenariosDir,
                           const std::filesystem::path& pythonExe,
                           ScenarioImportResult& outResult,
                           std::string& outError) {
    outResult = ScenarioImportResult{};
    outError.clear();

    std::error_code ec;
    if (sourcePath.empty() || !std::filesystem::exists(sourcePath, ec)) {
        outError = "待导入的文件或目录不存在";
        return false;
    }
    if (std::filesystem::is_symlink(sourcePath, ec)) {
        outError = "不支持导入符号链接路径";
        return false;
    }

    // 1. Directory import (dropped scenario folder or extracted package folder)
    if (std::filesystem::is_directory(sourcePath, ec)) {
        std::filesystem::path contentRoot;
        std::string preferredId;
        std::string manifestTitle;
        const std::string dirHint = pathToUtf8(sourcePath.filename());
        if (!resolveContentRoot(sourcePath, dirHint, contentRoot, preferredId, manifestTitle, outError)) {
            return false;
        }
        return installValidatedProjectDir(contentRoot, scenariosDir, preferredId, manifestTitle, outResult, outError);
    }

    if (!std::filesystem::is_regular_file(sourcePath, ec)) {
        outError = "不支持的导入对象类型";
        return false;
    }

    const std::string ext = toLowerAscii(pathToUtf8(sourcePath.extension()));
    const std::string stemHint = pathToUtf8(sourcePath.stem());

    // 2. Standalone Python scenario script (.py)
    if (ext == ".py") {
        const std::uint64_t fsz = std::filesystem::file_size(sourcePath, ec);
        if (ec || fsz == 0u) {
            outError = "Python 场景脚本为空";
            return false;
        }
        if (fsz > kMaxStandalonePyBytes) {
            outError = "Python 场景脚本超过大小限制（4 MB）";
            return false;
        }
        std::string sourceBytes;
        if (!readBinaryFile(sourcePath, sourceBytes) || sourceBytes.find('\0') != std::string::npos) {
            outError = "无法读取有效的 UTF-8 Python 脚本";
            return false;
        }
        ScopedTempDir stage{createTempDir("fsim_py_import", outError)};
        if (stage.path.empty()) return false;
        if (!writeBinaryFileAtomic(stage.path / "main.py", sourceBytes, outError)) {
            return false;
        }
        return installValidatedProjectDir(stage.path, scenariosDir, stemHint, "", outResult, outError);
    }

    // 3. Packaged scenario archive (.fsimscene / .zip)
    if (ext == ".fsimscene" || ext == ".zip") {
        const std::uint64_t fsz = std::filesystem::file_size(sourcePath, ec);
        if (ec || fsz < 22u || fsz > kMaxPackageTotalBytes) {
            outError = "场景包文件大小异常（需为 22 B ~ 64 MB 的有效归档）";
            return false;
        }
        if (!hasZipHeaderSignature(sourcePath)) {
            outError = "文件不是有效的场景包压缩归档";
            return false;
        }

        ScopedTempDir stage{createTempDir("fsim_scen_import", outError)};
        if (stage.path.empty()) return false;

        bool extracted = false;
        std::string extractErr;
        // Fast pure-C++ STORE path first (works zero-dependency & instant for STORE archives).
        if (extractUncompressedZipSafely(sourcePath, stage.path, extractErr)) {
            extracted = true;
        } else if (extractErr != "ARCHIVE_NEEDS_DEFLATE") {
            // Hard security/integrity error (e.g. Zip-Slip, symlink, corrupt CRC) -> reject immediately!
            outError = extractErr;
            return false;
        } else {
            // Archive uses DEFLATE compression -> extract via bundled Python zipfile (or PowerShell fallback)
            // with strict Zip-Slip & symlink checks.
            extractErr.clear();
#ifdef _WIN32
            if (!pythonExe.empty() && std::filesystem::is_regular_file(pythonExe, ec)) {
                extracted = extractZipSafelyWithPython(pythonExe, sourcePath, stage.path, extractErr);
            }
            if (!extracted && extractErr.empty()) {
                extracted = extractZipSafelyWithPowerShell(sourcePath, stage.path, extractErr);
            }
#else
            (void)pythonExe;
            extractErr = "当前平台缺少 DEFLATE 解压器";
#endif
            if (!extracted) {
                outError = extractErr.empty() ? "场景包解压失败" : extractErr;
                return false;
            }
        }

        std::filesystem::path contentRoot;
        std::string preferredId;
        std::string manifestTitle;
        if (!resolveContentRoot(stage.path, stemHint, contentRoot, preferredId, manifestTitle, outError)) {
            return false;
        }
        return installValidatedProjectDir(contentRoot, scenariosDir, preferredId, manifestTitle, outResult, outError);
    }

    outError = "不支持的文件格式（仅支持 .fsimscene / .zip 场景包、场景文件夹或 .py 脚本）";
    return false;
}

bool browseExportScenarioPackagePath(void* ownerHwnd,
                                     const std::string& suggestedFileName,
                                     std::filesystem::path& outPath) {
    outPath.clear();
#ifdef _WIN32
    wchar_t fileBuf[2048] = {};
    if (!suggestedFileName.empty()) {
        std::string safeName = suggestedFileName;
        for (char& c : safeName) {
            if (c == '\\' || c == '/' || c == ':' || c == '*' || c == '?' ||
                c == '"' || c == '<' || c == '>' || c == '|') {
                c = '_';
            }
        }
        const std::wstring wName = utf8ToWide(safeName);
        const std::size_t n = std::min<std::size_t>(wName.size(), 2040u);
        std::copy_n(wName.data(), n, fileBuf);
        fileBuf[n] = L'\0';
    }

    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = ownerHwnd ? static_cast<HWND>(ownerHwnd) : ::GetActiveWindow();
    ofn.lpstrFilter = L"场景包 (*.fsimscene)\0*.fsimscene\0ZIP 压缩包 (*.zip)\0*.zip\0所有文件 (*.*)\0*.*\0\0";
    ofn.nFilterIndex = 1;
    ofn.lpstrFile = fileBuf;
    ofn.nMaxFile = static_cast<DWORD>(sizeof(fileBuf) / sizeof(fileBuf[0]));
    ofn.lpstrTitle = L"导出场景包";
    ofn.lpstrDefExt = L"fsimscene";
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (::GetSaveFileNameW(&ofn)) {
        outPath = std::filesystem::path(fileBuf);
        return !outPath.empty();
    }
    return false;
#else
    (void)ownerHwnd;
    (void)suggestedFileName;
    return false;
#endif
}

bool browseImportScenarioPackagePaths(void* ownerHwnd,
                                      std::vector<std::filesystem::path>& outPaths) {
    outPaths.clear();
#ifdef _WIN32
    std::vector<wchar_t> fileBuf(32768u, L'\0');
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = ownerHwnd ? static_cast<HWND>(ownerHwnd) : ::GetActiveWindow();
    ofn.lpstrFilter =
        L"场景包与脚本 (*.fsimscene;*.zip;*.py)\0*.fsimscene;*.zip;*.py\0"
        L"场景包 (*.fsimscene;*.zip)\0*.fsimscene;*.zip\0"
        L"Python 场景脚本 (*.py)\0*.py\0"
        L"所有文件 (*.*)\0*.*\0\0";
    ofn.nFilterIndex = 1;
    ofn.lpstrFile = fileBuf.data();
    ofn.nMaxFile = static_cast<DWORD>(fileBuf.size());
    ofn.lpstrTitle = L"导入场景包或脚本";
    ofn.Flags = OFN_ALLOWMULTISELECT | OFN_EXPLORER | OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (!::GetOpenFileNameW(&ofn)) {
        return false;
    }

    const wchar_t* first = fileBuf.data();
    if (!first || *first == L'\0') return false;
    const std::size_t firstLen = std::wcslen(first);
    const wchar_t* next = first + firstLen + 1u;
    if (*next == L'\0') {
        outPaths.emplace_back(std::filesystem::path(first));
    } else {
        const std::filesystem::path dir(first);
        while (*next != L'\0') {
            const std::size_t itemLen = std::wcslen(next);
            outPaths.push_back(dir / std::filesystem::path(next));
            next += itemLen + 1u;
        }
    }
    return !outPaths.empty();
#else
    (void)ownerHwnd;
    return false;
#endif
}

} // namespace fsim::app
