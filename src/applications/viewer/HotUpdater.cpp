#include "applications/viewer/HotUpdater.h"

#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Http.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <vector>

#include <zlib.h>

#ifdef _WIN32
#    ifndef WIN32_LEAN_AND_MEAN
#        define WIN32_LEAN_AND_MEAN
#    endif
#    include <windows.h>
#endif

namespace fsim::app {

namespace {

// =============================================================================
// Pure C++17 RFC 6234 SHA-256 (zero external runtime dependencies)
// =============================================================================

struct Sha256 {
    static constexpr std::array<std::uint32_t, 64> K = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
    };

    std::uint32_t state[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u,
    };
    std::uint64_t bitLen = 0;
    std::uint8_t buf[64] = {};
    std::size_t bufLen = 0;

    static constexpr std::uint32_t rotr(std::uint32_t x, unsigned n) noexcept {
        return (x >> n) | (x << (32u - n));
    }

    void transform(const std::uint8_t block[64]) noexcept {
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<std::uint32_t>(block[i * 4]) << 24) |
                   (static_cast<std::uint32_t>(block[i * 4 + 1]) << 16) |
                   (static_cast<std::uint32_t>(block[i * 4 + 2]) << 8) |
                   static_cast<std::uint32_t>(block[i * 4 + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        std::uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
        std::uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
        for (int i = 0; i < 64; ++i) {
            const std::uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const std::uint32_t ch = (e & f) ^ ((~e) & g);
            const std::uint32_t temp1 = h + S1 + ch + K[static_cast<std::size_t>(i)] + w[i];
            const std::uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t temp2 = S0 + maj;
            h = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        state[0] += a; state[1] += b; state[2] += c; state[3] += d;
        state[4] += e; state[5] += f; state[6] += g; state[7] += h;
    }

    void update(const std::uint8_t* data, std::size_t len) noexcept {
        for (std::size_t i = 0; i < len; ++i) {
            buf[bufLen++] = data[i];
            if (bufLen == 64) {
                transform(buf);
                bitLen += 512;
                bufLen = 0;
            }
        }
    }

    std::string finalHex() noexcept {
        bitLen += static_cast<std::uint64_t>(bufLen) * 8u;
        buf[bufLen++] = 0x80u;
        if (bufLen > 56) {
            while (bufLen < 64) buf[bufLen++] = 0;
            transform(buf);
            bufLen = 0;
        }
        while (bufLen < 56) buf[bufLen++] = 0;
        for (int i = 7; i >= 0; --i) {
            buf[56 + (7 - i)] = static_cast<std::uint8_t>((bitLen >> (i * 8)) & 0xFFu);
        }
        transform(buf);

        static constexpr char kHex[] = "0123456789ABCDEF";
        std::string out(64, '0');
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                out[static_cast<std::size_t>(i * 8 + j)] = kHex[(state[i] >> ((7 - j) * 4)) & 0xFu];
            }
        }
        return out;
    }
};

std::string toUpperAscii(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string toLowerAscii(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

bool isValidSha256Hex(const std::string& s) {
    if (s.size() != 64u) return false;
    for (char c : s) {
        if (!std::isxdigit(static_cast<unsigned char>(c))) return false;
    }
    return true;
}

std::filesystem::path joinRelativePosixPath(const std::filesystem::path& root, const std::string& posixRel) {
    std::filesystem::path out = root;
    std::size_t start = 0;
    while (start < posixRel.size()) {
        const std::size_t slash = posixRel.find('/', start);
        const std::size_t end = (slash == std::string::npos) ? posixRel.size() : slash;
        if (end > start) {
            out /= posixRel.substr(start, end - start);
        }
        if (slash == std::string::npos) break;
        start = slash + 1;
    }
    return out;
}

bool endsWithIgnoreCase(const std::string& s, const std::string& suffix) {
    if (s.size() < suffix.size()) return false;
    const std::size_t off = s.size() - suffix.size();
    for (std::size_t i = 0; i < suffix.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(s[off + i])) !=
            std::tolower(static_cast<unsigned char>(suffix[i]))) {
            return false;
        }
    }
    return true;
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

bool runHiddenProcess(const std::wstring& cmdLine, DWORD timeoutMs, DWORD* exitCodeOut, std::string* error) {
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW;
    si.wShowWindow = SW_HIDE;
    PROCESS_INFORMATION pi{};
    std::wstring mutableCmd = cmdLine;
    if (!CreateProcessW(nullptr, mutableCmd.data(), nullptr, nullptr, FALSE,
                        CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) {
        if (error) *error = "CreateProcessW failed (" + std::to_string(GetLastError()) + ")";
        return false;
    }
    const DWORD waitRes = WaitForSingleObject(pi.hProcess, timeoutMs);
    DWORD code = 1;
    if (waitRes == WAIT_OBJECT_0) {
        GetExitCodeProcess(pi.hProcess, &code);
    } else {
        TerminateProcess(pi.hProcess, 1);
        if (error) *error = "extraction process timed out";
    }
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    if (exitCodeOut) *exitCodeOut = code;
    return waitRes == WAIT_OBJECT_0 && code == 0;
}

bool extractZipSafely(const std::filesystem::path& zipPath,
                      const std::filesystem::path& destDir,
                      const std::filesystem::path& pythonExe,
                      std::string* error) {
    std::error_code ec;
    std::filesystem::remove_all(destDir, ec);
    std::filesystem::create_directories(destDir, ec);

    // Prefer bundled portable Python zipfile with strict Zip-Slip traversal checks.
    if (!pythonExe.empty() && std::filesystem::is_regular_file(pythonExe, ec)) {
        const auto pyHelper = destDir.parent_path() / "extract_stage.py";
        {
            std::ofstream f(pyHelper, std::ios::binary | std::ios::trunc);
            f << "import sys, zipfile\n"
                 "from pathlib import Path\n"
                 "zf_path = Path(sys.argv[1]).resolve()\n"
                 "out_dir = Path(sys.argv[2]).resolve()\n"
                 "with zipfile.ZipFile(zf_path, 'r') as zf:\n"
                 "    for info in zf.infolist():\n"
                 "        name = info.filename.replace('\\\\', '/')\n"
                 "        if not name or name.startswith('/') or '..' in Path(name).parts:\n"
                 "            raise RuntimeError(f'unsafe zip entry: {name}')\n"
                 "        target = (out_dir / name).resolve()\n"
                 "        if target != out_dir and out_dir not in target.parents:\n"
                 "            raise RuntimeError(f'zip-slip blocked: {name}')\n"
                 "    zf.extractall(out_dir)\n";
        }
        const std::wstring cmd =
            L"\"" + pythonExe.wstring() + L"\" \"" + pyHelper.wstring() + L"\" \"" +
            zipPath.wstring() + L"\" \"" + destDir.wstring() + L"\"";
        DWORD code = 0;
        const bool ok = runHiddenProcess(cmd, 180000, &code, error);
        std::filesystem::remove(pyHelper, ec);
        if (ok) return true;
        if (error && error->empty()) *error = "python unzip exited with " + std::to_string(code);
        return false;
    }

    // Fallback: PowerShell + .NET ZipFile with Zip-Slip path containment check.
    const auto psHelper = destDir.parent_path() / "extract_stage.ps1";
    {
        std::ofstream f(psHelper, std::ios::binary | std::ios::trunc);
        f << "\xEF\xBB\xBF"
          << "$ErrorActionPreference = 'Stop'\n"
          << "Add-Type -AssemblyName System.IO.Compression.FileSystem\n"
          << "$zipPath = " << quotePsSingle(zipPath.string()) << "\n"
          << "$dest = [System.IO.Path]::GetFullPath(" << quotePsSingle(destDir.string()) << ")\n"
          << "$zf = [System.IO.Compression.ZipFile]::OpenRead($zipPath)\n"
          << "try {\n"
          << "  foreach ($e in $zf.Entries) {\n"
          << "    $full = [System.IO.Path]::GetFullPath((Join-Path $dest $e.FullName))\n"
          << "    if (-not $full.StartsWith($dest, [System.StringComparison]::OrdinalIgnoreCase)) { throw ('unsafe zip path: ' + $e.FullName) }\n"
          << "    if ($e.FullName.EndsWith('/') -or $e.FullName.EndsWith('\\\\')) { New-Item -ItemType Directory -Path $full -Force | Out-Null; continue }\n"
          << "    $parent = Split-Path -Parent $full\n"
          << "    if ($parent) { New-Item -ItemType Directory -Path $parent -Force | Out-Null }\n"
          << "    [System.IO.Compression.ZipFileExtensions]::ExtractToFile($e, $full, $true)\n"
          << "  }\n"
          << "} finally { $zf.Dispose() }\n";
    }
    const std::wstring cmd =
        L"powershell.exe -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File \"" + psHelper.wstring() + L"\"";
    DWORD code = 0;
    const bool ok = runHiddenProcess(cmd, 180000, &code, error);
    std::filesystem::remove(psHelper, ec);
    if (!ok && error && error->empty()) *error = "powershell unzip exited with " + std::to_string(code);
    return ok;
}
#endif

std::filesystem::path unwrapExtractedRoot(const std::filesystem::path& extractedDir) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(extractedDir / "config" / "version.json", ec) ||
        std::filesystem::is_directory(extractedDir / "bin", ec)) {
        return extractedDir;
    }
    std::vector<std::filesystem::path> entries;
    for (const auto& entry : std::filesystem::directory_iterator(extractedDir, ec)) {
        entries.push_back(entry.path());
    }
    if (entries.size() == 1 && std::filesystem::is_directory(entries[0], ec)) {
        if (std::filesystem::is_regular_file(entries[0] / "config" / "version.json", ec) ||
            std::filesystem::is_directory(entries[0] / "bin", ec)) {
            return entries[0];
        }
    }
    return extractedDir;
}

} // namespace

HotUpdater::HotUpdater() = default;

HotUpdater::~HotUpdater() {
    cancelFlag_.store(true, std::memory_order_relaxed);
    joinWorker();
}

void HotUpdater::joinWorker() {
    if (worker_.joinable()) {
        worker_.join();
    }
}

std::string HotUpdater::sha256BytesHex(const void* data, std::size_t size) {
    Sha256 ctx;
    if (data && size > 0) {
        ctx.update(static_cast<const std::uint8_t*>(data), size);
    }
    return ctx.finalHex();
}

bool HotUpdater::sha256FileHex(const std::filesystem::path& path, std::string& hexOut, std::string* error) {
    return sha256FileHexWithProgress(path, hexOut, {}, nullptr, error);
}

bool HotUpdater::sha256FileHexWithProgress(const std::filesystem::path& path,
                                           std::string& hexOut,
                                           const std::function<void(std::uint64_t, std::uint64_t)>& progress,
                                           const std::atomic<bool>* cancelFlag,
                                           std::string* error) {
    std::error_code ec;
    const std::uint64_t totalSize = std::filesystem::file_size(path, ec);
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        if (error) *error = "cannot open file for SHA-256: " + path.string();
        return false;
    }
    Sha256 ctx;
    std::vector<char> buf(512u * 1024u);
    std::uint64_t processed = 0;
    while (in) {
        if (cancelFlag && cancelFlag->load(std::memory_order_relaxed)) {
            if (error) *error = "cancelled";
            return false;
        }
        in.read(buf.data(), static_cast<std::streamsize>(buf.size()));
        const std::streamsize got = in.gcount();
        if (got > 0) {
            ctx.update(reinterpret_cast<const std::uint8_t*>(buf.data()), static_cast<std::size_t>(got));
            processed += static_cast<std::uint64_t>(got);
            if (progress) progress(processed, totalSize);
        }
    }
    hexOut = ctx.finalHex();
    return true;
}

bool HotUpdater::isRemoteNewer(std::int64_t localBuild, const std::string& localReleaseId,
                               std::int64_t remoteBuild, const std::string& remoteReleaseId) {
    if (remoteReleaseId.empty() && remoteBuild <= 0) return false;
    if (remoteBuild > localBuild) return true;
    if (remoteBuild == localBuild && !remoteReleaseId.empty() &&
        !localReleaseId.empty() && remoteReleaseId != localReleaseId) {
        return true;
    }
    return false;
}

std::string HotUpdater::resolveUrl(const std::string& manifestUrl, const std::string& relativeOrAbsPath) {
    if (relativeOrAbsPath.rfind("https://", 0) == 0 || relativeOrAbsPath.rfind("http://", 0) == 0) {
        return relativeOrAbsPath;
    }
    const std::size_t slash = manifestUrl.rfind('/');
    std::string base = (slash == std::string::npos) ? manifestUrl : manifestUrl.substr(0, slash + 1);
    std::string rel = relativeOrAbsPath;
    while (!rel.empty() && rel.front() == '/') rel.erase(rel.begin());
    return base + rel;
}

bool HotUpdater::isSafeRelativeUpdatePath(const std::string& rawPath, std::string& normalizedPosixOut) {
    normalizedPosixOut.clear();
    if (rawPath.empty()) return false;
    if (rawPath.front() == '/' || rawPath.front() == '\\') return false;
    if (rawPath.size() >= 2u && rawPath[1] == ':') return false;

    std::string normalized;
    normalized.reserve(rawPath.size());
    std::size_t segStart = 0;
    for (std::size_t i = 0; i <= rawPath.size(); ++i) {
        const bool isEnd = (i == rawPath.size());
        const char ch = isEnd ? '/' : rawPath[i];
        if (!isEnd) {
            const unsigned char uch = static_cast<unsigned char>(ch);
            if (uch < 0x20u || ch == ':') return false;
        }
        if (isEnd || ch == '/' || ch == '\\') {
            const std::size_t segLen = i - segStart;
            if (segLen == 0) return false;
            const std::string_view seg(rawPath.data() + segStart, segLen);
            if (seg == "." || seg == "..") return false;
            if (!normalized.empty()) normalized.push_back('/');
            normalized.append(seg.data(), seg.size());
            segStart = i + 1;
        }
    }
    if (normalized.empty()) return false;
    normalizedPosixOut = std::move(normalized);
    return true;
}

bool HotUpdater::gunzipBytes(const void* gzData, std::size_t gzSize, std::string& outBytes, std::string* error) {
    outBytes.clear();
    if (!gzData || gzSize == 0) {
        if (error) *error = "empty gzip buffer";
        return false;
    }

    z_stream zs{};
    if (inflateInit2(&zs, 16 + MAX_WBITS) != Z_OK) {
        if (error) *error = "zlib inflateInit2 failed";
        return false;
    }

    static constexpr std::size_t kMaxInflatedBytes = 64u * 1024u * 1024u;
    const auto* src = static_cast<const std::uint8_t*>(gzData);
    std::size_t offset = 0;
    std::array<std::uint8_t, 65536> outBuf{};
    int rc = Z_OK;

    while (rc != Z_STREAM_END) {
        if (zs.avail_in == 0 && offset < gzSize) {
            const std::size_t chunk = std::min<std::size_t>(
                gzSize - offset,
                static_cast<std::size_t>(std::numeric_limits<uInt>::max()));
            zs.next_in = const_cast<Bytef*>(reinterpret_cast<const Bytef*>(src + offset));
            zs.avail_in = static_cast<uInt>(chunk);
            offset += chunk;
        }
        zs.next_out = reinterpret_cast<Bytef*>(outBuf.data());
        zs.avail_out = static_cast<uInt>(outBuf.size());

        rc = inflate(&zs, Z_NO_FLUSH);
        if (rc != Z_OK && rc != Z_STREAM_END) {
            inflateEnd(&zs);
            outBytes.clear();
            if (error) *error = "zlib inflate failed (code " + std::to_string(rc) + ")";
            return false;
        }
        const std::size_t produced = outBuf.size() - static_cast<std::size_t>(zs.avail_out);
        if (produced > 0) {
            if (outBytes.size() + produced > kMaxInflatedBytes) {
                inflateEnd(&zs);
                outBytes.clear();
                if (error) *error = "gzip stream exceeds in-memory safety limit";
                return false;
            }
            outBytes.append(reinterpret_cast<const char*>(outBuf.data()), produced);
        }
        if (rc == Z_OK && zs.avail_in == 0 && offset >= gzSize && produced == 0) {
            inflateEnd(&zs);
            outBytes.clear();
            if (error) *error = "truncated gzip stream";
            return false;
        }
    }

    inflateEnd(&zs);
    return true;
}

bool HotUpdater::gunzipFileAndHash(const std::filesystem::path& gzPath,
                                   const std::filesystem::path& outPath,
                                   std::uint64_t& rawBytesOut,
                                   std::string& rawSha256Out,
                                   std::string* error) {
    rawBytesOut = 0;
    rawSha256Out.clear();

    std::ifstream in(gzPath, std::ios::binary);
    if (!in) {
        if (error) *error = "cannot open gzip object: " + gzPath.string();
        return false;
    }

    std::error_code ec;
    if (outPath.has_parent_path()) {
        std::filesystem::create_directories(outPath.parent_path(), ec);
    }
    std::filesystem::path tmpPath = outPath;
    tmpPath += ".part";

    std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
    if (!out) {
        if (error) *error = "cannot open staging output file: " + tmpPath.string();
        return false;
    }

    z_stream zs{};
    if (inflateInit2(&zs, 16 + MAX_WBITS) != Z_OK) {
        out.close();
        std::filesystem::remove(tmpPath, ec);
        if (error) *error = "zlib inflateInit2 failed";
        return false;
    }

    Sha256 sha;
    std::array<char, 65536> inBuf{};
    std::array<std::uint8_t, 65536> outBuf{};
    int rc = Z_OK;

    while (rc != Z_STREAM_END) {
        if (zs.avail_in == 0) {
            in.read(inBuf.data(), static_cast<std::streamsize>(inBuf.size()));
            const std::streamsize got = in.gcount();
            if (got <= 0) {
                inflateEnd(&zs);
                out.close();
                std::filesystem::remove(tmpPath, ec);
                if (error) *error = "truncated gzip file: " + gzPath.string();
                return false;
            }
            zs.next_in = reinterpret_cast<Bytef*>(inBuf.data());
            zs.avail_in = static_cast<uInt>(got);
        }

        do {
            zs.next_out = reinterpret_cast<Bytef*>(outBuf.data());
            zs.avail_out = static_cast<uInt>(outBuf.size());
            rc = inflate(&zs, Z_NO_FLUSH);
            if (rc != Z_OK && rc != Z_STREAM_END) {
                inflateEnd(&zs);
                out.close();
                std::filesystem::remove(tmpPath, ec);
                if (error) *error = "corrupt gzip object (code " + std::to_string(rc) + ")";
                return false;
            }
            const std::size_t produced = outBuf.size() - static_cast<std::size_t>(zs.avail_out);
            if (produced > 0) {
                out.write(reinterpret_cast<const char*>(outBuf.data()), static_cast<std::streamsize>(produced));
                if (!out) {
                    inflateEnd(&zs);
                    out.close();
                    std::filesystem::remove(tmpPath, ec);
                    if (error) *error = "write error while staging: " + outPath.string();
                    return false;
                }
                sha.update(outBuf.data(), produced);
                rawBytesOut += static_cast<std::uint64_t>(produced);
            }
        } while (zs.avail_out == 0 && rc == Z_OK);
    }

    inflateEnd(&zs);
    out.flush();
    if (!out) {
        out.close();
        std::filesystem::remove(tmpPath, ec);
        if (error) *error = "flush error while staging: " + outPath.string();
        return false;
    }
    out.close();

    std::filesystem::remove(outPath, ec);
    ec.clear();
    std::filesystem::rename(tmpPath, outPath, ec);
    if (ec) {
        std::filesystem::remove(tmpPath, ec);
        if (error) *error = "rename staged file failed: " + outPath.string();
        return false;
    }

    rawSha256Out = sha.finalHex();
    return true;
}

bool HotUpdater::parseFileSyncManifest(const std::string& jsonText,
                                       std::string& objectBasePathOut,
                                       std::vector<HotUpdateFileEntry>& filesOut,
                                       std::string* error) {
    objectBasePathOut.clear();
    filesOut.clear();
    try {
        const auto doc = core::Json::parse(jsonText, "file-manifest.json");
        if (!doc.isObject()) {
            if (error) *error = "file-manifest root is not a JSON object";
            return false;
        }
        const int schemaVer = static_cast<int>(doc.number("schemaVersion", 0));
        if (schemaVer < 2) {
            if (error) *error = "unsupported file-manifest schemaVersion: " + std::to_string(schemaVer);
            return false;
        }
        objectBasePathOut = doc.string("objectBasePath", "objects");
        if (objectBasePathOut.empty()) objectBasePathOut = "objects";

        const auto& filesNode = doc.child("files");
        if (!filesNode.isArray() || filesNode.asArray().empty()) {
            if (error) *error = "file-manifest has empty files array";
            return false;
        }
        const auto& arr = filesNode.asArray();
        filesOut.reserve(arr.size());
        for (const auto& item : arr) {
            if (!item.isObject()) {
                if (error) *error = "file-manifest entry is not an object";
                filesOut.clear();
                return false;
            }
            std::string normPath;
            const std::string rawPath = item.string("path", "");
            if (!isSafeRelativeUpdatePath(rawPath, normPath)) {
                if (error) *error = "unsafe path in file-manifest: " + rawPath;
                filesOut.clear();
                return false;
            }
            const std::string sha = toUpperAscii(item.string("sha256", ""));
            if (!isValidSha256Hex(sha)) {
                if (error) *error = "invalid sha256 in file-manifest for: " + normPath;
                filesOut.clear();
                return false;
            }
            const std::string gzSha = toUpperAscii(item.string("gzSha256", ""));
            if (!gzSha.empty() && !isValidSha256Hex(gzSha)) {
                if (error) *error = "invalid gzSha256 in file-manifest for: " + normPath;
                filesOut.clear();
                return false;
            }
            HotUpdateFileEntry e;
            e.path = std::move(normPath);
            e.sha256 = sha;
            e.rawBytes = static_cast<std::uint64_t>(std::max(0.0, item.number("rawBytes", 0.0)));
            e.gzBytes = static_cast<std::uint64_t>(std::max(0.0, item.number("gzBytes", 0.0)));
            e.gzSha256 = gzSha;
            filesOut.push_back(std::move(e));
        }
        return true;
    } catch (const std::exception& e) {
        filesOut.clear();
        if (error) *error = e.what();
        return false;
    }
}

std::vector<HotUpdateFileEntry> HotUpdater::computeFileSyncDelta(
    const std::filesystem::path& installRoot,
    const std::string& localReleaseId,
    const std::vector<HotUpdateFileEntry>& remoteFiles,
    std::uint64_t* totalGzBytesOut) {
    // Load local cached file index if present and bound to the exact localReleaseId.
    std::unordered_map<std::string, std::string> cachedIndex;
    {
        std::error_code ec;
        const auto indexPath = installRoot / "config" / "file-index.json";
        std::string txt;
        if (!localReleaseId.empty() &&
            std::filesystem::is_regular_file(indexPath, ec) &&
            readFileText(indexPath, txt)) {
            try {
                const auto doc = core::Json::parse(txt, indexPath.string());
                if (doc.isObject() && doc.string("releaseId", "") == localReleaseId) {
                    const auto& filesNode = doc.child("files");
                    if (filesNode.isObject()) {
                        cachedIndex.reserve(filesNode.asObject().size());
                        for (const auto& [k, v] : filesNode.asObject()) {
                            if (v.isString()) {
                                cachedIndex.emplace(k, toUpperAscii(v.asString()));
                            }
                        }
                    }
                }
            } catch (const std::exception& e) {
                LOG_WARN("updater") << "ignoring malformed local file-index.json: " << e.what();
            }
        }
    }

    std::vector<HotUpdateFileEntry> delta;
    std::uint64_t totalGz = 0;

    for (const auto& rf : remoteFiles) {
        std::string safeRel;
        if (!isSafeRelativeUpdatePath(rf.path, safeRel)) continue;

        const auto localPath = joinRelativePosixPath(installRoot, safeRel);
        std::error_code ec;
        const bool exists = std::filesystem::is_regular_file(localPath, ec);

        // Preserve existing user config/viewer.json (mirrors launchApplyScript).
        if (safeRel == "config/viewer.json" && exists) {
            continue;
        }

        bool matches = false;
        if (exists) {
            const std::uint64_t localSize = std::filesystem::file_size(localPath, ec);
            if (!ec && localSize == rf.rawBytes) {
                const auto it = cachedIndex.find(safeRel);
                if (it != cachedIndex.end() && it->second == rf.sha256) {
                    matches = true;
                } else {
                    std::string actualSha;
                    if (sha256FileHex(localPath, actualSha) && toUpperAscii(actualSha) == rf.sha256) {
                        matches = true;
                    }
                }
            }
        }

        if (!matches) {
            totalGz += (rf.gzBytes > 0 ? rf.gzBytes : rf.rawBytes);
            delta.push_back(rf);
        }
    }

    if (totalGzBytesOut) *totalGzBytesOut = totalGz;
    return delta;
}

void HotUpdater::configure(const HotUpdaterConfig& cfg) {
    std::lock_guard<std::mutex> lock(mu_);
    cfg_ = cfg;
    snap_.manifestUrl = cfg_.manifestUrl;
    snap_.autoCheck = cfg_.autoCheck;
    snap_.localVersion = cfg_.compiledVersion.empty() ? "1.0.0" : cfg_.compiledVersion;
    loadLocalVersionLocked();
}

void HotUpdater::loadLocalVersionLocked() {
    std::error_code ec;
    const auto versionFile = cfg_.installRoot / "config" / "version.json";
    const bool hasGit = std::filesystem::exists(cfg_.installRoot / ".git", ec);
    const bool hasVersionFile = std::filesystem::is_regular_file(versionFile, ec);
    snap_.isStandaloneInstall = hasVersionFile && !hasGit;

    if (hasVersionFile) {
        std::string txt;
        if (readFileText(versionFile, txt)) {
            try {
                const auto doc = core::Json::parse(txt, versionFile.string());
                snap_.localVersion = doc.string("version", snap_.localVersion);
                snap_.localReleaseId = doc.string("releaseId", "");
                snap_.localBuildNumber = static_cast<std::int64_t>(doc.number("buildNumber", 0));
                snap_.localGitCommit = doc.string("gitCommit", "");
                const std::string mUrl = doc.string("manifestUrl", "");
                if (!mUrl.empty() && cfg_.manifestUrl.empty()) {
                    cfg_.manifestUrl = mUrl;
                    snap_.manifestUrl = mUrl;
                }
            } catch (const std::exception& e) {
                LOG_WARN("updater") << "ignoring malformed version.json: " << e.what();
            }
        }
    }

    // Check if the previous run just finished a hot-update relaunch.
    const auto justUpdated = cfg_.installRoot / ".update" / "just_updated.json";
    if (std::filesystem::is_regular_file(justUpdated, ec)) {
        std::string txt;
        if (readFileText(justUpdated, txt)) {
            try {
                const auto doc = core::Json::parse(txt, justUpdated.string());
                const std::string toVer = doc.string("toVersion", snap_.localVersion);
                const std::string fromVer = doc.string("fromVersion", "");
                if (!fromVer.empty()) {
                    snap_.justUpdatedBanner = "已热更新至 v" + toVer + "（原 v" + fromVer + "）";
                } else {
                    snap_.justUpdatedBanner = "已热更新至 v" + toVer;
                }
            } catch (...) {
                snap_.justUpdatedBanner = "热更新已完成";
            }
        }
        std::filesystem::remove(justUpdated, ec);
    }

    // One-time cleanup on standalone installs for retired naval surface-warfare assets/scenarios
    // left orphaned by pre-pruning hot-updates (never runs inside a git repo checkout).
    if (snap_.isStandaloneInstall) {
        static constexpr const char* kRetiredDirs[] = {
            "scenarios/naval_ashm_strike",
            "share/flightsim/aircraft/agm84",
            "share/flightsim/aircraft/yj12",
            "share/flightsim/aircraft/sm6",
            "share/flightsim/surface/ddg_055",
            "share/flightsim/surface/ddg_burke",
        };
        static constexpr const char* kRetiredFiles[] = {
            "share/flightsim/payloads/an-spy-1d.json",
            "share/flightsim/payloads/mk41-vls.json",
            "share/flightsim/payloads/type-346a.json",
            "share/flightsim/payloads/type055-vls.json",
            "share/flightsim/stores/tactical/agm-84.json",
            "share/flightsim/stores/tactical/yj-12.json",
            "share/flightsim/stores/tactical/sm-6.json",
        };
        std::size_t removed = 0;
        for (const char* rel : kRetiredDirs) {
            const auto p = cfg_.installRoot / rel;
            if (std::filesystem::exists(p, ec)) {
                std::filesystem::remove_all(p, ec);
                if (!ec) ++removed;
                ec.clear();
            }
        }
        for (const char* rel : kRetiredFiles) {
            const auto p = cfg_.installRoot / rel;
            if (std::filesystem::is_regular_file(p, ec)) {
                std::filesystem::remove(p, ec);
                if (!ec) ++removed;
                ec.clear();
            }
        }
        if (removed > 0) {
            LOG_INFO("updater") << "cleaned " << removed << " retired naval asset/scenario path(s) from standalone install";
        }
    }
}

void HotUpdater::checkForUpdatesAsync(bool isAuto) {
    if (busy_.exchange(true, std::memory_order_acq_rel)) return;
    joinWorker();
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Checking;
        snap_.errorMessage.clear();
        snap_.statusMessage = isAuto ? "启动自动检查更新..." : "正在检查新版本...";
    }
    worker_ = std::thread([this, isAuto]() { checkWorker(isAuto); });
}

void HotUpdater::checkWorker(bool isAuto) {
    std::string url;
    std::int64_t localBuild = 0;
    std::string localReleaseId;
    std::filesystem::path installRoot;
    bool isStandalone = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        url = cfg_.manifestUrl;
        localBuild = snap_.localBuildNumber;
        localReleaseId = snap_.localReleaseId;
        installRoot = cfg_.installRoot;
        isStandalone = snap_.isStandaloneInstall;
    }

    if (isAuto) {
        // Brief startup delay so Vulkan/ImGui finishes first frame cleanly before network I/O.
        for (int i = 0; i < 12; ++i) {
            if (cancelFlag_.load(std::memory_order_relaxed)) {
                busy_.store(false, std::memory_order_release);
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    std::vector<std::uint8_t> body;
    std::string err;
    if (!platform::httpGet(url, body, &err, 10000)) {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Error;
        snap_.errorMessage = "检查更新失败: " + err;
        snap_.statusMessage = "无法连接更新服务器";
        LOG_WARN("updater") << "update check failed (" << url << "): " << err;
        busy_.store(false, std::memory_order_release);
        return;
    }

    try {
        const std::string text(reinterpret_cast<const char*>(body.data()), body.size());
        const auto doc = core::Json::parse(text, "manifest.json");
        const auto& releases = doc.child("releases");
        const auto* arr = releases.isArray() ? &releases.asArray() : nullptr;
        if (!arr || arr->empty()) {
            std::lock_guard<std::mutex> lock(mu_);
            snap_.state = HotUpdateState::UpToDate;
            snap_.statusMessage = "服务端暂无已发布版本";
            busy_.store(false, std::memory_order_release);
            return;
        }

        const std::string latestId = doc.string("latestReleaseId", "");
        const core::Json* latest = &(*arr)[0];
        if (!latestId.empty()) {
            for (const auto& item : *arr) {
                if (item.string("releaseId", "") == latestId) {
                    latest = &item;
                    break;
                }
            }
        }

        const std::string rVer = latest->string("version", "0.0.0");
        const std::string rId = latest->string("releaseId", "");
        const std::int64_t rBuild = static_cast<std::int64_t>(latest->number("buildNumber", 0));
        const std::string rCommit = latest->string("gitCommit", "");
        const std::string rPub = latest->string("publishedAtUtc", "");
        const std::string rNotes = latest->string("notes", "");
        const std::int64_t minHotpatchBuild = static_cast<std::int64_t>(latest->number("minHotpatchBuild", 0));

        const auto& hotObj = latest->child("hotpatch");
        const auto& fullObj = latest->child("full");
        const bool hasHot = hotObj.isObject() && !hotObj.string("path", "").empty();
        const bool hasFull = fullObj.isObject() && !fullObj.string("path", "").empty();
        const bool useHot = hasHot && (localBuild > 0 && localBuild >= minHotpatchBuild);
        const core::Json& chosen = useHot ? hotObj : (hasFull ? fullObj : hotObj);

        const std::string pkgPath = chosen.string("path", "");
        const std::string pkgSha = toUpperAscii(chosen.string("sha256", ""));
        const std::uint64_t pkgBytes = static_cast<std::uint64_t>(std::max(0.0, chosen.number("bytes", 0.0)));
        const std::string pkgUrl = pkgPath.empty() ? std::string() : resolveUrl(url, pkgPath);

        const bool newer = isRemoteNewer(localBuild, localReleaseId, rBuild, rId);

        // Try true per-file content-addressed incremental sync (v2) when advertised by manifest.
        bool useFileSync = false;
        std::string syncManifestUrl;
        std::string syncManifestSha;
        std::string syncObjectBaseUrl;
        std::vector<HotUpdateFileEntry> syncDelta;
        std::vector<HotUpdateFileEntry> remoteFiles;
        std::uint64_t syncDeltaGzBytes = 0;

        const auto& syncObj = latest->child("fileSync");
        if (newer && isStandalone && syncObj.isObject() && !syncObj.string("manifestPath", "").empty()) {
            const std::string syncManifestPath = syncObj.string("manifestPath", "");
            syncManifestUrl = resolveUrl(url, syncManifestPath);
            syncManifestSha = toUpperAscii(syncObj.string("manifestSha256", ""));

            std::vector<std::uint8_t> syncRaw;
            std::string syncErr;
            if (platform::httpGet(syncManifestUrl, syncRaw, &syncErr, 15000)) {
                bool shaOk = true;
                if (!syncManifestSha.empty()) {
                    const std::string gotSha = sha256BytesHex(syncRaw.data(), syncRaw.size());
                    if (gotSha != syncManifestSha) {
                        shaOk = false;
                        syncErr = "file-manifest sha256 mismatch";
                    }
                }

                std::string syncJsonText;
                bool decodedOk = shaOk;
                if (decodedOk) {
                    const bool isGzip =
                        endsWithIgnoreCase(syncManifestPath, ".gz") ||
                        (syncRaw.size() >= 2u && syncRaw[0] == 0x1Fu && syncRaw[1] == 0x8Bu);
                    if (isGzip) {
                        decodedOk = gunzipBytes(syncRaw.data(), syncRaw.size(), syncJsonText, &syncErr);
                    } else {
                        syncJsonText.assign(reinterpret_cast<const char*>(syncRaw.data()), syncRaw.size());
                    }
                }

                std::string objBaseRel;
                if (decodedOk && parseFileSyncManifest(syncJsonText, objBaseRel, remoteFiles, &syncErr)) {
                    syncDelta = computeFileSyncDelta(installRoot, localReleaseId, remoteFiles, &syncDeltaGzBytes);

                    // Always include config/version.json when present in remote manifest so release metadata updates cleanly.
                    const bool hasVersionInDelta = std::any_of(
                        syncDelta.begin(), syncDelta.end(),
                        [](const HotUpdateFileEntry& e) { return e.path == "config/version.json"; });
                    if (!hasVersionInDelta) {
                        for (const auto& rf : remoteFiles) {
                            if (rf.path == "config/version.json") {
                                syncDeltaGzBytes += (rf.gzBytes > 0 ? rf.gzBytes : rf.rawBytes);
                                syncDelta.push_back(rf);
                                break;
                            }
                        }
                    }

                    if (!syncDelta.empty() && (pkgBytes == 0 || syncDeltaGzBytes < pkgBytes || pkgUrl.empty())) {
                        useFileSync = true;
                        syncObjectBaseUrl = resolveUrl(url, objBaseRel);
                        while (!syncObjectBaseUrl.empty() && syncObjectBaseUrl.back() == '/') {
                            syncObjectBaseUrl.pop_back();
                        }
                    }
                } else if (!syncErr.empty()) {
                    LOG_WARN("updater") << "fileSync fallback to archive: " << syncErr;
                }
            } else {
                LOG_WARN("updater") << "fileSync manifest fetch failed, falling back to archive: " << syncErr;
            }
        }

        std::lock_guard<std::mutex> lock(mu_);
        snap_.remoteVersion = rVer;
        snap_.remoteReleaseId = rId;
        snap_.remoteBuildNumber = rBuild;
        snap_.remoteGitCommit = rCommit;
        snap_.remotePublishedAtUtc = rPub;
        snap_.remoteNotes = rNotes;
        snap_.usingHotpatch = useFileSync || useHot;
        snap_.usingFileSync = useFileSync;
        snap_.deltaFileCount = useFileSync ? syncDelta.size() : 0u;
        snap_.packageBytes = useFileSync ? syncDeltaGzBytes : pkgBytes;
        snap_.packageSha256 = useFileSync ? syncManifestSha : pkgSha;
        snap_.packageUrl = useFileSync ? syncManifestUrl : pkgUrl;
        syncObjectBaseUrl_ = useFileSync ? std::move(syncObjectBaseUrl) : std::string();
        pendingSyncFiles_ = useFileSync ? std::move(syncDelta) : std::vector<HotUpdateFileEntry>{};
        remoteFileIndex_ = useFileSync ? std::move(remoteFiles) : std::vector<HotUpdateFileEntry>{};
        snap_.errorMessage.clear();

        if (newer && !snap_.packageUrl.empty()) {
            snap_.state = HotUpdateState::UpdateAvailable;
            snap_.statusMessage = "发现新版本 v" + rVer;
            if (useFileSync) {
                LOG_INFO("updater") << "update available: local=" << snap_.localVersion << " (" << localBuild
                                    << ") -> remote=" << rVer << " (" << rBuild << ", file-sync, "
                                    << snap_.deltaFileCount << " files, " << snap_.packageBytes << " B)";
            } else {
                LOG_INFO("updater") << "update available: local=" << snap_.localVersion << " (" << localBuild
                                    << ") -> remote=" << rVer << " (" << rBuild << ", "
                                    << (useHot ? "hotpatch" : "full") << ", " << pkgBytes << " B)";
            }
        } else {
            snap_.state = HotUpdateState::UpToDate;
            snap_.statusMessage = "当前已是最新版本";
            LOG_INFO("updater") << "up to date: v" << snap_.localVersion << " (" << snap_.localReleaseId << ")";
        }
    } catch (const std::exception& e) {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Error;
        snap_.errorMessage = std::string("解析版本清单失败: ") + e.what();
        snap_.statusMessage = "版本清单格式错误";
        LOG_WARN("updater") << "manifest parse failed: " << e.what();
    }

    busy_.store(false, std::memory_order_release);
}

bool HotUpdater::startDownloadAndStageAsync() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (snap_.packageUrl.empty() || !snap_.isStandaloneInstall) {
            snap_.errorMessage = snap_.isStandaloneInstall
                ? "无可用更新包地址"
                : "当前为源码开发构建，请通过独立安装包使用热更新";
            return false;
        }
    }
    if (busy_.exchange(true, std::memory_order_acq_rel)) return false;
    joinWorker();
    cancelFlag_.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Downloading;
        snap_.downloadedBytes = 0;
        snap_.totalBytes = snap_.packageBytes;
        snap_.speedBytesPerSec = 0.0;
        snap_.errorMessage.clear();
        snap_.statusMessage = snap_.usingFileSync
            ? "正在按文件增量同步..."
            : (snap_.usingHotpatch ? "正在下载增量热更新包..." : "正在下载完整更新包...");
    }
    worker_ = std::thread([this]() { downloadWorker(); });
    return true;
}

void HotUpdater::cancelDownload() {
    cancelFlag_.store(true, std::memory_order_relaxed);
}

void HotUpdater::downloadWorker() {
    std::string pkgUrl, expectedSha, releaseId, syncBaseUrl;
    std::filesystem::path installRoot, pythonExe;
    bool useFileSync = false;
    std::vector<HotUpdateFileEntry> syncFiles;
    std::vector<HotUpdateFileEntry> allRemoteFiles;
    {
        std::lock_guard<std::mutex> lock(mu_);
        pkgUrl = snap_.packageUrl;
        expectedSha = snap_.packageSha256;
        releaseId = snap_.remoteReleaseId.empty() ? "latest" : snap_.remoteReleaseId;
        installRoot = cfg_.installRoot;
        pythonExe = cfg_.pythonExecutable;
        useFileSync = snap_.usingFileSync && !syncObjectBaseUrl_.empty() && !pendingSyncFiles_.empty();
        if (useFileSync) {
            syncBaseUrl = syncObjectBaseUrl_;
            syncFiles = pendingSyncFiles_;
            allRemoteFiles = remoteFileIndex_;
        }
    }

    const auto stagingDir = installRoot / ".update" / "staging";

    if (useFileSync) {
        std::error_code ec;
        const std::string syncDirName = "sync-" + releaseId;
        const auto extractDir = stagingDir / syncDirName;
        const auto objTmpDir = stagingDir / "obj_tmp";

        // Remove stale staging directories from prior releases while keeping current release for resume.
        if (std::filesystem::is_directory(stagingDir, ec)) {
            for (const auto& entry : std::filesystem::directory_iterator(stagingDir, ec)) {
                const std::string name = entry.path().filename().string();
                if (name != syncDirName) {
                    std::filesystem::remove_all(entry.path(), ec);
                }
            }
        }
        std::filesystem::create_directories(extractDir, ec);
        std::filesystem::create_directories(objTmpDir, ec);

        std::uint64_t totalBytes = 0;
        for (const auto& rf : syncFiles) {
            totalBytes += (rf.gzBytes > 0 ? rf.gzBytes : rf.rawBytes);
        }
        {
            std::lock_guard<std::mutex> lock(mu_);
            snap_.downloadedBytes = 0;
            snap_.totalBytes = totalBytes;
            snap_.speedBytesPerSec = 0.0;
        }

        const auto tStart = std::chrono::steady_clock::now();
        std::uint64_t completedBytes = 0;
        std::string err;

        for (std::size_t idx = 0; idx < syncFiles.size(); ++idx) {
            if (cancelFlag_.load(std::memory_order_relaxed)) {
                std::filesystem::remove_all(objTmpDir, ec);
                std::lock_guard<std::mutex> lock(mu_);
                snap_.state = HotUpdateState::UpdateAvailable;
                snap_.statusMessage = "已取消下载";
                snap_.errorMessage.clear();
                busy_.store(false, std::memory_order_release);
                return;
            }

            const auto& rf = syncFiles[idx];
            const std::uint64_t entryWeight = (rf.gzBytes > 0 ? rf.gzBytes : rf.rawBytes);
            std::string safeRel;
            if (!isSafeRelativeUpdatePath(rf.path, safeRel)) {
                std::filesystem::remove_all(objTmpDir, ec);
                std::lock_guard<std::mutex> lock(mu_);
                snap_.state = HotUpdateState::Error;
                snap_.statusMessage = "增量清单包含非法路径";
                snap_.errorMessage = rf.path;
                busy_.store(false, std::memory_order_release);
                return;
            }

            const auto dstFile = joinRelativePosixPath(extractDir, safeRel);
            const std::string shortName = dstFile.filename().string();
            {
                std::lock_guard<std::mutex> lock(mu_);
                snap_.statusMessage = "增量同步 (" + std::to_string(idx + 1) + "/" +
                                      std::to_string(syncFiles.size()) + "): " + shortName;
            }

            // Resume support: skip re-downloading objects already staged and SHA-256 verified.
            if (std::filesystem::is_regular_file(dstFile, ec) &&
                std::filesystem::file_size(dstFile, ec) == rf.rawBytes) {
                std::string existingSha;
                if (sha256FileHex(dstFile, existingSha) && toUpperAscii(existingSha) == rf.sha256) {
                    completedBytes += entryWeight;
                    std::lock_guard<std::mutex> lock(mu_);
                    snap_.downloadedBytes = completedBytes;
                    continue;
                }
            }

            const std::string lowSha = toLowerAscii(rf.sha256);
            const std::string objUrl = syncBaseUrl + "/" + lowSha.substr(0, 2) + "/" + lowSha + ".gz";
            const auto tmpGz = objTmpDir / (lowSha + ".gz");

            bool dlOk = false;
            err.clear();
            for (int attempt = 0; attempt < 3; ++attempt) {
                if (cancelFlag_.load(std::memory_order_relaxed)) break;
                err.clear();
                dlOk = platform::httpDownloadToFile(
                    objUrl,
                    tmpGz,
                    [&](std::uint64_t got, std::uint64_t /*total*/) {
                        const std::uint64_t overall = completedBytes + std::min(got, entryWeight);
                        const double sec = std::max(
                            0.05,
                            std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count());
                        std::lock_guard<std::mutex> lock(mu_);
                        snap_.downloadedBytes = overall;
                        snap_.totalBytes = totalBytes;
                        snap_.speedBytesPerSec = static_cast<double>(overall) / sec;
                    },
                    &cancelFlag_,
                    &err,
                    15000,
                    45000);
                if (dlOk) break;
                if (cancelFlag_.load(std::memory_order_relaxed)) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(400 * (attempt + 1)));
            }

            if (!dlOk) {
                std::filesystem::remove(tmpGz, ec);
                std::filesystem::remove_all(objTmpDir, ec);
                std::lock_guard<std::mutex> lock(mu_);
                if (cancelFlag_.load(std::memory_order_relaxed)) {
                    snap_.state = HotUpdateState::UpdateAvailable;
                    snap_.statusMessage = "已取消下载";
                    snap_.errorMessage.clear();
                } else {
                    snap_.state = HotUpdateState::Error;
                    snap_.statusMessage = "增量文件下载失败: " + shortName;
                    snap_.errorMessage = err;
                    LOG_ERROR("updater") << "file-sync download failed (" << objUrl << "): " << err;
                }
                busy_.store(false, std::memory_order_release);
                return;
            }

            if (!rf.gzSha256.empty()) {
                std::string actualGzSha;
                if (!sha256FileHex(tmpGz, actualGzSha, &err) || toUpperAscii(actualGzSha) != rf.gzSha256) {
                    std::filesystem::remove(tmpGz, ec);
                    std::filesystem::remove_all(objTmpDir, ec);
                    std::lock_guard<std::mutex> lock(mu_);
                    snap_.state = HotUpdateState::Error;
                    snap_.statusMessage = "压缩对象 SHA-256 校验失败: " + shortName;
                    snap_.errorMessage = err.empty() ? "gzSha256 mismatch" : err;
                    LOG_ERROR("updater") << "file-sync gzSha256 mismatch for " << safeRel;
                    busy_.store(false, std::memory_order_release);
                    return;
                }
            }

            std::uint64_t actualRawBytes = 0;
            std::string actualRawSha;
            if (!gunzipFileAndHash(tmpGz, dstFile, actualRawBytes, actualRawSha, &err)) {
                std::filesystem::remove(tmpGz, ec);
                std::filesystem::remove_all(objTmpDir, ec);
                std::lock_guard<std::mutex> lock(mu_);
                snap_.state = HotUpdateState::Error;
                snap_.statusMessage = "增量文件解压失败: " + shortName;
                snap_.errorMessage = err;
                LOG_ERROR("updater") << "file-sync gunzip failed for " << safeRel << ": " << err;
                busy_.store(false, std::memory_order_release);
                return;
            }
            std::filesystem::remove(tmpGz, ec);

            if (actualRawBytes != rf.rawBytes || toUpperAscii(actualRawSha) != rf.sha256) {
                std::filesystem::remove(dstFile, ec);
                std::filesystem::remove_all(objTmpDir, ec);
                std::lock_guard<std::mutex> lock(mu_);
                snap_.state = HotUpdateState::Error;
                snap_.statusMessage = "增量文件 SHA-256 校验不匹配: " + shortName;
                snap_.errorMessage = "expected " + rf.sha256.substr(0, 16) + "... got " + actualRawSha.substr(0, 16) + "...";
                LOG_ERROR("updater") << "file-sync raw SHA-256 mismatch for " << safeRel
                                     << ": expected=" << rf.sha256 << " actual=" << actualRawSha;
                busy_.store(false, std::memory_order_release);
                return;
            }

            completedBytes += entryWeight;
            const double sec = std::max(
                0.05,
                std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count());
            std::lock_guard<std::mutex> lock(mu_);
            snap_.downloadedBytes = completedBytes;
            snap_.speedBytesPerSec = static_cast<double>(completedBytes) / sec;
        }

        std::filesystem::remove_all(objTmpDir, ec);

        // Persist authoritative config/file-index.json inside staging so future checks use the O(1) fast path.
        {
            std::lock_guard<std::mutex> lock(mu_);
            snap_.state = HotUpdateState::Verifying;
            snap_.statusMessage = "正在生成本地文件校验索引...";
        }
        {
            core::Json::Object filesObj;
            filesObj.reserve(allRemoteFiles.size());
            for (const auto& rf : allRemoteFiles) {
                filesObj.emplace_back(rf.path, core::Json(rf.sha256));
            }
            core::Json::Object idxObj;
            idxObj.emplace_back("releaseId", core::Json(releaseId));
            idxObj.emplace_back("files", core::Json(std::move(filesObj)));
            const core::Json idxDoc(std::move(idxObj));

            const auto idxPath = extractDir / "config" / "file-index.json";
            std::filesystem::create_directories(idxPath.parent_path(), ec);
            std::ofstream idxOut(idxPath, std::ios::binary | std::ios::trunc);
            if (idxOut) {
                const std::string dumped = idxDoc.dump();
                idxOut.write(dumped.data(), static_cast<std::streamsize>(dumped.size()));
            }
        }

        if (!std::filesystem::is_regular_file(extractDir / "config" / "version.json", ec)) {
            std::lock_guard<std::mutex> lock(mu_);
            snap_.state = HotUpdateState::Error;
            snap_.statusMessage = "增量更新缺少 version.json，已拒绝应用";
            snap_.errorMessage = "missing config/version.json";
            busy_.store(false, std::memory_order_release);
            return;
        }

        {
            std::lock_guard<std::mutex> lock(mu_);
            stagedExtractedRoot_ = extractDir;
            snap_.state = HotUpdateState::ReadyToApply;
            snap_.statusMessage = "增量同步校验就绪，点击重启并应用更新";
            snap_.errorMessage.clear();
        }
        LOG_INFO("updater") << "file-sync staged & verified (" << syncFiles.size() << " files, "
                            << completedBytes << " B) at " << extractDir.string();
        busy_.store(false, std::memory_order_release);
        return;
    }

    const auto zipDest = stagingDir / (releaseId + ".zip");
    const auto extractDir = stagingDir / "extracted";

    const auto tStart = std::chrono::steady_clock::now();
    std::string err;
    const bool dlOk = platform::httpDownloadToFile(
        pkgUrl,
        zipDest,
        [&](std::uint64_t got, std::uint64_t total) {
            const double sec = std::max(0.05, std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count());
            std::lock_guard<std::mutex> lock(mu_);
            snap_.downloadedBytes = got;
            if (total > 0) snap_.totalBytes = total;
            snap_.speedBytesPerSec = static_cast<double>(got) / sec;
        },
        &cancelFlag_,
        &err,
        15000,
        45000);

    if (!dlOk) {
        std::lock_guard<std::mutex> lock(mu_);
        if (cancelFlag_.load(std::memory_order_relaxed)) {
            snap_.state = HotUpdateState::UpdateAvailable;
            snap_.statusMessage = "已取消下载";
            snap_.errorMessage.clear();
        } else {
            snap_.state = HotUpdateState::Error;
            snap_.statusMessage = "下载更新包失败";
            snap_.errorMessage = err;
            LOG_ERROR("updater") << "download failed (" << pkgUrl << "): " << err;
        }
        busy_.store(false, std::memory_order_release);
        return;
    }

    // Strict SHA-256 verification before touching anything
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Verifying;
        snap_.statusMessage = "正在校验 SHA-256 完整性...";
    }
    std::string actualSha;
    if (!sha256FileHex(zipDest, actualSha, &err)) {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Error;
        snap_.statusMessage = "校验失败";
        snap_.errorMessage = err;
        busy_.store(false, std::memory_order_release);
        return;
    }
    if (!expectedSha.empty() && toUpperAscii(actualSha) != toUpperAscii(expectedSha)) {
        std::error_code ec;
        std::filesystem::remove(zipDest, ec);
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Error;
        snap_.statusMessage = "SHA-256 校验不匹配，已中止更新";
        snap_.errorMessage = "expected " + expectedSha.substr(0, 16) + "... got " + actualSha.substr(0, 16) + "...";
        LOG_ERROR("updater") << "SHA-256 mismatch! expected=" << expectedSha << " actual=" << actualSha;
        busy_.store(false, std::memory_order_release);
        return;
    }

    // Extract safely to staging
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Extracting;
        snap_.statusMessage = "正在安全解压更新包...";
    }
#ifdef _WIN32
    if (!extractZipSafely(zipDest, extractDir, pythonExe, &err)) {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Error;
        snap_.statusMessage = "解压更新包失败";
        snap_.errorMessage = err;
        LOG_ERROR("updater") << "extract failed: " << err;
        busy_.store(false, std::memory_order_release);
        return;
    }
#else
    {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Error;
        snap_.statusMessage = "仅支持 Windows 热更新";
        busy_.store(false, std::memory_order_release);
        return;
    }
#endif

    const auto payloadRoot = unwrapExtractedRoot(extractDir);
    std::error_code ec;
    if (!std::filesystem::is_regular_file(payloadRoot / "config" / "version.json", ec)) {
        std::lock_guard<std::mutex> lock(mu_);
        snap_.state = HotUpdateState::Error;
        snap_.statusMessage = "更新包缺少 version.json，已拒绝应用";
        snap_.errorMessage = "invalid package layout";
        busy_.store(false, std::memory_order_release);
        return;
    }

    // Delete zip archive now that extracted tree is verified to save disk space
    std::filesystem::remove(zipDest, ec);

    {
        std::lock_guard<std::mutex> lock(mu_);
        stagedExtractedRoot_ = payloadRoot;
        snap_.state = HotUpdateState::ReadyToApply;
        snap_.statusMessage = "更新包校验就绪，点击重启并应用更新";
        snap_.errorMessage.clear();
    }
    LOG_INFO("updater") << "update staged & verified at " << payloadRoot.string();
    busy_.store(false, std::memory_order_release);
}

bool HotUpdater::launchApplyScript(std::uint32_t currentPid, bool relaunchViewer, std::string* error) {
#ifdef _WIN32
    std::filesystem::path installRoot, stageRoot;
    std::string fromVer, toVer, toRelId;
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (snap_.state != HotUpdateState::ReadyToApply || stagedExtractedRoot_.empty()) {
            if (error) *error = "no verified update is staged";
            return false;
        }
        installRoot = cfg_.installRoot;
        stageRoot = stagedExtractedRoot_;
        fromVer = snap_.localVersion;
        toVer = snap_.remoteVersion;
        toRelId = snap_.remoteReleaseId;
        snap_.state = HotUpdateState::Applying;
        snap_.statusMessage = "正在应用更新并重启...";
    }

    std::error_code ec;
    const auto tempDir = std::filesystem::temp_directory_path(ec);
    const auto scriptPath = tempDir / ("fsim_apply_update_" + std::to_string(currentPid) + ".ps1");

    {
        std::ofstream f(scriptPath, std::ios::binary | std::ios::trunc);
        if (!f) {
            if (error) *error = "cannot create applier script: " + scriptPath.string();
            return false;
        }
        // UTF-8 BOM so Windows PowerShell 5.1 handles non-ASCII install paths cleanly.
        f << "\xEF\xBB\xBF"
          << "$ErrorActionPreference = 'Stop'\n"
          << "$ViewerPid = " << currentPid << "\n"
          << "$InstallRoot = [System.IO.Path]::GetFullPath(" << quotePsSingle(installRoot.string()) << ")\n"
          << "$StageRoot = [System.IO.Path]::GetFullPath(" << quotePsSingle(stageRoot.string()) << ")\n"
          << "$BackupRoot = Join-Path $InstallRoot '.update\\backup'\n"
          << "$LogFile = Join-Path $InstallRoot '.update\\last_update.log'\n"
          << "$FromVer = " << quotePsSingle(fromVer) << "\n"
          << "$ToVer = " << quotePsSingle(toVer) << "\n"
          << "$ToRelId = " << quotePsSingle(toRelId) << "\n"
          << "$Relaunch = " << (relaunchViewer ? "$true" : "$false") << "\n"
          << "New-Item -ItemType Directory -Path (Split-Path -Parent $LogFile) -Force | Out-Null\n"
          << "function Write-Log([string]$m) { Add-Content -LiteralPath $LogFile -Value ('[' + (Get-Date -Format 's') + '] ' + $m) -Encoding UTF8 }\n"
          << "Set-Content -LiteralPath $LogFile -Value ('[' + (Get-Date -Format 's') + '] Starting hot-update ' + $FromVer + ' -> ' + $ToVer + ' (' + $ToRelId + ')') -Encoding UTF8\n"
          << "for ($i = 0; $i -lt 120; $i++) {\n"
          << "  if (-not (Get-Process -Id $ViewerPid -ErrorAction SilentlyContinue)) { break }\n"
          << "  Start-Sleep -Milliseconds 250\n"
          << "}\n"
          << "# Wait/clean any child python.exe still running inside $InstallRoot\n"
          << "for ($w = 0; $w -lt 20; $w++) {\n"
          << "  $kids = Get-CimInstance Win32_Process -Filter \"Name='python.exe' OR Name='flightsim-demo.exe'\" -ErrorAction SilentlyContinue | Where-Object { $_.ExecutablePath -and $_.ExecutablePath.StartsWith($InstallRoot, [System.StringComparison]::OrdinalIgnoreCase) }\n"
          << "  if (-not $kids) { break }\n"
          << "  if ($w -ge 8) { foreach ($k in $kids) { Stop-Process -Id $k.ProcessId -Force -ErrorAction SilentlyContinue } }\n"
          << "  Start-Sleep -Milliseconds 250\n"
          << "}\n"
          << "if (Test-Path -LiteralPath $BackupRoot) { Remove-Item -LiteralPath $BackupRoot -Recurse -Force -ErrorAction SilentlyContinue }\n"
          << "New-Item -ItemType Directory -Path $BackupRoot -Force | Out-Null\n"
          << "$backedUp = New-Object System.Collections.Generic.List[string]\n"
          << "$oldTracked = @()\n"
          << "$newTracked = New-Object 'System.Collections.Generic.HashSet[string]' ([System.StringComparer]::OrdinalIgnoreCase)\n"
          << "$oldIdxPath = Join-Path $InstallRoot 'config\\file-index.json'\n"
          << "$newIdxPath = Join-Path $StageRoot 'config\\file-index.json'\n"
          << "if ((Test-Path -LiteralPath $oldIdxPath) -and (Test-Path -LiteralPath $newIdxPath)) {\n"
          << "  try {\n"
          << "    $oldDoc = Get-Content -LiteralPath $oldIdxPath -Raw -Encoding UTF8 | ConvertFrom-Json\n"
          << "    $newDoc = Get-Content -LiteralPath $newIdxPath -Raw -Encoding UTF8 | ConvertFrom-Json\n"
          << "    if ($newDoc -and $newDoc.files) { foreach ($p in $newDoc.files.PSObject.Properties) { [void]$newTracked.Add($p.Name.Replace('/', '\\')) } }\n"
          << "    if ($oldDoc -and $oldDoc.files) { foreach ($p in $oldDoc.files.PSObject.Properties) { $oldTracked += $p.Name.Replace('/', '\\') } }\n"
          << "  } catch { $oldTracked = @() }\n"
          << "}\n"
          << "try {\n"
          << "  $files = Get-ChildItem -LiteralPath $StageRoot -Recurse -File\n"
          << "  $prefixLen = $StageRoot.TrimEnd('\\').Length + 1\n"
          << "  foreach ($src in $files) {\n"
          << "    $rel = $src.FullName.Substring($prefixLen)\n"
          << "    $relNorm = $rel.Replace('/', '\\')\n"
          << "    # Preserve user runtime caches, recordings, logs, and existing viewer.json preferences\n"
          << "    if ($relNorm -like 'maps\\server.arcgisonline.com\\*' -or $relNorm -like 'maps\\s3.amazonaws.com\\*' -or $relNorm -like 'logs\\*' -or $relNorm -like '.update\\*') { continue }\n"
          << "    if ($relNorm -match '^scenarios\\\\[^\\\\]+\\\\runs\\\\') { continue }\n"
          << "    $dst = Join-Path $InstallRoot $relNorm\n"
          << "    if ($relNorm -ieq 'config\\viewer.json' -and (Test-Path -LiteralPath $dst)) { continue }\n"
          << "    $dstDir = Split-Path -Parent $dst\n"
          << "    if ($dstDir -and -not (Test-Path -LiteralPath $dstDir)) { New-Item -ItemType Directory -Path $dstDir -Force | Out-Null }\n"
          << "    if (Test-Path -LiteralPath $dst) {\n"
          << "      $bak = Join-Path $BackupRoot $relNorm\n"
          << "      $bakDir = Split-Path -Parent $bak\n"
          << "      if ($bakDir) { New-Item -ItemType Directory -Path $bakDir -Force | Out-Null }\n"
          << "      Copy-Item -LiteralPath $dst -Destination $bak -Force\n"
          << "      $backedUp.Add($relNorm)\n"
          << "    }\n"
          << "    $copied = $false\n"
          << "    for ($try = 0; $try -lt 16; $try++) {\n"
          << "      try { Copy-Item -LiteralPath $src.FullName -Destination $dst -Force; $copied = $true; break }\n"
          << "      catch { Start-Sleep -Milliseconds 250 }\n"
          << "    }\n"
          << "    if (-not $copied) { throw ('Failed to overwrite locked file: ' + $relNorm) }\n"
          << "  }\n"
          << "  # Prune obsolete official release-tracked files removed in the new release (never touches user scenarios/runs/caches)\n"
          << "  $prunedCount = 0\n"
          << "  $protectedRoots = @('bin','config','logs','maps','python','runtime','scenarios','share','tools','.update')\n"
          << "  $pruneEmptyParents = {\n"
          << "    param([string]$dirPath)\n"
          << "    $cur = $dirPath\n"
          << "    while ($cur -and $cur.StartsWith($InstallRoot, [System.StringComparison]::OrdinalIgnoreCase) -and $cur.Length -gt $InstallRoot.Length) {\n"
          << "      $relDir = $cur.Substring($InstallRoot.TrimEnd('\\').Length + 1)\n"
          << "      if ($protectedRoots -contains $relDir.ToLowerInvariant()) { break }\n"
          << "      if ((Get-ChildItem -LiteralPath $cur -Force -ErrorAction SilentlyContinue | Measure-Object).Count -gt 0) { break }\n"
          << "      Remove-Item -LiteralPath $cur -Force -ErrorAction SilentlyContinue\n"
          << "      $cur = Split-Path -Parent $cur\n"
          << "    }\n"
          << "  }\n"
          << "  if ($oldTracked.Count -gt 0 -and $newTracked.Count -gt 0) {\n"
          << "    foreach ($oldRel in $oldTracked) {\n"
          << "      if ($newTracked.Contains($oldRel)) { continue }\n"
          << "      if ($oldRel -like 'maps\\*' -or $oldRel -like 'logs\\*' -or $oldRel -like '.update\\*' -or $oldRel -ieq 'config\\viewer.json') { continue }\n"
          << "      if ($oldRel -match '^scenarios\\\\[^\\\\]+\\\\runs\\\\') { continue }\n"
          << "      $oldDst = Join-Path $InstallRoot $oldRel\n"
          << "      if (Test-Path -LiteralPath $oldDst -PathType Leaf) {\n"
          << "        $bak = Join-Path $BackupRoot $oldRel\n"
          << "        $bakDir = Split-Path -Parent $bak\n"
          << "        if ($bakDir) { New-Item -ItemType Directory -Path $bakDir -Force | Out-Null }\n"
          << "        Copy-Item -LiteralPath $oldDst -Destination $bak -Force -ErrorAction SilentlyContinue\n"
          << "        $backedUp.Add($oldRel)\n"
          << "        Remove-Item -LiteralPath $oldDst -Force -ErrorAction SilentlyContinue\n"
          << "        & $pruneEmptyParents (Split-Path -Parent $oldDst)\n"
          << "        $prunedCount++\n"
          << "      }\n"
          << "    }\n"
          << "  }\n"
          << "  # Explicitly clean retired naval surface-warfare scenario/assets orphaned on earlier 1.2.x installs\n"
          << "  $retiredDirs = @('scenarios\\naval_ashm_strike','share\\flightsim\\aircraft\\agm84','share\\flightsim\\aircraft\\yj12','share\\flightsim\\aircraft\\sm6','share\\flightsim\\surface\\ddg_055','share\\flightsim\\surface\\ddg_burke')\n"
          << "  foreach ($rDir in $retiredDirs) {\n"
          << "    $fullDir = Join-Path $InstallRoot $rDir\n"
          << "    if (Test-Path -LiteralPath $fullDir) { Remove-Item -LiteralPath $fullDir -Recurse -Force -ErrorAction SilentlyContinue; $prunedCount++ }\n"
          << "  }\n"
          << "  $retiredFiles = @('share\\flightsim\\payloads\\an-spy-1d.json','share\\flightsim\\payloads\\mk41-vls.json','share\\flightsim\\payloads\\type-346a.json','share\\flightsim\\payloads\\type055-vls.json','share\\flightsim\\stores\\tactical\\agm-84.json','share\\flightsim\\stores\\tactical\\yj-12.json','share\\flightsim\\stores\\tactical\\sm-6.json')\n"
          << "  foreach ($rFile in $retiredFiles) {\n"
          << "    $fullFile = Join-Path $InstallRoot $rFile\n"
          << "    if (Test-Path -LiteralPath $fullFile) { Remove-Item -LiteralPath $fullFile -Force -ErrorAction SilentlyContinue; $prunedCount++ }\n"
          << "  }\n"
          << "  $flag = @{ fromVersion = $FromVer; toVersion = $ToVer; toReleaseId = $ToRelId; updatedAtUtc = (Get-Date).ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ssZ') } | ConvertTo-Json\n"
          << "  [System.IO.File]::WriteAllText((Join-Path $InstallRoot '.update\\just_updated.json'), $flag, (New-Object System.Text.UTF8Encoding($false)))\n"
          << "  $legacyCmd = Join-Path $InstallRoot 'run-viewer.cmd'\n"
          << "  if ((Test-Path -LiteralPath (Join-Path $InstallRoot 'Super-DDCCSS-WWorld.exe')) -and (Test-Path -LiteralPath $legacyCmd)) { Remove-Item -LiteralPath $legacyCmd -Force -ErrorAction SilentlyContinue }\n"
          << "  Remove-Item -LiteralPath (Join-Path $InstallRoot '.update\\staging') -Recurse -Force -ErrorAction SilentlyContinue\n"
          << "  Remove-Item -LiteralPath $BackupRoot -Recurse -Force -ErrorAction SilentlyContinue\n"
          << "  Write-Log ('SUCCESS: applied ' + $files.Count + ' files, pruned ' + $prunedCount + ' obsolete item(s)')\n"
          << "} catch {\n"
          << "  Write-Log ('ERROR: ' + $_.Exception.Message + ' - rolling back ' + $backedUp.Count + ' files')\n"
          << "  foreach ($relNorm in $backedUp) {\n"
          << "    $bak = Join-Path $BackupRoot $relNorm\n"
          << "    $dst = Join-Path $InstallRoot $relNorm\n"
          << "    if (Test-Path -LiteralPath $bak) { Copy-Item -LiteralPath $bak -Destination $dst -Force -ErrorAction SilentlyContinue }\n"
          << "  }\n"
          << "  exit 1\n"
          << "}\n"
          << "if ($Relaunch) {\n"
          << "  $launcherExe = Join-Path $InstallRoot 'Super-DDCCSS-WWorld.exe'\n"
          << "  $viewerExe = Join-Path $InstallRoot 'bin\\flightsim-viewer.exe'\n"
          << "  $exe = if (Test-Path -LiteralPath $launcherExe) { $launcherExe } else { $viewerExe }\n"
          << "  if (Test-Path -LiteralPath $exe) {\n"
          << "    Start-Process -FilePath $exe -WorkingDirectory $InstallRoot\n"
          << "  }\n"
          << "}\n"
          << "Remove-Item -LiteralPath $MyInvocation.MyCommand.Path -Force -ErrorAction SilentlyContinue\n";
    }

    wchar_t sysDirBuf[MAX_PATH] = {};
    std::filesystem::path psExe = L"powershell.exe";
    if (GetSystemDirectoryW(sysDirBuf, MAX_PATH) > 0) {
        const auto fullPs = std::filesystem::path(sysDirBuf) / L"WindowsPowerShell" / L"v1.0" / L"powershell.exe";
        if (std::filesystem::is_regular_file(fullPs, ec)) psExe = fullPs;
    }
    std::wstring cmd = L"\"" + psExe.wstring() + L"\" -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File \"" +
                       scriptPath.wstring() + L"\"";
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW;
    si.wShowWindow = SW_HIDE;
    PROCESS_INFORMATION pi{};
    // Never combine DETACHED_PROCESS with CREATE_NO_WINDOW (forbidden by CreateProcessW on Windows).
    const DWORD flags = CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP;
    if (!CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE,
                        flags, nullptr, nullptr, &si, &pi)) {
        if (error) *error = "failed to launch applier (" + std::to_string(GetLastError()) + ")";
        return false;
    }
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    LOG_INFO("updater") << "detached applier spawned: " << scriptPath.string();
    return true;
#else
    (void)currentPid;
    (void)relaunchViewer;
    if (error) *error = "hot-update apply is only implemented on Windows";
    return false;
#endif
}

HotUpdateSnapshot HotUpdater::snapshot() const {
    std::lock_guard<std::mutex> lock(mu_);
    return snap_;
}

} // namespace fsim::app
