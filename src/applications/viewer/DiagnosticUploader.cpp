#include "applications/viewer/DiagnosticUploader.h"

#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Http.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

#ifdef _WIN32
#    ifndef WIN32_LEAN_AND_MEAN
#        define WIN32_LEAN_AND_MEAN
#    endif
#    ifndef PSAPI_VERSION
#        define PSAPI_VERSION 2
#    endif
#    include <windows.h>
#    include <psapi.h>
#endif

namespace fsim::app {

namespace {

constexpr std::size_t kMaxLogRingLines = 4000u;
constexpr std::size_t kMaxFrameRingSamples = 3600u;
constexpr std::size_t kMaxStutterEvents = 128u;
constexpr int kMaxAutoUploadsPerSession = 3;

std::string utcIsoNow() {
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &now);
#else
    gmtime_r(&now, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", &tm);
    return buf;
}

std::string utcStampCompact() {
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &now);
#else
    gmtime_r(&now, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof buf, "%Y%m%d-%H%M%S", &tm);
    return buf;
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8u);
    for (char ch : s) {
        const auto c = static_cast<unsigned char>(ch);
        switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (c < 0x20u) {
                char buf[8];
                std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned>(c));
                out += buf;
            } else {
                out.push_back(static_cast<char>(c));
            }
            break;
        }
    }
    return out;
}

void sampleProcessMemoryMb(double& rssMb, double& peakRssMb) {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof(pmc))) {
        rssMb = static_cast<double>(pmc.WorkingSetSize) / (1024.0 * 1024.0);
        peakRssMb = static_cast<double>(pmc.PeakWorkingSetSize) / (1024.0 * 1024.0);
    }
#else
    (void)rssMb;
    (void)peakRssMb;
#endif
}

void sampleSystemHardware(unsigned& cpuCores, double& ramTotalMb, double& ramAvailMb, std::string& osInfo) {
    cpuCores = std::max(1u, std::thread::hardware_concurrency());
    ramTotalMb = 0.0;
    ramAvailMb = 0.0;
    osInfo = "Windows";
#ifdef _WIN32
    MEMORYSTATUSEX ms{};
    ms.dwLength = sizeof(ms);
    if (GlobalMemoryStatusEx(&ms)) {
        ramTotalMb = static_cast<double>(ms.ullTotalPhys) / (1024.0 * 1024.0);
        ramAvailMb = static_cast<double>(ms.ullAvailPhys) / (1024.0 * 1024.0);
    }
    HKEY key = nullptr;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, "SOFTWARE\\Microsoft\\Windows NT\\CurrentVersion", 0, KEY_READ, &key) == ERROR_SUCCESS) {
        char prod[128] = {}, build[64] = {}, disp[64] = {};
        DWORD sz = sizeof(prod);
        RegQueryValueExA(key, "ProductName", nullptr, nullptr, reinterpret_cast<LPBYTE>(prod), &sz);
        sz = sizeof(build);
        RegQueryValueExA(key, "CurrentBuildNumber", nullptr, nullptr, reinterpret_cast<LPBYTE>(build), &sz);
        sz = sizeof(disp);
        RegQueryValueExA(key, "DisplayVersion", nullptr, nullptr, reinterpret_cast<LPBYTE>(disp), &sz);
        RegCloseKey(key);
        std::ostringstream oss;
        oss << (prod[0] ? prod : "Windows");
        if (disp[0]) oss << " " << disp;
        if (build[0]) oss << " (Build " << build << ")";
        osInfo = oss.str();
    }
#endif
}

std::string readTailOfFile(const std::filesystem::path& path, std::size_t maxBytes) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return {};
    const auto sz = static_cast<std::size_t>(std::max<std::streamoff>(0, in.tellg()));
    const std::size_t start = (sz > maxBytes) ? (sz - maxBytes) : 0u;
    in.seekg(static_cast<std::streamoff>(start), std::ios::beg);
    std::string out(sz - start, '\0');
    in.read(out.data(), static_cast<std::streamsize>(out.size()));
    return out;
}

std::uint32_t crc32Bytes(const void* data, std::size_t len) noexcept {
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
    std::uint32_t c = 0xFFFFFFFFu;
    const auto* p = static_cast<const std::uint8_t*>(data);
    for (std::size_t i = 0; i < len; ++i) {
        c = kTable[(c ^ p[i]) & 0xFFu] ^ (c >> 8u);
    }
    return c ^ 0xFFFFFFFFu;
}

void writeU16(std::ostream& os, std::uint16_t v) {
    char b[2] = {static_cast<char>(v & 0xFFu), static_cast<char>((v >> 8u) & 0xFFu)};
    os.write(b, 2);
}

void writeU32(std::ostream& os, std::uint32_t v) {
    char b[4] = {
        static_cast<char>(v & 0xFFu),
        static_cast<char>((v >> 8u) & 0xFFu),
        static_cast<char>((v >> 16u) & 0xFFu),
        static_cast<char>((v >> 24u) & 0xFFu),
    };
    os.write(b, 4);
}

#ifdef _WIN32
bool compressDirectoryToZipWithPython(const std::filesystem::path& pythonExe,
                                      const std::filesystem::path& sourceDir,
                                      const std::filesystem::path& outZip) {
    std::error_code ec;
    if (pythonExe.empty() || !std::filesystem::is_regular_file(pythonExe, ec)) return false;
    const auto helper = sourceDir / "_pack_diag.py";
    {
        std::ofstream f(helper, std::ios::binary | std::ios::trunc);
        f << "import sys, zipfile\n"
             "from pathlib import Path\n"
             "src = Path(sys.argv[1])\n"
             "out = Path(sys.argv[2])\n"
             "with zipfile.ZipFile(out, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:\n"
             "    for p in sorted(src.rglob('*')):\n"
             "        if p.is_file() and p.name != '_pack_diag.py':\n"
             "            zf.write(p, p.relative_to(src).as_posix())\n";
    }
    std::wstring cmd = L"\"" + pythonExe.wstring() + L"\" \"" + helper.wstring() + L"\" \"" +
                       sourceDir.wstring() + L"\" \"" + outZip.wstring() + L"\"";
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW;
    si.wShowWindow = SW_HIDE;
    PROCESS_INFORMATION pi{};
    if (!CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) {
        std::filesystem::remove(helper, ec);
        return false;
    }
    const DWORD waitRes = WaitForSingleObject(pi.hProcess, 30000);
    DWORD code = 1;
    if (waitRes == WAIT_OBJECT_0) GetExitCodeProcess(pi.hProcess, &code);
    else TerminateProcess(pi.hProcess, 1);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    std::filesystem::remove(helper, ec);
    return waitRes == WAIT_OBJECT_0 && code == 0 && std::filesystem::is_regular_file(outZip, ec);
}
#endif

} // namespace

DiagnosticUploader::DiagnosticUploader() = default;

DiagnosticUploader::~DiagnosticUploader() {
    shutdown();
}

void DiagnosticUploader::joinWorker() {
    if (worker_.joinable()) worker_.join();
}

void DiagnosticUploader::initialize(const DiagnosticConfig& cfg) {
    {
        std::lock_guard<std::mutex> lock(mu_);
        cfg_ = cfg;
        status_.autoUploadEnabled = cfg_.autoUpload;
        std::error_code ec;
        std::filesystem::create_directories(cfg_.logsDir, ec);
        sessionLogPath_ = cfg_.logsDir / "viewer-session.log";
        prevSessionLogPath_ = cfg_.logsDir / "viewer-session.prev.log";
        if (std::filesystem::is_regular_file(sessionLogPath_, ec)) {
            std::filesystem::remove(prevSessionLogPath_, ec);
            std::filesystem::rename(sessionLogPath_, prevSessionLogPath_, ec);
        }
        std::ofstream initOut(sessionLogPath_, std::ios::binary | std::ios::trunc);
        if (initOut) {
            initOut << "[" << utcIsoNow() << "] [info] diag: session log initialized\n";
        }
    }

    initialized_.store(true, std::memory_order_release);
    stopRequested_.store(false, std::memory_order_relaxed);

    // Tee every fsim::log record to BOTH stderr (preserving existing viewer.log/console output)
    // and our rolling diagnostic buffer + persistent session log file.
    log::setSink([this](const log::Record& r) {
        std::fprintf(stderr, "[%s] %.*s: %.*s\n", log::levelName(r.level),
                     static_cast<int>(r.category.size()), r.category.data(),
                     static_cast<int>(r.message.size()), r.message.data());
        if (initialized_.load(std::memory_order_acquire)) {
            appendLogLine(static_cast<int>(r.level), std::string(r.category), std::string(r.message));
        }
    });
}

void DiagnosticUploader::shutdown() {
    stopRequested_.store(true, std::memory_order_relaxed);
    if (initialized_.exchange(false, std::memory_order_acq_rel)) {
        log::setSink(nullptr); // restore default stderr sink before destroying this object
    }
    joinWorker();
}

void DiagnosticUploader::appendLogLine(int level, const std::string& category, const std::string& message) {
    const auto lvl = static_cast<log::Level>(level);
    const std::string line = "[" + utcIsoNow() + "] [" + log::levelName(lvl) + "] " + category + ": " + message;
    std::lock_guard<std::mutex> lock(mu_);
    logRing_.push_back(line);
    if (logRing_.size() > kMaxLogRingLines) logRing_.pop_front();
    if (!sessionLogPath_.empty()) {
        std::ofstream out(sessionLogPath_, std::ios::binary | std::ios::app);
        if (out) {
            out << line << "\n";
        }
    }
}

void DiagnosticUploader::recordFrameSample(double wallSeconds,
                                           double simTimeS,
                                           double frameMs,
                                           double fps,
                                           std::size_t entityCount,
                                           std::size_t carrierCount,
                                           double cameraDistM,
                                           const std::string& scenarioId,
                                           const std::string& focusedEntity,
                                           double advanceMs,
                                           double updateMs,
                                           double recordMs,
                                           double presentMs) {
    bool triggerAutoStutter = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (scenarioId != lastScenarioId_) {
            lastScenarioId_ = scenarioId;
            scenarioEnteredWallS_ = wallSeconds;
            recentSevereHitchWallS_.clear();
        }
        if (wallSeconds - lastRssSampleWallS_ >= 2.0) {
            sampleProcessMemoryMb(cachedRssMb_, cachedPeakRssMb_);
            lastRssSampleWallS_ = wallSeconds;
        }

        const FrameSample s{
            wallSeconds,
            simTimeS,
            frameMs,
            fps,
            static_cast<std::uint32_t>(entityCount),
            static_cast<std::uint32_t>(carrierCount),
            cameraDistM,
            cachedRssMb_,
            advanceMs,
            updateMs,
            recordMs,
            presentMs,
        };
        frameRing_.push_back(s);
        if (frameRing_.size() > kMaxFrameRingSamples) frameRing_.pop_front();

        // Always expire severe hitches outside the sliding 30 s window on every frame so
        // stale bursts from 15 minutes earlier can never re-trigger an auto_stutter upload.
        while (!recentSevereHitchWallS_.empty() &&
               (wallSeconds - recentSevereHitchWallS_.front()) > 30.0) {
            recentSevereHitchWallS_.pop_front();
        }

        const bool warmedUp = (wallSeconds - scenarioEnteredWallS_) >= 6.0 && wallSeconds >= 8.0;
        if (warmedUp) {
            if (frameMs >= 50.0) ++hitchCount50ms_;
            if (frameMs >= 100.0) ++hitchCount100ms_;
            if (frameMs >= 250.0) {
                ++hitchCount250ms_;
                recentSevereHitchWallS_.push_back(wallSeconds);
            }
            if (frameMs >= 120.0) {
                StutterEvent ev{};
                ev.wallS = wallSeconds;
                ev.simTimeS = simTimeS;
                ev.frameMs = frameMs;
                ev.advanceMs = advanceMs;
                ev.updateMs = updateMs;
                ev.recordMs = recordMs;
                ev.presentMs = presentMs;
                ev.entities = static_cast<std::uint32_t>(entityCount);
                ev.camDistM = cameraDistM;
                ev.rssMb = cachedRssMb_;
                ev.scenarioId = scenarioId;
                ev.focusedEntity = focusedEntity;
                const std::size_t nTail = std::min<std::size_t>(3u, logRing_.size());
                for (std::size_t i = logRing_.size() - nTail; i < logRing_.size(); ++i) {
                    if (!ev.recentLogTail.empty()) ev.recentLogTail += " | ";
                    ev.recentLogTail += logRing_[i];
                }
                stutterEvents_.push_back(std::move(ev));
                if (stutterEvents_.size() > kMaxStutterEvents) stutterEvents_.pop_front();
            }

            // Automatic stutter diagnostic trigger:
            // >= 5 severe hitches (>250ms) within 30s OR a single 1500..10000ms main-thread stall
            // during active 3-D simulation (ignoring OS sleep/minimize/modal titlebar drag >10s
            // and idle 2-D Scenario Hub frames).
            const bool activeSim = (entityCount > 0u || simTimeS > 0.05);
            const bool genuineStall = (frameMs >= 1500.0 && frameMs < 10000.0);
            if (activeSim &&
                status_.autoUploadEnabled &&
                status_.autoUploadCount < kMaxAutoUploadsPerSession &&
                (wallSeconds - lastAutoStutterUploadWallS_) >= 900.0 &&
                (recentSevereHitchWallS_.size() >= 5u || genuineStall)) {
                lastAutoStutterUploadWallS_ = wallSeconds;
                triggerAutoStutter = true;
            }
        }

        status_.fpsNow = fps;
        status_.rssMb = cachedRssMb_;
        status_.hitchCount100ms = hitchCount100ms_;
        status_.hitchCount250ms = hitchCount250ms_;

        // Recompute percentiles ~once per second to keep frame loop O(1)
        if ((frameRing_.size() % 60u) == 0u || frameRing_.size() == 15u) {
            double p50 = 0.0, p5 = 0.0, p1 = 0.0, ms50 = 0.0, ms95 = 0.0, ms99 = 0.0, msMax = 0.0;
            recomputePerfStatsLocked(p50, p5, p1, ms50, ms95, ms99, msMax);
            status_.fpsP50 = p50;
            status_.fpsP1 = p1;
            status_.frameMsP99 = ms99;
            status_.frameMsMax = msMax;
        }
    }

    if (triggerAutoStutter) {
        LOG_WARN("diag") << "severe stutter detected (frameMs=" << frameMs << "), auto-uploading diagnostic bundle";
        uploadBundleAsync("auto_stutter", "自动检测到严重卡顿/掉帧");
    }
}

void DiagnosticUploader::recomputePerfStatsLocked(double& fpsP50, double& fpsP5, double& fpsP1,
                                                  double& msP50, double& msP95, double& msP99,
                                                  double& msMax) const {
    if (frameRing_.empty()) {
        fpsP50 = fpsP5 = fpsP1 = msP50 = msP95 = msP99 = msMax = 0.0;
        return;
    }
    std::vector<double> ms;
    ms.reserve(frameRing_.size());
    for (const auto& f : frameRing_) {
        if (std::isfinite(f.frameMs) && f.frameMs > 0.01) ms.push_back(f.frameMs);
    }
    if (ms.empty()) {
        fpsP50 = fpsP5 = fpsP1 = msP50 = msP95 = msP99 = msMax = 0.0;
        return;
    }
    std::sort(ms.begin(), ms.end());
    auto pct = [&](double q) -> double {
        const std::size_t idx = std::min(ms.size() - 1u, static_cast<std::size_t>(std::floor(q * static_cast<double>(ms.size() - 1u))));
        return ms[idx];
    };
    msP50 = pct(0.50);
    msP95 = pct(0.95);
    msP99 = pct(0.99);
    msMax = ms.back();
    fpsP50 = msP50 > 0.01 ? (1000.0 / msP50) : 0.0;
    fpsP5 = msP95 > 0.01 ? (1000.0 / msP95) : 0.0;
    fpsP1 = msP99 > 0.01 ? (1000.0 / msP99) : 0.0;
}

void DiagnosticUploader::updateContext(const DiagnosticRuntimeContext& ctx) {
    std::lock_guard<std::mutex> lock(mu_);
    ctx_ = ctx;
}

void DiagnosticUploader::setAutoUploadEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mu_);
    status_.autoUploadEnabled = enabled;
    cfg_.autoUpload = enabled;
}

void DiagnosticUploader::checkPreviousCrashAsync() {
    std::filesystem::path newestCrash;
    std::filesystem::file_time_type newestTime{};
    bool autoEn = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        autoEn = status_.autoUploadEnabled;
        std::error_code ec;
        if (std::filesystem::is_directory(cfg_.crashDir, ec)) {
            auto consider = [&](const std::filesystem::path& p, std::filesystem::file_time_type mt) {
                const auto marker = std::filesystem::path(p.string() + ".uploaded");
                if (std::filesystem::exists(marker, ec)) return;
                if (newestCrash.empty() || mt > newestTime) {
                    newestCrash = p;
                    newestTime = mt;
                }
            };
            // Prefer .dmp entries (which carry companion .crash.txt), and also detect standalone .crash.txt.
            for (const auto& entry : std::filesystem::directory_iterator(cfg_.crashDir, ec)) {
                if (!entry.is_regular_file(ec)) continue;
                const std::string fname = entry.path().filename().string();
                if (entry.path().extension() == ".dmp") {
                    consider(entry.path(), entry.last_write_time(ec));
                } else if (fname.size() > 10u && fname.compare(fname.size() - 10u, 10u, ".crash.txt") == 0) {
                    // Skip if a sibling .dmp exists and will be picked up (or was already uploaded).
                    auto siblingDmp = entry.path().parent_path() / (fname.substr(0, fname.size() - 10u) + ".dmp");
                    if (!std::filesystem::exists(siblingDmp, ec)) {
                        consider(entry.path(), entry.last_write_time(ec));
                    }
                }
            }
        }
        status_.pendingCrashDumpFound = !newestCrash.empty();
    }

    if (!newestCrash.empty() && autoEn) {
        LOG_INFO("diag") << "un-uploaded crash dump detected: " << newestCrash.string();
        uploadBundleAsync("auto_crash", "检测到上次异常崩溃转储，自动上传诊断包", newestCrash);
    }
}

void DiagnosticUploader::notifyPythonScenarioError(const std::string& summaryLine) {
    bool shouldUpload = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        const double nowWall = frameRing_.empty() ? 0.0 : frameRing_.back().wallS;
        if (status_.autoUploadEnabled &&
            status_.autoUploadCount < kMaxAutoUploadsPerSession &&
            (nowWall - lastAutoPyErrUploadWallS_) >= 600.0) {
            lastAutoPyErrUploadWallS_ = nowWall;
            shouldUpload = true;
        }
    }
    if (shouldUpload) {
        uploadBundleAsync("auto_python_error", "实时场景脚本异常: " + summaryLine.substr(0, 160));
    }
}

bool DiagnosticUploader::uploadBundleAsync(const std::string& trigger,
                                           const std::string& userNote,
                                           const std::filesystem::path& crashDumpPath) {
    if (uploading_.exchange(true, std::memory_order_acq_rel)) return false;
    joinWorker();
    {
        std::lock_guard<std::mutex> lock(mu_);
        status_.uploading = true;
        status_.lastTrigger = trigger;
        status_.lastErrorMessage.clear();
        status_.lastStatusMessage = (trigger == "manual")
            ? "正在打包并上传完整诊断日志..."
            : "正在自动上传诊断日志...";
    }
    worker_ = std::thread([this, trigger, userNote, crashDumpPath]() {
        uploadWorker(trigger, userNote, crashDumpPath);
    });
    return true;
}

bool DiagnosticUploader::writeUncompressedZip(const std::filesystem::path& outZip,
                                              const std::vector<std::pair<std::string, std::string>>& entries,
                                              std::string* error) {
    std::ofstream out(outZip, std::ios::binary | std::ios::trunc);
    if (!out) {
        if (error) *error = "cannot create zip: " + outZip.string();
        return false;
    }

    struct CentralRec {
        std::string name;
        std::uint32_t crc = 0;
        std::uint32_t size = 0;
        std::uint32_t localOffset = 0;
    };
    std::vector<CentralRec> records;
    records.reserve(entries.size());

    for (const auto& [name, content] : entries) {
        const std::uint32_t offset = static_cast<std::uint32_t>(out.tellp());
        const std::uint32_t sz = static_cast<std::uint32_t>(content.size());
        const std::uint32_t crc = crc32Bytes(content.data(), content.size());

        // Local file header (STORE method = 0)
        writeU32(out, 0x04034b50u);
        writeU16(out, 20u);
        writeU16(out, 0x0800u); // UTF-8 filename flag
        writeU16(out, 0u);      // STORE
        writeU16(out, 0u);
        writeU16(out, 0u);
        writeU32(out, crc);
        writeU32(out, sz);
        writeU32(out, sz);
        writeU16(out, static_cast<std::uint16_t>(name.size()));
        writeU16(out, 0u);
        out.write(name.data(), static_cast<std::streamsize>(name.size()));
        if (sz > 0) out.write(content.data(), static_cast<std::streamsize>(sz));

        records.push_back(CentralRec{name, crc, sz, offset});
    }

    const std::uint32_t cdOffset = static_cast<std::uint32_t>(out.tellp());
    for (const auto& r : records) {
        writeU32(out, 0x02014b50u);
        writeU16(out, 20u);
        writeU16(out, 20u);
        writeU16(out, 0x0800u);
        writeU16(out, 0u);
        writeU16(out, 0u);
        writeU16(out, 0u);
        writeU32(out, r.crc);
        writeU32(out, r.size);
        writeU32(out, r.size);
        writeU16(out, static_cast<std::uint16_t>(r.name.size()));
        writeU16(out, 0u);
        writeU16(out, 0u);
        writeU16(out, 0u);
        writeU16(out, 0u);
        writeU32(out, 0u);
        writeU32(out, r.localOffset);
        out.write(r.name.data(), static_cast<std::streamsize>(r.name.size()));
    }
    const std::uint32_t cdSize = static_cast<std::uint32_t>(out.tellp()) - cdOffset;

    // End of central directory
    writeU32(out, 0x06054b50u);
    writeU16(out, 0u);
    writeU16(out, 0u);
    writeU16(out, static_cast<std::uint16_t>(records.size()));
    writeU16(out, static_cast<std::uint16_t>(records.size()));
    writeU32(out, cdSize);
    writeU32(out, cdOffset);
    writeU16(out, 0u);

    out.flush();
    return static_cast<bool>(out);
}

void DiagnosticUploader::uploadWorker(std::string trigger, std::string userNote, std::filesystem::path crashDumpPath) {
    DiagnosticConfig cfgCopy;
    DiagnosticRuntimeContext ctxCopy;
    std::vector<std::string> logLines;
    std::vector<FrameSample> frames;
    std::vector<StutterEvent> stutters;
    std::filesystem::path prevLogPath;
    double fpsP50 = 0.0, fpsP5 = 0.0, fpsP1 = 0.0, msP50 = 0.0, msP95 = 0.0, msP99 = 0.0, msMax = 0.0;
    double rssMb = 0.0, peakRssMb = 0.0;
    std::uint32_t h50 = 0, h100 = 0, h250 = 0;

    {
        std::lock_guard<std::mutex> lock(mu_);
        cfgCopy = cfg_;
        ctxCopy = ctx_;
        prevLogPath = prevSessionLogPath_;
        logLines.assign(logRing_.begin(), logRing_.end());
        frames.assign(frameRing_.begin(), frameRing_.end());
        stutters.assign(stutterEvents_.begin(), stutterEvents_.end());
        recomputePerfStatsLocked(fpsP50, fpsP5, fpsP1, msP50, msP95, msP99, msMax);
        sampleProcessMemoryMb(rssMb, peakRssMb);
        h50 = hitchCount50ms_;
        h100 = hitchCount100ms_;
        h250 = hitchCount250ms_;
    }

    unsigned cpuCores = 1;
    double ramTotalMb = 0.0, ramAvailMb = 0.0;
    std::string osInfo;
    sampleSystemHardware(cpuCores, ramTotalMb, ramAvailMb, osInfo);

    // 1. Build summary.json
    std::ostringstream sum;
    sum << std::fixed << std::setprecision(2);
    sum << "{\n"
        << "  \"schemaVersion\": 1,\n"
        << "  \"createdAtUtc\": \"" << utcIsoNow() << "\",\n"
        << "  \"trigger\": \"" << jsonEscape(trigger) << "\",\n"
        << "  \"userNote\": \"" << jsonEscape(userNote) << "\",\n"
        << "  \"version\": \"" << jsonEscape(ctxCopy.version) << "\",\n"
        << "  \"releaseId\": \"" << jsonEscape(ctxCopy.releaseId) << "\",\n"
        << "  \"buildNumber\": " << ctxCopy.buildNumber << ",\n"
        << "  \"gitCommit\": \"" << jsonEscape(ctxCopy.gitCommit) << "\",\n"
        << "  \"isStandaloneInstall\": " << (ctxCopy.isStandaloneInstall ? "true" : "false") << ",\n"
        << "  \"os\": \"" << jsonEscape(osInfo) << "\",\n"
        << "  \"cpuCores\": " << cpuCores << ",\n"
        << "  \"ramTotalMb\": " << ramTotalMb << ",\n"
        << "  \"ramAvailMb\": " << ramAvailMb << ",\n"
        << "  \"gpu\": \"" << jsonEscape(ctxCopy.gpuName) << "\",\n"
        << "  \"renderWidth\": " << ctxCopy.renderWidth << ",\n"
        << "  \"renderHeight\": " << ctxCopy.renderHeight << ",\n"
        << "  \"activeScenarioId\": \"" << jsonEscape(ctxCopy.activeScenarioId) << "\",\n"
        << "  \"activeScenarioTitle\": \"" << jsonEscape(ctxCopy.activeScenarioTitle) << "\",\n"
        << "  \"simTimeS\": " << ctxCopy.simTimeS << ",\n"
        << "  \"seed\": " << ctxCopy.seed << ",\n"
        << "  \"viewMode\": \"" << jsonEscape(ctxCopy.viewMode) << "\",\n"
        << "  \"weather\": \"" << jsonEscape(ctxCopy.weather) << "\",\n"
        << "  \"seaState\": " << ctxCopy.seaState << ",\n"
        << "  \"entityCount\": " << ctxCopy.entityCount << ",\n"
        << "  \"carrierCount\": " << ctxCopy.carrierCount << ",\n"
        << "  \"focusedEntity\": \"" << jsonEscape(ctxCopy.focusedEntity) << "\",\n"
        << "  \"cameraDistM\": " << ctxCopy.cameraDistM << ",\n"
        << "  \"perf\": {\n"
        << "    \"sampleCount\": " << frames.size() << ",\n"
        << "    \"fpsP50\": " << fpsP50 << ",\n"
        << "    \"fpsP5\": " << fpsP5 << ",\n"
        << "    \"fpsP1\": " << fpsP1 << ",\n"
        << "    \"frameMsP50\": " << msP50 << ",\n"
        << "    \"frameMsP95\": " << msP95 << ",\n"
        << "    \"frameMsP99\": " << msP99 << ",\n"
        << "    \"frameMsMax\": " << msMax << ",\n"
        << "    \"hitchCount50ms\": " << h50 << ",\n"
        << "    \"hitchCount100ms\": " << h100 << ",\n"
        << "    \"hitchCount250ms\": " << h250 << ",\n"
        << "    \"rssMb\": " << rssMb << ",\n"
        << "    \"peakRssMb\": " << peakRssMb << "\n"
        << "  },\n"
        << "  \"entities\": [";
    for (std::size_t i = 0; i < ctxCopy.entitySummaryLines.size(); ++i) {
        if (i > 0) sum << ", ";
        sum << "\"" << jsonEscape(ctxCopy.entitySummaryLines[i]) << "\"";
    }
    sum << "]\n}\n";

    // 2. Build perf_frames.csv
    std::ostringstream csv;
    csv << std::fixed << std::setprecision(3);
    csv << "wall_s,sim_time_s,frame_ms,fps,entities,carriers,cam_dist_m,rss_mb,adv_ms,upd_ms,rec_ms,pres_ms\n";
    for (const auto& f : frames) {
        csv << f.wallS << "," << f.simTimeS << "," << f.frameMs << "," << f.fps << ","
            << f.entities << "," << f.carriers << "," << f.camDistM << "," << f.rssMb << ","
            << f.advanceMs << "," << f.updateMs << "," << f.recordMs << "," << f.presentMs << "\n";
    }

    // 3. Build stutter_events.json
    std::ostringstream stJson;
    stJson << std::fixed << std::setprecision(2) << "[\n";
    for (std::size_t i = 0; i < stutters.size(); ++i) {
        const auto& ev = stutters[i];
        stJson << "  {\"wallS\": " << ev.wallS << ", \"simTimeS\": " << ev.simTimeS
               << ", \"frameMs\": " << ev.frameMs
               << ", \"advMs\": " << ev.advanceMs << ", \"updMs\": " << ev.updateMs
               << ", \"recMs\": " << ev.recordMs << ", \"presMs\": " << ev.presentMs
               << ", \"entities\": " << ev.entities
               << ", \"camDistM\": " << ev.camDistM << ", \"rssMb\": " << ev.rssMb
               << ", \"scenario\": \"" << jsonEscape(ev.scenarioId) << "\""
               << ", \"focused\": \"" << jsonEscape(ev.focusedEntity) << "\""
               << ", \"logTail\": \"" << jsonEscape(ev.recentLogTail) << "\"}"
               << (i + 1u < stutters.size() ? ",\n" : "\n");
    }
    stJson << "]\n";

    // 4. Build viewer.log (ring buffer)
    std::ostringstream vlog;
    for (const auto& l : logLines) vlog << l << "\n";

    // 5. Build runtime_events.log
    std::ostringstream evLog;
    for (const auto& l : ctxCopy.runtimeEventLines) evLog << l << "\n";

    // Prepare bundle entries
    std::vector<std::pair<std::string, std::string>> entries;
    entries.emplace_back("summary.json", sum.str());
    entries.emplace_back("perf_frames.csv", csv.str());
    entries.emplace_back("stutter_events.json", stJson.str());
    entries.emplace_back("viewer.log", vlog.str());
    if (!ctxCopy.pythonConsoleText.empty()) {
        entries.emplace_back("python_live_console.log", ctxCopy.pythonConsoleText);
    }
    if (!ctxCopy.runtimeEventLines.empty()) {
        entries.emplace_back("runtime_events.log", evLog.str());
    }
    std::error_code ec;
    const auto cfgViewer = cfgCopy.installRoot / "config" / "viewer.json";
    if (std::filesystem::is_regular_file(cfgViewer, ec)) {
        entries.emplace_back("config_viewer.json", readTailOfFile(cfgViewer, 64u * 1024u));
    }
    const auto cfgVersion = cfgCopy.installRoot / "config" / "version.json";
    if (std::filesystem::is_regular_file(cfgVersion, ec)) {
        entries.emplace_back("config_version.json", readTailOfFile(cfgVersion, 32u * 1024u));
    }
    const auto rawViewerLog = cfgCopy.logsDir / "viewer.log";
    if (std::filesystem::is_regular_file(rawViewerLog, ec)) {
        const std::string tail = readTailOfFile(rawViewerLog, 512u * 1024u);
        if (!tail.empty()) entries.emplace_back("viewer_raw_tail.log", tail);
    }
    if (!prevLogPath.empty() && std::filesystem::is_regular_file(prevLogPath, ec)) {
        const std::string prevTail = readTailOfFile(prevLogPath, 512u * 1024u);
        if (!prevTail.empty()) entries.emplace_back("previous_session.log", prevTail);
    }
    const auto lastUpdLog = cfgCopy.installRoot / ".update" / "last_update.log";
    if (std::filesystem::is_regular_file(lastUpdLog, ec)) {
        entries.emplace_back("last_update.log", readTailOfFile(lastUpdLog, 64u * 1024u));
    }
    std::filesystem::path crashReportPath;
    if (!crashDumpPath.empty()) {
        const std::string fname = crashDumpPath.filename().string();
        if (fname.size() > 10u && fname.compare(fname.size() - 10u, 10u, ".crash.txt") == 0) {
            crashReportPath = crashDumpPath;
        } else if (crashDumpPath.extension() == ".dmp") {
            crashReportPath = crashDumpPath.parent_path() / (crashDumpPath.stem().string() + ".crash.txt");
        }
    } else if (!cfgCopy.crashDir.empty() && std::filesystem::is_directory(cfgCopy.crashDir, ec)) {
        // On manual diagnostic uploads, also attach the most recent native crash text report if present.
        std::filesystem::file_time_type newestReportTime{};
        for (const auto& entry : std::filesystem::directory_iterator(cfgCopy.crashDir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const std::string fname = entry.path().filename().string();
            if (fname.size() > 10u && fname.compare(fname.size() - 10u, 10u, ".crash.txt") == 0) {
                const auto mt = entry.last_write_time(ec);
                if (crashReportPath.empty() || mt > newestReportTime) {
                    crashReportPath = entry.path();
                    newestReportTime = mt;
                }
            }
        }
    }
    if (!crashReportPath.empty() && std::filesystem::is_regular_file(crashReportPath, ec)) {
        const std::string rep = readTailOfFile(crashReportPath, 1024u * 1024u);
        if (!rep.empty()) {
            entries.emplace_back("crash/" + crashReportPath.filename().string(), rep);
        }
    }
    if (!crashDumpPath.empty() && crashDumpPath.extension() == ".dmp" &&
        std::filesystem::is_regular_file(crashDumpPath, ec)) {
        const auto dmpSize = std::filesystem::file_size(crashDumpPath, ec);
        constexpr std::uintmax_t kMaxCrashDumpAttachBytes = 12u * 1024u * 1024u;
        if (!ec && dmpSize > 0 && dmpSize <= kMaxCrashDumpAttachBytes) {
            std::ifstream df(crashDumpPath, std::ios::binary);
            if (df) {
                std::string bytes(static_cast<std::size_t>(dmpSize), '\0');
                df.read(bytes.data(), static_cast<std::streamsize>(dmpSize));
                entries.emplace_back("crash/" + crashDumpPath.filename().string(), std::move(bytes));
            }
        } else if (!ec && dmpSize > kMaxCrashDumpAttachBytes) {
            std::ostringstream note;
            note << "minidump omitted due to upload size cap: file=" << crashDumpPath.filename().string()
                 << " bytes=" << dmpSize << " limit=" << kMaxCrashDumpAttachBytes << "\n";
            entries.emplace_back("crash/minidump_omitted.txt", note.str());
        }
    }

    // Write local diagnostic ZIP (prefer Python DEFLATE compression for 10-20x smaller upload)
    std::filesystem::create_directories(cfgCopy.logsDir, ec);
    const std::string stamp = utcStampCompact();
    const auto localZip = cfgCopy.logsDir / ("diag-" + stamp + "-" + trigger + ".zip");
    const auto stageDir = cfgCopy.logsDir / (".diag_stage_" + stamp);
    bool zipReady = false;

#ifdef _WIN32
    if (!cfgCopy.pythonExecutable.empty() && std::filesystem::is_regular_file(cfgCopy.pythonExecutable, ec)) {
        std::filesystem::remove_all(stageDir, ec);
        for (const auto& [name, content] : entries) {
            const auto outP = stageDir / std::filesystem::path(name);
            if (outP.has_parent_path()) std::filesystem::create_directories(outP.parent_path(), ec);
            std::ofstream f(outP, std::ios::binary | std::ios::trunc);
            if (f && !content.empty()) f.write(content.data(), static_cast<std::streamsize>(content.size()));
        }
        zipReady = compressDirectoryToZipWithPython(cfgCopy.pythonExecutable, stageDir, localZip);
        std::filesystem::remove_all(stageDir, ec);
    }
#endif
    if (!zipReady) {
        std::string zErr;
        zipReady = writeUncompressedZip(localZip, entries, &zErr);
    }

    if (!zipReady) {
        std::lock_guard<std::mutex> lock(mu_);
        status_.uploading = false;
        status_.lastUploadOk = false;
        status_.lastStatusMessage = "打包诊断日志失败";
        status_.lastErrorMessage = "failed to write diagnostic zip";
        uploading_.store(false, std::memory_order_release);
        return;
    }

    // Read ZIP bytes and POST to server
    std::vector<std::uint8_t> payload;
    {
        std::ifstream zin(localZip, std::ios::binary | std::ios::ate);
        if (zin) {
            const auto sz = static_cast<std::size_t>(std::max<std::streamoff>(0, zin.tellg()));
            zin.seekg(0, std::ios::beg);
            payload.resize(sz);
            if (sz > 0) zin.read(reinterpret_cast<char*>(payload.data()), static_cast<std::streamsize>(sz));
        }
    }

    std::vector<platform::HttpHeader> headers = {
        {"X-Fsim-Log-Token", cfgCopy.uploadToken},
        {"X-Fsim-Trigger", trigger},
        {"X-Fsim-Version", ctxCopy.version},
    };
    std::vector<std::uint8_t> respBody;
    std::string httpErr;
    const bool ok = !payload.empty() &&
                    platform::httpPost(cfgCopy.uploadUrl, "application/zip", headers, payload, respBody, &httpErr, 30000);

    std::string bundleId;
    if (ok) {
        try {
            const std::string respTxt(reinterpret_cast<const char*>(respBody.data()), respBody.size());
            const auto doc = core::Json::parse(respTxt, "upload-log response");
            bundleId = doc.string("bundleId", "");
        } catch (...) {
        }
        if (!crashDumpPath.empty()) {
            std::ofstream mark(crashDumpPath.string() + ".uploaded", std::ios::binary | std::ios::trunc);
            if (mark) mark << bundleId << "\n";
            if (!crashReportPath.empty() && crashReportPath != crashDumpPath &&
                std::filesystem::is_regular_file(crashReportPath, ec)) {
                std::ofstream rmark(crashReportPath.string() + ".uploaded", std::ios::binary | std::ios::trunc);
                if (rmark) rmark << bundleId << "\n";
            }
        }
    }

    // Keep at most 10 local diagnostic zip copies so logs/ stays tidy
    {
        std::vector<std::filesystem::path> localZips;
        for (const auto& e : std::filesystem::directory_iterator(cfgCopy.logsDir, ec)) {
            if (e.is_regular_file(ec) && e.path().extension() == ".zip" &&
                e.path().filename().string().rfind("diag-", 0) == 0) {
                localZips.push_back(e.path());
            }
        }
        std::sort(localZips.begin(), localZips.end());
        while (localZips.size() > 10u) {
            std::filesystem::remove(localZips.front(), ec);
            localZips.erase(localZips.begin());
        }
    }

    {
        std::lock_guard<std::mutex> lock(mu_);
        status_.uploading = false;
        status_.lastUploadOk = ok;
        status_.lastLocalArchivePath = localZip.string();
        if (ok) {
            status_.lastBundleId = bundleId;
            status_.lastErrorMessage.clear();
            if (trigger != "manual") ++status_.autoUploadCount;
            if (!crashDumpPath.empty()) status_.pendingCrashDumpFound = false;
            status_.lastStatusMessage = (trigger == "manual")
                ? ("日志上传成功 · 编号: " + bundleId)
                : ("已自动上传诊断日志 · 编号: " + bundleId);
        } else {
            status_.lastErrorMessage = httpErr;
            status_.lastStatusMessage = "上传失败（已保留本地诊断包）";
        }
    }

    if (ok) {
        LOG_INFO("diag") << "diagnostic bundle uploaded: id=" << bundleId
                         << " trigger=" << trigger << " bytes=" << payload.size();
    } else {
        LOG_WARN("diag") << "diagnostic upload failed (" << cfgCopy.uploadUrl << "): " << httpErr
                         << " (local zip kept at " << localZip.string() << ")";
    }

    uploading_.store(false, std::memory_order_release);
}

DiagnosticStatusSnapshot DiagnosticUploader::snapshot() const {
    std::lock_guard<std::mutex> lock(mu_);
    return status_;
}

} // namespace fsim::app
