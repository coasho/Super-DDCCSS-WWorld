#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fsim::app {

struct DiagnosticConfig {
    std::filesystem::path installRoot;
    std::filesystem::path logsDir;
    std::filesystem::path crashDir;
    std::filesystem::path pythonExecutable;
    std::string uploadUrl = "https://45.62.126.137:8444/fsim/upload-log";
    std::string uploadToken = "fsim_diag_v1_9a4e2c8b6f1d3a7e5c0b4d8f2a6e1c9d";
    bool autoUpload = true;
};

struct DiagnosticRuntimeContext {
    std::string version = "1.0.0";
    std::string releaseId;
    std::int64_t buildNumber = 0;
    std::string gitCommit;
    bool isStandaloneInstall = false;
    std::string gpuName;
    std::uint32_t renderWidth = 0;
    std::uint32_t renderHeight = 0;
    std::string activeScenarioId;
    std::string activeScenarioTitle;
    double simTimeS = 0.0;
    std::uint64_t seed = 0;
    std::string viewMode = "realistic";
    std::string weather;
    int seaState = 2;
    std::size_t entityCount = 0;
    std::size_t carrierCount = 0;
    std::string focusedEntity;
    double cameraDistM = 0.0;
    std::string pythonConsoleText;
    std::vector<std::string> runtimeEventLines;
    std::vector<std::string> entitySummaryLines;
};

struct DiagnosticStatusSnapshot {
    bool uploading = false;
    bool autoUploadEnabled = true;
    bool lastUploadOk = false;
    std::string lastBundleId;
    std::string lastTrigger;
    std::string lastStatusMessage;
    std::string lastErrorMessage;
    std::string lastLocalArchivePath;
    int autoUploadCount = 0;

    // Live performance & stutter health summary shown in the Viewer diagnostic popup
    double fpsNow = 0.0;
    double fpsP50 = 0.0;
    double fpsP1 = 0.0;
    double frameMsP99 = 0.0;
    double frameMsMax = 0.0;
    std::uint32_t hitchCount100ms = 0;
    std::uint32_t hitchCount250ms = 0;
    double rssMb = 0.0;
    bool pendingCrashDumpFound = false;
};

/// Always-on lightweight telemetry recorder & diagnostic log uploader.
/// - Tees all fsim::log records into an in-memory ring buffer + persistent session log
/// - Tracks rolling 60s frame-time distribution (P1/P50/P99/Max) and stutter spike events
/// - Supports 1-click manual full bundle upload and rate-limited automatic upload on
///   previous crash dumps, Python runner errors/tracebacks, and severe sustained stutters.
class DiagnosticUploader {
public:
    DiagnosticUploader();
    ~DiagnosticUploader();

    DiagnosticUploader(const DiagnosticUploader&) = delete;
    DiagnosticUploader& operator=(const DiagnosticUploader&) = delete;

    /// Configure paths/URLs and install the global log tee sink.
    void initialize(const DiagnosticConfig& cfg);

    /// Restore default log sink and join any in-flight upload thread cleanly.
    void shutdown();

    /// Record one rendered frame sample (O(1), lock-light, zero steady-state allocations).
    void recordFrameSample(double wallSeconds,
                           double simTimeS,
                           double frameMs,
                           double fps,
                           std::size_t entityCount,
                           std::size_t carrierCount,
                           double cameraDistM,
                           const std::string& scenarioId,
                           const std::string& focusedEntity,
                           double advanceMs = 0.0,
                           double updateMs = 0.0,
                           double recordMs = 0.0,
                           double presentMs = 0.0);

    /// Update snapshotable runtime context (called at ~2 Hz or on scenario changes).
    void updateContext(const DiagnosticRuntimeContext& ctx);

    /// Toggle automatic upload of crash / error / stutter diagnostic bundles.
    void setAutoUploadEnabled(bool enabled);

    /// Check for an un-uploaded previous crash minidump and auto-upload it asynchronously.
    void checkPreviousCrashAsync();

    /// Notify that the live Python scenario runner exited abnormally or emitted a traceback.
    void notifyPythonScenarioError(const std::string& summaryLine);

    /// Trigger a manual or automatic full diagnostic bundle pack & upload asynchronously.
    bool uploadBundleAsync(const std::string& trigger,
                           const std::string& userNote = {},
                           const std::filesystem::path& crashDumpPath = {});

    DiagnosticStatusSnapshot snapshot() const;

    /// Build a pure-C++ ZIP archive (STORE fallback when Python is unavailable).
    static bool writeUncompressedZip(const std::filesystem::path& outZip,
                                     const std::vector<std::pair<std::string, std::string>>& entries,
                                     std::string* error = nullptr);

private:
    struct FrameSample {
        double wallS = 0.0;
        double simTimeS = 0.0;
        double frameMs = 0.0;
        double fps = 0.0;
        std::uint32_t entities = 0;
        std::uint32_t carriers = 0;
        double camDistM = 0.0;
        double rssMb = 0.0;
        double advanceMs = 0.0;
        double updateMs = 0.0;
        double recordMs = 0.0;
        double presentMs = 0.0;
    };

    struct StutterEvent {
        double wallS = 0.0;
        double simTimeS = 0.0;
        double frameMs = 0.0;
        double advanceMs = 0.0;
        double updateMs = 0.0;
        double recordMs = 0.0;
        double presentMs = 0.0;
        std::uint32_t entities = 0;
        double camDistM = 0.0;
        double rssMb = 0.0;
        std::string scenarioId;
        std::string focusedEntity;
        std::string recentLogTail;
    };

    void appendLogLine(int level, const std::string& category, const std::string& message);
    void uploadWorker(std::string trigger, std::string userNote, std::filesystem::path crashDumpPath);
    void joinWorker();
    void recomputePerfStatsLocked(double& fpsP50, double& fpsP5, double& fpsP1,
                                  double& msP50, double& msP95, double& msP99, double& msMax) const;

    DiagnosticConfig cfg_{};
    mutable std::mutex mu_;
    DiagnosticRuntimeContext ctx_{};
    DiagnosticStatusSnapshot status_{};

    std::deque<std::string> logRing_;
    std::deque<FrameSample> frameRing_;
    std::deque<StutterEvent> stutterEvents_;
    std::deque<double> recentSevereHitchWallS_;

    std::filesystem::path sessionLogPath_;
    std::filesystem::path prevSessionLogPath_;
    double lastRssSampleWallS_ = -10.0;
    double cachedRssMb_ = 0.0;
    double cachedPeakRssMb_ = 0.0;
    double scenarioEnteredWallS_ = 0.0;
    std::string lastScenarioId_;
    double lastAutoStutterUploadWallS_ = -10000.0;
    double lastAutoPyErrUploadWallS_ = -10000.0;
    std::uint32_t hitchCount50ms_ = 0;
    std::uint32_t hitchCount100ms_ = 0;
    std::uint32_t hitchCount250ms_ = 0;

    std::atomic<bool> initialized_{false};
    std::atomic<bool> uploading_{false};
    std::atomic<bool> stopRequested_{false};
    std::thread worker_;
};

} // namespace fsim::app
