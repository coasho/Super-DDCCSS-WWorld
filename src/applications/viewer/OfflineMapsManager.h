#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace fsim::app {

struct OfflineMapsConfig {
    std::filesystem::path mapsDir;
    std::filesystem::path pythonExecutable;
    std::string manifestUrl = "https://45.62.126.137:8444/fsim/manifest.json";
    bool autoCheck = true;
};

enum class OfflineMapsState : int {
    Idle = 0,
    Checking,
    NotInstalled,
    Installed,
    UpdateAvailable,
    Downloading,
    Verifying,
    Extracting,
    Error,
};

struct OfflineMapsSnapshot {
    OfflineMapsState state = OfflineMapsState::Idle;

    std::string mapsDir;
    std::uint64_t freeDiskBytes = 0;

    // Remote pack metadata (from manifest.json -> offlineMapsPack)
    bool hasRemotePack = false;
    std::string remoteUrl;
    std::string remoteSha256;
    std::uint64_t remoteBytes = 0;
    std::uint64_t remoteFileCount = 0;
    std::string remoteUpdatedAtUtc;

    // Local installation state
    bool installedLocally = false;
    bool installedMarkerMatch = false;
    std::string installedSha256;
    std::string installedAtUtc;
    std::uint64_t installedFileCount = 0;

    // Live download / verify / extract progress
    std::uint64_t downloadedBytes = 0;
    std::uint64_t totalBytes = 0;
    double speedBytesPerSec = 0.0;
    std::uint64_t verifiedBytes = 0;
    std::uint64_t extractedFiles = 0;
    std::uint64_t totalFiles = 0;

    std::string statusMessage;
    std::string errorMessage;
};

/// In-app manager for optional offline HD satellite imagery & 3-D DEM maps pack.
/// - Reads `offlineMapsPack` metadata from the release manifest (HTTPS via WinHTTP)
/// - Pre-checks available disk space before downloading the multi-gigabyte archive
/// - Streams download to disk with live progress, speed, ETA, and clean cancellation
/// - Streams SHA-256 verification and Zip-Slip-safe extraction directly into `maps/`
///   with live per-file progress and automatic temporary archive cleanup
class OfflineMapsManager {
public:
    OfflineMapsManager();
    ~OfflineMapsManager();

    OfflineMapsManager(const OfflineMapsManager&) = delete;
    OfflineMapsManager& operator=(const OfflineMapsManager&) = delete;

    void configure(const OfflineMapsConfig& cfg);

    /// Query manifest.json asynchronously for `offlineMapsPack` metadata & refresh local state.
    void checkPackAsync(bool isAuto = false);

    /// Begin streaming download, SHA-256 verification, and extraction into `mapsDir`.
    bool startDownloadAndInstallAsync();

    /// Cancel an active download, verification, or extraction cleanly.
    void cancelActiveTask();

    /// Thread-safe snapshot for ImGui / diagnostic reporting.
    OfflineMapsSnapshot snapshot() const;

    /// Pure utility: extract a ZIP archive containing `maps/...` entries into `mapsDir` with
    /// strict Zip-Slip containment checks, live file-count progress, and cancellation support.
    static bool extractMapsPackStreaming(const std::filesystem::path& zipPath,
                                         const std::filesystem::path& mapsDir,
                                         const std::filesystem::path& pythonExe,
                                         const std::atomic<bool>& cancelFlag,
                                         const std::function<void(std::uint64_t, std::uint64_t)>& onProgress,
                                         std::string* error);

private:
    void refreshLocalStateLocked();
    void checkWorker(bool isAuto);
    void installWorker();
    void joinWorker();

    OfflineMapsConfig cfg_{};
    mutable std::mutex mu_;
    OfflineMapsSnapshot snap_{};
    std::atomic<bool> cancelFlag_{false};
    std::atomic<bool> busy_{false};
    std::thread worker_;
};

} // namespace fsim::app
