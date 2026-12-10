#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fsim::app {

struct HotUpdaterConfig {
    std::filesystem::path installRoot;
    std::filesystem::path pythonExecutable;
    std::string manifestUrl = "https://45.62.126.137:8444/fsim/manifest.json";
    std::string compiledVersion = "1.0.0";
    bool autoCheck = true;
};

enum class HotUpdateState : int {
    Idle = 0,
    Checking,
    UpToDate,
    UpdateAvailable,
    Downloading,
    Verifying,
    Extracting,
    ReadyToApply,
    Applying,
    Error,
};

struct HotUpdateFileEntry {
    std::string path;       ///< Safe POSIX relative path inside install root
    std::string sha256;     ///< Uppercase SHA-256 of uncompressed file bytes
    std::uint64_t rawBytes = 0;
    std::uint64_t gzBytes = 0;
    std::string gzSha256;   ///< Optional uppercase SHA-256 of compressed .gz object
};

struct HotUpdateSnapshot {
    HotUpdateState state = HotUpdateState::Idle;

    // Local installation identity
    std::string localVersion = "1.0.0";
    std::string localReleaseId;
    std::int64_t localBuildNumber = 0;
    std::string localGitCommit;
    bool isStandaloneInstall = false;

    // Remote latest release info
    std::string remoteVersion;
    std::string remoteReleaseId;
    std::int64_t remoteBuildNumber = 0;
    std::string remoteGitCommit;
    std::string remotePublishedAtUtc;
    std::string remoteNotes;
    bool usingHotpatch = false;
    bool usingFileSync = false;
    std::size_t deltaFileCount = 0;
    std::uint64_t packageBytes = 0;
    std::string packageSha256;
    std::string packageUrl;

    // Live download progress
    std::uint64_t downloadedBytes = 0;
    std::uint64_t totalBytes = 0;
    double speedBytesPerSec = 0.0;

    // Status & feedback
    std::string manifestUrl;
    bool autoCheck = true;
    std::string statusMessage;
    std::string errorMessage;
    std::string justUpdatedBanner; ///< Non-empty right after a successful hot-update relaunch
};

/// Native OTA hot-updater for standalone Windows packages.
/// - Background auto-check on startup (non-blocking, HTTPS via WinHTTP)
/// - Manual check, streaming download with live progress & cancel, strict SHA-256 verify
/// - Zip-Slip-safe staging extraction and detached atomic apply + automatic relaunch
class HotUpdater {
public:
    HotUpdater();
    ~HotUpdater();

    HotUpdater(const HotUpdater&) = delete;
    HotUpdater& operator=(const HotUpdater&) = delete;

    void configure(const HotUpdaterConfig& cfg);

    /// Trigger an asynchronous version check against manifestUrl (safe to call repeatedly).
    void checkForUpdatesAsync(bool isAuto = false);

    /// Start downloading, SHA-256 verifying, and staging the available update asynchronously.
    bool startDownloadAndStageAsync();

    /// Cancel an active download cleanly.
    void cancelDownload();

    /// Spawn the detached out-of-process PowerShell applier targeting `currentPid`.
    /// Caller should stop child processes and exit immediately when this returns true.
    bool launchApplyScript(std::uint32_t currentPid, bool relaunchViewer = true, std::string* error = nullptr);

    /// Thread-safe snapshot for ImGui / diagnostic reporting.
    HotUpdateSnapshot snapshot() const;

    /// Pure C++17 RFC 6234 SHA-256 utilities (uppercase hex).
    static std::string sha256BytesHex(const void* data, std::size_t size);
    static bool sha256FileHex(const std::filesystem::path& path, std::string& hexOut, std::string* error = nullptr);
    static bool sha256FileHexWithProgress(const std::filesystem::path& path,
                                          std::string& hexOut,
                                          const std::function<void(std::uint64_t, std::uint64_t)>& progress,
                                          const std::atomic<bool>* cancelFlag = nullptr,
                                          std::string* error = nullptr);

    /// Deterministic version comparison: true when remote is strictly newer than local.
    static bool isRemoteNewer(std::int64_t localBuild, const std::string& localReleaseId,
                              std::int64_t remoteBuild, const std::string& remoteReleaseId);

    /// Resolve relative manifest asset path against manifestUrl.
    static std::string resolveUrl(const std::string& manifestUrl, const std::string& relativeOrAbsPath);

    /// True iff `rawPath` is a safe relative POSIX file path inside the install root (blocks Zip-Slip / drive prefixes).
    static bool isSafeRelativeUpdatePath(const std::string& rawPath, std::string& normalizedPosixOut);

    /// Inflate a gzip buffer in memory (RFC 1952 via zlib).
    static bool gunzipBytes(const void* gzData, std::size_t gzSize, std::string& outBytes, std::string* error = nullptr);

    /// Stream-inflate a gzip file to `outPath` while computing its uncompressed size and uppercase SHA-256.
    static bool gunzipFileAndHash(const std::filesystem::path& gzPath,
                                  const std::filesystem::path& outPath,
                                  std::uint64_t& rawBytesOut,
                                  std::string& rawSha256Out,
                                  std::string* error = nullptr);

    /// Parse `file-manifest.json` (schemaVersion >= 2) into validated file entries.
    static bool parseFileSyncManifest(const std::string& jsonText,
                                      std::string& objectBasePathOut,
                                      std::vector<HotUpdateFileEntry>& filesOut,
                                      std::string* error = nullptr);

    /// Compute the exact subset of remote files missing or differing from `installRoot`.
    /// Uses `config/file-index.json` fast path when matching `localReleaseId` + file size, falling back to real SHA-256.
    static std::vector<HotUpdateFileEntry> computeFileSyncDelta(const std::filesystem::path& installRoot,
                                                                const std::string& localReleaseId,
                                                                const std::vector<HotUpdateFileEntry>& remoteFiles,
                                                                std::uint64_t* totalGzBytesOut = nullptr);

private:
    void loadLocalVersionLocked();
    void checkWorker(bool isAuto);
    void downloadWorker();
    void joinWorker();

    HotUpdaterConfig cfg_{};
    mutable std::mutex mu_;
    HotUpdateSnapshot snap_{};
    std::filesystem::path stagedExtractedRoot_;
    std::string syncObjectBaseUrl_;
    std::vector<HotUpdateFileEntry> pendingSyncFiles_;
    std::vector<HotUpdateFileEntry> remoteFileIndex_;
    std::atomic<bool> cancelFlag_{false};
    std::atomic<bool> busy_{false};
    std::thread worker_;
};

} // namespace fsim::app
