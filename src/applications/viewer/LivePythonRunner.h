#pragma once

// Subprocess manager for executing Live Python Scenarios (`tools/arena/scenario_runner.py`)
// directly behind `flightsim-viewer.exe`, with:
//   - Win32 Job Object (`JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE`) so no orphan Python runner survives exit
//   - Async stdout/stderr pipe capture mirrored to the Workbench console strip
//   - Graceful TCP + JSONL control channel (`pause`, `resume`, `step`, `set_environment`, `inject_command`, `stop`)
//   - Non-blocking external editor launcher (`code` / `notepad.exe`) for live disk round-tripping

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace fsim::app {

struct LivePythonLaunchConfig {
    std::string scenarioId;
    std::filesystem::path scriptPath;
    std::filesystem::path scenariosDir;
    std::filesystem::path repoRoot;
    std::filesystem::path pythonExecutable;
    std::filesystem::path runnerScript;
    std::filesystem::path buildPythonDir;
    std::filesystem::path binDir;
    std::int64_t seed = -1; ///< < 0 allocates a fresh random positive 31-bit seed
    bool recordDerivedReplay = false;
    std::string weather;
};

struct DetectedExternalEditor {
    std::string id;
    std::string displayName;
    std::string executablePath;
    std::string defaultArgs;
};

class LivePythonRunner {
public:
    LivePythonRunner();
    ~LivePythonRunner();

    LivePythonRunner(const LivePythonRunner&) = delete;
    LivePythonRunner& operator=(const LivePythonRunner&) = delete;
    LivePythonRunner(LivePythonRunner&&) = delete;
    LivePythonRunner& operator=(LivePythonRunner&&) = delete;

    /// Discover workspace/install root containing `tools/arena/scenario_runner.py` & `scenarios/`.
    static std::filesystem::path resolveRepoRoot(const std::filesystem::path& scenariosDir = {});

    /// Discover the CPython interpreter compatible with staged `fsim._native`.
    static std::filesystem::path resolvePythonExecutable();

    /// Discover the staged `build/*/python` directory containing `fsim/_native.pyd`.
    static std::filesystem::path resolveBuildPythonDir(const std::filesystem::path& repoRoot);

    /// Discover `tools/arena/scenario_runner.py` under `repoRoot`.
    static std::filesystem::path resolveRunnerScript(const std::filesystem::path& repoRoot);

    /// Probe PATH and standard Windows install roots for installed code editors.
    static std::vector<DetectedExternalEditor> detectInstalledEditors();

    /// Open a native Windows file-picker dialog to select an external editor executable (.exe/.cmd/.bat).
    static bool browseExternalEditorExecutable(std::string& outPath);

    /// Launch `targetPath` in a non-blocking external editor (auto-detected).
    static bool openExternalEditor(const std::filesystem::path& targetPath,
                                   std::string& launchedEditorOut,
                                   std::string& errorOut);

    /// Launch `targetDir` / `activeFile` using an explicit user-configured editor executable and
    /// optional argument template (`{dir}`, `{file}`, `{line}` placeholders; empty = auto-detect).
    static bool openExternalEditorConfigured(const std::filesystem::path& targetDir,
                                             const std::filesystem::path& activeFile,
                                             int lineNumber,
                                             const std::string& customEditorPath,
                                             const std::string& customEditorArgs,
                                             std::string& launchedEditorOut,
                                             std::string& errorOut);

    /// Start a real-time 60 Hz Python calculation subprocess. Stops any prior runner gracefully first.
    bool start(const LivePythonLaunchConfig& config, std::string& errorOut);

    /// Send `{"cmd":"stop"}` gracefully (so `--record` flushes `.fsrec`/`.carriers.json`/`.run.json`)
    /// and wait briefly before forcing termination of the job object.
    void stop(int gracefulTimeoutMs = 900);

    /// True while the Python child process is still running.
    bool isRunning() const;

    /// True if a process was started and has now exited since the last `start()` or `stop()`.
    bool checkExited(int* exitCodeOut = nullptr);

    /// Send a JSON-line command to the active runner (prefers loopback TCP control port, falls back to control file).
    /// When `replyJsonOut` is provided and TCP is connected, fills it with the runner's JSON reply line.
    bool sendControlJson(const std::string& jsonLine, std::string* replyJsonOut = nullptr);

    /// Poll newly accumulated stdout/stderr output from the runner; returns true if text changed since `seenRevision`.
    bool pollConsole(std::uint64_t& seenRevision, std::string& textOut, bool& isErrorOut) const;

    /// Snapshot current console output unconditionally.
    void consoleSnapshot(std::string& textOut, bool& isErrorOut) const;

    const std::string& scenarioId() const noexcept { return scenarioId_; }
    const std::string& ipcName() const noexcept { return ipcName_; }
    std::uint64_t seed() const noexcept { return seed_; }
    bool recordingDerivedReplay() const noexcept { return recordingDerivedReplay_; }
    const std::filesystem::path& liveCarriersPath() const noexcept { return liveCarriersPath_; }
    const std::filesystem::path& statusFilePath() const noexcept { return statusFilePath_; }
    std::uint16_t controlPort() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    std::string scenarioId_;
    std::string ipcName_;
    std::uint64_t seed_ = 0;
    bool recordingDerivedReplay_ = false;
    std::filesystem::path liveCarriersPath_;
    std::filesystem::path controlFilePath_;
    std::filesystem::path statusFilePath_;
};

} // namespace fsim::app
