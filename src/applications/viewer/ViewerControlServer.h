#pragma once

// Built-in embedded local HTTP + MCP (Model Context Protocol, JSON-RPC 2.0)
// control server compiled directly into flightsim-viewer.exe.
//
// Product architecture:
//   - The Live Scenario list (scenarios/<id>/scenario.py) is the single product
//     entry shared synchronously between humans (built-in / external Python
//     editor) and AI agents (built-in Streamable HTTP MCP at
//     http://127.0.0.1:19540/mcp and stdio bridge tools/mcp/fsim_mcp_server.py).
//   - Real-time calculation is the only first-class entity; replays are strictly
//     child derivatives stored inside scenarios/<id>/runs/*.fsrec. Standalone
//     orphan replays are never exposed or accepted.
//   - All socket / threading internals live strictly in ViewerControlServer.cpp;
//     main.cpp interacts purely through thread-safe snapshot setters and the
//     non-blocking pollPendingCommand / completeCommand frame queue.

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace fsim::app {

/// Configuration for the embedded local HTTP + MCP control server.
struct ViewerControlConfig {
    std::string bindAddress = "127.0.0.1"; ///< loopback-only bind address
    std::uint16_t port = 19540;            ///< default MCP port (0 = ephemeral OS port for tests)
    bool useEnvPortOverride = true;        ///< when true, FSIM_MCP_PORT overrides default port
    std::filesystem::path repoRoot;        ///< workspace/install root containing scenarios/, aircraft/, assets/
    std::filesystem::path scenariosDir;    ///< explicit scenarios/ root (defaults to repoRoot / "scenarios")
    std::filesystem::path aircraftDir;     ///< explicit aircraft/ root (defaults to repoRoot / "aircraft")
    std::filesystem::path assetsDir;       ///< explicit assets/ root (defaults to repoRoot / "assets")
    std::string pythonExecutable;          ///< optional explicit Python path for AST syntax validation
    int commandTimeoutMs = 5000;           ///< wait budget for main.cpp to complete active viewer commands
    int notifyTimeoutMs = 1500;            ///< wait budget for main.cpp to acknowledge registry reloads
};

/// One derived child replay strictly owned by a parent Live Scenario
/// (scenarios/<scenario_id>/runs/<run_id>.fsrec + optional <run_id>.run.json).
struct ChildReplayRunInfo {
    std::string runId;
    std::string fsrecPath;
    std::string createdAt;
    std::uint64_t seed = 0;
    double durationS = 0.0;
    std::string scriptSha256;
};

/// Snapshot of one executable Python Live Scenario (scenarios/<id>/scenario.py).
struct LiveScenarioSnapshot {
    std::string id;
    std::string title;
    std::string description;
    std::vector<std::string> tags;
    std::string scriptPath;
    double originLatDeg = 37.6;
    double originLonDeg = -122.4;
    double localSolarHour = 14.2;
    std::string weather = "few";
    int seaState = 3;
    std::string defaultView = "realistic"; ///< "realistic" | "tacview"
    bool isCurrentlyRunning = false;
    std::vector<ChildReplayRunInfo> derivedRuns;
};

/// Thread-safe snapshot of the Viewer's active real-time calculation or child replay state.
struct LiveRunStatusSnapshot {
    std::string mode = "idle";              ///< "idle" | "live" | "child_replay"
    std::string activeScenarioId;
    std::string activeScenarioTitle;
    std::string activeChildRunId;           ///< populated only when mode == "child_replay"
    std::string activeFsrecPath;            ///< derived output (live) or playback file (child_replay)
    bool recordingDerivedReplay = false;
    bool paused = false;
    std::int64_t seed = 0;
    double simTimeS = 0.0;
    double replayDurationS = 0.0;
    std::string viewMode = "realistic";     ///< "realistic" | "tacview"
    std::string weather = "few";
    int seaState = 3;
    double localSolarHour = 14.2;
    int followSlot = -1;
    std::string followEntityName;
    std::size_t entityCount = 0;
    std::size_t carrierCount = 0;
    std::vector<std::string> entities;      ///< entity callsigns/names in slot order
    std::string lastConsoleOutput;
    bool lastConsoleIsError = false;
};

/// Action kind dispatched from the embedded MCP/HTTP server thread to main.cpp's frame loop.
enum class ViewerCommandKind {
    None = 0,
    ReloadScenarioRegistry,
    RunLiveScenario,
    ReplayChildRun,
    StopSession,
    PauseResume,
    StepFrame,
    RestartNewSeed,
    FollowEntity,
    SetViewMode,
    SetEnvironment,
    ForwardScenarioCommand,
};

/// One queued control command polled by main.cpp and acknowledged via completeCommand().
struct ViewerControlCommand {
    std::uint64_t commandId = 0;
    ViewerCommandKind kind = ViewerCommandKind::None;

    // Scenario / child replay targeting
    std::string scenarioId;
    std::string childRunId;
    std::string fsrecPath;
    std::int64_t seed = -1;           ///< < 0 means random/unspecified seed
    bool recordDerivedReplay = false;

    // Live simulation & viewer control fields
    std::string action;               ///< "pause" | "resume" | "toggle" | "step" | "stop" | "restart_new_seed" | ...
    int stepCount = 1;                ///< positive step count for StepFrame
    std::string viewMode;             ///< "realistic" | "tacview" (empty = keep scenario default / current)
    int followSlot = -1;              ///< >= 0 when selecting entity by slot index
    std::string followEntity;         ///< callsign/name when selecting entity by name

    // Live environment overrides (SetEnvironment)
    std::string weather;              ///< empty = unchanged ("clear"|"few"|"scattered"|"broken"|"overcast"|"rain")
    int seaState = -1;                ///< < 0 = unchanged (0..6)
    double localSolarHour = -1.0;     ///< < 0 = unchanged (0..24)

    // Scenario runtime command forwarding (ForwardScenarioCommand -> scenario.py on_command)
    std::string targetEntity;         ///< optional entity callsign
    std::string scenarioCommand;      ///< command verb for scenario.py on_command(sim, cmd)
    std::string paramsJson = "{}";    ///< serialized JSON object of extra parameters
};

/// Human-readable name for logging and diagnostics.
const char* viewerCommandKindName(ViewerCommandKind kind) noexcept;

/// Embedded local TCP/HTTP/MCP server running inside flightsim-viewer.exe.
///
/// Endpoints:
///   - POST   /mcp           : Native MCP Streamable HTTP (JSON-RPC 2.0: initialize,
///                             notifications/initialized, ping, tools/list, tools/call)
///   - GET    /mcp           : Discovery JSON (or 405 for SSE Accept)
///   - DELETE /mcp           : Session close acknowledgement
///   - GET    /api/status    : Live Viewer & scenario list status JSON
///   - GET    /api/scenarios : Live Scenario list JSON
///   - POST   /api/command   : Local REST/JSON-RPC command bridge for tools/mcp/fsim_mcp_server.py
class ViewerControlServer {
public:
    static constexpr std::uint16_t kDefaultPort = 19540;

    ViewerControlServer();
    ~ViewerControlServer();

    ViewerControlServer(const ViewerControlServer&) = delete;
    ViewerControlServer& operator=(const ViewerControlServer&) = delete;
    ViewerControlServer(ViewerControlServer&&) = delete;
    ViewerControlServer& operator=(ViewerControlServer&&) = delete;

    /// Resolve effective port from FSIM_MCP_PORT (if set and in 1..65535), else `defaultPort`.
    static std::uint16_t resolveConfiguredPort(std::uint16_t defaultPort = kDefaultPort) noexcept;

    /// Start background loopback HTTP + MCP server thread. Returns false and fills `errorOut` on failure.
    bool start(const ViewerControlConfig& config = {}, std::string* errorOut = nullptr);

    /// Stop background thread cleanly and fail any unacknowledged pending commands.
    void stop() noexcept;

    /// True while background accept loop is active.
    bool isRunning() const noexcept;

    /// Actual bound TCP port (useful when config.port == 0).
    std::uint16_t boundPort() const noexcept;

    /// Base URL, e.g. "http://127.0.0.1:19540".
    std::string baseUrl() const;

    /// Native MCP Streamable HTTP endpoint URL, e.g. "http://127.0.0.1:19540/mcp".
    std::string endpointUrl() const;

    // ------------------------------------------------------------------
    // Thread-safe state snapshots pushed by main.cpp
    // ------------------------------------------------------------------

    /// Publish the Viewer's current scenario registry snapshot.
    void setScenarioListSnapshot(std::vector<LiveScenarioSnapshot> scenarios);

    /// Publish the Viewer's current live simulation / child replay status.
    void setLiveRunStatusSnapshot(LiveRunStatusSnapshot status);

    /// Read a copy of the latest published live run status snapshot.
    LiveRunStatusSnapshot liveRunStatusSnapshot() const;

    // ------------------------------------------------------------------
    // Non-blocking frame command queue consumed by main.cpp
    // ------------------------------------------------------------------

    /// Pop the oldest pending command if available (non-blocking, thread-safe).
    bool pollPendingCommand(ViewerControlCommand& out);

    /// Complete a command with a JSON payload string (parses {"ok":false,"error":...} if present).
    void completeCommand(std::uint64_t commandId, const std::string& jsonResult);

    /// Complete a command with explicit success flag and optional error message.
    void completeCommand(std::uint64_t commandId,
                         const std::string& jsonResult,
                         bool ok,
                         const std::string& errorMessage = {});

    /// Number of commands currently awaiting pollPendingCommand().
    std::size_t pendingCommandCount() const;

    // ------------------------------------------------------------------
    // Shared Live Scenario filesystem helpers (zero orphan replays)
    // ------------------------------------------------------------------

    /// True iff `id` is a safe single-segment scenario slug (`[A-Za-z0-9][A-Za-z0-9_-]{0,63}`).
    static bool isValidScenarioId(const std::string& id) noexcept;

    /// True iff `runId` is a safe single-segment child run identifier (`[A-Za-z0-9][A-Za-z0-9._-]{0,95}`).
    static bool isValidRunId(const std::string& runId) noexcept;

    /// Scan `scenarios/<id>/scenario.py` and strictly nested `scenarios/<id>/runs/*.fsrec` child runs.
    /// Never exposes orphan `.fsrec` files without a parent `scenario.py`.
    static std::vector<LiveScenarioSnapshot> scanScenariosDirectory(
        const std::filesystem::path& scenariosDir,
        const std::string& activeScenarioId = {});

    /// Safely extract top-level `SCENARIO_META = { ... }` literal from Python source without executing it.
    static bool parseScenarioMetaFromSource(const std::string& pythonSource,
                                            const std::string& fallbackId,
                                            LiveScenarioSnapshot& outMeta);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace fsim::app
