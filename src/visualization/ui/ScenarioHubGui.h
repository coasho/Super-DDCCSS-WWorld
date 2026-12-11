#pragma once

#include "visualization/ui/DebriefTimeline.h"
#include "visualization/ui/RightDockLayout.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/all.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

struct ImFont;
struct ImGuiIO;

namespace fsim::ui {

class AvionicsMfdGui;
class MissionGui;

/// Multi-tier DPI-scaled Chinese & monospace code typography atlas handles for the Live Scenario Workbench.
struct ProductFonts {
    ImFont* title = nullptr;     ///< 26 px * dpiScale (bold display masthead)
    ImFont* header = nullptr;    ///< 20 px * dpiScale (bold section / inspector header)
    ImFont* cardTitle = nullptr; ///< 16.5 px * dpiScale (bold scenario card title & primary CTA)
    ImFont* body = nullptr;      ///< 15 px * dpiScale (primary body copy, tabs & controls)
    ImFont* micro = nullptr;     ///< 13.2 px * dpiScale (secondary captions, badges & metadata)
    ImFont* code = nullptr;      ///< 14.5 px * dpiScale monospace (Consolas + merged CJK glyphs for scripts)
    float dpiScale = 1.0f;
    bool loaded = false;
};

/// One derived replay run strictly nested underneath its parent Live Scenario (`scenarios/<id>/runs/*.fsrec`).
/// Replays never exist as standalone top-level entries; they are strictly derivatives of a Live Scenario.
struct ChildReplayRun {
    std::string runId;
    std::string fsrecPath;
    std::string createdAt;
    std::uint64_t seed = 0;
    double durationS = 0.0;
};

/// One live or replayed vehicle row displayed in Plan 2's bottom roster tray and left outline.
struct VehicleRosterRow {
    int slot = 0;
    std::string callsign;
    std::string aircraftType;
    std::string faction;     ///< "blue", "red", "weapon", or "neutral"
    double altitudeMslM = 0.0;
    double airspeedMs = 0.0;
    double headingDeg = 0.0;
    double mach = 0.0;
    std::string statusText;  ///< Short zh-CN flight/deck status
    bool alive = true;
};

/// Live aircraft carrier row with full 6-DOF naval hydrodynamics, WOD, catapult & arresting wire state.
struct CarrierRosterRow {
    std::uint32_t id = 0u;
    std::string name;
    std::string classLabelZh;
    bool isStobar = false;
    double speedMs = 0.0;
    double headingDeg = 0.0;
    double deckHeightM = 19.0;
    double displacementTonnes = 65000.0;
    double shaftPowerFrac = 0.5;
    double rudderDeg = 0.0;
    double yawRateDegS = 0.0;
    double turnHeelDeg = 0.0;
    double rollDeg = 0.0;
    double pitchDeg = 0.0;
    double heaveM = 0.0;
    int seaState = 3;
    double significantWaveHeightM = 1.25;
    double wodHeadMs = 0.0;
    double wodCrossMs = 0.0;
    double windSpeedMs = 0.0;
    double windFromDeg = 0.0;
    bool foulDeck = false;
    int activeCatapultCount = 0;
    int totalCatapultCount = 0;
    int engagedWireCount = 0;
    int totalWireCount = 4;
};

/// Live aerial refueling rig snapshot rendered by the AerialRefuel right-dock widget.
struct RefuelTelemetryRow {
    std::string tankerCallsign;
    std::string receiverCallsign;
    bool isBoom = true;
    bool deployed = false;
    bool inContact = false;
    double lengthM = 0.0;
    double maxLengthM = 18.0;
    double azDeg = 0.0;
    double elDeg = 0.0;
    double flowRateKgS = 0.0;
    double transferredKg = 0.0;
    double separationM = 0.0;
    int pdlUpDown = 0;            ///< Native discrete 5-band PDL elevation (-2..+2)
    int pdlFwdAft = 0;            ///< Native discrete 5-band PDL extension (-2..+2)
    bool hasNativePdl = false;    ///< True when PDL lights came directly from simulation
    bool hoseWhipActive = false;  ///< True when unilateral hose-whip S-wave is active
    bool impactWarning = false;   ///< True when basket rim-strike or boom-tube impact occurred recently
    double hoseMode1VertM = 0.0;  ///< Native Mode 1 vertical sag (m) for honest side-profile curve
};

/// Live atmosphere, solar lighting, and focused-aircraft DEM terrain clearance snapshot.
struct EnvTerrainSnapshot {
    bool valid = false;
    double seaLevelTempC = 15.0;
    double seaLevelPressureHpa = 1013.25;
    double windSpeedMs = 0.0;
    double windFromDeg = 0.0;
    double humidity = 0.4;
    double cloudCover = 0.0;
    double cloudBaseM = 2000.0;
    double precipitation = 0.0;
    int seaState = 3;
    double solarLocalHours = 13.5;
    double sunElevationDeg = 35.0;
    bool hasFocusedAircraft = false;
    std::string focusedCallsign;
    double aircraftAltMslM = 0.0;
    double terrainElevMslM = 0.0;
    double clearanceAglM = 0.0;
    double verticalSpeedMs = 0.0;
    bool onGround = false;
    bool tawsWarning = false;
};

/// Live OTA hot-update state displayed in Plan 2's top bar and update popup.
struct UpdateUiState {
    int state = 0; ///< 0=Idle,1=Checking,2=UpToDate,3=UpdateAvailable,4=Downloading,5=Verifying,6=Extracting,7=ReadyToApply,8=Applying,9=Error
    std::string localVersion = "1.0.0";
    std::string localReleaseId;
    std::string localGitCommit;
    bool isStandaloneInstall = false;
    std::string remoteVersion;
    std::string remoteReleaseId;
    std::string remotePublishedAtUtc;
    std::string remoteNotes;
    bool usingHotpatch = false;
    bool usingFileSync = false;
    std::size_t deltaFileCount = 0;
    std::uint64_t packageBytes = 0;
    std::uint64_t downloadedBytes = 0;
    std::uint64_t totalBytes = 0;
    double speedBytesPerSec = 0.0;
    std::string manifestUrl;
    std::string statusMessage;
    std::string errorMessage;
    std::string justUpdatedBanner;
};

/// Live diagnostic log & performance health snapshot displayed in Plan 2's diagnostic popup.
struct DiagnosticUiState {
    bool uploading = false;
    bool autoUploadEnabled = true;
    bool lastUploadOk = false;
    std::string lastBundleId;
    std::string lastStatusMessage;
    std::string lastErrorMessage;
    std::string lastLocalArchivePath;
    int autoUploadCount = 0;
    double fpsNow = 0.0;
    double fpsP50 = 0.0;
    double fpsP1 = 0.0;
    double frameMsP99 = 0.0;
    double frameMsMax = 0.0;
    std::uint32_t hitchCount100ms = 0;
    std::uint32_t hitchCount250ms = 0;
    double rssMb = 0.0;
};

/// Live offline HD maps pack download/install state displayed in Plan 2's top bar and maps popup.
struct OfflineMapsUiState {
    int state = 0; ///< 0=Idle,1=Checking,2=NotInstalled,3=Installed,4=UpdateAvailable,5=Downloading,6=Verifying,7=Extracting,8=Error
    std::string mapsDir;
    std::uint64_t freeDiskBytes = 0;
    bool hasRemotePack = false;
    std::string remoteUrl;
    std::string remoteSha256;
    std::uint64_t remoteBytes = 0;
    std::uint64_t remoteFileCount = 0;
    std::string remoteUpdatedAtUtc;
    bool installedLocally = false;
    bool installedMarkerMatch = false;
    std::string installedAtUtc;
    std::uint64_t installedFileCount = 0;
    std::uint64_t downloadedBytes = 0;
    std::uint64_t totalBytes = 0;
    double speedBytesPerSec = 0.0;
    std::uint64_t verifiedBytes = 0;
    std::uint64_t extractedFiles = 0;
    std::uint64_t totalFiles = 0;
    std::string statusMessage;
    std::string errorMessage;
};

/// Timestamped live runtime / event log line shown beside the bottom Entity Roster.
struct RuntimeLogEntry {
    double simTimeS = 0.0;
    int level = 0; ///< 0=info, 1=warn, 2=error, 3=combat/event
    std::string text;
};

/// Live 3-D viewport loading curtain state covering scenario boot/restart/replay until all
/// entities, 3-D models, clouds/ocean GPU resources, and camera framing are settled.
struct SceneLoadingState {
    bool active = false;
    bool fadingOut = false;
    float alpha = 0.0f;       ///< [0..1] opacity of curtain (1 = opaque, fades smoothly to 0)
    float progress01 = 0.0f;  ///< [0..1] visual readiness progress
    bool isRestart = false;
    bool isReplay = false;
    bool cloudsReady = false;
    bool runnerReady = false;
    bool entitiesReady = false;
    bool cameraReady = false;
    int entityCount = 0;
    double elapsedSeconds = 0.0;
    std::string scenarioId;
    std::string scenarioTitle;
    std::string phaseText;
};

/// Auto-detected external code editor preset shown in the External Editor Settings modal.
struct ExternalEditorPreset {
    std::string id;
    std::string displayName;
    std::string executablePath;
    std::string defaultArgs;
};

/// One executable Python Live Scenario (`scenarios/<id>/main.py` or `scenario.py`) shared live between Humans and MCP.
struct LiveScenarioItem {
    std::string id;
    std::string title;
    std::string description;
    std::vector<std::string> tags;
    std::string scriptPath;
    std::string pythonCode;
    std::string entryFile = "main.py";
    std::vector<std::string> projectFiles;
    std::string activeFile = "main.py";
    std::unordered_map<std::string, std::string> fileContents;
    std::string sourceLabel; ///< e.g. "MCP" or ""
    double originLatDeg = 37.6;
    double originLonDeg = -122.4;
    double localSolarHour = 14.2;
    std::string weather = "few";
    int seaState = 3;
    bool startInTacview = false;
    bool isRunningLive = false;
    std::vector<ChildReplayRun> derivedRuns;
};

/// Host-consumed action emitted by the Live Scenario Workbench (CRUD, multi-file editing, live run, child replay).
struct WorkbenchAction {
    enum class Kind {
        None,
        CreateScenario,
        CloneScenario,
        SaveScenarioCode,
        DeleteScenario,
        OpenExternalEditor,
        RunLiveScenario,
        ReplayChildRun,
        DeleteChildRun,
        CreateProjectFile,
        SaveProjectFile,
        DeleteProjectFile,
        OpenProjectExternalDir,
        SelectProjectFile,
        ToggleRecordDerived,
        SwitchWorkspaceTab,
        CheckForUpdates,
        StartHotUpdateDownload,
        CancelHotUpdateDownload,
        ApplyHotUpdateAndRestart,
        UploadDiagnosticLog,
        ToggleAutoUploadLogs,
        OpenLocalLogsDir,
        CheckOfflineMapsPack,
        StartOfflineMapsDownload,
        CancelOfflineMapsDownload,
        OpenLocalMapsDir,
        CancelSceneLoading,
        BrowseExternalEditor,
        SaveExternalEditorConfig,
        ExportScenario,
        ImportScenario,
    };

    Kind kind = Kind::None;
    std::string scenarioId;
    std::string newScenarioId;
    std::string relFilePath;
    std::string pythonCode;
    std::string childRunId;
    std::string fsrecPath;
    std::string note;
    std::string editorPath;
    std::string editorArgs;
    int editorLine = 1;
    bool flag = false;
    bool recordDerivedReplay = false;
    std::int64_t seed = -1;
};

// =============================================================================
// Legacy compatibility types retained so existing callers & unit tests compile cleanly.
// =============================================================================

struct ScenarioMapEntity {
    std::string callsign;
    std::string type;
    std::string side;
    std::string role;
    double latDeg = 0.0;
    double lonDeg = 0.0;
    double altitudeM = 0.0;
    double headingDeg = 0.0;
    double orbitRadiusM = 0.0;
    bool isCarrier = false;
    bool isStobar = false;
};

struct ScenarioCard {
    std::string id;
    std::string titleZh;
    std::string titleEn;
    std::string subtitle;
    std::string summaryZh;
    std::string category;
    std::string categoryZh;
    std::string locationLabel;
    std::string difficulty;
    std::string recommendedViewMode = "realistic";
    std::string weatherPreset = "scattered";
    std::string theatreName;
    double durationS = 180.0;
    double centerLatDeg = 37.62;
    double centerLonDeg = -122.38;
    double solarLocalHours = 14.0;
    int seaState = 2;
    std::string primaryAircraft = "f16c";
    double primaryAltitudeM = 6000.0;
    double primaryAirspeedMs = 240.0;
    std::size_t aircraftCount = 0;
    std::size_t blueCount = 0;
    std::size_t redCount = 0;
    bool hasCarriers = false;
    bool hasDatalinks = false;
    std::string rosterPreview;
    std::vector<std::string> carrierNames;
    std::vector<ScenarioMapEntity> mapEntities;
    std::filesystem::path filePath;
};

struct ReplayEntry {
    std::string id;
    std::string titleZh;
    std::string subtitleZh;
    std::string categoryZh;
    std::string artStyle;
    std::filesystem::path filePath;
    double durationS = 0.0;
    std::uint64_t fileSizeBytes = 0;
    bool hasCarriersSidecar = false;
    bool hasAvionicsSidecar = false;
    bool available = false;
    std::vector<DebriefChapter> chapters;
};

struct LiveSessionInfo {
    std::string pipeName;
    std::uint64_t pid = 0;
    std::size_t vehicleCount = 0;
    std::string description;
    bool attached = false;
};

struct ScenarioLaunchRequest {
    std::string scenarioId;
    std::filesystem::path filePath;
    std::string weatherOverride;
    std::string loadoutOverride;
    int viewMode = static_cast<int>(ViewMode::Realistic);
    bool recordFsrec = false;
    bool restartCurrent = false;
};

struct HubLaunchRequest {
    enum class Kind {
        None = 0,
        ScenarioFile,
        CustomSortie,
        ReplayFile,
        LivePipe,
    };

    Kind kind = Kind::None;
    std::string target;
    std::string scenarioId;
    double seekTimeS = -1.0;
    int followSlot = -1;
    double cameraDistM = 0.0;
    double cameraAzDeg = 148.0;
    double cameraElDeg = 14.0;
    double localSolarHour = 14.2;
    std::string weatherPreset = "few";
    int seaState = 3;
    bool startInTacview = false;
    bool recordFsrec = false;
    bool restartCurrent = false;
    std::string loadoutOverride;
    std::string theaterId;
    std::string aircraftType;
    std::string actionId;
};

enum class HubTab : int {
    FeaturedScenarios = 0,
    QuickSortieBuilder = 1,
    ReplayTheater = 2,
    LiveAiSessions = 3,
};

/// Live Scenario Workbench ("实时场景工作台") for flightsim-viewer.
/// Single unified split-view product entry:
/// - Left 34%: Dynamic Live Scenario Registry (`scenarios/<id>/scenario.py`, shared with MCP CRUD)
///   with strictly nested child Derived Replays (`↳ 衍生回放 (N)`) underneath the selected scenario.
/// - Right 66%: Live Scenario Inspector, execution controls (real-time 1x launch, optional derived replay
///   recording, optional seed, save, external editor), built-in monospace Python script editor with synced
///   line-number gutter, status bar, and collapsible syntax/runtime console strip.
class ScenarioHubGui : public vsg::Inherit<vsg::Command, ScenarioHubGui> {
public:
    explicit ScenarioHubGui(std::shared_ptr<ViewerControls> controls);

    /// Install multi-tier DPI-scaled Chinese product fonts + Consolas/CJK monospace code font into `io.Fonts`.
    static ProductFonts installProductFonts(ImGuiIO& io,
                                            const std::filesystem::path& cjkFontPath,
                                            float dpiScale = 1.0f);

    /// Currently installed multi-tier product font handles (safe to inspect even before install).
    static const ProductFonts& productFonts() noexcept;

    /// Comprehensive UTF-8 glyph seed covering all zh-CN labels in the Live Scenario Workbench & HUD.
    static const char* productGlyphSeedText() noexcept;

    /// Lightweight static Python syntax / structure check used by the built-in code editor console.
    /// Returns true if syntax looks structurally valid; writes human-readable zh-CN status into `outMessage`.
    static bool quickCheckPythonSyntax(const std::string& code, std::string& outMessage);

    // -------------------------------------------------------------------------
    // Wave-5 Live Scenario Workbench Primary API
    // -------------------------------------------------------------------------

    /// Populate the live scenario registry dynamically from `scenarios/<id>/scenario.py`.
    void setScenarios(const std::vector<LiveScenarioItem>& items);
    const std::vector<LiveScenarioItem>& liveScenarios() const noexcept { return liveScenarios_; }

    /// Diagnostic inspection of the parsed tactical preview entities and OOB summary for a scenario item.
    std::size_t previewEntityCount(const LiveScenarioItem& item) const;
    std::string previewOobSummary(const LiveScenarioItem& item) const;

    /// Apply an external editor or MCP disk update for `id` (syncs open editor buffer and shows notice).
    void updateScenarioCodeExternal(const std::string& id, const std::string& code);

    /// Update the collapsible console strip with Python syntax check or live runner stdout/stderr output.
    void setConsoleOutput(const std::string& text, bool isError = false);
    const std::string& consoleOutput() const noexcept { return consoleOutput_; }
    bool consoleIsError() const noexcept { return consoleIsError_; }

    /// Update the embedded MCP server endpoint badge shown in the Top Header Strip (and mirrors to ViewerControls).
    void setMcpEndpoint(const std::string& url, bool online = true);
    const std::string& mcpEndpoint() const noexcept { return mcpEndpointUrl_; }
    bool mcpOnline() const noexcept { return mcpOnline_; }

    /// Indicate whether a live simulation or child replay is already running behind the Workbench
    /// (controls visibility of `[关闭 (Esc)]` in the header strip).
    void setSimulationRunning(bool running) noexcept { simulationRunning_ = running; }
    bool simulationRunning() const noexcept { return simulationRunning_; }

    /// Consume the next queued Workbench CRUD / Editor / Run / Child-Replay action.
    bool takeWorkbenchAction(WorkbenchAction& out);

    /// Select a Live Scenario by ID and load its script into the editor buffer. Returns true if found.
    bool selectScenarioById(const std::string& id);
    const std::string& selectedScenarioId() const noexcept { return selectedScenarioId_; }

    /// Editor inspection helpers.
    bool isEditorDirty() const noexcept { return editorDirty_; }
    const std::string& currentEditorCode() const noexcept { return editorBuffer_; }
    void setRecordDerivedReplay(bool enabled) noexcept { recordDerivedReplay_ = enabled; }
    bool recordDerivedReplay() const noexcept { return recordDerivedReplay_; }

    void setActiveScenario(std::string scenarioId, std::string statusMessage = {});
    const std::string& activeScenarioId() const noexcept { return activeScenarioId_; }

    void setStatusMessage(std::string message, bool isError = false);

    void setOpen(bool open) noexcept {
        if (controls_) controls_->scenarioHubOpen.store(open, std::memory_order_relaxed);
    }
    bool isOpen() const noexcept {
        return controls_ && controls_->scenarioHubOpen.load(std::memory_order_relaxed);
    }

    /// Update the live/replayed project file content (loaded on demand or synced from host/disk/MCP).
    void setProjectFileContent(const std::string& scenarioId, const std::string& relPath, const std::string& content);

    /// Update the active vehicle roster displayed in Plan 2's bottom tray and left outline.
    void setActiveVehicleRoster(std::vector<VehicleRosterRow> rows, int selectedIndex);

    /// Update active aircraft carriers shown in the bottom Entity Roster & CarrierDeck widget.
    void setActiveCarriers(std::vector<CarrierRosterRow> carriers);

    /// Update live aerial refueling telemetry rendered in the AerialRefuel widget.
    void setAerialRefuelTelemetry(std::vector<RefuelTelemetryRow> rows);

    /// Update live atmosphere & focused terrain-clearance telemetry rendered in the EnvTerrain widget.
    void setEnvironmentTelemetry(EnvTerrainSnapshot env);

    /// Bind inline widget providers (AvionicsMfdGui & MissionGui) hosted inside Plan-2's modular Right Dock.
    void setRightDockProviders(const AvionicsMfdGui* avionics, const MissionGui* mission) noexcept {
        avionicsProvider_ = avionics;
        missionProvider_ = mission;
    }

    /// Modular Right Dock customizable Tab & Widget configuration (persisted via ViewerPrefs).
    void setRightDockLayout(RightDockLayout layout);
    const RightDockLayout& rightDockLayout() const noexcept { return rightDockLayout_; }

    /// Append a line to the live runtime log pane docked beside the bottom Entity Roster.
    void appendLogLine(double simTimeS, std::string text, int level = 0);
    void clearRuntimeLog();

    /// Update OTA hot-update, offline maps pack & diagnostic log status displayed in Plan 2's top bar.
    void setUpdateUiState(UpdateUiState state);
    void setDiagnosticUiState(DiagnosticUiState state);
    void setOfflineMapsUiState(OfflineMapsUiState state);

    /// Update 3-D scene initialization loading curtain state (hides uninitialized 3-D world until ready).
    void setSceneLoadingState(SceneLoadingState state);
    const SceneLoadingState& sceneLoadingState() const noexcept { return sceneLoading_; }

    /// Configure external editor settings and auto-detected installed editor presets.
    void setExternalEditorConfig(std::string path, std::string args,
                                 std::vector<ExternalEditorPreset> detectedPresets = {});
    /// Update the live draft path buffer inside the External Editor modal (e.g. after native Browse dialog).
    void setExternalEditorDraftPath(const std::string& path);
    const std::string& externalEditorPath() const noexcept { return extEditorPath_; }
    const std::string& externalEditorArgs() const noexcept { return extEditorArgs_; }

    /// Read recent runtime log & active entity summary lines for diagnostic bundle packaging.
    std::vector<std::string> recentRuntimeLogLines(std::size_t maxLines = 400) const;
    std::vector<std::string> activeEntitySummaryLines() const;

    /// Update live/replay telemetry displayed in Plan 2's single-row top bar and center replay scrubber pill.
    void setLiveTelemetry(double simTimeS, double fps, const std::string& focusedName,
                          bool isReplay, const std::string& activeRunId,
                          std::uint64_t seed, bool recordingDerived);

    /// Relative POSIX path of the currently active open file in the code editor (e.g. "main.py").
    std::string activeOpenFilePath() const;

    /// Register 16:9 ImGui texture handles for scenario preview cards & Hero Inspector banners.
    /// Zero handles safely fall back to a multi-stop atmospheric gradient (headless unit tests).
    void setScenarioThumbnails(std::unordered_map<std::string, std::uintptr_t> texturesByScenarioId,
                               std::uintptr_t fallbackEarthTex = 0);

    /// Open (or activate) a scenario project tab in Plan 2's top tab-bar.
    void openScenarioWorkspaceTab(const std::string& scenarioId, bool focusTab = true, bool showCodeDock = false);

    /// Currently active scenario ID in Plan 2 workspace tab (or empty when on Scenario List tab).
    std::string activeWorkspaceScenarioId() const;

    /// Consume a pending user Refresh request (re-scan `scenarios/*` & `runs/`).
    bool takeRefreshRequest();

    // -------------------------------------------------------------------------
    // Legacy compatibility shims (preserve source/test compatibility cleanly)
    // -------------------------------------------------------------------------

    static bool parseScenarioCard(const std::filesystem::path& path, ScenarioCard& out, std::string* error = nullptr);
    static std::vector<ScenarioCard> scanScenarios(const std::filesystem::path& dir);
    static std::vector<ReplayEntry> scanReplays(const std::filesystem::path& recordingsDir);

    void setScenarios(std::vector<ScenarioCard> cards);
    const std::vector<ScenarioCard>& scenarios() const noexcept { return legacyCards_; }

    void setReplays(std::vector<ReplayEntry> replays);
    const std::vector<ReplayEntry>& replays() const noexcept { return legacyReplays_; }

    void setLiveSessions(std::vector<LiveSessionInfo> sessions);
    const std::vector<LiveSessionInfo>& liveSessions() const noexcept { return legacyLiveSessions_; }

    void setActiveTab(HubTab tab) noexcept { activeTab_ = static_cast<int>(tab); }
    HubTab activeTab() const noexcept { return static_cast<HubTab>(activeTab_); }

    bool takeLaunchRequest(HubLaunchRequest& out);
    bool takeLaunchRequest(ScenarioLaunchRequest& out);
    std::filesystem::path takeSelectedScenarioPath();

    void record(vsg::CommandBuffer&) const override;

private:
    LiveScenarioItem* findScenarioMutable(const std::string& id) const noexcept;
    const LiveScenarioItem* findScenarioById(const std::string& id) const noexcept;
    const LiveScenarioItem* findSelectedScenario() const noexcept;
    void loadSelectedCodeIntoEditor(const LiveScenarioItem* item) const;
    void loadProjectFileIntoEditor(const LiveScenarioItem* item, const std::string& relPath,
                                   bool emitSelectIfMissing) const;
    void queueAction(WorkbenchAction action) const;
    std::string makeUniqueScenarioId(const std::string& base) const;
    static std::string makeStarterPythonScript(const std::string& id, const std::string& title);
    static std::string makeEmptyEarthPythonScript(const std::string& id, const std::string& title,
                                                  const std::string& description);
    std::uintptr_t resolveScenarioThumbnail(const std::string& scenarioId) const noexcept;
    void recordPlan2Shell() const;
    void recordLegacyWorkbench() const;

    std::shared_ptr<ViewerControls> controls_;

    // Primary Live Scenario Registry state
    mutable std::vector<LiveScenarioItem> liveScenarios_;
    std::string activeScenarioId_;
    mutable std::string statusMessage_;
    bool statusIsError_ = false;
    mutable double statusShownAtS_ = -1.0;
    mutable bool statusJustUpdated_ = false;
    bool simulationRunning_ = false;

    std::string mcpEndpointUrl_ = "http://127.0.0.1:19540/mcp";
    bool mcpOnline_ = true;

    std::string consoleOutput_;
    bool consoleIsError_ = false;

    std::unordered_map<std::string, std::uintptr_t> scenarioThumbnails_;
    std::uintptr_t fallbackEarthThumbnail_ = 0;

    // Plan-2 multi-tab workspace, vehicle roster, live telemetry & modal states
    mutable std::vector<std::string> openProjectTabs_;
    mutable std::unordered_map<std::string, std::vector<std::string>> openFileTabsByScenario_;
    mutable std::unordered_map<std::string, std::string> activeFileByScenario_;
    mutable std::unordered_map<std::string, std::string> unsavedFileBuffers_;
    mutable std::string editorLoadedScenarioId_;
    mutable std::string editorLoadedRelPath_;
    mutable std::vector<VehicleRosterRow> vehicleRoster_;
    mutable std::vector<CarrierRosterRow> carrierRoster_;
    mutable std::vector<RefuelTelemetryRow> refuelTelemetry_;
    EnvTerrainSnapshot envTelemetry_{};
    mutable std::deque<std::pair<float, float>> envTerrainHistory_;
    mutable double envTerrainLastSampleS_ = -1.0;
    mutable std::string envTerrainLastCallsign_;
    mutable std::deque<RuntimeLogEntry> runtimeLog_;
    mutable bool runtimeLogAutoScroll_ = true;
    const AvionicsMfdGui* avionicsProvider_ = nullptr;
    const MissionGui* missionProvider_ = nullptr;
    mutable RightDockLayout rightDockLayout_ = defaultRightDockLayout();

    // Right Dock Tab CRUD modal state
    mutable bool rightTabModalOpen_ = false;
    mutable bool rightTabModalFocusInput_ = false;
    mutable bool rightTabModalIsNew_ = true;
    mutable int rightTabEditIndex_ = -1;
    mutable char rightTabNameBuf_[96] = {};
    mutable std::vector<RightDockWidgetItem> rightTabDraftWidgets_;

    mutable int selectedVehicleIdx_ = 0;
    double liveSimTimeS_ = 0.0;
    double liveFps_ = 0.0;
    std::string liveFocusedName_;
    bool liveIsReplay_ = false;
    std::string liveActiveRunId_;
    std::uint64_t liveSeed_ = 0;
    bool liveRecordingDerived_ = false;

    // Plan-2 modal dialog states (New Scenario / New File)
    mutable bool newProjModalOpen_ = false;
    mutable bool newProjFocusInput_ = false;
    mutable char newProjTitleBuf_[128] = {};
    mutable char newProjDescBuf_[256] = {};
    mutable bool newFileModalOpen_ = false;
    mutable bool newFileFocusInput_ = false;
    mutable char newFilePathBuf_[192] = {};
    mutable std::string newFileError_;

    // UI selection, search & editor state
    mutable std::string selectedScenarioId_;
    mutable char searchBuf_[128] = {};
    mutable char seedBuf_[32] = {};
    mutable bool recordDerivedReplay_ = false;
    mutable std::string editorBuffer_;
    mutable std::string loadedEditorCode_;
    mutable bool editorDirty_ = false;
    mutable int editorCursorLine_ = 1;
    mutable int editorCursorCol_ = 1;
    mutable int editorCursorBytePos_ = 0;
    mutable bool consoleExpanded_ = false;
    mutable bool externalSyncFlag_ = false;
    mutable std::string externalSyncScenarioId_;
    mutable std::string confirmDeleteId_;
    mutable double mcpCopiedFeedbackUntilS_ = -1.0;
    UpdateUiState updateUi_{};
    DiagnosticUiState diagUi_{};
    OfflineMapsUiState mapsUi_{};
    SceneLoadingState sceneLoading_{};
    mutable char diagNoteBuf_[256] = {};
    mutable double diagCopiedFeedbackUntilS_ = -1.0;
    mutable double mapsUrlCopiedFeedbackUntilS_ = -1.0;

    // Built-in code editor upgrades (Find/Replace, Go-to-Line, zoom, smart indent) & External Editor modal
    mutable bool editorFindOpen_ = false;
    mutable bool editorReplaceOpen_ = false;
    mutable bool editorFindFocus_ = false;
    mutable bool editorFindCaseSensitive_ = false;
    mutable char editorFindBuf_[160] = {};
    mutable char editorReplaceBuf_[160] = {};
    mutable int editorActiveMatchIdx_ = 0;
    mutable bool editorGotoOpen_ = false;
    mutable bool editorGotoFocus_ = false;
    mutable char editorGotoBuf_[24] = {};
    mutable int editorPendingJumpByte_ = -1;
    mutable int editorPendingJumpSelEnd_ = -1;
    mutable float editorFontScale_ = 1.0f;
    mutable bool editorRequestIndentAction_ = false;
    mutable bool editorRequestAutoNewline_ = false;
    // IDE chrome: collapsible explorer, minimap (token colour runs cached per buffer hash) and deferred scroll.
    mutable bool editorExplorerCollapsed_ = false;
    mutable float editorPendingScrollY_ = -1.0f;
    struct MinimapRun {
        int line = 0;
        int col0 = 0;
        int col1 = 0;
        unsigned int col = 0; ///< packed ImU32 run colour
    };
    mutable std::vector<MinimapRun> minimapRuns_;
    mutable std::size_t minimapHash_ = 0;
    mutable int minimapLineCount_ = 0;
    mutable bool minimapDragging_ = false;
    // Standalone / detached floating & maximizable built-in code editor window
    mutable bool editorStandaloneOpen_ = false;
    mutable bool editorStandaloneMaximized_ = false;
    mutable bool editorStandaloneGeomInit_ = false;
    mutable bool editorStandaloneBringToFront_ = false;
    mutable std::string editorStandaloneScenarioId_;
    mutable float editorStandalonePosX_ = 0.0f;
    mutable float editorStandalonePosY_ = 0.0f;
    mutable float editorStandaloneW_ = 0.0f;
    mutable float editorStandaloneH_ = 0.0f;

    // Live real-time tactical situation preview cache (parsed directly from scenario source/params)
    struct TacticalPreviewEntity {
        int kind = 0;            ///< 0=Fighter, 1=Awacs, 2=Ew, 3=Tanker, 4=Carrier, 5=Runway, 6=Sam/GroundSite
        int side = 0;            ///< 0=blue, 1=red, 2=infra/neutral
        std::string label;
        std::string typeShort;
        float eastKm = 0.0f;
        float northKm = 0.0f;
        float headingDeg = 90.0f;
        float altM = 8000.0f;
        float speedMs = 280.0f;
        float lengthKm = 0.0f;   ///< runway strip length or orbit span
    };
    struct TacticalPreviewPlot {
        std::size_t sourceHash = 0;
        double originLat = 37.5;
        double originLon = -123.0;
        float centerEastKm = 0.0f;
        float centerNorthKm = 0.0f;
        float halfSpanKm = 50.0f;
        float separationKm = 0.0f;
        float sepMinKm = 0.0f;
        float sepMaxKm = 0.0f;
        bool hasDatalink = false;
        bool isRandomized = false;
        bool isWvrMerge = false;
        bool isCarrierOps = false;
        bool isRefuelOps = false;
        bool isRunwayOps = false;
        int blueCount = 0;
        int redCount = 0;
        int carrierCount = 0;
        std::string oobSummary;
        std::vector<TacticalPreviewEntity> entities;
    };
    mutable std::unordered_map<std::string, TacticalPreviewPlot> tacticalPlotCache_;
    const TacticalPreviewPlot& getOrBuildTacticalPlot(const LiveScenarioItem& item) const;

    mutable std::string extEditorPath_;
    mutable std::string extEditorArgs_;
    std::vector<ExternalEditorPreset> detectedEditors_;
    mutable bool extEditorModalOpen_ = false;
    mutable char extEditorPathBuf_[1024] = {};
    mutable char extEditorArgsBuf_[512] = {};
    mutable std::string extEditorStatusMsg_;

    // Pending actions consumed by viewer loop (FIFO queue prevents dropping paired actions)
    mutable std::deque<WorkbenchAction> pendingWorkbenchActions_;
    mutable bool hasPendingRefresh_ = false;

    // Edge-only focus & Escape tracking (prevents focus stealing & Esc double-toggle)
    mutable bool wasOpenPrevFrame_ = false;
    mutable bool wasTextInputPrevFrame_ = false;

    // Legacy compatibility storage
    std::vector<ScenarioCard> legacyCards_;
    std::vector<ReplayEntry> legacyReplays_;
    std::vector<LiveSessionInfo> legacyLiveSessions_;
    mutable int activeTab_ = static_cast<int>(HubTab::FeaturedScenarios);
    mutable bool hasPendingHubLaunch_ = false;
    mutable HubLaunchRequest pendingHubLaunch_{};
};

} // namespace fsim::ui
