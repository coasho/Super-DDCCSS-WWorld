#pragma once

#include "visualization/ui/DebriefTimeline.h"
#include "visualization/ui/ViewerControls.h"

#include <vsg/all.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

struct ImFont;
struct ImGuiIO;

namespace fsim::ui {

/// Multi-tier DPI-scaled Chinese & monospace code typography atlas handles for the Live Scenario Workbench.
struct ProductFonts {
    ImFont* title = nullptr;     ///< 28 px * dpiScale (bold display masthead)
    ImFont* header = nullptr;    ///< 20 px * dpiScale (bold section / inspector header)
    ImFont* cardTitle = nullptr; ///< 17 px * dpiScale (bold scenario row title & primary CTA)
    ImFont* body = nullptr;      ///< 14.5 px * dpiScale (primary body copy & controls)
    ImFont* micro = nullptr;     ///< 12 px * dpiScale (compact telemetry & metadata)
    ImFont* code = nullptr;      ///< 14 px * dpiScale monospace (Consolas + merged CJK glyphs for Python scripts)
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

/// One executable Python Live Scenario (`scenarios/<id>/scenario.py`) shared live between Humans and MCP.
struct LiveScenarioItem {
    std::string id;
    std::string title;
    std::string description;
    std::vector<std::string> tags;
    std::string scriptPath;
    std::string pythonCode;
    double originLatDeg = 37.6;
    double originLonDeg = -122.4;
    double localSolarHour = 14.2;
    std::string weather = "few";
    int seaState = 3;
    bool startInTacview = false;
    bool isRunningLive = false;
    std::vector<ChildReplayRun> derivedRuns;
};

/// Host-consumed action emitted by the Live Scenario Workbench (CRUD, script editing, live run, child replay).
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
    };

    Kind kind = Kind::None;
    std::string scenarioId;
    std::string newScenarioId;
    std::string pythonCode;
    std::string childRunId;
    std::string fsrecPath;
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

    /// Consume a pending user Refresh request (re-scan `scenarios/*/scenario.py` & `runs/`).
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
    const LiveScenarioItem* findSelectedScenario() const noexcept;
    void loadSelectedCodeIntoEditor(const LiveScenarioItem* item) const;
    void queueAction(WorkbenchAction action) const;
    std::string makeUniqueScenarioId(const std::string& base) const;
    static std::string makeStarterPythonScript(const std::string& id, const std::string& title);

    std::shared_ptr<ViewerControls> controls_;

    // Primary Wave-5 Live Scenario Registry state
    std::vector<LiveScenarioItem> liveScenarios_;
    std::string activeScenarioId_;
    std::string statusMessage_;
    bool statusIsError_ = false;
    bool simulationRunning_ = false;

    std::string mcpEndpointUrl_ = "http://127.0.0.1:19540/mcp";
    bool mcpOnline_ = true;

    std::string consoleOutput_;
    bool consoleIsError_ = false;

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
    mutable bool consoleExpanded_ = true;
    mutable bool externalSyncFlag_ = false;
    mutable std::string externalSyncScenarioId_;
    mutable std::string confirmDeleteId_;
    mutable double mcpCopiedFeedbackUntilS_ = -1.0;

    // Pending actions consumed by viewer loop
    mutable bool hasPendingWorkbenchAction_ = false;
    mutable WorkbenchAction pendingWorkbenchAction_{};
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
