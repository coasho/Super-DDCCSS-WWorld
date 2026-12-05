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

/// Multi-tier DPI-scaled Chinese typography atlas handles for the Aerospace Command Center.
struct ProductFonts {
    ImFont* title = nullptr;     ///< 28 px * dpiScale (bold display masthead)
    ImFont* header = nullptr;    ///< 20 px * dpiScale (bold section / briefing header)
    ImFont* cardTitle = nullptr; ///< 17 px * dpiScale (bold card title & primary CTA)
    ImFont* body = nullptr;      ///< 14.5 px * dpiScale (primary body copy & controls)
    ImFont* micro = nullptr;     ///< 12 px * dpiScale (compact telemetry & chart axis ticks)
    float dpiScale = 1.0f;
    bool loaded = false;
};

/// Lightweight parsed tactical map entity extracted from `fsim.scenario.v1` JSON for the 2-D preview chart.
struct ScenarioMapEntity {
    std::string callsign;
    std::string type;
    std::string side;       ///< "blue", "red", "neutral"
    std::string role;       ///< "fighter", "tanker", "awacs", "bomber", "ew", "carrier"
    double latDeg = 0.0;
    double lonDeg = 0.0;
    double altitudeM = 0.0;
    double headingDeg = 0.0;
    double orbitRadiusM = 0.0;
    bool isCarrier = false;
    bool isStobar = false;
};

/// Summary metadata for one declarative `fsim.scenario.v1` JSON file shown in ScenarioHubGui.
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
    std::string recommendedViewMode = "realistic"; ///< "realistic" or "tacview"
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

/// Curated or discovered `.fsrec` replay card shown in the Replay Theater tab.
struct ReplayEntry {
    std::string id;
    std::string titleZh;
    std::string subtitleZh;
    std::string categoryZh;    ///< e.g. "航母实录", "空中加油", "起降碰撞", "录制回放"
    std::string artStyle;      ///< "plan_carriers", "usn_carriers", "aerial_refuel", "runway_collision", "generic"
    std::filesystem::path filePath;
    double durationS = 0.0;
    std::uint64_t fileSizeBytes = 0;
    bool hasCarriersSidecar = false;
    bool hasAvionicsSidecar = false;
    bool available = false;    ///< True when the `.fsrec` file exists on disk
    std::vector<DebriefChapter> chapters;
};

/// Active external IPC / shared-memory AI or RL training session discovered by the viewer.
struct LiveSessionInfo {
    std::string pipeName;      ///< Published world / IPC pipe name
    std::uint64_t pid = 0;     ///< Publisher OS process ID
    std::size_t vehicleCount = 0;
    std::string description;   ///< Optional one-line status or environment summary
    bool attached = false;     ///< True if viewer is currently mirroring this world
};

/// Legacy scenario launch request retained for full source/test compatibility with ScenarioLoader.
struct ScenarioLaunchRequest {
    std::string scenarioId;
    std::filesystem::path filePath;
    std::string weatherOverride;  ///< empty = use scenario weather; else clear|few|scattered|broken|overcast|rain
    std::string loadoutOverride;  ///< empty = use scenario loadout; else clean|air_superiority|external_tanks
    int viewMode = static_cast<int>(ViewMode::Realistic);
    bool recordFsrec = false;
    bool restartCurrent = false;
};

/// Unified self-contained launch / hot-swap action emitted by the Aerospace Command Center.
/// Consumed by `main.cpp` via `takeLaunchRequest(HubLaunchRequest&)`.
struct HubLaunchRequest {
    enum class Kind {
        None = 0,
        ScenarioFile,
        CustomSortie,
        ReplayFile,
        LivePipe,
    };

    Kind kind = Kind::None;
    std::string target;                ///< Scenario JSON path, `.fsrec` path, or live IPC pipe/world name
    std::string scenarioId;            ///< Scenario identifier (populated for ScenarioFile)
    double seekTimeS = -1.0;           ///< Replay seek timestamp (< 0 = start from beginning)
    int followSlot = -1;               ///< Initial followed vehicle slot (< 0 = default)
    double cameraDistM = 0.0;          ///< Optional close-up camera distance (<= 0 = hero framing)
    double cameraAzDeg = 148.0;        ///< Camera azimuth degrees
    double cameraElDeg = 14.0;         ///< Camera elevation degrees
    double localSolarHour = 14.2;      ///< Local solar time [0..24)
    std::string weatherPreset = "few"; ///< empty = scenario default; else clear|few|scattered|broken|overcast|rain
    int seaState = 3;                  ///< Douglas sea state [0..6]
    bool startInTacview = false;       ///< Launch directly into Tacview 3-D tactical view
    bool recordFsrec = false;          ///< Record launched sortie to `.fsrec`
    bool restartCurrent = false;       ///< Restart currently running scenario
    std::string loadoutOverride;       ///< Optional loadout override for ScenarioFile

    // Custom Sortie Builder fields (Kind::CustomSortie) — aligned 1:1 with ScenarioLoader::QuickSortieSpec
    std::string theaterId;             ///< CV-16 | CV-17 | CV-18 | CVN-78 | CVN-76 | CVN-68 | KSFO | OPEN_SKY
    std::string aircraftType;          ///< jsbsim:j20a | jsbsim:su27s | jsbsim:fa18c | jsbsim:ea18g | jsbsim:rafale | ...
    std::string actionId;              ///< carrier_launch | carrier_trap | deck_inspect | air_refuel | dogfight_1v1 | free_flight | runway_takeoff | runway_approach
};

/// Top-level navigation mode inside the Aerospace Command Center modal.
enum class HubTab : int {
    FeaturedScenarios = 0,
    QuickSortieBuilder = 1,
    ReplayTheater = 2,
    LiveAiSessions = 3,
};

/// Aerospace Command Center Modal ("指挥大厅 / 任务中心") for flightsim-viewer.
/// Full-product glassmorphic command deck with custom ImDrawList vector art, 2-D tactical
/// situational map, zero-CLI Quick Sortie & Carrier Builder, Replay Theater with 1-click
/// chapter jump chips, and Live AI / RL session attachment.
class ScenarioHubGui : public vsg::Inherit<vsg::Command, ScenarioHubGui> {
public:
    explicit ScenarioHubGui(std::shared_ptr<ViewerControls> controls);

    /// Install multi-tier DPI-scaled Chinese product fonts (`Title 28px`, `Header 20px`,
    /// `CardTitle 17px`, `Body 14.5px`, `Micro 12px`) into `io.Fonts` before atlas upload.
    static ProductFonts installProductFonts(ImGuiIO& io,
                                            const std::filesystem::path& cjkFontPath,
                                            float dpiScale = 1.0f);

    /// Currently installed multi-tier product font handles (safe to inspect even before install).
    static const ProductFonts& productFonts() noexcept;

    /// Comprehensive UTF-8 glyph seed covering all zh-CN labels in the Command Center & HUD.
    static const char* productGlyphSeedText() noexcept;

    /// Parse one `fsim.scenario.v1` JSON file into a ScenarioCard (returns false on invalid schema/JSON).
    static bool parseScenarioCard(const std::filesystem::path& path, ScenarioCard& out, std::string* error = nullptr);

    /// Discover and parse all valid `*.json` scenarios in `dir` sorted by filename.
    static std::vector<ScenarioCard> scanScenarios(const std::filesystem::path& dir);

    /// Discover curated showcase + user `.fsrec` recordings in `recordingsDir`.
    static std::vector<ReplayEntry> scanReplays(const std::filesystem::path& recordingsDir);

    void setScenarios(std::vector<ScenarioCard> cards);
    const std::vector<ScenarioCard>& scenarios() const noexcept { return cards_; }

    void setReplays(std::vector<ReplayEntry> replays);
    const std::vector<ReplayEntry>& replays() const noexcept { return replays_; }

    void setLiveSessions(std::vector<LiveSessionInfo> sessions);
    const std::vector<LiveSessionInfo>& liveSessions() const noexcept { return liveSessions_; }

    void setActiveScenario(std::string scenarioId, std::string statusMessage = {});
    const std::string& activeScenarioId() const noexcept { return activeScenarioId_; }

    void setStatusMessage(std::string message, bool isError = false);

    void setActiveTab(HubTab tab) noexcept { activeTab_ = static_cast<int>(tab); }
    HubTab activeTab() const noexcept { return static_cast<HubTab>(activeTab_); }

    void setOpen(bool open) noexcept {
        if (controls_) controls_->scenarioHubOpen.store(open, std::memory_order_relaxed);
    }
    bool isOpen() const noexcept {
        return controls_ && controls_->scenarioHubOpen.load(std::memory_order_relaxed);
    }

    /// Consume a pending unified launch/hot-swap request (Featured Scenario, Custom Sortie, Replay, or Live Pipe).
    bool takeLaunchRequest(HubLaunchRequest& out);

    /// Legacy compatibility overload: consumes a pending `Kind::ScenarioFile` request as `ScenarioLaunchRequest`.
    bool takeLaunchRequest(ScenarioLaunchRequest& out);

    /// Convenience compatibility helper: consumes a pending `Kind::ScenarioFile` request and returns its path.
    std::filesystem::path takeSelectedScenarioPath();

    /// Consume a pending user Refresh request (re-scan scenarios, recordings, and live IPC pipes).
    bool takeRefreshRequest();

    /// Select a scenario by id (also synchronizes default view-mode, weather & solar preview). Returns true if found.
    bool selectScenarioById(const std::string& id);

    void record(vsg::CommandBuffer&) const override;

private:
    void syncBuilderCompatibility() const;
    void drawFeaturedScenariosTab(float u, float availW, float availH) const;
    void drawQuickSortieBuilderTab(float u, float availW, float availH) const;
    void drawReplayTheaterTab(float u, float availW, float availH) const;
    void drawLiveAiSessionsTab(float u, float availW, float availH) const;

    std::shared_ptr<ViewerControls> controls_;
    std::vector<ScenarioCard> cards_;
    std::vector<ReplayEntry> replays_;
    std::vector<LiveSessionInfo> liveSessions_;
    std::string activeScenarioId_;
    std::string statusMessage_;
    bool statusIsError_ = false;

    mutable int activeTab_ = static_cast<int>(HubTab::FeaturedScenarios);

    // Tab 0: Featured Scenarios state
    mutable int selectedIndex_ = 0;
    mutable int categoryFilter_ = 0; ///< 0=全部, 1=中美航母舰载, 2=超视距空战, 3=空中加油与特种机
    mutable char searchBuf_[128] = {};
    mutable int weatherIdx_ = 0;     ///< 0=scenario default, 1=clear, 2=few, 3=scattered, 4=rain
    mutable int loadoutIdx_ = 0;     ///< 0=scenario default, 1=air_superiority, 2=clean, 3=external_tanks
    mutable float featuredSolarHour_ = 14.0f;
    mutable int launchViewMode_ = static_cast<int>(ViewMode::Realistic);
    mutable bool recordFsrec_ = false;

    // Tab 1: Quick Sortie & Carrier Builder state
    mutable int builderTheaterIdx_ = 0;  ///< default: CV-16 Liaoning
    mutable int builderAircraftIdx_ = 2; ///< default: Su-27S / heavy carrier fighter
    mutable int builderActionIdx_ = 0;   ///< default: ski-jump / catapult launch
    mutable float builderSolarHour_ = 14.0f;
    mutable int builderWeatherIdx_ = 1;  ///< 0=clear, 1=few, 2=scattered, 3=rain
    mutable int builderSeaState_ = 3;    ///< Douglas sea state [0..6]
    mutable bool builderTacview_ = false;
    mutable bool builderRecordFsrec_ = false;
    mutable std::string builderGuardNotice_;

    // Tab 2: Replay Theater state
    mutable bool replayStartTacview_ = false;
    mutable float replaySolarHour_ = 14.2f;

    // Pending actions consumed by viewer loop
    mutable bool hasPendingHubLaunch_ = false;
    mutable HubLaunchRequest pendingHubLaunch_{};
    mutable bool hasPendingRefresh_ = false;
    mutable bool wasOpenPrevFrame_ = false;
};

} // namespace fsim::ui
