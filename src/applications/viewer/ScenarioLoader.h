#pragma once

#include "applications/viewer/SessionSource.h"
#include "fsim/Carrier.h"
#include "foundation/platform/Process.h"
#include "visualization/ui/ScenarioHubGui.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace fsim::app {

/// Viewer environment configuration passed to ScenarioLoader when starting a live scenario publisher.
struct ScenarioLaunchConfig {
    std::size_t capacity = 256;
    std::filesystem::path jsbsimRoot;
    std::vector<std::string> assetDirs;
    std::string elevationUrl;
    unsigned terrainZoom = 15;
    std::filesystem::path tileCache;
    bool offline = true;
    bool hasTerrain = true;
    std::filesystem::path scenariosDir;
    std::filesystem::path recordingsDir;
};

/// Lightweight entity preview datum extracted directly from a declarative scenario JSON
/// so the Mission Center UI can render a real 2-D Tactical Situational Map before launch.
struct EntityPreview {
    std::string id;
    std::string type;
    std::string side;
    double latDeg = 0.0;
    double lonDeg = 0.0;
    double altM = 0.0;
    double headingDeg = 0.0;
    bool isCarrier = false;
};

/// Rich declarative scenario metadata (superset of ui::ScenarioCard) with geographic daylight,
/// carrier class identity, and 2-D tactical map entity previews.
struct ScenarioMetadata {
    using EntityPreview = fsim::app::EntityPreview;

    // Core fields (matching ui::ScenarioCard)
    std::string id;
    std::string titleZh;
    std::string titleEn;
    std::string summaryZh;
    std::string categoryZh;
    std::string difficulty = "standard";
    std::string recommendedViewMode = "realistic"; ///< "realistic" or "tacview"
    std::string weatherPreset = "few";
    double durationS = 180.0;
    double centerLatDeg = 37.62;
    double centerLonDeg = -122.38;
    std::string primaryAircraft = "f16c";
    double primaryAltitudeM = 6000.0;
    double primaryAirspeedMs = 240.0;
    std::size_t aircraftCount = 0;
    std::size_t blueCount = 0;
    std::size_t redCount = 0;
    std::size_t carrierCount = 0;
    bool hasCarriers = false;
    bool hasDatalinks = false;
    std::string rosterPreview;
    std::filesystem::path filePath;

    // Additive Zero-CLI Product Engine metadata
    std::string subtitle;                  ///< concise 1-line Chinese operational hook
    std::string category = "combat";       ///< "carrier" | "combat" | "refuel" | "special" | "freeflight"
    std::string locationLabel;             ///< e.g. "南海训练海区 · 22.0°N 115.0°E"
    double originLatDeg = 37.62;
    double originLonDeg = -122.38;
    double defaultLocalSolarHour = 14.2;   ///< local solar time -> UTC = fmod(local - lon/15 + 48, 24)
    int defaultSeaState = 3;
    std::string primaryCarrierClass;       ///< e.g. "CV-16 / CV-17 / CV-18", "CVN-78", ""
    std::vector<EntityPreview> entityPreviews;

    /// Project to the legacy ui::ScenarioCard summary struct.
    ui::ScenarioCard toScenarioCard() const;
};

/// 3-click Quick Sortie & Carrier Builder specification synthesized into a valid `fsim.scenario.v1` JSON.
struct QuickSortieSpec {
    /// "CV-16" | "CV-17" | "CV-18" | "CVN-78" | "CVN-76" | "CVN-68" | "KSFO" | "OPEN_SKY"
    std::string theaterId = "CV-18";
    /// e.g. "jsbsim:su27s", "jsbsim:fa18c", "jsbsim:ea18g", "jsbsim:rafale",
    /// "jsbsim:j20a", "jsbsim:j10a", "jsbsim:f35a", "jsbsim:f22a", "jsbsim:f15c",
    /// "jsbsim:f16c", "jsbsim:kc135r", "jsbsim:kc46a", "jsbsim:e7a", "jsbsim:b52h"
    std::string aircraftType = "jsbsim:fa18c";
    /// "carrier_launch" | "carrier_trap" | "deck_inspect" | "air_refuel" |
    /// "dogfight_1v1" | "free_flight" | "runway_takeoff" | "runway_approach"
    std::string actionId = "carrier_launch";
    double localSolarHour = 14.2;
    std::string weatherPreset = "few";
    int seaState = 3;
    int viewMode = static_cast<int>(ui::ViewMode::Realistic);
    bool recordFsrec = false;
};

/// Clickable timestamped camera bookmark inside a `.fsrec` recording.
struct ReplayChapter {
    double timeS = 0.0;
    int followSlot = 0;
    std::string labelZh;
    double cameraDistM = 0.0;   ///< 0 = use Viewer default close hero framing
    double cameraAzDeg = 148.0;
    double cameraElDeg = 14.0;
};

/// Discovered `.fsrec` recording catalog entry for the Replay Theater UI.
struct ReplayEntry {
    std::filesystem::path fsrecPath;
    std::string id;
    std::string titleZh;
    std::string subtitleZh;
    std::string category = "general"; ///< "carrier" | "refuel" | "combat" | "special" | "general"
    double durationS = 0.0;
    double originLatDeg = 37.62;
    double originLonDeg = -122.38;
    double defaultLocalSolarHour = 14.2;
    std::string defaultWeather = "few";
    std::size_t entityCount = 0;
    std::size_t carrierCount = 0;
    std::vector<std::string> highlightsZh;
    std::vector<ReplayChapter> chapters;
};

/// Discovers declarative `fsim.scenario.v1` JSON files, synthesizes Quick Sortie sorties,
/// catalogs `.fsrec` recordings with chapter markers, and launches/restarts live scenario sessions
/// strictly out-of-process (obeying ARCH-06 / ARCH-08: Viewer never links simulation code).
class ScenarioLoader {
public:
    ScenarioLoader();
    ~ScenarioLoader();
    ScenarioLoader(const ScenarioLoader&) = delete;
    ScenarioLoader& operator=(const ScenarioLoader&) = delete;

    /// Compute UTC solar hours [0, 24) from local solar hour and geographic longitude (deg, East positive).
    static double localSolarToUtcHours(double localSolarHour, double originLonDeg) noexcept;

    /// Locate the active `scenarios/` directory from explicit override, CWD, or relative to executableDir().
    static std::filesystem::path findScenariosDir(const std::filesystem::path& explicitDir = {});

    /// Discover all valid `fsim.scenario.v1` scenarios in the resolved directory (legacy card format).
    static std::vector<ui::ScenarioCard> discoverScenarios(const std::filesystem::path& explicitDir = {});

    /// Resolve a CLI or UI scenario identifier (file path, scenario id, or filename stem).
    static bool resolveScenario(const std::string& idOrPath,
                                const std::filesystem::path& scenariosDir,
                                ui::ScenarioCard& outCard,
                                std::string& errorOut);

    /// Parse a declarative `fsim.scenario.v1` JSON file into enriched ScenarioMetadata (with EntityPreview map data).
    static bool parseScenarioMetadata(const std::filesystem::path& path,
                                      ScenarioMetadata& out,
                                      std::string* error = nullptr);

    /// Discover all valid `fsim.scenario.v1` scenarios with full ScenarioMetadata, sorted by filename.
    static std::vector<ScenarioMetadata> discoverScenarioMetadata(const std::filesystem::path& explicitDir = {});

    /// Resolve a scenario identifier (file path, scenario id, or filename stem) into enriched ScenarioMetadata.
    static bool resolveScenarioMetadata(const std::string& idOrPath,
                                        const std::filesystem::path& scenariosDir,
                                        ScenarioMetadata& out,
                                        std::string& errorOut);

    /// Return true when the aircraft uses USAF Flying Boom UARRSI (pairs with KC-135R);
    /// false when it uses Probe-and-Drogue (pairs with KC-46A).
    static bool isFlyingBoomAircraft(const std::string& aircraftType) noexcept;

    /// Return true when `theaterId` names one of the 6 operational USN / PLAN aircraft carriers.
    static bool isCarrierTheater(const std::string& theaterId) noexcept;

    /// Build a complete, schema-valid `fsim.scenario.v1` JSON string for a 3-click Quick Sortie.
    static std::string buildQuickSortieJson(const QuickSortieSpec& spec);

    /// Alias of buildQuickSortieJson for call-site convenience.
    static std::string buildQuickSortieScenarioJson(const QuickSortieSpec& spec) {
        return buildQuickSortieJson(spec);
    }

    /// Synthesize a temporary `fsim.scenario.v1` JSON from `spec` and launch it live out-of-process.
    std::unique_ptr<IViewerSessionSource> launchQuickSortie(const QuickSortieSpec& spec,
                                                            const ScenarioLaunchConfig& cfg,
                                                            ScenarioMetadata& outMeta,
                                                            std::string& statusOut,
                                                            std::string& errorOut);

    /// Overload returning legacy ui::ScenarioCard.
    std::unique_ptr<IViewerSessionSource> launchQuickSortie(const QuickSortieSpec& spec,
                                                            const ScenarioLaunchConfig& cfg,
                                                            ui::ScenarioCard& outCard,
                                                            std::string& statusOut,
                                                            std::string& errorOut);

    /// Locate the active `recordings/` directory from explicit override, CWD, or relative to executableDir().
    static std::filesystem::path findRecordingsDir(const std::filesystem::path& explicitDir = {});

    /// Discover all `.fsrec` recordings in `recordingsDir` enriched with built-in catalog presets,
    /// fast binary header probing (duration/entity count/origin), `.carriers.json` count, and optional `<stem>.meta.json` overrides.
    static std::vector<ReplayEntry> discoverReplays(const std::filesystem::path& recordingsDir = {});

    /// Build an enriched ReplayEntry (origin longitude, daylight, chapters) for any specific `.fsrec` path.
    static bool resolveReplayEntry(const std::filesystem::path& fsrecPath, ReplayEntry& out);

    /// Look up git-tracked built-in curated replay metadata & chapters by `.fsrec` filename stem.
    static bool lookupBuiltinReplayCatalog(const std::string& stem, ReplayEntry& out);

    /// Launch or restart a scenario live session:
    /// 1) Prefers out-of-process Python SDK arena publisher (`tools/arena/fsim_arena_cli.py run --publish --realtime`)
    ///    attached via `LiveMirrorSessionSource` for full multi-aircraft, datalink, C2, and weapon fidelity;
    /// 2) Falls back cleanly to `flightsim-demo` (`DemoSessionSource`) when Python SDK is not staged.
    std::unique_ptr<IViewerSessionSource> launch(const ui::ScenarioLaunchRequest& req,
                                                 const ScenarioLaunchConfig& cfg,
                                                 ui::ScenarioCard& outCard,
                                                 std::string& statusOut,
                                                 std::string& errorOut);

    /// Stop any managed background scenario publisher process cleanly.
    void stop() noexcept;

    /// True if a managed out-of-process arena publisher is currently running.
    bool hasManagedPublisher() noexcept;

    /// Path to the currently launched declarative scenario JSON (empty if none).
    const std::filesystem::path& activeScenarioPath() const noexcept { return activeScenarioPath_; }

    /// Path to the authoritative live carrier state JSON written by the active arena publisher (empty if none).
    const std::filesystem::path& liveCarriersPath() const noexcept { return liveCarriersPath_; }

private:
    static std::filesystem::path findArenaCli(const std::filesystem::path& scenariosDir);
    static bool findPythonRuntime(std::filesystem::path& pythonExe, std::filesystem::path& pythonPkgDir);

    platform::ChildProcess managedPublisher_;
    bool publisherActive_ = false;
    std::uint64_t launchSeq_ = 0;
    std::filesystem::path activeScenarioPath_;
    std::filesystem::path liveCarriersPath_;
    std::filesystem::path tempSortieJsonPath_;
};

/// Pure presentation/replay playback track for 3-D aircraft carriers (fsim.ship):
/// loads either authoritative SDK-recorded `<replay>.carriers.json` keyframes (for `.fsrec`
/// replays) or initial carrier poses from a declarative `fsim.scenario.v1` JSON file.
/// Never duplicates carrier simulation physics in the Viewer client.
class CarrierPlaybackTrack {
public:
    struct HookSample {
        std::size_t slot = 0;
        double deployed01 = 0.0;
    };
    struct Frame {
        double simTimeS = 0.0;
        std::vector<effects::CarrierState> carriers;
        std::vector<effects::CarrierVisualOverlayState> overlays;
        std::vector<HookSample> hooks;
    };

    void clear() noexcept { frames_.clear(); }
    bool empty() const noexcept { return frames_.empty(); }
    std::size_t frameCount() const noexcept { return frames_.size(); }

    /// Load companion `<fsrecPath>.carriers.json` if present; returns true if loaded with >= 1 frame.
    bool loadSidecar(const std::filesystem::path& fsrecPath);
    /// Load static/initial carrier poses from a declarative `fsim.scenario.v1` JSON `carriers` array.
    bool loadScenarioCarriers(const std::filesystem::path& scenarioJsonPath);
    /// Poll the latest authoritative live carrier snapshot JSON written by `fsim_arena_cli.py --live-carriers`.
    bool pollLiveCarriers(const std::filesystem::path& liveCarriersJsonPath);

    /// Sample (interpolated when keyframed) carrier poses, wire/catapult/IFLOLS overlays, and aircraft tailhooks.
    void sample(double simTimeS,
                std::vector<effects::CarrierState>& carriersOut,
                std::vector<effects::CarrierVisualOverlayState>& overlaysOut,
                std::vector<HookSample>& hooksOut) const;

private:
    std::vector<Frame> frames_;
};

} // namespace fsim::app
