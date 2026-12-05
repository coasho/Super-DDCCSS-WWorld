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

/// Discovers declarative `fsim.scenario.v1` JSON files and launches/restarts live scenario sessions
/// strictly out-of-process (obeying ARCH-06 / ARCH-08: Viewer never links simulation code).
class ScenarioLoader {
public:
    ScenarioLoader();
    ~ScenarioLoader();
    ScenarioLoader(const ScenarioLoader&) = delete;
    ScenarioLoader& operator=(const ScenarioLoader&) = delete;

    /// Locate the active `scenarios/` directory from explicit override, CWD, or relative to executableDir().
    static std::filesystem::path findScenariosDir(const std::filesystem::path& explicitDir = {});

    /// Discover all valid `fsim.scenario.v1` scenarios in the resolved directory.
    static std::vector<ui::ScenarioCard> discoverScenarios(const std::filesystem::path& explicitDir = {});

    /// Resolve a CLI or UI scenario identifier (file path, scenario id, or filename stem).
    static bool resolveScenario(const std::string& idOrPath,
                                const std::filesystem::path& scenariosDir,
                                ui::ScenarioCard& outCard,
                                std::string& errorOut);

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
