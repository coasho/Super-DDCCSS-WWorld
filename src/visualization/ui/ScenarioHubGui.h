#pragma once

#include "visualization/ui/ViewerControls.h"

#include <vsg/all.h>

#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace fsim::ui {

/// Summary metadata for one declarative `fsim.scenario.v1` JSON file shown in ScenarioHubGui.
struct ScenarioCard {
    std::string id;
    std::string titleZh;
    std::string titleEn;
    std::string summaryZh;
    std::string categoryZh;
    std::string difficulty;
    std::string recommendedViewMode = "realistic"; ///< "realistic" or "tacview"
    std::string weatherPreset = "scattered";
    double durationS = 180.0;
    double centerLatDeg = 37.62;
    double centerLonDeg = -122.38;
    std::string primaryAircraft = "f16c";
    double primaryAltitudeM = 6000.0;
    double primaryAirspeedMs = 240.0;
    std::size_t aircraftCount = 0;
    std::size_t blueCount = 0;
    std::size_t redCount = 0;
    bool hasCarriers = false;
    bool hasDatalinks = false;
    std::string rosterPreview;
    std::filesystem::path filePath;
};

/// User-confirmed launch / restart request emitted by ScenarioHubGui and consumed by the viewer loop.
struct ScenarioLaunchRequest {
    std::string scenarioId;
    std::filesystem::path filePath;
    std::string weatherOverride;  ///< empty = use scenario weather; else clear|few|scattered|broken|overcast|rain
    std::string loadoutOverride;  ///< empty = use scenario loadout; else clean|air_superiority|external_tanks
    int viewMode = static_cast<int>(ViewMode::Realistic);
    bool recordFsrec = false;
    bool restartCurrent = false;
};

/// Sleek non-blocking zh-CN Interactive Scenario Hub studio drawer for flightsim-viewer.
/// Lets users browse `scenarios/*.json`, tweak weather/loadout/view-mode, and launch or restart live simulations.
class ScenarioHubGui : public vsg::Inherit<vsg::Command, ScenarioHubGui> {
public:
    explicit ScenarioHubGui(std::shared_ptr<ViewerControls> controls);

    /// Parse one `fsim.scenario.v1` JSON file into a ScenarioCard (returns false on invalid schema/JSON).
    static bool parseScenarioCard(const std::filesystem::path& path, ScenarioCard& out, std::string* error = nullptr);

    /// Discover and parse all valid `*.json` scenarios in `dir` sorted by filename.
    static std::vector<ScenarioCard> scanScenarios(const std::filesystem::path& dir);

    void setScenarios(std::vector<ScenarioCard> cards);
    const std::vector<ScenarioCard>& scenarios() const noexcept { return cards_; }

    void setActiveScenario(std::string scenarioId, std::string statusMessage = {});
    const std::string& activeScenarioId() const noexcept { return activeScenarioId_; }

    void setStatusMessage(std::string message, bool isError = false);

    /// Consume a pending user Launch / Restart request (returns true if one was queued).
    bool takeLaunchRequest(ScenarioLaunchRequest& out);
    /// Consume a pending user Refresh request.
    bool takeRefreshRequest();

    /// Select a scenario by id (also synchronizes default view-mode preview). Returns true if found.
    bool selectScenarioById(const std::string& id);

    void record(vsg::CommandBuffer&) const override;

private:
    std::shared_ptr<ViewerControls> controls_;
    std::vector<ScenarioCard> cards_;
    std::string activeScenarioId_;
    std::string statusMessage_;
    bool statusIsError_ = false;

    mutable int selectedIndex_ = 0;
    mutable int categoryFilter_ = 0; ///< 0 = all
    mutable int weatherIdx_ = 0;     ///< 0 = scenario default
    mutable int loadoutIdx_ = 0;     ///< 0 = scenario default
    mutable int launchViewMode_ = static_cast<int>(ViewMode::Realistic);
    mutable bool recordFsrec_ = false;
    mutable bool hasPendingLaunch_ = false;
    mutable ScenarioLaunchRequest pendingLaunch_{};
    mutable bool hasPendingRefresh_ = false;
};

} // namespace fsim::ui
