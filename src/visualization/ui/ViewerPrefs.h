#pragma once

#include "visualization/ui/RightDockLayout.h"
#include "visualization/ui/ViewerControls.h"

#include <cstdint>
#include <filesystem>
#include <string>

namespace fsim::ui {

/// Persistent user UI & scene preferences saved across flightsim-viewer sessions.
struct ViewerPrefs {
    int cameraMode = 1; ///< world::CameraController::Mode (default Orbit)
    bool alignCameraWithNose = false;
    bool followLaunchedWeapon = true;
    std::uint32_t tacticalOverlayMask = 0u;
    bool clearCloudsAboveEntities = false;
    int workspacePreset = static_cast<int>(WorkspacePreset::AirRadar);
    std::uint32_t customPanelMask = kPanelRadar | kPanelSignal | kPanelFleet;
    float panelScale = 1.0f;
    float rightDockWidthPx = 380.0f;
    float bottomTrayHeightPx = 220.0f;
    float bottomSplitFrac = 0.62f;
    double solarLocalHours = 13.5; ///< >= 0.0 fixed local solar hour [0..24), -1.0 real-time UTC
    int fogOfWarMode = static_cast<int>(FogOfWarMode::RefereeTruth);
    bool eoirBlackHot = false;
    std::uint32_t engineeringOverlayMask = 0u;
    int renderResolution = static_cast<int>(RenderResolutionPreset::Res4K);
    int viewMode = static_cast<int>(ViewMode::Realistic);
    std::uint32_t tacviewFlags = kTacviewDefaultFlags;
    int ribbonColorMode = static_cast<int>(RibbonColorMode::Faction);
    float ribbonLengthSeconds = 60.0f;
    bool manualStripClouds = false;
    bool manualStripSmoke = false;
    bool manualFlightRibbons = false;
    RightDockLayout rightDockLayout = defaultRightDockLayout();
    float audioVolume = 0.70f;
    bool audioMuted = false;
    bool audioRwrEnabled = true;
    std::string externalEditorPath; ///< Empty = auto-detect installed external code editor
    std::string externalEditorArgs; ///< Optional launch arg template ({dir}, {file}, {line})

    bool operator==(const ViewerPrefs& other) const noexcept;
    bool operator!=(const ViewerPrefs& other) const noexcept { return !(*this == other); }
};

/// Clamp every field in `prefs` to valid, safe UI ranges.
ViewerPrefs sanitizeViewerPrefs(ViewerPrefs prefs) noexcept;

/// Snapshot current interactive controls into a sanitized ViewerPrefs struct.
/// When controls.solarLocalHours is a CLI --sun-utc override (<= -1.5), preserves `fallbackSolarHours`.
ViewerPrefs captureViewerPrefs(const ViewerControls& controls, double fallbackSolarHours = 13.5) noexcept;

/// Push sanitized `prefs` into live ViewerControls atomics.
void applyViewerPrefs(const ViewerPrefs& prefs, ViewerControls& controls) noexcept;

/// Load persisted preferences from JSON file `path` into `out` (unspecified fields keep `out`'s defaults).
/// Returns true iff `path` existed and parsed cleanly.
bool loadViewerPrefs(const std::filesystem::path& path, ViewerPrefs& out) noexcept;

/// Atomically write `prefs` as formatted JSON to `path` (via temp file + rename).
/// Returns true on success.
bool saveViewerPrefs(const std::filesystem::path& path, const ViewerPrefs& prefs) noexcept;

} // namespace fsim::ui
