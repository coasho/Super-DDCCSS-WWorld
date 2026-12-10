#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <string_view>

namespace fsim::ui {

// VIS-M14 toggleable 3-D Tactical & EMSO overlay bitmask (0 = OFF, 0.0 ms cost).
inline constexpr std::uint32_t kOverlayRadar   = 1u << 0; ///< Radar scan wedges, active beams, STT lock, RCS envelopes
inline constexpr std::uint32_t kOverlayJammer  = 1u << 1; ///< EA jamming cones & live radar burn-through pockets
inline constexpr std::uint32_t kOverlayEsm     = 1u << 2; ///< ESM/RWR DF rays & 3-D Gauss-Newton FIM CRLB ellipsoids
inline constexpr std::uint32_t kOverlayLinks   = 1u << 3; ///< Link 16/DMS pulses, C2 consent, Mode 5 IFF, PNT GNSS drift
inline constexpr std::uint32_t kOverlayWeapons = 1u << 4; ///< 5-D launchZoneV2 DLZ/WEZ, Gun LCOS funnel, Mk 82 CCIP pipper
inline constexpr std::uint32_t kOverlaySwaths  = 1u << 5; ///< SAR spotlight footprints & Weather radar reflectivity swaths
inline constexpr std::uint32_t kOverlayAll     = 0x3Fu;

// VIS-M15 toggleable 3-D Engineering Showcase overlay bitmask (0 = OFF, 0.0 ms cost).
inline constexpr std::uint32_t kEngRcsLoaded = 1u << 0; ///< 3-D RCS polar lobe shell with carried stores (B-37)
inline constexpr std::uint32_t kEngRcsClean  = 1u << 1; ///< 3-D RCS polar lobe shell for clean airframe (B-37 comparison)
inline constexpr std::uint32_t kEngXRay      = 1u << 2; ///< Translucent airframe X-Ray cutaway (tanks, engines, crew, CG B-33, fins)
inline constexpr std::uint32_t kEngKillCam   = 1u << 3; ///< Terminal Kill-Cam 3-D overlay (FragmentFieldV1, Kingery-Bulmash, THOR)
inline constexpr std::uint32_t kEngAll       = 0x0Fu;

// VIS-M15 Dual-Reality Fog-of-War perspective mode.
enum class FogOfWarMode : int {
    RefereeTruth = 0,    ///< Full referee truth 3-D scene (default)
    AgentFogOfWar = 1,   ///< Strict Agent perception only (truth == 0; enemy truth slots & IDs hidden)
    SplitComparison = 2, ///< Synchronized side-by-side Truth | Strict Agent tactical comparison overlay
};
inline constexpr int kFogOfWarModeCount = 3;

/// Observation rendering mode: full Realistic presentation vs. Tacview-style clean tactical observation.
enum class ViewMode : int {
    Realistic = 0, ///< Full realistic scene (Earth imagery, terrain, clouds, contrails, volumetric fire/smoke)
    Tacview = 1,   ///< Tacview tactical observation (cloud/smoke stripping, 3-D attitude ribbons, altitude curtains, tactical grid & BVR glyphs)
};
inline constexpr int kViewModeCount = 2;

/// Color-mapping scheme for 3-D Tacview flight ribbons & altitude curtains.
enum class RibbonColorMode : int {
    Faction = 0,  ///< 红蓝阵营 (Blue/Red force affiliation + weapon gold)
    Mach = 1,     ///< 马赫数
    Altitude = 2, ///< 高度
    LoadG = 3,    ///< 过载 G
};
inline constexpr int kRibbonColorModeCount = 4;

/// Tacview-mode layer bitmask (default: all 6 enabled when ViewMode::Tacview is active).
inline constexpr std::uint32_t kTacviewStripClouds   = 1u << 0; ///< Hide volumetric clouds & cloud shadows (0 ms GPU)
inline constexpr std::uint32_t kTacviewStripSmoke    = 1u << 1; ///< Hide Airflow contrails/plumes, FlowVolumes fire/smoke, WingVapour heat haze (0 ms GPU)
inline constexpr std::uint32_t kTacviewFlightRibbons = 1u << 2; ///< 3-D roll-banked attitude flight ribbons + centerline spine
inline constexpr std::uint32_t kTacviewAltCurtain    = 1u << 3; ///< Vertical altitude curtain & drop-lines to ground/MSL datum
inline constexpr std::uint32_t kTacviewTacticalGrid  = 1u << 4; ///< High-contrast decluttered 3-D tactical ground reference grid
inline constexpr std::uint32_t kTacviewBvrGlyphs     = 1u << 5; ///< Constant-screen-pixel BVR tactical glyphs, velocity vectors & crisp callouts
inline constexpr std::uint32_t kTacviewDefaultFlags  =
    kTacviewStripClouds | kTacviewStripSmoke | kTacviewFlightRibbons |
    kTacviewAltCurtain | kTacviewTacticalGrid | kTacviewBvrGlyphs;
inline constexpr std::uint32_t kTacviewAllFlags      = 0x3Fu;

/// Dynamic 3-D internal render resolution preset while keeping native fullscreen swapchain and razor-sharp UI.
enum class RenderResolutionPreset : int {
    Res1K = 0, ///< 1920 x 1080 (1080p)
    Res2K = 1, ///< 2560 x 1440 (1440p)
    Res4K = 2, ///< 3840 x 2160 (2160p / native primary display cap)
};
inline constexpr int kRenderResolutionPresetCount = 3;

/// Resolve aspect-preserving 3-D render extent strictly bounded by the physical swapchain extent.
inline void resolveRenderExtent(int preset, std::uint32_t swapW, std::uint32_t swapH,
                                std::uint32_t& outW, std::uint32_t& outH) noexcept {
    if (swapW == 0u || swapH == 0u) {
        outW = swapW;
        outH = swapH;
        return;
    }
    std::uint32_t targetH = 2160u;
    switch (static_cast<RenderResolutionPreset>(std::clamp(preset, 0, kRenderResolutionPresetCount - 1))) {
    case RenderResolutionPreset::Res1K: targetH = 1080u; break;
    case RenderResolutionPreset::Res2K: targetH = 1440u; break;
    case RenderResolutionPreset::Res4K: targetH = 2160u; break;
    }
    if (targetH >= swapH) {
        outW = swapW;
        outH = swapH;
        return;
    }
    std::uint32_t w = static_cast<std::uint32_t>(
        std::llround(static_cast<double>(swapW) * static_cast<double>(targetH) / static_cast<double>(swapH)));
    w = std::clamp((w + 1u) & ~1u, std::min(320u, swapW), swapW);
    std::uint32_t h = std::clamp((targetH + 1u) & ~1u, std::min(180u, swapH), swapH);
    outW = w;
    outH = h;
}

// Scheme 3 Role-Based Workspace Presets & Extensible Plugin Panel Masks.
enum class WorkspacePreset : int {
    Clean = 0,    ///< Pure spectator: frameless top bar only (ZERO right/left panels, radar NOT forced)
    AirRadar = 1, ///< Air combat: Airborne Radar/Seeker + Native Signal-Level R-D (when available) + Fleet
    Emso = 2,     ///< EMSO / EW: Airborne Radar + Native R-D + 360° Polar RWR/EW + Fleet
    Weapon = 3,   ///< Weapons & guidance: Airborne Radar + HSD/Fire-Control/SMS + PFD/FCS/Engines + Fleet
    Flight = 4,   ///< Flight dynamics: Cockpit PFD/FCS/Propulsion + Fleet (no forced radar)
    Custom = 5,   ///< User-selected custom plugin combination (radar freely toggleable)
    Avionics = 6, ///< Full Avionics Suite: Radar + Native R-D + 360° RWR + HSD/Fire-Control/SMS + Fleet
};
inline constexpr int kWorkspacePresetCount = 7;

inline constexpr std::uint32_t kPanelRadar     = 1u << 0;  ///< Airborne Radar B-Scope/PPI or Focused Missile Seeker MFD
inline constexpr std::uint32_t kPanelSignal    = 1u << 1;  ///< Native Signal-Level Range-Doppler (strictly real MissionRangeDoppler / .m15)
inline constexpr std::uint32_t kPanelEw        = 1u << 2;  ///< Own-Platform EA Transmitter & 360° Polar RWR/ESM Threat Ring
inline constexpr std::uint32_t kPanelWeapon    = 1u << 3;  ///< Legacy bit (merged into kPanelHsdSms)
inline constexpr std::uint32_t kPanelAero      = 1u << 4;  ///< Cockpit PFD (Attitude/Airdata) + FCS Surface Schematic + Multi-Engine/Rotor MFD
inline constexpr std::uint32_t kPanelComms     = 1u << 5;  ///< Legacy bit (merged into kPanelHsdSms)
inline constexpr std::uint32_t kPanelFleet     = 1u << 6;  ///< Bottom-left Fleet roster & focus selector
inline constexpr std::uint32_t kPanelEoir      = 1u << 7;  ///< Legacy bit (removed fake FLIR panel; passive IRST bearings shown on HSD & 3-D)
inline constexpr std::uint32_t kPanelSeekerPip = 1u << 8;  ///< Legacy bit (integrated into kPanelRadar when focused on a missile)
inline constexpr std::uint32_t kPanelSarWx     = 1u << 9;  ///< Legacy bit (removed low-res block panel; use 3-D kOverlaySwaths instead)
inline constexpr std::uint32_t kPanelHsdSms    = 1u << 10; ///< HSD Tactical Map (Link 16/C2/Fused/IRST/RWR/PNT) + 5-D DLZ/LCOS/CCIP + SMS/Gun/CG
inline constexpr std::uint32_t kPanelActiveMask =
    kPanelRadar | kPanelSignal | kPanelEw | kPanelAero | kPanelHsdSms | kPanelFleet;
inline constexpr std::uint32_t kPanelAll       = 0x7FFu;

/// Normalize a custom panel mask by folding legacy removed/merged bits onto active panels.
inline constexpr std::uint32_t normalizePanelMask(std::uint32_t mask) noexcept {
    if ((mask & (kPanelWeapon | kPanelComms | kPanelEoir)) != 0u) mask |= kPanelHsdSms;
    if ((mask & kPanelSeekerPip) != 0u) mask |= kPanelRadar;
    return mask & kPanelActiveMask;
}

/// Resolve the active plugin panel bitmask for a workspace preset.
/// Note: Airborne Radar is a normal toggleable plugin (never forced in Clean, Flight, or Custom).
inline constexpr std::uint32_t panelsForWorkspace(WorkspacePreset preset, std::uint32_t customMask) noexcept {
    switch (preset) {
    case WorkspacePreset::Clean:    return 0u;
    case WorkspacePreset::AirRadar: return kPanelRadar | kPanelSignal | kPanelFleet;
    case WorkspacePreset::Emso:     return kPanelRadar | kPanelSignal | kPanelEw | kPanelFleet;
    case WorkspacePreset::Weapon:   return kPanelRadar | kPanelHsdSms | kPanelAero | kPanelFleet;
    case WorkspacePreset::Flight:   return kPanelAero | kPanelFleet;
    case WorkspacePreset::Custom:   return normalizePanelMask(customMask);
    case WorkspacePreset::Avionics: return kPanelRadar | kPanelSignal | kPanelEw | kPanelHsdSms | kPanelFleet;
    }
    return kPanelRadar | kPanelSignal | kPanelFleet;
}

/// Live weather preset controllable anytime from the Top-Bar "光照与天气" popover or Command Center.
enum class WeatherPreset : int {
    Clear = 0,
    Few = 1,
    Scattered = 2,
    Broken = 3,
    Overcast = 4,
    Rain = 5,
};
inline constexpr int kWeatherPresetCount = 6;

inline const char* weatherPresetCode(int preset) noexcept {
    switch (preset) {
    case static_cast<int>(WeatherPreset::Clear):     return "clear";
    case static_cast<int>(WeatherPreset::Few):       return "few";
    case static_cast<int>(WeatherPreset::Scattered): return "scattered";
    case static_cast<int>(WeatherPreset::Broken):    return "broken";
    case static_cast<int>(WeatherPreset::Overcast):  return "overcast";
    case static_cast<int>(WeatherPreset::Rain):      return "rain";
    default:                                         return "";
    }
}

inline const char* weatherPresetLabelZh(int preset) noexcept {
    switch (preset) {
    case static_cast<int>(WeatherPreset::Clear):     return "晴空";
    case static_cast<int>(WeatherPreset::Few):       return "少云";
    case static_cast<int>(WeatherPreset::Scattered): return "多云";
    case static_cast<int>(WeatherPreset::Broken):    return "多云阴";
    case static_cast<int>(WeatherPreset::Overcast):  return "阴天";
    case static_cast<int>(WeatherPreset::Rain):      return "阴雨";
    default:                                         return "场景默认";
    }
}

inline int weatherPresetFromCode(std::string_view code) noexcept {
    if (code == "clear")     return static_cast<int>(WeatherPreset::Clear);
    if (code == "few")       return static_cast<int>(WeatherPreset::Few);
    if (code == "scattered") return static_cast<int>(WeatherPreset::Scattered);
    if (code == "broken")    return static_cast<int>(WeatherPreset::Broken);
    if (code == "overcast")  return static_cast<int>(WeatherPreset::Overcast);
    if (code == "rain")      return static_cast<int>(WeatherPreset::Rain);
    return -1;
}

/// State shared between the ImGui layers, the key handler and the viewer loop
/// (all on the render thread) and the sim runner (its own thread). Plain
/// atomics: UI actions never take a lock the simulation could hold (design 6.3).
struct ViewerControls {
    std::atomic<bool> paused{false};
    std::atomic<bool> singleStep{false};
    std::atomic<double> seekTo{-1.0};   ///< replay: jump to this simulation time (< 0 = none), consumed by the loop
    // Replay extent written by the loop for the GUI (both 0 when not replaying).
    std::atomic<double> replayStart{0.0}, replayEnd{0.0};
    std::atomic<int> selectedVehicle{0};
    std::atomic<std::uint32_t> selectedCarrierId{0u}; ///< Nonzero when camera follows an aircraft carrier
    std::atomic<bool> focusJumpRequested{false}; ///< explicit user click / double-click / Tab selection -> jump Free camera focus to entity
    std::atomic<bool> focusJumpPointRequested{false}; ///< explicit Free-camera jump to an arbitrary 3-D ECEF point (e.g. sensor track double-click)
    std::atomic<double> focusJumpPointEcefX{0.0};
    std::atomic<double> focusJumpPointEcefY{0.0};
    std::atomic<double> focusJumpPointEcefZ{0.0};
    std::atomic<int> attachWorld{-1};    ///< mirror: index into Source::available to attach to (consumed by the loop)
    std::atomic<int> selectStep{0};      ///< +1 / -1: move the selection to the next / previous live vehicle
    std::atomic<int> cameraMode{0};      ///< world::CameraController::Mode
    std::atomic<bool> alignCameraWithNose{false};  ///< Align Chase/Orbit view with vehicle 3-D nose sightline
    std::atomic<bool> followLaunchedWeapon{true};  ///< Auto-switch focus from launching aircraft to launched missile
    std::atomic<double> cameraZoom{1.0}; ///< multiplicative request, consumed each frame
    std::atomic<bool> cameraReset{false};
    // VIS-M14 Tactical/EMSO 3-D overlay controls (toggled via MonitorGui or --overlays).
    std::atomic<std::uint32_t> tacticalOverlayMask{0u}; ///< bitmask of kOverlay* (default 0 = OFF)
    // VIS-M15 Showcase controls (all default OFF / Truth / 1.0x for zero overhead when unused).
    std::atomic<int> fogOfWarMode{static_cast<int>(FogOfWarMode::RefereeTruth)}; ///< 0=Truth, 1=Agent Fog-of-War, 2=Split Truth|Agent
    std::atomic<bool> eoirBlackHot{false}; ///< EO/IR FLIR polarity: false = White-Hot, true = Black-Hot
    std::atomic<std::uint32_t> engineeringOverlayMask{0u}; ///< bitmask of kEng* (0 = OFF, 0.0 ms)
    std::atomic<float> replaySpeed{1.0f}; ///< Playback speed multiplier [0.05..8.0] (1.0x default)
    // Smooth feathered cloud clearance above the bounding region formed by all active entities (prevents distant cloud occlusion).
    std::atomic<bool> clearCloudsAboveEntities{false};
    // Req #4 Tacview-style tactical observation mode & individual toggles (Realistic default = 100% legacy realistic behavior).
    std::atomic<int> viewMode{static_cast<int>(ViewMode::Realistic)}; ///< 0 = Realistic, 1 = Tacview
    std::atomic<std::uint32_t> tacviewFlags{kTacviewDefaultFlags};    ///< bitmask of kTacview* active in Tacview mode
    std::atomic<int> ribbonColorMode{static_cast<int>(RibbonColorMode::Faction)}; ///< 0=Faction, 1=Mach, 2=Altitude, 3=LoadG
    std::atomic<float> ribbonLengthSeconds{60.0f};                    ///< 3-D flight ribbon history length [5..240 s]
    std::atomic<bool> manualStripClouds{false};                       ///< Realistic-mode individual cloud strip toggle
    std::atomic<bool> manualStripSmoke{false};                        ///< Realistic-mode individual contrail/smoke strip toggle
    std::atomic<bool> manualFlightRibbons{false};                     ///< Realistic-mode individual 3-D ribbon toggle
    // AI-Era Interactive Live Scenario Workbench visibility & mode quick-action flags.
    std::atomic<bool> scenarioHubOpen{false};
    std::atomic<bool> restartLiveRequested{false};  ///< Top Bar "↻ 重启实时推演" button (consumed by viewer loop)
    std::atomic<bool> switchToLiveRequested{false}; ///< Top Bar "▶ 切回实时计算" button while viewing a derived replay
    std::atomic<bool> mcpOnline{false};             ///< Embedded local MCP server online indicator
    std::atomic<int> mcpPort{19540};                ///< Embedded local MCP server TCP port (default 19540)
    // Scheme 3 extensible workspace, plugin panel, and panel size controls.
    std::atomic<int> workspacePreset{static_cast<int>(WorkspacePreset::AirRadar)};
    std::atomic<std::uint32_t> customPanelMask{kPanelRadar | kPanelSignal | kPanelFleet};
    std::atomic<float> panelScale{1.0f};       ///< User UI small-panel scale [0.75..1.35] (0.85 compact, 1.0 std, 1.18 large)
    std::atomic<float> rightDockWidthPx{380.0f}; ///< Right modular dock base logical width [280..640]
    std::atomic<float> bottomTrayHeightPx{220.0f}; ///< Resizable bottom dock height [130..440]
    std::atomic<float> bottomSplitFrac{0.62f};     ///< Resizable bottom Entity|Log vertical split [0.32..0.84]
    std::atomic<int> renderResolution{static_cast<int>(RenderResolutionPreset::Res4K)}; ///< 0=1K, 1=2K, 2=4K (native default)
    std::atomic<std::uint32_t> activeRenderWidth{0u};  ///< Live 3-D render width written by viewer loop
    std::atomic<std::uint32_t> activeRenderHeight{0u}; ///< Live 3-D render height written by viewer loop
    std::atomic<std::uint32_t> displayWidth{0u};       ///< Physical fullscreen swapchain width
    std::atomic<std::uint32_t> displayHeight{0u};      ///< Physical fullscreen swapchain height
    // Live UI dock extents written by MonitorGui / MissionGui so 3-D zone annotations avoid active panels exactly.
    std::atomic<float> topBarBottomPx{0.0f};
    std::atomic<float> topBarRightPx{0.0f};
    std::atomic<float> rightDockLeftPx{0.0f};
    std::atomic<float> leftDockRightPx{0.0f};
    std::atomic<float> leftDockTopPx{0.0f};
    std::atomic<float> bottomBarTopPx{0.0f};

    // Plan-2 single-window docked workbench state (default plan2DockMode = false preserves 100% legacy CLI views).
    std::atomic<bool> plan2DockMode{false};
    std::atomic<int> activeWorkspaceTab{0};     ///< 0 = Scenario List, >= 1 = active open scenario project tab
    std::atomic<int> leftActivityTab{0};        ///< 0 = code dock closed (default), 1 = multi-file code dock open
    std::atomic<float> leftDockWidthFrac{0.40f}; ///< Resizable left code dock width fraction [0.22..0.56]
    std::atomic<bool> rightDockOpen{true};      ///< Right avionics dock visibility
    std::atomic<int> rightTopPanelTab{0};       ///< 0 = HSD, 1 = Airborne Radar, 2 = Signal R-D
    std::atomic<int> rightBotPanelTab{0};       ///< 0 = 360° RWR, 1 = Cockpit PFD
    std::atomic<bool> bottomTrayOpen{true};     ///< Bottom collapsible tray visibility
    std::atomic<int> bottomTrayTab{0};          ///< 0 = Vehicle Roster, 1 = Derived Replays
    // Exact center 3-D viewport sub-rect in swapchain pixels (zeroed on Scenario List tab or when !plan2DockMode).
    std::atomic<float> viewportLeftPx{0.0f};
    std::atomic<float> viewportTopPx{0.0f};
    std::atomic<float> viewportRightPx{0.0f};
    std::atomic<float> viewportBottomPx{0.0f};
    // Exact vertical split & slot tops inside the Plan-2 right avionics dock for borderless MFD docking.
    std::atomic<float> rightDockTopSlotBottomPx{0.0f};
    std::atomic<float> rightDockTopContentTopPx{0.0f};
    std::atomic<float> rightDockBotContentTopPx{0.0f};
    std::atomic<bool> emptyEarthActive{false};  ///< True when active scenario has 0 entities -> full WGS-84 Earth view
    std::atomic<bool> toggleRecordDerivedRequested{false}; ///< Toggled by Plan-2 top bar Record/Stop button
    // Local solar clock control for scene lighting:
    //   >= 0.0 : fixed local solar hours [0..24) at the viewed longitude (default 13.5 = crisp daylight)
    //   -1.0   : real-time system UTC / mirrored world epoch
    //   -2.0   : CLI --sun-utc fixed override (until changed via UI)
    std::atomic<double> solarLocalHours{13.5};
    std::atomic<double> activeSolarLocalHours{13.5};
    std::atomic<double> activeSunElevationDeg{32.0};
    // Live weather & sea-state controls (updated anytime via Top-Bar "光照与天气" popover or Command Center).
    // weatherPreset: -1 = follow scenario/world default, 0..5 = WeatherPreset (clear|few|scattered|broken|overcast|rain)
    std::atomic<int> weatherPreset{-1};
    std::atomic<bool> weatherChanged{false};
    std::atomic<int> seaState{3};            ///< Douglas sea state [0..6]
    std::atomic<bool> seaStateChanged{false};
    // Camera telemetry written by the loop for the GUI.
    std::atomic<double> eyeLatDeg{0.0}, eyeLonDeg{0.0}, eyeAltM{0.0}, eyeDistanceM{0.0};
    std::atomic<bool> windowMinimizeRequested{false};   ///< Minimize native OS window
    std::atomic<bool> windowToggleModeRequested{false}; ///< Toggle fullscreen <-> resizable windowed mode
    std::atomic<bool> windowIsFullscreen{true};         ///< Current window presentation state
    // Live 3-D acoustic engine controls & read-only telemetry (persisted in viewer_prefs.json).
    std::atomic<float> audioVolume{0.70f};       ///< Master volume [0.0..1.0]
    std::atomic<bool> audioMuted{false};         ///< Global mute toggle
    std::atomic<bool> audioRwrEnabled{true};     ///< Cockpit RWR lock & MAWS missile warning audio
    std::atomic<bool> audioDeviceOpen{false};    ///< True when native audio output device is open
    std::atomic<int> audioActiveVoices{0};       ///< Number of live 3-D propulsion voices mixed
    std::atomic<int> audioPendingEvents{0};      ///< Speed-of-sound delayed explosions/transients in flight
    std::atomic<float> audioFocusedDoppler{1.0f};///< Live Doppler frequency ratio for focused entity
    std::atomic<float> audioLastExplDelayS{0.0f};///< Speed-of-sound propagation delay of most recent explosion (s)
    std::atomic<bool> addBookmarkRequested{false};    ///< User clicked "+ 书签" in replay/debrief bar
    std::atomic<bool> exportAcmiRequested{false};     ///< User clicked "导出 ACMI" in replay/debrief bar
    std::atomic<bool> compressReplayRequested{false}; ///< User clicked "压缩录像" in replay/debrief bar
    std::atomic<bool> replayIsCompressed{false};      ///< True when loaded replay is already FSZ1 compressed
    std::atomic<bool> quit{false};

    // Read-only telemetry written by the loop for the GUI.
    std::atomic<double> fps{0.0};
    std::atomic<double> frameMs{0.0};
    std::atomic<double> simThroughput{0.0}; ///< vehicle-steps/s
    std::atomic<double> simTime{0.0};
    std::atomic<std::uint64_t> snapshotSequence{0};
    // Simulation-layer compute latency & stutter telemetry displayed right next to FPS.
    // simHealthState: 0 = idle/detached, 1 = smooth, 2 = elevated/mild stutter,
    //                 3 = lagging/stuttering, 4 = stalled, 5 = replay.
    std::atomic<int> simHealthState{0};
    std::atomic<double> simStepAvgMs{0.0};
    std::atomic<double> simStepPeakMs{0.0};
    std::atomic<double> simStepBudgetMs{0.0};
    std::atomic<double> simRtf{0.0};
    std::atomic<double> simAgeSeconds{0.0};
};

/// Resolved per-frame rendering toggles combining ViewMode (Realistic vs Tacview) and individual checkboxes.
struct EffectiveViewState {
    bool isTacview = false;
    bool stripClouds = false;   ///< True -> hide Clouds (0 ms GPU)
    bool stripSmoke = false;    ///< True -> hide Airflow contrails/plumes, FlowVolumes fire/smoke, WingVapour haze (0 ms GPU)
    bool showRibbons = false;   ///< True -> draw 3-D roll-banked flight ribbons + spine
    bool showCurtain = false;   ///< True -> draw vertical altitude curtain + drop-lines
    bool showGrid = false;      ///< True -> draw 3-D Tacview tactical ground reference grid
    bool showBvrGlyphs = false; ///< True -> draw constant-screen-pixel BVR glyphs, velocity vectors & crisp callout tags
    int ribbonColorMode = static_cast<int>(RibbonColorMode::Faction);
    float ribbonLengthSeconds = 60.0f;
};

inline EffectiveViewState resolveEffectiveViewState(const ViewerControls& c) noexcept {
    EffectiveViewState out{};
    const int mode = std::clamp(c.viewMode.load(std::memory_order_relaxed), 0, kViewModeCount - 1);
    const std::uint32_t flags = c.tacviewFlags.load(std::memory_order_relaxed) & kTacviewAllFlags;
    out.isTacview = (mode == static_cast<int>(ViewMode::Tacview));
    out.ribbonColorMode = std::clamp(c.ribbonColorMode.load(std::memory_order_relaxed), 0, kRibbonColorModeCount - 1);
    const float rawLen = c.ribbonLengthSeconds.load(std::memory_order_relaxed);
    out.ribbonLengthSeconds = std::isfinite(rawLen) ? std::clamp(rawLen, 5.0f, 240.0f) : 60.0f;

    if (out.isTacview) {
        out.stripClouds = (flags & kTacviewStripClouds) != 0u;
        out.stripSmoke = (flags & kTacviewStripSmoke) != 0u;
        out.showRibbons = (flags & kTacviewFlightRibbons) != 0u;
        out.showCurtain = (flags & kTacviewAltCurtain) != 0u;
        out.showGrid = (flags & kTacviewTacticalGrid) != 0u;
        out.showBvrGlyphs = (flags & kTacviewBvrGlyphs) != 0u;
    } else {
        out.stripClouds = c.manualStripClouds.load(std::memory_order_relaxed);
        out.stripSmoke = c.manualStripSmoke.load(std::memory_order_relaxed);
        out.showRibbons = c.manualFlightRibbons.load(std::memory_order_relaxed);
        out.showCurtain = out.showRibbons && ((flags & kTacviewAltCurtain) != 0u);
        out.showGrid = false;
        out.showBvrGlyphs = false;
    }
    return out;
}

} // namespace fsim::ui
