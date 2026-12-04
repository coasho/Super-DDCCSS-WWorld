#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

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
    std::atomic<bool> focusJumpRequested{false}; ///< explicit user click / Tab selection -> jump Free camera focus to entity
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
    std::atomic<float> replaySpeed{1.0f}; ///< Replay-only playback speed [0.05..2.0]; strictly ignored in live 1x mirror
    // Smooth feathered cloud clearance above the bounding region formed by all active entities (prevents distant cloud occlusion).
    std::atomic<bool> clearCloudsAboveEntities{false};
    // Scheme 3 extensible workspace, plugin panel, and panel size controls.
    std::atomic<int> workspacePreset{static_cast<int>(WorkspacePreset::AirRadar)};
    std::atomic<std::uint32_t> customPanelMask{kPanelRadar | kPanelSignal | kPanelFleet};
    std::atomic<float> panelScale{1.0f};       ///< User UI small-panel scale [0.75..1.35] (0.85 compact, 1.0 std, 1.18 large)
    std::atomic<float> rightDockWidthPx{370.0f}; ///< Right MFD dock base logical width [280..520]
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
    // Local solar clock control for scene lighting:
    //   >= 0.0 : fixed local solar hours [0..24) at the viewed longitude (default 13.5 = crisp daylight)
    //   -1.0   : real-time system UTC / mirrored world epoch
    //   -2.0   : CLI --sun-utc fixed override (until changed via UI)
    std::atomic<double> solarLocalHours{13.5};
    std::atomic<double> activeSolarLocalHours{13.5};
    std::atomic<double> activeSunElevationDeg{32.0};
    // Camera telemetry written by the loop for the GUI.
    std::atomic<double> eyeLatDeg{0.0}, eyeLonDeg{0.0}, eyeAltM{0.0}, eyeDistanceM{0.0};
    std::atomic<bool> windowMinimizeRequested{false};   ///< Minimize native OS window
    std::atomic<bool> windowToggleModeRequested{false}; ///< Toggle fullscreen <-> resizable windowed mode
    std::atomic<bool> windowIsFullscreen{true};         ///< Current window presentation state
    std::atomic<bool> quit{false};

    // Read-only telemetry written by the loop for the GUI.
    std::atomic<double> fps{0.0};
    std::atomic<double> frameMs{0.0};
    std::atomic<double> simThroughput{0.0}; ///< vehicle-steps/s
    std::atomic<double> simTime{0.0};
    std::atomic<std::uint64_t> snapshotSequence{0};
};

} // namespace fsim::ui
