// flightsim-viewer.exe - prebuilt real-time & replay visualisation application (design 9.1, 9.7, 9.10).
//
// Composition root: parses configuration/CLI, wires the Vulkan/VSG scene graph,
// instantiates one IViewerSessionSource Strategy (LiveMirror, Replay, or Demo),
// registers every stateful subsystem with ViewerResetCoordinator, and drives
// one uniform per-frame pipeline shared across all modes.

#include "applications/viewer/CameraDirector.h"
#include "applications/viewer/DemoLink.h"
#include "applications/viewer/DemoSessionSource.h"
#include "applications/viewer/DiagnosticUploader.h"
#include "applications/viewer/HotUpdater.h"
#include "applications/viewer/LiveMirrorSessionSource.h"
#include "applications/viewer/LivePythonRunner.h"
#include "applications/viewer/OfflineMapsManager.h"
#include "applications/viewer/ReplaySessionSource.h"
#include "applications/viewer/ScenarioLoader.h"
#include "applications/viewer/ScenarioPackage.h"
#include "applications/viewer/SessionSnapshot.h"
#include "applications/viewer/SessionSource.h"
#include "applications/viewer/StartupSplash.h"
#include "applications/viewer/StrikeCapture.h"
#include "applications/viewer/TacticalHudBuilder.h"
#include "applications/viewer/ViewerControlServer.h"
#include "applications/viewer/ViewerResetCoordinator.h"
#include "applications/viewer/ViewerTelemetry.h"

#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/core/RunwayCatalog.h"
#include "foundation/io/AircraftFile.h"
#include "foundation/io/AssetResolver.h"
#include "foundation/io/TerrainTiles.h"
#include "foundation/platform/CrashHandler.h"
#include "foundation/platform/Paths.h"
#include "foundation/platform/Threads.h"
#include "foundation/transport/TacviewAcmiExporter.h"
#include "foundation/transport/WorldRegistry.h"
#include "visualization/render/GpuTimer.h"
#include "visualization/render/Viewer.h"
#include "visualization/scene/Atmosphere.h"
#include "visualization/scene/AviationPbr.h"
#include "visualization/scene/CameraController.h"
#include "visualization/scene/CarrierVisuals.h"
#include "visualization/scene/Clouds.h"
#include "visualization/scene/Earth.h"
#include "visualization/scene/RunwayVisuals.h"
#include "visualization/scene/Sky.h"
#include "visualization/scene/SkyDome.h"
#include "visualization/scene/Terrain.h"
#include "visualization/scene/VehicleVisuals.h"
#include "visualization/ui/SoundEngine.h"
#include "visualization/ui/AvionicsMfdGui.h"
#include "visualization/ui/CameraPreview.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/DebriefTimeline.h"
#include "visualization/ui/FogOfWarView.h"
#include "visualization/ui/KeyHandler.h"
#include "visualization/ui/MissionGui.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/ScenarioHubGui.h"
#include "visualization/ui/TacticalOverlays.h"
#include "visualization/ui/ViewerControls.h"
#include "visualization/ui/ViewerPrefs.h"
#include "visualization/ui/WeaponDiagnosticsGui.h"
#include "visualization/vfx/effects/Airflow.h"
#include "visualization/vfx/effects/DebrisVisuals.h"
#include "visualization/vfx/effects/EngineeringOverlay.h"
#include "visualization/vfx/effects/FlowVolumes.h"
#include "visualization/vfx/effects/GpuParticles.h"
#include "visualization/vfx/effects/TacticalVolumes.h"
#include "visualization/vfx/effects/TacviewRibbon.h"
#include "visualization/vfx/effects/Trails.h"
#include "visualization/vfx/effects/WingVapour.h"

#include <vsgImGui/RenderImGui.h>
#include <vsgImGui/SendEventsToImGui.h>
#include <vsgImGui/Texture.h>
#include <vsgImGui/imgui.h>
#include <vsgImGui/imgui_internal.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#    ifndef WIN32_LEAN_AND_MEAN
#        define WIN32_LEAN_AND_MEAN
#    endif
#    include <windows.h>
#    include <shellapi.h>

namespace {
struct ScopedWinRealtimeScheduling {
    HMODULE winmm = nullptr;
    using TimePeriodFn = UINT(WINAPI*)(UINT);
    TimePeriodFn timeEnd = nullptr;
    bool timerArmed = false;

    ScopedWinRealtimeScheduling() noexcept {
        // Opt out of Windows 11 EcoQoS / timer-resolution throttling on hybrid CPUs.
        struct PowerThrottlingStateCompat {
            ULONG Version;
            ULONG ControlMask;
            ULONG StateMask;
        };
        using SetProcessInfoFn = BOOL(WINAPI*)(HANDLE, DWORD, LPVOID, DWORD);
        auto loadProc = [](HMODULE mod, const char* name, auto& outFn) noexcept {
            const FARPROC raw = ::GetProcAddress(mod, name);
            static_assert(sizeof(outFn) == sizeof(raw));
            std::memcpy(&outFn, &raw, sizeof(outFn));
        };
        if (HMODULE k32 = ::GetModuleHandleW(L"kernel32.dll")) {
            SetProcessInfoFn fn = nullptr;
            loadProc(k32, "SetProcessInformation", fn);
            if (fn) {
                PowerThrottlingStateCompat st{1u, 0x1u | 0x4u, 0u};
                if (!fn(::GetCurrentProcess(), 4u, &st, sizeof(st))) {
                    st.ControlMask = 0x1u;
                    (void)fn(::GetCurrentProcess(), 4u, &st, sizeof(st));
                }
            }
        }
        winmm = ::LoadLibraryW(L"winmm.dll");
        if (winmm) {
            TimePeriodFn timeBegin = nullptr;
            loadProc(winmm, "timeBeginPeriod", timeBegin);
            loadProc(winmm, "timeEndPeriod", timeEnd);
            if (timeBegin && timeEnd && timeBegin(1u) == 0u) {
                timerArmed = true;
            }
        }
    }
    ~ScopedWinRealtimeScheduling() noexcept {
        if (timerArmed && timeEnd) (void)timeEnd(1u);
        if (winmm) ::FreeLibrary(winmm);
    }
};
} // namespace
#endif

#ifndef FSIM_VERSION_STRING
#    define FSIM_VERSION_STRING "1.0.0"
#endif

using namespace fsim;

namespace {

// Reliable Dear ImGui event bridge replacing vsgImGui::SendEventsToImGui's
// upstream mouse-click gating bug (which dropped ButtonPressEvent when
// io.WantCaptureMouse was false on the prior frame). Always feeds exact
// client-pixel mouse coordinates & clicks to ImGui across all renderRes modes,
// and consumes mouse/scroll/non-Esc keys whenever the Live Scenario Workbench
// or an interactive ImGui window is under the pointer.
class ViewerImGuiEventBridge : public vsg::Inherit<vsgImGui::SendEventsToImGui, ViewerImGuiEventBridge> {
public:
    explicit ViewerImGuiEventBridge(std::shared_ptr<ui::ViewerControls> controls)
        : controls_(std::move(controls)) {}

    void apply(vsg::MoveEvent& e) override {
        if (!ImGui::GetCurrentContext()) return;
        ImGuiIO& io = ImGui::GetIO();
        const float x = static_cast<float>(e.x);
        const float y = static_cast<float>(e.y);
        io.AddMousePosEvent(x, y);
        if (!cameraDragging_ && shouldConsumeMouse(io, x, y, true)) {
            e.handled = true;
        }
    }

    void apply(vsg::ButtonPressEvent& e) override {
        if (!ImGui::GetCurrentContext()) return;
        ImGuiIO& io = ImGui::GetIO();
        const float x = static_cast<float>(e.x);
        const float y = static_cast<float>(e.y);
        io.AddMousePosEvent(x, y);
        io.AddMouseButtonEvent(static_cast<int>(_convertButton(e.button)), true);
        if (shouldConsumeMouse(io, x, y, false)) {
            cameraDragging_ = false;
            e.handled = true;
        } else {
            cameraDragging_ = true;
        }
    }

    void apply(vsg::ButtonReleaseEvent& e) override {
        if (!ImGui::GetCurrentContext()) return;
        ImGuiIO& io = ImGui::GetIO();
        const float x = static_cast<float>(e.x);
        const float y = static_cast<float>(e.y);
        io.AddMousePosEvent(x, y);
        io.AddMouseButtonEvent(static_cast<int>(_convertButton(e.button)), false);
        if (cameraDragging_) {
            cameraDragging_ = false;
        } else if (shouldConsumeMouse(io, x, y, true)) {
            e.handled = true;
        }
    }

    void apply(vsg::ScrollWheelEvent& e) override {
        if (!ImGui::GetCurrentContext()) return;
        ImGuiIO& io = ImGui::GetIO();
        if (shouldConsumeMouse(io, io.MousePos.x, io.MousePos.y, false)) {
            io.AddMouseWheelEvent(e.delta.x, e.delta.y);
            e.handled = true;
        }
    }

    void apply(vsg::FocusOutEvent& e) override {
        cameraDragging_ = false;
        vsgImGui::SendEventsToImGui::apply(e);
    }

    void apply(vsg::KeyPressEvent& e) override {
        vsgImGui::SendEventsToImGui::apply(e);
        if (!ImGui::GetCurrentContext()) return;
        const ImGuiIO& io = ImGui::GetIO();
        const bool plan2 = controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed);
        const bool shift = (e.keyModifier & vsg::MODKEY_Shift) != 0;
        const bool ctrlOrMeta = (e.keyModifier & (vsg::MODKEY_Control | vsg::MODKEY_Meta)) != 0;
        if (plan2) {
            if (e.keyBase == vsg::KEY_Escape && shift) return;
            const int activeTab = controls_->activeWorkspaceTab.load(std::memory_order_relaxed);
            if (activeTab <= 0 || io.WantTextInput || hasActivePlan2Modal() || ctrlOrMeta ||
                e.keyBase == vsg::KEY_Escape) {
                e.handled = true;
            }
            return;
        }
        const bool workbenchOpen = controls_ && controls_->scenarioHubOpen.load(std::memory_order_relaxed);
        if ((workbenchOpen || io.WantTextInput) && e.keyBase != vsg::KEY_Escape) {
            e.handled = true;
        }
    }

    void apply(vsg::KeyReleaseEvent& e) override {
        vsgImGui::SendEventsToImGui::apply(e);
        if (!ImGui::GetCurrentContext()) return;
        const ImGuiIO& io = ImGui::GetIO();
        const bool plan2 = controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed);
        if (plan2) {
            const int activeTab = controls_->activeWorkspaceTab.load(std::memory_order_relaxed);
            if (activeTab <= 0 || io.WantTextInput || hasActivePlan2Modal()) {
                e.handled = true;
            }
            return;
        }
        const bool workbenchOpen = controls_ && controls_->scenarioHubOpen.load(std::memory_order_relaxed);
        if ((workbenchOpen || io.WantTextInput) && e.keyBase != vsg::KEY_Escape) {
            e.handled = true;
        }
    }

private:
    bool isInsidePlan2Viewport(float x, float y) const noexcept {
        if (!controls_) return false;
        if (controls_->activeWorkspaceTab.load(std::memory_order_relaxed) <= 0) return false;
        const float vpL = controls_->viewportLeftPx.load(std::memory_order_relaxed);
        const float vpT = controls_->viewportTopPx.load(std::memory_order_relaxed);
        const float vpR = controls_->viewportRightPx.load(std::memory_order_relaxed);
        const float vpB = controls_->viewportBottomPx.load(std::memory_order_relaxed);
        if (vpR <= vpL + 16.0f || vpB <= vpT + 16.0f) return false;
        return x >= vpL && x < vpR && y >= vpT && y < vpB;
    }

    static bool hasActivePlan2Modal() noexcept {
        ImGuiContext* ctx = ImGui::GetCurrentContext();
        if (!ctx) return false;
        for (int i = 0; i < ctx->Windows.Size; ++i) {
            const ImGuiWindow* w = ctx->Windows[i];
            if (!w || !w->Active || w->Hidden || !w->Name) continue;
            if (std::strstr(w->Name, "plan2_new_proj_modal") != nullptr ||
                std::strstr(w->Name, "plan2_new_file_modal") != nullptr ||
                std::strstr(w->Name, "plan2_rtab_modal") != nullptr) {
                return true;
            }
        }
        return false;
    }

    bool shouldConsumeMouse(const ImGuiIO& io, float x, float y, bool isMoveOrRelease) const noexcept {
        const bool plan2 = controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed);
        if (plan2) {
            if (controls_->activeWorkspaceTab.load(std::memory_order_relaxed) <= 0) return true;
            if (hasActivePlan2Modal()) return true;
            if (!isInsidePlan2Viewport(x, y)) return true;
            if (hitTestInteractiveWindow(x, y)) return true;
            if (isMoveOrRelease && ImGui::IsAnyItemActive() && (io.MouseDown[0] || io.MouseDown[1] || io.MouseDown[2])) {
                return true;
            }
            return false;
        }
        const bool workbenchOpen = controls_ && controls_->scenarioHubOpen.load(std::memory_order_relaxed);
        return workbenchOpen || io.WantCaptureMouse || hitTestInteractiveWindow(x, y);
    }

    static bool hitTestInteractiveWindow(float x, float y) noexcept {
        ImGuiContext* ctx = ImGui::GetCurrentContext();
        if (!ctx) return false;
        const ImVec2 pt(x, y);
        for (int i = 0; i < ctx->Windows.Size; ++i) {
            const ImGuiWindow* w = ctx->Windows[i];
            if (!w || !w->Active || w->Hidden) continue;
            if (w->IsFallbackWindow) continue;
            if (w->Name && std::strcmp(w->Name, "Debug##Default") == 0) continue;
            if ((w->Flags & ImGuiWindowFlags_NoInputs) != 0) continue;
            if ((w->Flags & ImGuiWindowFlags_NoMouseInputs) != 0) continue;
            if (w->SkipItems && (w->Flags & ImGuiWindowFlags_NoBackground) != 0) continue;
            if (w->Rect().Contains(pt)) return true;
        }
        return false;
    }

    std::shared_ptr<ui::ViewerControls> controls_;
    bool cameraDragging_ = false;
};

// The additive panel appears when native weapon data exist. Legacy/noncombat
// worlds without this optional sidecar retain their original presentation.
class WeaponDiagnosticsLayer : public vsg::Inherit<vsg::Command, WeaponDiagnosticsLayer> {
public:
    explicit WeaponDiagnosticsLayer(vsg::ref_ptr<ui::WeaponDiagnosticsGui> gui) : gui_(std::move(gui)) {}
    void record(vsg::CommandBuffer& commands) const override {
        const auto snapshot = gui_->snapshot();
        if (snapshot && (snapshot->rosterCount || snapshot->entity)) gui_->record(commands);
    }

private:
    vsg::ref_ptr<ui::WeaponDiagnosticsGui> gui_;
};

struct ViewerOptions {
    // Source
    bool demo = false;
    bool list = false;
    std::string worldName;
    std::string replayPath;
    std::string weaponDiagnosticsReplayPath;
    unsigned capacity = 256;

    // Demo scenario
    std::string aircraft = "c172x";
    std::filesystem::path jsbsimRoot;
    std::vector<std::string> assetDirs;
    unsigned vehicles = 8;
    unsigned workers = 0;
    double dt = 1.0 / 120.0;
    int frameSkip = 2;
    std::uint64_t seed = 1;
    double throttle = 0.65;
    double speedMs = 0.0;
    double timeFactor = 1.0;
    double latitudeDeg = 37.6188, longitudeDeg = -122.375, altitudeM = 1500.0, spreadDeg = 0.03;
    bool onGround = false;

    // Scene
    world::EarthSettings earth;
    unsigned terrainZoom = 15;
    std::filesystem::path tileCache;
    bool offline = true;
    std::string clouds = "scattered";
    bool cloudsSet = false;
    double seaWindMs = -1.0;
    bool zoomToCursor = true;
    std::string updateManifestUrl = "https://45.62.126.137:8444/fsim/manifest.json";
    bool updateAutoCheck = true;
    std::string diagUploadUrl = "https://45.62.126.137:8444/fsim/upload-log";
    std::string diagUploadToken = "fsim_diag_v1_9a4e2c8b6f1d3a7e5c0b4d8f2a6e1c9d";
    bool diagAutoUpload = true;
    double sunUtcHours = -1.0;
    double sunLocalHours = 13.5;
    std::string modelPath;
    std::string modelForward, modelUp;
    double modelScaleOverride = 0.0;

    render::ViewerSettings window;
    int cameraMode = 1;
    bool cameraModeSet = false;
    std::uint32_t tacticalOverlayMask = 0u;
    bool tacticalOverlayMaskSet = false;
    bool clearCloudsAboveEntities = false;
    bool clearCloudsSet = false;
    int workspacePreset = static_cast<int>(ui::WorkspacePreset::AirRadar);
    bool workspacePresetSet = false;
    int fogOfWarMode = static_cast<int>(ui::FogOfWarMode::RefereeTruth);
    bool fogOfWarModeSet = false;
    std::uint32_t engineeringOverlayMask = 0u;
    bool engineeringOverlayMaskSet = false;
    float replaySpeed = 1.0f;
    bool replaySpeedSet = false;
    float panelScale = 1.0f;
    bool panelScaleSet = false;
    int renderResolution = static_cast<int>(ui::RenderResolutionPreset::Res4K);
    bool renderResolutionSet = false;
    int viewMode = static_cast<int>(ui::ViewMode::Realistic);
    bool viewModeSet = false;
    bool openScenarioHub = false;
    std::string scenarioSpec;
    std::filesystem::path scenariosDir;
    bool sunLocalSet = false;
    std::filesystem::path prefsPath;
    bool noPrefs = false;
    std::string view;
    double chaseDistance = 40.0;
    bool chaseDistanceSet = false;
    double chaseAzimuth = 180.0, chaseElevation = 14.0;
    int follow = 0;
    bool chaseAzimuthSet = false;
    bool chaseElevationSet = false;
    bool probe = false;
    double stats = 0.0;
    double statsBudgetMs = 6.875;
    std::string perfTrace;
    std::string screenshot;
    std::string strikeEvidence;
    double screenshotAfter = 3.0;
    int screenshotFrames = 1;
    double screenshotEvery = 0.1;
    bool screenshotReplayClock = false;
    double screenshotZoom = 1.0;
    double screenshotOrbit = 0.0;
    int trace = -1;
    bool interpolate = true;
    bool help = false;
    bool helpAll = false;
};

void usage(const char* prog) {
    std::printf(
        "Usage: %s [options]\n"
        "\n"
        "  --demo                   fly the built-in scenario instead of attaching to a trainer\n"
        "  --scenario <id|file.json> launch a declarative fsim.scenario.v1 scenario directly\n"
        "  --hub                    open the interactive Scenario Hub drawer on startup\n"
        "  --view-mode realistic|tacview  select Realistic (default) or Tacview tactical observation mode [V]\n"
        "  --replay <file.fsrec>    play back a recording\n"
        "  --weapon-diagnostics-replay <file.wdiag>  exact-capture companion (default: <replay>.wdiag)\n"
        "  --list                   list live worlds and exit\n"
        "\n"
        "  --view lat,lon,alt,dist[,az,el]   start looking at that place\n"
        "  --camera chase|orbit|overview|free\n"
        "  --overlays all|none|radar,jammer,esm,links,weapons,swaths\n"
        "  --aircraft <name>        JSBSim aircraft for --demo (c172x)\n"
        "  --vehicles <n>           how many (8)\n"
        "\n"
        "  Fullscreen at the primary display resolution; real time 1x; all scene effects enabled.\n"
        "  --clouds <sky>           world (its weather), clear, few, scattered (default), broken, overcast, rain\n"
        "  --clear-clouds-above-entities  smoothly clear clouds above the active entities region\n"
        "  --screenshot <file.png>  save a frame and exit\n"
        "\n"
        "  --config <file>          settings file (default: <exe>/../config/viewer.json)\n"
        "  --online                 also download tiles the local map set lacks (default: never)\n"
        "\n"
        "  --help-all               every option, including the diagnostic ones\n"
        "\n"
        "Most of what the flags reach is in config/viewer.json - map\n"
        "sources, where the tiles live - and a flag overrides the file for one run.\n"
        "\n"
        "Keys: space pause, . step, tab next vehicle, c camera, -/= zoom, r reset view,\n"
        "      esc command center, shift+esc quit\n"
        "Mouse: left drag rotates, space + left drag pans (not while locked to a vehicle), wheel zooms towards the pointer\n",
        prog);
}

void usageAll(const char* prog) {
    std::printf(
        "Usage: %s [options]\n"
        "Mirror mode (default): attach to a training application's world through shared memory.\n"
        "  --world <name>           attach to this world (default: the newest published one)\n"
        "  --list                   list live worlds and exit\n"
        "  --capacity <n>           vehicle slots to prepare (256)\n"
        "  --replay <file.fsrec>    play back a recording made with WorldOptions::recordPath (space pause, . step, timeline seek, home)\n"
        "  --weapon-diagnostics-replay <file.wdiag>  exact native diagnostic companion; no image/outcome interpolation\n"
        "Demo mode: run the built-in scenario in the demo publisher (flightsim-demo), launched beside the viewer.\n"
        "  --demo                   enable demo mode\n"
        "  --aircraft <name>        JSBSim aircraft (c172x)\n"
        "  --jsbsim-root <dir>      JSBSim data tree (auto)\n"
        "  --assets <dir>           extra asset directory (models/<type>.glb per vehicle type), searched first\n"
        "  --vehicles <n>           number of vehicles (8)\n"
        "  --workers <n>            sim workers (auto)\n"
        "  --lat <deg> --lon <deg>  spawn centre (KSFO)\n"
        "  --alt <m>                spawn altitude MSL (1500)\n"
        "  --speed <m/s>            spawn airspeed (auto: its weight carried at CL 0.5, at least 58)\n"
        "  --spread <deg>           spawn scatter (0.03)\n"
        "  --on-ground              spawn parked on the terrain (brakes on)\n"
        "  --terrain-zoom <z>       tile level used for physics ground height (15, the level drawn close up)\n"
        "  --probe                  print motion smoothness statistics after ~5 s and exit\n"
        "  --stats <seconds>        print per-second frame statistics (fps, frame-time breakdown, CPU; the GPU's time per pass) and exit\n"
        "  --stats-budget <ms>      the frame time --stats counts frames over (6.875: a 160 Hz refresh and a tenth)\n"
        "  --perf-trace <file.csv>  write per-frame camera distance/orientation, FPS, and GPU pass timings to CSV\n"
        "  --screenshot <file.png>  save the window after --screenshot-after seconds (3) and exit\n"
        "  --screenshot-frames <n>  save n frames instead, <file>_000.png on, --screenshot-every <s> (0.1) apart\n"
        "  --strike-capture <native.engagement.json>  validate one live strike, follow launcher/weapon/hit target;\n"
        "                           use --screenshot as a prefix for launch+1 s and hit+0.3 s, then finish the entire run\n"
        "  --screenshot-clock wall|replay  what --screenshot-after and -every count: the window's seconds (wall, the\n"
        "                           default) or a replay's own time, each frame drawn at its time however long saving takes\n"
        "  --screenshot-zoom <x>    zoom while they are saved: the camera's distance times x a second (0.5 in, 2 out),\n"
        "                           from a second before the first\n"
        "  --screenshot-orbit <deg/s>  turn the camera round what it looks at while they are saved, as dragging it does\n"
        "  --view lat,lon,alt,dist[,az,el]  start with the free camera looking at that point from dist metres (az deg from north, el deg up; default 180, 45)\n"
        "  --trace <i>              print vehicle i's state once per second\n"
        "  --no-interpolate         draw raw snapshots (sample-and-hold) instead of interpolating\n"
        "Scene:\n"
        "  --imagery satellite|osm|bing|<url template with {z}/{x}/{y}>   (satellite = Esri World Imagery)\n"
        "  --elevation terrarium|<url template>   relief from Terrarium-encoded tiles (default terrarium)\n"
        "  --config <file>          settings file (default: <exe>/../config/viewer.json; flags win)\n"
        "  --tile-cache <dir>       where map tiles are read (overrides map.tileCache; default: maps/ beside the program)\n"
        "  --online                 also download tiles the map set lacks, into it (default: offline, never fetch)\n"
        "  --no-zoom-to-cursor      the wheel zooms straight in rather than towards the pointer (osgEarth zoomToMouse is on by default)\n"
        "  --clouds <sky>           world: the weather the world publishes; or clear, few, scattered (default),\n"
        "                           broken, overcast, rain - a sky of its own, whatever the world says\n"
        "  --clear-clouds-above-entities  smoothly hide clouds above all active entities with a feathered transition\n"
        "  --sea-wind <m/s>         the wind the sea's waves are made for, whatever the weather says (looking at the sea)\n"
        "  --sun-utc <hours>        sun position for this UTC hour (default: the world's time)\n"
        "  --bing-key <key>         Bing Maps key for --imagery bing\n"
        "  --max-level <n>          custom pyramid max level (17)\n"
        "  --elevation-max-level <n>  deepest elevation level to ask for (15); match an\n"
        "offline package to what tile_prefetch put in it\n"
        "  --model <file>           glTF/OBJ vehicle model (placeholder if omitted)\n"
        "  --model-scale <x>        model scale (1.0)\n"
        "  --width <px> --height <px> --fullscreen --msaa <1|2|4|8> --fov <deg> --max-fps <n> (0 = vsync only)\n"
        "  --debug-layer            Vulkan validation layer\n"
        "  --camera chase|orbit|overview|free   initial camera (orbit)\n"
        "  --overlays all|none|radar,jammer,esm,links,weapons,swaths   initial 3-D tactical/EMSO overlays (none)\n"
        "  --workspace clean|air-radar|emso|weapon|flight|avionics     initial UI workspace preset\n"
        "  --fog-of-war truth|agent|split       initial Referee Truth vs. strict Agent Fog-of-War mode (truth)\n"
        "  --engineering all|none|rcs,rcs-clean,rcs-delta,xray,killcam initial 3-D engineering showcase layers (none)\n"
        "  --replay-speed <0.05..2.0>           replay-only playback speed multiplier (ignored in live runs; live is 1x)\n"
        "  --render-res 1k|2k|4k                3-D render resolution preset while keeping native fullscreen output (4k)\n"
        "  --view-mode realistic|tacview        initial observation mode: Realistic (default) or Tacview tactical mode [V]\n"
        "  --hub                                open the interactive Scenario Hub drawer on startup\n"
        "  --scenario <id|file.json>            launch a declarative fsim.scenario.v1 scenario immediately\n"
        "  --scenarios-dir <dir>                override scenario library directory (default: scenarios/)\n"
        "  --chase-distance <m>     start this far from the vehicle (40; attached to a world the view\n"
        "                           starts regional unless this is given)\n"
        "  --chase-azimuth <deg>  --chase-elevation <deg>   where the camera sits (180 = behind, 14 up)\n"
        "  --follow <slot>          start on that vehicle, or go to it when it appears (zero-based recording slot; native scene evidence reports entity slots)\n"
        "  --log-level <lvl>\n"
        "Mandatory presentation (HC-46): legacy disabling flags (--no-gui, --no-effects, --no-sun, --elevation none,\n"
        "  --time-factor) are explicitly rejected with a nonzero exit code; complete real-time visualization is required.\n"
        "Keys: space pause (demo/replay), . step (demo/replay), tab next vehicle, c camera, v realistic/tacview, f fog-of-war,\n"
        "      -/= zoom, r reset view, esc command center, shift+esc quit\n"
        "Mouse: left drag rotates, wheel zooms (6 m .. whole Earth), space + left drag pans - drags the globe in free mode or\n"
        "      while no vehicle exists; locked to a vehicle the camera only rotates; the eye never goes below the terrain\n",
        prog);
}

std::filesystem::path configPath(int argc, char** argv) {
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--config") return argv[i + 1];
    std::error_code ec;
    const auto beside = platform::executableDir() / ".." / "config" / "viewer.json";
    if (std::filesystem::exists(beside, ec)) return std::filesystem::weakly_canonical(beside, ec);
    return {};
}

bool applyConfig(ViewerOptions& o, const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary);
    if (!in) return false;
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    core::Json doc;
    try {
        doc = core::Json::parse(text, file.string());
    } catch (const std::exception& e) {
        LOG_WARN("app") << "ignoring " << file.string() << ": " << e.what();
        return false;
    }

    const auto& window = doc.child("window");
    o.window.width = static_cast<std::uint32_t>(window.number("width", o.window.width));
    o.window.height = static_cast<std::uint32_t>(window.number("height", o.window.height));
    o.window.fullscreen = true;
    o.window.fieldOfViewDeg = window.number("fovDeg", o.window.fieldOfViewDeg);
    o.window.maxFps = window.number("maxFps", o.window.maxFps);
    if (window.has("msaa")) {
        switch (static_cast<int>(window.number("msaa", 4))) {
        case 1: o.window.samples = VK_SAMPLE_COUNT_1_BIT; break;
        case 2: o.window.samples = VK_SAMPLE_COUNT_2_BIT; break;
        case 4: o.window.samples = VK_SAMPLE_COUNT_4_BIT; break;
        case 8: o.window.samples = VK_SAMPLE_COUNT_8_BIT; break;
        default: LOG_WARN("app") << "window.msaa must be 1, 2, 4 or 8; keeping the default"; break;
        }
    }

    const auto& map = doc.child("map");
    if (map.has("imagery")) {
        const std::string v = map.string("imagery", "satellite");
        using S = world::EarthSettings::Source;
        if (v == "osm") o.earth.source = S::OpenStreetMap;
        else if (v == "esri" || v == "satellite") o.earth.source = S::EsriWorldImagery;
        else if (v == "bing") o.earth.source = S::Bing;
        else if (v == "none") o.earth.source = S::None;
        else { o.earth.source = S::Custom; o.earth.imageryUrl = v; }
    }
    if (map.has("elevation")) {
        const std::string v = map.string("elevation", "terrarium");
        if (v == "terrarium") o.earth.elevationUrl = world::kAwsTerrariumUrl;
        else if (v == "none") o.earth.elevationUrl.clear();
        else o.earth.elevationUrl = v;
    }
    o.earth.maxLevel = static_cast<unsigned>(map.number("maxLevel", o.earth.maxLevel));
    o.earth.elevationMaxLevel = static_cast<unsigned>(map.number("elevationMaxLevel", o.earth.elevationMaxLevel));
    if (map.has("tileCache")) {
        const std::string v = map.string("tileCache", "");
        if (!v.empty()) {
            std::error_code ec;
            const std::filesystem::path p(v);
            o.tileCache = p.is_absolute() ? p : std::filesystem::weakly_canonical(file.parent_path() / p, ec);
        }
    }

    o.offline = map.boolean("offline", o.offline);
    o.zoomToCursor = doc.child("camera").boolean("zoomToCursor", o.zoomToCursor);
    o.clouds = doc.string("clouds", o.clouds);

    const auto& upd = doc.child("update");
    if (upd.isObject()) {
        const std::string mUrl = upd.string("manifestUrl", "");
        if (!mUrl.empty()) o.updateManifestUrl = mUrl;
        o.updateAutoCheck = upd.boolean("autoCheck", o.updateAutoCheck);
    }
    const auto& diag = doc.child("diagnostics");
    if (diag.isObject()) {
        const std::string dUrl = diag.string("uploadUrl", "");
        if (!dUrl.empty()) o.diagUploadUrl = dUrl;
        const std::string dTok = diag.string("uploadToken", "");
        if (!dTok.empty()) o.diagUploadToken = dTok;
        o.diagAutoUpload = diag.boolean("autoUpload", o.diagAutoUpload);
    }
    return true;
}

bool parse(int argc, char** argv, ViewerOptions& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> const char* {
            if (i + 1 >= argc) throw std::runtime_error("missing value for " + a);
            return argv[++i];
        };
        try {
            if (a == "-h" || a == "--help") o.help = true;
            else if (a == "--help-all") o.helpAll = o.help = true;
            else if (a == "--demo") o.demo = true;
            else if (a == "--list") o.list = true;
            else if (a == "--world") o.worldName = next();
            else if (a == "--replay") o.replayPath = next();
            else if (a == "--weapon-diagnostics-replay") o.weaponDiagnosticsReplayPath = next();
            else if (a == "--capacity") o.capacity = static_cast<unsigned>(std::stoul(next()));
            else if (a == "--aircraft") o.aircraft = next();
            else if (a == "--jsbsim-root") o.jsbsimRoot = next();
            else if (a == "--assets") o.assetDirs.push_back(next());
            else if (a == "--vehicles") o.vehicles = static_cast<unsigned>(std::stoul(next()));
            else if (a == "--workers") o.workers = static_cast<unsigned>(std::stoul(next()));
            else if (a == "--time-factor") { std::fprintf(stderr, "visualization is fixed at real time; --time-factor is unsupported\n"); return false; }
            else if (a == "--lat") o.latitudeDeg = std::stod(next());
            else if (a == "--lon") o.longitudeDeg = std::stod(next());
            else if (a == "--alt") o.altitudeM = std::stod(next());
            else if (a == "--spread") o.spreadDeg = std::stod(next());
            else if (a == "--seed") o.seed = std::stoull(next());
            else if (a == "--throttle") o.throttle = std::stod(next());
            else if (a == "--speed") o.speedMs = std::stod(next());
            else if (a == "--imagery") {
                const std::string v = next();
                using S = world::EarthSettings::Source;
                if (v == "osm") o.earth.source = S::OpenStreetMap;
                else if (v == "esri" || v == "satellite") o.earth.source = S::EsriWorldImagery;
                else if (v == "bing") o.earth.source = S::Bing;
                else if (v == "none") o.earth.source = S::None;
                else { o.earth.source = S::Custom; o.earth.imageryUrl = v; }
            } else if (a == "--elevation") {
                const std::string v = next();
                if (v == "terrarium") o.earth.elevationUrl = world::kAwsTerrariumUrl;
                else if (v == "none") { std::fprintf(stderr, "terrain elevation is mandatory\n"); return false; }
                else o.earth.elevationUrl = v;
            } else if (a == "--terrain-zoom") o.terrainZoom = static_cast<unsigned>(std::stoul(next()));
            else if (a == "--config") next();
            else if (a == "--tile-cache") o.tileCache = next();
            else if (a == "--offline") o.offline = true;
            else if (a == "--online") o.offline = false;
            else if (a == "--no-zoom-to-cursor") o.zoomToCursor = false;
            else if (a == "--no-gui") { std::fprintf(stderr, "complete visualization is mandatory\n"); return false; }
            else if (a == "--no-effects") { std::fprintf(stderr, "all visual effects are mandatory\n"); return false; }
            else if (a == "--clouds") { o.clouds = next(); o.cloudsSet = true; }
            else if (a == "--clear-clouds-above-entities") { o.clearCloudsAboveEntities = true; o.clearCloudsSet = true; }
            else if (a == "--prefs") o.prefsPath = next();
            else if (a == "--no-prefs") o.noPrefs = true;
            else if (a == "--sea-wind") o.seaWindMs = std::atof(next());
            else if (a == "--no-sun") { std::fprintf(stderr, "sunlight and shadows are mandatory\n"); return false; }
            else if (a == "--sun-utc") o.sunUtcHours = std::stod(next());
            else if (a == "--sun-local") {
                const std::string v = next();
                o.sunLocalHours = (v == "real" || v == "live" || v == "auto") ? -1.0 : std::fmod(std::stod(v) + 240.0, 24.0);
                o.sunLocalSet = true;
            }
            else if (a == "--on-ground") o.onGround = true;
            else if (a == "--bing-key") o.earth.bingKey = next();
            else if (a == "--max-level") o.earth.maxLevel = static_cast<unsigned>(std::stoul(next()));
            else if (a == "--elevation-max-level") o.earth.elevationMaxLevel = static_cast<unsigned>(std::stoul(next()));
            else if (a == "--no-elevation-upsample") o.earth.upsampleElevation = false;
            else if (a == "--skirt") o.earth.skirtRatio = std::stod(next());
            else if (a == "--model") o.modelPath = next();
            else if (a == "--model-scale") o.modelScaleOverride = std::stod(next());
            else if (a == "--model-forward") o.modelForward = next();
            else if (a == "--model-up") o.modelUp = next();
            else if (a == "--width") o.window.width = static_cast<std::uint32_t>(std::stoul(next()));
            else if (a == "--height") o.window.height = static_cast<std::uint32_t>(std::stoul(next()));
            else if (a == "--fullscreen") o.window.fullscreen = true;
            else if (a == "--fov") o.window.fieldOfViewDeg = std::stod(next());
            else if (a == "--max-fps") o.window.maxFps = std::stod(next());
            else if (a == "--msaa") {
                const int s = std::stoi(next());
                o.window.samples = s >= 8 ? VK_SAMPLE_COUNT_8_BIT : s >= 4 ? VK_SAMPLE_COUNT_4_BIT : s >= 2 ? VK_SAMPLE_COUNT_2_BIT : VK_SAMPLE_COUNT_1_BIT;
            } else if (a == "--debug-layer") o.window.debugLayer = true;
            else if (a == "--chase-distance") { o.chaseDistance = std::stod(next()); o.chaseDistanceSet = true; }
            else if (a == "--chase-azimuth") { o.chaseAzimuth = std::stod(next()); o.chaseAzimuthSet = true; }
            else if (a == "--follow") o.follow = std::max(0, std::stoi(next()));
            else if (a == "--chase-elevation") { o.chaseElevation = std::stod(next()); o.chaseElevationSet = true; }
            else if (a == "--view") { o.view = next(); o.cameraMode = 3; o.cameraModeSet = true; }
            else if (a == "--camera") {
                const std::string v = next();
                o.cameraMode = v == "orbit" ? 1 : v == "overview" ? 2 : v == "free" ? 3 : 0;
                o.cameraModeSet = true;
            } else if (a == "--overlays") {
                const std::string v = next();
                std::uint32_t mask = 0u;
                if (v == "all") mask = ui::kOverlayAll;
                else if (v != "none" && v != "off") {
                    std::size_t pos = 0;
                    while (pos <= v.size()) {
                        const auto comma = v.find(',', pos);
                        const std::string tok = v.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
                        if (tok == "radar") mask |= ui::kOverlayRadar;
                        else if (tok == "jammer" || tok == "ea") mask |= ui::kOverlayJammer;
                        else if (tok == "esm" || tok == "rwr") mask |= ui::kOverlayEsm;
                        else if (tok == "links" || tok == "link" || tok == "c2") mask |= ui::kOverlayLinks;
                        else if (tok == "weapons" || tok == "dlz" || tok == "wez") mask |= ui::kOverlayWeapons;
                        else if (tok == "swaths" || tok == "sar" || tok == "weather") mask |= ui::kOverlaySwaths;
                        else if (tok == "all") mask = ui::kOverlayAll;
                        if (comma == std::string::npos) break;
                        pos = comma + 1;
                    }
                }
                o.tacticalOverlayMask = mask;
                o.tacticalOverlayMaskSet = true;
            } else if (a == "--workspace") {
                const std::string v = next();
                if (v == "clean") o.workspacePreset = static_cast<int>(ui::WorkspacePreset::Clean);
                else if (v == "emso" || v == "ew") o.workspacePreset = static_cast<int>(ui::WorkspacePreset::Emso);
                else if (v == "weapon" || v == "weapons") o.workspacePreset = static_cast<int>(ui::WorkspacePreset::Weapon);
                else if (v == "flight" || v == "aero") o.workspacePreset = static_cast<int>(ui::WorkspacePreset::Flight);
                else if (v == "avionics" || v == "mfd" || v == "m15") o.workspacePreset = static_cast<int>(ui::WorkspacePreset::Avionics);
                else o.workspacePreset = static_cast<int>(ui::WorkspacePreset::AirRadar);
                o.workspacePresetSet = true;
            } else if (a == "--fog-of-war") {
                const std::string v = next();
                if (v == "agent" || v == "fog") o.fogOfWarMode = static_cast<int>(ui::FogOfWarMode::AgentFogOfWar);
                else if (v == "split" || v == "dual") o.fogOfWarMode = static_cast<int>(ui::FogOfWarMode::SplitComparison);
                else o.fogOfWarMode = static_cast<int>(ui::FogOfWarMode::RefereeTruth);
                o.fogOfWarModeSet = true;
            } else if (a == "--engineering") {
                const std::string v = next();
                std::uint32_t em = 0u;
                if (v == "all") em = ui::kEngAll;
                else if (v != "none" && v != "off") {
                    std::size_t pos = 0;
                    while (pos <= v.size()) {
                        const auto comma = v.find(',', pos);
                        const std::string tok = v.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
                        if (tok == "rcs" || tok == "rcs-loaded") em |= ui::kEngRcsLoaded;
                        else if (tok == "rcs-clean" || tok == "clean-rcs") em |= ui::kEngRcsClean;
                        else if (tok == "rcs-delta") em |= ui::kEngRcsLoaded | ui::kEngRcsClean;
                        else if (tok == "xray" || tok == "x-ray") em |= ui::kEngXRay;
                        else if (tok == "killcam" || tok == "kill") em |= ui::kEngKillCam;
                        else if (tok == "all") em = ui::kEngAll;
                        if (comma == std::string::npos) break;
                        pos = comma + 1;
                    }
                }
                o.engineeringOverlayMask = em;
                o.engineeringOverlayMaskSet = true;
            } else if (a == "--replay-speed") {
                o.replaySpeed = ui::clampReplaySpeed(std::stof(next()));
                o.replaySpeedSet = true;
            } else if (a == "--panel-scale") {
                o.panelScale = std::clamp(std::stof(next()), 0.75f, 1.35f);
                o.panelScaleSet = true;
            } else if (a == "--render-res") {
                const std::string v = next();
                if (v == "1k" || v == "1K" || v == "1080p") o.renderResolution = static_cast<int>(ui::RenderResolutionPreset::Res1K);
                else if (v == "2k" || v == "2K" || v == "1440p") o.renderResolution = static_cast<int>(ui::RenderResolutionPreset::Res2K);
                else o.renderResolution = static_cast<int>(ui::RenderResolutionPreset::Res4K);
                o.renderResolutionSet = true;
            } else if (a == "--view-mode") {
                const std::string v = next();
                if (v == "tacview" || v == "tactical") {
                    o.viewMode = static_cast<int>(ui::ViewMode::Tacview);
                } else if (v == "realistic" || v == "real") {
                    o.viewMode = static_cast<int>(ui::ViewMode::Realistic);
                } else {
                    throw std::runtime_error("--view-mode must be 'realistic' or 'tacview'");
                }
                o.viewModeSet = true;
            } else if (a == "--hub") {
                o.openScenarioHub = true;
            } else if (a == "--scenario") {
                o.scenarioSpec = next();
            } else if (a == "--scenarios-dir") {
                o.scenariosDir = next();
            } else if (a == "--probe") o.probe = true;
            else if (a == "--stats") o.stats = std::stod(next());
            else if (a == "--stats-budget") o.statsBudgetMs = std::stod(next());
            else if (a == "--perf-trace") o.perfTrace = next();
            else if (a == "--screenshot") o.screenshot = next();
            else if (a == "--strike-capture") o.strikeEvidence = next();
            else if (a == "--screenshot-after") o.screenshotAfter = std::stod(next());
            else if (a == "--screenshot-frames") o.screenshotFrames = std::max(1, std::stoi(next()));
            else if (a == "--screenshot-every") o.screenshotEvery = std::max(0.0, std::stod(next()));
            else if (a == "--screenshot-clock") o.screenshotReplayClock = std::string(next()) == "replay";
            else if (a == "--screenshot-zoom") o.screenshotZoom = std::clamp(std::stod(next()), 0.01, 100.0);
            else if (a == "--screenshot-orbit") o.screenshotOrbit = std::stod(next());
            else if (a == "--trace") o.trace = std::stoi(next());
            else if (a == "--no-interpolate") o.interpolate = false;
            else if (a == "--log-level") {
                const std::string v = next();
                log::setLevel(v == "trace" ? log::Level::Trace : v == "debug" ? log::Level::Debug : v == "warn" ? log::Level::Warn : v == "error" ? log::Level::Error : log::Level::Info);
            } else {
                std::fprintf(stderr, "unknown option %s\n", a.c_str());
                return false;
            }
        } catch (const std::exception& e) {
            std::fprintf(stderr, "bad argument: %s\n", e.what());
            return false;
        }
    }
    if (o.earth.source == world::EarthSettings::Source::None || o.clouds == "off") {
        std::fprintf(stderr, "Earth and clouds cannot be disabled\n");
        return false;
    }
    o.window.fullscreen = true;
    o.timeFactor = 1.0;
    if (o.earth.elevationUrl.empty()) o.earth.elevationUrl = world::kAwsTerrariumUrl;
    return o.vehicles >= 1;
}

void configureImGuiStyleAndFonts(std::uint32_t windowHeight) {
    auto& io = ImGui::GetIO();
    auto& style = ImGui::GetStyle();
    io.IniFilename = nullptr;
    io.ConfigWindowsMoveFromTitleBarOnly = true;

    const double dpi = std::max(platform::systemDpiScale(), static_cast<double>(windowHeight) / 1200.0);
    const float uiDpi = static_cast<float>(std::clamp(dpi, 1.0, 2.2));

    const bool isLinear = ui::linearTarget();
    auto col = [isLinear](int r, int g, int b, float a = 1.0f) {
        const float rf = static_cast<float>(r) / 255.0f;
        const float gf = static_cast<float>(g) / 255.0f;
        const float bf = static_cast<float>(b) / 255.0f;
        return isLinear ? ImVec4(ui::toLinear(rf), ui::toLinear(gf), ui::toLinear(bf), a)
                        : ImVec4(rf, gf, bf, a);
    };

    ImVec4* c = style.Colors;
    c[ImGuiCol_Text]                 = col(236, 242, 249, 1.00f);
    c[ImGuiCol_TextDisabled]         = col(146, 164, 186, 1.00f);
    c[ImGuiCol_WindowBg]             = col(13, 18, 26, 0.90f);
    c[ImGuiCol_ChildBg]              = col(16, 23, 34, 0.72f);
    c[ImGuiCol_PopupBg]              = col(14, 20, 30, 0.96f);
    c[ImGuiCol_Border]               = col(74, 100, 132, 0.42f);
    c[ImGuiCol_BorderShadow]         = col(0, 0, 0, 0.00f);
    c[ImGuiCol_FrameBg]              = col(24, 34, 50, 0.88f);
    c[ImGuiCol_FrameBgHovered]       = col(34, 50, 74, 0.94f);
    c[ImGuiCol_FrameBgActive]        = col(44, 66, 96, 1.00f);
    c[ImGuiCol_TitleBg]              = col(19, 27, 40, 0.96f);
    c[ImGuiCol_TitleBgActive]        = col(24, 36, 54, 0.98f);
    c[ImGuiCol_TitleBgCollapsed]     = col(16, 23, 34, 0.85f);
    c[ImGuiCol_MenuBarBg]            = col(18, 26, 38, 0.95f);
    c[ImGuiCol_ScrollbarBg]          = col(12, 17, 25, 0.65f);
    c[ImGuiCol_ScrollbarGrab]        = col(58, 78, 104, 0.75f);
    c[ImGuiCol_ScrollbarGrabHovered] = col(76, 104, 138, 0.90f);
    c[ImGuiCol_ScrollbarGrabActive]  = col(92, 128, 172, 1.00f);
    c[ImGuiCol_CheckMark]            = col(72, 194, 255, 1.00f);
    c[ImGuiCol_SliderGrab]           = col(68, 178, 245, 0.95f);
    c[ImGuiCol_SliderGrabActive]     = col(110, 210, 255, 1.00f);
    c[ImGuiCol_Button]               = col(30, 44, 66, 0.88f);
    c[ImGuiCol_ButtonHovered]        = col(44, 66, 98, 0.96f);
    c[ImGuiCol_ButtonActive]         = col(54, 86, 128, 1.00f);
    c[ImGuiCol_Header]               = col(27, 40, 58, 0.86f);
    c[ImGuiCol_HeaderHovered]        = col(38, 56, 82, 0.94f);
    c[ImGuiCol_HeaderActive]         = col(48, 72, 108, 1.00f);
    c[ImGuiCol_Separator]            = col(74, 100, 132, 0.34f);
    c[ImGuiCol_SeparatorHovered]     = col(84, 148, 210, 0.75f);
    c[ImGuiCol_SeparatorActive]      = col(96, 176, 245, 0.95f);
    c[ImGuiCol_ResizeGrip]           = col(74, 100, 132, 0.30f);
    c[ImGuiCol_ResizeGripHovered]    = col(84, 152, 218, 0.70f);
    c[ImGuiCol_ResizeGripActive]     = col(96, 180, 255, 0.95f);
    c[ImGuiCol_TableHeaderBg]        = col(22, 32, 46, 0.96f);
    c[ImGuiCol_TableBorderStrong]    = col(72, 96, 126, 0.45f);
    c[ImGuiCol_TableBorderLight]     = col(72, 96, 126, 0.24f);
    c[ImGuiCol_TableRowBg]           = col(0, 0, 0, 0.00f);
    c[ImGuiCol_TableRowBgAlt]        = col(255, 255, 255, 0.035f);

    style.WindowRounding    = 7.0f;
    style.ChildRounding     = 5.0f;
    style.FrameRounding     = 4.0f;
    style.PopupRounding     = 5.0f;
    style.ScrollbarRounding = 6.0f;
    style.GrabRounding      = 4.0f;
    style.WindowBorderSize  = 1.0f;
    style.FrameBorderSize   = 0.0f;
    style.WindowPadding     = ImVec2(13.0f, 10.0f);
    style.FramePadding      = ImVec2(8.0f, 4.5f);
    style.ItemSpacing       = ImVec2(9.0f, 6.5f);
    style.CellPadding       = ImVec2(7.0f, 4.5f);
    style.ScrollbarSize     = 11.0f;
    style.ScaleAllSizes(uiDpi);

    static ImVector<ImWchar> glyphRanges;
    glyphRanges.clear();
    ImFontGlyphRangesBuilder builder;
    builder.AddRanges(io.Fonts->GetGlyphRangesDefault());
    builder.AddRanges(io.Fonts->GetGlyphRangesChineseSimplifiedCommon());
    builder.AddText("°±·×≤≥—…→←▲▼■□◆◇●○【】（）《》：；，。！？、λσβΔ"
                    "帧率架回放暂停继续单步时间步秒视角控制追踪环绕正北俯视总览自由缩小放大重置视点距离"
                    "态势图层仅聚焦载具全开全关已开启已关闭雷达电子干扰侦察数据链武器射程气象部分"
                    "当前聚焦海高离地真空速节迎角滚转俯仰航向世界环境等待仿真接入进程已退出暂未更新停更实时同步切换"
                    "载具列表名称空中地面坠毁发散失控偏航低能量表速最低失速底速坡度质量燃油"
                    "机载载荷型号状态能力挂点已挂载通电就绪释放中已释放抛弃断电损毁仅状态无"
                    "融合航迹实体来源年龄误差速度识别在线外推丢失未知雷达链路活跃锁星惯导保持水平"
                    "烧穿压制单目标锁定边扫描边跟踪照射引导搜索全向警戒待机静默相控阵机械扫描旋转雷达罩"
                    "最大探测扫描量程不可逃逸可发射定位通信导航授权未搜索目标"
                    "蓝红方有效区边界盲测向线告警椭球前置瞄准点炸弹预测落点回波成像走廊门"
                    "观战纯净空战武器飞控气动面板自定义停靠适配显隐可视多普勒曲线方向图频谱截获辐射源"
                    "物理推导原生信号级方程标称噪底带宽本机来袭挂载包线解算初速阻力系数补偿"
                    "飞行弹药详细焦平面协方差诊断流推力发核心转速加力旋翼桨速副翼升降方向减速板剩余"
                    "时钟场景光照当地太阳高度角清晨正午后黄昏夜晚"
                    "布局紧凑标准宽松隐藏字号调节规划接入虚造威胁环吊舱画面质心迷雾对比绿磷仅测向接收电平相对类型实测噪声抬升峰值凹口矩阵补齐右键拖拽"
                    "避云遮挡柔和边缘远距视野清除下方云海锁定回波友敌"
                    "导引头主动半红外成像中段制末跟踪失丢被测角截获载机照线弹框架视场"
                    "航电热白黑极瓣洁净挂复盘透视油箱引擎破片超压脱靶命中事件轴倍速极慢近炸快进留空副舱炮净空剖面聚束抗铁团块斜真值分屏比例尺隐身遮蔽待授同构干扰条预设毁伤解体起爆诱饵"
                    "设置分辨率渲染输出原生清晰显示当前座舱仪表姿态地平仪示意火控起落架收放滑翔无动力瞬极限开销α"
                    "最小化窗口全屏关闭视图切换为"
                    "写实战术观测除云烟轨迹带翼展滚转中心脊线高度垂线幕帘地面投影标记网格参考环恒定像素标牌矢量呼号阵营马赫过载保留时长"
                    "想定库交互刷新全部超视距体系舰载起降特情保障近距格斗工程靶场推荐共架航母已选气象跟随晴空少阴雨挂载默认空优洁净构型副油箱启动录制重新开始列表基础飞行");
    builder.AddText(ui::ScenarioHubGui::productGlyphSeedText());
    builder.BuildRanges(&glyphRanges);

    const float fontPx = std::round(21.0f * uiDpi);
    bool loadedTtf = false;
    const char* fontCandidates[] = {
        "C:/Windows/Fonts/msyh.ttc",
        "C:/Windows/Fonts/msyhbd.ttc",
        "C:/Windows/Fonts/simhei.ttf",
    };
    std::filesystem::path loadedFontPath;
    for (const char* path : fontCandidates) {
        std::error_code ec;
        if (!std::filesystem::exists(path, ec)) continue;
        ImFontConfig cfg;
        cfg.OversampleH = 2;
        cfg.OversampleV = 1;
        cfg.PixelSnapH = true;
        if (io.Fonts->AddFontFromFileTTF(path, fontPx, &cfg, glyphRanges.Data) != nullptr) {
            loadedTtf = true;
            loadedFontPath = path;
            io.FontGlobalScale = 1.0f;
            break;
        }
    }
    if (!loadedTtf && uiDpi > 1.01f) {
        io.FontGlobalScale = uiDpi;
    }
    ui::ScenarioHubGui::installProductFonts(
        io, loadedFontPath.empty() ? std::filesystem::path("C:/Windows/Fonts/msyh.ttc") : loadedFontPath, uiDpi);
}

world::Clouds::EntityCloudClearance computeEntityCloudClearance(const app::SessionFrame& frame,
                                                                bool enabled,
                                                                const vsg::EllipsoidModel& ellipsoid) {
    world::Clouds::EntityCloudClearance clear{};
    if (!enabled || !frame.hasBatch || !frame.alive) return clear;

    const auto& states = frame.drawnStates;
    const auto& alive = *frame.alive;
    vsg::dvec3 sumPos(0.0, 0.0, 0.0);
    std::size_t aliveCount = 0;
    for (std::size_t i = 0; i < states.size() && i < alive.size(); ++i) {
        if (!alive[i] || !app::isValidEcefPosition(states[i].positionEcef)) continue;
        sumPos += vsg::dvec3(states[i].positionEcef[0], states[i].positionEcef[1], states[i].positionEcef[2]);
        ++aliveCount;
    }
    if (aliveCount == 0) return clear;

    const vsg::dvec3 center = sumPos / static_cast<double>(aliveCount);
    const vsg::dvec3 upHat = vsg::normalize(center);
    double maxHorizM = 0.0;
    double minAltM = 1e9;
    for (std::size_t i = 0; i < states.size() && i < alive.size(); ++i) {
        if (!alive[i] || !app::isValidEcefPosition(states[i].positionEcef)) continue;
        const vsg::dvec3 p(states[i].positionEcef[0], states[i].positionEcef[1], states[i].positionEcef[2]);
        const vsg::dvec3 d = p - center;
        const double horiz = vsg::length(d - upHat * vsg::dot(d, upHat));
        maxHorizM = std::max(maxHorizM, horiz);
        const double altM = ellipsoid.convertECEFToLatLongAltitude(p).z;
        if (std::isfinite(altM)) minAltM = std::min(minAltM, altM);
    }

    clear.enabled = true;
    clear.centerEcef = center;
    clear.innerRadiusM = std::max(8000.0, maxHorizM + 5500.0);
    clear.featherRadiusM = std::max(16000.0, clear.innerRadiusM * 0.90);
    clear.altFeatherM = 950.0;
    clear.minAltitudeM = std::isfinite(minAltM) ? std::max(0.0, minAltM - 1050.0) : 0.0;
    return clear;
}

/// Factory: instantiate the single active IViewerSessionSource Strategy (Demo / Replay / LiveMirror).
std::unique_ptr<app::IViewerSessionSource> createSessionSource(const ViewerOptions& opt,
                                                               bool hasTerrain,
                                                               std::string& error) {
    if (!opt.weaponDiagnosticsReplayPath.empty() && opt.replayPath.empty()) {
        error = "--weapon-diagnostics-replay requires --replay from the same native capture";
        return nullptr;
    }
    if (opt.demo) {
        const auto number = [](double v) {
            char buf[64];
            std::snprintf(buf, sizeof buf, "%.17g", v);
            return std::string(buf);
        };
        std::vector<std::string> args{
            "--aircraft", opt.aircraft, "--vehicles", std::to_string(opt.vehicles),
            "--workers", std::to_string(opt.workers), "--dt", number(opt.dt),
            "--frame-skip", std::to_string(opt.frameSkip), "--seed", std::to_string(opt.seed),
            "--throttle", number(opt.throttle), "--speed", number(opt.speedMs),
            "--time-factor", number(opt.timeFactor), "--lat", number(opt.latitudeDeg),
            "--lon", number(opt.longitudeDeg), "--alt", number(opt.altitudeM),
            "--spread", number(opt.spreadDeg),
            "--elevation", hasTerrain ? opt.earth.elevationUrl : std::string("none"),
            "--terrain-zoom", std::to_string(opt.terrainZoom),
            "--tile-cache", opt.tileCache.string(), opt.offline ? "--offline" : "--online"};
        if (opt.onGround) args.push_back("--on-ground");
        if (!opt.jsbsimRoot.empty()) args.insert(args.end(), {"--jsbsim-root", opt.jsbsimRoot.string()});
        for (const auto& dir : opt.assetDirs) args.insert(args.end(), {"--assets", dir});
        const char* level = log::level() == log::Level::Trace ? "trace" : log::level() == log::Level::Debug ? "debug"
                          : log::level() == log::Level::Warn ? "warn" : log::level() == log::Level::Error ? "error" : "info";
        args.insert(args.end(), {"--log-level", level});
#ifdef _WIN32
        const auto program = platform::executableDir() / "flightsim-demo.exe";
#else
        const auto program = platform::executableDir() / "flightsim-demo";
#endif
        auto runner = app::DemoLink::launch(program, std::move(args), opt.timeFactor, true, 120.0);
        if (!runner) {
            error = "failed to launch flightsim-demo";
            return nullptr;
        }
        return std::make_unique<app::DemoSessionSource>(std::move(runner), opt.aircraft);
    }

    if (!opt.replayPath.empty()) {
        auto replaySrc = app::ReplaySessionSource::load(opt.replayPath, opt.weaponDiagnosticsReplayPath, error);
        if (!replaySrc) return nullptr;
        if (!replaySrc->empty()) return replaySrc;
    }

    return std::make_unique<app::LiveMirrorSessionSource>(opt.capacity, opt.worldName, opt.aircraft);
}

double seaWindMsForSeaState(int seaState) noexcept {
    static constexpr double kWindBySeaState[7] = {0.0, 2.5, 5.5, 8.5, 12.5, 17.5, 23.5};
    return kWindBySeaState[std::clamp(seaState, 0, 6)];
}

std::string toLowerAsciiSimple(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

bool hasCustomReplayMetaSidecar(const std::filesystem::path& fsrecPath) noexcept {
    std::error_code ec;
    std::filesystem::path m1 = fsrecPath;
    m1.replace_extension(".meta.json");
    if (std::filesystem::is_regular_file(m1, ec)) return true;
    std::filesystem::path m2 = fsrecPath;
    m2 += ".meta.json";
    return std::filesystem::is_regular_file(m2, ec);
}

std::vector<ui::DebriefChapter> buildDebriefChaptersForReplay(const std::filesystem::path& fsrecPath,
                                                              const app::ReplayEntry& entry) {
    if (!hasCustomReplayMetaSidecar(fsrecPath)) {
        auto concise = ui::DebriefTimeline::defaultChaptersForReplay(fsrecPath);
        if (!concise.empty()) return concise;
    }
    std::vector<ui::DebriefChapter> out;
    out.reserve(entry.chapters.size());
    for (const auto& ch : entry.chapters) {
        ui::DebriefChapter dc{};
        dc.label = ch.labelZh;
        dc.detail = ch.labelZh;
        dc.simTimeS = ch.timeS;
        dc.followSlot = ch.followSlot;
        dc.cameraDistM = ch.cameraDistM;
        dc.cameraAzDeg = ch.cameraAzDeg;
        dc.cameraElDeg = ch.cameraElDeg;
        out.push_back(std::move(dc));
    }
    if (out.empty()) {
        return ui::DebriefTimeline::defaultChaptersForReplay(fsrecPath);
    }
    return out;
}

bool readTextFileUtf8(const std::filesystem::path& path, std::string& out) {
    out.clear();
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return true;
}

bool writeTextFileAtomic(const std::filesystem::path& path, const std::string& content, std::string& errorOut) {
    errorOut.clear();
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    const std::filesystem::path tmp = path.parent_path() / (path.filename().string() + ".tmp");
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) {
            errorOut = "cannot open temporary file for writing: " + tmp.string();
            return false;
        }
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
        if (!out) {
            errorOut = "failed writing scenario script: " + tmp.string();
            return false;
        }
    }
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::error_code ec2;
        std::filesystem::remove(path, ec2);
        ec.clear();
        std::filesystem::rename(tmp, path, ec);
        if (ec) {
            std::filesystem::remove(tmp, ec2);
            errorOut = "atomic replace failed for " + path.string() + ": " + ec.message();
            return false;
        }
    }
    return true;
}

bool isStrictlyInsideScenarioRuns(const std::filesystem::path& scenariosDir,
                                  const std::string& scenarioId,
                                  const std::filesystem::path& candidateFsrec,
                                  std::string& outRunId,
                                  std::string& errorOut) {
    outRunId.clear();
    errorOut.clear();
    if (!app::ViewerControlServer::isValidScenarioId(scenarioId)) {
        errorOut = "invalid scenario_id: '" + scenarioId + "'";
        return false;
    }
    std::error_code ec;
    const std::filesystem::path scriptPath = app::ViewerControlServer::resolveEntryScript(scenariosDir / scenarioId);
    if (scriptPath.empty() || !std::filesystem::is_regular_file(scriptPath, ec)) {
        errorOut = "parent live scenario entry script missing under scenarios/" + scenarioId + "/";
        return false;
    }
    const std::filesystem::path runsDir = std::filesystem::weakly_canonical(scenariosDir / scenarioId / "runs", ec);
    const std::filesystem::path resolved = std::filesystem::weakly_canonical(candidateFsrec, ec);
    if (runsDir.empty() || resolved.empty()) {
        errorOut = "cannot resolve child replay path";
        return false;
    }
    const auto extLower = [&]() {
        std::string e = resolved.extension().string();
        for (char& ch : e) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return e;
    }();
    if (resolved.parent_path() != runsDir || (extLower != ".fsrec" && extLower != ".fsz")) {
        errorOut = "orphan replay rejected: path must be strictly inside scenarios/" + scenarioId + "/runs/*.fsrec or *.fsz";
        return false;
    }
    const std::string stem = resolved.stem().string();
    if (!app::ViewerControlServer::isValidRunId(stem)) {
        errorOut = "invalid child run id: '" + stem + "'";
        return false;
    }
    if (!std::filesystem::is_regular_file(resolved, ec)) {
        errorOut = "child replay file does not exist: " + resolved.string();
        return false;
    }
    outRunId = stem;
    return true;
}

bool deleteChildRunAndSidecars(const std::filesystem::path& scenariosDir,
                               const std::string& scenarioId,
                               const std::string& childRunId,
                               std::string& errorOut) {
    errorOut.clear();
    if (!app::ViewerControlServer::isValidScenarioId(scenarioId) ||
        !app::ViewerControlServer::isValidRunId(childRunId)) {
        errorOut = "invalid scenario_id or child_run_id";
        return false;
    }
    const std::filesystem::path runsDir = scenariosDir / scenarioId / "runs";
    const std::filesystem::path fsrecPath = runsDir / (childRunId + ".fsrec");
    std::string verifiedRunId;
    if (!isStrictlyInsideScenarioRuns(scenariosDir, scenarioId, fsrecPath, verifiedRunId, errorOut)) {
        return false;
    }
    const std::filesystem::path victims[] = {
        fsrecPath,
        runsDir / (childRunId + ".run.json"),
        runsDir / (childRunId + ".carriers.json"),
        runsDir / (childRunId + ".meta.json"),
        std::filesystem::path(fsrecPath.string() + ".carriers.json"),
        std::filesystem::path(fsrecPath.string() + ".tact"),
        std::filesystem::path(fsrecPath.string() + ".vfx"),
        std::filesystem::path(fsrecPath.string() + ".debris"),
        std::filesystem::path(fsrecPath.string() + ".m15"),
        std::filesystem::path(fsrecPath.string() + ".wdiag"),
        std::filesystem::path(fsrecPath.string() + ".wdiag.binding-v1.json"),
        std::filesystem::path(fsrecPath.string() + ".meta.json"),
    };
    std::error_code ec;
    for (const auto& v : victims) {
        std::filesystem::remove(v, ec);
    }
    return true;
}

std::vector<ui::LiveScenarioItem> buildLiveScenarioUiItems(
    const std::vector<app::LiveScenarioSnapshot>& snaps,
    const std::string& activeLiveScenarioId,
    bool liveRunning) {
    std::vector<ui::LiveScenarioItem> out;
    out.reserve(snaps.size());
    for (const auto& s : snaps) {
        ui::LiveScenarioItem item{};
        item.id = s.id;
        item.title = s.title;
        item.description = s.description;
        item.tags = s.tags;
        item.scriptPath = s.scriptPath;
        item.entryFile = !s.entryFile.empty()
            ? s.entryFile
            : (!std::filesystem::path(s.scriptPath).filename().empty()
                   ? std::filesystem::path(s.scriptPath).filename().string()
                   : std::string("main.py"));
        item.projectFiles = s.files;
        if (item.projectFiles.empty()) {
            item.projectFiles.push_back(item.entryFile);
        }
        item.activeFile = item.entryFile;
        (void)readTextFileUtf8(std::filesystem::path(s.scriptPath), item.pythonCode);
        item.fileContents[item.entryFile] = item.pythonCode;
        for (const auto& tag : s.tags) {
            const std::string low = toLowerAsciiSimple(tag);
            if (low == "mcp" || low == "ai-mcp" || low.find("mcp") != std::string::npos) {
                item.sourceLabel = "MCP";
                break;
            }
        }
        if (item.sourceLabel.empty() && !item.pythonCode.empty()) {
            const std::string lowSrc = toLowerAsciiSimple(item.pythonCode);
            if (lowSrc.find("\"source\": \"mcp\"") != std::string::npos ||
                lowSrc.find("\"source\":\"mcp\"") != std::string::npos ||
                lowSrc.find("'source': 'mcp'") != std::string::npos ||
                lowSrc.find("'source':'mcp'") != std::string::npos) {
                item.sourceLabel = "MCP";
            }
        }
        item.originLatDeg = s.originLatDeg;
        item.originLonDeg = s.originLonDeg;
        item.localSolarHour = s.localSolarHour;
        item.weather = s.weather;
        item.seaState = s.seaState;
        item.startInTacview = (toLowerAsciiSimple(s.defaultView) == "tacview");
        item.isRunningLive = (liveRunning && !activeLiveScenarioId.empty() && s.id == activeLiveScenarioId);
        item.derivedRuns.reserve(s.derivedRuns.size());
        for (const auto& r : s.derivedRuns) {
            ui::ChildReplayRun cr{};
            cr.runId = r.runId;
            cr.fsrecPath = r.fsrecPath;
            cr.createdAt = r.createdAt;
            cr.seed = r.seed;
            cr.durationS = r.durationS;
            item.derivedRuns.push_back(std::move(cr));
        }
        out.push_back(std::move(item));
    }
    return out;
}

std::string jsonEscapeString(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8u);
    for (char ch : s) {
        switch (ch) {
        case '\\': out += "\\\\"; break;
        case '"':  out += "\\\""; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (static_cast<unsigned char>(ch) < 0x20u) {
                char buf[8];
                std::snprintf(buf, sizeof buf, "\\u%04x", static_cast<unsigned int>(static_cast<unsigned char>(ch)));
                out += buf;
            } else {
                out.push_back(ch);
            }
            break;
        }
    }
    return out;
}

bool resolvePythonLiveScenarioSpec(const std::string& spec,
                                   const std::filesystem::path& scenariosDir,
                                   std::string& outScenarioId,
                                   std::filesystem::path& outScriptPath) {
    outScenarioId.clear();
    outScriptPath.clear();
    if (spec.empty()) return false;
    std::error_code ec;
    const std::filesystem::path raw(spec);
    if (raw.extension() == ".py" && std::filesystem::is_regular_file(raw, ec)) {
        outScriptPath = std::filesystem::weakly_canonical(raw, ec);
        outScenarioId = outScriptPath.parent_path().filename().string();
        return app::ViewerControlServer::isValidScenarioId(outScenarioId);
    }
    if (std::filesystem::is_directory(raw, ec)) {
        const std::filesystem::path entry = app::ViewerControlServer::resolveEntryScript(raw);
        if (!entry.empty() && std::filesystem::is_regular_file(entry, ec)) {
            outScriptPath = std::filesystem::weakly_canonical(entry, ec);
            outScenarioId = outScriptPath.parent_path().filename().string();
            return app::ViewerControlServer::isValidScenarioId(outScenarioId);
        }
    }
    if (app::ViewerControlServer::isValidScenarioId(spec) && !scenariosDir.empty()) {
        const std::filesystem::path candidate = app::ViewerControlServer::resolveEntryScript(scenariosDir / spec);
        if (!candidate.empty() && std::filesystem::is_regular_file(candidate, ec)) {
            outScenarioId = spec;
            outScriptPath = std::filesystem::weakly_canonical(candidate, ec);
            return true;
        }
    }
    return false;
}

bool loadReplaySourceAndMetadata(const std::filesystem::path& fsrecPath,
                                 const std::string& wdiagPath,
                                 std::unique_ptr<app::ReplaySessionSource>& outSession,
                                 app::ReplayEntry& outEntry,
                                 std::vector<ui::DebriefChapter>& outChapters,
                                 std::string& outError) {
    outError.clear();
    if (fsrecPath.empty()) {
        outError = "empty replay file path";
        return false;
    }
    auto replaySrc = app::ReplaySessionSource::load(fsrecPath.string(), wdiagPath, outError);
    if (!replaySrc) {
        if (outError.empty()) outError = "failed to load replay: " + fsrecPath.string();
        return false;
    }
    if (replaySrc->empty()) {
        outError = "replay recording contains no frames: " + fsrecPath.string();
        return false;
    }
    if (!app::ScenarioLoader::resolveReplayEntry(fsrecPath, outEntry)) {
        outEntry = app::ReplayEntry{};
        outEntry.fsrecPath = fsrecPath;
        outEntry.id = fsrecPath.stem().string();
        outEntry.titleZh = outEntry.id;
        outEntry.defaultLocalSolarHour = 14.2;
        outEntry.defaultWeather = "few";
    }
    outChapters = buildDebriefChaptersForReplay(fsrecPath, outEntry);
    outSession = std::move(replaySrc);
    return true;
}

template <typename T>
std::uintptr_t imTextureIdToUintptr(T id) noexcept {
    if constexpr (std::is_pointer_v<T>) {
        return reinterpret_cast<std::uintptr_t>(id);
    } else {
        return static_cast<std::uintptr_t>(id);
    }
}

struct DecodedThumbnail {
    std::string stem;
    vsg::ref_ptr<vsg::ubvec4Array2D> pixels;
};

struct DecodedThumbnailBatch {
    std::filesystem::path resolvedDir;
    std::vector<DecodedThumbnail> items;
};

DecodedThumbnailBatch decodeScenarioGalleryThumbnailsCpu(const std::filesystem::path& repoRoot,
                                                         const std::filesystem::path& viewerBinDir,
                                                         const std::filesystem::path& assetsDir) {
    DecodedThumbnailBatch out;
    std::vector<std::filesystem::path> candidates;
    if (!repoRoot.empty()) candidates.push_back(repoRoot / "assets" / "ui" / "thumbs");
    if (!viewerBinDir.empty()) {
        candidates.push_back((viewerBinDir / ".." / "share" / "flightsim" / "ui" / "thumbs").lexically_normal());
    }
    if (!assetsDir.empty()) candidates.push_back(assetsDir / "ui" / "thumbs");

    std::vector<std::filesystem::path> pngFiles;
    for (const auto& dir : candidates) {
        std::error_code ec;
        if (dir.empty() || !std::filesystem::is_directory(dir, ec) || ec) continue;
        std::vector<std::filesystem::path> found;
        for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
            if (ec) break;
            std::error_code regEc;
            if (!entry.is_regular_file(regEc) || regEc) continue;
            if (toLowerAsciiSimple(entry.path().extension().string()) == ".png") {
                found.push_back(entry.path());
            }
        }
        if (!found.empty()) {
            out.resolvedDir = dir;
            pngFiles = std::move(found);
            break;
        }
    }
    if (pngFiles.empty()) return out;
    std::sort(pngFiles.begin(), pngFiles.end());

    out.items.reserve(pngFiles.size());
    for (const auto& pngPath : pngFiles) {
        std::vector<std::uint8_t> rgba;
        std::uint32_t w = 0u, h = 0u;
        if (!io::readRgbaPng(pngPath, rgba, w, h) || w == 0u || h == 0u ||
            rgba.size() < static_cast<std::size_t>(w) * h * 4u) {
            LOG_WARN("app") << "scenario thumbnail decode failed: " << pngPath.string();
            continue;
        }
        vsg::Data::Properties props{VK_FORMAT_R8G8B8A8_SRGB};
        props.origin = vsg::TOP_LEFT;
        auto pixels = vsg::ubvec4Array2D::create(w, h, props);
        auto* dst = pixels->data();
        const std::size_t pxCount = static_cast<std::size_t>(w) * h;
        for (std::size_t i = 0u; i < pxCount; ++i) {
            dst[i] = vsg::ubvec4(rgba[i * 4u], rgba[i * 4u + 1u], rgba[i * 4u + 2u], rgba[i * 4u + 3u]);
        }
        out.items.push_back(DecodedThumbnail{pngPath.stem().string(), std::move(pixels)});
    }
    return out;
}

void uploadScenarioGalleryThumbnails(render::Viewer& viewer,
                                     ui::ScenarioHubGui& scenarioHub,
                                     DecodedThumbnailBatch batch,
                                     std::vector<vsg::ref_ptr<vsgImGui::Texture>>& texturesOut) {
    if (batch.items.empty()) {
        scenarioHub.setScenarioThumbnails({}, 0u);
        LOG_INFO("app") << "scenario gallery thumbnails: none found (using atmospheric gradient fallback)";
        return;
    }
    if (!viewer.window()) {
        scenarioHub.setScenarioThumbnails({}, 0u);
        return;
    }

    auto sampler = vsg::Sampler::create();
    sampler->magFilter = VK_FILTER_LINEAR;
    sampler->minFilter = VK_FILTER_LINEAR;
    sampler->mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sampler->addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler->addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler->addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;

    auto compileBatch = vsg::Group::create();
    std::vector<std::pair<std::string, vsg::ref_ptr<vsgImGui::Texture>>> pending;
    pending.reserve(batch.items.size());
    for (auto& item : batch.items) {
        auto tex = vsgImGui::Texture::create(item.pixels, sampler);
        compileBatch->addChild(tex);
        pending.emplace_back(std::move(item.stem), std::move(tex));
    }

    if (!viewer.compile(compileBatch)) {
        LOG_WARN("app") << "scenario thumbnail batch GPU compile failed";
        scenarioHub.setScenarioThumbnails({}, 0u);
        return;
    }

    const std::uint32_t deviceID = viewer.window()->getOrCreateDevice()->deviceID;
    std::unordered_map<std::string, std::uintptr_t> thumbMap;
    std::uintptr_t emptyEarthTexId = 0u;
    texturesOut.reserve(texturesOut.size() + pending.size());
    for (auto& [stem, tex] : pending) {
        const std::uintptr_t texId = imTextureIdToUintptr(tex->id(deviceID));
        if (texId == 0u) continue;
        if (stem == "empty_earth") emptyEarthTexId = texId;
        thumbMap[stem] = texId;
        texturesOut.push_back(std::move(tex));
    }

    scenarioHub.setScenarioThumbnails(std::move(thumbMap), emptyEarthTexId);
    LOG_INFO("app") << "loaded " << texturesOut.size() << " scenario gallery thumbnail(s) from "
                    << batch.resolvedDir.string()
                    << (emptyEarthTexId != 0u ? " (with empty_earth fallback)" : "");
}

struct PendingChapterCamera {
    bool active = false;
    int followSlot = -1;
    double distM = 0.0;
    double azDeg = 148.0;
    double elDeg = 14.0;
};

} // namespace

int main(int argc, char** argv) {
    platform::installCrashHandler();
    // Standalone packages bundle MSYS2/OpenSSL CA certificates at <pkg>/config/ca-bundle.crt so
    // online HTTPS map tiles (vsgXchange::curl) verify cleanly on clean Windows hosts.
    {
        std::error_code caEc;
        const auto exeDir = platform::executableDir();
        const auto caPath = exeDir.empty() ? std::filesystem::path{} : (exeDir.parent_path() / "config" / "ca-bundle.crt");
        if (!caPath.empty() && std::filesystem::is_regular_file(caPath, caEc)) {
            const std::string caStr = caPath.string();
#ifdef _WIN32
            if (!std::getenv("CURL_CA_BUNDLE")) _putenv_s("CURL_CA_BUNDLE", caStr.c_str());
            if (!std::getenv("SSL_CERT_FILE")) _putenv_s("SSL_CERT_FILE", caStr.c_str());
#else
            setenv("CURL_CA_BUNDLE", caStr.c_str(), 0);
            setenv("SSL_CERT_FILE", caStr.c_str(), 0);
#endif
        }
    }
    if (!platform::attachParentConsole()) {
        const auto logPath = platform::logsDir() / "viewer.log";
        FILE* f = nullptr;
        if (freopen_s(&f, logPath.string().c_str(), "w", stderr) == 0) {
            freopen_s(&f, logPath.string().c_str(), "a", stdout);
        }
    }

    ViewerOptions opt;
    const auto cfgPath = configPath(argc, argv);
    if (!cfgPath.empty() && applyConfig(opt, cfgPath)) {
        LOG_INFO("app") << "settings: " << cfgPath.string();
    }
    if (!parse(argc, argv, opt)) {
        usage(argv[0]);
        return 2;
    }
    if (opt.help) {
        if (opt.helpAll) usageAll(argv[0]);
        else usage(argv[0]);
        return 0;
    }
    if (opt.list) {
        const auto worlds = ipc::WorldRegistry::list();
        if (worlds.empty()) std::printf("no published worlds\n");
        for (const auto& w : worlds) {
            std::printf("%-32s pid %llu\n", w.name.c_str(), static_cast<unsigned long long>(w.pid));
        }
        return 0;
    }

    // Present the aerospace brand splash screen IMMEDIATELY (< 25 ms from launch) in interactive modes
    // while Vulkan, Earth/Ocean maps, shaders, and scenarios initialize on the main thread.
    const auto bootStartTp = std::chrono::steady_clock::now();
#ifdef _WIN32
    ScopedWinRealtimeScheduling winRealtimeGuard;
#endif
    auto bootMs = [&]() {
        return static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - bootStartTp).count());
    };
    const bool showStartupSplash =
        opt.screenshot.empty() && opt.strikeEvidence.empty() && !opt.probe && !(opt.stats > 0.0);
    app::StartupSplash startupSplash;
    if (showStartupSplash) {
        platform::enableHighDpiAwareness();
        std::string splashVer = std::string("v") + FSIM_VERSION_STRING;
        {
            const auto exeDir = platform::executableDir();
            const std::filesystem::path verFiles[2] = {
                exeDir.empty() ? std::filesystem::path{} : (exeDir.parent_path() / "config" / "version.json"),
                exeDir.empty() ? std::filesystem::path{} : (exeDir.parent_path() / "config" / "release_manifest.json"),
            };
            for (const auto& vf : verFiles) {
                std::string manText;
                if (!vf.empty() && readTextFileUtf8(vf, manText)) {
                    try {
                        const core::Json doc = core::Json::parse(manText, vf.string());
                        const std::string v = doc.string("version", "");
                        if (!v.empty()) {
                            splashVer = (v[0] == 'v' || v[0] == 'V') ? v : ("v" + v);
                            break;
                        }
                    } catch (...) {
                    }
                }
            }
        }
        startupSplash.start(splashVer, 1.5);
        startupSplash.setProgress(0.12f, "正在初始化 Vulkan 图形管线与窗口...");
        LOG_INFO("boot") << "splash started at +" << bootMs() << " ms (" << splashVer << ")";
    }

    std::optional<app::StrikeCapture> strikeCapture;
    bool strikeFailed = false;
    if (!opt.strikeEvidence.empty()) {
        try {
            if (opt.demo || !opt.replayPath.empty() || opt.worldName.empty() || opt.screenshot.empty() || !opt.window.fullscreen) {
                throw std::runtime_error("--strike-capture requires --world, --fullscreen and --screenshot, using a live native world");
            }
            std::ifstream input(opt.strikeEvidence, std::ios::binary);
            if (!input) throw std::runtime_error("cannot read native strike evidence: " + opt.strikeEvidence);
            const std::string text{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
            const auto evidence = core::Json::parse(text, opt.strikeEvidence);
            if (evidence.string("name", "") != opt.worldName) {
                throw std::runtime_error("native strike evidence belongs to a different world");
            }
            strikeCapture.emplace(evidence);
            const auto& plan = strikeCapture->plan();
            if (plan.carrierSlot >= opt.capacity || plan.weaponSlot >= opt.capacity || plan.targetSlot >= opt.capacity) {
                throw std::runtime_error("strike subjects exceed viewer capacity");
            }
            opt.interpolate = false;
            opt.cameraMode = 0;
        } catch (const std::exception& error) {
            LOG_ERROR("strike") << error.what();
            return 2;
        }
    }

    // --- Zero-CLI Product Startup & Embedded MCP / Live Python Scenario Roots ---
    const bool zeroArgStartup = (argc == 1);
    std::filesystem::path resolvedScenariosDir = app::ScenarioLoader::findScenariosDir(opt.scenariosDir);
    const std::filesystem::path repoRoot = app::LivePythonRunner::resolveRepoRoot(resolvedScenariosDir);
    if (resolvedScenariosDir.empty() && !repoRoot.empty()) {
        resolvedScenariosDir = repoRoot / "scenarios";
    }
    const std::filesystem::path pythonExe = app::LivePythonRunner::resolvePythonExecutable();
    const std::filesystem::path buildPythonDir = app::LivePythonRunner::resolveBuildPythonDir(repoRoot);
    const std::filesystem::path runnerScript = app::LivePythonRunner::resolveRunnerScript(repoRoot);
    const std::filesystem::path viewerBinDir = platform::executableDir();
    const std::filesystem::path installRoot = viewerBinDir.empty() ? repoRoot : viewerBinDir.parent_path();
    const std::filesystem::path aircraftDir = repoRoot / "aircraft";
    const std::filesystem::path assetsDir = repoRoot / "assets";

    // Initialize native OTA HotUpdater & complete DiagnosticUploader (log tee + stutter profiler).
    const bool interactiveProductMode = zeroArgStartup ||
        (!opt.probe && !(opt.stats > 0.0) && opt.screenshot.empty() && opt.strikeEvidence.empty());
    app::HotUpdater hotUpdater;
    {
        app::HotUpdaterConfig uCfg{};
        uCfg.installRoot = installRoot;
        uCfg.pythonExecutable = pythonExe;
        uCfg.manifestUrl = opt.updateManifestUrl;
        uCfg.compiledVersion = FSIM_VERSION_STRING;
        uCfg.autoCheck = opt.updateAutoCheck;
        hotUpdater.configure(uCfg);
    }
    const std::filesystem::path resolvedMapsDir = opt.tileCache.empty() ? platform::mapsDir() : opt.tileCache;
    app::OfflineMapsManager offlineMaps;
    {
        app::OfflineMapsConfig mCfg{};
        mCfg.mapsDir = resolvedMapsDir;
        mCfg.pythonExecutable = pythonExe;
        mCfg.manifestUrl = opt.updateManifestUrl;
        mCfg.autoCheck = opt.updateAutoCheck;
        offlineMaps.configure(mCfg);
    }
    app::DiagnosticUploader diagUploader;
    {
        app::DiagnosticConfig dCfg{};
        dCfg.installRoot = installRoot;
        dCfg.logsDir = platform::logsDir();
        dCfg.crashDir = platform::crashDumpDir();
        dCfg.pythonExecutable = pythonExe;
        dCfg.uploadUrl = opt.diagUploadUrl;
        dCfg.uploadToken = opt.diagUploadToken;
        dCfg.autoUpload = opt.diagAutoUpload;
        diagUploader.initialize(dCfg);
    }
    if (interactiveProductMode) {
        if (opt.updateAutoCheck) {
            hotUpdater.checkForUpdatesAsync(true);
            offlineMaps.checkPackAsync(true);
        }
        diagUploader.checkPreviousCrashAsync();
    }

    // Start built-in local HTTP + MCP control server (127.0.0.1:19540/mcp) for interactive Viewer sessions.
    app::ViewerControlServer mcpServer;
    const bool enableMcpServer = zeroArgStartup ||
        (!opt.probe && !(opt.stats > 0.0) && opt.screenshot.empty() && opt.strikeEvidence.empty());
    if (enableMcpServer) {
        app::ViewerControlConfig mcpCfg{};
        mcpCfg.bindAddress = "127.0.0.1";
        mcpCfg.port = app::ViewerControlServer::kDefaultPort;
        mcpCfg.useEnvPortOverride = true;
        mcpCfg.repoRoot = repoRoot;
        mcpCfg.scenariosDir = resolvedScenariosDir;
        mcpCfg.aircraftDir = aircraftDir;
        mcpCfg.assetsDir = assetsDir;
        mcpCfg.pythonExecutable = pythonExe.string();
        std::string mcpErr;
        if (mcpServer.start(mcpCfg, &mcpErr)) {
            LOG_INFO("app") << "embedded MCP server online: " << mcpServer.endpointUrl();
        } else {
            LOG_WARN("app") << "embedded MCP server unavailable: " << mcpErr;
        }
    }

    std::string initialPythonScenarioId;
    std::filesystem::path initialPythonScriptPath;
    if (zeroArgStartup) {
        // Zero-arg startup opens the Plan-2 single-window docked desktop shell directly on the
        // [场景列表] product entry tab with embedded MCP online and whole-Earth orbital camera ready,
        // without pre-spawning a heavy scenario subprocess before the user or MCP selects/creates one.
        opt.openScenarioHub = false;
        opt.renderResolution = static_cast<int>(ui::RenderResolutionPreset::Res4K);
        opt.renderResolutionSet = true;
        LOG_INFO("app") << "zero-CLI startup: Plan-2 desktop shell on [场景列表] (scenarios dir: '"
                        << resolvedScenariosDir.string() << "', MCP " << mcpServer.endpointUrl() << ")";
    } else if (!opt.scenarioSpec.empty()) {
        std::string pyId;
        std::filesystem::path pyPath;
        if (resolvePythonLiveScenarioSpec(opt.scenarioSpec, resolvedScenariosDir, pyId, pyPath)) {
            initialPythonScenarioId = std::move(pyId);
            initialPythonScriptPath = std::move(pyPath);
        }
    }

    // --- Window & Offline Map Root ---------------------------------------------------
    render::Viewer viewer;
    opt.window.title = zeroArgStartup ? "Super-DDCCSS"
                      : opt.demo ? ("flightsim - demo " + opt.aircraft)
                      : !opt.replayPath.empty() ? ("flightsim - replay " + opt.replayPath)
                      : !initialPythonScenarioId.empty() ? ("flightsim - live " + initialPythonScenarioId)
                      : !opt.scenarioSpec.empty() ? ("flightsim - scenario " + opt.scenarioSpec)
                                                  : "flightsim - waiting for a training application";
    if (opt.earth.elevationUrl.empty()) opt.earth.elevationUrl = world::kAwsTerrariumUrl;
    opt.window.headlight = false;
    if (opt.tileCache.empty()) opt.tileCache = platform::mapsDir();
    opt.window.tileCacheDir = opt.tileCache;
    if (opt.offline) {
        if (!std::filesystem::is_directory(opt.tileCache)) {
            LOG_ERROR("app") << "no map set at " << opt.tileCache.string() << ": run fetch-maps.cmd, or give --tile-cache";
            return 1;
        }
        opt.earth.offlineRoot = opt.tileCache;
        LOG_INFO("app") << "offline: tiles read from " << opt.tileCache.string() << ", nothing is fetched";
    } else {
        std::error_code mkEc;
        std::filesystem::create_directories(opt.tileCache, mkEc);
#ifdef _WIN32
        _putenv_s("FSIM_TERRAIN_ONLINE", "1");
#else
        setenv("FSIM_TERRAIN_ONLINE", "1", 1);
#endif
        LOG_INFO("app") << "online: streaming imagery and elevation tiles (cache: " << opt.tileCache.string() << ")";
    }
    if (!viewer.create(opt.window)) return 1;
    if (showStartupSplash) {
        LOG_INFO("boot") << "viewer.create done at +" << bootMs() << " ms";
        startupSplash.setProgress(0.32f, "正在并行加载全球海洋测深与气象云图...");
    }
    std::string gpuDeviceName;
    if (viewer.window() && viewer.window()->getOrCreatePhysicalDevice()) {
        gpuDeviceName = viewer.window()->getOrCreatePhysicalDevice()->getProperties().deviceName;
    }

    io::AssetResolver assets;
    for (auto it = opt.assetDirs.rbegin(); it != opt.assetDirs.rend(); ++it) assets.addSearchPath(*it);
    auto ellipsoid = vsg::EllipsoidModel::create();

    std::shared_ptr<io::TerrainTiles> terrain;
    if (!opt.earth.elevationUrl.empty() && opt.earth.elevationEncoding == world::ElevationEncoding::Terrarium) {
        io::TerrainTiles::Options to;
        to.urlTemplate = opt.earth.elevationUrl;
        to.zoom = opt.terrainZoom;
        to.cacheDir = opt.tileCache;
        to.offline = opt.offline;
        terrain = std::make_shared<io::TerrainTiles>(to);
    }

    // --- Session Strategy (Live Python Scenario / LiveMirror / Replay / Demo) --------
    app::LivePythonRunner liveRunner;
    app::ScenarioLoader scenarioLoader;
    app::ScenarioLaunchConfig scenarioLaunchCfg;
    scenarioLaunchCfg.capacity = opt.capacity;
    scenarioLaunchCfg.jsbsimRoot = opt.jsbsimRoot;
    scenarioLaunchCfg.assetDirs = opt.assetDirs;
    scenarioLaunchCfg.elevationUrl = opt.earth.elevationUrl;
    scenarioLaunchCfg.terrainZoom = opt.terrainZoom;
    scenarioLaunchCfg.tileCache = opt.tileCache;
    scenarioLaunchCfg.offline = opt.offline;
    scenarioLaunchCfg.hasTerrain = (terrain != nullptr);
    scenarioLaunchCfg.scenariosDir = resolvedScenariosDir;

    std::string sessionError;
    std::string initialScenarioId;
    std::string initialScenarioTitle;
    std::string initialScenarioStatus;
    std::string initialScenarioWeather;
    std::filesystem::path initialScenarioPath;
    std::optional<int> scenarioRecommendedViewMode;
    double activeOriginLonDeg = opt.longitudeDeg;
    bool hasActiveOriginLon = false;
    std::string activeDefaultWeather = opt.clouds;
    int activeSeaState = 3;
    std::vector<ui::DebriefChapter> initialReplayChapters;
    ui::MonitorGui::ExecutionContext activeExecCtx{};
    std::string activeParentScenarioId;
    std::string activeChildFsrecPath;
    std::unique_ptr<app::IViewerSessionSource> session;
    if (!initialPythonScenarioId.empty()) {
        std::string pySource;
        app::LiveScenarioSnapshot pyMeta{};
        pyMeta.id = initialPythonScenarioId;
        pyMeta.title = initialPythonScenarioId;
        pyMeta.scriptPath = initialPythonScriptPath.string();
        if (readTextFileUtf8(initialPythonScriptPath, pySource)) {
            app::ViewerControlServer::parseScenarioMetaFromSource(pySource, initialPythonScenarioId, pyMeta);
        }

        app::LivePythonLaunchConfig launchCfg{};
        launchCfg.scenarioId = initialPythonScenarioId;
        launchCfg.scriptPath = initialPythonScriptPath;
        launchCfg.scenariosDir = resolvedScenariosDir;
        launchCfg.repoRoot = repoRoot;
        launchCfg.pythonExecutable = pythonExe;
        launchCfg.runnerScript = runnerScript;
        launchCfg.buildPythonDir = buildPythonDir;
        launchCfg.binDir = viewerBinDir;
        launchCfg.seed = -1;
        launchCfg.recordDerivedReplay = false;

        std::string launchErr;
        if (liveRunner.start(launchCfg, launchErr)) {
            session = std::make_unique<app::LiveMirrorSessionSource>(
                opt.capacity, liveRunner.ipcName(), "实时计算: " + pyMeta.title);
            initialScenarioId = pyMeta.id;
            initialScenarioTitle = pyMeta.title;
            initialScenarioStatus = "实时 1x Python 物理推演中 (Seed: " + std::to_string(liveRunner.seed()) + ")";
            initialScenarioWeather = !pyMeta.weather.empty() ? pyMeta.weather : "few";
            activeDefaultWeather = initialScenarioWeather;
            activeSeaState = std::clamp(pyMeta.seaState, 0, 6);
            scenarioRecommendedViewMode = (toLowerAsciiSimple(pyMeta.defaultView) == "tacview")
                ? static_cast<int>(ui::ViewMode::Tacview)
                : static_cast<int>(ui::ViewMode::Realistic);
            opt.latitudeDeg = pyMeta.originLatDeg;
            opt.longitudeDeg = pyMeta.originLonDeg;
            activeOriginLonDeg = pyMeta.originLonDeg;
            hasActiveOriginLon = true;
            if (!opt.sunLocalSet && opt.sunUtcHours < 0.0) {
                opt.sunLocalHours = pyMeta.localSolarHour;
                opt.sunLocalSet = true;
            }
            activeParentScenarioId = pyMeta.id;
            activeExecCtx.isDerivedReplay = false;
            activeExecCtx.scenarioId = pyMeta.id;
            activeExecCtx.scenarioTitle = pyMeta.title;
            activeExecCtx.childRunId.clear();
            activeExecCtx.seed = liveRunner.seed();
            activeExecCtx.hasSeed = true;
            activeExecCtx.isRecordingDerived = false;
        } else {
            LOG_ERROR("app") << "failed to start initial live Python scenario '" << initialPythonScenarioId
                             << "': " << launchErr;
            session = std::make_unique<app::LiveMirrorSessionSource>(opt.capacity, "", "实时场景工作台");
            initialScenarioStatus = "实时启动失败：" + launchErr;
        }
    } else if (!opt.scenarioSpec.empty()) {
        app::ScenarioMetadata meta;
        if (!app::ScenarioLoader::resolveScenarioMetadata(opt.scenarioSpec, scenarioLaunchCfg.scenariosDir, meta, sessionError)) {
            LOG_ERROR("app") << sessionError;
            return 1;
        }
        ui::ScenarioLaunchRequest req;
        req.scenarioId = meta.id;
        req.filePath = meta.filePath;
        req.viewMode = (meta.recommendedViewMode == "tacview")
            ? static_cast<int>(ui::ViewMode::Tacview)
            : static_cast<int>(ui::ViewMode::Realistic);
        ui::ScenarioCard card;
        session = scenarioLoader.launch(req, scenarioLaunchCfg, card, initialScenarioStatus, sessionError);
        if (!session) {
            LOG_ERROR("app") << sessionError;
            return 1;
        }
        initialScenarioId = meta.id;
        initialScenarioTitle = meta.titleZh.empty() ? meta.id : meta.titleZh;
        initialScenarioWeather = !meta.weatherPreset.empty() ? meta.weatherPreset : "few";
        activeDefaultWeather = initialScenarioWeather;
        activeSeaState = std::clamp(meta.defaultSeaState, 0, 6);
        initialScenarioPath = meta.filePath;
        scenarioRecommendedViewMode = req.viewMode;
        opt.latitudeDeg = meta.originLatDeg;
        opt.longitudeDeg = meta.originLonDeg;
        activeOriginLonDeg = meta.originLonDeg;
        hasActiveOriginLon = true;
        if (!opt.sunLocalSet && opt.sunUtcHours < 0.0) {
            opt.sunLocalHours = meta.defaultLocalSolarHour;
            opt.sunLocalSet = true;
        }
        activeParentScenarioId = meta.id;
        activeExecCtx.isDerivedReplay = false;
        activeExecCtx.scenarioId = meta.id;
        activeExecCtx.scenarioTitle = initialScenarioTitle;
    } else if (!opt.replayPath.empty() && !opt.demo) {
        std::unique_ptr<app::ReplaySessionSource> replaySrc;
        app::ReplayEntry replayEntry;
        if (!loadReplaySourceAndMetadata(opt.replayPath, opt.weaponDiagnosticsReplayPath,
                                         replaySrc, replayEntry, initialReplayChapters, sessionError)) {
            LOG_ERROR("app") << sessionError;
            return 1;
        }
        session = std::move(replaySrc);
        opt.latitudeDeg = replayEntry.originLatDeg;
        opt.longitudeDeg = replayEntry.originLonDeg;
        activeOriginLonDeg = replayEntry.originLonDeg;
        hasActiveOriginLon = true;
        if (!opt.sunLocalSet && opt.sunUtcHours < 0.0) {
            opt.sunLocalHours = replayEntry.defaultLocalSolarHour;
            opt.sunLocalSet = true;
        }
        if (!opt.cloudsSet && !replayEntry.defaultWeather.empty()) {
            activeDefaultWeather = replayEntry.defaultWeather;
        }
        activeChildFsrecPath = opt.replayPath;
        activeExecCtx.isDerivedReplay = true;
        activeExecCtx.scenarioTitle = replayEntry.titleZh;
        activeExecCtx.childRunId = std::filesystem::path(opt.replayPath).stem().string();
    } else if (zeroArgStartup) {
        session = std::make_unique<app::LiveMirrorSessionSource>(opt.capacity, "__plan2_idle__", "实时场景工作台");
    } else {
        session = createSessionSource(opt, terrain != nullptr, sessionError);
        if (!session) {
            if (!sessionError.empty()) LOG_ERROR("app") << sessionError;
            return 1;
        }
    }
    const std::size_t slots = std::max<std::size_t>(opt.capacity, session->capacity());
    bool isReplay = session->mode() == app::SessionMode::Replay;
    bool isDemo = session->mode() == app::SessionMode::Demo;

    // --- Scene Graph -----------------------------------------------------------------
    auto scene = vsg::Group::create();
    const auto addBackdrop = [&](vsg::ref_ptr<vsg::Node> node) {
        auto visible = vsg::Switch::create();
        visible->addChild(vsg::MASK_ALL & ~vsg::Mask(1), node);
        scene->addChild(visible);
    };

    int day = 172;
    double hours = 12.0;
    world::currentUtc(day, hours);
    if (opt.sunUtcHours >= 0.0) {
        hours = opt.sunUtcHours;
    } else if (opt.sunLocalHours >= 0.0) {
        hours = app::ScenarioLoader::localSolarToUtcHours(opt.sunLocalHours, activeOriginLonDeg);
    }
    // Decode the two large global PNGs (10800x5400 sea bathymetry & 8192x4096 cloud cover) in parallel
    // while SkyDome, Earth, Atmosphere, RunwayVisuals and CarrierVisuals initialize on the main thread.
    const auto seaMapPath = opt.tileCache / "ocean" / "gebco-ocean-2arcmin.png";
    const auto earthCloudsPath = opt.tileCache / "clouds" / "earth-clouds-8192.png";
    auto seaMapFuture = std::async(std::launch::async, [seaMapPath]() -> vsg::ref_ptr<vsg::Data> {
        std::vector<std::uint8_t> pixels;
        std::uint32_t w = 0, h = 0;
        if (!io::readRgbaPng(seaMapPath, pixels, w, h)) return {};
        auto map = vsg::ubvec2Array2D::create(w, h, vsg::Data::Properties{VK_FORMAT_R8G8_UNORM});
        auto* texels = map->data();
        for (std::size_t i = 0, n = std::size_t{w} * h; i < n; ++i) {
            texels[i] = vsg::ubvec2(pixels[i * 4], pixels[i * 4 + 3]);
        }
        return map;
    });
    auto earthCloudsFuture = std::async(std::launch::async, [earthCloudsPath]() -> vsg::ref_ptr<vsg::Data> {
        std::vector<std::uint8_t> pixels;
        std::uint32_t w = 0, h = 0;
        if (!io::readGreyPng(earthCloudsPath, pixels, w, h)) return {};
        auto map = vsg::ubyteArray2D::create(w, h, vsg::Data::Properties{VK_FORMAT_R8_UNORM});
        std::copy(pixels.begin(), pixels.end(), map->data());
        return map;
    });
    auto thumbsFuture = std::async(std::launch::async, [repoRoot, viewerBinDir, assetsDir]() {
        return decodeScenarioGalleryThumbnailsCpu(repoRoot, viewerBinDir, assetsDir);
    });

    vsg::dvec3 sunDir = world::sunDirectionEcef(day, hours);
    world::SkyDome sky(viewer.options(), sunDir);
    addBackdrop(sky.node());
    vsg::ref_ptr<vsg::Node> sunLight = world::createSunLight(day, hours);
    scene->addChild(sunLight);

    std::unique_ptr<world::Atmosphere> atmosphere;
    if (auto earth = world::createEarth(opt.earth, viewer.options(), ellipsoid)) {
        addBackdrop(earth);
        if (auto caps = world::createPolarCaps(ellipsoid, viewer.options())) addBackdrop(caps);
        atmosphere = std::make_unique<world::Atmosphere>(viewer.options(), ellipsoid, sunDir);
    }
    if (!atmosphere) {
        (void)seaMapFuture.get();
        (void)earthCloudsFuture.get();
        LOG_ERROR("app") << "required Earth/atmosphere renderer could not be created";
        return 1;
    }

    const auto cloudFiles = assets.find("clouds");
    if (!cloudFiles) {
        (void)seaMapFuture.get();
        (void)earthCloudsFuture.get();
        LOG_ERROR("app") << "required cloud/effect assets are missing: share/flightsim/clouds";
        return 1;
    }
    const std::filesystem::path shaderDir = *cloudFiles / "shaders";

    world::RunwayVisuals runways(viewer.options(), shaderDir, ellipsoid);
    addBackdrop(runways.node());

    world::CarrierVisuals carrierVisuals(viewer.options());
    app::CarrierPlaybackTrack carrierTrack;
    if (isReplay && !opt.replayPath.empty()) {
        carrierTrack.loadSidecar(opt.replayPath);
    } else if (!initialScenarioPath.empty()) {
        carrierTrack.loadScenarioCarriers(initialScenarioPath);
    }
    std::vector<effects::CarrierState> frameCarriers;
    std::vector<effects::CarrierVisualOverlayState> frameCarrierOverlays;
    std::vector<app::CarrierPlaybackTrack::HookSample> frameCarrierHooks;

    vsg::ref_ptr<vsg::Data> seaMap = seaMapFuture.get();
    if (seaMap) {
        world::setSeaFloorDepth(-25.0f);
        LOG_INFO("app") << "the sea: " << seaMapPath.string() << " (" << seaMap->width() << " x " << seaMap->height() << ")";
    } else {
        (void)earthCloudsFuture.get();
        LOG_ERROR("app") << "required sea map missing or invalid: " << seaMapPath.string()
                         << " (tools/data/ocean_map/make_ocean_map.py)";
        return 1;
    }
    vsg::ref_ptr<vsg::Data> earthClouds = earthCloudsFuture.get();
    if (earthClouds) {
        LOG_INFO("app") << "the Earth's clouds: " << earthCloudsPath.string()
                        << " (" << earthClouds->width() << " x " << earthClouds->height() << ")";
    } else {
        LOG_ERROR("app") << "required Earth cloud map missing or invalid: " << earthCloudsPath.string()
                         << " (tools/data/cloud_map/make_cloud_map.py)";
        return 1;
    }

    world::Clouds clouds(viewer.options(), *cloudFiles, earthClouds, seaMap);
    std::optional<world::Clouds::Weather> ownSky;
    auto applyWeatherPreset = [&](const std::string& preset) {
        if (preset.empty() || preset == "world") {
            ownSky.reset();
            return;
        }
        world::Clouds::Weather w;
        if (preset == "clear") ownSky = w;
        else if (preset == "few") { w.cover = 0.2; w.baseM = 1500.0; ownSky = w; }
        else if (preset == "scattered") { w.cover = 0.4; w.baseM = 1500.0; ownSky = w; }
        else if (preset == "broken") { w.cover = 0.7; w.baseM = 1200.0; ownSky = w; }
        else if (preset == "overcast") { w.cover = 0.95; w.baseM = 900.0; ownSky = w; }
        else if (preset == "rain") { w.cover = 1.0; w.baseM = 600.0; w.precipitation = 0.8; ownSky = w; }
        else if (preset != "off") LOG_WARN("app") << "--clouds " << preset << ": not a sky; the world's weather instead";
        if (ownSky) clouds.setWeather(*ownSky);
    };
    const std::string initialWeather = opt.cloudsSet ? opt.clouds
                                     : !initialScenarioWeather.empty() ? initialScenarioWeather
                                     : activeDefaultWeather;
    applyWeatherPreset(initialWeather);
    if (opt.seaWindMs >= 0.0) clouds.setSeaWind(opt.seaWindMs);
    else if (!initialScenarioPath.empty() || !initialPythonScenarioId.empty()) clouds.setSeaWind(seaWindMsForSeaState(activeSeaState));
    addBackdrop(clouds.under());
    // Carrier drawn immediately after ocean pass (clouds.under()) so alpha-blended Kelvin V-wake,
    // bow spray, steam & IFLOLS composite cleanly over the FFT sea surface.
    addBackdrop(carrierVisuals.node());
    addBackdrop(atmosphere->node());

    world::VehicleVisuals::Settings visualSettings;
    if (opt.modelPath.empty()) {
        if (auto sample = assets.find("models/Cesium_Air.glb")) opt.modelPath = sample->string();
    } else if (opt.modelPath == "none") {
        opt.modelPath.clear();
    }
    visualSettings.modelPath = opt.modelPath;
    world::VehicleVisuals::applyManifest(visualSettings);
    if (opt.modelScaleOverride > 0.0) visualSettings.modelScale = opt.modelScaleOverride;
    auto axis = [](const std::string& a, const vsg::dvec3& fallback) {
        if (a.size() != 2) return fallback;
        const double sgn = a[0] == '-' ? -1.0 : 1.0;
        switch (a[1]) {
        case 'x': return vsg::dvec3(sgn, 0.0, 0.0);
        case 'y': return vsg::dvec3(0.0, sgn, 0.0);
        case 'z': return vsg::dvec3(0.0, 0.0, sgn);
        default: return fallback;
        }
    };
    visualSettings.modelForward = axis(opt.modelForward, visualSettings.modelForward);
    visualSettings.modelUp = axis(opt.modelUp, visualSettings.modelUp);
    for (const auto& dir : assets.searchPaths())
        if (std::filesystem::is_directory(dir / "models")) visualSettings.modelDirs.push_back(dir / "models");
    for (const auto& dir : assets.aircraftDirs()) visualSettings.modelDirs.push_back(dir);

    if (auto pbr = vsg::createPhysicsBasedRenderingShaderSet(viewer.options())) {
        world::addAviationPbrEnvironment(*pbr);
        viewer.options()->shaderSets["pbr"] = pbr;
    }

    world::VehicleVisuals visuals(slots, visualSettings, viewer.options());
    if (showStartupSplash) {
        startupSplash.setProgress(0.56f, "正在构建载具 3-D 模型与物理特效管线...");
    }
    visuals.setCompiler([&viewer](vsg::ref_ptr<vsg::Node> node) { return viewer.compile(node); });
    scene->addChild(visuals.node());

    world::DebrisVisuals debris(viewer.options(), shaderDir);
    addBackdrop(debris.solidNode());
    world::GpuParticles combatParticles(viewer.options(), shaderDir);
    world::TacticalVolumes tacticalVolumes(viewer.options(), shaderDir);
    world::EngineeringOverlay engineeringOverlay(viewer.options(), shaderDir);
    addBackdrop(clouds.over());

    world::Trails trails(slots, 900, 0.25, viewer.options());
    trails.setAttachment(world::Trails::Attachment::CenterOfGravity);
    const auto configureTrailOffset = [&](std::size_t slot) {
        const auto& sh = visuals.shape(slot);
        vsg::dvec3 offset(0.0, 0.0, 0.0);
        if (!sh.jets.empty()) {
            for (const auto& j : sh.jets) offset += j.exit;
            offset /= static_cast<double>(sh.jets.size());
        } else if (sh.valid && std::isfinite(sh.lo.x) && sh.lo.x < 0.0) {
            offset = vsg::dvec3(sh.lo.x, 0.0, 0.0);
        }
        trails.setBodyOffset(slot, offset);
    };
    addBackdrop(trails.node());

    world::TacviewRibbon tacviewRibbon(slots, 900, 0.20, viewer.options());
    addBackdrop(tacviewRibbon.node());

    world::Airflow airflow(slots, viewer.options(), shaderDir, clouds.atmosphere(), viewer.coarseShading());
    if (!airflow.valid()) {
        LOG_ERROR("viewer") << "required contrail/smoke renderer could not be initialized";
        viewer.quiesce();
        return 1;
    }
    addBackdrop(airflow.node());

    auto flow = std::make_unique<world::FlowVolumes>(viewer.options(), shaderDir, clouds.atmosphere(), viewer.coarseShading(),
                                                     viewer.externalMemoryWin32(), viewer.deviceUuid());
    if (!flow->available()) {
        LOG_ERROR("viewer") << "required fire/explosion renderer unavailable (NVIDIA Flow: cmake/Flow.cmake)";
        return 1;
    }
    addBackdrop(flow->node());
    airflow.setFireHandOver(world::FlowVolumes::nearFieldThinning());

    std::map<std::string, std::optional<io::AircraftMetrics>> metricsByType;
    const auto describeAircraft = [&](std::size_t slot, std::string type) {
        if (type.rfind("jsbsim:", 0) == 0) type = type.substr(7);
        auto found = metricsByType.find(type);
        if (found == metricsByType.end()) {
            std::optional<io::AircraftMetrics> m;
            if (const auto root = assets.jsbsimRoot(opt.jsbsimRoot); root && !type.empty()) {
                const auto dir = assets.findAircraft(type, *root);
                m = io::readAircraftMetrics((dir.empty() ? *root / "aircraft" : dir) / type / (type + ".xml"));
            }
            found = metricsByType.emplace(type, m).first;
        }
        const auto& m = found->second;
        airflow.setAircraft(slot, m ? m->wingspanM : 0.0, m ? m->emptyMassKg + m->pointMassKg : 0.0);
        flow->setAircraft(slot, m ? m->wingspanM : 0.0, m ? m->emptyMassKg + m->pointMassKg : 0.0);
        tacviewRibbon.setSlotWingspan(slot, m && m->wingspanM > 0.5 ? m->wingspanM : 14.0);
    };

    world::WingVapour vapour(slots, viewer.options());
    if (!isDemo) {
        for (std::size_t i = 0; i < slots; ++i) {
            visuals.setVisible(i, false);
            trails.setEnabled(i, false);
            tacviewRibbon.setEnabled(i, false);
        }
    }

    // --- UI Controls, Preferences & Overlays -----------------------------------------
    auto controls = std::make_shared<ui::ViewerControls>();
    controls->selectedVehicle.store(opt.follow, std::memory_order_relaxed);

    std::filesystem::path prefsPath = opt.prefsPath;
    if (prefsPath.empty()) {
        if (const char* envPrefs = std::getenv("FSIM_VIEWER_PREFS"); envPrefs && envPrefs[0]) {
            prefsPath = envPrefs;
        } else if (!cfgPath.empty()) {
            prefsPath = cfgPath.parent_path() / "viewer_prefs.json";
        } else {
            prefsPath = platform::executableDir() / ".." / "config" / "viewer_prefs.json";
        }
    }
    const bool persistPrefs = !opt.noPrefs && opt.screenshot.empty() && opt.strikeEvidence.empty() && !opt.probe && !(opt.stats > 0.0);
    ui::ViewerPrefs savedPrefs;
    if (persistPrefs && ui::loadViewerPrefs(prefsPath, savedPrefs)) {
        LOG_INFO("app") << "user prefs: " << prefsPath.string();
        ui::applyViewerPrefs(savedPrefs, *controls);
    } else {
        savedPrefs.cameraMode = opt.cameraMode;
        savedPrefs.tacticalOverlayMask = opt.tacticalOverlayMask;
        savedPrefs.clearCloudsAboveEntities = opt.clearCloudsAboveEntities;
        savedPrefs.workspacePreset = opt.workspacePreset;
        savedPrefs.panelScale = opt.panelScale;
        savedPrefs.solarLocalHours = opt.sunLocalHours;
        ui::applyViewerPrefs(savedPrefs, *controls);
    }
    if (opt.cameraModeSet) controls->cameraMode.store(opt.cameraMode, std::memory_order_relaxed);
    if (opt.tacticalOverlayMaskSet) controls->tacticalOverlayMask.store(opt.tacticalOverlayMask, std::memory_order_relaxed);
    if (opt.clearCloudsSet) controls->clearCloudsAboveEntities.store(opt.clearCloudsAboveEntities, std::memory_order_relaxed);
    if (opt.workspacePresetSet) controls->workspacePreset.store(opt.workspacePreset, std::memory_order_relaxed);
    if (opt.fogOfWarModeSet) controls->fogOfWarMode.store(opt.fogOfWarMode, std::memory_order_relaxed);
    if (opt.engineeringOverlayMaskSet) controls->engineeringOverlayMask.store(opt.engineeringOverlayMask, std::memory_order_relaxed);
    if (isReplay && opt.replaySpeedSet) controls->replaySpeed.store(opt.replaySpeed, std::memory_order_relaxed);
    if (opt.panelScaleSet) controls->panelScale.store(opt.panelScale, std::memory_order_relaxed);
    if (opt.renderResolutionSet) controls->renderResolution.store(opt.renderResolution, std::memory_order_relaxed);
    if (opt.viewModeSet) {
        controls->viewMode.store(opt.viewMode, std::memory_order_relaxed);
    } else if (scenarioRecommendedViewMode) {
        controls->viewMode.store(*scenarioRecommendedViewMode, std::memory_order_relaxed);
    }
    if (opt.sunUtcHours >= 0.0) controls->solarLocalHours.store(-2.0, std::memory_order_relaxed);
    else if (opt.sunLocalSet) controls->solarLocalHours.store(opt.sunLocalHours, std::memory_order_relaxed);
    controls->weatherPreset.store(ui::weatherPresetFromCode(initialWeather), std::memory_order_relaxed);
    controls->seaState.store(std::clamp(activeSeaState, 0, 6), std::memory_order_relaxed);
    if (zeroArgStartup) {
        controls->plan2DockMode.store(true, std::memory_order_relaxed);
        controls->activeWorkspaceTab.store(0, std::memory_order_relaxed);
        controls->emptyEarthActive.store(true, std::memory_order_relaxed);
        controls->scenarioHubOpen.store(false, std::memory_order_relaxed);
        controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Free), std::memory_order_relaxed);
        controls->viewMode.store(static_cast<int>(ui::ViewMode::Realistic), std::memory_order_relaxed);
    } else {
        controls->plan2DockMode.store(false, std::memory_order_relaxed);
    }

    ui::ViewerPrefs lastObservedPrefs = ui::captureViewerPrefs(*controls, savedPrefs.solarLocalHours);
    lastObservedPrefs.rightDockLayout = savedPrefs.rightDockLayout;
    lastObservedPrefs.externalEditorPath = savedPrefs.externalEditorPath;
    lastObservedPrefs.externalEditorArgs = savedPrefs.externalEditorArgs;
    bool prefsDirty = false;
    double prefsDirtyWallS = 0.0;

    auto gui = ui::MonitorGui::create(controls, session->monitorLabel());
    gui->setDebriefEvents(session->debriefEvents());
    gui->setExecutionContext(activeExecCtx);
    if (isReplay && !initialReplayChapters.empty()) {
        gui->setReplayChapters(initialReplayChapters);
    }
    auto scenarioHub = ui::ScenarioHubGui::create(controls);
    {
        const auto detected = app::LivePythonRunner::detectInstalledEditors();
        std::vector<ui::ExternalEditorPreset> presets;
        presets.reserve(detected.size());
        for (const auto& ed : detected) {
            presets.push_back(ui::ExternalEditorPreset{ed.id, ed.displayName, ed.executablePath, ed.defaultArgs});
        }
        scenarioHub->setExternalEditorConfig(savedPrefs.externalEditorPath, savedPrefs.externalEditorArgs, std::move(presets));
    }
    scenarioHub->setMcpEndpoint(mcpServer.endpointUrl(), mcpServer.isRunning());
    {
        auto initialSnaps = app::ViewerControlServer::scanScenariosDirectory(resolvedScenariosDir, initialScenarioId);
        scenarioHub->setScenarios(buildLiveScenarioUiItems(initialSnaps, initialScenarioId, liveRunner.isRunning()));
        mcpServer.setScenarioListSnapshot(std::move(initialSnaps));
    }
    if (!initialScenarioId.empty()) {
        scenarioHub->selectScenarioById(initialScenarioId);
        scenarioHub->setActiveScenario(initialScenarioId, initialScenarioStatus);
    } else if (!initialScenarioStatus.empty()) {
        scenarioHub->setStatusMessage(initialScenarioStatus, true);
    }
    scenarioHub->setSimulationRunning(liveRunner.isRunning() || isReplay || isDemo || !initialScenarioId.empty());
    if (opt.openScenarioHub) scenarioHub->setOpen(true);
    auto imgui = viewer.createImGui();
    auto tacticalOverlays = ui::TacticalOverlays::create(controls);
    imgui->addChild(tacticalOverlays);
    imgui->addChild(gui);
    imgui->addChild(scenarioHub);
    auto cameraPreview = ui::CameraPreview::create(
        controls, [&viewer](vsg::ref_ptr<vsg::Object> o) { return viewer.compile(o); },
        viewer.window()->getOrCreateDevice()->deviceID);
    imgui->addChild(cameraPreview);
    auto missionGui = ui::MissionGui::create(controls);
    imgui->addChild(missionGui);
    auto avionicsMfdGui = ui::AvionicsMfdGui::create(controls);
    imgui->addChild(avionicsMfdGui);
    scenarioHub->setRightDockProviders(avionicsMfdGui.get(), missionGui.get());
    scenarioHub->setRightDockLayout(savedPrefs.rightDockLayout);
    auto fogOfWarView = ui::FogOfWarView::create(controls);
    imgui->addChild(fogOfWarView);
    auto weaponDiagnosticsGui = ui::WeaponDiagnosticsGui::create();
    // Only display the standalone floating Weapon Diagnostics overlay when explicitly requested via --weapon-diagnostics.
    if (!opt.weaponDiagnosticsReplayPath.empty()) {
        imgui->addChild(WeaponDiagnosticsLayer::create(weaponDiagnosticsGui));
    }
    configureImGuiStyleAndFonts(viewer.window()->extent2D().height);

    viewer.addEventHandler(ViewerImGuiEventBridge::create(controls));
    viewer.addEventHandler(ui::KeyHandler::create(controls));
    viewer.setDepthPrepass(visuals.node());

    // --- Offscreen & Over-Scene Render Passes ----------------------------------------
    const auto winExt = viewer.window()->extent2D();
    if (!vapour.build(viewer.depthPrepass().first, winExt.width, winExt.height, nullptr,
                      visuals.exhaustData(), world::loadBlueNoise(*cloudFiles), viewer.sceneColour())) {
        LOG_ERROR("viewer") << "required condensation/exhaust renderer could not be initialized";
        viewer.quiesce();
        return 1;
    }
    if (!flow->buildOffscreen(viewer.sceneDepth(), winExt.width, winExt.height)) {
        LOG_WARN("viewer") << "Flow offscreen half-res pass unavailable; using direct page rendering";
    }
    if (!debris.buildTrails(viewer.sceneDepth(), flow->halfFrontImage())) {
        LOG_WARN("viewer") << "debris soft-particle trail pass unavailable";
    }
    if (!combatParticles.build(viewer.window()->getOrCreateDevice(), viewer.sceneDepth(), flow->halfFrontImage())) {
        LOG_WARN("viewer") << "VIS-M13 GPU particle pass unavailable";
    }
    if (!tacticalVolumes.build(viewer.sceneDepth(), viewer.sceneColour(), viewer.depthPrepass().first)) {
        LOG_WARN("viewer") << "VIS-M14 3-D tactical volume pass unavailable";
    }
    if (!engineeringOverlay.build(viewer.sceneDepth())) {
        LOG_WARN("viewer") << "VIS-M15 3-D engineering overlay pass unavailable";
    }

    // --- Telemetry & GPU Timestamps --------------------------------------------------
    app::ViewerTelemetryConfig telemetryCfg;
    telemetryCfg.statsDurationS = opt.stats;
    telemetryCfg.statsBudgetMs = opt.statsBudgetMs;
    telemetryCfg.perfTracePath = opt.perfTrace;
    if (telemetryCfg.perfTracePath.empty()) {
        if (const char* envPerf = std::getenv("FSIM_VIEWER_PERF_TRACE"); envPerf && envPerf[0]) {
            telemetryCfg.perfTracePath = envPerf;
        }
    }
    if (const char* envPose = std::getenv("FSIM_VIEWER_POSE_TRACE"); envPose && envPose[0]) {
        telemetryCfg.poseTracePath = envPose;
    }
    telemetryCfg.traceSlot = opt.trace;
    telemetryCfg.probe = opt.probe;
    telemetryCfg.interpolate = opt.interpolate;
    app::ViewerTelemetry telemetry(std::move(telemetryCfg));
    const bool wantGpuTimer = telemetry.wantsGpuTimer();

    render::GpuTimer gpuTimer;
    auto beforePass = vsg::Group::create();
    if (wantGpuTimer) {
        beforePass->addChild(gpuTimer.reset());
        beforePass->addChild(gpuTimer.mark("start"));
    }
    beforePass->addChild(flow->lightCompute());
    if (wantGpuTimer) beforePass->addChild(gpuTimer.mark("flow light"));
    beforePass->addChild(clouds.compute());
    if (wantGpuTimer) beforePass->addChild(gpuTimer.mark("clouds march"));
    beforePass->addChild(vapour.compute());
    if (wantGpuTimer) {
        beforePass->addChild(gpuTimer.mark("vapour march"));
        const std::vector<std::pair<vsg::ref_ptr<vsg::Node>, std::string>> named{
            {runways.node(), "runways"}, {clouds.under(), "clouds under"}, {visuals.node(), "vehicles+exhaust"},
            {debris.solidNode(), "debris solid"}, {clouds.over(), "clouds over"}, {trails.node(), "trails"},
            {airflow.node(), "contrails"}, {flow->node(), "flow"}};
        auto marked = vsg::Group::create();
        marked->addChild(gpuTimer.mark("prepass, pass begin"));
        for (const auto& child : scene->children) {
            marked->addChild(child);
            vsg::Node* inner = child.get();
            if (auto* sw = dynamic_cast<vsg::Switch*>(inner); sw && sw->children.size() == 1) inner = sw->children[0].node.get();
            std::string label = "sky, earth, rest";
            for (const auto& [node, name] : named)
                if (node && (node.get() == child.get() || node.get() == inner)) label = name;
            marked->addChild(gpuTimer.mark(label));
        }
        scene = marked;
    }

    auto betweenPass = vsg::Group::create();
    if (wantGpuTimer) betweenPass->addChild(gpuTimer.mark("pass end, scene copy"));
    betweenPass->addChild(flow->marchCompute());
    if (wantGpuTimer) betweenPass->addChild(gpuTimer.mark("flow march"));
    betweenPass->addChild(combatParticles.computeNode());
    if (wantGpuTimer) betweenPass->addChild(gpuTimer.mark("combat compute"));

    auto overGroup = vsg::Group::create();
    overGroup->addChild(vapour.node());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("gas"));
    overGroup->addChild(debris.trailNode());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("debris trails back"));
    overGroup->addChild(flow->compositeNode());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("flow composite"));
    overGroup->addChild(debris.frontTrailNode());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("debris trails front"));
    overGroup->addChild(combatParticles.drawNode());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("combat vfx"));
    overGroup->addChild(tacticalVolumes.node());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("tactical 3d"));
    overGroup->addChild(engineeringOverlay.node());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("engineering 3d"));

    if (showStartupSplash) {
        startupSplash.setProgress(0.78f, "正在编译 Vulkan 渲染与航电着色器...");
    }
    LOG_INFO("boot") << "scene graph ready at +" << bootMs() << " ms";
    if (!viewer.setScene(scene, ellipsoid, imgui, beforePass, overGroup, betweenPass)) return 1;
    LOG_INFO("boot") << "viewer.setScene done at +" << bootMs() << " ms";
    vapour.compiled();
    flow->compiled();
    debris.compiled();
    combatParticles.compiled();
    tacticalVolumes.compiled();
    engineeringOverlay.compiled();
    std::future<void> cloudsPrepFuture;
    bool cloudsPrepPending = false;
    if (zeroArgStartup) {
        // Defer volumetric cloud/FFT ocean shader+texture prep to a background thread so
        // the 2-D [场景列表] desktop shell presents immediately instead of stalling 10+ seconds!
        cloudsPrepPending = true;
        cloudsPrepFuture = std::async(std::launch::async, [&clouds, w = winExt.width, h = winExt.height]() {
            clouds.prepareCpu(w, h);
        });
    } else {
        try {
            clouds.build(winExt.width, winExt.height, [&viewer](vsg::ref_ptr<vsg::Node> node) { return viewer.compile(node); });
        } catch (const std::exception& error) {
            LOG_ERROR("viewer") << "complete scene initialization failed: " << error.what();
            viewer.quiesce();
            return 1;
        }
    }

    if (showStartupSplash) {
        startupSplash.setProgress(0.92f, "正在加载实战推演场景库与缩略图...");
    }
    std::vector<vsg::ref_ptr<vsgImGui::Texture>> scenarioThumbTextures;
    uploadScenarioGalleryThumbnails(viewer, *scenarioHub, thumbsFuture.get(), scenarioThumbTextures);
    LOG_INFO("boot") << "thumbnails uploaded at +" << bootMs() << " ms";

    if (isDemo) {
        for (unsigned i = 0; i < opt.vehicles && i < slots; ++i) {
            visuals.setModel(i, {}, "jsbsim:" + opt.aircraft);
            configureTrailOffset(i);
            describeAircraft(i, opt.aircraft);
        }
    }
    for (auto& anim : visuals.animations()) viewer.viewer()->animationManager->play(anim);

    // --- Camera Controller & Ground Queries ------------------------------------------
    const int initialViewMode = controls->viewMode.load(std::memory_order_relaxed);
    const int initialCamMode = controls->cameraMode.load(std::memory_order_relaxed);
    const bool explicitCameraFraming = !opt.view.empty() || opt.chaseDistanceSet || strikeCapture.has_value() ||
        (opt.cameraModeSet && (opt.cameraMode == static_cast<int>(world::CameraController::Mode::Overview) ||
                               opt.cameraMode == static_cast<int>(world::CameraController::Mode::Free)));
    const bool startRegional = !isDemo && !opt.chaseDistanceSet && !strikeCapture.has_value() &&
        (initialViewMode == static_cast<int>(ui::ViewMode::Tacview) ||
         initialCamMode == static_cast<int>(world::CameraController::Mode::Overview));
    bool pendingRealisticHeroFrame = !isDemo && !explicitCameraFraming &&
        initialViewMode == static_cast<int>(ui::ViewMode::Realistic);
    if (pendingRealisticHeroFrame && !opt.cameraModeSet &&
        (initialCamMode == static_cast<int>(world::CameraController::Mode::Overview) ||
         initialCamMode == static_cast<int>(world::CameraController::Mode::Free))) {
        controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Orbit), std::memory_order_relaxed);
    }

    auto camera = world::CameraController::create(viewer.camera(), viewer.lookAt(), ellipsoid);
    camera->setChaseOffset(opt.chaseDistance, 14.0, (isDemo || opt.chaseAzimuthSet || opt.chaseElevationSet) ? 180.0 : 148.0);
    if (opt.chaseAzimuthSet || opt.chaseElevationSet) {
        camera->setInitialAngles(opt.chaseElevation, opt.chaseAzimuth);
    }
    camera->setInputViewport(winExt.width, winExt.height);
    camera->setZoomToCursor(opt.zoomToCursor);

    std::shared_ptr<io::TerrainTiles> cameraGround;
    std::shared_ptr<io::TerrainTiles> shoreGround;
    if (terrain) {
        io::TerrainTiles::Options to;
        to.urlTemplate = opt.earth.elevationUrl;
        to.zoom = opt.earth.elevationMaxLevel;
        to.cacheTiles = 512;
        to.cacheDir = opt.tileCache;
        to.offline = opt.offline;
        to.meshDimension = opt.earth.elevationMeshDimension;
        cameraGround = std::make_shared<io::TerrainTiles>(to);
        camera->setGroundQuery([cameraGround](double lat, double lon) {
            return cameraGround->cachedHeightAboveEllipsoidM(lat, lon);
        });
        visuals.setGroundQuery([cameraGround, &frameCarriers](double lat, double lon) -> std::optional<double> {
            for (const auto& c : frameCarriers) {
                const auto deck = effects::carrier_math::sampleDeckContactGeodetic(
                    c, lat, lon, c.geometry.deckHeightMslM + 10.0);
                if (deck.onDeckFootprint) return deck.deckHeightMslM;
            }
            if (const auto h = cameraGround->cachedHeightAboveEllipsoidM(lat, lon)) return h;
            // On frame 0 before tiles page in, still report exact catalogued runway surface elevation!
            core::RunwayFlattenSample rwy;
            if (core::RunwayCatalog::global().evaluate(lat, lon, rwy) && rwy.blendWeight >= 0.98) {
                return rwy.targetElevM;
            }
            return std::nullopt;
        });
        tacviewRibbon.setGroundQuery([cameraGround](double lat, double lon) {
            return cameraGround->cachedOrAncestorHeightAboveEllipsoidM(lat, lon);
        });
        io::TerrainTiles::Options so = to;
        so.meshDimension = 0;
        so.cacheTiles = 64;
        shoreGround = std::make_shared<io::TerrainTiles>(so);
        clouds.setShoreQuery([shoreGround](double lat, double lon) {
            return shoreGround->cachedOrAncestorHeightAboveEllipsoidM(lat, lon);
        });
    }
    camera->setFocus(ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(opt.latitudeDeg, opt.longitudeDeg, 0.0)));
    camera->setDetachedElevation(opt.chaseElevationSet ? opt.chaseElevation : 45.0);
    if (zeroArgStartup) {
        pendingRealisticHeroFrame = false;
        camera->frameWholeEarth(22.0, 112.0, 26500000.0);
    } else {
        if (startRegional) camera->zoom(300.0);
        if (!opt.view.empty()) {
            double v[6] = {0.0, 0.0, 0.0, 1000.0, 180.0, 45.0};
            std::size_t start = 0;
            for (int i = 0; i < 6 && start <= opt.view.size(); ++i) {
                const auto comma = opt.view.find(',', start);
                v[i] = std::atof(opt.view.substr(start, comma == std::string::npos ? std::string::npos : comma - start).c_str());
                if (comma == std::string::npos) break;
                start = comma + 1;
            }
            camera->setFreeView(v[0], v[1], v[2], v[3], v[4], v[5]);
        }
    }
    viewer.addEventHandler(camera);

    // Seed initial demo snapshot after scene compile so vehicles start moving cleanly.
    session->onSceneReady(controls->paused.load(std::memory_order_relaxed));
    if (auto* demoSrc = dynamic_cast<app::DemoSessionSource*>(session.get())) {
        if (const auto* first = demoSrc->initialBatch(); first && !first->states.empty()) {
            visuals.update(Span<const sim::VehicleState>(first->states));
            camera->setTargetRadius(visuals.shape(0).reach());
            camera->update(&first->states[0], 0.0);
        }
    }

    // --- Director, HUD Builder & Single Authoritative Reset Coordinator --------------
    app::CameraDirector cameraDirector(app::CameraDirectorConfig{slots, opt.follow, opt.chaseDistance, isDemo});
    app::TacticalHudBuilder hudBuilder;
    app::ViewerResetCoordinator resetCoordinator;

    resetCoordinator.registerParticipant("vehicle_visuals", [&](app::SessionResetReason) {
        visuals.clearWeaponControls();
        visuals.clearSections();
        visuals.clearDestruction();
        for (std::size_t i = 0; i < slots; ++i) visuals.setVisible(i, false);
    });
    resetCoordinator.registerParticipant("airflow", [&](app::SessionResetReason) { airflow.clear(); });
    resetCoordinator.registerParticipant("wing_vapour", [&](app::SessionResetReason) { vapour.clear(); });
    resetCoordinator.registerParticipant("trails", [&](app::SessionResetReason) {
        trails.clear();
        tacviewRibbon.clear();
        for (std::size_t i = 0; i < slots; ++i) {
            trails.setEnabled(i, false);
            tacviewRibbon.setEnabled(i, false);
        }
    });
    resetCoordinator.registerParticipant("flow_volumes", [&](app::SessionResetReason) { flow->clear(); });
    resetCoordinator.registerParticipant("debris_visuals", [&](app::SessionResetReason) { debris.clear(); });
    resetCoordinator.registerParticipant("combat_particles", [&](app::SessionResetReason) { combatParticles.clear(); });
    resetCoordinator.registerParticipant("tactical_overlays", [&](app::SessionResetReason) { tacticalOverlays->clear(); });
    resetCoordinator.registerParticipant("mission_gui", [&](app::SessionResetReason) { missionGui->reset(); });
    resetCoordinator.registerParticipant("avionics_mfd", [&](app::SessionResetReason) { avionicsMfdGui->reset(); });
    resetCoordinator.registerParticipant("fog_of_war", [&](app::SessionResetReason) { fogOfWarView->reset(); });
    resetCoordinator.registerParticipant("tactical_hud", [&](app::SessionResetReason) { hudBuilder.reset(); });
    resetCoordinator.registerParticipant("camera_director", [&](app::SessionResetReason reason) {
        cameraDirector.reset(reason);
        camera->cancelVehicleTransition();
    });
    resetCoordinator.registerParticipant("monitor_gui", [&](app::SessionResetReason) { gui->setVehicles({}); });

    // Physically-driven native 3-D acoustic engine & live rolling debrief event tracker.
    audio::SoundEngine soundEngine;
    soundEngine.start();
    ui::LiveDebriefTracker liveDebriefTracker;
    std::uint64_t lastLiveDebriefRev = 0u;
    double lastLiveDebriefSimTimeS = -1.0;
    std::vector<std::string> liveDebriefNames;
    std::vector<std::string> liveDebriefTypes;
    int userReplayBookmarkSeq = 0;
    vsg::dvec3 prevAudioEyeEcef(0.0, 0.0, 0.0);
    double prevAudioWallS = -1.0;
    double lastAudioVfxSimTimeS = -1.0;
    double prevAudioSimTimeS = -1.0;
    std::vector<unsigned char> prevAudioAlive(slots, 0u);
    std::vector<std::uint8_t> prevCatapultMask;
    std::vector<std::uint8_t> prevWireMask;
    resetCoordinator.registerParticipant("sound_and_debrief", [&](app::SessionResetReason) {
        soundEngine.reset();
        liveDebriefTracker.reset();
        lastLiveDebriefRev = 0u;
        lastLiveDebriefSimTimeS = -1.0;
        prevAudioWallS = -1.0;
        lastAudioVfxSimTimeS = -1.0;
        prevAudioSimTimeS = -1.0;
        std::fill(prevAudioAlive.begin(), prevAudioAlive.end(), 0u);
        prevCatapultMask.clear();
        prevWireMask.clear();
    });

    // --- Event & Environment Adapters ------------------------------------------------
    double wallSeconds = 0.0;
    double lastSunUpdate = -1e9;
    double envHumidity = 0.0;
    sim::EnvironmentState lastEnvState{};
    bool hasLastEnvState = false;
    std::uint32_t lastFollowedCarrierId = 0u;

    const auto showEvent = [&](const ipc::EngagementEvent& e) {
        if (strikeCapture) {
            try {
                strikeCapture->observe(e);
            } catch (const std::exception& error) {
                LOG_ERROR("strike") << error.what();
                strikeFailed = true;
                return;
            }
            if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::CrewLost)) {
                std::printf("strike crew lost time=%.9f slot=%u\n", e.simTime, e.slot);
                std::fflush(stdout);
            }
        }
        if (controls->viewMode.load(std::memory_order_relaxed) != static_cast<int>(ui::ViewMode::Tacview)) {
            flow->add(e, *ellipsoid);
        }
        if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) && e.amountKg > 0.0) {
            const vsg::dvec3 detPos(e.positionEcef[0], e.positionEcef[1], e.positionEcef[2]);
            combatParticles.addDetonationShockwave(
                detPos, vsg::dvec3(e.velocityEcef[0], e.velocityEcef[1], e.velocityEcef[2]), e.amountKg, e.simTime);
            soundEngine.triggerExplosion(e.positionEcef, e.amountKg);
            cameraDirector.recordDetonation(e);
            char msg[128];
            std::snprintf(msg, sizeof msg, "爆炸/毁伤事件: %s (%.1f kg TNT)",
                          e.name[0] ? e.name : "弹药/目标", e.amountKg);
            scenarioHub->appendLogLine(e.simTime, msg, 3);
        }
        if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Fire)) {
            airflow.ignite(e.slot, std::string(e.name, ::strnlen(e.name, sizeof e.name)),
                           e.rateKgS, e.simTime, e.massKg - e.rateKgS);
            char msg[128];
            std::snprintf(msg, sizeof msg, "机体起火: 槽位 #%u (%s)",
                          static_cast<unsigned>(e.slot), e.name[0] ? e.name : "燃油");
            scenarioHub->appendLogLine(e.simTime, msg, 1);
        }
        if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Separated)) {
            visuals.hideSection(e.slot, std::string(e.name, ::strnlen(e.name, sizeof e.name)));
            char msg[128];
            std::snprintf(msg, sizeof msg, "结构解体: 槽位 #%u 部件 %s 分离",
                          static_cast<unsigned>(e.slot), e.name[0] ? e.name : "机身");
            scenarioHub->appendLogLine(e.simTime, msg, 1);
        }
        if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::CrewLost)) {
            char msg[96];
            std::snprintf(msg, sizeof msg, "飞行员弹射/失能: 槽位 #%u", static_cast<unsigned>(e.slot));
            scenarioHub->appendLogLine(e.simTime, msg, 2);
        }
    };

    const auto applyEnvironment = [&](const sim::EnvironmentState& env, bool hasBatch, double batchSimTime) {
        lastEnvState = env;
        hasLastEnvState = true;
        if (std::isfinite(env.humidity)) envHumidity = std::clamp(env.humidity, 0.0, 1.0);
        if (!ownSky) {
            world::Clouds::Weather w;
            w.cover = std::isfinite(env.cloudCover) ? env.cloudCover : 0.0;
            w.baseM = std::isfinite(env.cloudBaseM) ? env.cloudBaseM : 2000.0;
            w.precipitation = std::isfinite(env.precipitation) ? env.precipitation : 0.0;
            w.windFromDeg = std::isfinite(env.windDirectionDeg) ? env.windDirectionDeg : 0.0;
            w.windMs = std::isfinite(env.windSpeedMs) ? env.windSpeedMs : 0.0;
            clouds.setWeather(w);
        }
        {
            world::Airflow::Air a;
            if (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 150.0) a.seaLevelK = env.temperatureSeaLevelK;
            if (std::isfinite(env.pressureSeaLevelPa) && env.pressureSeaLevelPa > 1000.0) a.seaLevelPa = env.pressureSeaLevelPa;
            a.humidity = std::isfinite(env.humidity) ? env.humidity : 0.0;
            a.windFromDeg = std::isfinite(env.windDirectionDeg) ? env.windDirectionDeg : 0.0;
            a.windMs = std::isfinite(env.windSpeedMs) ? env.windSpeedMs : 0.0;
            airflow.setAir(a);
            flow->setAir(world::flowfires::Air{a.seaLevelK, a.seaLevelPa, a.windFromDeg, a.windMs});
        }
        if (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 150.0) {
            vapour.setAir(env.temperatureSeaLevelK, env.humidity);
        }
        const double solarReq = controls->solarLocalHours.load(std::memory_order_relaxed);
        if (env.epochUtcSeconds > 0.0 && hasBatch && solarReq < -0.5 && solarReq > -1.5 && wallSeconds - lastSunUpdate > 1.0) {
            lastSunUpdate = wallSeconds;
            world::utcOf(env.epochUtcSeconds + batchSimTime, day, hours);
            sunDir = world::sunDirectionEcef(day, hours);
            sky.setSun(sunDir);
            atmosphere->setSun(sunDir);
        }
    };

    int shots = 0;
    bool screenshotFailed = false;
    const bool shotsOnReplay = isReplay && opt.screenshotReplayClock && !opt.screenshot.empty();
    flow->setSynchronous(shotsOnReplay || strikeCapture.has_value());
    if (strikeCapture) LOG_INFO("strike") << "capture ready; waiting for native world '" << opt.worldName << "'";

    // --- Unified Frame Loop (identical pipeline for LiveMirror, Replay, and Demo) ----
    app::SessionFrame frame;
    std::vector<unsigned char> visibleAlive(slots, 0u);
    std::vector<world::TacticalVolumes::Side> tactSides(slots, world::TacticalVolumes::Side::Neutral);
    int tileTick = 0;
    bool hadAnyBatch = false;
    double lastBatchSimTime = 0.0;
    double simRtfAnchorWallS = -1.0;
    double simRtfAnchorSimS = 0.0;
    double simRtfSmoothed = 0.0;
    bool simRtfValid = false;
    bool prevSimHealthPaused = false;
    double lastDiskSyncWallS = -10.0;
    double lastMcpStatusWallS = -10.0;
    double lastRunnerStatusPollWallS = -10.0;
    bool emptyEarthFramed = zeroArgStartup;
    bool runnerReportsEmptyGlobe = false;
    std::uint64_t seenConsoleRevision = 0u;
    bool lastSentRunnerPaused = controls->paused.load(std::memory_order_relaxed);
    std::string watchedScriptId;
    std::string watchedRelFile;
    std::filesystem::path watchedScriptPath;
    std::filesystem::file_time_type watchedScriptMtime{};
    bool hasWatchedScriptMtime = false;
    std::filesystem::path lastPolledCarriersPath;
    std::filesystem::file_time_type lastPolledCarriersMtime{};
    std::uintmax_t lastPolledCarriersSize = 0u;
    double lastPolledCarriersWallS = -1e9;
    bool hasPolledCarriersMtime = false;
    PendingChapterCamera pendingChapterCamera{};

    auto applySolarImmediately = [&](double localSolarHour, double lonDeg) {
        controls->solarLocalHours.store(localSolarHour, std::memory_order_relaxed);
        if (localSolarHour >= 0.0) {
            const double utcHr = app::ScenarioLoader::localSolarToUtcHours(localSolarHour, lonDeg);
            hours = utcHr;
            sunDir = world::sunDirectionEcef(day, utcHr);
            sky.setSun(sunDir);
            atmosphere->setSun(sunDir);
        }
    };

    auto resetForSessionSwap = [&]() {
        // Clear all non-owning SessionFrame pointers (vehicleMeta, alive, batch, flightStatus, etc.)
        // immediately so publishMcpStatusSnapshot() and UI layers never dereference a destroyed session.
        frame = app::SessionFrame{};
        gui->setBatch(nullptr);
        gui->setStatus(nullptr);
        gui->setLabels({});
        gui->setSource({});
        gui->setEngineeringSummary({});
        cameraPreview->detach();
        weaponDiagnosticsGui->clear();
        frameCarriers.clear();
        frameCarrierOverlays.clear();
        frameCarrierHooks.clear();
        clouds.setOceanCarriers({});
        controls->selectedCarrierId.store(0u, std::memory_order_relaxed);
        lastFollowedCarrierId = 0u;
        hasPolledCarriersMtime = false;
        lastPolledCarriersPath.clear();
        lastPolledCarriersSize = 0u;
        lastPolledCarriersWallS = -1e9;
        pendingChapterCamera = PendingChapterCamera{};
        resetCoordinator.resetAll(app::SessionResetReason::WorldReplace);
    };

    auto pollLiveCarriersIfNeeded = [&]() {
        const std::filesystem::path liveCPath = !liveRunner.liveCarriersPath().empty()
            ? liveRunner.liveCarriersPath()
            : scenarioLoader.liveCarriersPath();
        if (liveCPath.empty()) return;
        std::error_code ec;
        if (!std::filesystem::is_regular_file(liveCPath, ec) || ec) return;
        const auto mt = std::filesystem::last_write_time(liveCPath, ec);
        if (ec) return;
        std::error_code sizeEc;
        const std::uintmax_t fileSize = std::filesystem::file_size(liveCPath, sizeEc);
        const bool sizeChanged = !sizeEc && (fileSize != lastPolledCarriersSize);
        const bool wallDue = (wallSeconds - lastPolledCarriersWallS) >= 0.030;
        if (!hasPolledCarriersMtime || liveCPath != lastPolledCarriersPath ||
            mt != lastPolledCarriersMtime || sizeChanged || wallDue) {
            lastPolledCarriersWallS = wallSeconds;
            if (carrierTrack.pollLiveCarriers(liveCPath)) {
                lastPolledCarriersPath = liveCPath;
                lastPolledCarriersMtime = mt;
                if (!sizeEc) lastPolledCarriersSize = fileSize;
                hasPolledCarriersMtime = true;
            }
        }
    };

    auto refreshScenarioRegistry = [&]() {
        const std::string activeId = (!isReplay && liveRunner.isRunning()) ? liveRunner.scenarioId() : std::string();
        auto snaps = app::ViewerControlServer::scanScenariosDirectory(resolvedScenariosDir, activeId);
        scenarioHub->setScenarios(buildLiveScenarioUiItems(snaps, activeId, liveRunner.isRunning() && !isReplay));
        mcpServer.setScenarioListSnapshot(std::move(snaps));
    };

    auto resolveProjectRelPath = [&](const std::string& sid, const std::string& relHint) -> std::string {
        if (!app::ViewerControlServer::isValidScenarioId(sid)) return {};
        std::string normRel;
        if (!relHint.empty() && app::ViewerControlServer::isSafeProjectRelativePath(relHint, normRel)) {
            return normRel;
        }
        const std::filesystem::path entry = app::ViewerControlServer::resolveEntryScript(resolvedScenariosDir / sid);
        if (!entry.empty()) return entry.filename().string();
        return "main.py";
    };

    auto syncWatchedFileBaseline = [&](const std::string& sid, const std::string& relHint = {}) {
        watchedScriptId = sid;
        watchedRelFile.clear();
        watchedScriptPath.clear();
        hasWatchedScriptMtime = false;
        if (!app::ViewerControlServer::isValidScenarioId(sid)) return;
        const std::string normRel = resolveProjectRelPath(sid, relHint);
        if (normRel.empty()) return;
        watchedRelFile = normRel;
        watchedScriptPath = resolvedScenariosDir / sid / std::filesystem::path(normRel);
        std::error_code ec;
        if (std::filesystem::is_regular_file(watchedScriptPath, ec)) {
            watchedScriptMtime = std::filesystem::last_write_time(watchedScriptPath, ec);
            hasWatchedScriptMtime = !ec;
        }
    };

    auto ensureProjectFileLoaded = [&](const std::string& sid, const std::string& relHint) {
        if (!app::ViewerControlServer::isValidScenarioId(sid)) return;
        const std::string normRel = resolveProjectRelPath(sid, relHint);
        if (normRel.empty()) return;
        const std::filesystem::path fullPath = resolvedScenariosDir / sid / std::filesystem::path(normRel);
        std::string content;
        if (readTextFileUtf8(fullPath, content)) {
            scenarioHub->setProjectFileContent(sid, normRel, content);
        }
    };

    auto currentOpenScenarioId = [&]() -> std::string {
        if (controls->plan2DockMode.load(std::memory_order_relaxed)) {
            const std::string wsId = scenarioHub->activeWorkspaceScenarioId();
            if (!wsId.empty()) return wsId;
        }
        return scenarioHub->selectedScenarioId();
    };

    auto publishMcpStatusSnapshot = [&]() {
        app::LiveRunStatusSnapshot st{};
        if (isReplay) {
            st.mode = "child_replay";
        } else if (liveRunner.isRunning() || (session && session->liveMirror() != nullptr) || isDemo) {
            st.mode = "live";
        } else {
            st.mode = "idle";
        }
        st.activeScenarioId = activeExecCtx.scenarioId;
        st.activeScenarioTitle = activeExecCtx.scenarioTitle;
        st.activeChildRunId = isReplay ? activeExecCtx.childRunId : std::string();
        st.activeFsrecPath = isReplay ? activeChildFsrecPath : std::string();
        st.recordingDerivedReplay = (!isReplay && liveRunner.isRunning() && liveRunner.recordingDerivedReplay());
        st.paused = controls->paused.load(std::memory_order_relaxed);
        st.seed = activeExecCtx.hasSeed ? static_cast<std::int64_t>(activeExecCtx.seed) : 0;
        st.simTimeS = frame.hasBatch ? frame.displaySimTime : 0.0;
        st.replayDurationS = isReplay ? controls->replayEnd.load(std::memory_order_relaxed) : 0.0;
        st.viewMode = (controls->viewMode.load(std::memory_order_relaxed) == static_cast<int>(ui::ViewMode::Tacview))
            ? "tacview" : "realistic";
        const int wp = controls->weatherPreset.load(std::memory_order_relaxed);
        st.weather = wp >= 0 ? std::string(ui::weatherPresetCode(wp)) : activeDefaultWeather;
        st.seaState = activeSeaState;
        st.localSolarHour = controls->activeSolarLocalHours.load(std::memory_order_relaxed);
        st.followSlot = controls->selectedVehicle.load(std::memory_order_relaxed);
        if (frame.vehicleMeta && frame.alive) {
            const auto& vmeta = *frame.vehicleMeta;
            const auto& valive = *frame.alive;
            for (std::size_t i = 0; i < vmeta.size() && i < valive.size(); ++i) {
                if (!valive[i]) continue;
                st.entities.push_back(vmeta[i].name.empty() ? ("v" + std::to_string(i)) : vmeta[i].name);
            }
            if (st.followSlot >= 0 && static_cast<std::size_t>(st.followSlot) < vmeta.size() &&
                static_cast<std::size_t>(st.followSlot) < valive.size() &&
                valive[static_cast<std::size_t>(st.followSlot)]) {
                st.followEntityName = vmeta[static_cast<std::size_t>(st.followSlot)].name;
            }
        }
        st.entityCount = st.entities.size();
        st.carrierCount = frameCarriers.size();
        liveRunner.consoleSnapshot(st.lastConsoleOutput, st.lastConsoleIsError);
        mcpServer.setLiveRunStatusSnapshot(std::move(st));
        lastMcpStatusWallS = wallSeconds;
    };

    // Restart view/camera/panel preservation & 3-D scene initialization loading curtain state.
    std::string activeFollowedCallsign;
    bool pendingRestartCameraRestore = false;
    std::string pendingRestartFollowCallsign;
    int pendingRestartFallbackSlot = 0;
    std::uint32_t pendingRestartCarrierId = 0u;
    world::CameraController::ViewSnapshot pendingRestartCamSnap{};
    bool pendingRestartEnvSync = false;
    std::string pendingRestartWeatherCode;
    int pendingRestartSeaStateVal = -1;
    double pendingRestartSolarVal = -10.0;

    struct SceneLoadingTracker {
        bool active = false;
        bool fadingOut = false;
        double startWallS = 0.0;
        double fadeStartWallS = 0.0;
        bool isRestart = false;
        bool isReplay = false;
        bool expectEmptyEarth = false;
        int stableReadyFrames = 0;
        std::string scenarioId;
        std::string scenarioTitle;
    } sceneLoaderCurtain{};

    auto beginSceneLoadingCurtain = [&](const std::string& sid, const std::string& title,
                                        bool isRestartFlag, bool isReplayFlag, bool expectEmptyFlag) {
        if (!interactiveProductMode || !controls->plan2DockMode.load(std::memory_order_relaxed)) return;
        sceneLoaderCurtain.active = true;
        sceneLoaderCurtain.fadingOut = false;
        sceneLoaderCurtain.startWallS = wallSeconds;
        sceneLoaderCurtain.fadeStartWallS = 0.0;
        sceneLoaderCurtain.isRestart = isRestartFlag;
        sceneLoaderCurtain.isReplay = isReplayFlag;
        sceneLoaderCurtain.expectEmptyEarth = expectEmptyFlag;
        sceneLoaderCurtain.stableReadyFrames = 0;
        sceneLoaderCurtain.scenarioId = sid;
        sceneLoaderCurtain.scenarioTitle = title.empty() ? sid : title;

        ui::SceneLoadingState st{};
        st.active = true;
        st.alpha = 1.0f;
        st.progress01 = 0.14f;
        st.isRestart = isRestartFlag;
        st.isReplay = isReplayFlag;
        st.cloudsReady = !cloudsPrepPending;
        st.scenarioId = sid;
        st.scenarioTitle = sceneLoaderCurtain.scenarioTitle;
        st.phaseText = isReplayFlag ? "正在加载回放数据流..."
                     : (isRestartFlag ? "正在重启物理推演并保留当前视角..." : "正在启动 6-DOF 物理推演引擎...");
        scenarioHub->setSceneLoadingState(std::move(st));
    };

    auto clearSceneLoadingCurtain = [&]() {
        sceneLoaderCurtain.active = false;
        sceneLoaderCurtain.fadingOut = false;
        sceneLoaderCurtain.stableReadyFrames = 0;
        scenarioHub->setSceneLoadingState(ui::SceneLoadingState{});
    };

    auto launchLivePythonScenario = [&](const std::string& scenarioId,
                                        std::int64_t requestedSeed,
                                        bool recordDerivedReplay,
                                        const std::string& viewModeOverride,
                                        bool keepWorkbenchOpen,
                                        std::string& errOut,
                                        bool expectEmptyEarth = false,
                                        bool preserveSessionView = false) -> bool {
        errOut.clear();
        if (!app::ViewerControlServer::isValidScenarioId(scenarioId)) {
            errOut = "invalid scenario_id: '" + scenarioId + "'";
            return false;
        }
        const std::filesystem::path projectDir = resolvedScenariosDir / scenarioId;
        const std::filesystem::path scriptPath = app::ViewerControlServer::resolveEntryScript(projectDir);
        if (scriptPath.empty()) {
            errOut = "scenario entry script not found under scenarios/" + scenarioId + "/ (expected main.py or scenario.py)";
            return false;
        }
        std::string pySource;
        if (!readTextFileUtf8(scriptPath, pySource)) {
            errOut = "scenario script not found: " + scriptPath.string();
            return false;
        }
        app::LiveScenarioSnapshot pyMeta{};
        pyMeta.id = scenarioId;
        pyMeta.title = scenarioId;
        pyMeta.scriptPath = scriptPath.string();
        pyMeta.entryFile = scriptPath.filename().string();
        pyMeta.files = app::ViewerControlServer::listProjectFiles(projectDir);
        app::ViewerControlServer::parseScenarioMetaFromSource(pySource, scenarioId, pyMeta);

        // Snapshot complete user camera, followed callsign, view mode, environment & panel states BEFORE swap!
        const bool doPreserve = preserveSessionView && !expectEmptyEarth;
        world::CameraController::ViewSnapshot savedCamSnap{};
        int savedCameraMode = controls->cameraMode.load(std::memory_order_relaxed);
        int savedViewMode = controls->viewMode.load(std::memory_order_relaxed);
        int savedSelectedSlot = controls->selectedVehicle.load(std::memory_order_relaxed);
        std::uint32_t savedCarrierId = controls->selectedCarrierId.load(std::memory_order_relaxed);
        std::string savedCallsign = activeFollowedCallsign;
        int savedWeatherPreset = controls->weatherPreset.load(std::memory_order_relaxed);
        int savedSeaState = controls->seaState.load(std::memory_order_relaxed);
        double savedSolarHours = controls->solarLocalHours.load(std::memory_order_relaxed);
        if (doPreserve && camera) {
            savedCamSnap = camera->captureViewSnapshot();
            savedCamSnap.mode = static_cast<world::CameraController::Mode>(
                std::clamp(savedCameraMode, 0, world::CameraController::kModeCount - 1));
            savedCamSnap.alignWithNose = controls->alignCameraWithNose.load(std::memory_order_relaxed);
        }

        const bool prevWasRecording = liveRunner.recordingDerivedReplay();
        session->stop();
        scenarioLoader.stop();
        liveRunner.stop(900);
        if (prevWasRecording) {
            refreshScenarioRegistry();
        }

        app::LivePythonLaunchConfig cfg{};
        cfg.scenarioId = scenarioId;
        cfg.scriptPath = scriptPath;
        cfg.scenariosDir = resolvedScenariosDir;
        cfg.repoRoot = repoRoot;
        cfg.pythonExecutable = pythonExe;
        cfg.runnerScript = runnerScript;
        cfg.buildPythonDir = buildPythonDir;
        cfg.binDir = viewerBinDir;
        cfg.seed = requestedSeed;
        cfg.recordDerivedReplay = recordDerivedReplay;
        if (doPreserve && savedWeatherPreset >= 0) {
            cfg.weather = ui::weatherPresetCode(savedWeatherPreset);
        }

        if (!liveRunner.start(cfg, errOut)) {
            return false;
        }

        session = std::make_unique<app::LiveMirrorSessionSource>(
            slots, liveRunner.ipcName(), "实时计算: " + pyMeta.title);
        isReplay = false;
        isDemo = false;
        resetForSessionSwap();
        carrierTrack.clear();
        lastRunnerStatusPollWallS = -10.0;
        runnerReportsEmptyGlobe = expectEmptyEarth;

        controls->replayStart.store(0.0, std::memory_order_relaxed);
        controls->replayEnd.store(0.0, std::memory_order_relaxed);
        controls->paused.store(false, std::memory_order_relaxed);
        lastSentRunnerPaused = false;

        activeOriginLonDeg = pyMeta.originLonDeg;
        hasActiveOriginLon = true;
        activeDefaultWeather = !pyMeta.weather.empty() ? pyMeta.weather : "few";

        if (doPreserve) {
            // Preserve user's view mode, camera mode/distance/angles/free-focus, followed entity, environment & ALL UI panels!
            controls->viewMode.store(savedViewMode, std::memory_order_relaxed);
            controls->cameraMode.store(savedCameraMode, std::memory_order_relaxed);
            controls->selectedVehicle.store(savedSelectedSlot, std::memory_order_relaxed);
            controls->selectedCarrierId.store(savedCarrierId, std::memory_order_relaxed);
            controls->emptyEarthActive.store(false, std::memory_order_relaxed);
            emptyEarthFramed = false;
            pendingRealisticHeroFrame = false;

            const std::string effWx = (savedWeatherPreset >= 0)
                ? std::string(ui::weatherPresetCode(savedWeatherPreset))
                : activeDefaultWeather;
            applyWeatherPreset(effWx);
            controls->weatherPreset.store(savedWeatherPreset, std::memory_order_relaxed);
            activeSeaState = std::clamp(savedSeaState, 0, 6);
            controls->seaState.store(activeSeaState, std::memory_order_relaxed);
            clouds.setSeaWind(seaWindMsForSeaState(activeSeaState));
            if (savedSolarHours >= 0.0) {
                applySolarImmediately(savedSolarHours, activeOriginLonDeg);
            } else {
                controls->solarLocalHours.store(savedSolarHours, std::memory_order_relaxed);
            }

            if (savedCamSnap.valid) {
                camera->restoreViewSnapshot(savedCamSnap);
            }
            pendingRestartCameraRestore = true;
            pendingRestartFollowCallsign = savedCallsign;
            pendingRestartFallbackSlot = savedSelectedSlot;
            pendingRestartCarrierId = savedCarrierId;
            pendingRestartCamSnap = savedCamSnap;
            pendingRestartEnvSync = true;
            pendingRestartWeatherCode = effWx;
            pendingRestartSeaStateVal = activeSeaState;
            pendingRestartSolarVal = savedSolarHours;
            cameraDirector.setSuppressInitialFocus(true);
        } else {
            pendingRestartCameraRestore = false;
            pendingRestartFollowCallsign.clear();
            pendingRestartEnvSync = false;
            cameraDirector.setSuppressInitialFocus(false);
            controls->selectedVehicle.store(0, std::memory_order_relaxed);
            controls->selectedCarrierId.store(0u, std::memory_order_relaxed);

            const std::string effViewStr = !viewModeOverride.empty()
                ? toLowerAsciiSimple(viewModeOverride)
                : toLowerAsciiSimple(pyMeta.defaultView);
            const int targetViewMode = (effViewStr == "tacview")
                ? static_cast<int>(ui::ViewMode::Tacview)
                : static_cast<int>(ui::ViewMode::Realistic);
            controls->viewMode.store(targetViewMode, std::memory_order_relaxed);

            applySolarImmediately(pyMeta.localSolarHour, activeOriginLonDeg);
            applyWeatherPreset(activeDefaultWeather);
            controls->weatherPreset.store(ui::weatherPresetFromCode(activeDefaultWeather), std::memory_order_relaxed);

            activeSeaState = std::clamp(pyMeta.seaState, 0, 6);
            controls->seaState.store(activeSeaState, std::memory_order_relaxed);
            clouds.setSeaWind(seaWindMsForSeaState(activeSeaState));

            if (expectEmptyEarth) {
                controls->emptyEarthActive.store(true, std::memory_order_relaxed);
                controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Free), std::memory_order_relaxed);
                camera->frameWholeEarth(22.0, 112.0, 26500000.0);
                emptyEarthFramed = true;
                pendingRealisticHeroFrame = false;
            } else {
                controls->emptyEarthActive.store(false, std::memory_order_relaxed);
                emptyEarthFramed = false;
                camera->setFocus(ellipsoid->convertLatLongAltitudeToECEF(
                    vsg::dvec3(pyMeta.originLatDeg, pyMeta.originLonDeg, 0.0)));
                if (targetViewMode == static_cast<int>(ui::ViewMode::Realistic)) {
                    const int curCam = controls->cameraMode.load(std::memory_order_relaxed);
                    if (curCam == static_cast<int>(world::CameraController::Mode::Overview) ||
                        curCam == static_cast<int>(world::CameraController::Mode::Free)) {
                        controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Orbit), std::memory_order_relaxed);
                    }
                    pendingRealisticHeroFrame = true;
                } else {
                    pendingRealisticHeroFrame = false;
                    camera->setChaseOffset(opt.chaseDistance, 14.0, 180.0);
                    camera->zoom(300.0);
                }
            }
        }

        beginSceneLoadingCurtain(pyMeta.id, pyMeta.title, doPreserve, false, expectEmptyEarth);

        activeParentScenarioId = pyMeta.id;
        activeChildFsrecPath.clear();
        activeExecCtx.isDerivedReplay = false;
        activeExecCtx.scenarioId = pyMeta.id;
        activeExecCtx.scenarioTitle = pyMeta.title;
        activeExecCtx.childRunId.clear();
        activeExecCtx.seed = liveRunner.seed();
        activeExecCtx.hasSeed = true;
        activeExecCtx.isRecordingDerived = recordDerivedReplay;
        gui->setExecutionContext(activeExecCtx);
        gui->setDebriefEvents({});
        gui->setReplayChapters({});

        session->onSceneReady(false);
        scenarioHub->setSimulationRunning(true);
        refreshScenarioRegistry();
        scenarioHub->setActiveScenario(
            pyMeta.id,
            "实时 1x Python 物理推演中 · Seed " + std::to_string(liveRunner.seed()) +
                (recordDerivedReplay ? " · 同步录制衍生回放" : ""));
        if (controls->plan2DockMode.load(std::memory_order_relaxed)) {
            const int prevActiveTab = controls->activeWorkspaceTab.load(std::memory_order_relaxed);
            const int prevLeftTab = controls->leftActivityTab.load(std::memory_order_relaxed);
            const bool keepCodeDock = (prevActiveTab > 0 && prevLeftTab == 1);
            scenarioHub->openScenarioWorkspaceTab(pyMeta.id, true, keepCodeDock);
            const std::string activeFile = scenarioHub->activeOpenFilePath();
            ensureProjectFileLoaded(pyMeta.id, activeFile);
            syncWatchedFileBaseline(pyMeta.id, activeFile);
        } else {
            scenarioHub->selectScenarioById(pyMeta.id);
            syncWatchedFileBaseline(pyMeta.id, pyMeta.entryFile);
            if (!keepWorkbenchOpen) scenarioHub->setOpen(false);
        }
        publishMcpStatusSnapshot();
        return true;
    };

    auto launchChildReplay = [&](const std::string& scenarioId,
                                 const std::string& childRunIdHint,
                                 const std::string& fsrecPathRaw,
                                 std::string& errOut) -> bool {
        errOut.clear();
        std::filesystem::path candidatePath(fsrecPathRaw);
        if (candidatePath.empty() && !scenarioId.empty() && !childRunIdHint.empty()) {
            candidatePath = resolvedScenariosDir / scenarioId / "runs" / (childRunIdHint + ".fsrec");
        }
        std::string verifiedRunId;
        if (!isStrictlyInsideScenarioRuns(resolvedScenariosDir, scenarioId, candidatePath, verifiedRunId, errOut)) {
            return false;
        }
        const std::filesystem::path verifiedFsrec = resolvedScenariosDir / scenarioId / "runs" / (verifiedRunId + ".fsrec");

        // Resolve parent Live Scenario metadata + optional <run_id>.run.json provenance.
        app::LiveScenarioSnapshot parentMeta{};
        parentMeta.id = scenarioId;
        parentMeta.title = scenarioId;
        {
            const std::filesystem::path parentEntry = app::ViewerControlServer::resolveEntryScript(resolvedScenariosDir / scenarioId);
            std::string parentSrc;
            if (!parentEntry.empty() && readTextFileUtf8(parentEntry, parentSrc)) {
                parentMeta.entryFile = parentEntry.filename().string();
                app::ViewerControlServer::parseScenarioMetaFromSource(parentSrc, scenarioId, parentMeta);
            }
        }
        std::uint64_t runSeed = 0u;
        {
            std::string runJsonText;
            const std::filesystem::path runMetaPath = resolvedScenariosDir / scenarioId / "runs" / (verifiedRunId + ".run.json");
            if (readTextFileUtf8(runMetaPath, runJsonText)) {
                try {
                    const core::Json rdoc = core::Json::parse(runJsonText, runMetaPath.string());
                    const double s = rdoc.number("seed", 0.0);
                    if (s > 0.0) runSeed = static_cast<std::uint64_t>(s);
                } catch (...) {
                }
            }
        }

        std::unique_ptr<app::ReplaySessionSource> nextReplay;
        app::ReplayEntry entry;
        std::vector<ui::DebriefChapter> chapters;
        if (!loadReplaySourceAndMetadata(verifiedFsrec, "", nextReplay, entry, chapters, errOut)) {
            return false;
        }

        session->stop();
        scenarioLoader.stop();
        liveRunner.stop(900);
        session = std::move(nextReplay);
        isReplay = true;
        isDemo = false;
        emptyEarthFramed = false;
        runnerReportsEmptyGlobe = false;
        controls->emptyEarthActive.store(false, std::memory_order_relaxed);

        resetForSessionSwap();
        carrierTrack.clear();
        carrierTrack.loadSidecar(verifiedFsrec);

        activeOriginLonDeg = parentMeta.originLonDeg;
        hasActiveOriginLon = true;
        applySolarImmediately(parentMeta.localSolarHour, activeOriginLonDeg);

        activeDefaultWeather = !parentMeta.weather.empty() ? parentMeta.weather : "few";
        applyWeatherPreset(activeDefaultWeather);
        controls->weatherPreset.store(ui::weatherPresetFromCode(activeDefaultWeather), std::memory_order_relaxed);
        activeSeaState = std::clamp(parentMeta.seaState, 0, 6);
        controls->seaState.store(activeSeaState, std::memory_order_relaxed);
        clouds.setSeaWind(seaWindMsForSeaState(activeSeaState));

        const int targetViewMode = (toLowerAsciiSimple(parentMeta.defaultView) == "tacview")
            ? static_cast<int>(ui::ViewMode::Tacview)
            : static_cast<int>(ui::ViewMode::Realistic);
        controls->viewMode.store(targetViewMode, std::memory_order_relaxed);
        controls->paused.store(false, std::memory_order_relaxed);
        controls->replaySpeed.store(1.0f, std::memory_order_relaxed);
        controls->selectedVehicle.store(0, std::memory_order_relaxed);

        camera->setFocus(ellipsoid->convertLatLongAltitudeToECEF(
            vsg::dvec3(parentMeta.originLatDeg, parentMeta.originLonDeg, 0.0)));
        if (targetViewMode == static_cast<int>(ui::ViewMode::Realistic)) {
            const int curCam = controls->cameraMode.load(std::memory_order_relaxed);
            if (curCam == static_cast<int>(world::CameraController::Mode::Overview) ||
                curCam == static_cast<int>(world::CameraController::Mode::Free)) {
                controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Orbit), std::memory_order_relaxed);
            }
            pendingRealisticHeroFrame = true;
        } else {
            pendingRealisticHeroFrame = false;
            camera->setChaseOffset(opt.chaseDistance, 14.0, 180.0);
            camera->zoom(300.0);
        }

        pendingRestartCameraRestore = false;
        pendingRestartFollowCallsign.clear();
        pendingRestartEnvSync = false;
        cameraDirector.setSuppressInitialFocus(false);
        beginSceneLoadingCurtain(parentMeta.id, parentMeta.title, false, true, false);
        activeParentScenarioId = parentMeta.id;
        activeChildFsrecPath = verifiedFsrec.string();
        activeExecCtx.isDerivedReplay = true;
        activeExecCtx.scenarioId = parentMeta.id;
        activeExecCtx.scenarioTitle = parentMeta.title;
        activeExecCtx.childRunId = verifiedRunId;
        activeExecCtx.seed = runSeed;
        activeExecCtx.hasSeed = (runSeed != 0u);
        activeExecCtx.isRecordingDerived = false;
        gui->setExecutionContext(activeExecCtx);
        gui->setDebriefEvents(session->debriefEvents());
        gui->setReplayChapters(std::move(chapters));

        session->onSceneReady(false);
        scenarioHub->setSimulationRunning(true);
        refreshScenarioRegistry();
        scenarioHub->setActiveScenario("", "衍生回放：" + parentMeta.title + " / " + verifiedRunId);
        if (controls->plan2DockMode.load(std::memory_order_relaxed)) {
            const int prevActiveTab = controls->activeWorkspaceTab.load(std::memory_order_relaxed);
            const int prevLeftTab = controls->leftActivityTab.load(std::memory_order_relaxed);
            const bool keepCodeDock = (prevActiveTab > 0 && prevLeftTab == 1);
            scenarioHub->openScenarioWorkspaceTab(parentMeta.id, true, keepCodeDock);
            const std::string activeFile = scenarioHub->activeOpenFilePath();
            ensureProjectFileLoaded(parentMeta.id, activeFile);
            syncWatchedFileBaseline(parentMeta.id, activeFile);
        } else {
            scenarioHub->setOpen(false);
        }
        publishMcpStatusSnapshot();
        return true;
    };

    auto toggleDerivedRecording = [&](const std::string& scenarioIdHint, std::optional<bool> explicitTarget) {
        const std::string targetId = !scenarioIdHint.empty() ? scenarioIdHint
            : !activeParentScenarioId.empty() ? activeParentScenarioId
                                              : currentOpenScenarioId();
        if (targetId.empty() || !app::ViewerControlServer::isValidScenarioId(targetId)) return;

        const bool curRec = (!isReplay && liveRunner.isRunning() && liveRunner.recordingDerivedReplay());
        const bool wantRec = explicitTarget.has_value() ? *explicitTarget : !curRec;
        std::string launchErr;
        if (curRec && !wantRec) {
            liveRunner.stop(1200);
            refreshScenarioRegistry();
            if (!launchLivePythonScenario(targetId, -1, false, "", true, launchErr, false, true)) {
                scenarioHub->setConsoleOutput("[error] 停止录制并恢复实时推演失败: " + launchErr, true);
                scenarioHub->setStatusMessage("恢复实时推演失败：" + launchErr, true);
            } else {
                scenarioHub->setConsoleOutput("[workbench] 已停止录制并将衍生回放写入 scenarios/" + targetId + "/runs/", false);
            }
        } else if (wantRec) {
            if (!launchLivePythonScenario(targetId, -1, true, "", true, launchErr, false, true)) {
                scenarioHub->setConsoleOutput("[error] 开启衍生回放录制失败: " + launchErr, true);
                scenarioHub->setStatusMessage("开启录制失败：" + launchErr, true);
            } else {
                scenarioHub->setConsoleOutput("[workbench] 已开启实时衍生回放录制 -> scenarios/" + targetId + "/runs/", false);
            }
        }
    };

    syncWatchedFileBaseline(currentOpenScenarioId(), scenarioHub->activeOpenFilePath());
    publishMcpStatusSnapshot();

    bool applyHotUpdateOnExit = false;
    bool splashMarkedReady = false;
    bool skipNextDiagStutterSample = false;
    std::uint64_t renderedFrameCount = 0;
    double lastDiagCtxSyncWallS = -10.0;
    double lastSysUiSyncWallS = -10.0;
    std::string lastPythonConsoleText;

    auto displayPathNameUtf8 = [](const std::filesystem::path& p) -> std::string {
#ifdef _WIN32
        const std::wstring ws = p.filename().empty() ? p.wstring() : p.filename().wstring();
        if (ws.empty()) return {};
        const int needed = ::WideCharToMultiByte(CP_UTF8, 0, ws.data(), static_cast<int>(ws.size()),
                                                 nullptr, 0, nullptr, nullptr);
        if (needed <= 0) return p.filename().string();
        std::string out(static_cast<std::size_t>(needed), '\0');
        ::WideCharToMultiByte(CP_UTF8, 0, ws.data(), static_cast<int>(ws.size()),
                              out.data(), needed, nullptr, nullptr);
        return out;
#else
        return p.filename().empty() ? p.string() : p.filename().string();
#endif
    };

    auto importScenarioPathsAndRefresh = [&](const std::vector<std::filesystem::path>& paths, bool fromDragDrop) {
        if (paths.empty()) return;
        std::size_t okCount = 0u;
        std::size_t failCount = 0u;
        std::size_t renamedCount = 0u;
        std::string lastId;
        std::string lastTitle;
        std::string firstErr;
        for (const auto& srcPath : paths) {
            app::ScenarioImportResult impRes{};
            std::string impErr;
            if (app::importScenarioPackage(srcPath, resolvedScenariosDir, pythonExe, impRes, impErr)) {
                ++okCount;
                if (impRes.renamedForCollision) ++renamedCount;
                lastId = impRes.scenarioId;
                lastTitle = impRes.title;
                scenarioHub->setConsoleOutput(
                    "[scenario] 已导入场景：" + impRes.title + " -> scenarios/" + impRes.scenarioId +
                    "/" + impRes.entryFile + "（共 " + std::to_string(impRes.fileCount) + " 个文件）", false);
                LOG_INFO("scenario") << "Imported scenario (" << (fromDragDrop ? "drag-drop" : "dialog")
                                     << "): id=" << impRes.scenarioId
                                     << " files=" << impRes.fileCount
                                     << " renamed=" << (impRes.renamedForCollision ? "yes" : "no");
            } else {
                ++failCount;
                if (firstErr.empty()) {
                    firstErr = displayPathNameUtf8(srcPath) + "：" + impErr;
                }
                LOG_WARN("scenario") << "Import failed for " << displayPathNameUtf8(srcPath) << ": " << impErr;
            }
        }
        if (okCount > 0u) {
            refreshScenarioRegistry();
            scenarioHub->selectScenarioById(lastId);
            syncWatchedFileBaseline(lastId, scenarioHub->activeOpenFilePath());
            if (controls->plan2DockMode.load(std::memory_order_relaxed) &&
                controls->activeWorkspaceTab.load(std::memory_order_relaxed) != 0 &&
                !liveRunner.isRunning() && !isReplay) {
                controls->activeWorkspaceTab.store(0, std::memory_order_relaxed);
            }
            std::string msg;
            if (okCount == 1u && failCount == 0u) {
                msg = std::string(fromDragDrop ? "已拖拽导入场景：" : "已导入场景：") +
                      lastTitle + " (" + lastId + ")";
                if (renamedCount > 0u) msg += "（重名已自动编号）";
            } else {
                msg = std::string(fromDragDrop ? "已拖拽导入 " : "已导入 ") +
                      std::to_string(okCount) + " 个场景";
                if (renamedCount > 0u) msg += "（含自动编号）";
                if (failCount > 0u) msg += "，" + std::to_string(failCount) + " 个失败：" + firstErr;
            }
            scenarioHub->setStatusMessage(msg, failCount > 0u);
        } else if (failCount > 0u) {
            scenarioHub->setStatusMessage("导入失败：" + firstErr, true);
            scenarioHub->setConsoleOutput("[error] 导入场景失败：" + firstErr, true);
        }
    };

    auto syncDiagRuntimeContext = [&](double simTimeNow, std::size_t entCount, std::size_t carCount,
                                      const std::string& focusedLabel, double camDistNow) {
        const auto uSnap = hotUpdater.snapshot();
        app::DiagnosticRuntimeContext dCtx{};
        dCtx.version = uSnap.localVersion;
        dCtx.releaseId = uSnap.localReleaseId;
        dCtx.buildNumber = uSnap.localBuildNumber;
        dCtx.gitCommit = uSnap.localGitCommit;
        dCtx.isStandaloneInstall = uSnap.isStandaloneInstall;
        dCtx.gpuName = gpuDeviceName;
        const VkExtent2D rExt = viewer.renderExtent();
        dCtx.renderWidth = rExt.width;
        dCtx.renderHeight = rExt.height;
        dCtx.activeScenarioId = currentOpenScenarioId();
        if (!dCtx.activeScenarioId.empty()) {
            for (const auto& s : scenarioHub->liveScenarios()) {
                if (s.id == dCtx.activeScenarioId) {
                    dCtx.activeScenarioTitle = s.title;
                    break;
                }
            }
        }
        dCtx.simTimeS = simTimeNow;
        dCtx.seed = activeExecCtx.hasSeed ? activeExecCtx.seed : 0u;
        dCtx.viewMode = (controls->viewMode.load(std::memory_order_relaxed) == static_cast<int>(ui::ViewMode::Tacview))
            ? "tacview" : "realistic";
        const int wp = controls->weatherPreset.load(std::memory_order_relaxed);
        dCtx.weather = (wp < 0) ? activeDefaultWeather : std::string(ui::weatherPresetCode(wp));
        dCtx.seaState = controls->seaState.load(std::memory_order_relaxed);
        dCtx.entityCount = entCount;
        dCtx.carrierCount = carCount;
        dCtx.focusedEntity = focusedLabel;
        dCtx.cameraDistM = camDistNow;
        dCtx.pythonConsoleText = lastPythonConsoleText;
        dCtx.runtimeEventLines = scenarioHub->recentRuntimeLogLines(400);
        dCtx.entitySummaryLines = scenarioHub->activeEntitySummaryLines();
        diagUploader.updateContext(dCtx);
    };

    while (viewer.active() && !controls->quit.load(std::memory_order_relaxed)) {
        wallSeconds += viewer.frameSeconds();

        // Finalize deferred background cloud/ocean GPU compilation once the background CPU prep is ready
        // (never blocks the UI thread so the Scene Loading Curtain paints immediately and stays animated!).
        if (cloudsPrepPending) {
            const bool needNow = (controls->activeWorkspaceTab.load(std::memory_order_relaxed) > 0);
            const bool bgDone = !cloudsPrepFuture.valid() ||
                (cloudsPrepFuture.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready);
            if (bgDone && (needNow || renderedFrameCount >= 2u)) {
                try {
                    if (cloudsPrepFuture.valid()) cloudsPrepFuture.get();
                    clouds.finalizeGpu([&viewer](vsg::ref_ptr<vsg::Node> node) { return viewer.compile(node); });
                } catch (const std::exception& error) {
                    LOG_ERROR("viewer") << "deferred cloud/sea initialization failed: " << error.what();
                }
                cloudsPrepPending = false;
            }
        }
        ++renderedFrameCount;

        // 0. Live Python Runner Console, Status File Empty-Globe Poll, External Disk Sync, Workbench Actions & MCP
        {
            std::string consoleText;
            bool consoleErr = false;
            if (liveRunner.pollConsole(seenConsoleRevision, consoleText, consoleErr)) {
                lastPythonConsoleText = consoleText;
                scenarioHub->setConsoleOutput(consoleText, consoleErr);
                if (consoleErr || consoleText.find("Traceback (most recent call last):") != std::string::npos) {
                    syncDiagRuntimeContext(controls->simTime.load(std::memory_order_relaxed), 0, 0, "", 0.0);
                    diagUploader.notifyPythonScenarioError("live scenario console traceback/error");
                }
            }
            int runnerExitCode = 0;
            if (liveRunner.checkExited(&runnerExitCode)) {
                if (liveRunner.pollConsole(seenConsoleRevision, consoleText, consoleErr)) {
                    lastPythonConsoleText = consoleText;
                    scenarioHub->setConsoleOutput(consoleText, consoleErr);
                }
                if (runnerExitCode != 0) {
                    syncDiagRuntimeContext(controls->simTime.load(std::memory_order_relaxed), 0, 0, "", 0.0);
                    diagUploader.notifyPythonScenarioError("live runner exited with code " + std::to_string(runnerExitCode));
                }
                refreshScenarioRegistry();
                publishMcpStatusSnapshot();
            }
        }
        const bool liveMirrorAttached = (!isReplay && session && session->liveMirror() != nullptr && session->liveMirror()->valid());
        if (!isReplay && liveRunner.isRunning() && !liveMirrorAttached && (wallSeconds - lastRunnerStatusPollWallS >= 0.25)) {
            lastRunnerStatusPollWallS = wallSeconds;
            const std::filesystem::path stPath = liveRunner.statusFilePath();
            std::string stText;
            if (!stPath.empty() && readTextFileUtf8(stPath, stText)) {
                try {
                    const core::Json stDoc = core::Json::parse(stText, stPath.string());
                    const bool published = stDoc.boolean("published", false) || stDoc.string("state", "") == "running";
                    if (published) {
                        const bool emptyGlobe = stDoc.boolean("empty_globe", false);
                        const int entCount = static_cast<int>(stDoc.number("entity_count", -1.0));
                        const int carCount = static_cast<int>(stDoc.number("carrier_count", 0.0));
                        runnerReportsEmptyGlobe = emptyGlobe || (entCount == 0 && carCount == 0);
                    }
                } catch (...) {
                }
            }
        }
        if (wallSeconds - lastDiskSyncWallS >= 0.5) {
            lastDiskSyncWallS = wallSeconds;
            const std::string watchSid = currentOpenScenarioId();
            const std::string watchRel = resolveProjectRelPath(watchSid, scenarioHub->activeOpenFilePath());
            if (watchSid != watchedScriptId || watchRel != watchedRelFile) {
                syncWatchedFileBaseline(watchSid, watchRel);
            } else if (!watchedScriptPath.empty()) {
                std::error_code ec;
                if (std::filesystem::is_regular_file(watchedScriptPath, ec)) {
                    const auto mtime = std::filesystem::last_write_time(watchedScriptPath, ec);
                    if (!ec && (!hasWatchedScriptMtime || mtime != watchedScriptMtime)) {
                        watchedScriptMtime = mtime;
                        hasWatchedScriptMtime = true;
                        std::string diskCode;
                        if (readTextFileUtf8(watchedScriptPath, diskCode)) {
                            scenarioHub->setProjectFileContent(watchSid, watchRel, diskCode);
                            const std::filesystem::path entryPath =
                                app::ViewerControlServer::resolveEntryScript(resolvedScenariosDir / watchSid);
                            if (!entryPath.empty() && entryPath.filename().string() == watchRel) {
                                scenarioHub->updateScenarioCodeExternal(watchSid, diskCode);
                            }
                            refreshScenarioRegistry();
                        }
                    }
                }
            }
        }
        if (wallSeconds - lastMcpStatusWallS >= 0.25) {
            publishMcpStatusSnapshot();
        }
        if (scenarioHub->takeRefreshRequest()) {
            refreshScenarioRegistry();
            syncWatchedFileBaseline(currentOpenScenarioId(), scenarioHub->activeOpenFilePath());
        }

        // Drain queued WorkbenchActions in FIFO order (supports paired actions like SaveProjectFile + RunLiveScenario).
        {
            std::vector<ui::WorkbenchAction> drainedActions;
            for (ui::WorkbenchAction a; scenarioHub->takeWorkbenchAction(a);) {
                drainedActions.push_back(std::move(a));
            }
            const bool plan2Mode = controls->plan2DockMode.load(std::memory_order_relaxed);
            for (std::size_t ai = 0; ai < drainedActions.size(); ++ai) {
                const auto& wbAct = drainedActions[ai];
                switch (wbAct.kind) {
                case ui::WorkbenchAction::Kind::CreateScenario: {
                    const std::string newId = !wbAct.newScenarioId.empty() ? wbAct.newScenarioId : wbAct.scenarioId;
                    std::string ioErr;
                    if (!app::ViewerControlServer::isValidScenarioId(newId)) {
                        scenarioHub->setStatusMessage("新建失败：非法场景 ID '" + newId + "'", true);
                    } else {
                        const std::string codeToWrite = !wbAct.pythonCode.empty()
                            ? wbAct.pythonCode
                            : app::ViewerControlServer::makeBlankScenarioSource(newId);
                        const std::filesystem::path targetScript = resolvedScenariosDir / newId / "main.py";
                        if (writeTextFileAtomic(targetScript, codeToWrite, ioErr)) {
                            std::error_code ec;
                            std::filesystem::create_directories(resolvedScenariosDir / newId / "runs", ec);
                            refreshScenarioRegistry();
                            scenarioHub->selectScenarioById(newId);
                            syncWatchedFileBaseline(newId, "main.py");
                            scenarioHub->setStatusMessage("已新建实时场景：" + newId, false);
                            scenarioHub->setConsoleOutput("[workbench] 已创建 scenarios/" + newId + "/main.py", false);
                            if (plan2Mode) {
                                scenarioHub->openScenarioWorkspaceTab(newId, true, true);
                                std::string launchErr;
                                if (!launchLivePythonScenario(newId, -1, false, "", true, launchErr, true)) {
                                    scenarioHub->setConsoleOutput("[error] 启动空场景实时地球失败: " + launchErr, true);
                                    scenarioHub->setStatusMessage("启动失败：" + launchErr, true);
                                }
                            }
                        } else {
                            scenarioHub->setStatusMessage("新建失败：" + ioErr, true);
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::CloneScenario: {
                    const std::string newId = wbAct.newScenarioId;
                    std::string ioErr;
                    if (!app::ViewerControlServer::isValidScenarioId(newId)) {
                        scenarioHub->setStatusMessage("克隆失败：非法目标 ID '" + newId + "'", true);
                    } else {
                        const std::filesystem::path srcDir = !wbAct.scenarioId.empty()
                            ? (resolvedScenariosDir / wbAct.scenarioId)
                            : std::filesystem::path{};
                        const std::filesystem::path srcEntry = !srcDir.empty()
                            ? app::ViewerControlServer::resolveEntryScript(srcDir)
                            : std::filesystem::path{};
                        const std::string entryName = !srcEntry.empty() ? srcEntry.filename().string() : std::string("main.py");
                        std::string codeToWrite = wbAct.pythonCode;
                        if (codeToWrite.empty() && !srcEntry.empty()) {
                            (void)readTextFileUtf8(srcEntry, codeToWrite);
                        }
                        if (codeToWrite.empty()) {
                            codeToWrite = app::ViewerControlServer::makeBlankScenarioSource(newId);
                        }
                        const std::filesystem::path dstDir = resolvedScenariosDir / newId;
                        bool ok = writeTextFileAtomic(dstDir / entryName, codeToWrite, ioErr);
                        if (ok && !srcDir.empty()) {
                            for (const auto& rel : app::ViewerControlServer::listProjectFiles(srcDir)) {
                                if (rel == entryName) continue;
                                std::string normRel;
                                if (!app::ViewerControlServer::isSafeProjectRelativePath(rel, normRel)) continue;
                                std::string extraBody;
                                if (readTextFileUtf8(srcDir / std::filesystem::path(normRel), extraBody)) {
                                    if (!writeTextFileAtomic(dstDir / std::filesystem::path(normRel), extraBody, ioErr)) {
                                        ok = false;
                                        break;
                                    }
                                }
                            }
                        }
                        if (ok) {
                            std::error_code ec;
                            std::filesystem::create_directories(dstDir / "runs", ec);
                            refreshScenarioRegistry();
                            scenarioHub->selectScenarioById(newId);
                            syncWatchedFileBaseline(newId, entryName);
                            scenarioHub->setStatusMessage("已克隆场景：" + newId, false);
                            scenarioHub->setConsoleOutput("[workbench] 已克隆至 scenarios/" + newId + "/" + entryName, false);
                        } else {
                            scenarioHub->setStatusMessage("克隆失败：" + ioErr, true);
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::SelectProjectFile: {
                    std::string normRel, pathErr;
                    if (!app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId) ||
                        !app::ViewerControlServer::isSafeProjectRelativePath(wbAct.relFilePath, normRel, &pathErr)) {
                        scenarioHub->setStatusMessage("打开文件失败：" + (pathErr.empty() ? "非法路径" : pathErr), true);
                    } else {
                        const std::filesystem::path fullPath =
                            resolvedScenariosDir / wbAct.scenarioId / std::filesystem::path(normRel);
                        std::string content;
                        if (readTextFileUtf8(fullPath, content)) {
                            scenarioHub->setProjectFileContent(wbAct.scenarioId, normRel, content);
                            syncWatchedFileBaseline(wbAct.scenarioId, normRel);
                        } else {
                            scenarioHub->setStatusMessage("读取文件失败：" + normRel, true);
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::CreateProjectFile: {
                    std::string normRel, pathErr, ioErr;
                    if (!app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId) ||
                        !app::ViewerControlServer::isSafeProjectRelativePath(wbAct.relFilePath, normRel, &pathErr)) {
                        scenarioHub->setStatusMessage("新建文件失败：" + (pathErr.empty() ? "非法路径" : pathErr), true);
                    } else {
                        const std::filesystem::path fullPath =
                            resolvedScenariosDir / wbAct.scenarioId / std::filesystem::path(normRel);
                        if (writeTextFileAtomic(fullPath, wbAct.pythonCode, ioErr)) {
                            refreshScenarioRegistry();
                            scenarioHub->setProjectFileContent(wbAct.scenarioId, normRel, wbAct.pythonCode);
                            syncWatchedFileBaseline(wbAct.scenarioId, normRel);
                            scenarioHub->setStatusMessage("已新建文件：" + wbAct.scenarioId + "/" + normRel, false);
                            scenarioHub->setConsoleOutput("[workbench] 已创建 scenarios/" + wbAct.scenarioId + "/" + normRel, false);
                        } else {
                            scenarioHub->setStatusMessage("新建文件失败：" + ioErr, true);
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::SaveProjectFile:
                case ui::WorkbenchAction::Kind::SaveScenarioCode: {
                    std::string ioErr, pathErr, normRel;
                    if (!app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId)) {
                        scenarioHub->setStatusMessage("保存失败：非法场景 ID", true);
                    } else {
                        bool pathValid = false;
                        if (!wbAct.relFilePath.empty()) {
                            pathValid = app::ViewerControlServer::isSafeProjectRelativePath(wbAct.relFilePath, normRel, &pathErr);
                        } else {
                            normRel = resolveProjectRelPath(wbAct.scenarioId, {});
                            pathValid = !normRel.empty();
                        }
                        if (!pathValid) {
                            scenarioHub->setStatusMessage("保存失败：" + (pathErr.empty() ? "非法文件路径" : pathErr), true);
                        } else {
                            const std::filesystem::path targetPath =
                                resolvedScenariosDir / wbAct.scenarioId / std::filesystem::path(normRel);
                            if (writeTextFileAtomic(targetPath, wbAct.pythonCode, ioErr)) {
                                syncWatchedFileBaseline(wbAct.scenarioId, normRel);
                                refreshScenarioRegistry();
                                scenarioHub->setProjectFileContent(wbAct.scenarioId, normRel, wbAct.pythonCode);
                                scenarioHub->setStatusMessage("已保存：" + wbAct.scenarioId + "/" + normRel, false);
                                scenarioHub->setConsoleOutput("[workbench] 已保存 scenarios/" + wbAct.scenarioId + "/" + normRel, false);
                            } else {
                                scenarioHub->setStatusMessage("保存失败：" + ioErr, true);
                            }
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::DeleteProjectFile: {
                    std::string normRel, pathErr;
                    if (!app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId) ||
                        !app::ViewerControlServer::isSafeProjectRelativePath(wbAct.relFilePath, normRel, &pathErr)) {
                        scenarioHub->setStatusMessage("删除文件失败：" + (pathErr.empty() ? "非法路径" : pathErr), true);
                    } else {
                        const std::filesystem::path projDir = resolvedScenariosDir / wbAct.scenarioId;
                        const std::filesystem::path entryPath = app::ViewerControlServer::resolveEntryScript(projDir);
                        const std::string entryName = !entryPath.empty() ? entryPath.filename().string() : std::string("main.py");
                        if (normRel == entryName) {
                            scenarioHub->setStatusMessage("禁止删除入口脚本：" + entryName, true);
                        } else {
                            std::error_code ec;
                            const std::filesystem::path targetPath = projDir / std::filesystem::path(normRel);
                            if (std::filesystem::remove(targetPath, ec) && !ec) {
                                refreshScenarioRegistry();
                                syncWatchedFileBaseline(currentOpenScenarioId(), scenarioHub->activeOpenFilePath());
                                scenarioHub->setStatusMessage("已删除文件：" + wbAct.scenarioId + "/" + normRel, false);
                                scenarioHub->setConsoleOutput("[workbench] 已删除 scenarios/" + wbAct.scenarioId + "/" + normRel, false);
                            } else {
                                scenarioHub->setStatusMessage("删除文件失败：" + (ec ? ec.message() : normRel), true);
                            }
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::DeleteScenario: {
                    if (!app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId)) {
                        scenarioHub->setStatusMessage("删除失败：非法场景 ID", true);
                    } else {
                        if (!isReplay && liveRunner.isRunning() && liveRunner.scenarioId() == wbAct.scenarioId) {
                            liveRunner.stop(600);
                            activeExecCtx = ui::MonitorGui::ExecutionContext{};
                            gui->setExecutionContext(activeExecCtx);
                            if (plan2Mode) {
                                controls->emptyEarthActive.store(true, std::memory_order_relaxed);
                                emptyEarthFramed = false;
                            }
                        }
                        if (activeParentScenarioId == wbAct.scenarioId) {
                            activeParentScenarioId.clear();
                        }
                        std::error_code ec;
                        std::filesystem::remove_all(resolvedScenariosDir / wbAct.scenarioId, ec);
                        if (ec) {
                            scenarioHub->setStatusMessage("删除失败：" + ec.message(), true);
                        } else {
                            refreshScenarioRegistry();
                            syncWatchedFileBaseline(currentOpenScenarioId(), scenarioHub->activeOpenFilePath());
                            scenarioHub->setStatusMessage("已删除场景及全部衍生回放：" + wbAct.scenarioId, false);
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::DeleteChildRun: {
                    std::string delErr;
                    const std::filesystem::path targetFsrec = resolvedScenariosDir / wbAct.scenarioId / "runs" / (wbAct.childRunId + ".fsrec");
                    if (isReplay && !activeChildFsrecPath.empty()) {
                        std::error_code ec;
                        if (std::filesystem::weakly_canonical(activeChildFsrecPath, ec) ==
                            std::filesystem::weakly_canonical(targetFsrec, ec)) {
                            session->stop();
                            session = std::make_unique<app::LiveMirrorSessionSource>(
                                slots, plan2Mode ? "__plan2_idle__" : "", "实时场景工作台");
                            isReplay = false;
                            activeChildFsrecPath.clear();
                            activeExecCtx = ui::MonitorGui::ExecutionContext{};
                            gui->setExecutionContext(activeExecCtx);
                            resetForSessionSwap();
                        }
                    }
                    if (deleteChildRunAndSidecars(resolvedScenariosDir, wbAct.scenarioId, wbAct.childRunId, delErr)) {
                        refreshScenarioRegistry();
                        scenarioHub->setStatusMessage("已删除衍生回放：" + wbAct.childRunId, false);
                    } else {
                        scenarioHub->setStatusMessage("删除衍生回放失败：" + delErr, true);
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::OpenProjectExternalDir:
                case ui::WorkbenchAction::Kind::OpenExternalEditor: {
                    if (app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId)) {
                        const std::filesystem::path projectDir = resolvedScenariosDir / wbAct.scenarioId;
                        std::filesystem::path activeFilePath;
                        if (!wbAct.relFilePath.empty()) {
                            std::string normRel;
                            if (app::ViewerControlServer::isSafeProjectRelativePath(wbAct.relFilePath, normRel)) {
                                activeFilePath = projectDir / std::filesystem::path(normRel);
                            }
                        }
                        std::string editorName, edErr;
                        if (app::LivePythonRunner::openExternalEditorConfigured(
                                projectDir, activeFilePath, std::max(1, wbAct.editorLine),
                                scenarioHub->externalEditorPath(), scenarioHub->externalEditorArgs(),
                                editorName, edErr)) {
                            syncWatchedFileBaseline(wbAct.scenarioId, scenarioHub->activeOpenFilePath());
                            scenarioHub->setStatusMessage("已使用 " + editorName + " 打开项目（保存后自动同步）", false);
                            scenarioHub->setConsoleOutput("[editor] 已通过 " + editorName + " 打开 " +
                                (activeFilePath.empty() ? projectDir.string() : activeFilePath.string()), false);
                        } else {
                            scenarioHub->setStatusMessage("外部编辑器打开失败：" + edErr, true);
                            scenarioHub->setConsoleOutput("[error] " + edErr, true);
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::BrowseExternalEditor: {
                    std::string pickedPath;
                    if (app::LivePythonRunner::browseExternalEditorExecutable(pickedPath)) {
                        scenarioHub->setExternalEditorDraftPath(pickedPath);
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::SaveExternalEditorConfig: {
                    savedPrefs.externalEditorPath = wbAct.editorPath;
                    savedPrefs.externalEditorArgs = wbAct.editorArgs;
                    lastObservedPrefs.externalEditorPath = wbAct.editorPath;
                    lastObservedPrefs.externalEditorArgs = wbAct.editorArgs;
                    if (persistPrefs) {
                        (void)ui::saveViewerPrefs(prefsPath, savedPrefs);
                        prefsDirty = false;
                    }
                    scenarioHub->setStatusMessage(
                        wbAct.editorPath.empty() ? "外部编辑器已恢复自动检测" : ("已配置外部编辑器：" + wbAct.editorPath), false);
                    break;
                }
                case ui::WorkbenchAction::Kind::CancelSceneLoading: {
                    clearSceneLoadingCurtain();
                    liveRunner.stop(600);
                    session->stop();
                    scenarioLoader.stop();
                    session = std::make_unique<app::LiveMirrorSessionSource>(
                        slots, plan2Mode ? "__plan2_idle__" : "", "实时场景工作台");
                    isReplay = false;
                    isDemo = false;
                    activeParentScenarioId.clear();
                    activeChildFsrecPath.clear();
                    activeExecCtx = ui::MonitorGui::ExecutionContext{};
                    gui->setExecutionContext(activeExecCtx);
                    resetForSessionSwap();
                    scenarioHub->setActiveScenario("", "已取消加载");
                    scenarioHub->setSimulationRunning(false);
                    if (plan2Mode) {
                        controls->activeWorkspaceTab.store(0, std::memory_order_relaxed);
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::ToggleRecordDerived: {
                    controls->toggleRecordDerivedRequested.store(false, std::memory_order_relaxed);
                    toggleDerivedRecording(wbAct.scenarioId, wbAct.recordDerivedReplay);
                    break;
                }
                case ui::WorkbenchAction::Kind::SwitchWorkspaceTab: {
                    if (wbAct.scenarioId.empty()) {
                        clearSceneLoadingCurtain();
                        // Exiting/closing the active scenario tab MUST stop live simulation computation immediately!
                        const bool wasActive = liveRunner.isRunning() || isReplay || isDemo || !activeParentScenarioId.empty();
                        liveRunner.stop(900);
                        session->stop();
                        scenarioLoader.stop();
                        session = std::make_unique<app::LiveMirrorSessionSource>(
                            slots, plan2Mode ? "__plan2_idle__" : "", "实时场景工作台");
                        isReplay = false;
                        isDemo = false;
                        activeParentScenarioId.clear();
                        activeChildFsrecPath.clear();
                        activeExecCtx = ui::MonitorGui::ExecutionContext{};
                        gui->setExecutionContext(activeExecCtx);
                        carrierTrack.clear();
                        resetForSessionSwap();
                        runnerReportsEmptyGlobe = false;
                        scenarioHub->setActiveScenario("", "");
                        scenarioHub->setSimulationRunning(false);
                        scenarioHub->setActiveCarriers({});
                        scenarioHub->setActiveVehicleRoster({}, -1);
                        scenarioHub->setAerialRefuelTelemetry({});
                        if (plan2Mode) {
                            controls->emptyEarthActive.store(true, std::memory_order_relaxed);
                            emptyEarthFramed = false;
                        }
                        if (wasActive) {
                            scenarioHub->appendLogLine(0.0, "已关闭场景，实时物理计算已停止。", 0);
                            refreshScenarioRegistry();
                            publishMcpStatusSnapshot();
                        }
                        syncWatchedFileBaseline(currentOpenScenarioId(), scenarioHub->activeOpenFilePath());
                        break;
                    }
                    // Look ahead: if ReplayChildRun or RunLiveScenario for this scenario follows in the same frame,
                    // defer execution to that action instead of spawning and immediately tearing down a runner.
                    bool supersededInBatch = false;
                    for (std::size_t aj = ai + 1; aj < drainedActions.size(); ++aj) {
                        const auto& nextAct = drainedActions[aj];
                        if ((nextAct.kind == ui::WorkbenchAction::Kind::RunLiveScenario ||
                             nextAct.kind == ui::WorkbenchAction::Kind::ReplayChildRun) &&
                            nextAct.scenarioId == wbAct.scenarioId) {
                            supersededInBatch = true;
                            break;
                        }
                    }
                    const std::string activeFile = scenarioHub->activeOpenFilePath();
                    ensureProjectFileLoaded(wbAct.scenarioId, activeFile);
                    syncWatchedFileBaseline(wbAct.scenarioId, activeFile);
                    if (supersededInBatch) break;
                    if (!isReplay && liveRunner.isRunning() && liveRunner.scenarioId() == wbAct.scenarioId) {
                        break;
                    }
                    std::string launchErr;
                    if (!launchLivePythonScenario(wbAct.scenarioId, -1, false, "", true, launchErr)) {
                        scenarioHub->setConsoleOutput("[error] 切换工作区场景失败: " + launchErr, true);
                        scenarioHub->setStatusMessage("切换失败：" + launchErr, true);
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::RunLiveScenario: {
                    controls->restartLiveRequested.store(false, std::memory_order_relaxed);
                    if (!plan2Mode && !wbAct.pythonCode.empty() && app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId)) {
                        std::string saveErr;
                        const std::string entryRel = resolveProjectRelPath(wbAct.scenarioId, {});
                        const std::filesystem::path scriptPath = resolvedScenariosDir / wbAct.scenarioId / entryRel;
                        if (writeTextFileAtomic(scriptPath, wbAct.pythonCode, saveErr)) {
                            syncWatchedFileBaseline(wbAct.scenarioId, entryRel);
                        }
                    }
                    std::string launchErr;
                    const bool isSameActiveScenarioReload =
                        !activeParentScenarioId.empty() &&
                        wbAct.scenarioId == activeParentScenarioId &&
                        controls->activeWorkspaceTab.load(std::memory_order_relaxed) > 0;
                    if (!launchLivePythonScenario(wbAct.scenarioId, wbAct.seed, wbAct.recordDerivedReplay, "", false, launchErr,
                                                  false, isSameActiveScenarioReload)) {
                        scenarioHub->setConsoleOutput("[error] 启动实时计算失败: " + launchErr, true);
                        scenarioHub->setStatusMessage("启动失败：" + launchErr, true);
                        if (!plan2Mode) scenarioHub->setOpen(true);
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::ReplayChildRun: {
                    std::string repErr;
                    if (!launchChildReplay(wbAct.scenarioId, wbAct.childRunId, wbAct.fsrecPath, repErr)) {
                        scenarioHub->setConsoleOutput("[error] 加载衍生回放失败: " + repErr, true);
                        scenarioHub->setStatusMessage("回放失败：" + repErr, true);
                        if (!plan2Mode) scenarioHub->setOpen(true);
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::CheckForUpdates: {
                    hotUpdater.checkForUpdatesAsync(false);
                    break;
                }
                case ui::WorkbenchAction::Kind::StartHotUpdateDownload: {
                    (void)hotUpdater.startDownloadAndStageAsync();
                    break;
                }
                case ui::WorkbenchAction::Kind::CancelHotUpdateDownload: {
                    hotUpdater.cancelDownload();
                    break;
                }
                case ui::WorkbenchAction::Kind::ApplyHotUpdateAndRestart: {
                    applyHotUpdateOnExit = true;
                    controls->quit.store(true, std::memory_order_relaxed);
                    break;
                }
                case ui::WorkbenchAction::Kind::UploadDiagnosticLog: {
                    (void)diagUploader.uploadBundleAsync("manual", wbAct.note);
                    break;
                }
                case ui::WorkbenchAction::Kind::ToggleAutoUploadLogs: {
                    diagUploader.setAutoUploadEnabled(wbAct.flag);
                    break;
                }
                case ui::WorkbenchAction::Kind::OpenLocalLogsDir: {
#ifdef _WIN32
                    const std::filesystem::path logDir = platform::logsDir();
                    std::error_code mkEc;
                    std::filesystem::create_directories(logDir, mkEc);
                    ShellExecuteW(nullptr, L"open", logDir.wstring().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
#endif
                    break;
                }
                case ui::WorkbenchAction::Kind::CheckOfflineMapsPack: {
                    offlineMaps.checkPackAsync(false);
                    break;
                }
                case ui::WorkbenchAction::Kind::StartOfflineMapsDownload: {
                    (void)offlineMaps.startDownloadAndInstallAsync();
                    break;
                }
                case ui::WorkbenchAction::Kind::CancelOfflineMapsDownload: {
                    offlineMaps.cancelActiveTask();
                    break;
                }
                case ui::WorkbenchAction::Kind::OpenLocalMapsDir: {
#ifdef _WIN32
                    std::error_code mkEc;
                    std::filesystem::create_directories(resolvedMapsDir, mkEc);
                    ShellExecuteW(nullptr, L"open", resolvedMapsDir.wstring().c_str(), nullptr, nullptr, SW_SHOWNORMAL);
#endif
                    break;
                }
                case ui::WorkbenchAction::Kind::ExportScenario: {
                    if (!app::ViewerControlServer::isValidScenarioId(wbAct.scenarioId)) {
                        scenarioHub->setStatusMessage("导出失败：非法场景 ID", true);
                    } else {
                        std::filesystem::path savePath;
                        const bool picked = app::browseExportScenarioPackagePath(
                            viewer.nativeWindowHandle(), wbAct.scenarioId + ".fsimscene", savePath);
                        skipNextDiagStutterSample = true;
                        if (picked) {
                            app::ScenarioExportResult expRes{};
                            std::string expErr;
                            if (app::exportScenarioPackage(resolvedScenariosDir, wbAct.scenarioId, savePath,
                                                           pythonExe, FSIM_VERSION_STRING, expRes, expErr)) {
                                const std::string fileName = displayPathNameUtf8(expRes.packagePath);
                                scenarioHub->setStatusMessage(
                                    "已导出场景包：" + fileName + "（" + std::to_string(expRes.fileCount) + " 个文件）",
                                    false);
                                scenarioHub->setConsoleOutput(
                                    "[scenario] 已导出 " + wbAct.scenarioId + " -> " + fileName +
                                    "（" + std::to_string(expRes.fileCount) + " 个文件）", false);
                            } else {
                                scenarioHub->setStatusMessage("导出失败：" + expErr, true);
                                scenarioHub->setConsoleOutput("[error] 导出场景包失败：" + expErr, true);
                            }
                        }
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::ImportScenario: {
                    std::vector<std::filesystem::path> pickedPaths;
                    const bool picked = app::browseImportScenarioPackagePaths(viewer.nativeWindowHandle(), pickedPaths);
                    skipNextDiagStutterSample = true;
                    if (picked && !pickedPaths.empty()) {
                        importScenarioPathsAndRefresh(pickedPaths, /*fromDragDrop=*/false);
                    }
                    break;
                }
                case ui::WorkbenchAction::Kind::None:
                default:
                    break;
                }
            }
        }
        // Handle OS drag-and-drop onto the Viewer window / Scenario List (WM_DROPFILES).
        {
            const auto dropEvents = viewer.takeDroppedFileEvents();
            if (!dropEvents.empty()) {
                std::vector<std::filesystem::path> droppedPaths;
                for (const auto& ev : dropEvents) {
                    droppedPaths.insert(droppedPaths.end(), ev.paths.begin(), ev.paths.end());
                }
                if (!droppedPaths.empty()) {
                    importScenarioPathsAndRefresh(droppedPaths, /*fromDragDrop=*/true);
                    skipNextDiagStutterSample = true;
                }
            }
        }
        if (controls->toggleRecordDerivedRequested.exchange(false, std::memory_order_relaxed)) {
            toggleDerivedRecording("", std::nullopt);
        }
        if (controls->restartLiveRequested.exchange(false, std::memory_order_relaxed)) {
            const std::string targetId = !activeParentScenarioId.empty()
                ? activeParentScenarioId
                : currentOpenScenarioId();
            if (!targetId.empty()) {
                std::string launchErr;
                if (!launchLivePythonScenario(targetId, -1, activeExecCtx.isRecordingDerived, "", false, launchErr, false, true)) {
                    scenarioHub->setConsoleOutput("[error] 重启实时推演失败: " + launchErr, true);
                    scenarioHub->setStatusMessage("重启失败：" + launchErr, true);
                    if (!controls->plan2DockMode.load(std::memory_order_relaxed)) scenarioHub->setOpen(true);
                }
            }
        }
        if (controls->switchToLiveRequested.exchange(false, std::memory_order_relaxed)) {
            const std::string targetId = !activeParentScenarioId.empty()
                ? activeParentScenarioId
                : currentOpenScenarioId();
            if (!targetId.empty()) {
                std::string launchErr;
                const bool sameScenario = (targetId == activeParentScenarioId);
                if (!launchLivePythonScenario(targetId, -1, false, "", false, launchErr, false, sameScenario)) {
                    scenarioHub->setConsoleOutput("[error] 切回实时计算失败: " + launchErr, true);
                    scenarioHub->setStatusMessage("切回实时计算失败：" + launchErr, true);
                    if (!controls->plan2DockMode.load(std::memory_order_relaxed)) scenarioHub->setOpen(true);
                }
            }
        }
        if (controls->weatherChanged.exchange(false, std::memory_order_relaxed)) {
            const int wp = controls->weatherPreset.load(std::memory_order_relaxed);
            const std::string wxCode = (wp < 0) ? activeDefaultWeather : std::string(ui::weatherPresetCode(wp));
            applyWeatherPreset(wxCode);
            if (!isReplay && liveRunner.isRunning()) {
                (void)liveRunner.sendControlJson(
                    std::string(R"({"cmd":"set_environment","weather":")") + jsonEscapeString(wxCode) + R"("})");
            }
        }
        if (controls->seaStateChanged.exchange(false, std::memory_order_relaxed)) {
            activeSeaState = std::clamp(controls->seaState.load(std::memory_order_relaxed), 0, 6);
            const double wMs = seaWindMsForSeaState(activeSeaState);
            clouds.setSeaWind(wMs);
            if (!isReplay && liveRunner.isRunning()) {
                std::string envJson = std::string(R"({"cmd":"set_environment","sea_state":)") +
                    std::to_string(activeSeaState) + ",\"wind_speed_ms\":" + std::to_string(wMs);
                if (activeSeaState == 0) {
                    envJson += ",\"wind_gust_ms\":0.0,\"turbulence\":0.0";
                }
                envJson += "}";
                (void)liveRunner.sendControlJson(envJson);
            }
        }
        // Sync Viewer UI pause/resume & single-step directly to the live Python runner
        if (!isReplay && liveRunner.isRunning()) {
            const bool curPaused = controls->paused.load(std::memory_order_relaxed);
            if (curPaused != lastSentRunnerPaused) {
                lastSentRunnerPaused = curPaused;
                (void)liveRunner.sendControlJson(curPaused ? R"({"cmd":"pause"})" : R"({"cmd":"resume"})");
            }
            if (controls->singleStep.exchange(false, std::memory_order_relaxed)) {
                (void)liveRunner.sendControlJson(R"({"cmd":"step","steps":1})");
            }
        }
        // Poll AI MCP control commands (non-blocking frame queue with synchronous completion reply)
        for (app::ViewerControlCommand cmd; mcpServer.pollPendingCommand(cmd);) {
            switch (cmd.kind) {
            case app::ViewerCommandKind::ReloadScenarioRegistry: {
                refreshScenarioRegistry();
                const std::string openSid = currentOpenScenarioId();
                const std::string openRel = resolveProjectRelPath(openSid, scenarioHub->activeOpenFilePath());
                if (!openSid.empty() && !openRel.empty()) {
                    std::string diskCode;
                    const std::filesystem::path fullPath =
                        resolvedScenariosDir / openSid / std::filesystem::path(openRel);
                    if (readTextFileUtf8(fullPath, diskCode)) {
                        scenarioHub->setProjectFileContent(openSid, openRel, diskCode);
                        const std::filesystem::path entryPath =
                            app::ViewerControlServer::resolveEntryScript(resolvedScenariosDir / openSid);
                        if (!entryPath.empty() && entryPath.filename().string() == openRel) {
                            scenarioHub->updateScenarioCodeExternal(openSid, diskCode);
                        }
                        syncWatchedFileBaseline(openSid, openRel);
                    }
                }
                mcpServer.completeCommand(cmd.commandId, R"({"ok":true,"reloaded":true})", true);
                break;
            }
            case app::ViewerCommandKind::RunLiveScenario: {
                std::string err;
                if (launchLivePythonScenario(cmd.scenarioId, cmd.seed, cmd.recordDerivedReplay, cmd.viewMode, false, err)) {
                    std::string reply = std::string(R"({"ok":true,"mode":"live","scenario_id":")") +
                        jsonEscapeString(cmd.scenarioId) + R"(","seed":)" + std::to_string(liveRunner.seed()) +
                        R"(,"ipc_name":")" + jsonEscapeString(liveRunner.ipcName()) +
                        R"(","recording_derived_replay":)" + (cmd.recordDerivedReplay ? "true" : "false") + "}";
                    mcpServer.completeCommand(cmd.commandId, reply, true);
                } else {
                    mcpServer.completeCommand(cmd.commandId, "", false, err);
                }
                break;
            }
            case app::ViewerCommandKind::ReplayChildRun: {
                std::string err;
                if (launchChildReplay(cmd.scenarioId, cmd.childRunId, cmd.fsrecPath, err)) {
                    std::string reply = std::string(R"({"ok":true,"mode":"child_replay","scenario_id":")") +
                        jsonEscapeString(activeExecCtx.scenarioId) + R"(","child_run_id":")" +
                        jsonEscapeString(activeExecCtx.childRunId) + R"(","fsrec_path":")" +
                        jsonEscapeString(activeChildFsrecPath) + R"("})";
                    mcpServer.completeCommand(cmd.commandId, reply, true);
                } else {
                    mcpServer.completeCommand(cmd.commandId, "", false, err);
                }
                break;
            }
            case app::ViewerCommandKind::StopSession: {
                const bool wasRec = liveRunner.recordingDerivedReplay();
                liveRunner.stop(900);
                session->stop();
                scenarioLoader.stop();
                const bool plan2Mode = controls->plan2DockMode.load(std::memory_order_relaxed);
                session = std::make_unique<app::LiveMirrorSessionSource>(
                    slots, plan2Mode ? "__plan2_idle__" : "", "实时场景工作台");
                isReplay = false;
                isDemo = false;
                activeChildFsrecPath.clear();
                activeExecCtx = ui::MonitorGui::ExecutionContext{};
                gui->setExecutionContext(activeExecCtx);
                resetForSessionSwap();
                carrierTrack.clear();
                runnerReportsEmptyGlobe = false;
                if (plan2Mode) {
                    controls->emptyEarthActive.store(true, std::memory_order_relaxed);
                    emptyEarthFramed = false;
                }
                if (wasRec) refreshScenarioRegistry();
                else refreshScenarioRegistry();
                publishMcpStatusSnapshot();
                mcpServer.completeCommand(cmd.commandId, R"({"ok":true,"stopped":true})", true);
                break;
            }
            case app::ViewerCommandKind::PauseResume: {
                const std::string act = toLowerAsciiSimple(cmd.action);
                bool nextPaused = controls->paused.load(std::memory_order_relaxed);
                if (act == "pause") nextPaused = true;
                else if (act == "resume") nextPaused = false;
                else nextPaused = !nextPaused;
                controls->paused.store(nextPaused, std::memory_order_relaxed);
                if (!isReplay && liveRunner.isRunning()) {
                    lastSentRunnerPaused = nextPaused;
                    (void)liveRunner.sendControlJson(nextPaused ? R"({"cmd":"pause"})" : R"({"cmd":"resume"})");
                }
                publishMcpStatusSnapshot();
                mcpServer.completeCommand(
                    cmd.commandId,
                    std::string(R"({"ok":true,"paused":)") + (nextPaused ? "true" : "false") + "}",
                    true);
                break;
            }
            case app::ViewerCommandKind::StepFrame: {
                const int steps = std::max(1, cmd.stepCount);
                if (!isReplay && liveRunner.isRunning()) {
                    std::string runnerReply;
                    (void)liveRunner.sendControlJson(
                        std::string(R"({"cmd":"step","steps":)") + std::to_string(steps) + "}",
                        &runnerReply);
                    mcpServer.completeCommand(
                        cmd.commandId,
                        runnerReply.empty() ? (std::string(R"({"ok":true,"steps":)") + std::to_string(steps) + "}") : runnerReply,
                        true);
                } else {
                    controls->singleStep.store(true, std::memory_order_relaxed);
                    mcpServer.completeCommand(cmd.commandId, R"({"ok":true,"steps":1})", true);
                }
                break;
            }
            case app::ViewerCommandKind::RestartNewSeed: {
                const std::string targetId = !cmd.scenarioId.empty() ? cmd.scenarioId
                    : (!activeParentScenarioId.empty() ? activeParentScenarioId : scenarioHub->selectedScenarioId());
                const bool preserveSame = (targetId == activeParentScenarioId && cmd.viewMode.empty());
                std::string err;
                if (launchLivePythonScenario(targetId, cmd.seed, cmd.recordDerivedReplay, cmd.viewMode, false, err, false, preserveSame)) {
                    std::string reply = std::string(R"({"ok":true,"mode":"live","scenario_id":")") +
                        jsonEscapeString(targetId) + R"(","seed":)" + std::to_string(liveRunner.seed()) +
                        R"(,"ipc_name":")" + jsonEscapeString(liveRunner.ipcName()) + R"("})";
                    mcpServer.completeCommand(cmd.commandId, reply, true);
                } else {
                    mcpServer.completeCommand(cmd.commandId, "", false, err);
                }
                break;
            }
            case app::ViewerCommandKind::FollowEntity: {
                int matchedSlot = -1;
                std::string matchedName;
                if (cmd.followSlot >= 0) {
                    matchedSlot = cmd.followSlot;
                } else if (!cmd.followEntity.empty() && frame.vehicleMeta && frame.alive) {
                    const std::string needle = toLowerAsciiSimple(cmd.followEntity);
                    const auto& vm = *frame.vehicleMeta;
                    const auto& va = *frame.alive;
                    for (std::size_t i = 0; i < vm.size() && i < va.size(); ++i) {
                        if (!va[i]) continue;
                        if (toLowerAsciiSimple(vm[i].name) == needle) {
                            matchedSlot = static_cast<int>(i);
                            matchedName = vm[i].name;
                            break;
                        }
                    }
                    if (matchedSlot < 0) {
                        for (std::size_t i = 0; i < vm.size() && i < va.size(); ++i) {
                            if (!va[i]) continue;
                            if (toLowerAsciiSimple(vm[i].name).find(needle) != std::string::npos) {
                                matchedSlot = static_cast<int>(i);
                                matchedName = vm[i].name;
                                break;
                            }
                        }
                    }
                }
                if (matchedSlot >= 0) {
                    controls->selectedVehicle.store(matchedSlot, std::memory_order_relaxed);
                    controls->focusJumpRequested.store(true, std::memory_order_relaxed);
                    publishMcpStatusSnapshot();
                    mcpServer.completeCommand(
                        cmd.commandId,
                        std::string(R"({"ok":true,"follow_slot":)") + std::to_string(matchedSlot) +
                            R"(,"entity":")" + jsonEscapeString(matchedName) + R"("})",
                        true);
                } else {
                    mcpServer.completeCommand(cmd.commandId, "", false, "entity not found: " + cmd.followEntity);
                }
                break;
            }
            case app::ViewerCommandKind::SetViewMode: {
                const std::string vm = toLowerAsciiSimple(cmd.viewMode);
                const int modeVal = (vm == "tacview" || vm == "tactical")
                    ? static_cast<int>(ui::ViewMode::Tacview)
                    : static_cast<int>(ui::ViewMode::Realistic);
                controls->viewMode.store(modeVal, std::memory_order_relaxed);
                publishMcpStatusSnapshot();
                mcpServer.completeCommand(
                    cmd.commandId,
                    std::string(R"({"ok":true,"view_mode":")") +
                        (modeVal == static_cast<int>(ui::ViewMode::Tacview) ? "tacview" : "realistic") + R"("})",
                    true);
                break;
            }
            case app::ViewerCommandKind::SetEnvironment: {
                if (!cmd.weather.empty()) {
                    applyWeatherPreset(cmd.weather);
                    controls->weatherPreset.store(ui::weatherPresetFromCode(cmd.weather), std::memory_order_relaxed);
                }
                if (cmd.seaState >= 0 && cmd.seaState <= 6) {
                    activeSeaState = cmd.seaState;
                    controls->seaState.store(activeSeaState, std::memory_order_relaxed);
                    clouds.setSeaWind(seaWindMsForSeaState(activeSeaState));
                }
                if (cmd.localSolarHour >= 0.0 && cmd.localSolarHour <= 24.0) {
                    applySolarImmediately(cmd.localSolarHour, activeOriginLonDeg);
                }
                if (!isReplay && liveRunner.isRunning()) {
                    std::string envJson = R"({"cmd":"set_environment")";
                    if (!cmd.weather.empty()) {
                        envJson += std::string(R"(,"weather":")") + jsonEscapeString(cmd.weather) + "\"";
                    }
                    if (cmd.seaState >= 0 && cmd.seaState <= 6) {
                        const double wMs = seaWindMsForSeaState(cmd.seaState);
                        envJson += ",\"sea_state\":" + std::to_string(cmd.seaState) +
                                   ",\"wind_speed_ms\":" + std::to_string(wMs);
                        if (cmd.seaState == 0) {
                            envJson += ",\"wind_gust_ms\":0.0,\"turbulence\":0.0";
                        }
                    }
                    if (cmd.localSolarHour >= 0.0 && cmd.localSolarHour <= 24.0) {
                        envJson += ",\"local_solar_hour\":" + std::to_string(cmd.localSolarHour);
                    }
                    envJson += "}";
                    (void)liveRunner.sendControlJson(envJson);
                }
                publishMcpStatusSnapshot();
                mcpServer.completeCommand(cmd.commandId, R"({"ok":true,"environment_updated":true})", true);
                break;
            }
            case app::ViewerCommandKind::ForwardScenarioCommand: {
                if (isReplay || !liveRunner.isRunning()) {
                    mcpServer.completeCommand(cmd.commandId, "", false, "no active live Python scenario runner");
                } else {
                    const std::string paramsObj = cmd.paramsJson.empty() ? std::string("{}") : cmd.paramsJson;
                    const std::string payload = std::string(R"({"cmd":"inject_command","entity":")") +
                        jsonEscapeString(cmd.targetEntity) + R"(","command":")" +
                        jsonEscapeString(cmd.scenarioCommand) + R"(","params":)" + paramsObj + "}";
                    std::string runnerReply;
                    if (liveRunner.sendControlJson(payload, &runnerReply)) {
                        mcpServer.completeCommand(
                            cmd.commandId,
                            runnerReply.empty() ? R"({"ok":true,"forwarded":true})" : runnerReply,
                            true);
                    } else {
                        mcpServer.completeCommand(cmd.commandId, "", false, "failed sending command to live Python runner");
                    }
                }
                break;
            }
            case app::ViewerCommandKind::None:
            default:
                mcpServer.completeCommand(cmd.commandId, R"({"ok":true})", true);
                break;
            }
        }
        if (ui::DebriefSeekRequest chReq; gui->takeChapterSeekRequest(chReq)) {
            if (chReq.followSlot >= 0) {
                controls->selectedVehicle.store(chReq.followSlot, std::memory_order_relaxed);
            }
            const int curCam = controls->cameraMode.load(std::memory_order_relaxed);
            if (curCam == static_cast<int>(world::CameraController::Mode::Free)) {
                controls->focusJumpRequested.store(true, std::memory_order_relaxed);
            } else {
                pendingChapterCamera.active = true;
                pendingChapterCamera.followSlot = chReq.followSlot;
                pendingChapterCamera.distM = chReq.cameraDistM;
                pendingChapterCamera.azDeg = chReq.cameraAzDeg;
                pendingChapterCamera.elDeg = chReq.cameraElDeg;
            }
            pendingRealisticHeroFrame = false;
        }

        // 1. Advance active session source -> normalized SessionFrame
        app::SessionAdvanceInput advInput;
        advInput.frameSeconds = viewer.frameSeconds();
        advInput.wallSeconds = wallSeconds;
        advInput.paused = controls->paused.load(std::memory_order_relaxed);
        // Replay-only slow-motion speed (0.05x .. 2.0x); Live Mirror & Demo strictly remain 1.0x real time!
        advInput.timeFactor = isReplay
            ? static_cast<double>(ui::clampReplaySpeed(controls->replaySpeed.load(std::memory_order_relaxed)))
            : 1.0;
        advInput.singleStep = controls->singleStep.exchange(false);
        advInput.seekTo = controls->seekTo.exchange(-1.0);
        advInput.attachWorldIndex = controls->attachWorld.exchange(-1);
        advInput.interpolate = opt.interpolate;
        advInput.shotsOnReplay = shotsOnReplay;
        advInput.nextShotReplayTime = shotsOnReplay ? (opt.screenshotAfter + shots * opt.screenshotEvery) : -1.0;

        session->advance(advInput, frame);

        // 2. Session lifecycle reset FIRST (single authoritative coordinator clears all subsystems)
        if (frame.detachCameraPreview) cameraPreview->detach();
        if (frame.resetReason != app::SessionResetReason::None) {
            resetCoordinator.resetAll(frame.resetReason);
            simRtfAnchorWallS = -1.0;
            simRtfSmoothed = 0.0;
            simRtfValid = false;
        }
        if (!frame.attachCameraPreviewWorld.empty()) {
            cameraPreview->attach(frame.attachCameraPreviewWorld);
        }

        // 3. Apply entity table, store, engagement event, environment, and weapon-control deltas
        for (std::size_t slot : frame.newEntitySlots) {
            visuals.resetCarriage(slot);
            visuals.restoreSections(slot);
        }
        for (std::size_t slot : frame.resetGenerationSlots) {
            visuals.clearWeaponControls();
            visuals.restoreSections(slot);
        }
        if (frame.tableChanged && frame.slots && frame.vehicleMeta) {
            const auto& slotDescs = *frame.slots;
            for (std::size_t i = 0; i < slots && i < slotDescs.size(); ++i) {
                const auto& d = slotDescs[i];
                if (d.alive) {
                    visuals.setModel(i, d.model, d.type);
                    configureTrailOffset(i);
                    describeAircraft(i, d.type);
                }
                visuals.setVisible(i, d.alive);
                trails.setEnabled(i, d.alive);
                tacviewRibbon.setEnabled(i, d.alive);
            }
            gui->setVehicles(*frame.vehicleMeta);
        }
        for (const auto& su : frame.storeUpdates) {
            visuals.setStores(su.slot, su.carried);
            visuals.setBayDoors(su.slot, su.bayDoors);
        }
        for (const auto& e : frame.events) showEvent(e);
        if (frame.environment) applyEnvironment(*frame.environment, frame.hasBatch, frame.simTime);
        if (frame.hasWeaponControlsUpdate) {
            visuals.setWeaponControlsFrame(frame.weaponControlsSimTime, frame.weaponControls);
        }
        if (frame.hasWeaponControlsAhead) {
            visuals.setWeaponControlsFrame(frame.weaponControlsAheadSimTime, frame.weaponControlsAhead);
        }

        // Update source / timeline / throughput HUD metadata
        if (frame.hasSourceStatus) gui->setSource(frame.sourceStatus);
        if (frame.hasReplayRange) {
            controls->replayStart.store(frame.replayStart, std::memory_order_relaxed);
            controls->replayEnd.store(frame.replayEnd, std::memory_order_relaxed);
            controls->simTime.store(frame.displaySimTime, std::memory_order_relaxed);
            controls->simThroughput.store(0.0, std::memory_order_relaxed);
        } else {
            if (frame.hasBatch) controls->simTime.store(frame.displaySimTime, std::memory_order_relaxed);
            if (isDemo) controls->simThroughput.store(frame.throughput, std::memory_order_relaxed);
        }
        if (frame.hasBatch) {
            hadAnyBatch = true;
            lastBatchSimTime = frame.simTime;
            controls->snapshotSequence.store(frame.sequence, std::memory_order_relaxed);
            // Re-resolve preserved callsign & camera framing cleanly on the first valid batch after scenario restart.
            if (pendingRestartCameraRestore && frame.alive && frame.vehicleMeta) {
                const auto& va = *frame.alive;
                const auto& vm = *frame.vehicleMeta;
                const bool anyEntityAlive = std::any_of(va.begin(), va.end(), [](unsigned char a) { return a != 0u; });
                if (anyEntityAlive || runnerReportsEmptyGlobe) {
                    int resolvedSlot = -1;
                    if (!pendingRestartFollowCallsign.empty()) {
                        const std::string needle = toLowerAsciiSimple(pendingRestartFollowCallsign);
                        for (std::size_t i = 0; i < va.size() && i < vm.size(); ++i) {
                            if (va[i] && toLowerAsciiSimple(vm[i].name) == needle) {
                                resolvedSlot = static_cast<int>(i);
                                break;
                            }
                        }
                    }
                    if (resolvedSlot < 0 && pendingRestartFallbackSlot >= 0 &&
                        static_cast<std::size_t>(pendingRestartFallbackSlot) < va.size() &&
                        va[static_cast<std::size_t>(pendingRestartFallbackSlot)]) {
                        resolvedSlot = pendingRestartFallbackSlot;
                    }
                    if (resolvedSlot >= 0) {
                        controls->selectedVehicle.store(resolvedSlot, std::memory_order_relaxed);
                    }
                    if (pendingRestartCarrierId != 0u) {
                        controls->selectedCarrierId.store(pendingRestartCarrierId, std::memory_order_relaxed);
                    }
                    if (pendingRestartCamSnap.valid) {
                        controls->cameraMode.store(static_cast<int>(pendingRestartCamSnap.mode), std::memory_order_relaxed);
                        controls->alignCameraWithNose.store(pendingRestartCamSnap.alignWithNose, std::memory_order_relaxed);
                        camera->restoreViewSnapshot(pendingRestartCamSnap);
                    }
                    cameraDirector.setSuppressInitialFocus(true);
                    if (pendingRestartEnvSync && !isReplay && liveRunner.isRunning()) {
                        std::string envJson = R"({"cmd":"set_environment")";
                        if (!pendingRestartWeatherCode.empty()) {
                            envJson += std::string(R"(,"weather":")") + jsonEscapeString(pendingRestartWeatherCode) + "\"";
                        }
                        if (pendingRestartSeaStateVal >= 0 && pendingRestartSeaStateVal <= 6) {
                            const double wMs = seaWindMsForSeaState(pendingRestartSeaStateVal);
                            envJson += ",\"sea_state\":" + std::to_string(pendingRestartSeaStateVal) +
                                       ",\"wind_speed_ms\":" + std::to_string(wMs);
                        }
                        if (pendingRestartSolarVal >= 0.0 && pendingRestartSolarVal <= 24.0) {
                            envJson += ",\"local_solar_hour\":" + std::to_string(pendingRestartSolarVal);
                        }
                        envJson += "}";
                        (void)liveRunner.sendControlJson(envJson);
                        pendingRestartEnvSync = false;
                    }
                    pendingRestartCameraRestore = false;
                    pendingRealisticHeroFrame = false;
                }
            }
        }

        // 4. Per-frame 3-D Sub-Rect Viewport, Camera Selection, Unified Auto-Follow & Transitions
        const auto ext = viewer.window()->extent2D();
        bool plan2SubViewportActive = false;
        std::uint32_t vpX = 0u, vpY = 0u, vpW = ext.width, vpH = ext.height;
        if (ext.width > 0u && ext.height > 0u) {
            const int resPreset = controls->renderResolution.load(std::memory_order_relaxed);
            std::uint32_t reqW = ext.width, reqH = ext.height;
            ui::resolveRenderExtent(resPreset, ext.width, ext.height, reqW, reqH);
            viewer.setRenderExtent(VkExtent2D{reqW, reqH});
            controls->displayWidth.store(ext.width, std::memory_order_relaxed);
            controls->displayHeight.store(ext.height, std::memory_order_relaxed);

            if (controls->plan2DockMode.load(std::memory_order_relaxed)) {
                const int activeTab = controls->activeWorkspaceTab.load(std::memory_order_relaxed);
                const float vpL = controls->viewportLeftPx.load(std::memory_order_relaxed);
                const float vpT = controls->viewportTopPx.load(std::memory_order_relaxed);
                const float vpR = controls->viewportRightPx.load(std::memory_order_relaxed);
                const float vpB = controls->viewportBottomPx.load(std::memory_order_relaxed);
                if (activeTab >= 1 && vpR > vpL + 64.0f && vpB > vpT + 64.0f) {
                    vpX = static_cast<std::uint32_t>(std::clamp(vpL, 0.0f, static_cast<float>(ext.width - 1u)));
                    vpY = static_cast<std::uint32_t>(std::clamp(vpT, 0.0f, static_cast<float>(ext.height - 1u)));
                    vpW = static_cast<std::uint32_t>(std::clamp(vpR - vpL, 64.0f, static_cast<float>(ext.width - vpX)));
                    vpH = static_cast<std::uint32_t>(std::clamp(vpB - vpT, 64.0f, static_cast<float>(ext.height - vpY)));
                    viewer.setSceneViewportRect(vpX, vpY, vpW, vpH);
                    camera->setInputViewportRect(static_cast<int>(vpX), static_cast<int>(vpY), vpW, vpH);
                    plan2SubViewportActive = true;
                } else {
                    viewer.setSceneViewportRect(0u, 0u, 0u, 0u);
                    camera->setInputViewport(ext.width, ext.height);
                }
            } else {
                viewer.setSceneViewportRect(0u, 0u, 0u, 0u);
                camera->setInputViewport(ext.width, ext.height);
            }
        }

        const auto camMode = static_cast<world::CameraController::Mode>(
            std::clamp(controls->cameraMode.load(std::memory_order_relaxed), 0, world::CameraController::kModeCount - 1));
        camera->setMode(camMode);
        camera->setAlignWithNose(controls->alignCameraWithNose.load(std::memory_order_relaxed));
        if (const double z = controls->cameraZoom.exchange(1.0); z != 1.0) camera->zoom(z);
        if (controls->cameraReset.exchange(false)) camera->resetView();

        app::CameraFrameContext camCtx{
            frame,
            *controls,
            camMode,
            camera->distance(),
            camera->targetDistance(),
            camera->hasTarget(),
            viewer.lookAt()->center,
            camera->focus(),
            [&](std::size_t s) { return s < slots && !visuals.shape(s).rockets.empty(); },
            [&](std::size_t s) { return s < slots ? visuals.shape(s).reach() : 0.0; },
            [&](double latRad, double lonRad) -> std::optional<double> {
                return cameraGround ? cameraGround->cachedHeightAboveEllipsoidM(latRad, lonRad) : std::nullopt;
            },
            ellipsoid.get(),
            strikeCapture ? &(*strikeCapture) : nullptr,
            session->liveMirror(),
        };
        app::CameraFramePlan camPlan = cameraDirector.evaluateFrame(camCtx);
        if (camPlan.acknowledgeFocusSeq) session->acknowledgeFocus(*camPlan.acknowledgeFocusSeq);
        if (camPlan.strikeFailed) strikeFailed = true;
        if (strikeFailed) {
            screenshotFailed = true;
            break;
        }
        const int selected = camPlan.selectedSlot;
        const sim::VehicleState* target = camPlan.target;
        if (selected >= 0 && frame.vehicleMeta && static_cast<std::size_t>(selected) < frame.vehicleMeta->size() &&
            !(*frame.vehicleMeta)[static_cast<std::size_t>(selected)].name.empty()) {
            activeFollowedCallsign = (*frame.vehicleMeta)[static_cast<std::size_t>(selected)].name;
        }

        // 5. Update vehicles, trails & Tacview 3-D ribbons before camera & VFX passes
        const ui::EffectiveViewState effView = ui::resolveEffectiveViewState(*controls);
        const auto& alive = *frame.alive;
        const auto& meta = *frame.vehicleMeta;
        const bool anyAlive = std::any_of(alive.begin(), alive.end(), [](unsigned char a) { return a != 0u; });
        const bool strictAgentFog = controls->fogOfWarMode.load(std::memory_order_relaxed) ==
                                    static_cast<int>(ui::FogOfWarMode::AgentFogOfWar);
        std::vector<unsigned char> agentMask;
        double groundM = target ? (target->altitudeMslM - target->altitudeAglM) : 0.0;
        if (cameraGround) {
            const vsg::dvec3 looked = ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->center);
            if (const auto h = cameraGround->cachedHeightAboveEllipsoidM(vsg::radians(looked.x), vsg::radians(looked.y))) {
                groundM = *h;
            }
        }
        if (frame.hasBatch) {
            std::vector<unsigned char> hasDestruction(slots, 0u);
            std::vector<ipc::VehicleDestructionWireV1> destructionNow(slots);
            if (frame.debrisFrame) {
                for (const auto& vd : frame.debrisFrame->vehicles) {
                    if (vd.slot < slots && vd.slot < alive.size() && alive[vd.slot]) {
                        hasDestruction[vd.slot] = 1u;
                        destructionNow[vd.slot] = vd;
                    }
                }
            }
            agentMask = strictAgentFog
                ? ui::computeAgentVisibleSlots(slots, selected, alive, meta, frame.tacticalFrame)
                : std::vector<unsigned char>{};
            gui->setAgentVisibleMask(agentMask);
            for (std::size_t i = 0; i < slots; ++i) {
                if (hasDestruction[i]) visuals.setDestructionState(i, destructionNow[i]);
                else visuals.setDestructionState(i, ipc::VehicleDestructionWireV1{});
                const bool poseValid = i < alive.size() && alive[i] && i < frame.drawnStates.size() &&
                                       app::isValidEcefPosition(frame.drawnStates[i].positionEcef);
                const bool agentLegal = !strictAgentFog || (i < agentMask.size() && agentMask[i] != 0u);
                const bool shown = poseValid && agentLegal;
                visibleAlive[i] = shown ? 1u : 0u;
                visuals.setVisible(i, shown);
                trails.setEnabled(i, shown);
                trails.setSlotVisible(i, false);
                tacviewRibbon.setEnabled(i, poseValid);
                tacviewRibbon.setSlotVisible(i, shown);
                if (poseValid && i < meta.size()) {
                    const auto g = ui::MonitorGui::classifyVehicleGlyph(meta[i].type, meta[i].name);
                    if (g == ui::MonitorGui::LabelGlyph::Missile || g == ui::MonitorGui::LabelGlyph::BombStore) {
                        tacviewRibbon.setSlotSide(i, world::TacviewSide::Weapon);
                    } else {
                        const auto side = world::TacticalVolumes::inferSide(meta[i].name);
                        tacviewRibbon.setSlotSide(i, side == world::TacticalVolumes::Side::Blue ? world::TacviewSide::Blue
                                                   : side == world::TacticalVolumes::Side::Red  ? world::TacviewSide::Red
                                                                                                : world::TacviewSide::Neutral);
                    }
                }
            }
            visuals.setWeaponControlsTime(frame.interpMetrics.renderSimTime, opt.interpolate);
            visuals.setExhaust(!effView.stripSmoke);
            visuals.setSuppressStaticExhaust(effView.stripSmoke);
            visuals.setSunDirection(sunDir);
            for (std::size_t i = 0; i < slots && i < meta.size(); ++i) {
                visuals.setSlotForce(i, world::VehicleVisuals::classifyTacviewForce(meta[i].name, "", meta[i].type));
            }
            {
                const auto tvRenderExt = viewer.renderExtent();
                const double tvH = static_cast<double>(
                    plan2SubViewportActive ? std::max(1u, vpH)
                                           : (tvRenderExt.height > 0u ? tvRenderExt.height : std::max(1u, ext.height)));
                world::VehicleVisuals::TacviewCamera tvCam;
                tvCam.eyeEcef = viewer.lookAt()->eye;
                tvCam.fovYRad = vsg::radians(opt.window.fieldOfViewDeg);
                tvCam.viewportHeightPx = tvH;
                tvCam.valid = (vsg::length2(tvCam.eyeEcef) > 1e10);
                visuals.setTacviewMode(effView.isTacview && effView.showBvrGlyphs, tvCam);
            }
            if (!isReplay) {
                pollLiveCarriersIfNeeded();
            }
            if (!carrierTrack.empty()) {
                carrierTrack.sample(frame.interpMetrics.renderSimTime, frameCarriers, frameCarrierOverlays, frameCarrierHooks);
                for (const auto& hs : frameCarrierHooks) {
                    if (hs.slot < slots) visuals.setTailhookPosition(hs.slot, hs.deployed01);
                }
            } else {
                frameCarriers.clear();
                frameCarrierOverlays.clear();
                frameCarrierHooks.clear();
            }
            visuals.update(frame.drawnStates, frame.tacticalFrame);
            viewer.setSceneCopied(!effView.stripSmoke && !visuals.flames().empty());
            visuals.setSelected(selected);
            trails.setSelected(selected);
            trails.update(frame.drawnStates, frame.renderTime);

            const bool ribbonAnyOn = effView.showRibbons || effView.showCurtain || effView.showGrid;
            tacviewRibbon.setVisible(ribbonAnyOn);
            tacviewRibbon.setShowRibbon(effView.showRibbons);
            tacviewRibbon.setShowCurtain(effView.showCurtain);
            tacviewRibbon.setShowGrid(effView.showGrid);
            tacviewRibbon.setColorMode(static_cast<world::TacviewColorMode>(effView.ribbonColorMode));
            tacviewRibbon.setHistorySeconds(static_cast<double>(effView.ribbonLengthSeconds));
            tacviewRibbon.setSelected(selected);
            tacviewRibbon.update(frame.drawnStates, frame.renderTime, viewer.lookAt()->eye,
                                 viewer.lookAt()->center, groundM, ellipsoid.get());
        } else {
            tacviewRibbon.setVisible(effView.showGrid);
            tacviewRibbon.setShowGrid(effView.showGrid);
            if (effView.showGrid) {
                tacviewRibbon.update({}, wallSeconds, viewer.lookAt()->eye,
                                     viewer.lookAt()->center, groundM, ellipsoid.get());
            }
        }

        // Empty-Earth <-> Active-Entities orbital camera transition (Plan-2 & empty 0-entity live worlds).
        {
            std::size_t liveEntityCount = 0u;
            if (frame.hasBatch) {
                for (unsigned char a : alive) {
                    if (a != 0u) ++liveEntityCount;
                }
            }
            const bool hasAnyEntityOrCarrier = (liveEntityCount > 0u || !frameCarriers.empty());
            if (!hasAnyEntityOrCarrier) {
                const bool idlePlan2 = controls->plan2DockMode.load(std::memory_order_relaxed) &&
                                       !isReplay && !liveRunner.isRunning() && !isDemo;
                const bool confirmedEmptyLive = !isReplay && (runnerReportsEmptyGlobe || frame.hasBatch);
                if (idlePlan2 || confirmedEmptyLive) {
                    controls->emptyEarthActive.store(true, std::memory_order_relaxed);
                    if (!emptyEarthFramed) {
                        controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Free),
                                                   std::memory_order_relaxed);
                        camera->frameWholeEarth(22.0, 112.0, 26500000.0);
                        emptyEarthFramed = true;
                        pendingRealisticHeroFrame = false;
                        LOG_INFO("app") << "empty-Earth state active: framing whole 3-D WGS-84 globe";
                    }
                }
            } else {
                const bool wasEmptyEarth = controls->emptyEarthActive.exchange(false, std::memory_order_relaxed);
                if ((wasEmptyEarth || emptyEarthFramed) && !pendingRestartCameraRestore) {
                    emptyEarthFramed = false;
                    runnerReportsEmptyGlobe = false;
                    if (liveEntityCount > 0u) {
                        const int curCam = controls->cameraMode.load(std::memory_order_relaxed);
                        if (curCam == static_cast<int>(world::CameraController::Mode::Free)) {
                            controls->cameraMode.store(static_cast<int>(world::CameraController::Mode::Orbit),
                                                       std::memory_order_relaxed);
                            camera->setMode(world::CameraController::Mode::Orbit);
                        }
                        if (controls->viewMode.load(std::memory_order_relaxed) == static_cast<int>(ui::ViewMode::Realistic)) {
                            pendingRealisticHeroFrame = true;
                        } else {
                            camera->setChaseOffset(opt.chaseDistance, 14.0, 180.0);
                            camera->zoom(300.0);
                        }
                    } else if (!frameCarriers.empty()) {
                        const auto& c = frameCarriers.front();
                        const double latDeg = c.latitudeRad * (180.0 / 3.14159265358979323846);
                        const double lonDeg = c.longitudeRad * (180.0 / 3.14159265358979323846);
                        camera->setFreeView(latDeg, lonDeg, c.geometry.deckHeightMslM, 420.0, 145.0, 22.0);
                    }
                }
            }
        }

        // Sample live carriers even when no aircraft batch is active so carrier follow & ocean shading stay live.
        if (!frame.hasBatch) {
            if (!isReplay) pollLiveCarriersIfNeeded();
            if (!carrierTrack.empty()) {
                carrierTrack.sample(wallSeconds, frameCarriers, frameCarrierOverlays, frameCarrierHooks);
            } else {
                frameCarriers.clear();
                frameCarrierOverlays.clear();
                frameCarrierHooks.clear();
            }
        }

        // Carrier Camera Follow (#2): when user selects a carrier from the bottom Entity Roster or CarrierDeck widget,
        // construct a live VehicleState tracking the ship's center/deck frame so Orbit/Chase/Overview/Free follow smoothly!
        sim::VehicleState carrierFollowState{};
        std::string activeCarrierFollowName;
        {
            const std::uint32_t selCarId = controls->selectedCarrierId.load(std::memory_order_relaxed);
            const effects::CarrierState* matchedCar = nullptr;
            if (selCarId != 0u) {
                for (const auto& c : frameCarriers) {
                    if (c.id == selCarId) {
                        matchedCar = &c;
                        break;
                    }
                }
                if (!matchedCar && !frameCarriers.empty()) {
                    controls->selectedCarrierId.store(0u, std::memory_order_relaxed);
                    lastFollowedCarrierId = 0u;
                }
            } else {
                lastFollowedCarrierId = 0u;
            }
            if (matchedCar) {
                const auto& c = *matchedCar;
                const double* R = c.rotationShipToEcef;
                // Anchor camera focus at deck centerline height (12 m above waterline) for natural ship framing.
                const double zOff = -0.65 * c.geometry.deckHeightMslM; // FRD -Z = dorsal up
                carrierFollowState.positionEcef[0] = c.positionEcef[0] + R[2] * zOff;
                carrierFollowState.positionEcef[1] = c.positionEcef[1] + R[5] * zOff;
                carrierFollowState.positionEcef[2] = c.positionEcef[2] + R[8] * zOff;
                std::memcpy(carrierFollowState.rotationBodyToEcef, c.rotationShipToEcef, sizeof(carrierFollowState.rotationBodyToEcef));
                carrierFollowState.latitudeRad = c.latitudeRad;
                carrierFollowState.longitudeRad = c.longitudeRad;
                carrierFollowState.altitudeMslM = c.geometry.deckHeightMslM;
                carrierFollowState.eulerRad[0] = c.rollRad;
                carrierFollowState.eulerRad[1] = c.pitchRad;
                carrierFollowState.eulerRad[2] = c.yawRad;
                carrierFollowState.airspeedTrueMs = c.steadySpeedMs;
                carrierFollowState.velocityBodyMs[0] = c.steadySpeedMs;
                carrierFollowState.simTime = c.simTimeS;

                activeCarrierFollowName = c.name.empty() ? ("航母 #" + std::to_string(c.id)) : c.name;
                target = &carrierFollowState;
                camPlan.target = &carrierFollowState;
                camPlan.targetPosePending = false;
                camPlan.targetRadiusM = std::max(55.0, 0.42 * c.geometry.lengthM);

                const bool newlySelectedCar = (selCarId != lastFollowedCarrierId);
                const bool carJumpReq = controls->focusJumpRequested.load(std::memory_order_relaxed);
                if (newlySelectedCar || (carJumpReq && camMode == world::CameraController::Mode::Free)) {
                    if (camMode == world::CameraController::Mode::Free) {
                        controls->focusJumpRequested.store(false, std::memory_order_relaxed);
                        const vsg::dvec3 dstCarPos(
                            carrierFollowState.positionEcef[0],
                            carrierFollowState.positionEcef[1],
                            carrierFollowState.positionEcef[2]);
                        camPlan.holdAtFocus = true;
                        camPlan.jumpFreeFocus = true;
                        camPlan.holdAtEcef = dstCarPos;
                        camPlan.jumpMaxDistanceM = 0.0; // Strictly preserve user's Free-camera distance & viewing direction
                        if (vsg::length(dstCarPos - viewer.lookAt()->center) < 60000.0) {
                            camPlan.beginVehicleTransition = true;
                            camPlan.transitionDurationS = 0.45;
                            camPlan.transitionCarryVelEcef = vsg::dvec3(0.0, 0.0, 0.0);
                        }
                    } else if (newlySelectedCar) {
                        controls->focusJumpRequested.store(false, std::memory_order_relaxed);
                        camPlan.beginVehicleTransition = true;
                        camPlan.transitionDurationS = 0.55;
                    } else {
                        controls->focusJumpRequested.store(false, std::memory_order_relaxed);
                    }
                    lastFollowedCarrierId = selCarId;
                }
            }
        }

        app::CameraDirector::applyPlan(camPlan, *camera, viewer.frameSeconds());

        if (pendingChapterCamera.active && target && selected >= 0) {
            bool onCarrierDeck = false;
            for (const auto& c : frameCarriers) {
                const auto deck = effects::carrier_math::sampleDeckContactGeodetic(
                    c, target->latitudeRad, target->longitudeRad, target->altitudeMslM);
                if (deck.onDeckFootprint && std::isfinite(target->altitudeMslM) &&
                    target->altitudeMslM <= c.geometry.deckHeightMslM + 25.0) {
                    onCarrierDeck = true;
                    break;
                }
            }
            const double modelReach = visuals.shape(static_cast<std::size_t>(selected)).reach();
            const double radiusM = (std::isfinite(modelReach) && modelReach > 1.0) ? modelReach : 12.0;
            const double camDist = pendingChapterCamera.distM > 0.0
                ? pendingChapterCamera.distM
                : (onCarrierDeck ? 95.0 : std::clamp(2.6 * radiusM, 30.0, 72.0));
            camera->setChaseOffset(camDist, pendingChapterCamera.elDeg, pendingChapterCamera.azDeg);
            camera->resetView();
            camera->update(target, 0.0);
            pendingChapterCamera.active = false;
            pendingRealisticHeroFrame = false;
        } else if (pendingRealisticHeroFrame && target && selected >= 0 &&
            controls->viewMode.load(std::memory_order_relaxed) == static_cast<int>(ui::ViewMode::Realistic)) {
            bool onCarrierDeck = false;
            for (const auto& c : frameCarriers) {
                const auto deck = effects::carrier_math::sampleDeckContactGeodetic(
                    c, target->latitudeRad, target->longitudeRad, target->altitudeMslM);
                if (deck.onDeckFootprint && std::isfinite(target->altitudeMslM) &&
                    target->altitudeMslM <= c.geometry.deckHeightMslM + 25.0) {
                    onCarrierDeck = true;
                    break;
                }
            }
            const double modelReach = visuals.shape(static_cast<std::size_t>(selected)).reach();
            const double radiusM = (std::isfinite(modelReach) && modelReach > 1.0) ? modelReach : 12.0;
            const double heroDist = onCarrierDeck ? 95.0 : std::clamp(2.6 * radiusM, 30.0, 72.0);
            const double heroEl = opt.chaseElevationSet ? opt.chaseElevation : 14.0;
            const double heroAz = opt.chaseAzimuthSet ? opt.chaseAzimuth : 148.0;
            camera->setChaseOffset(heroDist, heroEl, heroAz);
            camera->resetView();
            camera->update(target, 0.0);
            pendingRealisticHeroFrame = false;
        }

        // 6. Zero-God-View Fog-of-War HUD labels (or Tacview constant-pixel BVR glyphs & velocity vectors)
        if (frame.hasBatch) {
            const std::uint32_t projW = plan2SubViewportActive ? vpW : ext.width;
            const std::uint32_t projH = plan2SubViewportActive ? vpH : ext.height;
            std::vector<ui::MonitorGui::Label> labels = effView.showBvrGlyphs
                ? hudBuilder.buildTacviewLabels(
                      frame, session->liveMirror(), selected, strictAgentFog,
                      strictAgentFog ? &agentMask : nullptr,
                      viewer.camera()->viewMatrix->transform(),
                      viewer.camera()->projectionMatrix->transform(),
                      projW, projH, viewer.lookAt()->eye)
                : hudBuilder.buildLabels(
                      frame, session->liveMirror(), selected,
                      viewer.camera()->viewMatrix->transform(),
                      viewer.camera()->projectionMatrix->transform(),
                      projW, projH, viewer.lookAt()->eye);
            if (plan2SubViewportActive) {
                const float offX = static_cast<float>(vpX);
                const float offY = static_cast<float>(vpY);
                for (auto& lbl : labels) {
                    lbl.x += offX;
                    lbl.y += offY;
                    if (lbl.hasVelocityVec) {
                        lbl.velTipX += offX;
                        lbl.velTipY += offY;
                    }
                }
            }
            gui->setLabels(std::move(labels));
        }

        // 7. Dynamic Solar Clock, Sky, Clouds & Daylight
        {
            const vsg::dvec3 lookedLla = ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->center);
            const double solarLonDeg = hasActiveOriginLon ? activeOriginLonDeg : lookedLla.y;
            const double reqLocal = controls->solarLocalHours.load(std::memory_order_relaxed);
            double desiredUtc = hours;
            double dispLocal = 12.0;
            if (reqLocal >= 0.0) {
                desiredUtc = app::ScenarioLoader::localSolarToUtcHours(reqLocal, solarLonDeg);
                dispLocal = reqLocal;
            } else if (reqLocal > -1.5) {
                if (wallSeconds - lastSunUpdate > 1.0) {
                    lastSunUpdate = wallSeconds;
                    world::currentUtc(day, hours);
                }
                desiredUtc = hours;
                dispLocal = std::fmod(desiredUtc + solarLonDeg / 15.0 + 48.0, 24.0);
            } else {
                desiredUtc = opt.sunUtcHours;
                dispLocal = std::fmod(desiredUtc + solarLonDeg / 15.0 + 48.0, 24.0);
            }
            const vsg::dvec3 desiredSun = world::sunDirectionEcef(day, desiredUtc);
            if (vsg::length2(desiredSun - sunDir) > 1e-8) {
                sunDir = desiredSun;
                sky.setSun(sunDir);
                atmosphere->setSun(sunDir);
            }
            controls->activeSolarLocalHours.store(dispLocal, std::memory_order_relaxed);
            const double sinEl = std::clamp(vsg::dot(vsg::normalize(sunDir), vsg::normalize(viewer.lookAt()->center)), -1.0, 1.0);
            controls->activeSunElevationDeg.store(std::asin(sinEl) * (180.0 / 3.141592653589793), std::memory_order_relaxed);
        }

        sky.update(viewer.lookAt()->eye);
        const auto renderExt = viewer.renderExtent();
        if (renderExt.width > 0u && renderExt.height > 0u) {
            controls->activeRenderWidth.store(renderExt.width, std::memory_order_relaxed);
            controls->activeRenderHeight.store(renderExt.height, std::memory_order_relaxed);
            clouds.setVisible(!effView.stripClouds);
            clouds.setSeaVisible(!effView.showGrid || !frameCarriers.empty());
            clouds.setScreen(renderExt.width, renderExt.height);
        }
        clouds.setEntityCloudClearance(computeEntityCloudClearance(
            frame, controls->clearCloudsAboveEntities.load(std::memory_order_relaxed), *ellipsoid));

        // Feed live active aircraft carriers into ocean.frag for analytical sunlit shadows + 3-D wave-conforming wake (#6/#7).
        {
            std::vector<world::Clouds::OceanCarrier> oceanCarriers;
            oceanCarriers.reserve(std::min<std::size_t>(frameCarriers.size(), 4u));
            for (const auto& c : frameCarriers) {
                if (oceanCarriers.size() >= 4u) break;
                const double* R = c.rotationShipToEcef;
                world::Clouds::OceanCarrier oc{};
                oc.posEcef       = vsg::dvec3(c.positionEcef[0], c.positionEcef[1], c.positionEcef[2]);
                oc.fwdEcef       = vsg::dvec3(R[0], R[3], R[6]);
                oc.rightEcef     = vsg::dvec3(R[1], R[4], R[7]);
                oc.speedMs       = std::max(0.0, c.steadySpeedMs);
                oc.halfLengthM   = 0.5 * std::max(120.0, c.geometry.lengthM);
                oc.hullHalfBeamM = 0.5 * std::max(28.0, c.geometry.hullWaterlineWidthM);
                oc.deckHalfBeamM = 0.5 * std::max(45.0, c.geometry.flightDeckWidthM);
                oc.deckHeightM   = std::max(14.0, c.geometry.deckHeightMslM);
                // Class-accurate island footprint center (matches CarrierVisuals.cpp)
                if (c.geometry.carrierClass == effects::CarrierClass::FordCvn78) {
                    oc.islandCenterX = -0.34 * oc.halfLengthM * 2.0 + 18.0; // aft Ford island (~ -68 m)
                    oc.islandCenterY = oc.deckHalfBeamM - 6.5;
                } else if (c.geometry.carrierClass == effects::CarrierClass::Type001LiaoningCv16 ||
                           c.geometry.carrierClass == effects::CarrierClass::Type002ShandongCv17) {
                    oc.islandCenterX = -12.0;
                    oc.islandCenterY = oc.deckHalfBeamM - 7.5;
                } else {
                    oc.islandCenterX = -34.0;
                    oc.islandCenterY = oc.deckHalfBeamM - 7.0;
                }
                oceanCarriers.push_back(oc);
            }
            clouds.setOceanCarriers(oceanCarriers);
        }

        clouds.update(viewer.camera()->viewMatrix->transform(), viewer.camera()->projectionMatrix->transform(),
                      viewer.lookAt()->eye, *ellipsoid, sunDir, groundM, wallSeconds);
        const double overcast = clouds.shown()
            ? world::Clouds::overcast(clouds.weather(), ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->center).z)
            : 0.0;
        if (sunLight) world::setDaylight(sunLight, sunDir, viewer.lookAt()->center, overcast);
        atmosphere->update(viewer.lookAt()->eye);

        // 8. Volumetric VFX, Debris, GPU Particles, Wing Vapour & 3-D Tactical Overlays
        {
            const double sunUp = vsg::dot(vsg::normalize(sunDir), vsg::normalize(viewer.lookAt()->eye));
            const float light = static_cast<float>(std::clamp((sunUp + 0.10) / 0.25, 0.0, 1.0));
            runways.update(viewer.lookAt()->center, viewer.lookAt()->eye, sunDir, light,
                           static_cast<float>(overcast), frame.hasBatch ? frame.simTime : wallSeconds);
            if (!isReplay && !frame.hasBatch) {
                pollLiveCarriersIfNeeded();
            }
            carrierVisuals.setSunDirection(sunDir);
            if (!carrierTrack.empty()) {
                const double carrierTime = frame.hasBatch ? frame.interpMetrics.renderSimTime : wallSeconds;
                if (!frame.hasBatch) {
                    carrierTrack.sample(carrierTime, frameCarriers, frameCarrierOverlays, frameCarrierHooks);
                }
                std::vector<world::CarrierVisuals::AircraftShadowCaster> casters;
                if (frame.hasBatch) {
                    casters.reserve(frame.drawnStates.size());
                    for (std::size_t i = 0; i < frame.drawnStates.size() && i < visibleAlive.size(); ++i) {
                        if (!visibleAlive[i] || visuals.hullRetired(i)) continue;
                        if (i < meta.size()) {
                            const auto g = ui::MonitorGui::classifyVehicleGlyph(meta[i].type, meta[i].name);
                            if (g == ui::MonitorGui::LabelGlyph::Missile || g == ui::MonitorGui::LabelGlyph::BombStore) {
                                continue;
                            }
                        }
                        const auto& st = frame.drawnStates[i];
                        if (!app::isValidEcefPosition(st.positionEcef)) continue;
                        world::CarrierVisuals::AircraftShadowCaster caster{};
                        caster.positionEcef = vsg::dvec3(st.positionEcef[0], st.positionEcef[1], st.positionEcef[2]);
                        std::memcpy(caster.rotationBodyToEcef, st.rotationBodyToEcef, sizeof(caster.rotationBodyToEcef));
                        const auto& sh = visuals.shape(i);
                        if (sh.valid) {
                            const double lenM = sh.hi.x - sh.lo.x;
                            const double spanM = sh.hi.y - sh.lo.y;
                            if (std::isfinite(lenM) && lenM > 2.0) caster.lengthM = static_cast<float>(lenM);
                            if (std::isfinite(spanM) && spanM > 2.0) caster.wingspanM = static_cast<float>(spanM);
                        }
                        casters.push_back(caster);
                    }
                }
                carrierVisuals.setAircraftShadowCasters(casters);
                carrierVisuals.update(frameCarriers, frameCarrierOverlays, carrierTime, light);
            } else if (carrierVisuals.activeCarrierCount() > 0u) {
                frameCarriers.clear();
                frameCarrierOverlays.clear();
                carrierVisuals.setAircraftShadowCasters({});
                carrierVisuals.update(frameCarriers, frameCarrierOverlays, wallSeconds, light);
            }
            visuals.setDaylight(light);
            airflow.setVisible(!effView.stripSmoke);
            airflow.setScreen(renderExt.width, renderExt.height);
            flow->setVisible(!effView.stripSmoke);
            flow->setScreen(renderExt.width, renderExt.height);
            vapour.setVisible(frame.hasBatch && !effView.stripSmoke);
            vapour.setScreen(renderExt.width, renderExt.height);
            combatParticles.setVisible(!effView.stripSmoke);
            debris.setTrailsVisible(!effView.stripSmoke);

            if (frame.hasBatch && frame.rawBatch) {
                double drawnTime = frame.simTime;
                for (std::size_t i = 0; i < frame.drawnStates.size() && i < alive.size() && i < frame.rawBatch->states.size(); ++i) {
                    if (alive[i] && !frame.drawnStates[i].crashed && !frame.rawBatch->states[i].crashed &&
                        std::isfinite(frame.drawnStates[i].simTime) && std::isfinite(frame.rawBatch->states[i].simTime)) {
                        drawnTime = frame.simTime + std::min(frame.drawnStates[i].simTime - frame.rawBatch->states[i].simTime, 0.0);
                        break;
                    }
                }
                const vsg::dmat4 viewMat = viewer.camera()->viewMatrix->transform();
                const vsg::dmat4 projMat = viewer.camera()->projectionMatrix->transform();
                world::DebrisVisuals::FlowInterleave flowRef;
                if (!effView.stripSmoke) {
                    if (frame.fuelFlows) airflow.setFuelFlows(*frame.fuelFlows);
                    airflow.setClock(drawnTime);
                    airflow.update(frame.drawnStates, visibleAlive, visuals, projMat,
                                   viewer.lookAt()->eye, *ellipsoid, sunDir, frame.tacticalFrame);

                    flow->update(drawnTime, frame.drawnStates, visibleAlive, visuals, projMat, viewer.lookAt()->eye,
                                 *ellipsoid, sunDir, &viewMat, frame.debrisFrame);
                    flowRef.active = flow->activeCenterEcef(flowRef.centerEcef, flowRef.laid, flowRef.scale);
                    telemetry.accumulateFlowCost(flow->cost());
                }

                const vsg::dvec3 camFwd = vsg::normalize(viewer.lookAt()->center - viewer.lookAt()->eye);
                const vsg::dvec3 camRight = vsg::normalize(vsg::cross(camFwd, viewer.lookAt()->up));
                const vsg::dvec3 camUp = vsg::normalize(vsg::cross(camRight, camFwd));
                if (frame.debrisFrame && frame.slots) {
                    std::unordered_map<std::uint32_t, std::size_t> slotByVehicleId;
                    const auto& slotDescs = *frame.slots;
                    for (std::size_t i = 0; i < slots && i < slotDescs.size(); ++i) {
                        if (slotDescs[i].id != 0u) slotByVehicleId[slotDescs[i].id] = i;
                    }
                    debris.update(*frame.debrisFrame, visuals, slotByVehicleId, projMat, renderExt.width, renderExt.height,
                                  viewer.lookAt()->eye, camRight, camUp, sunDir, light, frame.renderTime,
                                  flowRef.active ? &flowRef : nullptr);
                } else {
                    debris.clear();
                }

                combatParticles.addRotorEffects(frame.drawnStates, visibleAlive, visuals, frame.tacticalFrame, envHumidity, frame.renderTime);
                combatParticles.update(frame.combatVfxFrame, frame.debrisFrame, viewMat, projMat, renderExt.width, renderExt.height,
                                       viewer.lookAt()->eye, camRight, camUp, sunDir, light, frame.renderTime,
                                       flowRef.active ? &flowRef : nullptr);

                const std::uint32_t tactMask = controls->tacticalOverlayMask.load(std::memory_order_relaxed);
                tactSides.assign(slots, world::TacticalVolumes::Side::Neutral);
                std::vector<std::string> tactTypes(slots);
                for (std::size_t i = 0; i < slots && i < meta.size(); ++i) {
                    tactSides[i] = world::TacticalVolumes::inferSide(meta[i].name);
                    tactTypes[i] = meta[i].type;
                }
                tacticalVolumes.setVehicleTypes(std::move(tactTypes));
                const double wallSec = std::chrono::duration<double>(vsg::clock::now().time_since_epoch()).count();
                const double activeCloudBaseM = clouds.shown() ? clouds.weather().baseM : 1500.0;
                tacticalVolumes.update(tactMask, frame.tacticalFrame, frame.drawnStates, visibleAlive, tactSides, selected,
                                       projMat, viewer.lookAt()->eye, renderExt.width, renderExt.height, light, frame.renderTime,
                                       wallSec, sunDir, activeCloudBaseM, camFwd);
                const std::uint32_t engMask = controls->engineeringOverlayMask.load(std::memory_order_relaxed);
                engineeringOverlay.update(engMask, frame.avionicsFrame, frame.drawnStates, visibleAlive, &visuals, selected,
                                          projMat, viewer.lookAt()->eye, renderExt.width, renderExt.height, light, frame.renderTime,
                                          wallSec, sunDir);
                const bool tactActive = tacticalVolumes.lastVertexCount() > 0;
                const bool engActive = engineeringOverlay.lastVertexCount() > 0;
                if (tactActive) viewer.setSceneCopied(true);
                viewer.setSceneDepthCopied(flow->active() || debris.trailQuadCount() > 0 || combatParticles.active() || tactActive || engActive);

                if (!effView.stripSmoke) {
                    vapour.update(frame.drawnStates, visibleAlive, visuals, viewMat, projMat, viewer.lookAt()->eye, sunDir, light);
                }
                tacticalOverlays->update(frame.tacticalFrame, frame.drawnStates, alive, meta, selected,
                                         viewMat, projMat, viewer.lookAt()->eye,
                                         plan2SubViewportActive ? vpW : ext.width,
                                         plan2SubViewportActive ? vpH : ext.height,
                                         frame.renderTime,
                                         plan2SubViewportActive ? vpX : 0u,
                                         plan2SubViewportActive ? vpY : 0u);
                telemetry.accumulateTactMs(tacticalOverlays->lastDrawMs());
            } else {
                tacticalVolumes.update(0u, nullptr, {}, alive, {}, selected,
                                       viewer.camera()->projectionMatrix->transform(), viewer.lookAt()->eye,
                                       renderExt.width, renderExt.height, 1.0f, 0.0, 0.0);
                engineeringOverlay.update(0u, nullptr, {}, alive, &visuals, selected,
                                          viewer.camera()->projectionMatrix->transform(), viewer.lookAt()->eye,
                                          renderExt.width, renderExt.height, 1.0f, 0.0, 0.0);
                tacticalOverlays->update(nullptr, {}, alive, meta, selected,
                                         viewer.camera()->viewMatrix->transform(), viewer.camera()->projectionMatrix->transform(),
                                         viewer.lookAt()->eye,
                                         plan2SubViewportActive ? vpW : ext.width,
                                         plan2SubViewportActive ? vpH : ext.height,
                                         0.0,
                                         plan2SubViewportActive ? vpX : 0u,
                                         plan2SubViewportActive ? vpY : 0u);
            }
        }
        if (auto pass = viewer.depthPrepass().second) {
            pass->setAllChildren(vapour.wantsSolid() || tacticalVolumes.lastVertexCount() > 0);
        }

        // 9. UI Synchronization & Terrain Tile Prefetch
        {
            const vsg::dvec3 lla = ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->eye);
            controls->eyeLatDeg.store(lla.x, std::memory_order_relaxed);
            controls->eyeLonDeg.store(lla.y, std::memory_order_relaxed);
            controls->eyeAltM.store(lla.z, std::memory_order_relaxed);
            controls->eyeDistanceM.store(camera->distance(), std::memory_order_relaxed);
        }
        if (terrain && frame.rawBatch && ++tileTick % 60 == 0) {
            for (const auto& st : frame.rawBatch->states) {
                if (app::isValidEcefPosition(st.positionEcef)) terrain->requestAround(st.latitudeRad, st.longitudeRad);
            }
            if (cameraGround || shoreGround) {
                const vsg::dvec3 focusLla = ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->center);
                const double fLat = vsg::radians(focusLla.x);
                const double fLon = vsg::radians(focusLla.y);
                if (cameraGround) cameraGround->warmCoarseAround(fLat, fLon, 8u);
                if (shoreGround) shoreGround->warmCoarseAround(fLat, fLon, 8u);
            }
        }
        gui->setBatch(frame.rawBatch);
        gui->setStatus(frame.flightStatus);
        cameraPreview->update();
        session->syncWeaponDiagnostics(*weaponDiagnosticsGui, selected, advInput.paused);
        {
            const std::size_t at = static_cast<std::size_t>(std::max(selected, 0));
            const std::string followName = at < meta.size() ? meta[at].name : std::string();
            const std::string followType = at < meta.size() ? meta[at].type : std::string();
            const int activeSlot = anyAlive ? selected : -1;
            const double uiSimTime = frame.hasBatch ? frame.simTime : 0.0;
            missionGui->setWeaponDiagnostics(weaponDiagnosticsGui->snapshot());
            session->syncMissionGui(*missionGui, activeSlot, followName, followType,
                                    target, frame.tacticalFrame, uiSimTime, frame.avionicsFrame);
            avionicsMfdGui->update(session->liveMirror(), frame.avionicsFrame, frame.tacticalFrame,
                                   weaponDiagnosticsGui->snapshot(), target,
                                   frame.rawBatch ? &frame.rawBatch->states : nullptr,
                                   frame.alive, frame.vehicleMeta, activeSlot, followName, followType, uiSimTime);
            fogOfWarView->update(session->liveMirror(), frame.avionicsFrame, frame.tacticalFrame,
                                 frame.rawBatch ? &frame.rawBatch->states : nullptr,
                                 frame.alive, frame.vehicleMeta, activeSlot,
                                 viewer.camera()->viewMatrix->transform(), viewer.camera()->projectionMatrix->transform(),
                                 plan2SubViewportActive ? vpW : ext.width,
                                 plan2SubViewportActive ? vpH : ext.height,
                                 uiSimTime,
                                 plan2SubViewportActive ? vpX : 0u,
                                 plan2SubViewportActive ? vpY : 0u);

            // Build concise native VIS-M15 engineering legend summary when any 3-D engineering layer is active
            std::string engSummary;
            const std::uint32_t engMask = controls->engineeringOverlayMask.load(std::memory_order_relaxed);
            if (engMask != 0u && frame.avionicsFrame && activeSlot >= 0) {
                char ebuf[220];
                if ((engMask & (ui::kEngRcsLoaded | ui::kEngRcsClean)) != 0u) {
                    for (const auto& rcs : frame.avionicsFrame->rcsPolars) {
                        if (static_cast<int>(rcs.slot) != activeSlot) continue;
                        std::snprintf(ebuf, sizeof ebuf,
                                      "RCS(%.0fGHz) 机头: 洁净 %.1f / 挂载 %.1f dBsm · 侧向 %.1f/%.1f · 挂架增量 %+.1f dB [%s]",
                                      static_cast<double>(rcs.frequencyGhz),
                                      static_cast<double>(rcs.cleanNoseDbsm), static_cast<double>(rcs.loadedNoseDbsm),
                                      static_cast<double>(rcs.cleanBeamDbsm), static_cast<double>(rcs.loadedBeamDbsm),
                                      static_cast<double>(rcs.externalDeltaDb), rcs.loadoutSummary);
                        engSummary = ebuf;
                        break;
                    }
                }
                if ((engMask & ui::kEngXRay) != 0u) {
                    for (const auto& s : frame.avionicsFrame->smsCg) {
                        if (static_cast<int>(s.slot) != activeSlot) continue;
                        std::snprintf(ebuf, sizeof ebuf, "%sX-Ray CG(B-33): X%+.2f Y%+.2f Z%+.2f m · 油 %.0f kg",
                                      engSummary.empty() ? "" : " | ",
                                      static_cast<double>(s.cgBodyM[0]), static_cast<double>(s.cgBodyM[1]),
                                      static_cast<double>(s.cgBodyM[2]), static_cast<double>(s.fuelKg));
                        engSummary += ebuf;
                        break;
                    }
                }
                if ((engMask & ui::kEngKillCam) != 0u && !frame.avionicsFrame->terminalKills.empty()) {
                    const auto& k = frame.avionicsFrame->terminalKills.back();
                    std::snprintf(ebuf, sizeof ebuf, "%s末段杀伤(%s): 脱靶 %.1fm · 50kPa=%.1fm/20kPa=%.1fm · 破片 %.0f/%.0f · THOR=%u",
                                  engSummary.empty() ? "" : " | ",
                                  k.weaponName[0] ? k.weaponName : "弹药",
                                  static_cast<double>(k.missDistanceM),
                                  static_cast<double>(k.blastR50kPaM), static_cast<double>(k.blastR20kPaM),
                                  static_cast<double>(k.fragmentsStriking), static_cast<double>(k.fragmentsThrown),
                                  static_cast<unsigned>(k.hitCount));
                    engSummary += ebuf;
                }
            }
            gui->setEngineeringSummary(std::move(engSummary));

            // --- Phase 3: Physically-Driven 3-D Audio Engine & Live Debrief Bookmarks ---
            {
                const double audDt = (prevAudioWallS >= 0.0) ? std::clamp(wallSeconds - prevAudioWallS, 0.001, 0.1) : 0.016;
                const vsg::dvec3 eye = viewer.lookAt()->eye;
                const vsg::dvec3 center = viewer.lookAt()->center;
                const vsg::dvec3 up = viewer.lookAt()->up;
                vsg::dvec3 fwd = center - eye;
                const double fwdLen = vsg::length(fwd);
                if (fwdLen > 1e-6) fwd /= fwdLen;
                else fwd = vsg::dvec3(0.0, 1.0, 0.0);
                vsg::dvec3 right = vsg::cross(fwd, up);
                const double rLen = vsg::length(right);
                if (rLen > 1e-6) right /= rLen;
                else right = vsg::dvec3(1.0, 0.0, 0.0);

                vsg::dvec3 eyeVel(0.0, 0.0, 0.0);
                if (prevAudioWallS >= 0.0 && audDt > 1e-4) {
                    const vsg::dvec3 deltaEye = eye - prevAudioEyeEcef;
                    const double spd = vsg::length(deltaEye) / audDt;
                    // Ignore instantaneous camera teleports (> 2,500 m/s) so jumps never cause artificial Doppler chirps.
                    if (std::isfinite(spd) && spd < 2500.0) {
                        eyeVel = deltaEye / audDt;
                    }
                }
                prevAudioEyeEcef = eye;
                prevAudioWallS = wallSeconds;

                audio::AcousticFrameInput ain{};
                ain.simTimeS = uiSimTime;
                ain.realDtS = audDt;
                ain.eyeEcef[0] = eye.x; ain.eyeEcef[1] = eye.y; ain.eyeEcef[2] = eye.z;
                ain.eyeVelEcef[0] = eyeVel.x; ain.eyeVelEcef[1] = eyeVel.y; ain.eyeVelEcef[2] = eyeVel.z;
                ain.rightEcef[0] = right.x; ain.rightEcef[1] = right.y; ain.rightEcef[2] = right.z;
                ain.forwardEcef[0] = fwd.x; ain.forwardEcef[1] = fwd.y; ain.forwardEcef[2] = fwd.z;
                ain.eyeAltM = controls->eyeAltM.load(std::memory_order_relaxed);
                ain.masterVolume = controls->audioVolume.load(std::memory_order_relaxed);
                ain.muted = controls->audioMuted.load(std::memory_order_relaxed);
                ain.rwrEnabled = controls->audioRwrEnabled.load(std::memory_order_relaxed);
                ain.paused = advInput.paused;
                ain.activeSession = frame.hasBatch && anyAlive;

                if (ain.activeSession && frame.tacticalFrame && activeSlot >= 0) {
                    const std::uint32_t fSlot = static_cast<std::uint32_t>(activeSlot);
                    for (const auto& er : frame.tacticalFrame->esmRays) {
                        if (er.observerSlot != fSlot) continue;
                        if ((er.flags & ipc::kTactEsmWarning) != 0u) {
                            ain.mawsWarning = true;
                        }
                        if (er.emitterMode == 1u || er.emitterMode == 2u) { // Lock or Illumination
                            ain.rwrSttLock = true;
                        }
                    }
                    for (const auto& rv : frame.tacticalFrame->radars) {
                        if ((rv.flags & ipc::kTactRadarSeeker) != 0u) continue;
                        if ((rv.flags & (ipc::kTactRadarSttLock | ipc::kTactRadarIlluminating)) != 0u &&
                            rv.targetId != 0u && rv.slot != fSlot && target) {
                            const double dx = rv.targetEcef[0] - target->positionEcef[0];
                            const double dy = rv.targetEcef[1] - target->positionEcef[1];
                            const double dz = rv.targetEcef[2] - target->positionEcef[2];
                            if (dx * dx + dy * dy + dz * dz < 1500.0 * 1500.0) {
                                ain.rwrSttLock = true;
                            }
                        }
                    }
                }

                const bool audioTimeScrubbed =
                    (prevAudioSimTimeS >= 0.0 &&
                     (uiSimTime + 0.25 < prevAudioSimTimeS || std::abs(uiSimTime - prevAudioSimTimeS) > 2.0));
                if (audioTimeScrubbed) {
                    lastAudioVfxSimTimeS = uiSimTime - 1e-3;
                    std::fill(prevAudioAlive.begin(), prevAudioAlive.end(), 0u);
                    prevCatapultMask.clear();
                    prevWireMask.clear();
                }
                prevAudioSimTimeS = uiSimTime;

                const auto& audStates = !frame.drawnStates.empty()
                    ? frame.drawnStates
                    : (frame.rawBatch ? frame.rawBatch->states : frame.drawnStates);
                if (ain.activeSession && !audStates.empty()) {
                    const std::size_t nAud = std::min({slots, alive.size(), audStates.size()});
                    if (prevAudioAlive.size() < nAud) prevAudioAlive.resize(nAud, 0u);
                    ain.vehicles.reserve(nAud);
                    for (std::size_t i = 0; i < nAud; ++i) {
                        const bool isA = (alive[i] != 0u);
                        const bool wasA = (prevAudioAlive[i] != 0u);
                        prevAudioAlive[i] = alive[i];
                        if (!isA) continue;
                        const auto& st = audStates[i];
                        const std::string_view tp = i < meta.size() ? std::string_view(meta[i].type) : std::string_view{};
                        const std::string_view nm = i < meta.size() ? std::string_view(meta[i].name) : std::string_view{};
                        const auto glyph = ui::MonitorGui::classifyVehicleGlyph(tp, nm);

                        audio::AcousticVehicleInput vi{};
                        vi.slot = static_cast<std::uint32_t>(i);
                        std::copy_n(st.positionEcef, 3, vi.posEcef);
                        const double* R = st.rotationBodyToEcef;
                        vi.velEcef[0] = R[0] * st.velocityBodyMs[0] + R[1] * st.velocityBodyMs[1] + R[2] * st.velocityBodyMs[2];
                        vi.velEcef[1] = R[3] * st.velocityBodyMs[0] + R[4] * st.velocityBodyMs[1] + R[5] * st.velocityBodyMs[2];
                        vi.velEcef[2] = R[6] * st.velocityBodyMs[0] + R[7] * st.velocityBodyMs[1] + R[8] * st.velocityBodyMs[2];
                        vi.mach = st.mach;
                        vi.airspeedMs = st.airspeedTrueMs;
                        vi.engineCount = st.engineCount;
                        vi.onGround = (st.onGround != 0);
                        vi.isFocused = (static_cast<int>(i) == activeSlot);
                        const int ec = std::clamp(st.engineCount, 0, 4);
                        double thrSum = 0.0;
                        for (int ei = 0; ei < ec; ++ei) {
                            thrSum += st.throttlePosition[ei];
                            vi.afterburner = std::max(vi.afterburner, st.afterburner[ei]);
                            vi.engineN2 = std::max(vi.engineN2, st.engineN2[ei]);
                            vi.engineRpm = std::max(vi.engineRpm, st.engineRpm[ei]);
                            vi.totalThrustN += std::max(0.0, st.thrustN[ei]);
                        }
                        if (ec > 0) vi.throttle = thrSum / static_cast<double>(ec);

                        if (tp.rfind("surface:", 0) == 0) {
                            vi.kind = audio::PropulsionAudioKind::Silent;
                        } else if (glyph == ui::MonitorGui::LabelGlyph::Missile) {
                            vi.kind = audio::PropulsionAudioKind::Rocket;
                            if (!wasA && !advInput.paused && !audioTimeScrubbed) {
                                soundEngine.triggerMissileLaunch(vi.posEcef, std::max(vi.totalThrustN, 15000.0));
                            }
                        } else if (glyph == ui::MonitorGui::LabelGlyph::BombStore) {
                            vi.kind = audio::PropulsionAudioKind::Silent;
                        } else if (glyph == ui::MonitorGui::LabelGlyph::Helicopter ||
                                   glyph == ui::MonitorGui::LabelGlyph::Multirotor) {
                            vi.kind = audio::PropulsionAudioKind::Helicopter;
                        } else if (glyph == ui::MonitorGui::LabelGlyph::LightGa ||
                                   tp.find("c130") != std::string_view::npos || tp.find("e2d") != std::string_view::npos) {
                            vi.kind = audio::PropulsionAudioKind::Propeller;
                        } else if (st.crashed == 0) {
                            vi.kind = audio::PropulsionAudioKind::Jet;
                        }
                        ain.vehicles.push_back(vi);
                    }
                }

                // Trigger gun bursts & decoy pops strictly from live CombatVfxFrameV1 events
                if (ain.activeSession && !advInput.paused && frame.combatVfxFrame &&
                    frame.combatVfxFrame->simTime > lastAudioVfxSimTimeS + 1e-4) {
                    lastAudioVfxSimTimeS = frame.combatVfxFrame->simTime;
                    for (const auto& ev : frame.combatVfxFrame->events) {
                        const auto ek = static_cast<ipc::CombatVfxEventKindV1>(ev.kind);
                        if (ek == ipc::CombatVfxEventKindV1::MuzzleFlash) {
                            soundEngine.triggerGunBurst(ev.positionEcef);
                        } else if (ek == ipc::CombatVfxEventKindV1::CountermeasureEject) {
                            soundEngine.triggerCountermeasure(ev.positionEcef);
                        }
                    }
                }

                // Trigger carrier catapult & arresting wire transients strictly on live overlay edges
                if (ain.activeSession && !advInput.paused && !frameCarriers.empty()) {
                    if (prevCatapultMask.size() < frameCarriers.size()) {
                        prevCatapultMask.resize(frameCarriers.size(), 0u);
                        prevWireMask.resize(frameCarriers.size(), 0u);
                    }
                    for (std::size_t ci = 0; ci < frameCarriers.size() && ci < frameCarrierOverlays.size(); ++ci) {
                        const auto& ov = frameCarrierOverlays[ci];
                        std::uint8_t catMask = 0u, wireMask = 0u;
                        for (std::size_t k = 0; k < ov.catapultFiring.size() && k < 8u; ++k) {
                            if (ov.catapultFiring[k]) catMask |= static_cast<std::uint8_t>(1u << k);
                        }
                        for (std::size_t k = 0; k < ov.wireEngaged.size() && k < 8u; ++k) {
                            if (ov.wireEngaged[k]) wireMask |= static_cast<std::uint8_t>(1u << k);
                        }
                        const double cPos[3] = {
                            frameCarriers[ci].positionEcef[0],
                            frameCarriers[ci].positionEcef[1],
                            frameCarriers[ci].positionEcef[2],
                        };
                        if (!audioTimeScrubbed && (catMask & ~prevCatapultMask[ci]) != 0u) soundEngine.triggerCatapult(cPos);
                        if (!audioTimeScrubbed && (wireMask & ~prevWireMask[ci]) != 0u) soundEngine.triggerArrestingWire(cPos);
                        prevCatapultMask[ci] = catMask;
                        prevWireMask[ci] = wireMask;
                    }
                }

                // Populate focused crew physiological stress strictly from live AvionicsShowcaseFrameV1
                if (ain.activeSession && frame.avionicsFrame && activeSlot >= 0) {
                    for (const auto& c : frame.avionicsFrame->components) {
                        if (static_cast<int>(c.slot) == activeSlot && (c.flags & ipc::kAvCompCrew) != 0u &&
                            (c.flags & ipc::kAvCompDestroyed) == 0u) {
                            ain.pilotGloc = (c.flags & ipc::kAvCompPilotGloc) != 0u;
                            ain.pilotBlackout = (c.flags & ipc::kAvCompPilotBlackout) != 0u;
                            ain.pilotBloodSupply01 = c.fuelFraction01;
                            break;
                        }
                    }
                }

                soundEngine.updateFrame(ain);
                const auto atel = soundEngine.telemetry();
                controls->audioDeviceOpen.store(atel.deviceOpen, std::memory_order_relaxed);
                controls->audioActiveVoices.store(atel.activeVoices, std::memory_order_relaxed);
                controls->audioPendingEvents.store(atel.pendingDelayedEvents, std::memory_order_relaxed);
                controls->audioFocusedDoppler.store(atel.focusedDopplerRatio, std::memory_order_relaxed);
                controls->audioLastExplDelayS.store(atel.lastExplosionDelayS, std::memory_order_relaxed);

                // Live rolling debrief events & manual "+ 书签" bookmark button handling
                if (!isReplay && frame.hasBatch && frame.rawBatch && !frame.rawBatch->states.empty()) {
                    if (std::abs(uiSimTime - lastLiveDebriefSimTimeS) > 1e-6) {
                        lastLiveDebriefSimTimeS = uiSimTime;
                        liveDebriefNames.resize(meta.size());
                        liveDebriefTypes.resize(meta.size());
                        for (std::size_t i = 0; i < meta.size(); ++i) {
                            liveDebriefNames[i].assign(meta[i].name);
                            liveDebriefTypes[i].assign(meta[i].type);
                        }
                        liveDebriefTracker.observeLiveFrame(uiSimTime, frame.rawBatch->states, alive,
                                                            liveDebriefNames, liveDebriefTypes,
                                                            frame.tacticalFrame, frame.combatVfxFrame, frame.avionicsFrame);
                    }
                    if (controls->addBookmarkRequested.exchange(false, std::memory_order_relaxed)) {
                        liveDebriefTracker.addUserBookmark(uiSimTime, static_cast<std::uint32_t>(std::max(activeSlot, 0)), followName);
                    }
                    if (liveDebriefTracker.revision() != lastLiveDebriefRev) {
                        lastLiveDebriefRev = liveDebriefTracker.revision();
                        gui->setDebriefEvents(liveDebriefTracker.events());
                    }
                } else if (controls->addBookmarkRequested.exchange(false, std::memory_order_relaxed)) {
                    ++userReplayBookmarkSeq;
                    char bLbl[128];
                    std::snprintf(bLbl, sizeof bLbl, "分析书签 #%d (%s)",
                                  userReplayBookmarkSeq, followName.empty() ? "全局" : followName.c_str());
                    gui->appendDebriefEvent(ui::DebriefEvent{
                        uiSimTime, static_cast<std::uint32_t>(std::max(activeSlot, 0)),
                        ui::DebriefEventKind::UserBookmark, bLbl});
                }

                // Sync FSZ1 compression badge state once per active replay path (zero per-frame disk I/O)
                {
                    static std::string lastCheckedReplayPath;
                    if (auto* replaySrc = dynamic_cast<app::ReplaySessionSource*>(session.get());
                        replaySrc && !replaySrc->empty()) {
                        if (lastCheckedReplayPath != replaySrc->replayPath()) {
                            lastCheckedReplayPath = replaySrc->replayPath();
                            controls->replayIsCompressed.store(
                                ipc::Recording::isCompressedFile(lastCheckedReplayPath),
                                std::memory_order_relaxed);
                        }
                    } else if (!lastCheckedReplayPath.empty()) {
                        lastCheckedReplayPath.clear();
                        controls->replayIsCompressed.store(false, std::memory_order_relaxed);
                    }
                }

                // One-click Tacview ACMI 2.2 export from replay toolbar
                if (controls->exportAcmiRequested.exchange(false, std::memory_order_relaxed)) {
                    if (auto* replaySrc = dynamic_cast<app::ReplaySessionSource*>(session.get());
                        replaySrc && !replaySrc->empty()) {
                        std::filesystem::path srcPath(replaySrc->replayPath());
                        std::filesystem::path outPath = srcPath;
                        outPath.replace_extension(".txt.acmi");
                        ipc::TacviewAcmiExportOptions acmiOpt;
                        ipc::TacviewAcmiExportStats acmiStats;
                        std::string acmiErr;
                        if (ipc::exportRecordingToTacviewAcmi(replaySrc->recording(), outPath, acmiOpt, &acmiStats, &acmiErr)) {
                            gui->setReplayStatusToast("已导出 ACMI: " + outPath.filename().string(), 5.0, false);
                        } else {
                            gui->setReplayStatusToast("导出 ACMI 失败: " + acmiErr, 6.0, true);
                        }
                    } else {
                        gui->setReplayStatusToast("导出 ACMI 失败: 当前回放未加载有效录像", 5.0, true);
                    }
                }

                // One-click FSZ1 chunked compression from replay toolbar (.fsrec -> .fsz)
                if (controls->compressReplayRequested.exchange(false, std::memory_order_relaxed)) {
                    if (auto* replaySrc = dynamic_cast<app::ReplaySessionSource*>(session.get());
                        replaySrc && !replaySrc->empty()) {
                        std::filesystem::path srcPath(replaySrc->replayPath());
                        if (ipc::Recording::isCompressedFile(srcPath)) {
                            gui->setReplayStatusToast("当前录像已是 FSZ1 压缩格式，无需重复压缩", 4.5, false);
                        } else {
                            std::filesystem::path fszPath = srcPath;
                            fszPath.replace_extension(".fsz");
                            std::string cmpErr;
                            if (replaySrc->recording().saveCompressed(fszPath, &cmpErr)) {
                                std::error_code szEc;
                                const auto rawSz = std::filesystem::file_size(srcPath, szEc);
                                const auto fszSz = std::filesystem::file_size(fszPath, szEc);
                                const double mb = static_cast<double>(fszSz) / (1024.0 * 1024.0);
                                const double ratio = (fszSz > 0u && rawSz > 0u)
                                    ? (static_cast<double>(rawSz) / static_cast<double>(fszSz))
                                    : 1.0;
                                char toastBuf[192];
                                std::snprintf(toastBuf, sizeof toastBuf, "已压缩录像: %s (%.1f×, %.2f MB)",
                                              fszPath.filename().string().c_str(), ratio, mb);
                                gui->setReplayStatusToast(toastBuf, 6.0, false);
                            } else {
                                gui->setReplayStatusToast("压缩录像失败: " + cmpErr, 6.0, true);
                            }
                        }
                    } else {
                        gui->setReplayStatusToast("压缩录像失败: 当前回放未加载有效录像", 5.0, true);
                    }
                }
            }

            // Feed active vehicle roster & live/replay telemetry into Plan-2 Workbench trays and top bar.
            std::vector<ui::VehicleRosterRow> rosterRows;
            if (frame.hasBatch) {
                const auto& srcStates = !frame.drawnStates.empty()
                    ? frame.drawnStates
                    : (frame.rawBatch ? frame.rawBatch->states : frame.drawnStates);
                const std::size_t nRows = std::min({slots, alive.size(), srcStates.size()});
                rosterRows.reserve(nRows);
                for (std::size_t i = 0; i < nRows; ++i) {
                    if (!alive[i]) continue;
                    if (strictAgentFog && (i >= agentMask.size() || agentMask[i] == 0u)) continue;
                    const auto& st = srcStates[i];
                    ui::VehicleRosterRow row{};
                    row.slot = static_cast<int>(i);
                    row.callsign = (i < meta.size() && !meta[i].name.empty()) ? meta[i].name : ("v" + std::to_string(i));
                    std::string typeStr = (i < meta.size()) ? meta[i].type : std::string();
                    if (typeStr.rfind("jsbsim:", 0) == 0) typeStr = typeStr.substr(7);
                    row.aircraftType = std::move(typeStr);
                    const auto glyph = (i < meta.size())
                        ? ui::MonitorGui::classifyVehicleGlyph(meta[i].type, meta[i].name)
                        : ui::MonitorGui::LabelGlyph::Auto;
                    if (glyph == ui::MonitorGui::LabelGlyph::Missile || glyph == ui::MonitorGui::LabelGlyph::BombStore) {
                        row.faction = "weapon";
                    } else {
                        const auto side = world::TacticalVolumes::inferSide(row.callsign);
                        row.faction = (side == world::TacticalVolumes::Side::Blue) ? "blue"
                                    : (side == world::TacticalVolumes::Side::Red)  ? "red"
                                                                                   : "neutral";
                    }
                    row.altitudeMslM = std::isfinite(st.altitudeMslM) ? st.altitudeMslM : 0.0;
                    row.airspeedMs = std::isfinite(st.airspeedTrueMs) ? st.airspeedTrueMs : 0.0;
                    row.headingDeg = std::isfinite(st.eulerRad[2])
                        ? (st.eulerRad[2] * (180.0 / 3.14159265358979323846))
                        : 0.0;
                    row.mach = std::isfinite(st.mach) ? st.mach : 0.0;
                    if (st.crashed) {
                        row.statusText = "坠毁";
                    } else if (st.diverged) {
                        row.statusText = "发散";
                    } else if (st.onGround) {
                        bool onDeck = false;
                        for (const auto& c : frameCarriers) {
                            const auto deck = effects::carrier_math::sampleDeckContactGeodetic(
                                c, st.latitudeRad, st.longitudeRad, st.altitudeMslM);
                            if (deck.onDeckFootprint) {
                                onDeck = true;
                                break;
                            }
                        }
                        row.statusText = onDeck ? "甲板" : "地面";
                    } else {
                        const char* sevWord = nullptr;
                        if (frame.flightStatus && i < frame.flightStatus->size() &&
                            ui::MonitorGui::severity((*frame.flightStatus)[i], &sevWord) > 0 && sevWord && sevWord[0]) {
                            row.statusText = sevWord;
                        } else {
                            row.statusText = "空中";
                        }
                    }
                    row.alive = true;
                    rosterRows.push_back(std::move(row));
                }
            }
            scenarioHub->setActiveVehicleRoster(std::move(rosterRows), selected);

            // Feed live active carriers (6-DOF hydrodynamics + deck ops) into Entity Roster & CarrierDeck widget.
            {
                std::vector<ui::CarrierRosterRow> carRows;
                carRows.reserve(frameCarriers.size());
                for (std::size_t ci = 0; ci < frameCarriers.size(); ++ci) {
                    const auto& c = frameCarriers[ci];
                    ui::CarrierRosterRow cr{};
                    cr.id = c.id;
                    cr.name = c.name.empty() ? ("航母 #" + std::to_string(c.id)) : c.name;
                    switch (c.geometry.carrierClass) {
                    case effects::CarrierClass::Type001LiaoningCv16: cr.classLabelZh = "001型 滑跃"; cr.isStobar = true; break;
                    case effects::CarrierClass::Type002ShandongCv17: cr.classLabelZh = "002型 滑跃"; cr.isStobar = true; break;
                    case effects::CarrierClass::Type003FujianCv18:   cr.classLabelZh = "003型 电弹"; cr.isStobar = false; break;
                    case effects::CarrierClass::FordCvn78:           cr.classLabelZh = "福特级 电弹"; cr.isStobar = false; break;
                    case effects::CarrierClass::NimitzReaganCvn76:   cr.classLabelZh = "尼米兹后期型"; cr.isStobar = false; break;
                    case effects::CarrierClass::NimitzCvn68:         cr.classLabelZh = "尼米兹级 蒸弹"; cr.isStobar = false; break;
                    default:                                         cr.classLabelZh = "航空母舰"; break;
                    }
                    cr.speedMs = c.steadySpeedMs;
                    cr.headingDeg = c.yawRad * (180.0 / 3.14159265358979323846);
                    cr.deckHeightM = c.geometry.deckHeightMslM;
                    cr.displacementTonnes = c.displacementTonnes;
                    cr.shaftPowerFrac = c.shaftPowerFraction;
                    cr.rudderDeg = c.rudderAngleRad * (180.0 / 3.14159265358979323846);
                    cr.yawRateDegS = c.yawRateRadS * (180.0 / 3.14159265358979323846);
                    cr.turnHeelDeg = c.turnHeelRad * (180.0 / 3.14159265358979323846);
                    cr.rollDeg = c.rollRad * (180.0 / 3.14159265358979323846);
                    cr.pitchDeg = c.pitchRad * (180.0 / 3.14159265358979323846);
                    cr.heaveM = -c.heaveDownM;
                    cr.seaState = c.seaState;
                    cr.significantWaveHeightM = c.significantWaveHeightM;
                    cr.wodHeadMs = c.windOverDeckHeadMs;
                    cr.wodCrossMs = c.windOverDeckCrossMs;
                    cr.windSpeedMs = c.ambientWindSpeedMs;
                    cr.windFromDeg = c.ambientWindFromDeg;
                    cr.foulDeck = c.foulDeck;
                    cr.totalCatapultCount = static_cast<int>(
                        cr.isStobar ? c.geometry.activeStobarSpotCount() : c.geometry.activeCatapultCount());
                    cr.totalWireCount = static_cast<int>(c.geometry.activeWireCount());
                    if (ci < frameCarrierOverlays.size()) {
                        const auto& ov = frameCarrierOverlays[ci];
                        for (std::size_t k = 0; k < ov.catapultFiring.size(); ++k) {
                            if (ov.catapultFiring[k]) ++cr.activeCatapultCount;
                        }
                        for (std::size_t k = 0; k < ov.wireEngaged.size(); ++k) {
                            if (ov.wireEngaged[k]) ++cr.engagedWireCount;
                        }
                    }
                    carRows.push_back(std::move(cr));
                }
                scenarioHub->setActiveCarriers(std::move(carRows));
            }

            // Feed live aerial refueling rig telemetry into AerialRefuel widget (100% native simulation truth — zero client integration!).
            {
                std::vector<ui::RefuelTelemetryRow> rfRows;
                if (frame.tacticalFrame && !frame.tacticalFrame->refuels.empty()) {
                    rfRows.reserve(frame.tacticalFrame->refuels.size());
                    for (const auto& rf : frame.tacticalFrame->refuels) {
                        ui::RefuelTelemetryRow row{};
                        const bool hasExt = (rf.flags & ipc::kTactRefuelFlagHasExt) != 0u;
                        if (rf.tankerSlot < meta.size()) row.tankerCallsign = meta[rf.tankerSlot].name;
                        row.isBoom = (rf.method == ipc::kTactRefuelMethodBoom);
                        row.deployed = (rf.state >= ipc::kTactRefuelStateDeploying);
                        row.inContact = (rf.state == ipc::kTactRefuelStateContact);
                        row.lengthM = static_cast<double>(rf.boomLengthM);
                        row.maxLengthM = (hasExt && rf.maxLengthDm > 0u)
                                             ? static_cast<double>(rf.maxLengthDm) * 0.1
                                             : (row.isBoom ? 14.3 : 15.2);
                        row.azDeg = static_cast<double>(rf.boomAzRad) * (180.0 / 3.14159265358979323846);
                        row.elDeg = static_cast<double>(rf.boomElRad) * (180.0 / 3.14159265358979323846);
                        row.flowRateKgS = static_cast<double>(rf.transferRateKgS);
                        row.transferredKg = hasExt ? static_cast<double>(rf.totalTransferredHalfKg) * 0.5 : 0.0;
                        row.hoseWhipActive = hasExt && ((rf.flags & ipc::kTactRefuelFlagHoseWhip) != 0u);
                        row.impactWarning = hasExt && ((rf.flags & ipc::kTactRefuelFlagRimStrike) != 0u);
                        if (hasExt) {
                            if (row.isBoom) {
                                const std::uint8_t packed = static_cast<std::uint8_t>(rf.basketPitchOrPdl);
                                row.pdlUpDown = static_cast<int>(packed & 0x0Fu) - 2;
                                row.pdlFwdAft = static_cast<int>((packed >> 4) & 0x0Fu) - 2;
                                row.hasNativePdl = true;
                            } else {
                                row.hoseMode1VertM = static_cast<double>(rf.mode1Vert25mm) * 0.025;
                            }
                        }
                        if (row.inContact && rf.receiverSlot < meta.size()) {
                            row.receiverCallsign = meta[rf.receiverSlot].name;
                            if (rf.tankerSlot < frame.drawnStates.size() && rf.receiverSlot < frame.drawnStates.size()) {
                                const auto& tp = frame.drawnStates[rf.tankerSlot].positionEcef;
                                const auto& rp = frame.drawnStates[rf.receiverSlot].positionEcef;
                                row.separationM = std::sqrt((tp[0]-rp[0])*(tp[0]-rp[0]) + (tp[1]-rp[1])*(tp[1]-rp[1]) + (tp[2]-rp[2])*(tp[2]-rp[2]));
                            }
                        } else if (rf.tankerSlot < frame.drawnStates.size()) {
                            // Find closest non-tanker aircraft for approach separation readout
                            double bestDist = 1e9;
                            const auto& tp = frame.drawnStates[rf.tankerSlot].positionEcef;
                            for (std::size_t si = 0; si < frame.drawnStates.size() && si < alive.size(); ++si) {
                                if (!alive[si] || si == rf.tankerSlot) continue;
                                const auto& rp = frame.drawnStates[si].positionEcef;
                                const double d = std::sqrt((tp[0]-rp[0])*(tp[0]-rp[0]) + (tp[1]-rp[1])*(tp[1]-rp[1]) + (tp[2]-rp[2])*(tp[2]-rp[2]));
                                if (d < bestDist) {
                                    bestDist = d;
                                    if (si < meta.size()) row.receiverCallsign = meta[si].name;
                                }
                            }
                            if (bestDist < 1e8) row.separationM = bestDist;
                        }
                        rfRows.push_back(std::move(row));
                    }
                }
                scenarioHub->setAerialRefuelTelemetry(std::move(rfRows));
            }

            // Feed live atmosphere & focused terrain-clearance telemetry into EnvTerrain widget.
            {
                ui::EnvTerrainSnapshot envSnap{};
                envSnap.valid = true;
                if (hasLastEnvState) {
                    envSnap.seaLevelTempC = std::isfinite(lastEnvState.temperatureSeaLevelK) ? (lastEnvState.temperatureSeaLevelK - 273.15) : 15.0;
                    envSnap.seaLevelPressureHpa = std::isfinite(lastEnvState.pressureSeaLevelPa) ? (lastEnvState.pressureSeaLevelPa * 0.01) : 1013.25;
                    envSnap.windSpeedMs = std::isfinite(lastEnvState.windSpeedMs) ? lastEnvState.windSpeedMs : 0.0;
                    envSnap.windFromDeg = std::isfinite(lastEnvState.windDirectionDeg) ? lastEnvState.windDirectionDeg : 0.0;
                    envSnap.humidity = std::isfinite(lastEnvState.humidity) ? lastEnvState.humidity : 0.4;
                    envSnap.cloudCover = std::isfinite(lastEnvState.cloudCover) ? lastEnvState.cloudCover : clouds.weather().cover;
                    envSnap.cloudBaseM = std::isfinite(lastEnvState.cloudBaseM) ? lastEnvState.cloudBaseM : clouds.weather().baseM;
                    envSnap.precipitation = std::isfinite(lastEnvState.precipitation) ? lastEnvState.precipitation : 0.0;
                } else {
                    envSnap.cloudCover = clouds.weather().cover;
                    envSnap.cloudBaseM = clouds.weather().baseM;
                    envSnap.windSpeedMs = clouds.weather().windMs;
                    envSnap.windFromDeg = clouds.weather().windFromDeg;
                }
                envSnap.seaState = controls->seaState.load(std::memory_order_relaxed);
                envSnap.solarLocalHours = controls->activeSolarLocalHours.load(std::memory_order_relaxed);
                envSnap.sunElevationDeg = controls->activeSunElevationDeg.load(std::memory_order_relaxed);
                if (target && activeCarrierFollowName.empty()) {
                    envSnap.hasFocusedAircraft = true;
                    envSnap.focusedCallsign = followName;
                    envSnap.aircraftAltMslM = target->altitudeMslM;
                    envSnap.clearanceAglM = std::max(0.0, target->altitudeAglM);
                    envSnap.terrainElevMslM = target->altitudeMslM - target->altitudeAglM;
                    envSnap.verticalSpeedMs = -target->velocityNedMs[2];
                    envSnap.onGround = target->onGround;
                    envSnap.tawsWarning = !target->onGround && !target->crashed &&
                                          ((envSnap.clearanceAglM < 120.0 && envSnap.verticalSpeedMs < -6.0) ||
                                           (envSnap.clearanceAglM < 300.0 && envSnap.verticalSpeedMs < -25.0));
                }
                scenarioHub->setEnvironmentTelemetry(std::move(envSnap));
            }

            if (controls->plan2DockMode.load(std::memory_order_relaxed) || !scenarioHub->isOpen()) {
                scenarioHub->setLiveTelemetry(
                    frame.hasBatch ? frame.displaySimTime : 0.0,
                    viewer.fps(),
                    !activeCarrierFollowName.empty() ? activeCarrierFollowName : followName,
                    isReplay,
                    isReplay ? activeExecCtx.childRunId : std::string(),
                    activeExecCtx.hasSeed ? activeExecCtx.seed : 0u,
                    activeExecCtx.isRecordingDerived);
            }
        }
        controls->fps.store(viewer.fps(), std::memory_order_relaxed);
        controls->frameMs.store(viewer.frameSeconds() * 1e3, std::memory_order_relaxed);

        // Update real-time simulation-layer compute latency & stutter telemetry shown next to FPS.
        {
            const bool uiPaused = controls->paused.load(std::memory_order_relaxed);
            if (uiPaused != prevSimHealthPaused) {
                prevSimHealthPaused = uiPaused;
                simRtfAnchorWallS = -1.0;
                simRtfValid = false;
            }
            const double speedMul = static_cast<double>(controls->replaySpeed.load(std::memory_order_relaxed));
            const double expectedRtf = std::clamp(speedMul > 0.0 ? speedMul : 1.0, 0.1, 1.0);
            if (isReplay) {
                controls->simHealthState.store(5, std::memory_order_relaxed);
                controls->simStepAvgMs.store(0.0, std::memory_order_relaxed);
                controls->simStepPeakMs.store(0.0, std::memory_order_relaxed);
                controls->simStepBudgetMs.store(0.0, std::memory_order_relaxed);
                controls->simRtf.store(uiPaused ? 0.0 : speedMul,
                                       std::memory_order_relaxed);
                controls->simAgeSeconds.store(0.0, std::memory_order_relaxed);
            } else if (const ipc::WorldMirror* lm = session->liveMirror(); lm && lm->valid()) {
                const bool pubAlive = lm->publisherAlive();
                const double ageS = std::clamp(lm->ageSeconds(), 0.0, 999.0);
                const double avgMs = static_cast<double>(lm->simStepAvgUs()) * 1e-3;
                const double peakMs = static_cast<double>(lm->simStepPeakUs()) * 1e-3;
                double budgetMs = static_cast<double>(lm->simStepBudgetUs()) * 1e-3;
                if (budgetMs <= 0.0 && lm->dt() > 0.0) {
                    budgetMs = lm->dt() * static_cast<double>(std::max(1, lm->frameSkip())) * 1e3;
                }
                if (frame.hasBatch && pubAlive && !uiPaused) {
                    if (simRtfAnchorWallS < 0.0) {
                        simRtfAnchorWallS = wallSeconds;
                        simRtfAnchorSimS = frame.simTime;
                    } else if (wallSeconds - simRtfAnchorWallS >= 0.45) {
                        const double dWall = wallSeconds - simRtfAnchorWallS;
                        const double dSim = frame.simTime - simRtfAnchorSimS;
                        if (dSim >= 0.0 && dSim < 60.0) {
                            const double instRtf = dSim / dWall;
                            simRtfSmoothed = simRtfValid ? (0.55 * simRtfSmoothed + 0.45 * instRtf) : instRtf;
                            simRtfValid = true;
                        }
                        simRtfAnchorWallS = wallSeconds;
                        simRtfAnchorSimS = frame.simTime;
                    }
                }
                int health = 0;
                if (!pubAlive || !frame.hasBatch) {
                    health = 0;
                } else if (uiPaused) {
                    health = 6; // Paused by user
                } else if (ageS >= 0.90) {
                    health = 4; // Stalled
                } else {
                    const double loadRatio = (budgetMs > 0.1 && avgMs > 0.0) ? (avgMs / budgetMs) : 0.0;
                    const double peakRatio = (budgetMs > 0.1 && peakMs > 0.0) ? (peakMs / budgetMs) : 0.0;
                    const bool rtfSevere = simRtfValid && (simRtfSmoothed < expectedRtf * 0.72);
                    const bool rtfMild = simRtfValid && (simRtfSmoothed < expectedRtf * 0.92);
                    if (loadRatio >= 1.05 || peakRatio >= 3.0 || rtfSevere || ageS >= 0.45) {
                        health = 3; // Lagging / Stuttering
                    } else if (loadRatio >= 0.75 || peakRatio >= 1.8 || rtfMild || ageS >= 0.25) {
                        health = 2; // Elevated / Mild stutter
                    } else {
                        health = 1; // Smooth
                    }
                }
                controls->simHealthState.store(health, std::memory_order_relaxed);
                controls->simStepAvgMs.store(avgMs, std::memory_order_relaxed);
                controls->simStepPeakMs.store(peakMs, std::memory_order_relaxed);
                controls->simStepBudgetMs.store(budgetMs, std::memory_order_relaxed);
                controls->simRtf.store(simRtfValid ? simRtfSmoothed : 0.0, std::memory_order_relaxed);
                controls->simAgeSeconds.store(ageS, std::memory_order_relaxed);
            } else if (isDemo && frame.hasBatch) {
                if (!uiPaused) {
                    if (simRtfAnchorWallS < 0.0) {
                        simRtfAnchorWallS = wallSeconds;
                        simRtfAnchorSimS = frame.simTime;
                    } else if (wallSeconds - simRtfAnchorWallS >= 0.45) {
                        const double dWall = wallSeconds - simRtfAnchorWallS;
                        const double dSim = frame.simTime - simRtfAnchorSimS;
                        if (dSim >= 0.0 && dSim < 60.0) {
                            const double instRtf = dSim / dWall;
                            simRtfSmoothed = simRtfValid ? (0.55 * simRtfSmoothed + 0.45 * instRtf) : instRtf;
                            simRtfValid = true;
                        }
                        simRtfAnchorWallS = wallSeconds;
                        simRtfAnchorSimS = frame.simTime;
                    }
                }
                int health = uiPaused ? 6 : 1;
                if (!uiPaused && simRtfValid) {
                    if (simRtfSmoothed < expectedRtf * 0.72) health = 3;
                    else if (simRtfSmoothed < expectedRtf * 0.92) health = 2;
                }
                controls->simHealthState.store(health, std::memory_order_relaxed);
                controls->simStepAvgMs.store(0.0, std::memory_order_relaxed);
                controls->simStepPeakMs.store(0.0, std::memory_order_relaxed);
                controls->simStepBudgetMs.store(0.0, std::memory_order_relaxed);
                controls->simRtf.store(simRtfValid ? simRtfSmoothed : 0.0, std::memory_order_relaxed);
                controls->simAgeSeconds.store(0.0, std::memory_order_relaxed);
            } else {
                controls->simHealthState.store(0, std::memory_order_relaxed);
                controls->simStepAvgMs.store(0.0, std::memory_order_relaxed);
                controls->simStepPeakMs.store(0.0, std::memory_order_relaxed);
                controls->simStepBudgetMs.store(0.0, std::memory_order_relaxed);
                controls->simRtf.store(0.0, std::memory_order_relaxed);
                controls->simAgeSeconds.store(0.0, std::memory_order_relaxed);
            }
        }

        // Feed lightweight frame-time & stutter sample + periodic context into DiagnosticUploader & Update/Diag UI.
        {
            const std::size_t liveEntCount = frame.hasBatch
                ? static_cast<std::size_t>(std::count(alive.begin(), alive.end(), true))
                : 0u;
            const std::string focusLbl = !activeCarrierFollowName.empty()
                ? activeCarrierFollowName
                : ((selected >= 0 && static_cast<std::size_t>(selected) < meta.size()) ? meta[static_cast<std::size_t>(selected)].name : std::string());
            const double camDistNow = camera ? camera->distance() : 0.0;
            const double simNow = frame.hasBatch ? frame.displaySimTime : 0.0;
            const auto& vt = viewer.timing();
            if (skipNextDiagStutterSample) {
                skipNextDiagStutterSample = false;
            } else {
                diagUploader.recordFrameSample(wallSeconds, simNow, viewer.frameSeconds() * 1e3, viewer.fps(),
                                               liveEntCount, frameCarriers.size(), camDistNow,
                                               currentOpenScenarioId(), focusLbl,
                                               vt.advance * 1e3, vt.update * 1e3, vt.record * 1e3, vt.present * 1e3);
            }
            if (wallSeconds - lastDiagCtxSyncWallS >= 0.6) {
                lastDiagCtxSyncWallS = wallSeconds;
                syncDiagRuntimeContext(simNow, liveEntCount, frameCarriers.size(), focusLbl, camDistNow);
            }
            if (wallSeconds - lastSysUiSyncWallS >= 0.12) {
                lastSysUiSyncWallS = wallSeconds;
                const auto uSnap = hotUpdater.snapshot();
                ui::UpdateUiState uUi{};
                uUi.state = static_cast<int>(uSnap.state);
                uUi.localVersion = uSnap.localVersion;
                uUi.localReleaseId = uSnap.localReleaseId;
                uUi.localGitCommit = uSnap.localGitCommit;
                uUi.isStandaloneInstall = uSnap.isStandaloneInstall;
                uUi.remoteVersion = uSnap.remoteVersion;
                uUi.remoteReleaseId = uSnap.remoteReleaseId;
                uUi.remotePublishedAtUtc = uSnap.remotePublishedAtUtc;
                uUi.remoteNotes = uSnap.remoteNotes;
                uUi.usingHotpatch = uSnap.usingHotpatch;
                uUi.usingFileSync = uSnap.usingFileSync;
                uUi.deltaFileCount = uSnap.deltaFileCount;
                uUi.packageBytes = uSnap.packageBytes;
                uUi.downloadedBytes = uSnap.downloadedBytes;
                uUi.totalBytes = uSnap.totalBytes;
                uUi.speedBytesPerSec = uSnap.speedBytesPerSec;
                uUi.manifestUrl = uSnap.manifestUrl;
                uUi.statusMessage = uSnap.statusMessage;
                uUi.errorMessage = uSnap.errorMessage;
                uUi.justUpdatedBanner = uSnap.justUpdatedBanner;
                scenarioHub->setUpdateUiState(std::move(uUi));

                const auto dSnap = diagUploader.snapshot();
                ui::DiagnosticUiState dUi{};
                dUi.uploading = dSnap.uploading;
                dUi.autoUploadEnabled = dSnap.autoUploadEnabled;
                dUi.lastUploadOk = dSnap.lastUploadOk;
                dUi.lastBundleId = dSnap.lastBundleId;
                dUi.lastStatusMessage = dSnap.lastStatusMessage;
                dUi.lastErrorMessage = dSnap.lastErrorMessage;
                dUi.lastLocalArchivePath = dSnap.lastLocalArchivePath;
                dUi.autoUploadCount = dSnap.autoUploadCount;
                dUi.fpsNow = dSnap.fpsNow;
                dUi.fpsP50 = dSnap.fpsP50;
                dUi.fpsP1 = dSnap.fpsP1;
                dUi.frameMsP99 = dSnap.frameMsP99;
                dUi.frameMsMax = dSnap.frameMsMax;
                dUi.hitchCount100ms = dSnap.hitchCount100ms;
                dUi.hitchCount250ms = dSnap.hitchCount250ms;
                dUi.rssMb = dSnap.rssMb;
                scenarioHub->setDiagnosticUiState(std::move(dUi));

                const auto mSnap = offlineMaps.snapshot();
                ui::OfflineMapsUiState mUi{};
                mUi.state = static_cast<int>(mSnap.state);
                mUi.mapsDir = mSnap.mapsDir;
                mUi.freeDiskBytes = mSnap.freeDiskBytes;
                mUi.hasRemotePack = mSnap.hasRemotePack;
                mUi.remoteUrl = mSnap.remoteUrl;
                mUi.remoteSha256 = mSnap.remoteSha256;
                mUi.remoteBytes = mSnap.remoteBytes;
                mUi.remoteFileCount = mSnap.remoteFileCount;
                mUi.remoteUpdatedAtUtc = mSnap.remoteUpdatedAtUtc;
                mUi.installedLocally = mSnap.installedLocally;
                mUi.installedMarkerMatch = mSnap.installedMarkerMatch;
                mUi.installedAtUtc = mSnap.installedAtUtc;
                mUi.installedFileCount = mSnap.installedFileCount;
                mUi.downloadedBytes = mSnap.downloadedBytes;
                mUi.totalBytes = mSnap.totalBytes;
                mUi.speedBytesPerSec = mSnap.speedBytesPerSec;
                mUi.verifiedBytes = mSnap.verifiedBytes;
                mUi.extractedFiles = mSnap.extractedFiles;
                mUi.totalFiles = mSnap.totalFiles;
                mUi.statusMessage = mSnap.statusMessage;
                mUi.errorMessage = mSnap.errorMessage;
                scenarioHub->setOfflineMapsUiState(std::move(mUi));
            }
        }

        // Update 3-D Scene Initialization Loading Curtain readiness gates & smooth fade-out.
        if (sceneLoaderCurtain.active || sceneLoaderCurtain.fadingOut) {
            const double elapsedLoadS = std::max(0.0, wallSeconds - sceneLoaderCurtain.startWallS);
            const bool cloudsOk = !cloudsPrepPending;
            const bool runnerOk = sceneLoaderCurtain.isReplay
                ? frame.hasBatch
                : (liveRunner.isRunning() && (frame.hasBatch || runnerReportsEmptyGlobe));

            int aliveCnt = 0;
            int validPoseCnt = 0;
            if (frame.hasBatch) {
                for (std::size_t i = 0; i < slots && i < alive.size(); ++i) {
                    if (!alive[i]) continue;
                    ++aliveCnt;
                    if (i < frame.drawnStates.size() && app::isValidEcefPosition(frame.drawnStates[i].positionEcef)) {
                        ++validPoseCnt;
                    }
                }
            }
            const bool entitiesOk = (sceneLoaderCurtain.expectEmptyEarth || runnerReportsEmptyGlobe)
                ? (frame.hasBatch || runnerReportsEmptyGlobe)
                : (frame.hasBatch && !frame.tableChanged &&
                   ((aliveCnt > 0 && validPoseCnt == aliveCnt) || !frameCarriers.empty()));
            const bool cameraOk = !pendingRealisticHeroFrame && !pendingRestartCameraRestore && !pendingChapterCamera.active;
            const bool runnerFailedEarly = !sceneLoaderCurtain.isReplay && !liveRunner.isRunning() && elapsedLoadS > 0.6;
            const bool timeoutFallback = (elapsedLoadS >= 12.0) || runnerFailedEarly;

            ui::SceneLoadingState st{};
            st.isRestart = sceneLoaderCurtain.isRestart;
            st.isReplay = sceneLoaderCurtain.isReplay;
            st.cloudsReady = cloudsOk;
            st.runnerReady = runnerOk;
            st.entitiesReady = entitiesOk;
            st.cameraReady = cameraOk;
            st.entityCount = aliveCnt;
            st.elapsedSeconds = elapsedLoadS;
            st.scenarioId = sceneLoaderCurtain.scenarioId;
            st.scenarioTitle = sceneLoaderCurtain.scenarioTitle;

            if (sceneLoaderCurtain.active) {
                const bool minSettleOk = (elapsedLoadS >= 0.45);
                if ((cloudsOk && runnerOk && entitiesOk && cameraOk && minSettleOk) || timeoutFallback) {
                    ++sceneLoaderCurtain.stableReadyFrames;
                    if (sceneLoaderCurtain.stableReadyFrames >= 3 || timeoutFallback) {
                        sceneLoaderCurtain.active = false;
                        sceneLoaderCurtain.fadingOut = true;
                        sceneLoaderCurtain.fadeStartWallS = wallSeconds;
                    }
                } else {
                    sceneLoaderCurtain.stableReadyFrames = 0;
                }
                float prog = 0.14f;
                if (runnerOk) prog += 0.28f;
                if (cloudsOk) prog += 0.24f;
                if (entitiesOk) prog += 0.22f;
                if (cameraOk) prog += 0.12f;
                prog = std::max(prog, static_cast<float>(std::min(0.86, 0.14 + elapsedLoadS * 0.18)));
                st.active = sceneLoaderCurtain.active;
                st.fadingOut = sceneLoaderCurtain.fadingOut;
                st.alpha = 1.0f;
                st.progress01 = sceneLoaderCurtain.fadingOut ? 1.0f : std::clamp(prog, 0.14f, 0.96f);
                if (!runnerOk) {
                    st.phaseText = sceneLoaderCurtain.isReplay ? "正在读取回放帧数据..." : "正在启动物理推演引擎并建立 IPC...";
                } else if (!cloudsOk) {
                    st.phaseText = "正在编译全球海洋与体积云管线...";
                } else if (!entitiesOk) {
                    st.phaseText = "正在初始化场景载具、气动与 3-D 模型...";
                } else if (!cameraOk) {
                    st.phaseText = sceneLoaderCurtain.isRestart ? "正在恢复上次视角与相机位置..." : "正在校准初始视角与场景光照...";
                } else {
                    st.phaseText = "场景已准备就绪";
                }
            } else if (sceneLoaderCurtain.fadingOut) {
                constexpr double kCurtainFadeS = 0.30;
                const double ft = std::clamp((wallSeconds - sceneLoaderCurtain.fadeStartWallS) / kCurtainFadeS, 0.0, 1.0);
                const float eased = static_cast<float>(1.0 - std::pow(1.0 - ft, 3.0));
                st.active = false;
                st.fadingOut = (ft < 1.0);
                st.alpha = std::clamp(1.0f - eased, 0.0f, 1.0f);
                st.progress01 = 1.0f;
                st.phaseText = "场景已准备就绪";
                if (ft >= 1.0) {
                    sceneLoaderCurtain.fadingOut = false;
                    st.alpha = 0.0f;
                }
            }
            scenarioHub->setSceneLoadingState(std::move(st));
        }

        // 10. Telemetry, Present & Scripted Captures
        telemetry.maybePrintVehicleTrace(frame);
        const std::size_t perfWritePool = wantGpuTimer ? gpuTimer.currentPool() : 0;
        telemetry.recordPreFrame(frame, selected, target, visuals, vapour, *camera, viewer, *ellipsoid, sunDir, perfWritePool);

        if (!viewer.frame()) break;
        if (showStartupSplash && !splashMarkedReady) {
            splashMarkedReady = true;
            LOG_INFO("boot") << "first viewer frame presented at +" << bootMs() << " ms; marking splash ready";
            startupSplash.markViewerReady();
        }

        if (controls->windowMinimizeRequested.exchange(false, std::memory_order_relaxed)) {
            viewer.minimizeWindow();
        }
        if (controls->windowToggleModeRequested.exchange(false, std::memory_order_relaxed)) {
            viewer.toggleWindowedFullscreen();
            controls->windowIsFullscreen.store(viewer.isFullscreen(), std::memory_order_relaxed);
        }

        if (telemetry.recordPostFrame(frame, selected, wallSeconds, viewer, gpuTimer, perfWritePool, isDemo)) {
            break;
        }

        if (!opt.screenshot.empty() && opt.screenshotZoom != 1.0 && wallSeconds >= opt.screenshotAfter - 1.0) {
            camera->zoom(std::pow(opt.screenshotZoom, viewer.frameSeconds()));
        }
        if (!opt.screenshot.empty() && opt.screenshotOrbit != 0.0 && wallSeconds >= opt.screenshotAfter - 1.0) {
            camera->turn(opt.screenshotOrbit * viewer.frameSeconds() * 3.141592653589793 / 180.0);
        }
        if (strikeCapture && frame.hasBatch) {
            try {
                if (const auto index = strikeCapture->dueCapture(frame.simTime)) {
                    const std::filesystem::path path(opt.screenshot);
                    const auto output = (path.parent_path() / (path.stem().string() +
                        (*index == 0 ? "_launch_plus_1s" : "_hit_plus_0.3s") + path.extension().string())).string();
                    if (!viewer.screenshot(output)) throw std::runtime_error("could not save native strike capture: " + output);
                    strikeCapture->acknowledge(*index, frame.simTime);
                    std::printf("strike capture index=%u time=%.9f slot=%d file=%s\n", *index, frame.simTime, selected, output.c_str());
                    std::fflush(stdout);
                }
                if (strikeCapture->completed(frame.simTime)) {
                    std::printf("strike complete time=%.9f; two captures; native hit observed\n", frame.simTime);
                    std::fflush(stdout);
                    break;
                }
            } catch (const std::exception& error) {
                LOG_ERROR("strike") << error.what();
                screenshotFailed = true;
                break;
            }
        }
        if (!strikeCapture && !opt.screenshot.empty() &&
            (shotsOnReplay ? frame.displaySimTime >= opt.screenshotAfter + shots * opt.screenshotEvery - 1e-9
                           : wallSeconds >= opt.screenshotAfter + shots * opt.screenshotEvery)) {
            if (opt.screenshotFrames == 1) {
                screenshotFailed = !viewer.screenshot(opt.screenshot);
                if (screenshotFailed) LOG_ERROR("viewer") << "could not save screenshot: " << opt.screenshot;
                break;
            }
            const std::filesystem::path path(opt.screenshot);
            char number[16];
            std::snprintf(number, sizeof number, "_%03d", shots);
            const auto output = (path.parent_path() / (path.stem().string() + number + path.extension().string())).string();
            if (!viewer.screenshot(output)) {
                screenshotFailed = true;
                LOG_ERROR("viewer") << "could not save screenshot: " << output;
                break;
            }
            if (++shots >= opt.screenshotFrames) break;
        }

        if (persistPrefs) {
            ui::ViewerPrefs curPrefs = ui::captureViewerPrefs(*controls, savedPrefs.solarLocalHours);
            curPrefs.rightDockLayout = scenarioHub->rightDockLayout();
            curPrefs.externalEditorPath = scenarioHub->externalEditorPath();
            curPrefs.externalEditorArgs = scenarioHub->externalEditorArgs();
            if (curPrefs != lastObservedPrefs) {
                lastObservedPrefs = curPrefs;
                savedPrefs = curPrefs;
                prefsDirty = true;
                prefsDirtyWallS = wallSeconds;
            }
            if (prefsDirty && (wallSeconds - prefsDirtyWallS >= 0.35)) {
                if (ui::saveViewerPrefs(prefsPath, savedPrefs)) prefsDirty = false;
            }
        }
    }

    if (persistPrefs && prefsDirty) (void)ui::saveViewerPrefs(prefsPath, savedPrefs);

    if (strikeCapture && (!hadAnyBatch || !strikeCapture->completed(lastBatchSimTime))) {
        LOG_ERROR("strike") << "native strike ended before complete acceptance";
        screenshotFailed = true;
    }

    if (cloudsPrepFuture.valid()) {
        try {
            cloudsPrepFuture.wait();
        } catch (...) {}
    }

    mcpServer.stop();
    liveRunner.stop(900);
    session->stop();
    scenarioLoader.stop();
    viewer.quiesce();
    telemetry.close();
    diagUploader.shutdown();
    std::fflush(nullptr);
    if (applyHotUpdateOnExit) {
#ifdef _WIN32
        std::string updErr;
        if (!hotUpdater.launchApplyScript(static_cast<std::uint32_t>(GetCurrentProcessId()), true, &updErr)) {
            LOG_ERROR("updater") << "failed to launch hot-update applier: " << updErr;
        }
#endif
    }
    std::_Exit(screenshotFailed ? 1 : 0);
}
