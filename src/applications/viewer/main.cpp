// flightsim-viewer.exe - the prebuilt visualisation application (design 9.1,
// 9.7, 9.10).
//
// Default ("mirror") mode: discover a training application's world through
// shared memory, attach, and mirror its vehicles: creations, resets, state,
// control level and environment. The training process never knows the
// viewer exists. `--demo` flies the built-in scenario instead (development,
// screenshots): its simulation is the demo publisher's (flightsim-demo,
// applications/demo; ARCH-08), a process of its own the viewer launches and
// attaches to read-only, driving its simulation thread - pause, step, time
// factor - through the demo control block. The viewer only draws its snapshots.

#include "applications/viewer/DemoLink.h"
#include "applications/viewer/StrikeCapture.h"

#include <fstream>
#include <map>
#include <optional>
#include <cstdlib>
#include "foundation/core/Log.h"
#include "foundation/core/Rng.h"
#include "foundation/core/Units.h"
#include "foundation/io/AssetResolver.h"
#include "foundation/io/AircraftFile.h"
#include "foundation/io/TerrainTiles.h"
#include "fsim/MissionSystems.h"
#include "foundation/transport/DebrisSegmentV1.h"
#include "foundation/transport/CombatVfxSegmentV1.h"
#include "foundation/transport/TacticalOverlaySegmentV1.h"
#include "foundation/transport/Recording.h"
#include "foundation/transport/WeaponDiagnosticsV1.h"
#include "foundation/transport/WeaponDiagnosticCaptureBindingV1.h"
#include "foundation/transport/WorldMirror.h"
#include "foundation/transport/WorldRegistry.h"
#include "foundation/core/Json.h"
#include "foundation/platform/Clock.h"
#include "foundation/platform/Paths.h"
#include "foundation/platform/CrashHandler.h"
#include "foundation/platform/Threads.h"
#include "visualization/render/GpuTimer.h"
#include "visualization/render/Viewer.h"
#include "visualization/scene/Atmosphere.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/KeyHandler.h"
#include "visualization/ui/CameraPreview.h"
#include "visualization/ui/MissionGui.h"
#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/TacticalOverlays.h"
#include "visualization/ui/ViewerControls.h"
#include "visualization/ui/ViewerPrefs.h"
#include "visualization/ui/WeaponDiagnosticsGui.h"
#include "visualization/vfx/effects/Airflow.h"
#include "visualization/vfx/effects/WingVapour.h"
#include "visualization/vfx/effects/FlowVolumes.h"
#include "visualization/scene/CameraController.h"
#include "visualization/scene/Clouds.h"
#include "visualization/scene/Earth.h"
#include "visualization/scene/Interpolator.h"
#include "visualization/scene/Sky.h"
#include "visualization/scene/SkyDome.h"
#include "visualization/scene/Terrain.h"
#include "visualization/scene/WeaponFollowPolicy.h"
#include "visualization/vfx/effects/DebrisVisuals.h"
#include "visualization/vfx/effects/GpuParticles.h"
#include "visualization/vfx/effects/TacticalVolumes.h"
#include "visualization/vfx/effects/Trails.h"
#include "visualization/scene/VehicleVisuals.h"

#include <vsgImGui/RenderImGui.h>
#include <vsgImGui/imgui.h>
#include <vsgImGui/SendEventsToImGui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

using namespace fsim;

namespace {
/// A vehicle's state as its picture is hung: its position its model's origin (ipc::originEcef), not its CG's - the
/// point its model, its stations and its parts are measured from, which the simulation keeps still in its airframe
/// while its CG moves with its fuel and its stores. Its other values (its latitude, its height: what the panels show)
/// are its state's own.
sim::VehicleState drawnState(const sim::VehicleState& state, const double* derived) {
    sim::VehicleState drawn = state;
    ipc::originEcef(state, derived, drawn.positionEcef);
    return drawn;
}

// The additive panel appears when native weapon data exist. Legacy/noncombat
// worlds without this optional sidecar retain their original presentation.
class WeaponDiagnosticsLayerV1 : public vsg::Inherit<vsg::Command, WeaponDiagnosticsLayerV1> {
public:
    explicit WeaponDiagnosticsLayerV1(vsg::ref_ptr<ui::WeaponDiagnosticsGui> gui) : gui_(std::move(gui)) {}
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
    std::string worldName;       // --world: attach to this world (default: the newest)
    std::string replayPath;      // --replay: play a recording instead of a live world
    std::string weaponDiagnosticsReplayPath; // optional exact-capture .wdiag override
    unsigned capacity = 256;     // slots to prepare before a world is attached

    // Demo scenario
    std::string aircraft = "c172x";
    std::filesystem::path jsbsimRoot;
    std::vector<std::string> assetDirs; // --assets, highest priority first
    unsigned vehicles = 8;
    unsigned workers = 0;
    double dt = 1.0 / 120.0;
    int frameSkip = 2; // 60 Hz agent rate for smooth motion
    std::uint64_t seed = 1;
    double throttle = 0.65;
    double speedMs = 0.0; // 0: from the aircraft's wing loading
    double timeFactor = 1.0;
    double latitudeDeg = 37.6188, longitudeDeg = -122.375, altitudeM = 1500.0, spreadDeg = 0.03;
    bool onGround = false;

    // Scene
    world::EarthSettings earth;
    unsigned terrainZoom = 15; ///< the raster drawn close up (earth.elevationMaxLevel)
    /// Where map assets live. Empty = the local map set beside the program (platform::mapsDir()).
    std::filesystem::path tileCache;
    /// Draw only what is already in tileCache and never fetch a tile (the
    /// default; --online, or map.offline false, lets it download).
    bool offline = true;
    std::string clouds = "scattered"; ///< cloud rendering is always active
    double seaWindMs = -1.0;      ///< --sea-wind: the wind the sea is made for, whatever the weather says (< 0: the weather's)
    bool zoomToCursor = true; ///< wheel zooms towards the pointer rather than straight in
    double sunUtcHours = -1.0;
    double sunLocalHours = 13.5; ///< --sun-local <0..24|real> (default 13:30 afternoon daylight)
    std::string modelPath;
    std::string modelForward, modelUp;
    double modelScaleOverride = 0.0;

    render::ViewerSettings window;
    int cameraMode = 1; // orbit
    bool cameraModeSet = false;
    std::uint32_t tacticalOverlayMask = 0u; ///< --overlays (default 0 = OFF, 0.0 ms)
    bool tacticalOverlayMaskSet = false;
    bool clearCloudsAboveEntities = false;  ///< --clear-clouds-above-entities (smooth feathered cloud clearance above active entities)
    bool clearCloudsSet = false;
    int workspacePreset = static_cast<int>(ui::WorkspacePreset::AirRadar); ///< --workspace
    bool workspacePresetSet = false;
    float panelScale = 1.0f; ///< --panel-scale <0.75..1.35>
    bool panelScaleSet = false;
    bool sunLocalSet = false;
    std::filesystem::path prefsPath; ///< --prefs <file> (auto-persisted user UI preferences)
    bool noPrefs = false;            ///< --no-prefs (disable loading/saving persisted user preferences)
    std::string view;   // --view lat,lon,alt_m,distance_m[,azimuth_deg,elevation_deg]: start detached, looking at that point
    double chaseDistance = 40.0;
    bool chaseDistanceSet = false; // --chase-distance given: start there, even attached to a world
    double chaseAzimuth = 180.0, chaseElevation = 14.0;
    int follow = 0; // --follow <slot>: the vehicle the camera starts on (tab moves on from it)
    bool chaseElevationSet = false; // --chase-elevation given: keep it, even attached to a world
    bool probe = false;
    double stats = 0.0;   // --stats <seconds>: print per-second frame statistics, exit after this long
    double statsBudgetMs = 6.875; ///< --stats-budget: a frame over this is counted (a 160 Hz refresh and a tenth)
    std::string perfTrace;        ///< --perf-trace <file.csv>: per-frame camera/target/FPS/GPU-pass trace (also FSIM_VIEWER_PERF_TRACE)
    std::string screenshot;      // --screenshot <file.png>: save the frame after --screenshot-after seconds, then exit
    std::string strikeEvidence;  // --strike-capture: two event-relative captures during one complete live encounter
    double screenshotAfter = 3.0;
    int screenshotFrames = 1;    // --screenshot-frames <n>: n frames, <file>_000.png on, --screenshot-every <s> apart
    double screenshotEvery = 0.1;
    bool screenshotReplayClock = false; // --screenshot-clock replay: --screenshot-after/-every in the replay's time, each frame drawn at its time
    double screenshotZoom = 1.0; // --screenshot-zoom <x>: the camera's distance times x a second from a second before the first frame
    double screenshotOrbit = 0.0; // --screenshot-orbit <deg/s>: the camera turned round what it looks at, as a drag turns it
    int trace = -1;
    bool interpolate = true;
    bool help = false;
    bool helpAll = false; ///< --help-all: the diagnostic and scripting options too
};

/// What someone running the viewer needs, which is not the same as what it
/// can do. Forty options in one list is not a interface, it is an inventory;
/// the rest are for scripting and for working on the viewer, and --help-all
/// still prints them.
void usage(const char* prog) {
    std::printf(
        "Usage: %s [options]\n"
        "\n"
        "  --demo                   fly the built-in scenario instead of attaching to a trainer\n"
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
        "      esc quit\n"
        "Mouse: left drag rotates, space + left drag pans (not while locked to a vehicle), wheel zooms towards the pointer\n",
        prog);
}

/// Everything, for scripting and for working on the viewer itself.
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
        "  --no-zoom-to-cursor      the wheel zooms straight in rather than towards the pointer "
        "(osgEarth zoomToMouse is on by default)\n"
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
        "  --chase-distance <m>     start this far from the vehicle (40; attached to a world the view\n"
        "                           starts regional unless this is given)\n"
        "  --chase-azimuth <deg>  --chase-elevation <deg>   where the camera sits (180 = behind, 14 up)\n"
        "  --follow <slot>          start on that vehicle, or go to it when it appears (zero-based recording slot; native scene evidence reports entity slots)\n"
        "  --log-level <lvl>\n"
        "Keys: space pause (demo), . step (demo), tab next vehicle, c camera, -/= zoom, r reset view,\n"
        "      esc quit\n"
        "Mouse: left drag rotates, wheel zooms (6 m .. whole Earth), space + left drag pans - drags the globe in free mode or\n"
        "      while no vehicle exists; locked to a vehicle the camera only rotates; the eye never goes below the terrain\n",
        prog);
}

/// The configuration file: --config <path>, else <exe>/../config/viewer.json.
/// That one relative path is the package layout and the build tree alike -
/// bin/ next to config/ - so there is nothing to keep in step between them.
std::filesystem::path configPath(int argc, char** argv) {
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--config") return argv[i + 1];
    std::error_code ec;
    const auto beside = platform::executableDir() / ".." / "config" / "viewer.json";
    if (std::filesystem::exists(beside, ec)) return std::filesystem::weakly_canonical(beside, ec);
    return {};
}

/// Defaults from the configuration file. Applied before the command line is
/// read, so a flag always wins over the file and the file always wins over the
/// built-in default. Anything absent, misspelt or of the wrong shape leaves
/// the default alone: a viewer that will not start because one line of JSON is
/// wrong is worse than one that starts with the complete default scene.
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
            // Relative to the configuration file, so a package that is moved
            // or copied still finds the tiles it brought with it.
            o.tileCache = p.is_absolute() ? p : std::filesystem::weakly_canonical(file.parent_path() / p, ec);
        }
    }

    o.offline = map.boolean("offline", o.offline);
    o.zoomToCursor = doc.child("camera").boolean("zoomToCursor", o.zoomToCursor);
    o.clouds = doc.string("clouds", o.clouds);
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
            else if (a == "--time-factor") { std::fprintf(stderr,"visualization is fixed at real time; --time-factor is unsupported\n"); return false; }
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
                else if (v == "none") { std::fprintf(stderr,"terrain elevation is mandatory\n"); return false; }
                else o.earth.elevationUrl = v;
            } else if (a == "--terrain-zoom") o.terrainZoom = static_cast<unsigned>(std::stoul(next()));
            else if (a == "--config") next(); // already read, before the command line
            else if (a == "--tile-cache") o.tileCache = next();
            else if (a == "--offline") o.offline = true;
            else if (a == "--online") o.offline = false;
            else if (a == "--no-zoom-to-cursor") o.zoomToCursor = false;
            else if (a == "--no-gui") { std::fprintf(stderr,"complete visualization is mandatory\n"); return false; }
            else if (a == "--no-effects") { std::fprintf(stderr,"all visual effects are mandatory\n"); return false; }
            else if (a == "--clouds") o.clouds = next();
            else if (a == "--clear-clouds-above-entities") { o.clearCloudsAboveEntities = true; o.clearCloudsSet = true; }
            else if (a == "--prefs") o.prefsPath = next();
            else if (a == "--no-prefs") o.noPrefs = true;
            else if (a == "--sea-wind") o.seaWindMs = std::atof(next());
            else if (a == "--no-sun") { std::fprintf(stderr,"sunlight and shadows are mandatory\n"); return false; }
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
            else if (a == "--chase-azimuth") o.chaseAzimuth = std::stod(next());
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
                else o.workspacePreset = static_cast<int>(ui::WorkspacePreset::AirRadar);
                o.workspacePresetSet = true;
            } else if (a == "--panel-scale") {
                o.panelScale = std::clamp(std::stof(next()), 0.75f, 1.35f);
                o.panelScaleSet = true;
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
        std::fprintf(stderr,"Earth and clouds cannot be disabled\n"); return false;
    }
    o.window.fullscreen=true; o.timeFactor=1.0;
    if(o.earth.elevationUrl.empty()) o.earth.elevationUrl=world::kAwsTerrariumUrl;
    return o.vehicles >= 1;
}

/// Environment one-liner for the monitor.
std::string describe(const sim::EnvironmentState& e, double simTime) {
    int day = 0; double hours = 0.0;
    world::utcOf(e.epochUtcSeconds + simTime, day, hours);
    char buf[256];
    std::snprintf(buf, sizeof buf, "UTC day %d %02d:%02d  wind %.0f deg / %.1f m/s  turb %.2f  T0 %.1f K  p0 %.0f hPa  vis %.0f km",
                  day, static_cast<int>(hours), static_cast<int>((hours - std::floor(hours)) * 60.0), e.windDirectionDeg, e.windSpeedMs,
                  e.turbulence, e.temperatureSeaLevelK, e.pressureSeaLevelPa / 100.0, e.visibilityM / 1000.0);
    return buf;
}

} // namespace

int main(int argc, char** argv) {
    platform::installCrashHandler(); // minidump under logs/crash beside the program on a crash
    // GUI subsystem: print to the terminal we were started from, else keep a log file.
    if (!platform::attachParentConsole()) {
        const auto logPath = platform::logsDir() / "viewer.log";
        FILE* f = nullptr;
        if (freopen_s(&f, logPath.string().c_str(), "w", stderr) == 0) freopen_s(&f, logPath.string().c_str(), "a", stdout);
    }
    ViewerOptions opt;
    const auto cfgPath = configPath(argc, argv);
    if (!cfgPath.empty()) {
        if (applyConfig(opt, cfgPath)) LOG_INFO("app") << "settings: " << cfgPath.string();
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
        for (const auto& w : worlds) std::printf("%-32s pid %llu\n", w.name.c_str(), static_cast<unsigned long long>(w.pid));
        return 0;
    }

    std::optional<app::StrikeCapture> strikeCapture;
    bool strikeFailed = false;
    if (!opt.strikeEvidence.empty()) {
        try {
            if (opt.demo || !opt.replayPath.empty() || opt.worldName.empty() || opt.screenshot.empty() || !opt.window.fullscreen)
                throw std::runtime_error("--strike-capture requires --world, --fullscreen and --screenshot, using a live native world");
            std::ifstream input(opt.strikeEvidence, std::ios::binary);
            if (!input) throw std::runtime_error("cannot read native strike evidence: " + opt.strikeEvidence);
            const std::string text{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
            const auto evidence = core::Json::parse(text, opt.strikeEvidence);
            if (evidence.string("name", "") != opt.worldName)
                throw std::runtime_error("native strike evidence belongs to a different world");
            strikeCapture.emplace(evidence);
            const auto& plan = strikeCapture->plan();
            if (plan.carrierSlot >= opt.capacity || plan.weaponSlot >= opt.capacity || plan.targetSlot >= opt.capacity)
                throw std::runtime_error("strike subjects exceed viewer capacity");
            opt.interpolate = false; // Capture and camera use the same authoritative native snapshot and event clock.
            opt.cameraMode = 0;
        } catch (const std::exception& error) {
            LOG_ERROR("strike") << error.what();
            return 2;
        }
    }

    // --- Rendering (window first: the terrain ground provider uses VSG's readers) ---
    render::Viewer viewer;
    opt.window.title = opt.demo ? "flightsim - demo " + opt.aircraft
                      : !opt.replayPath.empty() ? "flightsim - replay " + opt.replayPath
                                                : "flightsim - waiting for a training application";
    if (opt.earth.elevationUrl.empty()) opt.earth.elevationUrl = world::kAwsTerrariumUrl;
    opt.window.headlight = false;
    if (opt.tileCache.empty()) opt.tileCache = platform::mapsDir(); // (the local map set, never %LOCALAPPDATA%)
    opt.window.tileCacheDir = opt.tileCache; // the renderer and the CPU tiles share one cache
    if (opt.offline) {
        if (!std::filesystem::is_directory(opt.tileCache)) {
            LOG_ERROR("app") << "no map set at " << opt.tileCache.string() << ": run fetch-maps.cmd, or give --tile-cache";
            return 1;
        }
        opt.earth.offlineRoot = opt.tileCache; // layer URLs become file paths
        LOG_INFO("app") << "offline: tiles read from " << opt.tileCache.string() << ", nothing is fetched";
    }
    if (!viewer.create(opt.window)) return 1;

    io::AssetResolver assets;
    for (auto it = opt.assetDirs.rbegin(); it != opt.assetDirs.rend(); ++it) assets.addSearchPath(*it);
    auto ellipsoid = vsg::EllipsoidModel::create(); // WGS-84

    // Elevation tiles on the CPU: camera terrain collision in every mode, physics in demo mode.
    // (The same headless io::TerrainTiles the SDK uses; the download cache is shared with the renderer's.)
    std::shared_ptr<io::TerrainTiles> terrain;
    if (!opt.earth.elevationUrl.empty() && opt.earth.elevationEncoding == world::ElevationEncoding::Terrarium) {
        io::TerrainTiles::Options to;
        to.urlTemplate = opt.earth.elevationUrl;
        to.zoom = opt.terrainZoom;
        to.cacheDir = opt.tileCache;
        to.offline = opt.offline;
        terrain = std::make_shared<io::TerrainTiles>(to);
    }

    // --- Demo publisher (only with --demo) ----------------------------------------
    std::unique_ptr<app::DemoLink> runner;
    std::size_t slots = opt.capacity;

    // --- Recording playback (--replay) ------------------------------------------------
    ipc::Recording recording;
    ipc::DebrisReplayV1 debrisReplay;
    ipc::DebrisFrameV1 activeDebrisFrame;
    ipc::CombatVfxReplayV1 combatVfxReplay;
    ipc::CombatVfxFrameV1 activeCombatVfxFrame;
    ipc::TacticalOverlayReplayV1 tacticalReplay;
    ipc::TacticalOverlayFrameV1 activeTacticalFrame;
    ipc::BoundWeaponDiagnosticsReplayV1 weaponDiagnosticsReplay;
    bool weaponDiagnosticsReplayLoaded = false;
    std::unique_ptr<ipc::WeaponDiagnosticFrameV1> weaponDiagnosticsReplayScratch;
    std::optional<double> lastWeaponDiagnosticsReplayTime;
    if (!opt.weaponDiagnosticsReplayPath.empty() && opt.replayPath.empty()) {
        LOG_ERROR("app") << "--weapon-diagnostics-replay requires --replay from the same native capture";
        return 1;
    }
    if (!opt.replayPath.empty()) {
        std::string error;
        const auto companion = opt.weaponDiagnosticsReplayPath.empty() ? opt.replayPath + ".wdiag" : opt.weaponDiagnosticsReplayPath;
        std::error_code companionError;
        if(std::filesystem::is_regular_file(companion,companionError))
            weaponDiagnosticsReplayLoaded=weaponDiagnosticsReplay.open(opt.replayPath,companion,error);
        // Watch before loading flight bytes; a replacement during load must
        // never join old in-memory flight A with newly verified diagnostic B.
        if (!recording.load(opt.replayPath, &error)) {
            LOG_ERROR("app") << error;
            return 1;
        }
        slots = std::max<std::size_t>(1, recording.header().capacity);
        if (std::filesystem::is_regular_file(companion, companionError)) {
            if(weaponDiagnosticsReplayLoaded&&!weaponDiagnosticsReplay.rewind()) {
                weaponDiagnosticsReplayLoaded=false;error=weaponDiagnosticsReplay.errorV1();
            }
            if (weaponDiagnosticsReplayLoaded) {
                weaponDiagnosticsReplayScratch = std::make_unique<ipc::WeaponDiagnosticFrameV1>();
                LOG_INFO("app") << "weapon diagnostic companion '" << companion << "', exact native-time join";
            } else {
                LOG_WARN("app") << "unbound weapon diagnostic companion '" << companion << "'; diagnostics unavailable: "<<error;
            }
        }
        else weaponDiagnosticsReplayLoaded=false;
        if (!opt.weaponDiagnosticsReplayPath.empty() && !weaponDiagnosticsReplayLoaded) {
            LOG_ERROR("app") << "the explicitly requested weapon diagnostic companion could not be validated";
            return 1;
        }
        const auto debrisCompanion = opt.replayPath + ".debris";
        if (std::filesystem::is_regular_file(debrisCompanion, companionError)) {
            std::string debrisError;
            if (debrisReplay.load(debrisCompanion, &debrisError)) {
                LOG_INFO("app") << "debris companion '" << debrisCompanion << "' (" << debrisReplay.frameCount() << " frames)";
            } else {
                LOG_WARN("app") << "could not load debris companion '" << debrisCompanion << "': " << debrisError;
            }
        }
        const auto vfxCompanion = opt.replayPath + ".vfx";
        if (std::filesystem::is_regular_file(vfxCompanion, companionError)) {
            std::string vfxError;
            if (combatVfxReplay.load(vfxCompanion, &vfxError)) {
                LOG_INFO("app") << "combat VFX companion '" << vfxCompanion << "' (" << combatVfxReplay.frameCount() << " frames)";
            } else {
                LOG_WARN("app") << "could not load combat VFX companion '" << vfxCompanion << "': " << vfxError;
            }
        }
        const auto tactCompanion = opt.replayPath + ".tact";
        if (std::filesystem::is_regular_file(tactCompanion, companionError)) {
            std::string tactError;
            if (tacticalReplay.load(tactCompanion, &tactError)) {
                LOG_INFO("app") << "tactical overlay companion '" << tactCompanion << "' (" << tacticalReplay.frameCount() << " frames)";
            } else {
                LOG_WARN("app") << "could not load tactical overlay companion '" << tactCompanion << "': " << tactError;
            }
        }
    }
    const bool replay = !recording.frames().empty();
    std::size_t replayFrame = static_cast<std::size_t>(-1);
    double replayTime = replay ? recording.frames().front().simTime : 0.0;
    if (opt.demo) {
        // The demo's simulation is the demo publisher's (flightsim-demo, beside this program; ARCH-08): launched with
        // the same scenario and the physics' ground the viewer reads - its terrain tiles, zoom, map set and offline
        // rule - and driven through the demo control block.
        const auto number = [](double v) {
            char buf[64];
            std::snprintf(buf, sizeof buf, "%.17g", v);
            return std::string(buf);
        };
        std::vector<std::string> args{"--aircraft", opt.aircraft, "--vehicles", std::to_string(opt.vehicles),
                                      "--workers", std::to_string(opt.workers), "--dt", number(opt.dt),
                                      "--frame-skip", std::to_string(opt.frameSkip), "--seed", std::to_string(opt.seed),
                                      "--throttle", number(opt.throttle), "--speed", number(opt.speedMs),
                                      "--time-factor", number(opt.timeFactor), "--lat", number(opt.latitudeDeg),
                                      "--lon", number(opt.longitudeDeg), "--alt", number(opt.altitudeM),
                                      "--spread", number(opt.spreadDeg),
                                      "--elevation", terrain ? opt.earth.elevationUrl : std::string("none"),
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
        // held at its first state until the scene is ready, as the in-process demo was started only then
        runner = app::DemoLink::launch(program, std::move(args), opt.timeFactor, true, 120.0);
        if (!runner) return 1;
        slots = runner->vehicles();
    }

    // --- Scene -------------------------------------------------------------------
    auto scene = vsg::Group::create();
    // VSG 1.1.16 reserves traversal bit 0 for directional shadow passes.
    // Only solid aircraft/stores cast these shadows. Planet tiles use a
    // different paged LOD in a light camera; including them produces false
    // self-shadow stripes. Sky/volume passes must not write shadow depth.
    const auto addBackdrop = [&](vsg::ref_ptr<vsg::Node> node) {
        auto visible = vsg::Switch::create();
        visible->addChild(vsg::MASK_ALL & ~vsg::Mask(1), node);
        scene->addChild(visible);
    };
    int day = 172; double hours = 12.0;
    world::currentUtc(day, hours);
    if (opt.sunUtcHours >= 0.0) {
        hours = opt.sunUtcHours;
    } else if (opt.sunLocalHours >= 0.0) {
        hours = std::fmod(opt.sunLocalHours - opt.longitudeDeg / 15.0 + 48.0, 24.0);
    }
    vsg::dvec3 sunDir = world::sunDirectionEcef(day, hours);
    world::SkyDome sky(viewer.options(), sunDir);
    addBackdrop(sky.node());
    vsg::ref_ptr<vsg::Node> sunLight;
    { // Sunlight and its shadow maps are mandatory.
        sunLight = world::createSunLight(day, hours);
        scene->addChild(sunLight);
    }
    // the sea's depth and where it is (GEBCO 2026, tools/data/ocean_map, from the local map set): R the depth, G the water's
    // share of the texel; without it the imagery's own sea
    vsg::ref_ptr<vsg::Data> seaMap;
    {
        const auto path = opt.tileCache / "ocean" / "gebco-ocean-2arcmin.png";
        std::vector<std::uint8_t> pixels;
        std::uint32_t w = 0, h = 0;
        if (io::readRgbaPng(path, pixels, w, h)) {
            auto map = vsg::ubvec2Array2D::create(w, h, vsg::Data::Properties{VK_FORMAT_R8G8_UNORM});
            auto* texels = map->data();
            for (std::size_t i = 0, n = std::size_t{w} * h; i < n; ++i) texels[i] = vsg::ubvec2(pixels[i * 4], pixels[i * 4 + 3]);
            seaMap = map;
            // (its floor drawn below sea level - below a storm's troughs - so the land at the shore hides it however low
            // it lies, and the sea floor never does)
            world::setSeaFloorDepth(-25.0f);
            LOG_INFO("app") << "the sea: " << path.string() << " (" << w << " x " << h << ")";
        } else {
            LOG_ERROR("app") << "required sea map missing or invalid: " << path.string()
                             << " (tools/data/ocean_map/make_ocean_map.py)";
            return 1;
        }
    }
    std::unique_ptr<world::Atmosphere> atmosphere;
    if (auto earth = world::createEarth(opt.earth, viewer.options(), ellipsoid)) {
        addBackdrop(earth);
        if (auto caps = world::createPolarCaps(ellipsoid, viewer.options())) addBackdrop(caps); // Mercator tiles end at 85 deg
        // (added after the clouds' shade and the sea, so the air is blended over the globe rather than hidden by it)
        atmosphere = std::make_unique<world::Atmosphere>(viewer.options(), ellipsoid, sunDir);
    }
    if (!atmosphere) {
        LOG_ERROR("app") << "required Earth/atmosphere renderer could not be created";
        return 1;
    }
    // the cloud behind the vehicles (and its shadow on the ground) after the ground and the air, and before the
    // vehicles; the cloud in front of them just after them
    // takram's clouds (assets/clouds), and the Earth's cloud cover farther off (NASA's Blue Marble, tools/data/cloud_map,
    // from the local map set)
    vsg::ref_ptr<vsg::Data> earthClouds;
    {
        const auto path = opt.tileCache / "clouds" / "earth-clouds-8192.png";
        std::vector<std::uint8_t> pixels;
        std::uint32_t w = 0, h = 0;
        if (io::readGreyPng(path, pixels, w, h)) {
            auto map = vsg::ubyteArray2D::create(w, h, vsg::Data::Properties{VK_FORMAT_R8_UNORM});
            std::copy(pixels.begin(), pixels.end(), map->data());
            earthClouds = map;
            LOG_INFO("app") << "the Earth's clouds: " << path.string() << " (" << w << " x " << h << ")";
        } else {
            LOG_ERROR("app") << "required Earth cloud map missing or invalid: " << path.string()
                             << " (tools/data/cloud_map/make_cloud_map.py)";
            return 1;
        }
    }
    const auto cloudFiles = assets.find("clouds");
    if (!cloudFiles) {
        LOG_ERROR("app") << "required cloud/effect assets are missing: share/flightsim/clouds";
        return 1;
    }
    world::Clouds clouds(viewer.options(), cloudFiles.value_or(std::filesystem::path{}), earthClouds, seaMap);
    std::optional<world::Clouds::Weather> ownSky; // a sky of our own (--clouds), else the world's
    {
        world::Clouds::Weather w;
        const std::string& c = opt.clouds;
        if (c == "clear") ownSky = w;
        else if (c == "few") { w.cover = 0.2; w.baseM = 1500.0; ownSky = w; }
        else if (c == "scattered") { w.cover = 0.4; w.baseM = 1500.0; ownSky = w; }
        else if (c == "broken") { w.cover = 0.7; w.baseM = 1200.0; ownSky = w; }
        else if (c == "overcast") { w.cover = 0.95; w.baseM = 900.0; ownSky = w; }
        else if (c == "rain") { w.cover = 1.0; w.baseM = 600.0; w.precipitation = 0.8; ownSky = w; }
        else if (c != "world" && c != "off") LOG_WARN("app") << "--clouds " << c << ": not a sky; the world's weather instead";
        if (ownSky) clouds.setWeather(*ownSky);
        if (opt.seaWindMs >= 0.0) clouds.setSeaWind(opt.seaWindMs);
    }
    addBackdrop(clouds.under()); // (the clouds' shade on the ground, and the sea)
    if (atmosphere) addBackdrop(atmosphere->node());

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
    for (const auto& dir : assets.searchPaths()) // <assets>/models/<type>.glb per vehicle type
        if (std::filesystem::is_directory(dir / "models")) visualSettings.modelDirs.push_back(dir / "models");
    for (const auto& dir : assets.aircraftDirs()) // aircraft of our own carry their model: <dir>/<type>/<type>.glb
        visualSettings.modelDirs.push_back(dir);
    world::VehicleVisuals visuals(slots, visualSettings, viewer.options());
    visuals.setCompiler([&viewer](vsg::ref_ptr<vsg::Node> node) { return viewer.compile(node); });
    scene->addChild(visuals.node());
    world::DebrisVisuals debris(viewer.options(), cloudFiles ? *cloudFiles / "shaders" : std::filesystem::path{});
    addBackdrop(debris.solidNode());
    world::GpuParticles combatParticles(viewer.options(), cloudFiles ? *cloudFiles / "shaders" : std::filesystem::path{});
    world::TacticalVolumes tacticalVolumes(viewer.options(), cloudFiles ? *cloudFiles / "shaders" : std::filesystem::path{});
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
    // After the vehicles: vapour and contrails blend over them.
    world::Airflow airflow(slots, viewer.options(), cloudFiles ? *cloudFiles / "shaders" : std::filesystem::path{}, clouds.atmosphere(),
                           viewer.coarseShading());
    if (!airflow.valid()) {
        LOG_ERROR("viewer") << "required contrail/smoke renderer could not be initialized";
        viewer.quiesce();
        return 1;
    }
    std::unique_ptr<world::FlowVolumes> flow; // (the engagement's fires as a fluid: below)
    // each aircraft's span and mass without fuel, from its JSBSim definition (the contrails' wake vortex), by type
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
        if (flow) flow->setAircraft(slot, m ? m->wingspanM : 0.0, m ? m->emptyMassKg + m->pointMassKg : 0.0);
    };
    addBackdrop(airflow.node());
    // the engagement's detonations and fires (MS-7h), solved as a fluid by NVIDIA Flow: the one way they are drawn
    flow = std::make_unique<world::FlowVolumes>(viewer.options(), cloudFiles ? *cloudFiles / "shaders" : std::filesystem::path{},
                                                clouds.atmosphere(), viewer.coarseShading());
    if (flow->available()) {
        addBackdrop(flow->node());
        airflow.setFireHandOver(world::FlowVolumes::nearFieldThinning());
    }
    else {
        LOG_ERROR("viewer") << "required fire/explosion renderer unavailable (NVIDIA Flow: cmake/Flow.cmake)";
        return 1;
    }
    world::WingVapour vapour(slots, viewer.options());
    // (the gas round the aircraft is drawn over the scene: Viewer::setScene's overScene)
    if (!opt.demo)
        for (std::size_t i = 0; i < slots; ++i) { visuals.setVisible(i, false); trails.setEnabled(i, false); }

    auto controls = std::make_shared<ui::ViewerControls>();
    controls->selectedVehicle.store(opt.follow, std::memory_order_relaxed);
    bool followPending = opt.follow > 0; // (until that vehicle exists)
    // the stores on each vehicle's stations (MS-7): drawn while carried - loaded, powering up or down, ready - and gone
    // from the station as they are released or jettisoned (a released one is a vehicle of its own then)
    const auto carriedOf = [](const ipc::MissionStore* stores, std::size_t n) {
        std::vector<world::VehicleVisuals::Carried> out;
        for (std::size_t k = 0; k < n; ++k) {
            const auto status = static_cast<ms::StoreStatus>(stores[k].status);
            const std::string card(stores[k].store, ::strnlen(stores[k].store, sizeof stores[k].store));
            if (card.empty() || status == ms::StoreStatus::Releasing || status == ms::StoreStatus::Released ||
                status == ms::StoreStatus::Jettisoned)
                continue;
            out.push_back({stores[k].station, world::VehicleVisuals::storeType(card)});
        }
        return out;
    };
    // and the weapon bays' doors, station by station (every store's, those gone included: the doors shut after them)
    const auto doorsOf = [](const ipc::MissionStore* stores, std::size_t n) {
        std::vector<std::pair<int, double>> out;
        for (std::size_t k = 0; k < n; ++k) out.emplace_back(stores[k].station, stores[k].bayDoors / 255.0);
        return out;
    };
    auto storeRecord = std::make_unique<ipc::MissionRecord>();
    std::vector<std::uint64_t> storeRevision; // per slot: the mission record's revision last drawn (~0: read it again)
    // Load & persist interactive user preferences (<configDir>/viewer_prefs.json) unless disabled or running scripted captures.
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
    // Explicit CLI flags always override persisted preferences for this launch.
    if (opt.cameraModeSet) controls->cameraMode.store(opt.cameraMode, std::memory_order_relaxed);
    if (opt.tacticalOverlayMaskSet) controls->tacticalOverlayMask.store(opt.tacticalOverlayMask, std::memory_order_relaxed);
    if (opt.clearCloudsSet) controls->clearCloudsAboveEntities.store(opt.clearCloudsAboveEntities, std::memory_order_relaxed);
    if (opt.workspacePresetSet) controls->workspacePreset.store(opt.workspacePreset, std::memory_order_relaxed);
    if (opt.panelScaleSet) controls->panelScale.store(opt.panelScale, std::memory_order_relaxed);
    if (opt.sunUtcHours >= 0.0) controls->solarLocalHours.store(-2.0, std::memory_order_relaxed);
    else if (opt.sunLocalSet) controls->solarLocalHours.store(opt.sunLocalHours, std::memory_order_relaxed);
    ui::ViewerPrefs lastObservedPrefs = ui::captureViewerPrefs(*controls, savedPrefs.solarLocalHours);
    bool prefsDirty = false;
    double prefsDirtyWallS = 0.0;
    const std::string monitorLabel = replay
        ? ("回放: " + std::filesystem::path(opt.replayPath).filename().string())
        : opt.aircraft;
    auto gui = ui::MonitorGui::create(controls, monitorLabel);
    auto imgui = viewer.createImGui(); // (for the pass over the scene, where it is drawn last)
    auto tacticalOverlays = ui::TacticalOverlays::create(controls);
    imgui->addChild(tacticalOverlays);
    imgui->addChild(gui);
    auto cameraPreview = ui::CameraPreview::create(controls, [&viewer](vsg::ref_ptr<vsg::Object> o) { return viewer.compile(o); },
                                                   viewer.window()->getOrCreateDevice()->deviceID);
    imgui->addChild(cameraPreview);
    auto missionGui = ui::MissionGui::create(controls); // (the followed vehicle's payloads and radar displays, from the world's records)
    imgui->addChild(missionGui);
    auto weaponDiagnosticsGui = ui::WeaponDiagnosticsGui::create();
    imgui->addChild(WeaponDiagnosticsLayerV1::create(weaponDiagnosticsGui));
    std::uint32_t weaponDiagnosticsFollowId = 0;
    std::uint64_t weaponDiagnosticsFollowGeneration = 0;
    {
        auto& io = ImGui::GetIO();
        auto& style = ImGui::GetStyle();
        io.IniFilename = nullptr;
        io.ConfigWindowsMoveFromTitleBarOnly = true; // a drag that starts inside a panel is never a panel move

        const double dpi = std::max(platform::systemDpiScale(),
                                    static_cast<double>(viewer.window()->extent2D().height) / 1440.0);
        const float uiDpi = static_cast<float>(std::clamp(dpi, 1.0, 2.5));

        // Detect sRGB->linear conversion applied by vsgImGui BEFORE rewriting the style palette
        // so Colour.h::linearTarget() stays accurate and dark glass panels never wash out.
        const bool isLinear = ui::linearTarget();
        auto col = [isLinear](int r, int g, int b, float a = 1.0f) {
            const float rf = static_cast<float>(r) / 255.0f;
            const float gf = static_cast<float>(g) / 255.0f;
            const float bf = static_cast<float>(b) / 255.0f;
            return isLinear ? ImVec4(ui::toLinear(rf), ui::toLinear(gf), ui::toLinear(bf), a)
                            : ImVec4(rf, gf, bf, a);
        };

        // Refined matte dark-slate tactical UI theme (clean contrast, zero garish default blue bars).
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

        // Load native high-DPI Simplified Chinese TrueType font so Chinese text is sharp and readable on 4K.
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
                        "导引头主动半红外成像中段制末跟踪失丢被测角截获载机照线弹框架视场");
        builder.BuildRanges(&glyphRanges);

        const float fontPx = std::round(21.0f * uiDpi);
        bool loadedTtf = false;
        const char* fontCandidates[] = {
            "C:/Windows/Fonts/msyh.ttc",
            "C:/Windows/Fonts/msyhbd.ttc",
            "C:/Windows/Fonts/simhei.ttf",
        };
        for (const char* path : fontCandidates) {
            std::error_code ec;
            if (!std::filesystem::exists(path, ec)) continue;
            ImFontConfig cfg;
            cfg.OversampleH = 2;
            cfg.OversampleV = 1;
            cfg.PixelSnapH = true;
            if (io.Fonts->AddFontFromFileTTF(path, fontPx, &cfg, glyphRanges.Data) != nullptr) {
                loadedTtf = true;
                io.FontGlobalScale = 1.0f;
                break;
            }
        }
        if (!loadedTtf && uiDpi > 1.01f) {
            io.FontGlobalScale = uiDpi;
        }
    }
    viewer.addEventHandler(vsgImGui::SendEventsToImGui::create());
    viewer.addEventHandler(ui::KeyHandler::create(controls));
    viewer.setDepthPrepass(visuals.node()); // (where the vapour's rays end)
    // the gas round the aircraft, built before the scene is set: it is drawn in the pass over the scene, whose
    // pipelines are made when the scene is compiled
    if (!vapour.build(viewer.depthPrepass().first, viewer.window()->extent2D().width, viewer.window()->extent2D().height, nullptr,
                      visuals.exhaustData(), cloudFiles ? world::loadBlueNoise(*cloudFiles) : vsg::ref_ptr<vsg::ImageInfo>{},
                      viewer.sceneColour())) {
        LOG_ERROR("viewer") << "required condensation/exhaust renderer could not be initialized";
        viewer.quiesce();
        return 1;
    }
    // Offscreen half-res front-to-back Flow raymarch + depth-aware bilateral composite (VIS-M12).
    if (flow && !flow->buildOffscreen(viewer.sceneDepth(), viewer.window()->extent2D().width, viewer.window()->extent2D().height)) {
        LOG_WARN("viewer") << "Flow offscreen half-res pass unavailable; using direct page rendering";
    }
    // Scene-depth soft-particle debris smoke, water geysers, foam, dust & sparks with Flow depth interleaving (VIS-M11 v2).
    if (!debris.buildTrails(viewer.sceneDepth(), flow ? flow->halfFrontImage() : vsg::ref_ptr<vsg::ImageInfo>{})) {
        LOG_WARN("viewer") << "debris soft-particle trail pass unavailable";
    }
    // Unified compute GPU particle engine + combat tracers/flares/chaff/shockwaves (VIS-M13).
    if (!combatParticles.build(viewer.window()->getOrCreateDevice(), viewer.sceneDepth(),
                               flow ? flow->halfFrontImage() : vsg::ref_ptr<vsg::ImageInfo>{})) {
        LOG_WARN("viewer") << "VIS-M13 GPU particle pass unavailable";
    }
    // Depth-tested 3-D volumetric tactical & EMSO shells/wavefronts (VIS-M14).
    // Uses vehicle-only depth + sceneColour so clouds never clip or wash out 3-D tactical zones.
    if (!tacticalVolumes.build(viewer.sceneDepth(), viewer.sceneColour(), viewer.depthPrepass().first)) {
        LOG_WARN("viewer") << "VIS-M14 3-D tactical volume pass unavailable";
    }
    auto beforePass = vsg::Group::create();
    std::string perfTracePath = opt.perfTrace;
    if (perfTracePath.empty()) {
        if (const char* envPerf = std::getenv("FSIM_VIEWER_PERF_TRACE"); envPerf && envPerf[0]) perfTracePath = envPerf;
    }
    const bool wantGpuTimer = (opt.stats > 0.0) || !perfTracePath.empty();
    // --stats / --perf-trace: the GPU's time per pass too (timestamps between them)
    render::GpuTimer gpuTimer;
    if (wantGpuTimer) {
        beforePass->addChild(gpuTimer.reset());
        beforePass->addChild(gpuTimer.mark("start"));
    }
    if (flow) {
        beforePass->addChild(flow->lightCompute());
        if (wantGpuTimer) beforePass->addChild(gpuTimer.mark("flow light"));
    }
    beforePass->addChild(clouds.compute());
    if (wantGpuTimer) beforePass->addChild(gpuTimer.mark("clouds march"));
    beforePass->addChild(vapour.compute());
    if (wantGpuTimer) {
        beforePass->addChild(gpuTimer.mark("vapour march"));
        const std::vector<std::pair<vsg::ref_ptr<vsg::Node>, std::string>> named{
            {clouds.under(), "clouds under"}, {visuals.node(), "vehicles+exhaust"}, {debris.solidNode(), "debris solid"},
            {clouds.over(), "clouds over"}, {trails.node(), "trails"}, {airflow.node(), "contrails"},
            {flow ? flow->node() : vsg::ref_ptr<vsg::Node>{}, "flow"}};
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
    // Between the main render pass (after scene colour & depth copy) and the over pass: half-res Flow compute raymarch.
    auto betweenPass = vsg::Group::create();
    if (wantGpuTimer) betweenPass->addChild(gpuTimer.mark("pass end, scene copy"));
    if (flow) {
        betweenPass->addChild(flow->marchCompute());
        if (wantGpuTimer) betweenPass->addChild(gpuTimer.mark("flow march"));
    }
    betweenPass->addChild(combatParticles.computeNode());
    if (wantGpuTimer) betweenPass->addChild(gpuTimer.mark("combat compute"));
    // Strict overPass compositing order:
    // 0) Aircraft wing vapour & exhaust heat-haze FIRST, immediately after CopySceneColour
    //    (haze refracts sceneColour with alpha = 1.0; running it after Flow/debris/combat VFX
    //    would overwrite them with stale pre-overPass background pixels!).
    // 1) Back pass: ground scorch, ocean foam + water curtains / dust / smoke behind Flow center
    // 2) NVIDIA Flow volumetric fireballs & charcoal smoke
    // 3) Front pass: water curtains / dust / smoke / sparks in front of Flow center (soft-blended via flowFrontTex)
    // 4) Unified compute GPU particles & direct HDR combat ribbons/cores (VIS-M13)
    auto overGroup = vsg::Group::create();
    overGroup->addChild(vapour.node());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("gas"));
    overGroup->addChild(debris.trailNode());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("debris trails back"));
    if (flow) {
        overGroup->addChild(flow->compositeNode());
        if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("flow composite"));
    }
    overGroup->addChild(debris.frontTrailNode());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("debris trails front"));
    overGroup->addChild(combatParticles.drawNode());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("combat vfx"));
    overGroup->addChild(tacticalVolumes.node());
    if (wantGpuTimer) overGroup->addChild(gpuTimer.mark("tactical 3d"));
    vsg::ref_ptr<vsg::Node> over = overGroup;
    if (!viewer.setScene(scene, ellipsoid, imgui, beforePass, over, betweenPass)) return 1;
    vapour.compiled();
    if (flow) flow->compiled();
    debris.compiled();
    combatParticles.compiled();
    tacticalVolumes.compiled();
    try {
        clouds.build(viewer.window()->extent2D().width, viewer.window()->extent2D().height,
                     [&viewer](vsg::ref_ptr<vsg::Node> node) { return viewer.compile(node); });
    } catch (const std::exception& error) {
        LOG_ERROR("viewer") << "complete scene initialization failed: " << error.what();
        viewer.quiesce();
        return 1;
    }
    if (opt.demo) // the demo's vehicles are all of one type: draw that type's model if it has one (after the scene compile)
        for (unsigned i = 0; i < opt.vehicles && i < slots; ++i) {
            visuals.setModel(i, {}, "jsbsim:" + opt.aircraft);
            configureTrailOffset(i);
            describeAircraft(i, opt.aircraft);
        }
    for (auto& anim : visuals.animations()) viewer.viewer()->animationManager->play(anim);

    auto camera = world::CameraController::create(viewer.camera(), viewer.lookAt(), ellipsoid);
    camera->setChaseOffset(opt.chaseDistance, opt.chaseElevation, opt.chaseAzimuth);
    camera->setZoomToCursor(opt.zoomToCursor);
    // The camera must be told the same ground the vertex shader displaces the
    // mesh with, or it clears a hill that is not the one on screen. VSG applies
    // elevation as a displacement map, so there is no CPU geometry to intersect
    // the way osgEarth does - the only way for the two to agree is to read the
    // same tiles at the same level. Asking one level coarser than the renderer
    // (z14 against z15) smoothed the peaks away: measured over the Sierra the
    // camera under-read the drawn ground by 14 m, and the line of sight passed
    // 2-4 m under the surface at Yosemite, Everest and the Bernese Alps while
    // believing itself clear. Hence elevationMaxLevel here, not a number.
    std::shared_ptr<io::TerrainTiles> cameraGround;
    if (terrain) {
        io::TerrainTiles::Options to;
        to.urlTemplate = opt.earth.elevationUrl;
        to.zoom = opt.earth.elevationMaxLevel;
        // Resampled to 64 a tile is 16 KB rather than 256, so the working set
        // is cheap: 512 of them is ~8 MB, less than the 64 raw tiles cost
        // before, and covers a few hundred km of ground.
        to.cacheTiles = 512;
        to.cacheDir = opt.tileCache;
        to.offline = opt.offline;
        // Sample the surface as the mesh is built, not the raw raster.
        to.meshDimension = opt.earth.elevationMeshDimension;
        cameraGround = std::make_shared<io::TerrainTiles>(to);
        camera->setGroundQuery([cameraGround](double lat, double lon) { return cameraGround->cachedHeightAboveEllipsoidM(lat, lon); });
        // the sea's shore round the eye, read on the clouds' worker thread from tiles of its own (the raster as it is:
        // where the coast is, not where the mesh draws it)
        io::TerrainTiles::Options so = to;
        so.meshDimension = 0;
        so.cacheTiles = 64;
        auto shoreGround = std::make_shared<io::TerrainTiles>(so);
        clouds.setShoreQuery([shoreGround](double lat, double lon) { return shoreGround->knownHeightAboveEllipsoidM(lat, lon); });
    }
    // Detached camera focus: the demo spawn area / default location, on the ground.
    camera->setFocus(ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(opt.latitudeDeg, opt.longitudeDeg, 0.0)));
    // Looking down at the ground, not across it - unless the command line
    // asked for an angle: the camera is detached until the first vehicle
    // appears, and it keeps the elevation it had then.
    camera->setDetachedElevation(opt.chaseElevationSet ? opt.chaseElevation : 45.0);
    if (!opt.demo && !opt.chaseDistanceSet) camera->zoom(300.0); // no vehicle yet: start with a regional view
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
    viewer.addEventHandler(camera);

    // --- Source state shared by both modes -----------------------------------------
    world::Interpolator interpolator(slots);
    ipc::DebrisInterpolatorV1 debrisInterpolator;
    if (!runner && !replay) interpolator.setAutoPace(true);
    struct RecentDetonation {
        std::uint32_t slot = 0;
        double simTime = 0.0;
        vsg::dvec3 posEcef{0.0, 0.0, 0.0};
        double amountKg = 0.0;
    };
    std::vector<RecentDetonation> recentDetonations;
    // An engagement's event as it is drawn - a replay's from its recording, a live world's from its segment's ring:
    // a detonation's and a spill's fireball, a fire burning on from its component, a section that left hidden on its
    // aircraft (its piece flies in a slot of its own)
    const auto showEvent = [&](const ipc::EngagementEvent& e) {
        if (strikeCapture) {
            try { strikeCapture->observe(e); }
            catch (const std::exception& error) {
                LOG_ERROR("strike") << error.what();
                strikeFailed = true;
                return;
            }
            if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::CrewLost)) {
                std::printf("strike crew lost time=%.9f slot=%u\n", e.simTime, e.slot);
                std::fflush(stdout);
            }
        }
        if (flow) flow->add(e, *ellipsoid);
        if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Detonation) && e.amountKg > 0.0) {
            const vsg::dvec3 detPos(e.positionEcef[0], e.positionEcef[1], e.positionEcef[2]);
            combatParticles.addDetonationShockwave(
                detPos,
                vsg::dvec3(e.velocityEcef[0], e.velocityEcef[1], e.velocityEcef[2]),
                e.amountKg, e.simTime);
            if (std::isfinite(detPos.x) && std::isfinite(detPos.y) && std::isfinite(detPos.z) && vsg::length2(detPos) > 1e10) {
                recentDetonations.push_back(RecentDetonation{e.slot, e.simTime, detPos, e.amountKg});
                if (recentDetonations.size() > 16) recentDetonations.erase(recentDetonations.begin());
            }
        }
        // (Flow's flame and near smoke burn there; the trail is the far smoke)
        if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Fire))
            airflow.ignite(e.slot, std::string(e.name, ::strnlen(e.name, sizeof e.name)), e.rateKgS, e.simTime, e.massKg - e.rateKgS); // (what does not burn: its mist)
        if (e.kind == static_cast<std::uint8_t>(ipc::EngagementKind::Separated))
            visuals.hideSection(e.slot, std::string(e.name, ::strnlen(e.name, sizeof e.name)));
    };
    const auto forgetEvents = [&] {
        airflow.clearFires(), visuals.clearSections(), visuals.clearDestruction(), debris.clear(), combatParticles.clear();
        recentDetonations.clear();
        if (flow) flow->clear();
    };
    std::vector<ipc::EngagementEvent> liveEvents;
    // each vehicle's flight status as a replay's samples have it (a recording from before they did: zeros, nothing shown)
    std::vector<ipc::FlightStatus> replayStatus(replay ? slots : 0);
    std::vector<std::uint64_t> generationSeen; // (each slot's vehicle as the table last had it)
    std::vector<std::uint32_t> visualVehicleSeen(slots, 0); // entity identity, independent of reset generations
    std::vector<std::uint64_t> finGenerationSeen(slots,0);
    std::vector<unsigned char> alive(slots, opt.demo ? 1 : 0);
    const auto recordedFins=[&](const auto& frame) {
        std::vector<ms::WeaponControlSnapshotV1> accepted;
        for(const auto& control:frame.weaponControls)
            if(control.slot<slots && alive[control.slot] && visualVehicleSeen[control.slot]==control.entity &&
               finGenerationSeen[control.slot]==control.generation && control.sampleTimeS==frame.simTime)
                accepted.push_back(control);
        return accepted;
    };
    // what each slot's engines burn, as the simulation says it with each sample: the trails are laid from it
    std::vector<std::array<double, sim::VehicleState::kMaxEngines>> fuelFlows(slots);
    const auto fuelFlowOf = [&](std::size_t slot, const double* derived) {
        if (slot < fuelFlows.size())
            for (std::size_t k = 0; k < fuelFlows[slot].size(); ++k) fuelFlows[slot][k] = derived[ipc::kDerivedFuelFlowKgS + k];
    };
    std::vector<ui::MonitorGui::VehicleMeta> meta;
    const sim::SnapshotBatch* batch = nullptr;  // latest raw batch (demo: runner's; mirror: `mirrored`)
    sim::SnapshotBatch mirrored, interpBatch;    // mirror copy; interpolation copy keyed by wall time

    ipc::WorldMirror mirror;
    double lastDiscovery = -10.0, lastSunUpdate = -1e9;
    std::uint32_t focusSeen = 0; // the last request to follow a vehicle the attached world made that was followed
    bool closeIn = false;        // a request followed from far out: the chase view, once the camera has its target
    std::vector<std::string> available;
    std::uint64_t lastVehicleSteps = 0;
    double lastStepsWall = 0.0, publishedSps = 0.0;

    // The demo's vehicles hang from their models' origins as a world's do (drawnState): each one's CG's place from its
    // origin, which the demo publisher read once, before its simulation's thread ran - its fuel then moves it some
    // centimetres more, which a world's flight status tells and the demo's does not.
    std::vector<std::array<double, ipc::kDerivedCount>> demoDerived;
    sim::SnapshotBatch demoDrawn;
    const auto demoBatch = [&](const sim::SnapshotBatch* fresh) -> const sim::SnapshotBatch* {
        demoDrawn = *fresh;
        for (std::size_t i = 0; i < demoDrawn.states.size() && i < demoDerived.size(); ++i)
            demoDrawn.states[i] = drawnState(fresh->states[i], demoDerived[i].data());
        return &demoDrawn;
    };
    if (runner) {
        demoDerived.assign(runner->vehicles(), {});
        for (std::size_t i = 0; i < demoDerived.size(); ++i)
            runner->cgFromOriginBodyM(i, demoDerived[i].data() + ipc::kDerivedCgFromOriginM);
        runner->setPaused(controls->paused.load(std::memory_order_relaxed)); // (released: it flies from here)
        if (const auto* first = runner->acquire()) {
            first = demoBatch(first);
            batch = first;
            interpolator.push(*first);
            visuals.update(Span<const sim::VehicleState>(first->states));
            camera->setTargetRadius(visuals.shape(0).reach());
            camera->update(&first->states[0], 0.0);
        }
    }

    // --- Frame loop ------------------------------------------------------------------
    double wallSeconds = 0.0;
    std::FILE* poseTraceFile = nullptr;
    std::vector<char> poseTraceBuf;
    std::int64_t poseTraceStartNs = 0;
    std::uint64_t poseTraceFrame = 0;
    if (const char* tracePath = std::getenv("FSIM_VIEWER_POSE_TRACE"); tracePath && tracePath[0]) {
        poseTraceFile = std::fopen(tracePath, "wb");
        if (poseTraceFile) {
            poseTraceBuf.resize(256u * 1024u);
            std::setvbuf(poseTraceFile, poseTraceBuf.data(), _IOFBF, poseTraceBuf.size());
            poseTraceStartNs = platform::Clock::nanoseconds();
            std::fprintf(poseTraceFile,
                         "frame,wall_s,frame_dt_ms,batch_seq,batch_sim_t,render_sim_t,oldest_sim_t,newest_sim_t,"
                         "since_pub_ms,pace,ring_n,slot,entity_id,vis,sel,name,type,"
                         "mx,my,mz,fx,fy,fz,rx,ry,rz,dx,dy,dz,"
                         "raw_px,raw_py,raw_pz,raw_qw,raw_qx,raw_qy,raw_qz,"
                         "vx_b,vy_b,vz_b,wx_b,wy_b,wz_b,roll_deg,pitch_deg,yaw_deg,"
                         "cam_ex,cam_ey,cam_ez,cam_cx,cam_cy,cam_cz\n");
            LOG_INFO("app") << "viewer pose trace enabled: " << tracePath;
        } else {
            LOG_WARN("app") << "could not open FSIM_VIEWER_POSE_TRACE: " << tracePath;
        }
    }
    struct PerfTraceRow {
        bool populated = false;
        std::uint64_t frame = 0;
        double wallS = 0.0, simS = 0.0, dtMs = 0.0, fpsInst = 0.0, fpsSmooth = 0.0;
        std::string targetName;
        int isWeapon = 0, aliveCount = 0, debrisCount = 0;
        double altM = 0.0, mach = 0.0, alphaDeg = 0.0, betaDeg = 0.0, loadG = 0.0, afterburner = 0.0;
        int camMode = 0, alignNose = 0;
        double camDistM = 0.0, camAzBodyDeg = 0.0, camElBodyDeg = 0.0;
        double camAzEnuDeg = 0.0, camElEnuDeg = 0.0, camViewPitchDeg = 0.0, camAltM = 0.0;
        double camVsExhaustDeg = 0.0, camVsSunDeg = 0.0;
        world::WingVapour::Telemetry vap{};
        double cpuAppMs = 0.0, cpuRecordMs = 0.0, cpuPresentMs = 0.0;
    };
    std::FILE* perfTraceFile = nullptr;
    std::vector<char> perfTraceBuf;
    std::int64_t perfTraceStartNs = 0;
    std::uint64_t perfTraceFrame = 0;
    std::array<PerfTraceRow, render::GpuTimer::kRing> perfTraceRing{};
    if (!perfTracePath.empty()) {
        perfTraceFile = std::fopen(perfTracePath.c_str(), "wb");
        if (perfTraceFile) {
            perfTraceBuf.resize(256u * 1024u);
            std::setvbuf(perfTraceFile, perfTraceBuf.data(), _IOFBF, perfTraceBuf.size());
            perfTraceStartNs = platform::Clock::nanoseconds();
            std::fprintf(perfTraceFile,
                         "frame,wall_s,sim_s,dt_ms,fps_inst,fps_smooth,"
                         "target,is_weapon,alt_m,mach,alpha_deg,beta_deg,load_g,afterburner,alive,debris,"
                         "cam_mode,align_nose,cam_dist_m,cam_az_body_deg,cam_el_body_deg,"
                         "cam_az_enu_deg,cam_el_enu_deg,cam_view_pitch_deg,cam_alt_m,cam_vs_exhaust_deg,cam_vs_sun_deg,"
                         "vapour_shown,flame_count,vapour_covered,vapour_scale,vapour_dispatch_tx,gas_laid_frac,vapour_edge,"
                         "cpu_app_ms,cpu_record_ms,cpu_present_ms,"
                         "gpu_valid,gpu_total_ms,gpu_clouds_march_ms,gpu_vapour_march_ms,gpu_vehicles_ms,"
                         "gpu_clouds_over_ms,gpu_clouds_under_ms,gpu_contrails_ms,gpu_flow_march_ms,gpu_gas_ms,"
                         "gpu_debris_back_ms,gpu_debris_front_ms,gpu_flow_comp_ms,gpu_combat_ms,"
                         "gpu_sky_earth_ms,gpu_prepass_ms,gpu_scene_copy_ms,gpu_gap_ms\n");
            LOG_INFO("app") << "viewer perf trace enabled: " << perfTracePath;
        } else {
            LOG_WARN("app") << "could not open perf trace file: " << perfTracePath;
        }
    }
    int shots = 0; // frames saved (--screenshot-frames)
    bool screenshotFailed = false;
    const bool shotsOnReplay = replay && opt.screenshotReplayClock && !opt.screenshot.empty();
    if (flow) flow->setSynchronous(shotsOnReplay || strikeCapture.has_value()); // Event captures draw the fire at the native snapshot's time.
    struct Stats {
        double window = 0.0, cpu0 = platform::processCpuSeconds(), maxFrame = 0.0;
        int frames = 0, late = 0;
        double lastMean = 0.0;
        render::Viewer::FrameTiming sum, worst;
        std::vector<float> each; ///< the window's frames (ms): its 99th percentile, its frames over --stats-budget
        // NVIDIA Flow's (world::FlowVolumes::Cost)
        double flowGpu = 0.0, flowCpu = 0.0, flowPack = 0.0, flowGpuMax = 0.0, flowCpuMax = 0.0, flowWorker = 0.0, flowWorkerMax = 0.0;
        std::uint64_t flowWaiting = 0;
        std::uint64_t flowLeaves = 0, flowPages = 0;
        int flowFrames = 0;
        double tactMs = 0.0;
    } stats;
    // the world's environment as the scene draws it - its clouds (unless --clouds gave a sky of its own), the air the
    // contrails, smoke and vapour form in, and the sun by its clock (unless --sun-utc): a live world's every frame, a
    // replay's as its recording has it (format 4; an older recording none: the defaults)
    std::optional<sim::EnvironmentState> replayEnvironment;
    double envHumidity = 0.0;
    const auto applyEnvironment = [&](const sim::EnvironmentState& env) {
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
            // the air the contrails form and spread in
            world::Airflow::Air a;
            if (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 150.0) a.seaLevelK = env.temperatureSeaLevelK;
            if (std::isfinite(env.pressureSeaLevelPa) && env.pressureSeaLevelPa > 1000.0) a.seaLevelPa = env.pressureSeaLevelPa;
            a.humidity = std::isfinite(env.humidity) ? env.humidity : 0.0;
            a.windFromDeg = std::isfinite(env.windDirectionDeg) ? env.windDirectionDeg : 0.0;
            a.windMs = std::isfinite(env.windSpeedMs) ? env.windSpeedMs : 0.0;
            airflow.setAir(a);
            if (flow) flow->setAir(world::flowfires::Air{a.seaLevelK, a.seaLevelPa, a.windFromDeg, a.windMs});
        }
        if (std::isfinite(env.temperatureSeaLevelK) && env.temperatureSeaLevelK > 150.0)
            vapour.setAir(env.temperatureSeaLevelK, env.humidity); // what the air round the aircraft condenses
        if (env.epochUtcSeconds > 0.0 && batch &&
            controls->solarLocalHours.load(std::memory_order_relaxed) < -0.5 &&
            controls->solarLocalHours.load(std::memory_order_relaxed) > -1.5 &&
            wallSeconds - lastSunUpdate > 1.0) {
            lastSunUpdate = wallSeconds;
            world::utcOf(env.epochUtcSeconds + batch->simTime, day, hours);
            sunDir = world::sunDirectionEcef(day, hours);
            sky.setSun(sunDir);
            if (atmosphere) atmosphere->setSun(sunDir);
        }
    };
    int strikeSelected = -1;
    bool hadFollowedVehicle = false;
    bool cameraHeldAfterDeath = false;
    bool deathGlideActive = false;
    bool deathGlideSawDebris = false;
    bool lastFollowedWasRocket = false;
    int prevCameraTargetSlot = -1;
    std::uint32_t prevCameraTargetId = 0;
    int focusDeferFrames = 0;
    std::vector<std::uint32_t> autoFollowSeenVehicleId(slots, 0u);
    bool autoFollowPrimed = false;
    int autoFollowDeferFrames = 0;
    std::uint32_t lastFollowedVehicleId = 0;
    vsg::dvec3 lastLiveVelEcef(0.0, 0.0, 0.0);
    double deathClockS = 0.0;
    double lastGlideClockS = 0.0;
    int lastSelectedSlot = -1;
    std::vector<vsg::dvec3> lastLivePosEcef(slots, vsg::dvec3(0.0, 0.0, 0.0));
    std::vector<unsigned char> hasLastLivePos(slots, 0);
    if (strikeCapture) LOG_INFO("strike") << "capture ready; waiting for native world '" << opt.worldName << "'";
    while (viewer.active() && !controls->quit.load(std::memory_order_relaxed)) {
        // each vehicle's flight status: a live world's from its segment, a replay's from its samples
        const std::vector<ipc::FlightStatus>* flightStatus = mirror.valid() ? &mirror.status() : replay ? &replayStatus : nullptr;
        wallSeconds += viewer.frameSeconds();
        bool paused = false;
        double timeFactor = 1.0;

        if (runner) {
            paused = controls->paused.load(std::memory_order_relaxed);
            timeFactor = 1.0;
            runner->setPaused(paused);
            runner->setTimeFactor(timeFactor);
            if (controls->singleStep.exchange(false)) runner->singleStep();
            if (const auto* fresh = runner->acquire()) {
                batch = demoBatch(fresh);
                visuals.setWeaponControlsFrame(batch->simTime,runner->weaponControls());
                interpolator.push(*batch);
            }
            controls->simThroughput.store(runner->throughput(), std::memory_order_relaxed);
            if (batch) controls->simTime.store(batch->simTime, std::memory_order_relaxed);
        } else if (replay) {
            // Playback clock in simulation time, paced by the demo controls; loops at the end.
            paused = controls->paused.load(std::memory_order_relaxed);
            timeFactor = 1.0;
            const auto& frames = recording.frames();
            const bool step = controls->singleStep.exchange(false);
            if (!paused) {
                const double advanced = replayTime + viewer.frameSeconds() * timeFactor;
                // a screenshot on the replay's clock: this frame stops at the next shot's time, not past it
                const double shot = opt.screenshotAfter + shots * opt.screenshotEvery;
                replayTime = shotsOnReplay && replayTime < shot && advanced > shot ? shot : advanced;
            }
            if (step && replayFrame + 1 < frames.size()) replayTime = frames[replayFrame + 1].simTime;
            const double seek = controls->seekTo.exchange(-1.0);
            if (seek >= 0.0) {
                // Seeking: rebuild the table from the first frame so creations/removals stay consistent.
                replayTime = std::clamp(seek, frames.front().simTime, frames.back().simTime);
                replayFrame = static_cast<std::size_t>(-1);
                interpolator = world::Interpolator(slots);
                mirrored.states.assign(slots, sim::VehicleState{});
                for (auto& st : replayStatus) st = ipc::FlightStatus{};
                visuals.clearWeaponControls();
                std::fill(alive.begin(), alive.end(), 0);
                std::fill(hasLastLivePos.begin(), hasLastLivePos.end(), 0);
                hadFollowedVehicle = false;
                std::fill(autoFollowSeenVehicleId.begin(), autoFollowSeenVehicleId.end(), 0u);
                autoFollowPrimed = false;
                autoFollowDeferFrames = 0;
                cameraHeldAfterDeath = false;
                deathGlideActive = false;
                deathGlideSawDebris = false;
                lastFollowedWasRocket = false;
                lastFollowedVehicleId = 0;
                prevCameraTargetSlot = -1;
                prevCameraTargetId = 0;
                camera->cancelVehicleTransition();
                airflow.clear();
                vapour.clear();
                trails.clear();
                if (flow) flow->clear();
                tacticalOverlays->clear();
                debris.clear();
                combatParticles.clear();
                recentDetonations.clear();
                meta.assign(slots, ui::MonitorGui::VehicleMeta{});
                for (auto& m : meta) m.alive = false;
                for (std::size_t i = 0; i < slots; ++i) { visuals.setVisible(i, false); trails.setEnabled(i, false); }
            }
            if (replayTime > frames.back().simTime) {
                replayTime = frames.front().simTime; // loop
                replayFrame = static_cast<std::size_t>(-1);
                interpolator = world::Interpolator(slots);
                mirrored.states.assign(slots, sim::VehicleState{});
                for (auto& st : replayStatus) st = ipc::FlightStatus{};
                visuals.clearWeaponControls();
                std::fill(alive.begin(), alive.end(), 0);
                std::fill(hasLastLivePos.begin(), hasLastLivePos.end(), 0);
                hadFollowedVehicle = false;
                std::fill(autoFollowSeenVehicleId.begin(), autoFollowSeenVehicleId.end(), 0u);
                autoFollowPrimed = false;
                autoFollowDeferFrames = 0;
                cameraHeldAfterDeath = false;
                deathGlideActive = false;
                deathGlideSawDebris = false;
                lastFollowedWasRocket = false;
                lastFollowedVehicleId = 0;
                prevCameraTargetSlot = -1;
                prevCameraTargetId = 0;
                camera->cancelVehicleTransition();
                airflow.clear();
                vapour.clear();
                trails.clear();
                if (flow) flow->clear();
                tacticalOverlays->clear();
                debris.clear();
                combatParticles.clear();
                recentDetonations.clear();
                meta.assign(slots, ui::MonitorGui::VehicleMeta{});
                for (auto& m : meta) m.alive = false;
                for (std::size_t i = 0; i < slots; ++i) { visuals.setVisible(i, false); trails.setEnabled(i, false); }
            }
            std::size_t target = replayFrame == static_cast<std::size_t>(-1) ? 0 : replayFrame;
            while (target + 1 < frames.size() && frames[target + 1].simTime <= replayTime) ++target;
            if (target != replayFrame) {
                // Apply every frame we skipped (table changes must not be lost) but only build the last one.
                const std::size_t from = replayFrame == static_cast<std::size_t>(-1) ? 0 : replayFrame + 1;
                if (meta.size() != slots) {
                    meta.assign(slots, ui::MonitorGui::VehicleMeta{});
                    for (auto& m : meta) m.alive = false; // only recorded rows are vehicles
                }
                if (from == 0) std::fill(visualVehicleSeen.begin(), visualVehicleSeen.end(), 0);
                for (std::size_t f = from; f <= target; ++f) {
                    for (const auto& [slot, row] : frames[f].tableChanges) {
                        if (slot >= slots) continue;
                        alive[slot] = row.alive;
                        meta[slot].alive = row.alive != 0;
                        meta[slot].name.assign(row.name, ::strnlen(row.name, ipc::kNameLength));
                        meta[slot].type.assign(row.type, ::strnlen(row.type, ipc::kTypeLength));
                        meta[slot].level = ipc::controlLevelName(row.controlLevel);
                        if(finGenerationSeen[slot]!=row.generation) visuals.clearWeaponControls();
                        finGenerationSeen[slot]=row.generation;
                        if (row.alive) {
                            if (visualVehicleSeen[slot] != row.id) {
                                visualVehicleSeen[slot] = row.id;
                                visuals.resetCarriage(slot);
                                visuals.restoreSections(slot);
                            }
                            visuals.setModel(slot, std::string(row.model, ::strnlen(row.model, ipc::kPathLength)), meta[slot].type);
                            configureTrailOffset(slot);
                            describeAircraft(slot, meta[slot].type);
                        }
                        visuals.setVisible(slot, row.alive != 0);
                        trails.setEnabled(slot, row.alive != 0);
                    }
                    for (const auto& [slot, sample] : frames[f].samples)
                        if (slot < slots && alive[slot]) {
                            lastLivePosEcef[slot] = vsg::dvec3(sample.state.positionEcef[0], sample.state.positionEcef[1], sample.state.positionEcef[2]);
                            hasLastLivePos[slot] = 1;
                        }
                    // Keep each frame's stores with its entity table, including frames skipped during playback.
                    for (const auto& [slot, stores] : frames[f].storeChanges)
                        if (slot < slots) {
                            visuals.setStores(slot, carriedOf(stores.data(), stores.size()));
                            visuals.setBayDoors(slot, doorsOf(stores.data(), stores.size()));
                        }
                }
                if (from == 0) replayEnvironment.reset(); // (from the start again: a seek, a loop)
                if (from == 0) forgetEvents();
                for (std::size_t f = from; f <= target; ++f)
                    for (const auto& e : frames[f].events) showEvent(e);
                for (std::size_t f = from; f <= target; ++f)
                    if (frames[f].environment) replayEnvironment = frames[f].environment;
                gui->setVehicles(meta);
                replayFrame = target;
                const auto& frame = frames[target];
                visuals.setWeaponControlsFrame(frame.simTime,recordedFins(frame));
                // Always zero unpopulated slots so newly spawned or loop-reset missiles never
                // interpolate from stale end-of-loop states left in mirrored.states!
                mirrored.states.assign(slots, sim::VehicleState{});
                for (auto& st : replayStatus) st = ipc::FlightStatus{};
                for (auto& f : fuelFlows) f.fill(0.0);
                for (const auto& [slot, sample] : frame.samples)
                    if (slot < slots) {
                        mirrored.states[slot] = drawnState(sample.state, sample.derived);
                        fuelFlowOf(slot, sample.derived);
                        std::copy(sample.derived, sample.derived + ipc::kDerivedCount, replayStatus[slot].derived);
                    }
                mirrored.simTime = frame.simTime;
                mirrored.wallNs = 0; // interpolate in simulation time, paced by the time factor
                ++mirrored.sequence;
                batch = &mirrored;
                interpolator.push(mirrored);
                if (shotsOnReplay && target + 1 < frames.size()) {
                    // shots on the replay's clock draw at its time exactly: the frame after it, pushed ahead, brackets it
                    static sim::SnapshotBatch ahead;
                    ahead = mirrored;
                    ahead.states.assign(slots, sim::VehicleState{});
                    for (const auto& [slot, sample] : frames[target + 1].samples)
                        if (slot < slots) ahead.states[slot] = drawnState(sample.state, sample.derived);
                    ahead.simTime = frames[target + 1].simTime;
                    visuals.setWeaponControlsFrame(ahead.simTime,recordedFins(frames[target+1]));
                    interpolator.push(ahead);
                }
            }
            if (replayEnvironment) applyEnvironment(*replayEnvironment);
            controls->simTime.store(replayTime, std::memory_order_relaxed);
            controls->simThroughput.store(0.0, std::memory_order_relaxed);
            controls->replayStart.store(frames.front().simTime, std::memory_order_relaxed);
            controls->replayEnd.store(frames.back().simTime, std::memory_order_relaxed);
        } else {
            // The GUI asked for another world: drop this one; discovery below attaches to it.
            const int attachIndex = controls->attachWorld.exchange(-1);
            if (attachIndex >= 0 && static_cast<std::size_t>(attachIndex) < available.size() && available[static_cast<std::size_t>(attachIndex)] != mirror.name()) {
                opt.worldName = available[static_cast<std::size_t>(attachIndex)];
                if (mirror.valid()) {
                    LOG_INFO("app") << "leaving world '" << mirror.name() << "' for '" << opt.worldName << "'";
                    mirror.close();
                    interpolator.reset();
                    debrisInterpolator.clear();
                    focusDeferFrames = 0;
                    std::fill(autoFollowSeenVehicleId.begin(), autoFollowSeenVehicleId.end(), 0u);
                    autoFollowPrimed = false;
                    autoFollowDeferFrames = 0;
                    visuals.clearWeaponControls();
                    visuals.clearDestruction();
                    airflow.clear();
                    vapour.clear();
                    trails.clear();
                    if (flow) flow->clear();
                    tacticalOverlays->clear();
                    debris.clear();
                    combatParticles.clear();
                    recentDetonations.clear();
                    lastFollowedWasRocket = false;
                    prevCameraTargetSlot = -1;
                    prevCameraTargetId = 0;
                    camera->cancelVehicleTransition();
                    std::fill(hasLastLivePos.begin(), hasLastLivePos.end(), 0);
                    cameraPreview->detach();
                    batch = nullptr;
                    std::fill(alive.begin(), alive.end(), 0);
                    for (std::size_t i = 0; i < slots; ++i) { visuals.setVisible(i, false); trails.setEnabled(i, false); }
                    meta.clear();
                    gui->setVehicles(meta);
                }
                lastDiscovery = -1.0;
            }
            // Discovery: attach to the requested (or newest) world; re-attach after a restart.
            // While attached the registry is still polled (every 2 s) so the GUI can offer the other worlds.
            if (mirror.valid() && wallSeconds - lastDiscovery > 2.0) {
                lastDiscovery = wallSeconds;
                available.clear();
                for (const auto& w : ipc::WorldRegistry::list()) available.push_back(w.name);
            }
            if (!mirror.valid() && wallSeconds - lastDiscovery > 0.5) {
                lastDiscovery = wallSeconds;
                const auto worlds = ipc::WorldRegistry::list();
                available.clear();
                for (const auto& w : worlds) available.push_back(w.name);
                std::string pick;
                if (!opt.worldName.empty()) {
                    for (const auto& w : worlds) if (w.name == opt.worldName) pick = w.name;
                } else if (!worlds.empty()) {
                    pick = worlds.front().name;
                }
                if (!pick.empty() && mirror.open(pick)) {
                    if (mirror.capacity() != slots) LOG_WARN("app") << "world capacity " << mirror.capacity() << " differs from --capacity " << slots
                                                                     << "; only the first " << std::min<std::size_t>(slots, mirror.capacity()) << " slots are shown";
                    LOG_INFO("app") << "attached to world '" << pick << "'";
                    focusSeen = 0; // (its last request that viewers follow a vehicle, if any, is followed on attaching)
                    std::fill(visualVehicleSeen.begin(), visualVehicleSeen.end(), 0);
                    std::fill(autoFollowSeenVehicleId.begin(), autoFollowSeenVehicleId.end(), 0u);
                    autoFollowPrimed = false;
                    autoFollowDeferFrames = 0;
                    generationSeen.assign(slots, ~0ull);
                    forgetEvents(); // (another world's fires are not this one's)
                    for (auto& f : fuelFlows) f.fill(0.0);
                    cameraPreview->attach(pick);
                    interpolator = world::Interpolator(slots);
                    interpolator.setAutoPace(true);
                    debrisInterpolator.clear();
                    focusDeferFrames = 0;
                    for (std::size_t i = 0; i < slots; ++i) trails.setEnabled(i, false);
                    lastVehicleSteps = mirror.vehicleSteps();
                    lastStepsWall = wallSeconds;
                }
            }
            if (mirror.valid()) {
                if (mirror.pollTable()) {
                    meta.assign(slots, ui::MonitorGui::VehicleMeta{});
                    const auto& table = mirror.vehicles();
                    for (std::size_t i = 0; i < slots && i < table.size(); ++i) {
                        const auto& v = table[i];
                        alive[i] = v.alive ? 1 : 0;
                        meta[i].name = v.name;
                        meta[i].type = v.type;
                        meta[i].alive = v.alive;
                        meta[i].level = ipc::controlLevelName(v.controlLevel);
                        if (v.alive) {
                            if (visualVehicleSeen[i] != v.id) {
                                visualVehicleSeen[i] = v.id;
                                visuals.resetCarriage(i);
                                visuals.restoreSections(i);
                            }
                            visuals.setModel(i, v.model, v.type);
                            configureTrailOffset(i);
                            describeAircraft(i, v.type);
                        }
                        // (made, reset or removed since it was last seen: whole again - what broke off it before is back)
                        if (generationSeen.size() != slots) generationSeen.assign(slots, ~0ull);
                        if (generationSeen[i] != v.generation) {
                            visuals.clearWeaponControls();
                            generationSeen[i] = v.generation;
                            visuals.restoreSections(i);
                        }
                        visuals.setVisible(i, v.alive);
                        trails.setEnabled(i, v.alive);
                        if (i < storeRevision.size()) storeRevision[i] = ~0ull;
                    }
                    gui->setVehicles(meta);
                }
                // the stores on the vehicles' stations, where their records changed
                if (storeRevision.size() != slots) storeRevision.assign(slots, ~0ull);
                for (std::size_t i = 0; i < slots; ++i) {
                    if (!alive[i] || !mirror.mission(static_cast<std::uint32_t>(i), *storeRecord, storeRevision[i])) continue;
                    storeRevision[i] = storeRecord->revision;
                    const std::size_t count = std::min<std::size_t>(storeRecord->storeCount, ipc::kMissionStores);
                    visuals.setStores(i, carriedOf(storeRecord->stores, count));
                    visuals.setBayDoors(i, doorsOf(storeRecord->stores, count));
                }
                if (mirror.pollSnapshot(mirrored)) {
                    if (mirrored.states.size() != slots) mirrored.states.resize(slots);
                    // each picture hung from its model's origin, where the simulation has its airframe (drawnState)
                    for (std::size_t i = 0; i < mirrored.states.size() && i < mirror.status().size(); ++i) {
                        mirrored.states[i] = drawnState(mirrored.states[i], mirror.status()[i].derived);
                        fuelFlowOf(i, mirror.status()[i].derived);
                        if (i < alive.size() && alive[i]) {
                            const auto& p = mirrored.states[i].positionEcef;
                            if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]) &&
                                (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]) >= 1.0e10) {
                                lastLivePosEcef[i] = vsg::dvec3(p[0], p[1], p[2]);
                                hasLastLivePos[i] = 1;
                            }
                        }
                    }
                    // the engagement's events since the last look: its detonations, its fires, what broke off
                    liveEvents.clear();
                    mirror.pollEvents(liveEvents);
                    for (const auto& e : liveEvents) showEvent(e);
                    batch = &mirrored;
                    interpBatch = mirrored;
                    if (!std::isfinite(interpBatch.simTime)) {
                        interpBatch.simTime = static_cast<double>(mirrored.wallNs) * 1e-9;
                    }
                    visuals.setWeaponControlsFrame(interpBatch.simTime, mirror.weaponControls());
                    interpolator.push(interpBatch);
                    {
                        ipc::DebrisFrameV1 liveDebris = mirror.debris();
                        if (!std::isfinite(liveDebris.simTime) || liveDebris.simTime <= 0.0 ||
                            std::abs(liveDebris.simTime - interpBatch.simTime) > 0.25) {
                            liveDebris.simTime = interpBatch.simTime;
                        }
                        debrisInterpolator.push(std::move(liveDebris));
                    }
                }
                // The world's process asked viewers to follow a vehicle (World::focusViewer): followed once, as a tab
                // to it would be; the user's own choice stands after it. Evaluated after pollSnapshot so newly launched
                // weapons already carry a valid spawn position for launcher-proximity fallback.
                const auto isWeaponSlotRow = [&](std::size_t idx, const std::string& typeStr, const std::string& nameStr = {}) -> bool {
                    if (idx < slots && !visuals.shape(idx).rockets.empty()) return true;
                    const auto g = ui::MonitorGui::classifyVehicleGlyph(typeStr, nameStr);
                    return g == ui::MonitorGui::LabelGlyph::Missile || g == ui::MonitorGui::LabelGlyph::BombStore;
                };
                if (const std::uint32_t seq = mirror.focusSequence(); seq != focusSeen) {
                    const std::uint32_t id = mirror.focusVehicle();
                    const auto& table = mirror.vehicles();
                    const std::size_t nRows = std::min(slots, table.size());
                    int requestedSlot = -1;
                    for (std::size_t i = 0; i < nRows; ++i) {
                        if (table[i].alive && table[i].id == id) {
                            requestedSlot = static_cast<int>(i);
                            break;
                        }
                    }
                    if (requestedSlot >= 0) {
                        std::vector<world::FocusVehicleInfo> focusRows(nRows);
                        for (std::size_t i = 0; i < nRows; ++i) {
                            focusRows[i].alive = table[i].alive;
                            focusRows[i].isWeapon = isWeaponSlotRow(i, table[i].type, table[i].name);
                            focusRows[i].name = table[i].name;
                            if (i < hasLastLivePos.size() && hasLastLivePos[i]) {
                                focusRows[i].posEcef = lastLivePosEcef[i];
                                focusRows[i].hasPos = true;
                            }
                        }
                        const bool followWeaponOn = controls->followLaunchedWeapon.load(std::memory_order_relaxed);
                        const int curSel = controls->selectedVehicle.load(std::memory_order_relaxed);
                        const auto decision = world::decideWeaponFocusSwitch(
                            focusRows, static_cast<std::size_t>(requestedSlot), curSel, hadFollowedVehicle, followWeaponOn);
                        if (decision == world::WeaponFocusDecision::Defer && focusDeferFrames < 20) {
                            ++focusDeferFrames;
                        } else {
                            focusDeferFrames = 0;
                            if (decision == world::WeaponFocusDecision::Switch) {
                                controls->selectedVehicle.store(requestedSlot, std::memory_order_relaxed);
                                if (controls->cameraMode.load(std::memory_order_relaxed) == 3) // (free: follow it)
                                    controls->cameraMode.store(0, std::memory_order_relaxed);
                                // Only pull in from the regional globe view on non-weapon focus requests; aircraft -> missile
                                // switches always preserve the exact camera distance, orientation, and mode.
                                closeIn = !focusRows[static_cast<std::size_t>(requestedSlot)].isWeapon &&
                                          std::max(camera->distance(), camera->targetDistance()) > 20.0 * opt.chaseDistance;
                            }
                            focusSeen = seq;
                        }
                    }
                } else {
                    focusDeferFrames = 0;
                }
                if (wallSeconds - lastStepsWall >= 1.0) {
                    const std::uint64_t steps = mirror.vehicleSteps();
                    publishedSps = static_cast<double>(steps - lastVehicleSteps) / (wallSeconds - lastStepsWall);
                    lastVehicleSteps = steps;
                    lastStepsWall = wallSeconds;
                }
                // its weather, its air and the sun by its clock
                applyEnvironment(mirror.environment());
                // Gone - or replaced by another world of the same name (a testbench session restarted): the new
                // world counts from 0 again, so everything mirrored from the old one is dropped and the new one
                // attached at once, its vehicles, focus and trails from scratch.
                const bool replaced = mirror.replaced();
                if (replaced || (!mirror.publisherAlive() && mirror.ageSeconds() > 5.0)) {
                    if (replaced) {
                        LOG_INFO("app") << "world '" << mirror.name() << "' was replaced; attaching to the new one";
                        lastDiscovery = -10.0;
                    } else {
                        LOG_INFO("app") << "world '" << mirror.name() << "' has gone; waiting for another";
                    }
                    mirror.close();
                    interpolator.reset();
                    debrisInterpolator.clear();
                    focusDeferFrames = 0;
                    std::fill(autoFollowSeenVehicleId.begin(), autoFollowSeenVehicleId.end(), 0u);
                    autoFollowPrimed = false;
                    autoFollowDeferFrames = 0;
                    visuals.clearWeaponControls();
                    visuals.clearDestruction();
                    airflow.clear();
                    vapour.clear();
                    trails.clear();
                    if (flow) flow->clear();
                    tacticalOverlays->clear();
                    debris.clear();
                    combatParticles.clear();
                    recentDetonations.clear();
                    lastFollowedWasRocket = false;
                    prevCameraTargetSlot = -1;
                    prevCameraTargetId = 0;
                    camera->cancelVehicleTransition();
                    std::fill(hasLastLivePos.begin(), hasLastLivePos.end(), 0);
                    cameraPreview->detach();
                    batch = nullptr;
                    std::fill(alive.begin(), alive.end(), 0);
                    for (std::size_t i = 0; i < slots; ++i) { visuals.setVisible(i, false); trails.setEnabled(i, false); }
                    meta.clear();
                    gui->setVehicles(meta);
                }
            }
            ui::MonitorGui::Source src;
            src.mirror = true;
            src.attached = mirror.valid();
            src.world = mirror.name();
            src.ageSeconds = mirror.ageSeconds();
            src.publisherAlive = mirror.publisherAlive();
            src.simTime = batch ? batch->simTime : 0.0;
            src.vehicleStepsPerSecond = publishedSps;
            src.available = available;
            if (mirror.valid()) src.environment = describe(mirror.environment(), src.simTime);
            gui->setSource(src);
            if (batch) controls->simTime.store(batch->simTime, std::memory_order_relaxed);
        }

        // Unified Launch Auto-Follow (works identically in BOTH Replay and Live Mirror modes!):
        // When `followLaunchedWeapon` is enabled and the camera is currently following a launching aircraft,
        // detect any newly spawned missile launched by that carrier and smoothly transition focus onto it.
        if (batch && !opt.demo) {
            const bool anyNowAlive = std::any_of(alive.begin(), alive.end(), [](unsigned char a) { return a != 0u; });
            if (!autoFollowPrimed) {
                if (anyNowAlive) {
                    for (std::size_t i = 0; i < slots; ++i)
                        autoFollowSeenVehicleId[i] = alive[i] ? visualVehicleSeen[i] : 0u;
                    autoFollowPrimed = true;
                    autoFollowDeferFrames = 0;
                }
            } else {
                const bool followWeaponOn = controls->followLaunchedWeapon.load(std::memory_order_relaxed);
                const int curSel = controls->selectedVehicle.load(std::memory_order_relaxed);
                bool anyDeferred = false;
                for (std::size_t i = 0; i < slots; ++i) {
                    if (!alive[i]) {
                        autoFollowSeenVehicleId[i] = 0u;
                        continue;
                    }
                    const std::uint32_t vid = visualVehicleSeen[i];
                    if (vid == 0u || vid == autoFollowSeenVehicleId[i]) continue;

                    const std::string tStr = i < meta.size() ? meta[i].type : std::string{};
                    const std::string nStr = i < meta.size() ? meta[i].name : std::string{};
                    const auto g = ui::MonitorGui::classifyVehicleGlyph(tStr, nStr);
                    const bool isNewWeapon = !visuals.shape(i).rockets.empty() ||
                                             g == ui::MonitorGui::LabelGlyph::Missile;
                    if (isNewWeapon && followWeaponOn && hadFollowedVehicle && !followPending) {
                        std::vector<world::FocusVehicleInfo> focusRows(slots);
                        for (std::size_t k = 0; k < slots; ++k) {
                            focusRows[k].alive = alive[k] != 0u;
                            if (k < meta.size()) {
                                focusRows[k].name = meta[k].name;
                                const auto kg = ui::MonitorGui::classifyVehicleGlyph(meta[k].type, meta[k].name);
                                focusRows[k].isWeapon = !visuals.shape(k).rockets.empty() ||
                                                        kg == ui::MonitorGui::LabelGlyph::Missile ||
                                                        kg == ui::MonitorGui::LabelGlyph::BombStore;
                            } else {
                                focusRows[k].isWeapon = !visuals.shape(k).rockets.empty();
                            }
                            if (k < hasLastLivePos.size() && hasLastLivePos[k]) {
                                focusRows[k].posEcef = lastLivePosEcef[k];
                                focusRows[k].hasPos = true;
                            }
                        }
                        const auto decision = world::decideWeaponFocusSwitch(
                            focusRows, i, curSel, hadFollowedVehicle, followWeaponOn);
                        if (decision == world::WeaponFocusDecision::Defer && autoFollowDeferFrames < 20) {
                            ++autoFollowDeferFrames;
                            anyDeferred = true;
                            continue;
                        }
                        if (decision == world::WeaponFocusDecision::Switch) {
                            controls->selectedVehicle.store(static_cast<int>(i), std::memory_order_relaxed);
                            if (controls->cameraMode.load(std::memory_order_relaxed) == 3)
                                controls->cameraMode.store(0, std::memory_order_relaxed);
                        }
                    }
                    autoFollowSeenVehicleId[i] = vid;
                }
                if (!anyDeferred) autoFollowDeferFrames = 0;
            }
        }

        // Selection: only live slots.
        int selected = controls->selectedVehicle.load(std::memory_order_relaxed);
        // --follow's vehicle, once it exists (a missile is one only from its launch): taken once, unless the user
        // has moved on with tab before it came
        if (followPending && static_cast<std::size_t>(opt.follow) < slots && alive[static_cast<std::size_t>(opt.follow)]) {
            selected = opt.follow;
            followPending = false;
        }
        if (const int step = controls->selectStep.exchange(0); step != 0) {
            followPending = false;
            const int n = static_cast<int>(slots);
            for (int k = 1; k <= n; ++k) {
                const int candidate = ((selected + step * k) % n + n) % n;
                if (alive[static_cast<std::size_t>(candidate)]) { selected = candidate; break; }
            }
        }
        if (selected < 0 || static_cast<std::size_t>(selected) >= slots || !alive[static_cast<std::size_t>(selected)]) {
            if (!hadFollowedVehicle) {
                for (std::size_t i = 0; i < slots; ++i)
                    if (alive[i]) { selected = static_cast<int>(i); break; }
            } else {
                // Keep camera frozen at the destroyed aircraft's final 3-D point until user selects another vehicle or replay loops.
                selected = -1;
            }
        }
        if (selected >= 0 && static_cast<std::size_t>(selected) < slots && alive[static_cast<std::size_t>(selected)]) {
            hadFollowedVehicle = true;
            lastSelectedSlot = selected;
            if (visualVehicleSeen[static_cast<std::size_t>(selected)] != 0)
                lastFollowedVehicleId = visualVehicleSeen[static_cast<std::size_t>(selected)];
        }
        if (strikeCapture && batch && mirror.valid() && std::any_of(alive.begin(), alive.end(), [](unsigned char a) { return a != 0; })) {
            followPending = false;
            selected = static_cast<int>(strikeCapture->selectedSlot(batch->simTime));
            const auto& table = mirror.vehicles();
            const auto& plan = strikeCapture->plan();
            const std::uint32_t expected = selected == static_cast<int>(plan.carrierSlot) ? plan.carrierId
                : selected == static_cast<int>(plan.weaponSlot) ? plan.weaponId : plan.targetId;
            if (selected < 0 || static_cast<std::size_t>(selected) >= slots || static_cast<std::size_t>(selected) >= table.size() ||
                !table[static_cast<std::size_t>(selected)].alive || table[static_cast<std::size_t>(selected)].id != expected) {
                LOG_ERROR("strike") << "native camera subject is missing or differs from preflight evidence at " << batch->simTime;
                strikeFailed = true;
            }
            controls->cameraMode.store(0, std::memory_order_relaxed);
            if (selected != strikeSelected) {
                std::printf("strike camera time=%.9f slot=%d entity=%u\n", batch->simTime, selected, expected);
                std::fflush(stdout);
                strikeSelected = selected;
                camera->resetView();
            }
        }
        if (strikeFailed) { screenshotFailed = true; break; }
        controls->selectedVehicle.store(selected, std::memory_order_relaxed);

        // Sim -> scene
        const bool anyAlive = std::any_of(alive.begin(), alive.end(), [](unsigned char a) { return a != 0; });
        std::vector<unsigned char> visibleAlive(slots, 0);
        const ipc::DebrisFrameV1* debrisFramePtr = nullptr;
        const ipc::CombatVfxFrameV1* combatVfxFramePtr = nullptr;
        const ipc::TacticalOverlayFrameV1* tacticalFramePtr = nullptr;
        double debrisClock = 0.0;
        if (batch) {
            if (shotsOnReplay) interpolator.updateAt(replayTime);
            else interpolator.update(viewer.frameSeconds(), timeFactor, paused);
            const auto& states = opt.interpolate ? interpolator.states() : batch->states;
            debrisClock = shotsOnReplay ? replayTime
                                        : (opt.interpolate && std::isfinite(interpolator.renderSimTime()) ? interpolator.renderSimTime() : batch->simTime);
            if (replay && !debrisReplay.empty()) {
                if (debrisReplay.atTime(debrisClock, activeDebrisFrame, opt.interpolate)) debrisFramePtr = &activeDebrisFrame;
            } else if (mirror.valid()) {
                if (!debrisInterpolator.empty() && debrisInterpolator.atTime(debrisClock, activeDebrisFrame, opt.interpolate)) {
                    debrisFramePtr = &activeDebrisFrame;
                } else {
                    debrisFramePtr = &mirror.debris();
                }
            }
            if (replay && !combatVfxReplay.empty()) {
                if (combatVfxReplay.atTime(debrisClock, activeCombatVfxFrame, opt.interpolate)) combatVfxFramePtr = &activeCombatVfxFrame;
            } else if (mirror.valid()) {
                combatVfxFramePtr = &mirror.combatVfx();
            }
            if (replay && !tacticalReplay.empty()) {
                if (tacticalReplay.atTime(debrisClock, activeTacticalFrame)) tacticalFramePtr = &activeTacticalFrame;
            } else if (mirror.valid()) {
                tacticalFramePtr = &mirror.tactical();
            }
            std::vector<unsigned char> retiredNow(slots, 0);
            if (debrisFramePtr) {
                for (const auto& vd : debrisFramePtr->vehicles)
                    if (vd.slot < slots && alive[vd.slot] && vd.hullRetired != 0) retiredNow[vd.slot] = 1;
            }
            for (std::size_t i = 0; i < slots; ++i) {
                visuals.setHullRetired(i, retiredNow[i] != 0);
                bool poseValid = false;
                if (alive[i] && i < states.size()) {
                    const double* p = states[i].positionEcef;
                    poseValid = std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]) &&
                                (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]) >= 1.0e10;
                }
                visibleAlive[i] = (alive[i] && poseValid) ? 1 : 0;
                visuals.setVisible(i, visibleAlive[i] != 0);
                trails.setEnabled(i, visibleAlive[i] != 0);
            }
            visuals.setWeaponControlsTime(interpolator.renderSimTime(),opt.interpolate);
            visuals.setExhaust(true);
            visuals.update(Span<const sim::VehicleState>(states), tacticalFramePtr);
            viewer.setSceneCopied(!visuals.flames().empty()); // (the exhausts' heat haze reads it; nothing else does)
            visuals.setSelected(selected);
            trails.setSelected(selected);
            trails.update(Span<const sim::VehicleState>(states), debrisClock);

            controls->snapshotSequence.store(batch->sequence, std::memory_order_relaxed);
        }
        const auto camMode = static_cast<world::CameraController::Mode>(
            std::clamp(controls->cameraMode.load(std::memory_order_relaxed), 0, world::CameraController::kModeCount - 1));
        camera->setMode(camMode);
        camera->setAlignWithNose(controls->alignCameraWithNose.load(std::memory_order_relaxed));
        if (const double z = controls->cameraZoom.exchange(1.0); z != 1.0) camera->zoom(z);
        if (controls->cameraReset.exchange(false)) camera->resetView();
        const sim::VehicleState* target = (batch && anyAlive && selected >= 0)
            ? &(opt.interpolate ? interpolator.states() : batch->states)[static_cast<std::size_t>(selected)] : nullptr;
        bool targetPosePending = false;
        if (target) {
            const double* p = target->positionEcef;
            if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]) ||
                (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]) < 1.0e10) {
                target = nullptr;
                targetPosePending = true;
            }
        }
        if (controls->focusJumpRequested.exchange(false, std::memory_order_relaxed) && target &&
            camMode == world::CameraController::Mode::Free) {
            camera->holdAt(vsg::dvec3(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]));
        }
        const auto findRecentDetonation = [&](int slot, double clockS, const vsg::dvec3* refPos) -> const RecentDetonation* {
            for (auto it = recentDetonations.rbegin(); it != recentDetonations.rend(); ++it) {
                if (slot >= 0 && it->slot == static_cast<std::uint32_t>(slot) && std::abs(it->simTime - clockS) <= 2.5)
                    return &(*it);
            }
            if (refPos) {
                const RecentDetonation* best = nullptr;
                double bestD2 = 800.0 * 800.0;
                for (auto it = recentDetonations.rbegin(); it != recentDetonations.rend(); ++it) {
                    if (std::abs(it->simTime - clockS) > 2.5) continue;
                    const double d2 = vsg::length2(it->posEcef - *refPos);
                    if (d2 <= bestD2) {
                        bestD2 = d2;
                        best = &(*it);
                    }
                }
                return best;
            }
            return nullptr;
        };
        if (target) {
            if (selected >= 0 && static_cast<std::size_t>(selected) < slots) {
                const std::uint32_t curId = visualVehicleSeen[static_cast<std::size_t>(selected)];
                const bool switchedVehicle = prevCameraTargetSlot >= 0 &&
                    (selected != prevCameraTargetSlot || (curId != 0 && prevCameraTargetId != 0 && curId != prevCameraTargetId));
                if (switchedVehicle && camera->hasTarget() && !strikeCapture &&
                    (camMode == world::CameraController::Mode::Chase || camMode == world::CameraController::Mode::Orbit)) {
                    const vsg::dvec3 dstPos(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]);
                    if (vsg::length(dstPos - viewer.lookAt()->center) < 60000.0) {
                        camera->beginVehicleTransition(0.55, lastLiveVelEcef);
                    }
                }
                prevCameraTargetSlot = selected;
                prevCameraTargetId = curId;
            }
            cameraHeldAfterDeath = false;
            deathGlideActive = false;
            deathGlideSawDebris = false;
            lastFollowedWasRocket = (selected >= 0 && !visuals.shape(static_cast<std::size_t>(selected)).rockets.empty());
            if (selected >= 0 && static_cast<std::size_t>(selected) < slots) {
                const vsg::dvec3 tp(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]);
                if (std::isfinite(tp.x) && std::isfinite(tp.y) && std::isfinite(tp.z)) {
                    lastLivePosEcef[static_cast<std::size_t>(selected)] = tp;
                    hasLastLivePos[static_cast<std::size_t>(selected)] = 1;
                }
            }
            const double* R = target->rotationBodyToEcef;
            const double* vb = target->velocityBodyMs;
            lastLiveVelEcef = vsg::dvec3(
                R[0] * vb[0] + R[1] * vb[1] + R[2] * vb[2],
                R[3] * vb[0] + R[4] * vb[1] + R[5] * vb[2],
                R[6] * vb[0] + R[7] * vb[1] + R[8] * vb[2]);
        } else if (targetPosePending) {
            // Newly spawned vehicle slot has not published its first valid ECEF pose yet; hold camera cleanly until next frame.
            deathGlideActive = false;
        } else if (camera->hasTarget()) {
            cameraHeldAfterDeath = true;
            deathGlideSawDebris = false;
            deathClockS = debrisClock;
            lastGlideClockS = debrisClock;
            const vsg::dvec3* refPos = (lastSelectedSlot >= 0 && static_cast<std::size_t>(lastSelectedSlot) < slots &&
                                        hasLastLivePos[static_cast<std::size_t>(lastSelectedSlot)])
                                           ? &lastLivePosEcef[static_cast<std::size_t>(lastSelectedSlot)]
                                           : nullptr;
            const RecentDetonation* det = findRecentDetonation(lastSelectedSlot, debrisClock, refPos);
            if (lastFollowedWasRocket || (det != nullptr && lastSelectedSlot >= 0 && det->slot == static_cast<std::uint32_t>(lastSelectedSlot))) {
                // Missile/ordnance detonation: freeze strictly in place at the exact impact frame
                // (no focus teleport/shift toward the blast centre and no forced zoom-out).
                deathGlideActive = false;
            } else {
                deathGlideActive = (lastFollowedVehicleId != 0);
            }
        } else if (!cameraHeldAfterDeath) {
            const int holdSlot = (lastSelectedSlot >= 0 && static_cast<std::size_t>(lastSelectedSlot) < slots &&
                                  hasLastLivePos[static_cast<std::size_t>(lastSelectedSlot)])
                                     ? lastSelectedSlot
                                     : [&]() {
                                           for (std::size_t i = 0; i < slots; ++i)
                                               if (hasLastLivePos[i]) return static_cast<int>(i);
                                           return -1;
                                       }();
            if (holdSlot >= 0) {
                camera->holdAt(lastLivePosEcef[static_cast<std::size_t>(holdSlot)]);
                cameraHeldAfterDeath = true;
            }
        }
        if (!targetPosePending) {
            camera->setTargetRadius(target && selected >= 0 ? visuals.shape(static_cast<std::size_t>(selected)).reach() : 0.0);
            camera->update(target, viewer.frameSeconds());
        }
        // After an aircraft explodes and its simulation instance is destroyed, smoothly track the major breaking-apart
        // airframe sections (nose/centre/wings/tail) until the airframe thoroughly disperses, then ease smoothly to a stop!
        if (!target && deathGlideActive && debrisFramePtr && lastFollowedVehicleId != 0) {
            const double dtSim = debrisClock - lastGlideClockS;
            lastGlideClockS = debrisClock;
            if (dtSim > 0.0 && dtSim < 0.25) {
                vsg::dvec3 posSum(0.0, 0.0, 0.0);
                vsg::dvec3 velSum(0.0, 0.0, 0.0);
                double wSum = 0.0;
                bool hasMajor = false;
                for (const auto& b : debrisFramePtr->bodies) {
                    if (b.ownerVehicleId != lastFollowedVehicleId) continue;
                    const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
                    if (arch == ipc::DebrisArchetypeV1::AirframeHull || arch == ipc::DebrisArchetypeV1::WingFragment) {
                        hasMajor = true;
                        break;
                    }
                }
                for (const auto& b : debrisFramePtr->bodies) {
                    if (b.ownerVehicleId != lastFollowedVehicleId) continue;
                    const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
                    if (arch == ipc::DebrisArchetypeV1::SparkEmber || arch == ipc::DebrisArchetypeV1::SplashPlume) continue;
                    if (hasMajor && arch != ipc::DebrisArchetypeV1::AirframeHull && arch != ipc::DebrisArchetypeV1::WingFragment) continue;
                    const double w = (arch == ipc::DebrisArchetypeV1::AirframeHull) ? 2.0 : 1.0;
                    posSum += vsg::dvec3(b.positionEcef[0], b.positionEcef[1], b.positionEcef[2]) * w;
                    velSum += vsg::dvec3(b.velocityEcef[0], b.velocityEcef[1], b.velocityEcef[2]) * w;
                    wSum += w;
                }
                if (wSum > 0.0) {
                    if (!deathGlideSawDebris) {
                        deathGlideSawDebris = true;
                        deathClockS = debrisClock;
                    }
                    const vsg::dvec3 cPos = posSum / wSum;
                    const vsg::dvec3 cVel = velSum / wSum;
                    double varSum = 0.0;
                    for (const auto& b : debrisFramePtr->bodies) {
                        if (b.ownerVehicleId != lastFollowedVehicleId) continue;
                        const auto arch = static_cast<ipc::DebrisArchetypeV1>(b.archetype);
                        if (arch == ipc::DebrisArchetypeV1::SparkEmber || arch == ipc::DebrisArchetypeV1::SplashPlume) continue;
                        if (hasMajor && arch != ipc::DebrisArchetypeV1::AirframeHull && arch != ipc::DebrisArchetypeV1::WingFragment) continue;
                        const double w = (arch == ipc::DebrisArchetypeV1::AirframeHull) ? 2.0 : 1.0;
                        const vsg::dvec3 d = vsg::dvec3(b.positionEcef[0], b.positionEcef[1], b.positionEcef[2]) - cPos;
                        varSum += vsg::length2(d) * w;
                    }
                    const double spreadM = std::sqrt(varSum / wSum);
                    const double deadAge = std::max(0.0, debrisClock - deathClockS);
                    const auto smooth01 = [](double e0, double e1, double x) {
                        const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
                        return t * t * (3.0 - 2.0 * t);
                    };
                    // Track major airframe breakup closely, easing gently to a stop once sections disperse (> 95 m or > 3.2 s).
                    const double bySpread = 1.0 - smooth01(28.0, 95.0, spreadM);
                    const double byAge = 1.0 - smooth01(1.35, 3.25, deadAge);
                    const double followW = bySpread * byAge;
                    if (followW > 1e-4) {
                        deathGlideSawDebris = true;
                        vsg::dvec3 stepDelta = cVel * (followW * dtSim);
                        // Keep camera focus from ever dipping below surface level during low-altitude impact glides.
                        const vsg::dvec3 curFocus = camera->focus();
                        const vsg::dvec3 upHat = vsg::length(curFocus) > 1.0 ? vsg::normalize(curFocus) : vsg::dvec3(0.0, 0.0, 1.0);
                        const vsg::dvec3 focusLla = ellipsoid->convertECEFToLatLongAltitude(curFocus);
                        double floorAlt = 3.0;
                        if (cameraGround) {
                            if (const auto h = cameraGround->cachedHeightAboveEllipsoidM(vsg::radians(focusLla.x), vsg::radians(focusLla.y)))
                                floorAlt = *h + 3.0;
                        }
                        const double radialStep = vsg::dot(stepDelta, upHat);
                        if (focusLla.z + radialStep < floorAlt) {
                            stepDelta += upHat * (floorAlt - (focusLla.z + radialStep));
                        }
                        camera->driftFocus(stepDelta);
                        camera->update(nullptr, 0.0);
                    } else {
                        deathGlideActive = false;
                    }
                } else if (!deathGlideSawDebris && (debrisClock - deathClockS) < 0.45) {
                    // Interpolation clock lags batch->simTime by ~2 frames (~0.04 s): bridge seamlessly at the aircraft's
                    // last live velocity until the debris frame catches up instead of terminating the glide prematurely!
                    camera->driftFocus(lastLiveVelEcef * dtSim);
                    camera->update(nullptr, 0.0);
                } else {
                    deathGlideActive = false;
                }
            }
        }
        if (closeIn && target) {
            camera->resetView();
            closeIn = false;
        }
        if (batch) {
            // Strict Zero-God-View Fog of War + Off-Screen Edge Indicators:
            // When focused on an entity, ONLY the vehicle roster table is omniscient.
            // Entity HUD labels, off-screen edge badges, and artificial flight-path trails strictly show:
            //   1. Own-ship (selected)
            //   2. Active same-side modeled datalink / C2 peers (Link16Dms / C2Consent)
            //   3. Own radar confirmed tracks & recent raw dwell detections (including electronic false targets / chaff)
            //   4. Own multi-sensor fused tracks (live mirror FusionRecordV1)
            const auto& states = opt.interpolate ? interpolator.states() : batch->states;
            std::vector<ui::MonitorGui::Label> labels;
            const vsg::dmat4 viewMat = viewer.camera()->viewMatrix->transform();
            const vsg::dmat4 projMat = viewer.camera()->projectionMatrix->transform();
            const auto extent = viewer.window()->extent2D();
            const vsg::dvec3 eyeEcef = viewer.lookAt()->eye;

            auto glyphForSlot = [&](std::size_t idx) -> ui::MonitorGui::LabelGlyph {
                if (idx >= meta.size()) return ui::MonitorGui::LabelGlyph::Auto;
                return ui::MonitorGui::classifyVehicleGlyph(meta[idx].type, meta[idx].name);
            };
            auto iconForSlot = [&](std::size_t idx) -> std::uint8_t {
                if (idx >= meta.size()) return 0u;
                const auto g = glyphForSlot(idx);
                if (g == ui::MonitorGui::LabelGlyph::Missile || g == ui::MonitorGui::LabelGlyph::BombStore) return 3u;
                const auto side = world::TacticalVolumes::inferSide(meta[idx].name);
                return side == world::TacticalVolumes::Side::Blue ? 1u
                     : side == world::TacticalVolumes::Side::Red  ? 2u : 0u;
            };
            auto sideForSlot = [&](std::size_t idx) {
                return idx < meta.size() ? world::TacticalVolumes::inferSide(meta[idx].name)
                                         : world::TacticalVolumes::Side::Neutral;
            };

            std::vector<unsigned char> knownTrailSlots(slots, 0u);
            if (selected >= 0 && static_cast<std::size_t>(selected) < states.size() &&
                static_cast<std::size_t>(selected) < alive.size() && alive[static_cast<std::size_t>(selected)]) {
                const std::size_t selIdx = static_cast<std::size_t>(selected);
                const auto& own = states[selIdx];
                const vsg::dvec3 ownPos(own.positionEcef[0], own.positionEcef[1], own.positionEcef[2]);
                const auto selSide = sideForSlot(selIdx);
                knownTrailSlots[selIdx] = 1u;

                // Identify active same-side modeled datalink / C2 peers.
                if (tacticalFramePtr) {
                    for (const auto& lk : tacticalFramePtr->links) {
                        const auto kind = static_cast<ipc::TacticalLinkKindV1>(lk.kind);
                        if (kind != ipc::TacticalLinkKindV1::Link16Dms && kind != ipc::TacticalLinkKindV1::C2Consent) continue;
                        int peer = -1;
                        if (static_cast<int>(lk.fromSlot) == selected && lk.toSlot < slots) peer = static_cast<int>(lk.toSlot);
                        else if (static_cast<int>(lk.toSlot) == selected && lk.fromSlot < slots) peer = static_cast<int>(lk.fromSlot);
                        if (peer >= 0 && static_cast<std::size_t>(peer) != selIdx &&
                            static_cast<std::size_t>(peer) < states.size() && alive[static_cast<std::size_t>(peer)]) {
                            const auto peerSide = sideForSlot(static_cast<std::size_t>(peer));
                            if (selSide == world::TacticalVolumes::Side::Neutral || peerSide == selSide) {
                                knownTrailSlots[static_cast<std::size_t>(peer)] = 1u;
                            }
                        }
                    }
                }

                // 1. Own-ship label (and off-screen indicator if Free camera pans away)
                {
                    ui::MonitorGui::Label l;
                    ui::MonitorGui::projectLabel(ownPos, viewMat, projMat, extent.width, extent.height, l);
                    l.text = (selIdx < meta.size() && !meta[selIdx].name.empty() ? meta[selIdx].name : "v" + std::to_string(selIdx))
                           + (own.diverged ? " !" : "");
                    l.selected = true;
                    l.iconKind = iconForSlot(selIdx);
                    l.glyph = glyphForSlot(selIdx);
                    l.rangeKm = static_cast<float>(vsg::length(ownPos - eyeEcef) * 1e-3);
                    if (flightStatus && selIdx < flightStatus->size() && !own.onGround) {
                        const char* word = "";
                        l.severity = ui::MonitorGui::severity((*flightStatus)[selIdx], &word);
                        if (l.severity > 0) l.text += "  ", l.text += word;
                    }
                    labels.push_back(std::move(l));
                }

                // 2. Active same-side modeled datalink / C2 peers
                std::vector<vsg::dvec3> emittedPos;
                emittedPos.reserve(32);
                emittedPos.push_back(ownPos);
                for (std::size_t i = 0; i < states.size() && i < slots; ++i) {
                    if (i == selIdx || !knownTrailSlots[i] || !alive[i]) continue;
                    const vsg::dvec3 pos(states[i].positionEcef[0], states[i].positionEcef[1], states[i].positionEcef[2]);
                    ui::MonitorGui::Label l;
                    ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                    l.text = (i < meta.size() && !meta[i].name.empty() ? meta[i].name : "v" + std::to_string(i))
                           + (states[i].diverged ? " !" : "");
                    l.selected = false;
                    l.iconKind = iconForSlot(i);
                    l.glyph = glyphForSlot(i);
                    l.rangeKm = static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
                    labels.push_back(std::move(l));
                    emittedPos.push_back(pos);
                }

                auto nearEmitted = [&](const vsg::dvec3& p, double tolM) {
                    const double tol2 = tolM * tolM;
                    for (const auto& q : emittedPos)
                        if (vsg::length2(p - q) <= tol2) return true;
                    return false;
                };

                // 3. Own radar confirmed tracks & raw dwell detections (including electronic false targets / chaff)
                if (mirror.valid()) {
                    static std::unique_ptr<ipc::MissionRecord> fogMission = std::make_unique<ipc::MissionRecord>();
                    static std::unique_ptr<ipc::FusionRecordV1> fogFusion = std::make_unique<ipc::FusionRecordV1>();
                    static int fogMissionSlot = -1;
                    static std::uint64_t fogMissionRev = ~0ull;
                    static bool fogMissionValid = false;
                    if (fogMissionSlot != selected) {
                        fogMissionSlot = selected;
                        fogMissionRev = ~0ull;
                        fogMissionValid = false;
                    }
                    if (mirror.mission(static_cast<std::uint32_t>(selected), *fogMission, fogMissionRev)) {
                        fogMissionRev = fogMission->revision;
                        fogMissionValid = (fogMission->vehicleId != 0u);
                    }
                    if (fogMissionValid) {
                        const double* R = own.rotationBodyToEcef;
                        auto radarPosEcef = [&](double rngM, double azRad, double elRad) {
                            const double ca = std::cos(azRad), sa = std::sin(azRad);
                            const double ce = std::cos(elRad), se = std::sin(elRad);
                            const double bx = rngM * ce * ca;
                            const double by = rngM * ce * sa;
                            const double bz = -rngM * se;
                            return vsg::dvec3(
                                ownPos.x + R[0] * bx + R[1] * by + R[2] * bz,
                                ownPos.y + R[3] * bx + R[4] * by + R[5] * bz,
                                ownPos.z + R[6] * bx + R[7] * by + R[8] * bz);
                        };
                        const std::uint32_t rCount = std::min(fogMission->radarCount, ipc::kMissionRadars);
                        for (std::uint32_t ri = 0; ri < rCount; ++ri) {
                            const auto& mr = fogMission->radars[ri];
                            const std::uint32_t tCount = std::min(mr.trackCount, ipc::kMissionTracks);
                            for (std::uint32_t ti = 0; ti < tCount; ++ti) {
                                const auto& tr = mr.tracks[ti];
                                if (!std::isfinite(tr.rangeM) || tr.rangeM <= 50.0f) continue;
                                const vsg::dvec3 pos = radarPosEcef(tr.rangeM, tr.azimuthRad, tr.elevationRad);
                                const bool desig = (tr.flags & ipc::kMissionTrackDesignated) != 0u;
                                ui::MonitorGui::Label l;
                                ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                                char buf[48];
                                std::snprintf(buf, sizeof buf, "%s T#%u", desig ? "锁定航迹" : "雷达航迹", tr.id);
                                l.text = buf;
                                l.iconKind = 4u;
                                l.glyph = desig ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
                                l.rangeKm = tr.rangeM * 1e-3f;
                                labels.push_back(std::move(l));
                                emittedPos.push_back(pos);
                            }
                            const std::uint32_t dCount = std::min(mr.recentCount, ipc::kMissionDetections);
                            for (std::uint32_t di = 0; di < dCount; ++di) {
                                const auto& det = mr.recent[di];
                                if (!std::isfinite(det.rangeM) || det.rangeM <= 50.0f) continue;
                                if (fogMission->simTime - det.timeS > 2.5 || det.timeS > fogMission->simTime + 0.5) continue;
                                const vsg::dvec3 pos = radarPosEcef(det.rangeM, det.azimuthRad, det.elevationRad);
                                if (nearEmitted(pos, 650.0)) continue;
                                ui::MonitorGui::Label l;
                                ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                                l.text = "雷达回波";
                                l.iconKind = 4u;
                                l.glyph = ui::MonitorGui::LabelGlyph::RadarEcho;
                                l.rangeKm = det.rangeM * 1e-3f;
                                labels.push_back(std::move(l));
                                emittedPos.push_back(pos);
                            }
                        }
                    }
                    // 4. Own multi-sensor fused tracks (FusionRecordV1, live mirror)
                    if (mirror.fusion(static_cast<std::uint32_t>(selected), *fogFusion) &&
                        ipc::validFusionRecordV1(*fogFusion)) {
                        for (std::uint32_t fi = 0; fi < fogFusion->count; ++fi) {
                            const auto& fe = fogFusion->entities[fi];
                            if (fe.state >= 2u) continue; // lost
                            const vsg::dvec3 pos(fe.stateEcef[0], fe.stateEcef[1], fe.stateEcef[2]);
                            if (vsg::length2(pos) < 1e10 || nearEmitted(pos, 750.0)) continue;
                            ui::MonitorGui::Label l;
                            ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                            char buf[56];
                            const bool linkOnly = (fe.sourceKinds == 2u);
                            const char* prefix = linkOnly ? "链路航迹" : "融合航迹";
                            if (fe.identityKnown == 1u && fe.standardIdentity == 2u) {
                                std::snprintf(buf, sizeof buf, "友机 %s #%llu", prefix, static_cast<unsigned long long>(fe.id));
                                l.iconKind = (selSide == world::TacticalVolumes::Side::Red) ? 2u : 1u;
                                l.glyph = linkOnly ? ui::MonitorGui::LabelGlyph::LinkTrack : ui::MonitorGui::LabelGlyph::FusedTrack;
                            } else if (fe.identityKnown == 1u && fe.standardIdentity == 3u) {
                                std::snprintf(buf, sizeof buf, "敌机 %s #%llu", prefix, static_cast<unsigned long long>(fe.id));
                                l.iconKind = 4u;
                                l.glyph = linkOnly ? ui::MonitorGui::LabelGlyph::LinkTrack : ui::MonitorGui::LabelGlyph::FusedTrack;
                            } else {
                                std::snprintf(buf, sizeof buf, "%s #%llu", prefix, static_cast<unsigned long long>(fe.id));
                                l.iconKind = 4u;
                                l.glyph = linkOnly ? ui::MonitorGui::LabelGlyph::LinkTrack : ui::MonitorGui::LabelGlyph::FusedTrack;
                            }
                            l.text = buf;
                            l.rangeKm = static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
                            labels.push_back(std::move(l));
                            emittedPos.push_back(pos);
                        }
                    }
                    // 5. Guided missile seeker tracked / midcourse target label (strictly from own seekerResultV2)
                    if (tacticalFramePtr) {
                        for (const auto& r : tacticalFramePtr->radars) {
                            if (static_cast<int>(r.slot) != selected) continue;
                            if ((r.flags & ipc::kTactRadarSeeker) == 0u || (r.flags & ipc::kTactRadarHasTarget) == 0u) continue;
                            if (r.targetRangeM <= 1.0f) continue; // passive bearing-only IR: never place a fake range dot
                            const vsg::dvec3 pos(r.targetEcef[0], r.targetEcef[1], r.targetEcef[2]);
                            if (vsg::length2(pos) < 1e10 || nearEmitted(pos, 400.0)) continue;
                            ui::MonitorGui::Label l;
                            ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                            const bool locked = (r.flags & ipc::kTactRadarSttLock) != 0u;
                            l.text = locked ? "导引头锁定" : "中段目标";
                            l.iconKind = 4u;
                            l.glyph = locked ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
                            l.rangeKm = r.targetRangeM * 1e-3f;
                            labels.push_back(std::move(l));
                            emittedPos.push_back(pos);
                        }
                    }
                } else if (tacticalFramePtr) {
                    // Replay path: use native recorded own-radar tracks & raw detections (including electronic false targets!)
                    bool emittedTrack = false;
                    // Pass 1: confirmed / designated tracks first
                    for (const auto& rt : tacticalFramePtr->radarTracks) {
                        if (static_cast<int>(rt.slot) != selected) continue;
                        if ((rt.flags & ipc::kTactTrackConfirmed) == 0u) continue;
                        const vsg::dvec3 pos(rt.positionEcef[0], rt.positionEcef[1], rt.positionEcef[2]);
                        if (vsg::length2(pos) < 1e10) continue;
                        ui::MonitorGui::Label l;
                        ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                        char buf[48];
                        const bool desig = (rt.flags & ipc::kTactTrackDesignated) != 0u;
                        std::snprintf(buf, sizeof buf, "%s T#%u", desig ? "锁定航迹" : "雷达航迹", rt.trackId);
                        l.text = buf;
                        l.iconKind = 4u;
                        l.glyph = desig ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
                        l.rangeKm = rt.rangeM > 1.0f ? rt.rangeM * 1e-3f : static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
                        labels.push_back(std::move(l));
                        emittedPos.push_back(pos);
                        emittedTrack = true;
                    }
                    // Pass 2: raw dwell detections (including chaff / CFAR / electronic false targets — never hidden!)
                    for (const auto& rt : tacticalFramePtr->radarTracks) {
                        if (static_cast<int>(rt.slot) != selected) continue;
                        if ((rt.flags & ipc::kTactTrackConfirmed) != 0u) continue;
                        const vsg::dvec3 pos(rt.positionEcef[0], rt.positionEcef[1], rt.positionEcef[2]);
                        if (vsg::length2(pos) < 1e10 || nearEmitted(pos, 650.0)) continue;
                        ui::MonitorGui::Label l;
                        ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                        l.text = "雷达回波";
                        l.iconKind = 4u;
                        l.glyph = ui::MonitorGui::LabelGlyph::RadarEcho;
                        l.rangeKm = rt.rangeM > 1.0f ? rt.rangeM * 1e-3f : static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
                        labels.push_back(std::move(l));
                        emittedPos.push_back(pos);
                        emittedTrack = true;
                    }
                    // Legacy V1 .tact compatibility fallback & guided missile seeker tracked target cue
                    if (!emittedTrack) {
                        for (const auto& r : tacticalFramePtr->radars) {
                            if (static_cast<int>(r.slot) != selected || (r.flags & ipc::kTactRadarHasTarget) == 0u) continue;
                            const bool isSeeker = (r.flags & ipc::kTactRadarSeeker) != 0u;
                            if (isSeeker && r.targetRangeM <= 1.0f) continue;
                            const vsg::dvec3 pos(r.targetEcef[0], r.targetEcef[1], r.targetEcef[2]);
                            if (vsg::length2(pos) < 1e10 || nearEmitted(pos, 400.0)) continue;
                            ui::MonitorGui::Label l;
                            ui::MonitorGui::projectLabel(pos, viewMat, projMat, extent.width, extent.height, l);
                            const bool locked = (r.flags & (ipc::kTactRadarSttLock | ipc::kTactRadarIlluminating)) != 0u;
                            if (isSeeker) {
                                const bool trk = (r.flags & ipc::kTactRadarSttLock) != 0u;
                                l.text = trk ? "导引头锁定" : "中段目标";
                                l.glyph = trk ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
                            } else {
                                l.text = locked ? "锁定目标" : "雷达目标";
                                l.glyph = locked ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
                            }
                            l.iconKind = 4u;
                            l.rangeKm = r.targetRangeM > 1.0f ? r.targetRangeM * 1e-3f : static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
                            labels.push_back(std::move(l));
                            emittedPos.push_back(pos);
                        }
                    }
                }
            }

            // Yellow artificial trajectory ribbons disabled in Viewer (deferred for future dedicated path styling).
            for (std::size_t i = 0; i < slots; ++i) {
                trails.setSlotVisible(i, false);
            }
            gui->setLabels(std::move(labels));
        }
        // Dynamic Scene Solar Clock (MonitorGui clock slider / presets or real-time UTC):
        {
            const vsg::dvec3 lookedLla = ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->center);
            const double reqLocal = controls->solarLocalHours.load(std::memory_order_relaxed);
            double desiredUtc = hours;
            double dispLocal = 12.0;
            if (reqLocal >= 0.0) {
                desiredUtc = std::fmod(reqLocal - lookedLla.y / 15.0 + 48.0, 24.0);
                dispLocal = reqLocal;
            } else if (reqLocal > -1.5) {
                if (wallSeconds - lastSunUpdate > 1.0) {
                    lastSunUpdate = wallSeconds;
                    world::currentUtc(day, hours);
                }
                desiredUtc = hours;
                dispLocal = std::fmod(desiredUtc + lookedLla.y / 15.0 + 48.0, 24.0);
            } else {
                desiredUtc = opt.sunUtcHours;
                dispLocal = std::fmod(desiredUtc + lookedLla.y / 15.0 + 48.0, 24.0);
            }
            const vsg::dvec3 desiredSun = world::sunDirectionEcef(day, desiredUtc);
            if (vsg::length2(desiredSun - sunDir) > 1e-8) {
                sunDir = desiredSun;
                sky.setSun(sunDir);
                if (atmosphere) atmosphere->setSun(sunDir);
            }
            controls->activeSolarLocalHours.store(dispLocal, std::memory_order_relaxed);
            const double sinEl = std::clamp(vsg::dot(vsg::normalize(sunDir), vsg::normalize(viewer.lookAt()->center)), -1.0, 1.0);
            controls->activeSunElevationDeg.store(std::asin(sinEl) * (180.0 / 3.141592653589793), std::memory_order_relaxed);
        }
        sky.update(viewer.lookAt()->eye);
        // the clouds, before the light: a deck overhead dims the sun where the camera looks
        clouds.setVisible(true);
        clouds.setScreen(viewer.window()->extent2D().width, viewer.window()->extent2D().height);
        {
            world::Clouds::EntityCloudClearance cloudClear{};
            if (batch && controls->clearCloudsAboveEntities.load(std::memory_order_relaxed)) {
                const auto& states = opt.interpolate ? interpolator.states() : batch->states;
                vsg::dvec3 sumPos(0.0, 0.0, 0.0);
                std::size_t aliveCount = 0;
                for (std::size_t i = 0; i < states.size() && i < alive.size(); ++i) {
                    if (!alive[i]) continue;
                    const vsg::dvec3 p(states[i].positionEcef[0], states[i].positionEcef[1], states[i].positionEcef[2]);
                    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || vsg::length2(p) < 1e10) continue;
                    sumPos += p;
                    ++aliveCount;
                }
                if (aliveCount > 0) {
                    const vsg::dvec3 center = sumPos / static_cast<double>(aliveCount);
                    const vsg::dvec3 upHat = vsg::normalize(center);
                    double maxHorizM = 0.0;
                    double minAltM = 1e9;
                    for (std::size_t i = 0; i < states.size() && i < alive.size(); ++i) {
                        if (!alive[i]) continue;
                        const vsg::dvec3 p(states[i].positionEcef[0], states[i].positionEcef[1], states[i].positionEcef[2]);
                        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || vsg::length2(p) < 1e10) continue;
                        const vsg::dvec3 d = p - center;
                        const double horiz = vsg::length(d - upHat * vsg::dot(d, upHat));
                        maxHorizM = std::max(maxHorizM, horiz);
                        const double altM = ellipsoid->convertECEFToLatLongAltitude(p).z;
                        if (std::isfinite(altM)) minAltM = std::min(minAltM, altM);
                    }
                    cloudClear.enabled = true;
                    cloudClear.centerEcef = center;
                    cloudClear.innerRadiusM = std::max(8000.0, maxHorizM + 5500.0);
                    cloudClear.featherRadiusM = std::max(16000.0, cloudClear.innerRadiusM * 0.90);
                    cloudClear.altFeatherM = 950.0;
                    cloudClear.minAltitudeM = std::isfinite(minAltM) ? std::max(0.0, minAltM - 1050.0) : 0.0;
                }
            }
            clouds.setEntityCloudClearance(cloudClear);
        }
        // (the ground the clouds' shadow falls on: under what the camera looks at - the followed vehicle, or the
        // free camera's focus - and not under the selected vehicle wherever the camera is)
        double groundM = target ? target->altitudeMslM - target->altitudeAglM : 0.0;
        if (cameraGround) {
            const vsg::dvec3 looked = ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->center);
            if (const auto h = cameraGround->cachedHeightAboveEllipsoidM(vsg::radians(looked.x), vsg::radians(looked.y)))
                groundM = *h;
        }
        clouds.update(viewer.camera()->viewMatrix->transform(), viewer.camera()->projectionMatrix->transform(), viewer.lookAt()->eye,
                      *ellipsoid, sunDir, groundM, wallSeconds);
        const double overcast =
            clouds.shown() ? world::Clouds::overcast(clouds.weather(), ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->center).z) : 0.0;
        // the light for where the camera looks: the sun's elevation there sets the sun, the sky's light and the haze
        if (sunLight) world::setDaylight(sunLight, sunDir, viewer.lookAt()->center, overcast);
        if (atmosphere) atmosphere->update(viewer.lookAt()->eye);
        {
            // How much day there is where the camera is (the sky dome's own
            // measure): a flame is all light at night and part of the view by
            // day, and vapour white in the sun and grey without it.
            const double sunUp = vsg::dot(vsg::normalize(sunDir), vsg::normalize(viewer.lookAt()->eye));
            const float light = static_cast<float>(std::clamp((sunUp + 0.10) / 0.25, 0.0, 1.0));
            visuals.setDaylight(light);
            airflow.setVisible(true);
            airflow.setScreen(viewer.window()->extent2D().width, viewer.window()->extent2D().height);
            if (flow) {
                flow->setVisible(true);
                flow->setScreen(viewer.window()->extent2D().width, viewer.window()->extent2D().height);
            }
            vapour.setVisible(batch != nullptr);
            vapour.setScreen(viewer.window()->extent2D().width, viewer.window()->extent2D().height);
            if (batch) {
                const Span<const sim::VehicleState> drawn(opt.interpolate ? interpolator.states() : batch->states);
                // (the world's clock as drawn: a vehicle's, else the snapshot's)
                // (the snapshot's time, less how far behind it the drawn states are - as a vehicle that still moves
                // shows it: one that has struck the ground is stopped, its own clock with it, and an engagement's
                // fire drawn by that clock never grew)
                double drawnTime = batch->simTime;
                for (std::size_t i = 0; i < drawn.size() && i < alive.size() && i < batch->states.size(); ++i)
                    if (alive[i] && !drawn[i].crashed && !batch->states[i].crashed && std::isfinite(drawn[i].simTime) &&
                        std::isfinite(batch->states[i].simTime)) {
                        drawnTime = batch->simTime + std::min(drawn[i].simTime - batch->states[i].simTime, 0.0);
                        break;
                    }
                airflow.setFuelFlows(fuelFlows);
                airflow.setClock(drawnTime);
                airflow.update(drawn, visibleAlive, visuals, viewer.camera()->projectionMatrix->transform(), viewer.lookAt()->eye, *ellipsoid, sunDir,
                               tacticalFramePtr);
                world::DebrisVisuals::FlowInterleave flowRef;
                if (flow) {
                    const vsg::dmat4 viewMat = viewer.camera()->viewMatrix->transform();
                    flow->update(drawnTime, drawn, visibleAlive, visuals, viewer.camera()->projectionMatrix->transform(), viewer.lookAt()->eye,
                                 *ellipsoid, sunDir, &viewMat, debrisFramePtr);
                    flowRef.active = flow->activeCenterEcef(flowRef.centerEcef, flowRef.laid, flowRef.scale);
                    if (opt.stats > 0.0) {
                        const auto& c = flow->cost();
                        stats.flowGpu += c.solverGpuMs, stats.flowCpu += c.cpuMs, stats.flowPack += c.packMs;
                        stats.flowGpuMax = std::max(stats.flowGpuMax, c.solverGpuMs), stats.flowCpuMax = std::max(stats.flowCpuMax, c.cpuMs);
                        stats.flowWorker += c.workerMs, stats.flowWorkerMax = std::max(stats.flowWorkerMax, c.workerMs);
                        stats.flowWaiting = std::max<std::uint64_t>(stats.flowWaiting, c.waiting);
                        stats.flowLeaves = std::max<std::uint64_t>(stats.flowLeaves, c.leaves);
                        stats.flowPages = std::max<std::uint64_t>(stats.flowPages, c.pages);
                        ++stats.flowFrames;
                    }
                }
                const vsg::dvec3 camFwd = vsg::normalize(viewer.lookAt()->center - viewer.lookAt()->eye);
                const vsg::dvec3 camRight = vsg::normalize(vsg::cross(camFwd, viewer.lookAt()->up));
                const vsg::dvec3 camUp = vsg::normalize(vsg::cross(camRight, camFwd));
                const auto ext = viewer.window()->extent2D();
                if (debrisFramePtr) {
                    std::unordered_map<std::uint32_t, std::size_t> slotByVehicleId;
                    for (std::size_t i = 0; i < slots; ++i)
                        if (visualVehicleSeen[i] != 0) slotByVehicleId[visualVehicleSeen[i]] = i;
                    debris.update(*debrisFramePtr, visuals, slotByVehicleId, viewer.camera()->projectionMatrix->transform(),
                                  ext.width, ext.height, viewer.lookAt()->eye, camRight, camUp, sunDir, light, debrisClock,
                                  flowRef.active ? &flowRef : nullptr);
                } else {
                    debris.clear();
                }
                combatParticles.addRotorEffects(drawn, visibleAlive, visuals, tacticalFramePtr, envHumidity, debrisClock);
                combatParticles.update(combatVfxFramePtr, debrisFramePtr, viewer.camera()->viewMatrix->transform(),
                                       viewer.camera()->projectionMatrix->transform(), ext.width, ext.height,
                                       viewer.lookAt()->eye, camRight, camUp, sunDir, light, debrisClock,
                                       flowRef.active ? &flowRef : nullptr);

                // VIS-M14: Depth-tested 3-D volumetric EMSO overlays (Vulkan) + clean anti-overlap micro-pills (ImGui).
                const std::uint32_t tactMask = controls->tacticalOverlayMask.load(std::memory_order_relaxed);
                static std::vector<world::TacticalVolumes::Side> tactSides;
                tactSides.resize(slots, world::TacticalVolumes::Side::Neutral);
                if (tactMask != 0u) {
                    for (std::size_t i = 0; i < slots && i < meta.size(); ++i)
                        tactSides[i] = world::TacticalVolumes::inferSide(meta[i].name);
                }
                const double wallSec = std::chrono::duration<double>(vsg::clock::now().time_since_epoch()).count();
                const double activeCloudBaseM = clouds.shown() ? clouds.weather().baseM : 1500.0;
                tacticalVolumes.update(tactMask, tacticalFramePtr, drawn, visibleAlive, tactSides, selected,
                                       viewer.camera()->projectionMatrix->transform(), viewer.lookAt()->eye,
                                       ext.width, ext.height, light, debrisClock, wallSec, sunDir, activeCloudBaseM);
                const bool tactActive = tacticalVolumes.lastVertexCount() > 0;
                if (tactActive) viewer.setSceneCopied(true);
                viewer.setSceneDepthCopied((flow && flow->active()) || debris.trailQuadCount() > 0 ||
                                           combatParticles.active() || tactActive);
                vapour.update(drawn, visibleAlive, visuals, viewer.camera()->viewMatrix->transform(), viewer.camera()->projectionMatrix->transform(),
                              viewer.lookAt()->eye, sunDir, light);

                tacticalOverlays->update(tacticalFramePtr, drawn, alive, meta, selected,
                                         viewer.camera()->viewMatrix->transform(), viewer.camera()->projectionMatrix->transform(),
                                         viewer.lookAt()->eye, ext.width, ext.height, debrisClock);
                stats.tactMs += tacticalOverlays->lastDrawMs();
            } else {
                tacticalVolumes.update(0u, nullptr, {}, alive, {}, selected,
                                       viewer.camera()->projectionMatrix->transform(), viewer.lookAt()->eye,
                                       viewer.window()->extent2D().width, viewer.window()->extent2D().height, 1.0f, 0.0, 0.0);
                tacticalOverlays->update(nullptr, {}, alive, meta, selected,
                                         viewer.camera()->viewMatrix->transform(), viewer.camera()->projectionMatrix->transform(),
                                         viewer.lookAt()->eye, viewer.window()->extent2D().width, viewer.window()->extent2D().height, 0.0);
            }
        }
        // the vehicles' depth, drawn while the vapour or 3-D tactical zones read it
        if (auto pass = viewer.depthPrepass().second) pass->setAllChildren(vapour.wantsSolid() || tacticalVolumes.lastVertexCount() > 0);
        {
            const vsg::dvec3 lla = ellipsoid->convertECEFToLatLongAltitude(viewer.lookAt()->eye);
            controls->eyeLatDeg.store(lla.x, std::memory_order_relaxed);
            controls->eyeLonDeg.store(lla.y, std::memory_order_relaxed);
            controls->eyeAltM.store(lla.z, std::memory_order_relaxed);
            controls->eyeDistanceM.store(camera->distance(), std::memory_order_relaxed);
        }

        if (opt.trace >= 0 && batch && static_cast<std::size_t>(opt.trace) < batch->states.size()) {
            static double lastTrace = -1.0;
            if (batch->simTime - lastTrace >= 1.0) {
                lastTrace = batch->simTime;
                const auto& st = batch->states[static_cast<std::size_t>(opt.trace)];
                std::printf("trace t=%6.2f v%d lat %.5f lon %.5f alt %8.2f agl %8.2f tas %7.2f vz %7.2f roll %6.1f pitch %6.1f ground %d%s\n",
                            batch->simTime, opt.trace, units::radiansToDegrees(st.latitudeRad), units::radiansToDegrees(st.longitudeRad),
                            st.altitudeMslM, st.altitudeAglM, st.airspeedTrueMs, -st.velocityNedMs[2],
                            units::radiansToDegrees(st.eulerRad[0]), units::radiansToDegrees(st.eulerRad[1]), st.onGround ? 1 : 0,
                            st.diverged ? " DIVERGED" : "");
                std::fflush(stdout);
            }
        }
        static int tileTick = 0;
        if (terrain && batch && ++tileTick % 60 == 0)
            for (const auto& st : batch->states) terrain->requestAround(st.latitudeRad, st.longitudeRad);
        gui->setBatch(batch);
        gui->setStatus(flightStatus);
        cameraPreview->update();
        if (replay) {
            if (replayFrame < recording.frames().size()) {
                const double nativeTime = recording.frames()[replayFrame].simTime;
                // Guard even while paused at the same native frame: ordinary
                // capture invalidation must also remove a retained GUI image.
                if (!lastWeaponDiagnosticsReplayTime || *lastWeaponDiagnosticsReplayTime != nativeTime || weaponDiagnosticsReplayLoaded) {
                    if (weaponDiagnosticsReplayLoaded && weaponDiagnosticsReplay.atTime(nativeTime, *weaponDiagnosticsReplayScratch)) {
                        weaponDiagnosticsGui->setReplayFrame(*weaponDiagnosticsReplayScratch, weaponDiagnosticsReplayScratch->worldFrame, nativeTime);
                    } else {
                        weaponDiagnosticsGui->setReplayUnavailable(0, nativeTime);
                    }
                    lastWeaponDiagnosticsReplayTime = nativeTime;
                }
            } else {
                weaponDiagnosticsGui->setReplayUnavailable(0, replayTime);
            }
        } else {
            ui::WeaponDiagnosticsGui::Source source;
            std::uint64_t diagnosticPid = 0, completedFrame = 0;
            std::uint32_t diagnosticIncarnation = 0;
            if (mirror.valid() && ipc::weaponDiagnosticWorldIdentityV1(mirror.name(), diagnosticPid, diagnosticIncarnation, completedFrame) &&
                diagnosticPid == mirror.publisherPid() && !mirror.replaced() && completedFrame >= mirrored.sequence) {
                source.world = mirror.name(); source.publisherPid = diagnosticPid; source.publisherIncarnation = diagnosticIncarnation;
                source.worldFrame = mirrored.sequence; source.simTimeS = mirrored.simTime;
                source.publisherAlive = mirror.publisherAlive(); source.publisherAgeS = mirror.ageSeconds();
                source.paused = controls->paused.load(std::memory_order_relaxed);
            } else {
                weaponDiagnosticsFollowId = 0; weaponDiagnosticsFollowGeneration = 0;
            }
            weaponDiagnosticsGui->setSource(std::move(source));
            weaponDiagnosticsGui->update();
            const auto diagnosticFrame = weaponDiagnosticsGui->snapshot();
            const auto at = static_cast<std::size_t>(std::max(selected, 0));
            if (mirror.valid() && selected >= 0 && at < mirror.vehicles().size() && diagnosticFrame) {
                const auto& followed = mirror.vehicles()[at];
                if (followed.alive && (followed.id != weaponDiagnosticsFollowId || followed.generation != weaponDiagnosticsFollowGeneration)) {
                    for (std::uint32_t row = 0; row < diagnosticFrame->rosterCount; ++row) {
                        const auto& weapon = diagnosticFrame->roster[row];
                        if (weapon.entity == followed.id && weapon.generation == followed.generation) {
                            if (weaponDiagnosticsGui->selectWeapon(followed.id, followed.generation)) {
                                weaponDiagnosticsFollowId = followed.id; weaponDiagnosticsFollowGeneration = followed.generation;
                            }
                            break;
                        }
                    }
                }
            }
        }
        {
            const std::size_t at = static_cast<std::size_t>(std::max(selected, 0));
            const std::string followName = at < meta.size() ? meta[at].name : std::string();
            const std::string followType = at < meta.size() ? meta[at].type : std::string();
            if (mirror.valid()) {
                missionGui->update(&mirror, anyAlive ? selected : -1, followName, batch ? batch->simTime : 0.0,
                                   tacticalFramePtr, target, followType);
            } else {
                missionGui->updateReplay(tacticalFramePtr, target, anyAlive ? selected : -1, followName, followType,
                                         batch ? batch->simTime : 0.0);
            }
        }
        controls->fps.store(viewer.fps(), std::memory_order_relaxed);
        controls->frameMs.store(viewer.frameSeconds() * 1e3, std::memory_order_relaxed);

        if (poseTraceFile && batch) {
            ++poseTraceFrame;
            const std::int64_t nowNs = platform::Clock::nanoseconds();
            const double wallS = static_cast<double>(nowNs - poseTraceStartNs) * 1e-9;
            const double frameDtMs = viewer.frameSeconds() * 1e3;
            const std::int64_t newestNs = interpolator.newestWallNs();
            const double sincePubMs = newestNs != 0 ? static_cast<double>(nowNs - newestNs) * 1e-6 : -1.0;
            const auto& drawnStates = opt.interpolate ? interpolator.states() : batch->states;
            const vsg::dvec3 camE = viewer.lookAt()->eye;
            const vsg::dvec3 camC = viewer.lookAt()->center;
            for (std::size_t i = 0; i < slots && i < drawnStates.size() && i < batch->states.size(); ++i) {
                if (!alive[i]) continue;
                const vsg::dmat4 m = visuals.modelTransform(i);
                const auto& ds = drawnStates[i];
                const auto& rs = batch->states[i];
                const char* nm = (i < meta.size() && !meta[i].name.empty()) ? meta[i].name.c_str() : "";
                const char* tp = (i < meta.size() && !meta[i].type.empty()) ? meta[i].type.c_str() : "";
                std::fprintf(poseTraceFile,
                             "%llu,%.6f,%.4f,%llu,%.6f,%.6f,%.6f,%.6f,%.3f,%.5f,%zu,%zu,%u,%d,%d,%s,%s,"
                             "%.4f,%.4f,%.4f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,"
                             "%.4f,%.4f,%.4f,%.8f,%.8f,%.8f,%.8f,"
                             "%.4f,%.4f,%.4f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,"
                             "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                             static_cast<unsigned long long>(poseTraceFrame), wallS, frameDtMs,
                             static_cast<unsigned long long>(batch->sequence), batch->simTime,
                             interpolator.renderSimTime(), interpolator.oldestSimTime(), interpolator.newestSimTime(),
                             sincePubMs, interpolator.pace(), interpolator.ringSize(),
                             i, visualVehicleSeen[i], visuals.visible(i) ? 1 : 0, (selected == static_cast<int>(i)) ? 1 : 0,
                             nm, tp,
                             m(3, 0), m(3, 1), m(3, 2),
                             m(0, 0), m(0, 1), m(0, 2),
                             m(1, 0), m(1, 1), m(1, 2),
                             m(2, 0), m(2, 1), m(2, 2),
                             rs.positionEcef[0], rs.positionEcef[1], rs.positionEcef[2],
                             rs.attitudeEcefToBody[0], rs.attitudeEcefToBody[1], rs.attitudeEcefToBody[2], rs.attitudeEcefToBody[3],
                             ds.velocityBodyMs[0], ds.velocityBodyMs[1], ds.velocityBodyMs[2],
                             ds.angularRateBodyRadS[0], ds.angularRateBodyRadS[1], ds.angularRateBodyRadS[2],
                             units::radiansToDegrees(ds.eulerRad[0]), units::radiansToDegrees(ds.eulerRad[1]), units::radiansToDegrees(ds.eulerRad[2]),
                             camE.x, camE.y, camE.z, camC.x, camC.y, camC.z);
            }
            if (poseTraceFrame % 60 == 0) std::fflush(poseTraceFile);
        }

        const std::size_t perfWritePool = perfTraceFile ? gpuTimer.currentPool() : 0;
        if (perfTraceFile) {
            ++perfTraceFrame;
            PerfTraceRow row;
            row.populated = true;
            row.frame = perfTraceFrame;
            row.wallS = static_cast<double>(platform::Clock::nanoseconds() - perfTraceStartNs) * 1e-9;
            row.simS = batch ? batch->simTime : 0.0;
            row.aliveCount = static_cast<int>(std::count(alive.begin(), alive.end(), 1));
            row.debrisCount = debrisFramePtr ? static_cast<int>(debrisFramePtr->bodies.size()) : 0;
            row.camMode = static_cast<int>(camera->mode());
            row.alignNose = camera->alignWithNose() ? 1 : 0;
            row.vap = vapour.telemetry();
            const vsg::dvec3 camEye = viewer.lookAt()->eye;
            const vsg::dvec3 camCenter = viewer.lookAt()->center;
            const vsg::dvec3 camLook = vsg::length2(camCenter - camEye) > 1e-12 ? vsg::normalize(camCenter - camEye) : vsg::dvec3(1.0, 0.0, 0.0);
            const vsg::dvec3 camUp = vsg::length2(camEye) > 1e-12 ? vsg::normalize(camEye) : vsg::dvec3(0.0, 0.0, 1.0);
            row.camViewPitchDeg = units::radiansToDegrees(std::asin(std::clamp(vsg::dot(camLook, camUp), -1.0, 1.0)));
            row.camAltM = ellipsoid->convertECEFToLatLongAltitude(camEye).z;
            if (vsg::length2(sunDir) > 1e-12) {
                row.camVsSunDeg = units::radiansToDegrees(std::acos(std::clamp(vsg::dot(camLook, vsg::normalize(sunDir)), -1.0, 1.0)));
            }
            const std::size_t selIdx = static_cast<std::size_t>(std::max(selected, 0));
            if (target && selIdx < alive.size() && alive[selIdx]) {
                row.targetName = (selIdx < meta.size() && !meta[selIdx].name.empty()) ? meta[selIdx].name : ("slot_" + std::to_string(selIdx));
                row.isWeapon = (selIdx < slots && !visuals.shape(selIdx).rockets.empty()) ? 1 : 0;
                row.altM = std::isfinite(target->altitudeMslM) ? target->altitudeMslM : 0.0;
                row.mach = std::isfinite(target->mach) ? target->mach : 0.0;
                row.alphaDeg = std::isfinite(target->alphaRad) ? units::radiansToDegrees(target->alphaRad) : 0.0;
                row.betaDeg = std::isfinite(target->betaRad) ? units::radiansToDegrees(target->betaRad) : 0.0;
                row.loadG = std::isfinite(target->loadFactor) ? target->loadFactor : 0.0;
                double maxAb = 0.0;
                for (int e = 0; e < target->engineCount && e < sim::VehicleState::kMaxEngines; ++e) {
                    if (std::isfinite(target->afterburner[e])) maxAb = std::max(maxAb, target->afterburner[e]);
                }
                row.afterburner = maxAb;
                const vsg::dvec3 tPos(target->positionEcef[0], target->positionEcef[1], target->positionEcef[2]);
                const vsg::dvec3 rel = camEye - tPos;
                const double dist = vsg::length(rel);
                row.camDistM = dist;
                if (dist > 1e-6) {
                    const vsg::dvec3 relHat = rel / dist;
                    const vsg::dvec3 bFwd(target->rotationBodyToEcef[0], target->rotationBodyToEcef[3], target->rotationBodyToEcef[6]);
                    const vsg::dvec3 bRight(target->rotationBodyToEcef[1], target->rotationBodyToEcef[4], target->rotationBodyToEcef[7]);
                    const vsg::dvec3 bDown(target->rotationBodyToEcef[2], target->rotationBodyToEcef[5], target->rotationBodyToEcef[8]);
                    if (vsg::length2(bFwd) > 0.25 && vsg::length2(bRight) > 0.25 && vsg::length2(bDown) > 0.25) {
                        const vsg::dvec3 fn = vsg::normalize(bFwd), rn = vsg::normalize(bRight), un = -vsg::normalize(bDown);
                        const double rx = vsg::dot(relHat, fn), ry = vsg::dot(relHat, rn), rz = vsg::dot(relHat, un);
                        row.camAzBodyDeg = units::radiansToDegrees(std::atan2(ry, rx));
                        row.camElBodyDeg = units::radiansToDegrees(std::asin(std::clamp(rz, -1.0, 1.0)));
                        row.camVsExhaustDeg = units::radiansToDegrees(std::acos(std::clamp(vsg::dot(camLook, fn), -1.0, 1.0)));
                    }
                    const vsg::dvec3 tUp = vsg::normalize(tPos);
                    vsg::dvec3 tEast = vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), tUp);
                    if (vsg::length2(tEast) < 1e-12) tEast = vsg::dvec3(0.0, 1.0, 0.0);
                    tEast = vsg::normalize(tEast);
                    const vsg::dvec3 tNorth = vsg::normalize(vsg::cross(tUp, tEast));
                    row.camAzEnuDeg = units::radiansToDegrees(std::atan2(vsg::dot(relHat, tEast), vsg::dot(relHat, tNorth)));
                    row.camElEnuDeg = units::radiansToDegrees(std::asin(std::clamp(vsg::dot(relHat, tUp), -1.0, 1.0)));
                }
            } else {
                row.targetName = "detached";
                row.camDistM = vsg::length(camEye - camCenter);
            }
            perfTraceRing[perfWritePool] = std::move(row);
        }

        if (!viewer.frame()) break;
        if (perfTraceFile) {
            auto& wr = perfTraceRing[perfWritePool];
            const auto& ft = viewer.timing();
            wr.dtMs = viewer.frameSeconds() * 1e3;
            wr.fpsInst = viewer.frameSeconds() > 1e-6 ? 1.0 / viewer.frameSeconds() : 0.0;
            wr.fpsSmooth = viewer.fps();
            wr.cpuAppMs = ft.app * 1e3;
            wr.cpuRecordMs = ft.record * 1e3;
            wr.cpuPresentMs = ft.present * 1e3;
        }
        const std::size_t perfReadPool = wantGpuTimer ? ((gpuTimer.currentPool() + 1) % render::GpuTimer::kRing) : 0;
        if (wantGpuTimer && viewer.window())
            gpuTimer.frameDone(*viewer.window()->getOrCreateDevice(),
                               viewer.window()->getOrCreatePhysicalDevice()->getProperties().limits.timestampPeriod);
        if (perfTraceFile && perfTraceRing[perfReadPool].populated) {
            const auto& r = perfTraceRing[perfReadPool];
            const auto& g = gpuTimer.lastFrame();
            const auto gp = [&](const char* k) -> double {
                if (!g.valid) return 0.0;
                const auto it = g.passMs.find(k);
                return it != g.passMs.end() ? it->second : 0.0;
            };
            std::fprintf(perfTraceFile,
                         "%llu,%.4f,%.3f,%.3f,%.1f,%.1f,"
                         "%s,%d,%.1f,%.3f,%.2f,%.2f,%.2f,%.3f,%d,%d,"
                         "%d,%d,%.2f,%.2f,%.2f,"
                         "%.2f,%.2f,%.2f,%.1f,%.2f,%.2f,"
                         "%u,%u,%.4f,%.3f,%u,%.4f,%d,"
                         "%.3f,%.3f,%.3f,"
                         "%d,%.3f,%.3f,%.3f,%.3f,"
                         "%.3f,%.3f,%.3f,%.3f,%.3f,"
                         "%.3f,%.3f,%.3f,%.3f,"
                         "%.3f,%.3f,%.3f,%.3f\n",
                         static_cast<unsigned long long>(r.frame), r.wallS, r.simS, r.dtMs, r.fpsInst, r.fpsSmooth,
                         r.targetName.c_str(), r.isWeapon, r.altM, r.mach, r.alphaDeg, r.betaDeg, r.loadG, r.afterburner,
                         r.aliveCount, r.debrisCount,
                         r.camMode, r.alignNose, r.camDistM, r.camAzBodyDeg, r.camElBodyDeg,
                         r.camAzEnuDeg, r.camElEnuDeg, r.camViewPitchDeg, r.camAltM, r.camVsExhaustDeg, r.camVsSunDeg,
                         r.vap.vapourShown, r.vap.flameCount, r.vap.coveredSum, r.vap.scale, r.vap.dispatchTx,
                         r.vap.laidFrac, r.vap.edgePass ? 1 : 0,
                         r.cpuAppMs, r.cpuRecordMs, r.cpuPresentMs,
                         g.valid ? 1 : 0, g.valid ? g.totalMs : 0.0,
                         gp("clouds march"), gp("vapour march"), gp("vehicles+exhaust"),
                         gp("clouds over"), gp("clouds under"), gp("contrails"), gp("flow march"), gp("gas"),
                         gp("debris trails back"), gp("debris trails front"), gp("flow composite"), gp("combat vfx"),
                         gp("sky, earth, rest"), gp("prepass, pass begin"), gp("pass end, scene copy"),
                         g.valid ? g.gapMs : -1.0);
            if (r.frame % 60 == 0) std::fflush(perfTraceFile);
        }
        if (!opt.screenshot.empty() && opt.screenshotZoom != 1.0 && wallSeconds >= opt.screenshotAfter - 1.0)
            camera->zoom(std::pow(opt.screenshotZoom, viewer.frameSeconds()));
        if (!opt.screenshot.empty() && opt.screenshotOrbit != 0.0 && wallSeconds >= opt.screenshotAfter - 1.0)
            camera->turn(opt.screenshotOrbit * viewer.frameSeconds() * 3.141592653589793 / 180.0);
        if (strikeCapture && batch) {
            try {
                if (const auto index = strikeCapture->dueCapture(batch->simTime)) {
                    const std::filesystem::path path(opt.screenshot);
                    const auto output = (path.parent_path() / (path.stem().string() +
                        (*index == 0 ? "_launch_plus_1s" : "_hit_plus_0.3s") + path.extension().string())).string();
                    if (!viewer.screenshot(output)) throw std::runtime_error("could not save native strike capture: " + output);
                    strikeCapture->acknowledge(*index, batch->simTime);
                    std::printf("strike capture index=%u time=%.9f slot=%d file=%s\n", *index, batch->simTime, selected, output.c_str());
                    std::fflush(stdout);
                }
                if (strikeCapture->completed(batch->simTime)) {
                    std::printf("strike complete time=%.9f; two captures; native hit observed\n", batch->simTime);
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
            (shotsOnReplay ? replayTime >= opt.screenshotAfter + shots * opt.screenshotEvery - 1e-9
                           : wallSeconds >= opt.screenshotAfter + shots * opt.screenshotEvery)) {
            if (opt.screenshotFrames == 1) {
                screenshotFailed = !viewer.screenshot(opt.screenshot);
                if (screenshotFailed) LOG_ERROR("viewer") << "could not save screenshot: " << opt.screenshot;
                break;
            }
            // a sequence: <stem>_000<ext>, <stem>_001<ext>, ...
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

        if (opt.stats > 0.0) {
            const auto& t = viewer.timing();
            stats.window += viewer.frameSeconds();
            if (viewer.frameSeconds() > stats.maxFrame) stats.maxFrame = viewer.frameSeconds(), stats.worst = t;
            // late: over 1.5 refresh intervals (the last window's mean frame, when it was vsync-bound)
            if (stats.lastMean > 0.0 && viewer.frameSeconds() > 1.5 * stats.lastMean) ++stats.late;
            ++stats.frames;
            stats.each.push_back(static_cast<float>(viewer.frameSeconds() * 1e3));
            stats.sum.app += t.app; stats.sum.advance += t.advance; stats.sum.events += t.events; stats.sum.update += t.update;
            stats.sum.record += t.record; stats.sum.present += t.present; stats.sum.sleep += t.sleep;
            if (stats.window >= 1.0) {
                const double cpu = platform::processCpuSeconds();
                const double n = static_cast<double>(stats.frames);
                std::printf("stats t=%5.1f  %5.1f fps  frame avg %5.2f max %5.2f ms | app %4.2f advance %5.2f events %4.2f update %4.2f record %4.2f present %5.2f sleep %5.2f ms | cpu %5.1f%% | vehicles %zu | tact %.3f ms\n",
                            wallSeconds, n / stats.window, stats.window / n * 1e3, stats.maxFrame * 1e3, stats.sum.app / n * 1e3, stats.sum.advance / n * 1e3,
                            stats.sum.events / n * 1e3, stats.sum.update / n * 1e3, stats.sum.record / n * 1e3, stats.sum.present / n * 1e3,
                            stats.sum.sleep / n * 1e3, (cpu - stats.cpu0) / stats.window * 100.0,
                            static_cast<std::size_t>(std::count(alive.begin(), alive.end(), 1)),
                            stats.tactMs / n);
                const auto& w = stats.worst;
                std::printf("worst | app %.2f advance %.2f events %.2f update %.2f record %.2f present %.2f sleep %.2f ms | %d late\n",
                            w.app * 1e3, w.advance * 1e3, w.events * 1e3, w.update * 1e3, w.record * 1e3, w.present * 1e3, w.sleep * 1e3,
                            stats.late);
                {
                    // the window's frames one by one: its 99th percentile, and how many took longer than the budget
                    // (--stats-budget, ms: a refresh interval and a tenth - a frame the display showed a beat late)
                    std::sort(stats.each.begin(), stats.each.end());
                    const std::size_t at = std::min(stats.each.size() - 1, static_cast<std::size_t>(0.99 * static_cast<double>(stats.each.size())));
                    const auto slow = stats.each.end() - std::upper_bound(stats.each.begin(), stats.each.end(), static_cast<float>(opt.statsBudgetMs));
                    std::printf("frames | p50 %.2f p99 %.2f ms | %d of %d over %.2f ms\n", static_cast<double>(stats.each[stats.each.size() / 2]),
                                static_cast<double>(stats.each[at]), static_cast<int>(slow), stats.frames, opt.statsBudgetMs);
                }
                if (!gpuTimer.empty()) std::printf("%s\n", gpuTimer.report().c_str());
                if (stats.flowFrames > 0) {
                    const double m = static_cast<double>(stats.flowFrames);
                    std::printf("flow | solver gpu avg %.2f max %.2f ms | frame thread avg %.3f max %.2f ms | solver thread avg %.2f max %.2f ms (packing %.2f), %llu waiting | leaves %llu, pages %llu\n",
                                stats.flowGpu / m, stats.flowGpuMax, stats.flowCpu / m, stats.flowCpuMax, stats.flowWorker / m, stats.flowWorkerMax,
                                stats.flowPack / m, static_cast<unsigned long long>(stats.flowWaiting),
                                static_cast<unsigned long long>(stats.flowLeaves), static_cast<unsigned long long>(stats.flowPages));
                }
                std::fflush(stdout);
                const double mean = stats.window / n;
                stats = Stats{};
                stats.cpu0 = cpu;
                stats.lastMean = mean;
            }
            if (wallSeconds >= opt.stats) break;
        }

        if (opt.probe && batch && runner) {
            static std::vector<double> speeds, distances;
            static vsg::dvec3 lastPos;
            static bool havePos = false;
            static int warmup = 60;
            if (warmup > 0) { --warmup; havePos = false; }
            const auto& st = (opt.interpolate ? interpolator.states() : batch->states)[static_cast<std::size_t>(selected)];
            const vsg::dvec3 pos(st.positionEcef[0], st.positionEcef[1], st.positionEcef[2]);
            if (havePos && viewer.frameSeconds() > 0.0) {
                // Per displayed frame (the monitor's cadence), not per CPU-measured frame time.
                speeds.push_back(vsg::length(pos - lastPos) * viewer.fps());
                distances.push_back(vsg::length(viewer.lookAt()->eye - pos));
                if (std::getenv("FSIM_PROBE_TRACE") && speeds.size() <= 60)
                    std::printf("frame %3zu dt %6.3f ms  speed %6.2f  renderTime %.4f  simTime %.4f\n", speeds.size(), viewer.frameSeconds() * 1e3,
                                speeds.back(), interpolator.renderSimTime(), batch->simTime);
            }
            lastPos = pos;
            havePos = true;
            if (speeds.size() >= 600) {
                auto summarise = [](const std::vector<double>& v) {
                    double mean = 0, m2 = 0, lo = 1e300, hi = -1e300;
                    for (double x : v) { mean += x; lo = std::min(lo, x); hi = std::max(hi, x); }
                    mean /= static_cast<double>(v.size());
                    for (double x : v) m2 += (x - mean) * (x - mean);
                    return std::tuple{mean, std::sqrt(m2 / static_cast<double>(v.size())), lo, hi};
                };
                const auto [sm, ss, slo, shi] = summarise(speeds);
                const auto [dm, ds, dlo, dhi] = summarise(distances);
                std::printf("probe (%s, %zu frames): apparent speed mean %.2f m/s sd %.2f min %.2f max %.2f | "
                            "eye-target mean %.2f m sd %.4f min %.2f max %.2f | sim %.0f veh-steps/s simTime %.2f tas %.1f fps %.0f\n",
                            opt.interpolate ? "interpolated" : "sample-and-hold", speeds.size(), sm, ss, slo, shi, dm, ds, dlo, dhi,
                            runner->throughput(), batch->simTime, st.airspeedTrueMs, viewer.fps());
                break;
            }
        }

        if (persistPrefs) {
            const ui::ViewerPrefs curPrefs = ui::captureViewerPrefs(*controls, savedPrefs.solarLocalHours);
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

    if (strikeCapture && (!batch || !strikeCapture->completed(batch->simTime))) {
        LOG_ERROR("strike") << "native strike ended before complete acceptance";
        screenshotFailed = true;
    }

    if (runner) runner->stop();

    // Leave without unwinding. Freeing a deep tile pyramid takes seconds -
    // thousands of tiles, each with image and elevation arrays, GPU buffers
    // and descriptor sets, released one at a time - and the window has
    // stopped drawing by then, so it reads as a hang: closing the viewer used
    // to sit there for about six seconds before the process went away.
    //
    // Nothing here owns state that has to outlive the process. The viewer
    // only ever reads the world registry, it publishes nothing, the sim
    // runner has already been stopped and joined, and quiesce() has waited
    // for the tile cache writes. The operating system reclaims the memory,
    // the GPU resources and the handles.
    viewer.quiesce();
    if (poseTraceFile) {
        std::fflush(poseTraceFile);
        std::fclose(poseTraceFile);
        poseTraceFile = nullptr;
    }
    if (perfTraceFile) {
        std::fflush(perfTraceFile);
        std::fclose(perfTraceFile);
        perfTraceFile = nullptr;
    }
    std::fflush(nullptr); // the log and any --probe/--stats output go to stdio
    std::_Exit(screenshotFailed ? 1 : 0);
}
