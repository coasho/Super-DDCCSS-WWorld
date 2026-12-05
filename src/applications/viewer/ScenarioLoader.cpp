#include "applications/viewer/ScenarioLoader.h"

#include "applications/viewer/DemoLink.h"
#include "applications/viewer/DemoSessionSource.h"
#include "applications/viewer/LiveMirrorSessionSource.h"
#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Paths.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>

namespace fsim::app {

namespace {

bool directoryHasScenarioJson(const std::filesystem::path& dir) {
    std::error_code ec;
    if (dir.empty() || !std::filesystem::is_directory(dir, ec)) return false;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (entry.is_regular_file(ec) && entry.path().extension() == ".json") return true;
    }
    return false;
}

std::string formatNumber(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return std::string(buf);
}

} // namespace

ScenarioLoader::ScenarioLoader() = default;
ScenarioLoader::~ScenarioLoader() { stop(); }

std::filesystem::path ScenarioLoader::findScenariosDir(const std::filesystem::path& explicitDir) {
    std::error_code ec;
    if (!explicitDir.empty() && std::filesystem::is_directory(explicitDir, ec)) {
        return std::filesystem::weakly_canonical(explicitDir, ec);
    }

    const std::filesystem::path exeDir = platform::executableDir();
    const std::filesystem::path cwd = std::filesystem::current_path(ec);
    const std::filesystem::path candidates[] = {
        cwd / "scenarios",
        exeDir / ".." / "scenarios",
        exeDir / ".." / "share" / "flightsim" / "scenarios",
        exeDir / ".." / ".." / "scenarios",
        exeDir / ".." / ".." / ".." / "scenarios",
    };
    for (const auto& c : candidates) {
        if (directoryHasScenarioJson(c)) return std::filesystem::weakly_canonical(c, ec);
    }
    for (const auto& c : candidates) {
        if (!c.empty() && std::filesystem::is_directory(c, ec)) return std::filesystem::weakly_canonical(c, ec);
    }
    return {};
}

std::vector<ui::ScenarioCard> ScenarioLoader::discoverScenarios(const std::filesystem::path& explicitDir) {
    const auto dir = findScenariosDir(explicitDir);
    if (dir.empty()) return {};
    return ui::ScenarioHubGui::scanScenarios(dir);
}

bool ScenarioLoader::resolveScenario(const std::string& idOrPath,
                                     const std::filesystem::path& scenariosDir,
                                     ui::ScenarioCard& outCard,
                                     std::string& errorOut) {
    if (idOrPath.empty()) {
        errorOut = "empty scenario identifier";
        return false;
    }
    std::error_code ec;
    const std::filesystem::path direct(idOrPath);
    if (std::filesystem::is_regular_file(direct, ec)) {
        return ui::ScenarioHubGui::parseScenarioCard(direct, outCard, &errorOut);
    }

    const auto dir = findScenariosDir(scenariosDir);
    if (!dir.empty()) {
        const auto relJson = dir / (idOrPath + (idOrPath.size() > 5 && idOrPath.substr(idOrPath.size() - 5) == ".json" ? "" : ".json"));
        if (std::filesystem::is_regular_file(relJson, ec)) {
            return ui::ScenarioHubGui::parseScenarioCard(relJson, outCard, &errorOut);
        }
        for (const auto& card : ui::ScenarioHubGui::scanScenarios(dir)) {
            if (card.id == idOrPath || card.filePath.stem().string() == idOrPath) {
                outCard = card;
                return true;
            }
        }
    }
    errorOut = "scenario not found: " + idOrPath;
    return false;
}

std::filesystem::path ScenarioLoader::findArenaCli(const std::filesystem::path& scenariosDir) {
    std::error_code ec;
    const std::filesystem::path exeDir = platform::executableDir();
    const std::filesystem::path cwd = std::filesystem::current_path(ec);
    std::vector<std::filesystem::path> candidates;
    if (!scenariosDir.empty()) {
        candidates.push_back(scenariosDir.parent_path() / "tools" / "arena" / "fsim_arena_cli.py");
    }
    candidates.push_back(cwd / "tools" / "arena" / "fsim_arena_cli.py");
    candidates.push_back(exeDir / ".." / "tools" / "arena" / "fsim_arena_cli.py");
    candidates.push_back(exeDir / ".." / ".." / ".." / "tools" / "arena" / "fsim_arena_cli.py");

    for (const auto& c : candidates) {
        if (!c.empty() && std::filesystem::is_regular_file(c, ec)) {
            return std::filesystem::weakly_canonical(c, ec);
        }
    }
    return {};
}

bool ScenarioLoader::findPythonRuntime(std::filesystem::path& pythonExe, std::filesystem::path& pythonPkgDir) {
    std::error_code ec;
    const std::filesystem::path exeDir = platform::executableDir();
    const std::filesystem::path metaCandidates[] = {
        exeDir / ".." / "python" / "fsim-python.json",
        exeDir / ".." / ".." / "ucrt64-headless" / "python" / "fsim-python.json",
        exeDir / ".." / ".." / "ucrt64-release" / "python" / "fsim-python.json",
    };

    for (const auto& meta : metaCandidates) {
        if (!std::filesystem::is_regular_file(meta, ec)) continue;
        try {
            std::ifstream in(meta, std::ios::binary);
            if (!in) continue;
            const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
            const core::Json doc = core::Json::parse(text, meta.string());
            const std::filesystem::path exe(doc.string("executable", ""));
            const std::filesystem::path pkgDir = meta.parent_path();
            if (!exe.empty() && std::filesystem::is_regular_file(exe, ec) &&
                std::filesystem::is_directory(pkgDir / "fsim", ec)) {
                pythonExe = exe;
                pythonPkgDir = std::filesystem::weakly_canonical(pkgDir, ec);
                return true;
            }
        } catch (...) {
        }
    }
    return false;
}

std::unique_ptr<IViewerSessionSource> ScenarioLoader::launch(const ui::ScenarioLaunchRequest& req,
                                                             const ScenarioLaunchConfig& cfg,
                                                             ui::ScenarioCard& outCard,
                                                             std::string& statusOut,
                                                             std::string& errorOut) {
    stop();

    std::string parseErr;
    if (!req.filePath.empty() && std::filesystem::is_regular_file(req.filePath)) {
        if (!ui::ScenarioHubGui::parseScenarioCard(req.filePath, outCard, &parseErr)) {
            errorOut = "invalid scenario file: " + parseErr;
            return nullptr;
        }
    } else if (!resolveScenario(req.scenarioId, cfg.scenariosDir, outCard, parseErr)) {
        errorOut = parseErr;
        return nullptr;
    }

    ++launchSeq_;
    const auto stamp = static_cast<unsigned long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    char worldBuf[96];
    std::snprintf(worldBuf, sizeof worldBuf, "hub-%s-%llu", outCard.id.c_str(), stamp ^ launchSeq_);
    std::string worldName(worldBuf);
    for (char& ch : worldName) {
        if (!((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '-' || ch == '_')) {
            ch = '-';
        }
    }
    if (worldName.size() > 48u) worldName.resize(48u);

    // Strategy 1: Launch full multi-aircraft tactical scenario via tools/arena/fsim_arena_cli.py
    activeScenarioPath_ = outCard.filePath;
    liveCarriersPath_.clear();
    std::filesystem::path pyExe, pyPkgDir;
    const auto cliPath = findArenaCli(outCard.filePath.parent_path());
    if (!cliPath.empty() && findPythonRuntime(pyExe, pyPkgDir)) {
        std::error_code tmpEc;
        const auto liveCarrierDir = std::filesystem::temp_directory_path(tmpEc);
        const auto liveCarrierFile = liveCarrierDir / (worldName + ".carriers.live.json");
        std::vector<std::string> args{
            "-B", cliPath.string(), "run", outCard.filePath.string(),
            "--publish", "--world", worldName, "--realtime",
            "--python-path", pyPkgDir.string(),
            "--live-carriers", liveCarrierFile.string(),
        };
        if (!req.weatherOverride.empty()) {
            args.push_back("--weather");
            args.push_back(req.weatherOverride);
        }
        if (!req.loadoutOverride.empty()) {
            args.push_back("--loadout");
            args.push_back(req.loadoutOverride);
        }
        if (req.recordFsrec) {
            std::filesystem::path recDir = cfg.recordingsDir.empty()
                ? (outCard.filePath.parent_path().parent_path() / "recordings")
                : cfg.recordingsDir;
            std::error_code ec;
            std::filesystem::create_directories(recDir, ec);
            const auto recFile = recDir / (worldName + ".fsrec");
            args.push_back("--record");
            args.push_back(recFile.string());
        }
        if (managedPublisher_.start(pyExe, args)) {
            publisherActive_ = true;
            liveCarriersPath_ = liveCarrierFile;
            statusOut = "已启动实时战术想定：" + outCard.titleZh;
            LOG_INFO("hub") << "launched arena scenario '" << outCard.id << "' on world '" << worldName << "'";
            return std::make_unique<LiveMirrorSessionSource>(cfg.capacity, worldName, outCard.titleZh);
        }
        LOG_WARN("hub") << "arena CLI launch failed; falling back to flightsim-demo";
    }

    // Strategy 2: Zero-Python fallback via flightsim-demo.exe configured to scenario theatre & primary aircraft
    const std::string primary = outCard.primaryAircraft.empty() ? "f16c" : outCard.primaryAircraft;
    const std::size_t count = std::clamp<std::size_t>(outCard.aircraftCount, 1u, 16u);
    std::vector<std::string> demoArgs{
        "--aircraft", primary,
        "--vehicles", std::to_string(count),
        "--workers", "0",
        "--dt", formatNumber(1.0 / 120.0),
        "--frame-skip", "2",
        "--seed", std::to_string(100u + launchSeq_),
        "--throttle", "0.75",
        "--speed", formatNumber(std::max(70.0, outCard.primaryAirspeedMs)),
        "--time-factor", "1",
        "--lat", formatNumber(outCard.centerLatDeg),
        "--lon", formatNumber(outCard.centerLonDeg),
        "--alt", formatNumber(std::max(500.0, outCard.primaryAltitudeM)),
        "--spread", "0.025",
        "--elevation", cfg.hasTerrain ? cfg.elevationUrl : std::string("none"),
        "--terrain-zoom", std::to_string(cfg.terrainZoom),
        "--tile-cache", cfg.tileCache.string(),
        cfg.offline ? "--offline" : "--online",
    };
    if (!cfg.jsbsimRoot.empty()) {
        demoArgs.push_back("--jsbsim-root");
        demoArgs.push_back(cfg.jsbsimRoot.string());
    }
    for (const auto& dir : cfg.assetDirs) {
        demoArgs.push_back("--assets");
        demoArgs.push_back(dir);
    }
#ifdef _WIN32
    const auto demoExe = platform::executableDir() / "flightsim-demo.exe";
#else
    const auto demoExe = platform::executableDir() / "flightsim-demo";
#endif
    auto runner = DemoLink::launch(demoExe, std::move(demoArgs), 1.0, false, 60.0);
    if (!runner) {
        errorOut = "failed to launch scenario publisher (both arena CLI and flightsim-demo unavailable)";
        return nullptr;
    }
    statusOut = "已启动基础飞行想定：" + outCard.titleZh + " (flightsim-demo)";
    return std::make_unique<DemoSessionSource>(std::move(runner), primary);
}

void ScenarioLoader::stop() noexcept {
    if (publisherActive_) {
        managedPublisher_.finish(2.0);
        publisherActive_ = false;
    }
    if (!liveCarriersPath_.empty()) {
        std::error_code ec;
        std::filesystem::remove(liveCarriersPath_, ec);
        liveCarriersPath_.clear();
    }
    activeScenarioPath_.clear();
}

bool ScenarioLoader::hasManagedPublisher() noexcept {
    if (!publisherActive_) return false;
    int exitCode = 0;
    if (!managedPublisher_.alive(exitCode)) {
        publisherActive_ = false;
        return false;
    }
    return true;
}

namespace {

void readDoubleArray(const core::Json& node, double* out, std::size_t count) noexcept {
    if (!node.isArray()) return;
    const auto& arr = node.asArray();
    for (std::size_t i = 0; i < count && i < arr.size(); ++i) {
        if (arr[i].isNumber()) out[i] = arr[i].asNumber();
    }
}

void orthonormalizeRotation(double R[9]) noexcept {
    // Columns 0, 1, 2 of row-major 3x3 matrix
    auto normCol = [&](int c) {
        const double len = std::sqrt(R[0 * 3 + c] * R[0 * 3 + c] +
                                     R[1 * 3 + c] * R[1 * 3 + c] +
                                     R[2 * 3 + c] * R[2 * 3 + c]);
        if (len > 1e-9) {
            R[0 * 3 + c] /= len;
            R[1 * 3 + c] /= len;
            R[2 * 3 + c] /= len;
        }
    };
    normCol(0);
    const double d01 = R[0] * R[1] + R[3] * R[4] + R[6] * R[7];
    R[1] -= d01 * R[0];
    R[4] -= d01 * R[3];
    R[7] -= d01 * R[6];
    normCol(1);
    R[2] = R[3] * R[7] - R[6] * R[4];
    R[5] = R[6] * R[1] - R[0] * R[7];
    R[8] = R[0] * R[4] - R[3] * R[1];
    normCol(2);
}

void resolveCarrierPlaybackGeometry(effects::CarrierState& st, const core::Json& cNode,
                                    const std::string& fallbackName = "CVN-78") {
    std::string rawName = cNode.string("name", "");
    if (rawName.empty()) rawName = cNode.string("id", "");
    st.name = rawName.empty() ? fallbackName : rawName;

    effects::CarrierClass cls = effects::CarrierClass::FordCvn78;
    if (!effects::tryResolveCarrierClass(st.name, cls)) {
        cls = effects::CarrierClass::FordCvn78;
    }
    st.geometry = effects::makeCarrierGeometry(cls);

    // Honor explicit geometry overrides if authored in JSON sidecar/scenario
    if (cNode.has("deck_height_msl_m")) st.geometry.deckHeightMslM = cNode.number("deck_height_msl_m", st.geometry.deckHeightMslM);
    if (cNode.has("angled_deck_deg")) st.geometry.angledDeckDeg = cNode.number("angled_deck_deg", st.geometry.angledDeckDeg);
    if (cNode.has("length_m")) st.geometry.lengthM = cNode.number("length_m", st.geometry.lengthM);
    if (cNode.has("flight_deck_width_m")) st.geometry.flightDeckWidthM = cNode.number("flight_deck_width_m", st.geometry.flightDeckWidthM);
}

double lerpAngleRad(double a0, double a1, double alpha) noexcept {
    constexpr double kTwoPi = 2.0 * effects::carrier_math::kPi;
    double d = std::fmod(a1 - a0 + effects::carrier_math::kPi, kTwoPi);
    if (d < 0.0) d += kTwoPi;
    d -= effects::carrier_math::kPi;
    return a0 + d * alpha;
}

} // namespace

bool CarrierPlaybackTrack::loadSidecar(const std::filesystem::path& fsrecPath) {
    clear();
    if (fsrecPath.empty()) return false;
    std::error_code ec;
    std::filesystem::path sidecar = fsrecPath;
    sidecar += ".carriers.json";
    if (!std::filesystem::is_regular_file(sidecar, ec)) {
        sidecar = fsrecPath;
        sidecar.replace_extension(".carriers.json");
        if (!std::filesystem::is_regular_file(sidecar, ec)) return false;
    }

    try {
        std::ifstream in(sidecar, std::ios::binary);
        if (!in) return false;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, sidecar.string());
        const core::Json& framesNode = doc.child("frames");
        if (!framesNode.isArray()) return false;

        frames_.reserve(framesNode.asArray().size());
        for (const auto& fNode : framesNode.asArray()) {
            if (!fNode.isObject()) continue;
            Frame fr{};
            fr.simTimeS = fNode.number("t", 0.0);

            const core::Json& cArr = fNode.child("carriers");
            if (cArr.isArray()) {
                for (const auto& cNode : cArr.asArray()) {
                    if (!cNode.isObject()) continue;
                    effects::CarrierState st{};
                    st.id = static_cast<effects::CarrierId>(std::max(1.0, cNode.number("id", 1.0)));
                    resolveCarrierPlaybackGeometry(st, cNode);
                    st.simTimeS = fr.simTimeS;
                    st.latitudeRad = cNode.number("lat_rad", 0.0);
                    st.longitudeRad = cNode.number("lon_rad", 0.0);
                    st.altitudeMslM = cNode.number("alt_m", 0.0);
                    st.rollRad = cNode.number("roll_rad", 0.0);
                    st.pitchRad = cNode.number("pitch_rad", 0.0);
                    st.yawRad = cNode.number("yaw_rad", 0.0);
                    st.steadyHeadingRad = cNode.number("steady_heading_rad", st.yawRad);
                    st.steadySpeedMs = cNode.number("speed_ms", cNode.number("steady_speed_ms", 12.0));
                    st.seaState = static_cast<int>(cNode.number("sea_state", 0.0));
                    effects::carrier_math::eulerToRotationShipToNed(st.rollRad, st.pitchRad, st.yawRad, st.rotationShipToNed);
                    readDoubleArray(cNode.child("pos_ecef"), st.positionEcef, 3u);
                    readDoubleArray(cNode.child("rot_ship_to_ecef"), st.rotationShipToEcef, 9u);
                    orthonormalizeRotation(st.rotationShipToEcef);
                    fr.carriers.push_back(st);
                }
            }

            const core::Json& oArr = fNode.child("overlays");
            if (oArr.isArray()) {
                for (const auto& oNode : oArr.asArray()) {
                    if (!oNode.isObject()) continue;
                    effects::CarrierVisualOverlayState ov{};
                    ov.carrierId = static_cast<effects::CarrierId>(std::max(1.0, oNode.number("carrier_id", 1.0)));
                    ov.meatballNorm = oNode.number("meatball", 0.0);
                    ov.waveOffLights = oNode.boolean("wave_off", false);
                    ov.cutLights = oNode.boolean("cut", false);
                    const core::Json& we = oNode.child("wire_engaged");
                    if (we.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < we.asArray().size(); ++i) {
                            if (we.asArray()[i].isBool()) ov.wireEngaged[i] = we.asArray()[i].asBool();
                        }
                    }
                    const core::Json& wh = oNode.child("wire_hook_local");
                    if (wh.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wh.asArray().size(); ++i) {
                            readDoubleArray(wh.asArray()[i], ov.wireHookShipLocal[i].data(), 3u);
                        }
                    }
                    const core::Json& wt = oNode.child("wire_tension_n");
                    if (wt.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wt.asArray().size(); ++i) {
                            if (wt.asArray()[i].isNumber()) ov.wireTensionN[i] = wt.asArray()[i].asNumber();
                        }
                    }
                    const core::Json& cf = oNode.child("cat_firing");
                    if (cf.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cf.asArray().size(); ++i) {
                            if (cf.asArray()[i].isBool()) ov.catapultFiring[i] = cf.asArray()[i].asBool();
                        }
                    }
                    const core::Json& cp = oNode.child("cat_progress");
                    if (cp.isArray()) {
                        for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cp.asArray().size(); ++i) {
                            if (cp.asArray()[i].isNumber()) ov.catapultShuttleProgress[i] = cp.asArray()[i].asNumber();
                        }
                    }
                    fr.overlays.push_back(ov);
                }
            }

            const core::Json& hArr = fNode.child("hooks");
            if (hArr.isArray()) {
                for (const auto& hNode : hArr.asArray()) {
                    if (!hNode.isObject()) continue;
                    HookSample hs{};
                    hs.slot = static_cast<std::size_t>(std::max(0.0, hNode.number("slot", 0.0)));
                    hs.deployed01 = std::clamp(hNode.number("deployed", 0.0), 0.0, 1.0);
                    fr.hooks.push_back(hs);
                }
            }

            frames_.push_back(std::move(fr));
        }
        std::sort(frames_.begin(), frames_.end(), [](const Frame& a, const Frame& b) {
            return a.simTimeS < b.simTimeS;
        });
        if (!frames_.empty()) {
            LOG_INFO("viewer") << "loaded carrier playback sidecar '" << sidecar.filename().string()
                               << "' (" << frames_.size() << " keyframes)";
            return true;
        }
    } catch (const std::exception& ex) {
        LOG_WARN("viewer") << "failed to parse carrier sidecar '" << sidecar.string() << "': " << ex.what();
    }
    return false;
}

bool CarrierPlaybackTrack::loadScenarioCarriers(const std::filesystem::path& scenarioJsonPath) {
    clear();
    std::error_code ec;
    if (scenarioJsonPath.empty() || !std::filesystem::is_regular_file(scenarioJsonPath, ec)) return false;

    try {
        std::ifstream in(scenarioJsonPath, std::ios::binary);
        if (!in) return false;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, scenarioJsonPath.string());
        const core::Json& cArr = doc.child("carriers");
        if (!cArr.isArray() || cArr.asArray().empty()) return false;

        Frame fr{};
        fr.simTimeS = 0.0;
        effects::CarrierId nextId = 1;
        for (const auto& cNode : cArr.asArray()) {
            if (!cNode.isObject()) continue;
            effects::CarrierState st{};
            st.id = nextId++;
            resolveCarrierPlaybackGeometry(st, cNode);
            st.latitudeRad = cNode.number("latitude_deg", 0.0) * effects::carrier_math::kDegToRad;
            st.longitudeRad = cNode.number("longitude_deg", 0.0) * effects::carrier_math::kDegToRad;
            st.altitudeMslM = cNode.number("altitude_msl_m", 0.0);
            st.steadyHeadingRad = cNode.number("heading_deg", 0.0) * effects::carrier_math::kDegToRad;
            st.yawRad = st.steadyHeadingRad;
            st.steadySpeedMs = cNode.number("speed_ms", 0.0);
            st.seaState = static_cast<int>(cNode.number("sea_state", 0.0));
            effects::carrier_math::geodeticToEcef(st.latitudeRad, st.longitudeRad, st.altitudeMslM, st.positionEcef);
            double rNedToEcef[9];
            effects::carrier_math::nedToEcefMatrix(st.latitudeRad, st.longitudeRad, rNedToEcef);
            effects::carrier_math::eulerToRotationShipToNed(0.0, 0.0, st.yawRad, st.rotationShipToNed);
            effects::carrier_math::mulMat3(rNedToEcef, st.rotationShipToNed, st.rotationShipToEcef);
            fr.carriers.push_back(st);

            effects::CarrierVisualOverlayState ov{};
            ov.carrierId = st.id;
            fr.overlays.push_back(ov);
        }
        if (!fr.carriers.empty()) {
            frames_.push_back(std::move(fr));
            return true;
        }
    } catch (const std::exception& ex) {
        LOG_WARN("viewer") << "failed to parse scenario carriers from '" << scenarioJsonPath.string() << "': " << ex.what();
    }
    return false;
}

bool CarrierPlaybackTrack::pollLiveCarriers(const std::filesystem::path& liveCarriersJsonPath) {
    std::error_code ec;
    if (liveCarriersJsonPath.empty() || !std::filesystem::is_regular_file(liveCarriersJsonPath, ec)) return false;
    try {
        std::ifstream in(liveCarriersJsonPath, std::ios::binary);
        if (!in) return false;
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        if (text.empty()) return false;
        const core::Json doc = core::Json::parse(text, liveCarriersJsonPath.string());
        const core::Json& framesNode = doc.child("frames");
        if (!framesNode.isArray() || framesNode.asArray().empty()) return false;
        const auto& fNode = framesNode.asArray().back();
        if (!fNode.isObject()) return false;

        Frame fr{};
        fr.simTimeS = fNode.number("t", 0.0);
        const core::Json& cArr = fNode.child("carriers");
        if (cArr.isArray()) {
            for (const auto& cNode : cArr.asArray()) {
                if (!cNode.isObject()) continue;
                effects::CarrierState st{};
                st.id = static_cast<effects::CarrierId>(std::max(1.0, cNode.number("id", 1.0)));
                resolveCarrierPlaybackGeometry(st, cNode);
                st.simTimeS = fr.simTimeS;
                st.latitudeRad = cNode.number("lat_rad", 0.0);
                st.longitudeRad = cNode.number("lon_rad", 0.0);
                st.altitudeMslM = cNode.number("alt_m", 0.0);
                st.rollRad = cNode.number("roll_rad", 0.0);
                st.pitchRad = cNode.number("pitch_rad", 0.0);
                st.yawRad = cNode.number("yaw_rad", 0.0);
                st.steadyHeadingRad = cNode.number("steady_heading_rad", st.yawRad);
                st.steadySpeedMs = cNode.number("speed_ms", cNode.number("steady_speed_ms", 12.0));
                st.seaState = static_cast<int>(cNode.number("sea_state", 0.0));
                effects::carrier_math::eulerToRotationShipToNed(st.rollRad, st.pitchRad, st.yawRad, st.rotationShipToNed);
                readDoubleArray(cNode.child("pos_ecef"), st.positionEcef, 3u);
                readDoubleArray(cNode.child("rot_ship_to_ecef"), st.rotationShipToEcef, 9u);
                orthonormalizeRotation(st.rotationShipToEcef);
                fr.carriers.push_back(st);
            }
        }
        const core::Json& oArr = fNode.child("overlays");
        if (oArr.isArray()) {
            for (const auto& oNode : oArr.asArray()) {
                if (!oNode.isObject()) continue;
                effects::CarrierVisualOverlayState ov{};
                ov.carrierId = static_cast<effects::CarrierId>(std::max(1.0, oNode.number("carrier_id", 1.0)));
                ov.meatballNorm = oNode.number("meatball", 0.0);
                ov.waveOffLights = oNode.boolean("wave_off", false);
                ov.cutLights = oNode.boolean("cut", false);
                const core::Json& we = oNode.child("wire_engaged");
                if (we.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < we.asArray().size(); ++i) {
                        if (we.asArray()[i].isBool()) ov.wireEngaged[i] = we.asArray()[i].asBool();
                    }
                }
                const core::Json& wh = oNode.child("wire_hook_local");
                if (wh.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wh.asArray().size(); ++i) {
                        readDoubleArray(wh.asArray()[i], ov.wireHookShipLocal[i].data(), 3u);
                    }
                }
                const core::Json& wt = oNode.child("wire_tension_n");
                if (wt.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kWireCount && i < wt.asArray().size(); ++i) {
                        if (wt.asArray()[i].isNumber()) ov.wireTensionN[i] = wt.asArray()[i].asNumber();
                    }
                }
                const core::Json& cf = oNode.child("cat_firing");
                if (cf.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cf.asArray().size(); ++i) {
                        if (cf.asArray()[i].isBool()) ov.catapultFiring[i] = cf.asArray()[i].asBool();
                    }
                }
                const core::Json& cp = oNode.child("cat_progress");
                if (cp.isArray()) {
                    for (std::size_t i = 0; i < effects::CarrierGeometry::kCatapultCount && i < cp.asArray().size(); ++i) {
                        if (cp.asArray()[i].isNumber()) ov.catapultShuttleProgress[i] = cp.asArray()[i].asNumber();
                    }
                }
                fr.overlays.push_back(ov);
            }
        }
        const core::Json& hArr = fNode.child("hooks");
        if (hArr.isArray()) {
            for (const auto& hNode : hArr.asArray()) {
                if (!hNode.isObject()) continue;
                HookSample hs{};
                hs.slot = static_cast<std::size_t>(std::max(0.0, hNode.number("slot", 0.0)));
                hs.deployed01 = std::clamp(hNode.number("deployed", 0.0), 0.0, 1.0);
                fr.hooks.push_back(hs);
            }
        }
        if (!fr.carriers.empty()) {
            frames_.clear();
            frames_.push_back(std::move(fr));
            return true;
        }
    } catch (...) {
    }
    return false;
}

void CarrierPlaybackTrack::sample(double simTimeS,
                                  std::vector<effects::CarrierState>& carriersOut,
                                  std::vector<effects::CarrierVisualOverlayState>& overlaysOut,
                                  std::vector<HookSample>& hooksOut) const {
    carriersOut.clear();
    overlaysOut.clear();
    hooksOut.clear();
    if (frames_.empty()) return;

    if (frames_.size() == 1u || simTimeS <= frames_.front().simTimeS) {
        carriersOut = frames_.front().carriers;
        overlaysOut = frames_.front().overlays;
        hooksOut = frames_.front().hooks;
        return;
    }
    if (simTimeS >= frames_.back().simTimeS) {
        carriersOut = frames_.back().carriers;
        overlaysOut = frames_.back().overlays;
        hooksOut = frames_.back().hooks;
        return;
    }

    const auto it = std::upper_bound(frames_.begin(), frames_.end(), simTimeS,
                                     [](double t, const Frame& f) { return t < f.simTimeS; });
    const Frame& f1 = *it;
    const Frame& f0 = *(it - 1);
    const double span = std::max(f1.simTimeS - f0.simTimeS, 1e-6);
    const double alpha = std::clamp((simTimeS - f0.simTimeS) / span, 0.0, 1.0);

    carriersOut = f0.carriers;
    for (std::size_t i = 0; i < carriersOut.size() && i < f1.carriers.size(); ++i) {
        if (carriersOut[i].id != f1.carriers[i].id) continue;
        carriersOut[i].latitudeRad = f0.carriers[i].latitudeRad * (1.0 - alpha) + f1.carriers[i].latitudeRad * alpha;
        carriersOut[i].longitudeRad = f0.carriers[i].longitudeRad * (1.0 - alpha) + f1.carriers[i].longitudeRad * alpha;
        carriersOut[i].altitudeMslM = f0.carriers[i].altitudeMslM * (1.0 - alpha) + f1.carriers[i].altitudeMslM * alpha;
        carriersOut[i].rollRad = f0.carriers[i].rollRad * (1.0 - alpha) + f1.carriers[i].rollRad * alpha;
        carriersOut[i].pitchRad = f0.carriers[i].pitchRad * (1.0 - alpha) + f1.carriers[i].pitchRad * alpha;
        carriersOut[i].yawRad = lerpAngleRad(f0.carriers[i].yawRad, f1.carriers[i].yawRad, alpha);
        effects::carrier_math::eulerToRotationShipToNed(
            carriersOut[i].rollRad, carriersOut[i].pitchRad, carriersOut[i].yawRad,
            carriersOut[i].rotationShipToNed);
        for (int k = 0; k < 3; ++k) {
            carriersOut[i].positionEcef[k] =
                f0.carriers[i].positionEcef[k] * (1.0 - alpha) + f1.carriers[i].positionEcef[k] * alpha;
        }
        for (int k = 0; k < 9; ++k) {
            carriersOut[i].rotationShipToEcef[k] =
                f0.carriers[i].rotationShipToEcef[k] * (1.0 - alpha) + f1.carriers[i].rotationShipToEcef[k] * alpha;
        }
        orthonormalizeRotation(carriersOut[i].rotationShipToEcef);
        carriersOut[i].simTimeS = simTimeS;
    }

    overlaysOut = f0.overlays;
    for (std::size_t i = 0; i < overlaysOut.size() && i < f1.overlays.size(); ++i) {
        if (overlaysOut[i].carrierId != f1.overlays[i].carrierId) continue;
        overlaysOut[i].meatballNorm =
            f0.overlays[i].meatballNorm * (1.0 - alpha) + f1.overlays[i].meatballNorm * alpha;
        for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
            if (f0.overlays[i].wireEngaged[w] && f1.overlays[i].wireEngaged[w]) {
                for (std::size_t k = 0; k < 3u; ++k) {
                    overlaysOut[i].wireHookShipLocal[w][k] =
                        f0.overlays[i].wireHookShipLocal[w][k] * (1.0 - alpha) +
                        f1.overlays[i].wireHookShipLocal[w][k] * alpha;
                }
                overlaysOut[i].wireTensionN[w] =
                    f0.overlays[i].wireTensionN[w] * (1.0 - alpha) + f1.overlays[i].wireTensionN[w] * alpha;
            }
        }
        for (std::size_t c = 0; c < effects::CarrierGeometry::kCatapultCount; ++c) {
            if (f0.overlays[i].catapultFiring[c] && f1.overlays[i].catapultFiring[c]) {
                overlaysOut[i].catapultShuttleProgress[c] =
                    f0.overlays[i].catapultShuttleProgress[c] * (1.0 - alpha) +
                    f1.overlays[i].catapultShuttleProgress[c] * alpha;
            }
        }
    }

    hooksOut = f0.hooks;
    for (std::size_t i = 0; i < hooksOut.size() && i < f1.hooks.size(); ++i) {
        if (hooksOut[i].slot == f1.hooks[i].slot) {
            hooksOut[i].deployed01 =
                f0.hooks[i].deployed01 * (1.0 - alpha) + f1.hooks[i].deployed01 * alpha;
        }
    }
}

} // namespace fsim::app
