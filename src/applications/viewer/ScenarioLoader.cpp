#include "applications/viewer/ScenarioLoader.h"

#include "applications/viewer/DemoLink.h"
#include "applications/viewer/DemoSessionSource.h"
#include "applications/viewer/LiveMirrorSessionSource.h"
#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Paths.h"

#include <algorithm>
#include <chrono>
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
    std::filesystem::path pyExe, pyPkgDir;
    const auto cliPath = findArenaCli(outCard.filePath.parent_path());
    if (!cliPath.empty() && findPythonRuntime(pyExe, pyPkgDir)) {
        std::vector<std::string> args{
            "-B", cliPath.string(), "run", outCard.filePath.string(),
            "--publish", "--world", worldName, "--realtime",
            "--python-path", pyPkgDir.string(),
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

} // namespace fsim::app
