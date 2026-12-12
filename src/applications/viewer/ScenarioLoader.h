#pragma once

#include "applications/viewer/SessionSource.h"
#include "fsim/Carrier.h"
#include "foundation/core/Json.h"
#include "foundation/core/Log.h"
#include "foundation/platform/Process.h"
#include "visualization/ui/ScenarioHubGui.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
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
    static constexpr std::size_t kMaxLiveFrames = 128u;
    static constexpr double kMaxLiveExtrapolationS = 0.50;

    struct HookSample {
        std::size_t slot = 0;
        double deployed01 = 0.0;
    };
    struct Frame {
        double simTimeS = 0.0;
        std::vector<effects::CarrierState> carriers;
        std::vector<effects::CarrierVisualOverlayState> overlays;
        std::vector<HookSample> hooks;
        std::vector<std::uint8_t> carrierHasVelocityNed;
    };

    void clear() noexcept {
        frames_.clear();
        isLiveStream_ = false;
    }
    bool empty() const noexcept { return frames_.empty(); }
    std::size_t frameCount() const noexcept { return frames_.size(); }

    /// Load companion `<fsrecPath>.carriers.json` if present; returns true if loaded with >= 1 frame.
    inline bool loadSidecar(const std::filesystem::path& fsrecPath);
    /// Load static/initial carrier poses from a declarative `fsim.scenario.v1` JSON `carriers` array.
    inline bool loadScenarioCarriers(const std::filesystem::path& scenarioJsonPath);
    /// Poll the latest authoritative live carrier snapshot JSON written by `fsim_arena_cli.py --live-carriers`
    /// or `scenario_runner.py --live-carriers`, monotonically merging frames into the rolling playback buffer.
    inline bool pollLiveCarriers(const std::filesystem::path& liveCarriersJsonPath);
    /// Pure file-read + JSON parse helper safe to execute on a background thread (zero main-thread NTFS/JSON stalls).
    static inline bool parseLiveCarriersFile(const std::filesystem::path& liveCarriersJsonPath,
                                             std::vector<Frame>& outDeduped);
    /// Fast main-thread ingestion of pre-parsed deduplicated live carrier frames (~2 us, zero disk I/O).
    inline bool ingestLiveFrames(std::vector<Frame>&& deduped);

    /// Sample (interpolated when keyframed, and smoothly dead-reckoned across bounded live leads)
    /// carrier poses, wire/catapult/IFLOLS overlays, and aircraft tailhooks.
    inline void sample(double simTimeS,
                       std::vector<effects::CarrierState>& carriersOut,
                       std::vector<effects::CarrierVisualOverlayState>& overlaysOut,
                       std::vector<HookSample>& hooksOut) const;

private:
    std::vector<Frame> frames_;
    bool isLiveStream_ = false;
};

namespace carrier_track_detail {

inline void readDoubleArray(const core::Json& node, double* out, std::size_t count) noexcept {
    if (!node.isArray()) return;
    const auto& arr = node.asArray();
    for (std::size_t i = 0; i < count && i < arr.size(); ++i) {
        if (arr[i].isNumber()) out[i] = arr[i].asNumber();
    }
}

inline void orthonormalizeRotation(double R[9]) noexcept {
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

inline void resolveCarrierPlaybackGeometry(effects::CarrierState& st, const core::Json& cNode,
                                           const std::string& fallbackName = "CVN-78") {
    std::string rawName = cNode.string("name", "");
    if (rawName.empty()) rawName = cNode.string("id", "");
    st.name = rawName.empty() ? fallbackName : rawName;

    effects::CarrierClass cls = effects::CarrierClass::FordCvn78;
    if (!effects::tryResolveCarrierClass(st.name, cls)) {
        cls = effects::CarrierClass::FordCvn78;
    }
    st.geometry = effects::makeCarrierGeometry(cls);

    if (cNode.has("deck_height_msl_m")) st.geometry.deckHeightMslM = cNode.number("deck_height_msl_m", st.geometry.deckHeightMslM);
    if (cNode.has("angled_deck_deg")) st.geometry.angledDeckDeg = cNode.number("angled_deck_deg", st.geometry.angledDeckDeg);
    if (cNode.has("length_m")) st.geometry.lengthM = cNode.number("length_m", st.geometry.lengthM);
    if (cNode.has("flight_deck_width_m")) st.geometry.flightDeckWidthM = cNode.number("flight_deck_width_m", st.geometry.flightDeckWidthM);
}

inline double lerpAngleRad(double a0, double a1, double alpha) noexcept {
    constexpr double kTwoPi = 2.0 * effects::carrier_math::kPi;
    double d = std::fmod(a1 - a0 + effects::carrier_math::kPi, kTwoPi);
    if (d < 0.0) d += kTwoPi;
    d -= effects::carrier_math::kPi;
    return a0 + d * alpha;
}

inline bool parseCarrierFrameNode(const core::Json& fNode, CarrierPlaybackTrack::Frame& fr) {
    if (!fNode.isObject()) return false;
    fr = CarrierPlaybackTrack::Frame{};
    fr.simTimeS = fNode.number("t", 0.0);
    if (!std::isfinite(fr.simTimeS)) return false;

    const core::Json& cArr = fNode.child("carriers");
    if (cArr.isArray()) {
        fr.carriers.reserve(cArr.asArray().size());
        fr.carrierHasVelocityNed.reserve(cArr.asArray().size());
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
            static constexpr double kDefaultHs[7] = {0.0, 0.10, 0.30, 0.88, 1.88, 3.25, 5.00};
            st.significantWaveHeightM = cNode.number(
                "significant_wave_height_m", kDefaultHs[std::clamp(st.seaState, 0, 6)]);
            st.foulDeck = cNode.boolean("foul_deck", false);
            st.heaveDownM = -st.altitudeMslM;
            st.commandedHeadingRad = cNode.number("cmd_heading_rad", st.steadyHeadingRad);
            st.commandedSpeedMs = cNode.number("cmd_speed_ms", st.steadySpeedMs);
            st.rudderAngleRad = cNode.number("rudder_rad", 0.0);
            st.yawRateRadS = cNode.number("yaw_rate_rad_s", 0.0);
            st.turnHeelRad = cNode.number("turn_heel_rad", 0.0);
            const double defMaxSpd = (st.geometry.carrierClass == effects::CarrierClass::Type001LiaoningCv16 ||
                                      st.geometry.carrierClass == effects::CarrierClass::Type002ShandongCv17) ? 15.5 : 16.3;
            const double uRatio = std::clamp(st.steadySpeedMs / defMaxSpd, 0.0, 1.0);
            st.shaftPowerFraction = cNode.number("shaft_power_frac", uRatio * uRatio * uRatio);
            double defDisp = 100000.0;
            if (st.geometry.carrierClass == effects::CarrierClass::FordCvn78) defDisp = 101600.0;
            else if (st.geometry.carrierClass == effects::CarrierClass::Type003FujianCv18) defDisp = 85000.0;
            else if (st.geometry.carrierClass == effects::CarrierClass::Type001LiaoningCv16 ||
                     st.geometry.carrierClass == effects::CarrierClass::Type002ShandongCv17) defDisp = 65000.0;
            st.displacementTonnes = cNode.number("displacement_t", defDisp);
            st.ambientWindSpeedMs = cNode.number("wind_speed_ms", 0.0);
            st.ambientWindFromDeg = cNode.number("wind_from_deg", 0.0);
            const double wFromRad = st.ambientWindFromDeg * effects::carrier_math::kDegToRad;
            const double ambN = -st.ambientWindSpeedMs * std::cos(wFromRad);
            const double ambE = -st.ambientWindSpeedMs * std::sin(wFromRad);
            const double cH = std::cos(st.steadyHeadingRad), sH = std::sin(st.steadyHeadingRad);
            const double defaultWodN = ambN - st.steadySpeedMs * cH;
            const double defaultWodE = ambE - st.steadySpeedMs * sH;
            st.windOverDeckHeadMs = cNode.number("wod_head_ms", -(defaultWodN * cH + defaultWodE * sH));
            st.windOverDeckCrossMs = cNode.number("wod_cross_ms", -(-defaultWodN * sH + defaultWodE * cH));
            effects::carrier_math::eulerToRotationShipToNed(st.rollRad, st.pitchRad, st.yawRad, st.rotationShipToNed);

            bool hasPosEcef = false;
            if (cNode.has("pos_ecef") && cNode.child("pos_ecef").isArray() &&
                cNode.child("pos_ecef").asArray().size() >= 3u) {
                readDoubleArray(cNode.child("pos_ecef"), st.positionEcef, 3u);
                const double r2 = st.positionEcef[0] * st.positionEcef[0] +
                                  st.positionEcef[1] * st.positionEcef[1] +
                                  st.positionEcef[2] * st.positionEcef[2];
                hasPosEcef = std::isfinite(r2) && r2 > 1.0;
            }
            if (!hasPosEcef) {
                effects::carrier_math::geodeticToEcef(st.latitudeRad, st.longitudeRad, st.altitudeMslM, st.positionEcef);
            }

            bool hasRotEcef = false;
            if (cNode.has("rot_ship_to_ecef") && cNode.child("rot_ship_to_ecef").isArray() &&
                cNode.child("rot_ship_to_ecef").asArray().size() >= 9u) {
                readDoubleArray(cNode.child("rot_ship_to_ecef"), st.rotationShipToEcef, 9u);
                double norm2 = 0.0;
                for (int k = 0; k < 9; ++k) norm2 += st.rotationShipToEcef[k] * st.rotationShipToEcef[k];
                if (std::isfinite(norm2) && norm2 > 0.5) {
                    orthonormalizeRotation(st.rotationShipToEcef);
                    hasRotEcef = true;
                }
            }
            if (!hasRotEcef) {
                double rNedToEcef[9];
                effects::carrier_math::nedToEcefMatrix(st.latitudeRad, st.longitudeRad, rNedToEcef);
                effects::carrier_math::mulMat3(rNedToEcef, st.rotationShipToNed, st.rotationShipToEcef);
            }

            bool hasVelNed = false;
            if (cNode.has("vel_ned_ms")) {
                const core::Json& vNode = cNode.child("vel_ned_ms");
                if (vNode.isArray() && vNode.asArray().size() >= 3u &&
                    vNode.asArray()[0].isNumber() && vNode.asArray()[1].isNumber() && vNode.asArray()[2].isNumber()) {
                    const double vn = vNode.asArray()[0].asNumber();
                    const double ve = vNode.asArray()[1].asNumber();
                    const double vd = vNode.asArray()[2].asNumber();
                    if (std::isfinite(vn) && std::isfinite(ve) && std::isfinite(vd)) {
                        st.velocityNedMs[0] = vn;
                        st.velocityNedMs[1] = ve;
                        st.velocityNedMs[2] = vd;
                        double rNedToEcef[9];
                        effects::carrier_math::nedToEcefMatrix(st.latitudeRad, st.longitudeRad, rNedToEcef);
                        effects::carrier_math::mulMat3Vec(rNedToEcef, st.velocityNedMs, st.velocityEcefMs);
                        hasVelNed = true;
                    }
                }
            }

            fr.carriers.push_back(std::move(st));
            fr.carrierHasVelocityNed.push_back(hasVelNed ? 1u : 0u);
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
            CarrierPlaybackTrack::HookSample hs{};
            hs.slot = static_cast<std::size_t>(std::max(0.0, hNode.number("slot", 0.0)));
            hs.deployed01 = std::clamp(hNode.number("deployed", 0.0), 0.0, 1.0);
            fr.hooks.push_back(hs);
        }
    }

    return true;
}

inline const effects::CarrierState* findCarrierById(const std::vector<effects::CarrierState>& carriers,
                                                    std::size_t hintIdx,
                                                    effects::CarrierId id) noexcept {
    if (hintIdx < carriers.size() && carriers[hintIdx].id == id) return &carriers[hintIdx];
    for (const auto& c : carriers) {
        if (c.id == id) return &c;
    }
    return nullptr;
}

} // namespace carrier_track_detail

inline bool CarrierPlaybackTrack::loadSidecar(const std::filesystem::path& fsrecPath) {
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
            Frame fr{};
            if (carrier_track_detail::parseCarrierFrameNode(fNode, fr)) {
                frames_.push_back(std::move(fr));
            }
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

inline bool CarrierPlaybackTrack::loadScenarioCarriers(const std::filesystem::path& scenarioJsonPath) {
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
            carrier_track_detail::resolveCarrierPlaybackGeometry(st, cNode);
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
            fr.carrierHasVelocityNed.push_back(0u);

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

inline bool CarrierPlaybackTrack::parseLiveCarriersFile(const std::filesystem::path& liveCarriersJsonPath,
                                                        std::vector<Frame>& outDeduped) {
    outDeduped.clear();
    std::error_code ec;
    if (liveCarriersJsonPath.empty() || !std::filesystem::is_regular_file(liveCarriersJsonPath, ec)) return false;
    try {
        std::ifstream in(liveCarriersJsonPath, std::ios::binary | std::ios::ate);
        if (!in) return false;
        const std::streamoff sz = in.tellg();
        if (sz <= 0 || sz > 32 * 1024 * 1024) return false;
        std::string text(static_cast<std::size_t>(sz), '\0');
        in.seekg(0, std::ios::beg);
        if (!in.read(text.data(), sz)) return false;
        const core::Json doc = core::Json::parse(text, liveCarriersJsonPath.string());
        const core::Json& framesNode = doc.child("frames");
        if (!framesNode.isArray() || framesNode.asArray().empty()) return false;

        std::vector<Frame> incoming;
        incoming.reserve(framesNode.asArray().size());
        for (const auto& fNode : framesNode.asArray()) {
            Frame fr{};
            if (carrier_track_detail::parseCarrierFrameNode(fNode, fr) && !fr.carriers.empty()) {
                incoming.push_back(std::move(fr));
            }
        }
        if (incoming.empty()) return false;

        std::stable_sort(incoming.begin(), incoming.end(), [](const Frame& a, const Frame& b) {
            return a.simTimeS < b.simTimeS;
        });

        outDeduped.reserve(incoming.size());
        for (auto& fr : incoming) {
            if (!outDeduped.empty() && fr.simTimeS <= outDeduped.back().simTimeS + 1e-6) {
                outDeduped.back() = std::move(fr);
            } else {
                outDeduped.push_back(std::move(fr));
            }
        }
        return !outDeduped.empty();
    } catch (...) {
    }
    return false;
}

inline bool CarrierPlaybackTrack::ingestLiveFrames(std::vector<Frame>&& deduped) {
    if (deduped.empty()) return false;
    if (!isLiveStream_) {
        frames_.clear();
        isLiveStream_ = true;
    } else if (!frames_.empty() && deduped.back().simTimeS + 0.5 < frames_.back().simTimeS) {
        frames_.clear();
    }

    if (frames_.empty()) {
        frames_ = std::move(deduped);
    } else {
        for (auto& fr : deduped) {
            if (fr.simTimeS > frames_.back().simTimeS + 1e-6) {
                frames_.push_back(std::move(fr));
            }
        }
    }

    if (frames_.size() > kMaxLiveFrames) {
        const std::size_t excess = frames_.size() - kMaxLiveFrames;
        frames_.erase(frames_.begin(), frames_.begin() + static_cast<std::ptrdiff_t>(excess));
    }

    return !frames_.empty();
}

inline bool CarrierPlaybackTrack::pollLiveCarriers(const std::filesystem::path& liveCarriersJsonPath) {
    std::vector<Frame> deduped;
    if (!parseLiveCarriersFile(liveCarriersJsonPath, deduped)) return false;
    return ingestLiveFrames(std::move(deduped));
}

inline void CarrierPlaybackTrack::sample(double simTimeS,
                                         std::vector<effects::CarrierState>& carriersOut,
                                         std::vector<effects::CarrierVisualOverlayState>& overlaysOut,
                                         std::vector<HookSample>& hooksOut) const {
    carriersOut.clear();
    overlaysOut.clear();
    hooksOut.clear();
    if (frames_.empty()) return;

    if (simTimeS <= frames_.front().simTimeS) {
        carriersOut = frames_.front().carriers;
        overlaysOut = frames_.front().overlays;
        hooksOut = frames_.front().hooks;
        return;
    }

    if (simTimeS >= frames_.back().simTimeS) {
        const Frame& last = frames_.back();
        carriersOut = last.carriers;
        overlaysOut = last.overlays;
        hooksOut = last.hooks;
        const double rawDt = simTimeS - last.simTimeS;
        if (rawDt > 0.0 && std::isfinite(rawDt)) {
            const double dt = std::min(rawDt, kMaxLiveExtrapolationS);
            const Frame* prev = (frames_.size() >= 2u) ? &frames_[frames_.size() - 2u] : nullptr;
            const double span = prev ? (last.simTimeS - prev->simTimeS) : 0.0;
            for (std::size_t i = 0; i < carriersOut.size(); ++i) {
                auto& c = carriersOut[i];
                double velNed[3] = {0.0, 0.0, 0.0};
                bool hasVel = false;
                if (i < last.carrierHasVelocityNed.size() && last.carrierHasVelocityNed[i] != 0u) {
                    velNed[0] = c.velocityNedMs[0];
                    velNed[1] = c.velocityNedMs[1];
                    velNed[2] = c.velocityNedMs[2];
                    hasVel = std::isfinite(velNed[0]) && std::isfinite(velNed[1]) && std::isfinite(velNed[2]);
                }
                if (!hasVel && prev != nullptr && span > 1e-6) {
                    if (const auto* prevC = carrier_track_detail::findCarrierById(prev->carriers, i, c.id)) {
                        const double midLat = 0.5 * (prevC->latitudeRad + c.latitudeRad);
                        double dLon = c.longitudeRad - prevC->longitudeRad;
                        if (dLon > effects::carrier_math::kPi) dLon -= 2.0 * effects::carrier_math::kPi;
                        else if (dLon < -effects::carrier_math::kPi) dLon += 2.0 * effects::carrier_math::kPi;
                        velNed[0] = (c.latitudeRad - prevC->latitudeRad) * effects::carrier_math::kEarthMeanR / span;
                        velNed[1] = dLon * effects::carrier_math::kEarthMeanR * std::max(std::cos(midLat), 1e-6) / span;
                        velNed[2] = -(c.altitudeMslM - prevC->altitudeMslM) / span;
                        hasVel = std::isfinite(velNed[0]) && std::isfinite(velNed[1]) && std::isfinite(velNed[2]);
                    }
                }
                if (!hasVel && isLiveStream_ && std::isfinite(c.steadySpeedMs) && std::abs(c.steadySpeedMs) > 1e-6) {
                    velNed[0] = c.steadySpeedMs * std::cos(c.steadyHeadingRad);
                    velNed[1] = c.steadySpeedMs * std::sin(c.steadyHeadingRad);
                    velNed[2] = 0.0;
                    hasVel = true;
                }
                if (hasVel) {
                    const double cLat = std::max(std::cos(c.latitudeRad), 1e-6);
                    c.latitudeRad += (velNed[0] * dt) / effects::carrier_math::kEarthMeanR;
                    c.longitudeRad += (velNed[1] * dt) / (effects::carrier_math::kEarthMeanR * cLat);
                    c.altitudeMslM -= velNed[2] * dt;
                    c.heaveDownM = -c.altitudeMslM;
                    // Also extrapolate bounded sea-state roll/pitch/yaw angular rates so a pitching/rolling
                    // flight deck never freezes for 33 ms between live JSON polls and jumps on the next sample.
                    if (prev != nullptr && span > 1e-6) {
                        if (const auto* prevC = carrier_track_detail::findCarrierById(prev->carriers, i, c.id)) {
                            auto wrapPi = [](double a) {
                                while (a > effects::carrier_math::kPi) a -= 2.0 * effects::carrier_math::kPi;
                                while (a < -effects::carrier_math::kPi) a += 2.0 * effects::carrier_math::kPi;
                                return a;
                            };
                            const double rollRate = std::clamp((c.rollRad - prevC->rollRad) / span, -0.25, 0.25);
                            const double pitchRate = std::clamp((c.pitchRad - prevC->pitchRad) / span, -0.25, 0.25);
                            const double yawRate = std::clamp(wrapPi(c.yawRad - prevC->yawRad) / span, -0.25, 0.25);
                            if (std::isfinite(rollRate) && std::isfinite(pitchRate) && std::isfinite(yawRate)) {
                                c.rollRad += rollRate * dt;
                                c.pitchRad += pitchRate * dt;
                                c.yawRad += yawRate * dt;
                                effects::carrier_math::eulerToRotationShipToNed(
                                    c.rollRad, c.pitchRad, c.yawRad, c.rotationShipToNed);
                            }
                        }
                    }
                    c.velocityNedMs[0] = velNed[0];
                    c.velocityNedMs[1] = velNed[1];
                    c.velocityNedMs[2] = velNed[2];
                    double rNedToEcef[9];
                    effects::carrier_math::nedToEcefMatrix(c.latitudeRad, c.longitudeRad, rNedToEcef);
                    effects::carrier_math::geodeticToEcef(c.latitudeRad, c.longitudeRad, c.altitudeMslM, c.positionEcef);
                    effects::carrier_math::mulMat3(rNedToEcef, c.rotationShipToNed, c.rotationShipToEcef);
                    effects::carrier_math::mulMat3Vec(rNedToEcef, c.velocityNedMs, c.velocityEcefMs);
                    c.simTimeS = last.simTimeS + dt;
                }
            }
            // Extrapolate engaged arresting-wire apex smoothly during live dead-reckoning
            if (prev != nullptr && span > 1e-6) {
                for (std::size_t oi = 0; oi < overlaysOut.size(); ++oi) {
                    auto& ov = overlaysOut[oi];
                    const effects::CarrierVisualOverlayState* prevOv = nullptr;
                    for (const auto& po : prev->overlays) {
                        if (po.carrierId == ov.carrierId) { prevOv = &po; break; }
                    }
                    if (!prevOv) continue;
                    for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
                        if (ov.wireEngaged[w] && prevOv->wireEngaged[w]) {
                            for (std::size_t k = 0; k < 3u; ++k) {
                                const double rate = std::clamp((ov.wireHookShipLocal[w][k] - prevOv->wireHookShipLocal[w][k]) / span, -95.0, 95.0);
                                ov.wireHookShipLocal[w][k] += rate * dt;
                            }
                        }
                    }
                }
            }
        }
        return;
    }

    const auto it = std::upper_bound(frames_.begin(), frames_.end(), simTimeS,
                                     [](double t, const Frame& f) { return t < f.simTimeS; });
    const Frame& f1 = *it;
    const Frame& f0 = *(it - 1);
    const double span = std::max(f1.simTimeS - f0.simTimeS, 1e-6);
    const double alpha = std::clamp((simTimeS - f0.simTimeS) / span, 0.0, 1.0);

    carriersOut = f0.carriers;
    for (std::size_t i = 0; i < carriersOut.size(); ++i) {
        const auto* c1 = carrier_track_detail::findCarrierById(f1.carriers, i, carriersOut[i].id);
        if (!c1) continue;
        const auto& c0 = f0.carriers[i];
        carriersOut[i].latitudeRad = c0.latitudeRad * (1.0 - alpha) + c1->latitudeRad * alpha;
        carriersOut[i].longitudeRad = carrier_track_detail::lerpAngleRad(c0.longitudeRad, c1->longitudeRad, alpha);
        carriersOut[i].altitudeMslM = c0.altitudeMslM * (1.0 - alpha) + c1->altitudeMslM * alpha;
        carriersOut[i].rollRad = c0.rollRad * (1.0 - alpha) + c1->rollRad * alpha;
        carriersOut[i].pitchRad = c0.pitchRad * (1.0 - alpha) + c1->pitchRad * alpha;
        carriersOut[i].yawRad = carrier_track_detail::lerpAngleRad(c0.yawRad, c1->yawRad, alpha);
        carriersOut[i].steadyHeadingRad = carrier_track_detail::lerpAngleRad(c0.steadyHeadingRad, c1->steadyHeadingRad, alpha);
        carriersOut[i].steadySpeedMs = c0.steadySpeedMs * (1.0 - alpha) + c1->steadySpeedMs * alpha;
        carriersOut[i].heaveDownM = -carriersOut[i].altitudeMslM;
        carriersOut[i].rudderAngleRad = c0.rudderAngleRad * (1.0 - alpha) + c1->rudderAngleRad * alpha;
        carriersOut[i].yawRateRadS = c0.yawRateRadS * (1.0 - alpha) + c1->yawRateRadS * alpha;
        carriersOut[i].turnHeelRad = c0.turnHeelRad * (1.0 - alpha) + c1->turnHeelRad * alpha;
        carriersOut[i].shaftPowerFraction = c0.shaftPowerFraction * (1.0 - alpha) + c1->shaftPowerFraction * alpha;
        carriersOut[i].windOverDeckHeadMs = c0.windOverDeckHeadMs * (1.0 - alpha) + c1->windOverDeckHeadMs * alpha;
        carriersOut[i].windOverDeckCrossMs = c0.windOverDeckCrossMs * (1.0 - alpha) + c1->windOverDeckCrossMs * alpha;
        effects::carrier_math::eulerToRotationShipToNed(
            carriersOut[i].rollRad, carriersOut[i].pitchRad, carriersOut[i].yawRad,
            carriersOut[i].rotationShipToNed);
        double rNedToEcef[9];
        effects::carrier_math::nedToEcefMatrix(carriersOut[i].latitudeRad, carriersOut[i].longitudeRad, rNedToEcef);
        effects::carrier_math::geodeticToEcef(
            carriersOut[i].latitudeRad, carriersOut[i].longitudeRad, carriersOut[i].altitudeMslM,
            carriersOut[i].positionEcef);
        effects::carrier_math::mulMat3(rNedToEcef, carriersOut[i].rotationShipToNed, carriersOut[i].rotationShipToEcef);
        for (int k = 0; k < 3; ++k) {
            carriersOut[i].velocityNedMs[k] = c0.velocityNedMs[k] * (1.0 - alpha) + c1->velocityNedMs[k] * alpha;
            carriersOut[i].velocityEcefMs[k] = c0.velocityEcefMs[k] * (1.0 - alpha) + c1->velocityEcefMs[k] * alpha;
        }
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
