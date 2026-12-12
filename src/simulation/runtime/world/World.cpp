#include "simulation/runtime/world/World.h"
#include "simulation/runtime/world/WorldLiquidMaterials.h"
#include "simulation/runtime/world/WorldInternal.h"
#include "simulation/mission_systems/components/registration/BuiltInProvidersV1.h"
#include "simulation/mission_systems/weapon/OperatingPointControlV1.h"
#include "simulation/mission_systems/weapon/ControlObservationV1.h"
#include "simulation/mission_systems/components/interfaces/SeekerLaunchNavigationV1.h"
#include "simulation/mission_systems/components/interfaces/GuidanceStateResetV1.h"

#include "simulation/runtime/services/AgentRules.h"

#include "foundation/core/Log.h"
#include "foundation/transport/WeaponDiagnosticCaptureBindingV1.h"
#include "foundation/core/Units.h"
#include "foundation/io/AssetResolver.h"
#include "foundation/platform/Clock.h"
#include "foundation/platform/Threads.h"
#include "simulation/flight_control/Laws.h"
#include "simulation/flight_control/CarrierOps.h"
#include "simulation/flight_control/RotorResponseV1.h"
#include "simulation/flight_control/Profile.h"
#include "fsim/ControllerRegistry.h"
#include "simulation/flight/JsbsimModel.h"
#include "simulation/flight/SurfaceUnitModel.h"
#include "simulation/mission_systems/comm/CommTerminal.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/gun/Gun.h"
#include "simulation/mission_systems/radar/Errors.h"
#include "simulation/mission_systems/radar/Radar.h"
#include "simulation/mission_systems/rcs/StoreRcs.h"
#include "simulation/mission_systems/refuel/AerialRefuel.h"
#include "simulation/mission_systems/rf/Path.h"
#include "simulation/mission_systems/weapon/LaunchEligibility.h"
#include "simulation/mission_systems/weapon/TrackKinematics.h"
#include "simulation/mission_systems/weapon/Autopilot.h"
#include "simulation/mission_systems/weapon/Composition.h"
#include "simulation/flight/Attitude.h"

#include <fstream>
#include <sstream>
#include "foundation/core/Geodesy.h"
#include "foundation/core/RunwayCatalog.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <set>
#include <stdexcept>

namespace fsim::session {

namespace {
using detail::copyName;
using detail::estimateOf;


/// The stream a vehicle's sensors draw from (its radars' looks), apart from its flight model's (stream 0).
constexpr std::uint64_t kSensorStream = 0x5345'4E53ull;

std::optional<ms::weapon::Spec> legacyWeaponSpec(const ms::StoreCard& card,std::string& error) {
    ms::weapon::Spec spec;
    spec.seeker=card.seeker;
    const bool infrared=spec.seeker.find("infrared")!=std::string::npos;
    const bool semi=spec.seeker=="semi_active_radar";
    const bool passiveRf=spec.seeker=="passive_rf";
    const bool insGps=spec.seeker=="ins_gps";
    const bool semiLaser=spec.seeker=="semi_active_laser";
    spec.armBandMinHz=card.value("arm_band_min_hz",2.0e9);
    spec.armBandMaxHz=card.value("arm_band_max_hz",18.0e9);
    spec.armSensitivityDbm=card.value("arm_sensitivity_dbm",-65.0);
    spec.laserPrfCode=static_cast<std::uint16_t>(std::clamp(std::llround(card.value("laser_prf_code",1688.0)),1111ll,1788ll));
    spec.acquireM=card.value("seeker_acquire_m",infrared ? 13000.0 : (semi ? 60000.0 : (passiveRf ? 160000.0 : (semiLaser ? 20000.0 : 17000.0))));
    spec.gimbalRad=card.value("seeker_gimbal_deg",infrared ? 45.0 : 60.0)*units::kPi/180;
    spec.maxG=card.value("guidance_max_g",(insGps || semiLaser) ? 6.0 : (infrared ? 40.0 : 35.0));
    spec.lifeS=card.value("guidance_life_s",infrared ? 45.0 : 110.0);
    const double defaultLoftDeg=(infrared || insGps || semiLaser) ? 0.0 : 20.0;
    spec.loftRad=card.value("guidance_loft_deg",defaultLoftDeg)*units::kPi/180;
    spec.armingS=card.value("fuze_arming_s",1.0);
    spec.fuzeM=card.value("fuze_radius_m",7+std::sqrt(card.value("warhead_kg",12)));
    const auto& capabilities=card.guidanceCapabilities;
    spec.capabilityVersion=capabilities.version;
    spec.inertialMidcourse=capabilities.inertialMidcourse; spec.launcherUpdates=capabilities.launcherUpdates;
    if (!ms::weapon::configureGuidance(card,spec,error)) return std::nullopt;
    if (card.parameters.count("warhead_model_version") && !ms::damage::warheadOf(card)) {
        error="explicit warhead model configuration is unavailable"; return std::nullopt;
    }
    return spec;
}

std::optional<ms::damage::V3> capturedCg(sim::FlightModel& model) {
    double cg[3];
    if (!model.cgFromOriginBodyM(cg) || !std::isfinite(cg[0]) || !std::isfinite(cg[1]) || !std::isfinite(cg[2]))
        return std::nullopt;
    return ms::damage::V3{cg[0],cg[1],cg[2]};
}

/// A radar's last signal-level interval for the viewer's range-Doppler display (ipc::MissionRangeDoppler): binned to
/// the record's cells (each the largest it holds, so a target's peak stays), Doppler turned so zero is in the middle
/// and closing to the right.
void publishRangeDoppler(const ms::radar::Radar& radar, std::uint8_t index, ipc::MissionRangeDoppler& out) {
    const ms::radar::signal::Snapshot& s = radar.snapshot();
    const int rows = s.rows, m = s.filters;
    if (rows <= 0 || m <= 0 || s.power.size() != static_cast<std::size_t>(rows) * static_cast<std::size_t>(m)) return;
    const int rowBin = (rows + static_cast<int>(ipc::kRangeDopplerRows) - 1) / static_cast<int>(ipc::kRangeDopplerRows);
    const int colBin = (m + static_cast<int>(ipc::kRangeDopplerColumns) - 1) / static_cast<int>(ipc::kRangeDopplerColumns);
    const int shownRows = (rows + rowBin - 1) / rowBin, shownCols = (m + colBin - 1) / colBin;
    out.radar = index;
    out.rows = static_cast<std::uint16_t>(shownRows), out.columns = static_cast<std::uint16_t>(shownCols);
    out.rowBin = static_cast<std::uint16_t>(rowBin), out.columnBin = static_cast<std::uint16_t>(colBin);
    out.prfHz = static_cast<float>(s.prfHz);
    out.firstRangeM = static_cast<float>(s.firstGate * s.gateM), out.rowM = static_cast<float>(rowBin * s.gateM);
    out.ambiguousRangeM = static_cast<float>(s.ambiguousRangeM), out.ambiguousRateMs = static_cast<float>(s.ambiguousRateMs);
    out.mainBeamRateMs = static_cast<float>(s.mainBeamRateMs), out.notchMs = static_cast<float>(s.notchMs);
    out.altitudeM = static_cast<float>(s.altitudeM);
    out.timeS = radar.snapshotTimeS();
    // filter k's frequency is k / m of the PRF, folded to [-1/2, 1/2): its column (k + m/2) mod m puts -1/2 at 0
    auto column = [&](int k) { return ((k + m / 2) % m) / colBin; };
    std::fill(std::begin(out.db), std::end(out.db), std::uint8_t{0});
    for (int r = 0; r < rows; ++r) {
        const float* row = s.power.data() + static_cast<std::size_t>(r) * static_cast<std::size_t>(m);
        std::uint8_t* to = out.db + static_cast<std::size_t>(r / rowBin) * static_cast<std::size_t>(shownCols);
        for (int k = 0; k < m; ++k) {
            const float v = row[k];
            if (!(v > 1.0f)) continue; // (at or below the noise's mean: 0)
            const int q = std::min(255, static_cast<int>(40.0f * std::log10(v))); // (0.25 dB a step)
            std::uint8_t& cell = to[column(k)];
            if (q > cell) cell = static_cast<std::uint8_t>(q);
        }
    }
    out.peakCount = 0;
    for (const auto& [r, k] : s.peaks) {
        if (out.peakCount >= ipc::kRangeDopplerPeaks) break;
        out.peakRow[out.peakCount] = static_cast<std::uint16_t>(r / rowBin), out.peakColumn[out.peakCount] = static_cast<std::uint16_t>(column(k));
        ++out.peakCount;
    }
}

/// The aircraft's profile (docs/control-architecture.md, 7): its properties
/// fsim/<section>/..., read once per aircraft type. Its gains are the control
/// section, fsim/control/<controller id>/<parameter> with the parameter's
/// dots written as slashes ("pid_attitude/pitch/kp" sets pid_attitude's
/// "pitch.kp"); a setting no built-in takes is reported once, here. The
/// applicability section's sources are in the header of the aircraft's
/// `file` (docs/architecture/modules/simulation/flight-autonomy.md, 5.2).
std::shared_ptr<const control::VehicleProfile> readAircraftProfile(const std::string& aircraft, const sim::FlightModel& model,
                                                                   const std::filesystem::path& file) {
    std::vector<std::string> warnings;
    auto profile = std::make_shared<control::VehicleProfile>(
        control::readProfile(aircraft, [&model](std::string_view prefix) { return model.properties(prefix); }, warnings));
    if (profile->applicability.header.present()) control::readApplicabilitySources(file, profile->applicability);
    control::requireSources(aircraft, profile->applicability, warnings);
    for (const auto& w : warnings) LOG_WARN("session") << w;
    control::adapterFor(profile->identity.family).complete(*profile);
    if (control::completeControl(*profile)) // no gains of its own: the laws designed from its plant
        LOG_INFO("session") << "aircraft '" << aircraft << "': the loops designed from its identified plant";
    const auto& settings = profile->control.settings;
    if (!settings.empty()) {
        // a setting a controller of that id takes - whether or not a level flies it - is in use
        std::unique_ptr<control::Controller> probe;
        for (const auto& s : settings) {
            if (!probe || s.controller != probe->id()) probe = control::ControllerRegistry::instance().create(s.controller);
            if (!probe || !probe->setParameter(s.parameter, s.value))
                LOG_WARN("session") << "aircraft '" << aircraft << "': no built-in controller takes fsim/control setting " << s.controller << " "
                                    << s.parameter << "; kept for a controller registered under that id";
        }
        LOG_INFO("session") << "aircraft '" << aircraft << "' carries " << settings.size() << " controller settings";
    }
    return profile;
}

/// Flat sea-level ground provider that honours global runway catalog elevations
/// (e.g. KSFO 28R at ~3.96 m MSL) so `terrain=false` worlds match `RunwayVisuals`
/// slab height while keeping all off-airport / open-ocean coordinates at exact `baseElevationM_`.
class RunwayAwareFlatGround final : public sim::GroundProvider {
public:
    explicit RunwayAwareFlatGround(double baseElevationM = 0.0)
        : baseElevationM_(baseElevationM), catalog_(core::RunwayCatalog::global()) {}

    double heightAboveEllipsoidM(double latitudeRad, double longitudeRad) const override {
        return catalog_.flattenHeightM(latitudeRad, longitudeRad, baseElevationM_, false);
    }

    double resolutionM() const noexcept override {
        return std::numeric_limits<double>::infinity();
    }

private:
    double baseElevationM_;
    const core::RunwayCatalog& catalog_;
};

} // namespace

bool World::setPayloadProvidersV1(const ms::components::ProviderRegistryV1& providers,std::string& error) {
    if(nextId_!=1 || !storeCards_.empty()) {error="payload providers must be configured before the first native vehicle or store load";return false;}
    payloadProviders_=providers;error.clear();return true;
}

std::shared_ptr<const ms::components::ProfileV1> World::payloadProfile(const ms::StoreCard& card,std::string& error) const {
    return payloadBindings_.find(card,error);
}

bool World::bindPayloadProfile(std::shared_ptr<const ms::StoreCard> card,const std::filesystem::path& library,std::string& error) {
    error.clear();
    if (!card) {error="store card unavailable";return false;}
    const auto deny=[&] {payloadBindings_.refuse(card,library,error);return false;};
    if (card->id.empty() || card->id=="." || card->id==".." || card->id.find_first_of("/\\:")!=std::string::npos) {
        error="store identity is not a library filename";return deny();
    }
    if (library.empty()) {error="store component source was not retained with its loaded card";return deny();}
    ms::components::ProfileV1 resolved;
    const auto directCardPath = library / (card->id + ".json");
    const auto cardPath = std::filesystem::is_regular_file(directCardPath) ? directCardPath : (library / "tactical" / (card->id + ".json"));
    if (!ms::components::readProfileV1(cardPath,*card,resolved,error)) return deny();
    std::error_code fileError; const auto origin=std::filesystem::weakly_canonical(library,fileError);
    if (fileError) {error="cannot canonicalize store component source";return deny();}
    auto profile=std::make_shared<const ms::components::ProfileV1>(std::move(resolved));
    return payloadBindings_.bind(std::move(card),std::move(profile),origin,error);
}

std::optional<ms::weapon::Spec> World::configuredWeaponSpec(const ms::StoreCard& card,std::string& error) const {
    auto configured=legacyWeaponSpec(card,error); if (!configured) return std::nullopt;
    const auto profile=payloadProfile(card,error); if (!profile) return std::nullopt;
    if (!profile->explicitProfile()) return configured;
    ms::weapon::Spec selected;
    if (!ms::weapon::configureCompositionV1(card,*profile,*configured,selected,error,payloadProviders_)) return std::nullopt;
    configured=std::move(selected);
    return configured;
}

ms::weapon::NativePlantIdentityV1 World::nativePlantIdentity(const Entry& e) {
    ms::weapon::NativePlantIdentityV1 identity;
    for (std::size_t k=0;k<identity.components.size();++k) {
        auto& row=identity.components[k]; const auto& reads=e.plantMetadata[k];
        if (reads[0].valid()) row.schemaVersion=reads[0].get();
        if (reads[1].valid()) row.implementationCode=reads[1].get();
        if (reads[2].valid()) row.fingerprint=reads[2].get();
    }
    return identity;
}

ms::weapon::NativePlantIdentityV1 World::nativePlantIdentity(sim::FlightModel& model,const ms::weapon::PlantAdapterV1& selected) {
    ms::weapon::NativePlantIdentityV1 identity;
    const char* kinds[]={"autopilot","allocator","actuator","propulsion","aerodynamics"};
    for (std::size_t k=0;k<5;++k) {
        if (!selected.required[k] || selected.availability[k]!=ms::components::AvailabilityV1::Available) continue;
        const auto base=std::string("fsim/components/")+kinds[k]+"/";
        const auto schema=model.property(base+"schema-version"),code=model.property(base+"implementation-code"),fingerprint=model.property(base+"profile-fingerprint");
        if (schema.valid()) identity.components[k].schemaVersion=schema.get();
        if (code.valid()) identity.components[k].implementationCode=code.get();
        if (fingerprint.valid()) identity.components[k].fingerprint=fingerprint.get();
    }
    return identity;
}

World::World(const WorldOptions& options)
    : options_(options), gunRng_(Rng::forVehicle(options.seed, 0x47554Eu, 0)), dmsRng_(Rng::forVehicle(options.seed, 0x444D53u, 0)), rng_(options.seed) {
    options_.frameSkip = std::max(1, options_.frameSkip);
    io::AssetResolver assets;
    if (auto root = assets.jsbsimRoot(options_.jsbsimRoot)) jsbsimRoot_ = *root;
    else LOG_WARN("session") << "JSBSim data root not found; vehicles of type jsbsim:* will fail to load";
    if (options_.ground) {
        ground_ = options_.ground;
    } else if (options_.terrain) {
        io::TerrainTiles::Options to;
        if (!options_.terrainUrl.empty()) to.urlTemplate = options_.terrainUrl;
        to.zoom = options_.terrainZoom;
        to.offline = options_.terrainOffline;
        terrain_ = std::make_shared<io::TerrainTiles>(to);
        ground_ = terrain_;
    } else {
        ground_ = std::make_shared<RunwayAwareFlatGround>(0.0);
    }
    baseGround_ = ground_;
    carriers_ = std::make_shared<effects::CarrierFleet>();
    ground_ = std::make_shared<effects::CarrierGroundProvider>(carriers_, baseGround_);

    const unsigned physical = platform::physicalCoreCount();
    const unsigned logical = std::max(physical, std::thread::hardware_concurrency());
    const unsigned autoWorkers = logical > physical
        ? std::min(20u, std::max(physical, logical > 4u ? logical - 4u : physical))
        : std::max(1u, physical > 2u ? physical - 2u : 1u);
    const unsigned workers = options_.workers ? options_.workers : autoWorkers;
    pool_ = std::make_unique<sim::VehiclePool>(workers, options_.pinWorkers && workers < physical);
    pool_->setPreStep([this](std::size_t slot, int subStep, sim::FlightModel& model, sim::ControlInputs& inputs) {
        preStep(slot, subStep, model, inputs);
    });
    pool_->setNativeObserverFactoryV1([this](std::size_t slot,int subStep,sim::FlightModel& model) {
        auto* e=entries_[slot].get();
        return e?weaponNavigationObserverV2(*e,model,simTime_+subStep*options_.dt):sim::NativeStepObserverV1{};
    });

    if (options_.publish) {
        ipc::WorldPublisher::Options po;
        po.name = options_.name;
        po.capacity = options_.capacity;
        po.dt = options_.dt;
        po.frameSkip = options_.frameSkip;
        po.publishIntervalSeconds = options_.publishIntervalSeconds;
        publisher_ = std::make_unique<ipc::WorldPublisher>(po);
        publisher_->setEnvironment(environment_);
    }
    if (!options_.recordPath.empty()) {
        // Invalidate BEFORE either capture output is truncated, including
        // worlds without a publisher/diagnostic frame. A failed invalidation
        // leaves the previous files untouched and refuses this recording.
        std::string bindingError;
        const bool invalidated=ipc::invalidateWeaponDiagnosticCaptureBindingV1(options_.recordPath.string()+".wdiag",bindingError);
        ipc::RecordingHeader rh;
        rh.capacity = options_.capacity;
        rh.dt = options_.dt;
        rh.frameSkip = options_.frameSkip;
        copyName(rh.name, ipc::kNameLength, options_.name);
        if (invalidated) {
            std::string ext = options_.recordPath.extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            const bool useFsz1 = (ext == ".fsz");
            weaponDiagnosticCaptureBindingReadyV1_ = useFsz1
                ? recorder_.openCompressed(options_.recordPath, rh)
                : recorder_.open(options_.recordPath, rh);
        }
        else LOG_ERROR("session")<<"recording refused: cannot invalidate previous diagnostic capture: "<<bindingError;
    }
    debrisRng_ = Rng::forVehicle(options_.seed, 0x44454252ull, 0);
    LOG_INFO("session") << "world '" << options_.name << "': dt " << options_.dt << " s, frame skip " << options_.frameSkip << ", "
                        << workers << " worker(s)" << (published() ? ", published" : "");
}

World::~World() {
    control::unbindCarrierQuery(&stepView_);
    control::unbindCarrierQuery(this);
    stopStandbyPreloader();
    stopClutterPool();
    avionicsRecorder_.close();
    tacticalRecorder_.close();
    combatVfxRecorder_.close();
    debrisRecorder_.close();
    if(weaponLinkAccess_){std::lock_guard<std::mutex> lock(weaponLinkAccess_->mutex);weaponLinkAccess_->world=nullptr;}
    ipc::WeaponDiagnosticCaptureCompletionV1 completion;
    completion.recordingClosedSuccessfully=recorder_.finishV1();
    completion.recordingBytes=recorder_.bytesWritten();
    if(weaponDiagnosticsRecorderV1_) {
        const bool diagnosticsClosed=weaponDiagnosticsRecorderV1_->finishCaptureV1(completion);
        weaponDiagnosticsRecorderV1_.reset();
        if(weaponDiagnosticCaptureBindingReadyV1_&&diagnosticsClosed) {
            std::string error;
            if(!ipc::finalizeWeaponDiagnosticCaptureBindingV1(options_.recordPath,options_.recordPath.string()+".wdiag",completion,error))
                LOG_WARN("session")<<"diagnostic capture remains unavailable: "<<error;
        }
    }
}

void World::requestStandbyModels(const std::string& aircraft, std::size_t desiredReady) {
    if (!options_.publish || !pool_ || pool_->workers() <= 1u || aircraft.empty() || desiredReady == 0u) return;
    const std::size_t cap = options_.publish ? 10u : 4u;
    desiredReady = std::min(desiredReady, cap);
    std::size_t toQueue = 0;
    {
        std::lock_guard<std::mutex> lock(standby_.mutex);
        if (standby_.stop) return;
        const std::size_t have = standby_.ready[aircraft].size() + standby_.queuedOrLoading[aircraft];
        if (have >= desiredReady) return;
        toQueue = desiredReady - have;
    }
    const sim::AircraftSpec files{aircraft, jsbsimRoot_, io::AssetResolver{}.findAircraft(aircraft, jsbsimRoot_)};
    bool needSpawn = false;
    {
        std::lock_guard<std::mutex> lock(standby_.mutex);
        if (standby_.stop) return;
        const std::size_t have = standby_.ready[aircraft].size() + standby_.queuedOrLoading[aircraft];
        if (have >= desiredReady) return;
        toQueue = desiredReady - have;
        // Prioritize the very first warm standby instance of any newly loaded store
        // type ahead of stacked duplicates of earlier types so multi-type loadouts
        // avoid a launch freeze on the second store type.
        if (have == 0u && toQueue > 0u) {
            standby_.queue.push_front({aircraft, files});
            for (std::size_t i = 1; i < toQueue; ++i) standby_.queue.push_back({aircraft, files});
        } else {
            for (std::size_t i = 0; i < toQueue; ++i) standby_.queue.push_back({aircraft, files});
        }
        standby_.queuedOrLoading[aircraft] += toQueue;
        needSpawn = standby_.threads.empty();
        if (needSpawn) {
            // Single clean background preloader thread avoids multi-thread JSBSim load contention
            // while still warming standby weapon/store instances ahead of release.
            const unsigned nThreads = 1u;
            const double dt = options_.dt;
            const auto ground = ground_;
            standby_.threads.reserve(nThreads);
            for (unsigned t = 0; t < nThreads; ++t) {
                standby_.threads.emplace_back([this, dt, ground]() {
                    sim::InitialConditions dummyIc{};
                    dummyIc.latitudeDeg = 0.0;
                    dummyIc.longitudeDeg = 0.0;
                    dummyIc.altitudeMslM = 10000.0;
                    dummyIc.airspeedTrueMs = 300.0;
                    dummyIc.onGround = false;
                    dummyIc.enginesRunning = false;
                    for (;;) {
                        StandbyPreloadRequest req;
                        {
                            std::unique_lock<std::mutex> lk(standby_.mutex);
                            standby_.cv.wait(lk, [&] { return standby_.stop || !standby_.queue.empty(); });
                            if (standby_.stop) return;
                            req = std::move(standby_.queue.front());
                            standby_.queue.pop_front();
                        }
                        auto jsb = std::make_unique<sim::JsbsimModel>(dt, ground);
                        const bool ok = jsb->load(req.files, dummyIc);
                        std::lock_guard<std::mutex> lk(standby_.mutex);
                        auto& inFlight = standby_.queuedOrLoading[req.aircraft];
                        if (inFlight > 0u) --inFlight;
                        if (ok && !standby_.stop) standby_.ready[req.aircraft].push_back(std::move(jsb));
                    }
                });
            }
        }
    }
    standby_.cv.notify_all();
}

std::unique_ptr<sim::FlightModel> World::popStandbyModel(const std::string& aircraft) {
    std::unique_ptr<sim::FlightModel> out;
    {
        std::lock_guard<std::mutex> lock(standby_.mutex);
        auto it = standby_.ready.find(aircraft);
        if (it != standby_.ready.end() && !it->second.empty()) {
            out = std::move(it->second.back());
            it->second.pop_back();
        }
    }
    return out;
}

std::size_t World::standbyReadyCount(const std::string& aircraft) {
    std::lock_guard<std::mutex> lock(standby_.mutex);
    const auto it = standby_.ready.find(aircraft);
    return it != standby_.ready.end() ? it->second.size() : 0u;
}

void World::stopStandbyPreloader() noexcept {
    std::vector<std::thread> toJoin;
    {
        std::lock_guard<std::mutex> lock(standby_.mutex);
        standby_.stop = true;
        standby_.queue.clear();
        toJoin.swap(standby_.threads);
    }
    standby_.cv.notify_all();
    for (auto& t : toJoin) {
        if (t.joinable()) t.join();
    }
    std::lock_guard<std::mutex> lock(standby_.mutex);
    standby_.ready.clear();
    standby_.queuedOrLoading.clear();
}

bool World::parseType(const std::string& type, std::string& family, std::string& aircraft) {
    const auto colon = type.find(':');
    if (colon == std::string::npos) {
        family = "jsbsim";
        aircraft = type;
    } else {
        family = type.substr(0, colon);
        aircraft = type.substr(colon + 1);
    }
    return !aircraft.empty();
}

namespace {

/// A Mission Systems capability's instance id (ADR-30): "fsim.ms.<type>:<payload>".
bool isMission(std::string_view capability) noexcept { return capability.rfind("fsim.ms.", 0) == 0; }

/// Its reason in the flight calls' terms: every one a grant or an availability call returns has a control::Reason of the same name.
control::Reason toControl(ms::Reason r) noexcept {
    switch (r) {
    case ms::Reason::None: return control::Reason::None;
    case ms::Reason::UnknownVehicle: return control::Reason::UnknownVehicle;
    case ms::Reason::NotSupported: return control::Reason::NotSupported;
    case ms::Reason::NotImplemented: return control::Reason::NotImplemented;
    case ms::Reason::NotGranted: return control::Reason::NotGranted;
    case ms::Reason::NotAllowed: return control::Reason::NotAllowed;
    case ms::Reason::AuthorityHeld: return control::Reason::AuthorityHeld;
    case ms::Reason::Restricted: return control::Reason::Restricted;
    default: return control::Reason::UnknownCapability;
    }
}

template <typename F>
control::Reason missionControl(const ms::Host& host, std::string_view capability, F&& call) {
    const int index = host.find(capability);
    if (index < 0) return toControl(ms::Host::refusal(capability));
    return toControl(call(static_cast<std::size_t>(index)));
}

} // namespace

std::uint32_t World::createVehicle(const VehicleSpec& spec) {
    return createVehicleChecked(spec,{});
}

std::uint32_t World::createVehicleChecked(const VehicleSpec& spec,const std::function<bool(sim::FlightModel&)>& validate,
                                          std::unique_ptr<sim::FlightModel> preloaded) {
    std::string family, aircraft;
    if (!parseType(spec.type, family, aircraft)) {
        LOG_ERROR("session") << "bad vehicle type '" << spec.type << "'";
        return 0;
    }
    if (family != "jsbsim" && family != "surface") {
        LOG_ERROR("session") << "unknown flight model family '" << family << "' (expected jsbsim or surface)";
        return 0;
    }
    if (!spec.name.empty() && find(spec.name) != 0) {
        LOG_ERROR("session") << "vehicle name '" << spec.name << "' already exists";
        return 0;
    }

    // Reuse a freed slot with the same aircraft loaded, else load a new model.
    std::size_t slot = static_cast<std::size_t>(-1);
    for (auto it = freeSlots_.begin(); it != freeSlots_.end(); ++it)
        if (slotAircraft_[*it] == aircraft) {
            slot = *it;
            break;
        }
    // Terrain under and around the spawn point must be known before JSBSim
    // trims (on-ground spawns) or the first steps sample it. In online mode,
    // synchronously fetch only the exact tile under ground/low-altitude spawns
    // (radius=0 -> 1 tile) and warm the neighborhood asynchronously so cold-cache
    // multi-aircraft spawns never stall.
    if (terrain_) {
        const double latRad = units::degreesToRadians(spec.initial.latitudeDeg);
        const double lonRad = units::degreesToRadians(spec.initial.longitudeDeg);
        if (options_.terrainOffline) {
            terrain_->prefetch(latRad, lonRad, options_.terrainPrefetchRadiusM);
        } else {
            if (spec.initial.onGround || spec.initial.altitudeMslM < 1500.0) {
                terrain_->prefetch(latRad, lonRad, 0.0, 1u);
            }
            terrain_->requestAround(latRad, lonRad);
        }
    }
    if (slot == static_cast<std::size_t>(-1)) {
        const bool isSurface = (family == "surface");
        std::filesystem::path resolvedDir = spec.aircraftDir;
        if (resolvedDir.empty()) {
            if (isSurface) {
                if (const auto surfDir = io::AssetResolver{}.find("surface")) {
                    if (std::filesystem::is_regular_file(*surfDir / aircraft / "payloads.json")) resolvedDir = *surfDir;
                }
                if (resolvedDir.empty() && std::filesystem::is_regular_file(std::filesystem::path("assets/surface") / aircraft / "payloads.json")) {
                    resolvedDir = std::filesystem::path("assets/surface");
                }
            } else {
                resolvedDir = io::AssetResolver{}.findAircraft(aircraft, jsbsimRoot_);
            }
        }
        const sim::AircraftSpec files{aircraft, jsbsimRoot_, resolvedDir};
        std::unique_ptr<sim::FlightModel> model;
        if (preloaded) {
            model = std::move(preloaded);
            if (!model->loaded()) {
                LOG_ERROR("session") << "failed to load aircraft '" << aircraft << "'";
                return 0;
            }
        } else if (isSurface) {
            auto surf = std::make_unique<sim::SurfaceUnitModel>(options_.dt, ground_);
            surf->seed(options_.seed ^ (static_cast<std::uint64_t>(nextId_) * 0x9E3779B97F4A7C15ull));
            if (!surf->load(files, spec.initial)) {
                LOG_ERROR("session") << "failed to load surface unit '" << aircraft << "'";
                return 0;
            }
            model = std::move(surf);
        } else {
            if (spec.aircraftDir.empty()) {
                if (auto warm = popStandbyModel(aircraft)) {
                    if (warm->reset(spec.initial)) {
                        model = std::move(warm);
                        requestStandbyModels(aircraft, options_.publish ? 4u : 2u);
                    }
                }
            }
            if (!model) {
                auto jsb = std::make_unique<sim::JsbsimModel>(options_.dt, ground_);
                if (!jsb->load(files, spec.initial)) {
                    LOG_ERROR("session") << "failed to load aircraft '" << aircraft << "'";
                    return 0;
                }
                model = std::move(jsb);
            }
        }
        if (validate && !validate(*model)) return 0;
        if (!profiles_.count(aircraft)) {
            const auto dir = files.aircraftDir.empty() ? files.jsbsimRoot / "aircraft" : files.aircraftDir;
            const auto profile = readAircraftProfile(aircraft, *model, dir / aircraft / (aircraft + ".xml"));
            profiles_[aircraft] = profile;
            catalogs_[aircraft] = std::make_shared<control::CapabilityCatalog>(*profile, control::adapterFor(profile->identity.family));
            supports_[aircraft] = std::make_shared<control::SupportTable>(*profile, *catalogs_[aircraft]);
            // what it carries (ADR-30): its fit beside its definition, its cards from the payload library
            std::vector<std::string> errors;
            const auto library = io::AssetResolver{}.find("payloads");
            fits_[aircraft] = library ? ms::readFit(dir / aircraft / "payloads.json", *library, errors) : nullptr;
            if (library && fits_[aircraft]) for (const auto& [storeId,card]:fits_[aircraft]->stores) {
                std::string error;
                if (bindPayloadProfile(card,library->parent_path()/"stores",error)) storeCards_.emplace(storeId,card);
                else errors.push_back(storeId+": "+error);
            }
            for (const auto& error : errors) LOG_WARN("session") << "payloads: " << error;
            // what a warhead breaks on it (MS-7g): its damage data beside its definition, if hangar wrote one; its
            // pieces' definitions beside it
            aircraftDirs_[aircraft] = dir / aircraft;
            {
                const auto file = dir / aircraft / (aircraft + ".damage.json");
                std::string error;
                if (std::filesystem::is_regular_file(file)) {
                    if (auto a = ms::damage::readAirframe(file, error)) airframes_[aircraft] = std::make_shared<const ms::damage::Airframe>(std::move(*a));
                    else LOG_WARN("session") << "damage data: " << error;
                }
                bool declared=false;std::string liquidError;
                const auto frame=airframes_.find(aircraft);
                auto liquid=readLiquidMaterialDatasetV1(dir/aircraft,aircraft,
                    frame==airframes_.end()?nullptr:frame->second.get(),declared,liquidError);
                if(liquid)liquidMaterials_[aircraft]=std::move(liquid);
                else if(declared)liquidMaterialErrors_[aircraft]=liquidError;
                else if(!liquidError.empty())LOG_WARN("session") << "legacy liquid declaration: " << liquidError;
            }
            // its point masses' names in order (their properties are indexed so): the stations' are hangar's "station N"
            if (!isSurface) {
                std::ifstream in(dir / aircraft / (aircraft + ".xml"), std::ios::binary);
                std::stringstream text;
                text << in.rdbuf();
                const std::string xml = text.str();
                auto& names = pointMasses_[aircraft];
                for (std::size_t at = xml.find("<pointmass"); at != std::string::npos; at = xml.find("<pointmass", at + 1)) {
                    const std::size_t q0 = xml.find("name=\"", at), close = xml.find('>', at);
                    if (q0 == std::string::npos || q0 > close) {
                        names.emplace_back();
                        continue;
                    }
                    const std::size_t q1 = xml.find('"', q0 + 6);
                    names.push_back(xml.substr(q0 + 6, q1 - q0 - 6));
                }
            }
        }
        if(const auto refused=liquidMaterialErrors_.find(aircraft);refused!=liquidMaterialErrors_.end()) {
            LOG_ERROR("session") << "required liquid material input: " << refused->second;return 0;
        }
        slot = pool_->add(std::move(model));
        sensedStates_.emplace_back();
        slideStates_.emplace_back();
        entries_.emplace_back();
        slotAircraft_.push_back(aircraft);
        poolInputs_.emplace_back();
        stepStates_.emplace_back();
    } else {
        if (!pool_->vehicle(slot).reset(spec.initial)) return 0;
        if (validate && !validate(pool_->vehicle(slot))) return 0;
        freeSlots_.erase(std::find(freeSlots_.begin(),freeSlots_.end(),slot));
        sensedStates_[slot] = effects::SensedState{};
        slideStates_[slot] = sim::VehicleState{};
    }

    const std::uint32_t id = nextId_++;
    auto e = std::make_unique<Entry>(sensedStates_[slot], slideStates_[slot]);
    e->info.id = id;
    e->info.name = spec.name.empty() ? aircraft + "-" + std::to_string(id) : spec.name;
    e->info.type = family + ":" + aircraft;
    e->info.aircraft = aircraft;
    e->info.model = spec.model;
    e->info.initial = spec.initial;
    e->info.alive = true;
    e->info.generation = 1;
    if(const auto liquid=liquidMaterials_.find(aircraft);liquid!=liquidMaterials_.end())e->liquidMaterials=liquid->second;
    e->slot = slot;
    e->rng = Rng::forVehicle(options_.seed, 0, id);
    e->refuelVisualRng = Rng::forVehicle(options_.seed, 0x52465649ull, id);
    if (ms::refuel::aircraftHasFixedRefuelProbe(aircraft)) {
        e->refuelProbeCommanded = true;
        e->refuelProbeExplicit = true;
        e->refuelProbePos01 = 1.0;
    }
    e->controlDivider = std::max(1u, spec.controlDivider);
    // Neutral defaults until the first command: cruise power airborne, idle on the ground / surface units.
    const bool parkedOnSurface = spec.initial.onGround || (family == "surface");
    e->inputs.setThrottleAll(parkedOnSurface ? 0.0 : 0.65);
    e->inputs.gearDown = parkedOnSurface ? 1.0 : 0.0;
    e->stack.setInitialInputs(e->inputs);
    e->profile = profiles_[aircraft];
    e->catalog = catalogs_[aircraft];
    e->support = supports_[aircraft];
    if (spec.profile) {
        // sections of its own: its own profile, completed by its own family's adapter, and its own catalog
        auto own = std::make_shared<control::VehicleProfile>(control::mergeProfile(*e->profile, *spec.profile));
        std::vector<std::string> warnings;
        control::requireSources(e->info.name, own->applicability, warnings); // its own declarations need their sources too
        for (const auto& w : warnings) LOG_WARN("session") << w;
        const auto& adapter = control::adapterFor(own->identity.family);
        adapter.complete(*own);
        if (own->control.header.provenance == control::Provenance::Derived) own->control = {}; // designed again, from its plant
        control::completeControl(*own);
        e->catalog = std::make_shared<control::CapabilityCatalog>(*own, adapter);
        e->support = std::make_shared<control::SupportTable>(*own, *e->catalog);
        e->profile = std::move(own);
    }
    // B-35: enforce declared maximum take-off weight on initial/scenario fuel tank loading.
    if (e->profile && std::isfinite(e->profile->envelope.maxTakeoffKg) && e->profile->envelope.maxTakeoffKg > 0.0) {
        auto& initModel = pool_->vehicle(slot);
        const sim::EnergyOnBoard initEnergy = initModel.energy();
        const double maxKg = e->profile->envelope.maxTakeoffKg;
        if (std::isfinite(initEnergy.massKg) && initEnergy.massKg > maxKg + 1e-3 && initEnergy.fuelKg > 0.0) {
            const double excessKg = initEnergy.massKg - maxKg;
            const double keep = std::clamp((initEnergy.fuelKg - excessKg) / initEnergy.fuelKg, 0.0, 1.0);
            bool trimmed = false;
            for (const auto& prop : initModel.properties("propulsion")) {
                const auto& pname = prop.first;
                const bool isTank = pname == "tank/contents-lbs" ||
                                    (pname.compare(0, 5, "tank[") == 0 && pname.size() > 19 &&
                                     pname.compare(pname.size() - 14, 14, "]/contents-lbs") == 0);
                if (!isTank) continue;
                auto h = initModel.property("propulsion/" + pname);
                if (h.valid() && std::isfinite(h.get()) && h.get() > 0.0) {
                    h.set(h.get() * keep);
                    trimmed = true;
                }
            }
            if (trimmed && initModel.beginMassChange()) initModel.endMassChange(nullptr, nullptr);
            if (trimmed) {
                LOG_INFO("session") << "vehicle '" << e->info.name << "': clamped initial fuel by "
                                    << std::min(excessKg, initEnergy.fuelKg) << " kg to honor max_takeoff_kg=" << maxKg;
            }
        }
    }
    const auto& adapter = control::adapterFor(e->profile->identity.family);
    e->stack.setAdapter(adapter);
    if (!e->profile->control.settings.empty()) e->stack.setControllerSettings(e->profile->control.settings);
    for (const auto& [level, controller] : e->profile->control.controllers) e->stack.use(level, controller); // with the settings above
    e->host.bind(id, e->stack, *e->catalog, adapter, *e->profile, options_.dt * e->controlDivider);
    e->rollInertia = pool_->vehicle(slot).property("inertia/ixx-slugs_ft2");
    {
        // what it weighs as it is made: the weight its least airspeeds are its profile's at (docs/architecture/modules/simulation/vehicle-interface.md, 7.3)
        const sim::EnergyOnBoard energy = pool_->vehicle(slot).energy();
        const double ixx = e->rollInertia.valid() ? e->rollInertia.get() : std::numeric_limits<double>::quiet_NaN();
        e->host.setLoad(energy.massKg, energy.fuelKg, ixx);
    }
    e->host.setSupport(e->support.get());
    // (its endurance and terrain checks: docs/architecture/modules/simulation/flight-autonomy.md, 4.18, 4.19; the mission data it sees, its own: AB-2c)
    e->host.setSessionView((views_[id] = std::make_unique<Answers>(*this, id)).get());
    e->host.setAltimeter(control::Altimeter{air(), control::Altimeter::kStandardPa}); // (until its QNH is set: 4.20)
    e->ms.bind(id, fits_[aircraft], Rng::forVehicle(options_.seed, kSensorStream, id).next());
    const auto names = pointMasses_.find(aircraft);
    e->storeFlight.bind(e->ms, pool_->vehicle(slot), names != pointMasses_.end() ? &names->second : nullptr);
    e->cachedRcsTable = rcsTable(aircraft); // (its RCS table read with the vehicle: the radars then read lock-free in parallel)
    e->rcsTableResolved = true;
    e->flapsPosition = pool_->vehicle(slot).property("fcs/flap-pos-norm");
    e->pilotNz = pool_->vehicle(slot).property("accelerations/Nz");
    for (int k = 0; k < 3; ++k) // (its state data's: docs/architecture/modules/simulation/flight-autonomy.md, 4.21)
        e->angularAcceleration[static_cast<std::size_t>(k)] = pool_->vehicle(slot).property(k == 0 ? "accelerations/pdot-rad_sec2"
                                                                                                : k == 1 ? "accelerations/qdot-rad_sec2"
                                                                                                         : "accelerations/rdot-rad_sec2");
    for (auto& factory : worldEffects_) e->effects.push_back(factory());
    if (carriers_ && e->profile &&
        e->profile->applicability.carrier == control::CarrierOperations::CatapultArrested) {
        auto deckFx = std::make_unique<effects::CarrierDeckEffect>(
            carriers_, effects::CarrierDeckEffectConfig::forAircraft(aircraft));
        e->carrierDeckEffect = deckFx.get();
        e->effects.push_back(std::move(deckFx));
    }
    sim::FlightModel& model = pool_->vehicle(slot);
    e->jsbsimModel = dynamic_cast<sim::JsbsimModel*>(&model);
    e->rigidMassSource = dynamic_cast<const sim::RigidMassSourceV1*>(&model);
    if (e->jsbsimModel) {
        e->aeroQbar = model.property("aero/qbar-psf");
    }
    for (const auto& p : e->ms.payloads()) {
        if (p.family == ms::Family::Gun) {
            e->hasGunPayload = true;
            break;
        }
    }
    e->cachedRefuelHw = ms::refuel::lookupRefuelHardware(aircraft);
    e->fixedRefuelProbe = ms::refuel::aircraftHasFixedRefuelProbe(aircraft);
    e->hasCargoChute = (aircraft == "cdsa22" || aircraft == "463lpallet");
    if (e->profile && std::isfinite(e->profile->envelope.clean.casMaxMs) &&
        e->profile->envelope.clean.casMaxMs > 30.0) {
        // FAR 25.335 / MIL-A-8861: V_D ~= 1.18 * V_MO, ultimate safety factor 1.5x -> q_ult = 1.5 * 0.5 * rho0 * V_D^2
        const double vDiveMs = 1.18 * e->profile->envelope.clean.casMaxMs;
        e->overspeedQultPa = 1.5 * 0.5 * 1.225 * vDiveMs * vDiveMs;
        e->overspeedCasTriggerMs = 1.05 * e->profile->envelope.clean.casMaxMs;
    }
    if (family == "surface") {
        if (const auto* surf = dynamic_cast<const sim::SurfaceUnitModel*>(&model)) {
            e->surfaceModel = surf;
            const auto& sp = surf->spec();
            e->nominalExtentRmsM = std::sqrt((sp.lengthM * sp.lengthM + sp.beamM * sp.beamM + sp.heightM * sp.heightM) / 12.0);
        }
        e->icing.configure(sim::IceProtectionClass::BleedThermal, 1.0);
        e->fuelFeed.configure(false, 1.0, 0.01, 1.0);
        e->turbineStall.configure(sim::TurbineClass::Disabled);
    } else {
        bool hasCrew = false;
        bool hasGSuit = false;
        if (const auto afIt = airframes_.find(aircraft); afIt != airframes_.end() && afIt->second) {
            const auto& frame = *afIt->second;
            e->cachedAirframe = afIt->second.get();
            if (!frame.panels.empty()) {
                double maxR2 = 0.0;
                const auto accR = [&](const ms::damage::V3& p) noexcept {
                    const double r2 = p.x * p.x + p.y * p.y + p.z * p.z;
                    if (r2 > maxR2) maxR2 = r2;
                };
                for (const auto& panel : frame.panels) {
                    if (panel.surface) {
                        for (const auto& corner : panel.corners) accR(corner);
                    } else {
                        accR({std::abs(panel.centre.x) + std::abs(panel.half.x),
                              std::abs(panel.centre.y) + std::abs(panel.half.y),
                              std::abs(panel.centre.z) + std::abs(panel.half.z)});
                    }
                }
                e->cachedAirframeOriginRadiusM = std::sqrt(maxR2);
            }
            for (const auto& c : frame.components) {
                if (c.kind == "crew" && !hasCrew) {
                    hasCrew = true;
                    e->crewSectionIndex = c.section;
                } else if (c.kind == "engine" && e->cachedEngines.size() < 8u) {
                    constexpr double kPi = 3.14159265358979323846;
                    Entry::CachedEngineGeo ce{};
                    ce.engineIndex = c.engine;
                    ce.centreBodyM[0] = c.centre.x;
                    ce.centreBodyM[1] = c.centre.y;
                    ce.centreBodyM[2] = c.centre.z;
                    const double ry = std::max(0.08, std::abs(c.half.y));
                    const double rz = std::max(0.08, std::abs(c.half.z));
                    ce.inletAreaM2 = std::clamp(kPi * ry * rz, 0.08, 12.0);
                    e->cachedEngines.push_back(ce);
                }
            }
            hasGSuit = (frame.nLimit[1] >= 6.0);
            // Precompute undamaged uniform bounding-volume RMS extent once for O(1) radar/IR queries.
            double lo[3] = {INFINITY, INFINITY, INFINITY}, hi[3] = {-INFINITY, -INFINITY, -INFINITY};
            bool any = false;
            auto includePt = [&](const ms::damage::V3& v) noexcept {
                any = true;
                lo[0] = std::min(lo[0], v.x); hi[0] = std::max(hi[0], v.x);
                lo[1] = std::min(lo[1], v.y); hi[1] = std::max(hi[1], v.y);
                lo[2] = std::min(lo[2], v.z); hi[2] = std::max(hi[2], v.z);
            };
            if (frame.contactGeometry) {
                for (std::size_t i = 0; i < frame.panels.size(); ++i) {
                    if (const auto* m = frame.contactGeometry->panel(i)) { includePt(m->low); includePt(m->high); }
                }
                for (std::size_t i = 0; i < frame.components.size(); ++i) {
                    if (const auto* m = frame.contactGeometry->component(i)) { includePt(m->low); includePt(m->high); }
                }
            }
            if (!any) {
                for (const auto& p : frame.panels) {
                    if (p.surface) {
                        for (const auto& corner : p.corners) includePt(corner);
                    } else {
                        includePt(p.centre - p.half);
                        includePt(p.centre + p.half);
                    }
                }
                for (const auto& c : frame.components) {
                    includePt(c.centre - c.half);
                    includePt(c.centre + c.half);
                }
            }
            if (any) {
                const double dx = hi[0] - lo[0], dy = hi[1] - lo[1], dz = hi[2] - lo[2];
                e->nominalExtentRmsM = std::sqrt((dx * dx + dy * dy + dz * dz) / 12.0);
            }
        }
        // Verified public ejection-seat recline angles from vertical:
        // F-16 ACES II: 30 deg; Rafale Martin-Baker Mk16F: 29 deg; F-35 Martin-Baker US16E: 20 deg;
        // standard upright fighter seats (F-15/F-22/F/A-18/Typhoon/Gripen/Su-27/J-20): ~13 deg baseline.
        double seatReclineDeg = 13.0;
        if (aircraft.rfind("f16", 0) == 0) seatReclineDeg = 30.0;
        else if (aircraft.rfind("rafale", 0) == 0) seatReclineDeg = 29.0;
        else if (aircraft.rfind("f35", 0) == 0) seatReclineDeg = 20.0;
        e->pilot.configure(hasCrew, hasGSuit, options_.seed ^ (static_cast<std::uint64_t>(id) * 0x517CC1B727220A95ull), seatReclineDeg);

        // Factual cabin pressurization (MIL-STD-3050 / FAR 25.841), icing protection (FAA Part 25 App C),
        // and negative-G collector-tank classification (MIL-F-17874 / NATOPS).
        const auto startsWith = [&](const char* pfx) { return aircraft.rfind(pfx, 0) == 0; };
        const bool isElectricUav = startsWith("cf2") || startsWith("iris");
        const bool isLightGa = startsWith("c172");
        const bool isHeli = startsWith("uh60") || startsWith("ah64") || startsWith("ch47") || startsWith("v22");
        const bool isHeavyTransport = startsWith("kc135") || startsWith("kc46") || startsWith("e3") ||
                                      startsWith("e7") || startsWith("c130") || startsWith("c17") ||
                                      startsWith("b52") || startsWith("b1b") || startsWith("b2") ||
                                      startsWith("p8") || startsWith("il76") || startsWith("y20") ||
                                      startsWith("kj500") || startsWith("tu95") || startsWith("a400") ||
                                      startsWith("b737");
        const bool isU2 = startsWith("u2");
        const bool isTurboprop = startsWith("c130") || startsWith("tu95") || startsWith("kj500") ||
                                 startsWith("a400") || startsWith("mq9");

        if (isLightGa || isHeli) {
            e->pilot.configurePressurization(false, 0.0, false, false);
        } else if (isU2) {
            e->pilot.configurePressurization(true, 3.88 * 6894.757, true, true);
        } else if (isHeavyTransport) {
            e->pilot.configurePressurization(true, 8.6 * 6894.757, true, false);
        } else {
            e->pilot.configurePressurization(true, 5.0 * 6894.757, true, false);
        }

        double refWingAreaM2 = 28.0;
        if (e->jsbsimModel) {
            const auto swHandle = model.property("metrics/Sw-sqft");
            if (swHandle.valid() && std::isfinite(swHandle.get()) && swHandle.get() > 1.0) {
                refWingAreaM2 = swHandle.get() * 0.09290304;
            }
        }
        const sim::IceProtectionClass iceClass =
            (isLightGa || isElectricUav)
                ? sim::IceProtectionClass::None
                : ((isTurboprop || isHeli) ? sim::IceProtectionClass::DeIceBoots : sim::IceProtectionClass::BleedThermal);
        e->icing.configure(iceClass, refWingAreaM2);

        if (isElectricUav) {
            e->fuelFeed.configure(false, 1.0, 0.01, 1.0);
        } else if (isLightGa) {
            // Cessna 172 gravity-feed carburetor bowl: ~1.5 s endurance under sustained negative G
            e->fuelFeed.configure(true, 0.04, 0.025, 0.08);
        } else if (hasGSuit) {
            // Tactical fighter MIL-F-17874 baffled negative-G collector cell (~28 kg -> ~18-25 s mil, ~8-12 s AB)
            e->fuelFeed.configure(true, 28.0, 0.35, 14.0);
        } else {
            // Transport / tanker / bomber / helicopter fuel sump (~4 s negative-G endurance)
            e->fuelFeed.configure(true, 6.0, 1.5, 4.0);
        }

        e->highBypassTurbofan = isHeavyTransport;
        if (e->info.role != ms::Role::Aircraft || isElectricUav || isLightGa || isTurboprop || isHeli) {
            e->turbineStall.configure(sim::TurbineClass::Disabled);
        } else if (isU2) {
            e->turbineStall.configure(sim::TurbineClass::HighAltRecon);
        } else if (hasGSuit) {
            e->turbineStall.configure(sim::TurbineClass::AgileFighter);
        } else {
            e->turbineStall.configure(sim::TurbineClass::SubsonicTransport);
        }
    }
    model.seed(e->rng.next());
    applyEnvironment(model);
    model.state(e->working);
    e->hadPositiveFuel = (std::isfinite(e->working.fuelKg) && e->working.fuelKg > 1.0);
    e->powerBus = sim::evaluatePowerBus(e->working.engineCount, e->working.engineCount, 0,
                                        e->working.onGround, e->working.airspeedCalibratedMs);
    e->sensed.state = e->working;
    pool_->refreshState(slot);
    pool_->setActive(slot, true);
    poolInputs_[slot] = e->inputs;

    network_.createNode(id, id);
    entries_[slot] = std::move(e);
    idToSlot_[id] = slot;
    ++liveCount_;
    publishVehicle(*entries_[slot]);
    if (publisher_ && slot >= publisher_->capacity())
        LOG_WARN("session") << "vehicle '" << entries_[slot]->info.name << "' is beyond the published capacity (" << publisher_->capacity()
                            << "); viewers will not show it";
    LOG_INFO("session") << "vehicle " << id << " '" << entries_[slot]->info.name << "' (" << entries_[slot]->info.type << ") created in slot " << slot;
    return id;
}

bool World::removeVehicle(std::uint32_t id) {
    Entry* e = entry(id);
    if (!e) return false;
    if (e->info.role == ms::Role::Weapon) endWeapon(*e, ms::WeaponEnd::Removed, pool_->states()[e->slot]);
    const std::size_t slot = e->slot;
    pool_->setActive(slot, false);
    network_.removeNode(id);
    dms_.removeEntity(id); // (off its nets; its SystemID stays the referee's)
    maCore_.retireEntity(id);
    maServices_.release(id); // (its services' ownership ends with it: an entity made later binds afresh)
    views_.erase(id); // (its host goes with it; its own mission data stays the referee's to read, named by nobody)
    if (publisher_) {
        publisher_->clearVehicle(static_cast<std::uint32_t>(slot));
        publisher_->setMission(static_cast<std::uint32_t>(slot), *std::make_unique<ipc::MissionRecord>()); // (none in the slot now)
    }
    if (recorder_.isOpen()) {
        ipc::RecordedVehicle r;
        r.id = id;
        r.generation = e->info.generation + 1;
        r.alive = 0;
        recorder_.writeVehicle(static_cast<std::uint32_t>(slot), r);
    }
    idToSlot_.erase(id);
    if (e->dispenser && !e->dispenser->decoys().empty()) retiredDispensers_.push_back(std::move(e->dispenser));
    entries_[slot].reset();
    freeSlots_.push_back(slot);
    --liveCount_;
    return true;
}

bool World::resetVehicle(std::uint32_t id, const sim::InitialConditions* ic, std::optional<std::uint64_t> seed) {
    Entry* e = entry(id);
    if (!e) return false;
    if (ic) e->info.initial = *ic;
    if (terrain_ && ic) {
        const double latRad = units::degreesToRadians(ic->latitudeDeg);
        const double lonRad = units::degreesToRadians(ic->longitudeDeg);
        if (options_.terrainOffline) {
            terrain_->prefetch(latRad, lonRad, options_.terrainPrefetchRadiusM);
        } else {
            if (ic->onGround || ic->altitudeMslM < 1500.0) terrain_->prefetch(latRad, lonRad, 0.0, 1u);
            terrain_->requestAround(latRad, lonRad);
        }
    }
    sim::FlightModel& model = pool_->vehicle(e->slot);
    if (!model.reset(e->info.initial)) return false;
    if (seed) { // its random stream from `seed`, as a new vehicle's from the world's
        e->rng = Rng::forVehicle(*seed, 0, id);
        model.seed(e->rng.next());
        e->ms.reseed(Rng::forVehicle(*seed, kSensorStream, id).next());
    }
    // A flight model's reset returns its air to calm and standard: the world's, as a new vehicle's (design 7.2)
    applyEnvironment(model);
    e->storeFlight.invalidateMasses();
    e->refuelProbeDamaged = false;
    e->refuelVisualHistory.clear();
    e->refuelVisualJitterM[0] = e->refuelVisualJitterM[1] = e->refuelVisualJitterM[2] = 0.0;
    if (ms::refuel::aircraftHasFixedRefuelProbe(e->info.aircraft)) {
        e->refuelProbeCommanded = true;
        e->refuelProbePos01 = 1.0;
    } else {
        e->refuelProbeCommanded = false;
        e->refuelProbeExplicit = false;
        e->refuelProbePos01 = 0.0;
    }
    applyStoreMasses(*e);
    // Write retained inventory BEFORE reconciling the reset plant's derived
    // mass/CG/J. An empty supported transaction applies no physical impulse
    // or wrapper CG relocation; custom models keep their optional contract.
    if(e->storeFlight.hasStations()&&model.beginMassChange())model.endMassChange(nullptr,nullptr);
    // B-35: enforce declared maximum take-off weight when reset restores full/scenario fuel atop carried stores.
    if (e->profile && std::isfinite(e->profile->envelope.maxTakeoffKg) && e->profile->envelope.maxTakeoffKg > 0.0) {
        const sim::EnergyOnBoard resetEnergy = model.energy();
        const double maxKg = e->profile->envelope.maxTakeoffKg;
        if (std::isfinite(resetEnergy.massKg) && resetEnergy.massKg > maxKg + 1e-3 && resetEnergy.fuelKg > 0.0) {
            const double excessKg = resetEnergy.massKg - maxKg;
            const double keep = std::clamp((resetEnergy.fuelKg - excessKg) / resetEnergy.fuelKg, 0.0, 1.0);
            bool trimmed = false;
            for (const auto& prop : model.properties("propulsion")) {
                const auto& pname = prop.first;
                const bool isTank = pname == "tank/contents-lbs" ||
                                    (pname.compare(0, 5, "tank[") == 0 && pname.size() > 19 &&
                                     pname.compare(pname.size() - 14, 14, "]/contents-lbs") == 0);
                if (!isTank) continue;
                auto h = model.property("propulsion/" + pname);
                if (h.valid() && std::isfinite(h.get()) && h.get() > 0.0) {
                    h.set(h.get() * keep);
                    trimmed = true;
                }
            }
            if (trimmed && model.beginMassChange()) model.endMassChange(nullptr, nullptr);
        }
    }
    e->inputs = sim::ControlInputs{};
    e->rotorAirframeTimeS=std::numeric_limits<double>::quiet_NaN();
    e->finControllerAvailable=false;
    e->guidanceDecisionTimeS=std::numeric_limits<double>::quiet_NaN();e->seekerResultV2={};
    e->finTelemetry = {};
    e->diagnosticPropertiesBoundV1=false;e->diagnosticPropertiesV1.clear();
    e->finControllerTimeS=std::numeric_limits<double>::quiet_NaN();
    e->finNavigationTimeS=std::numeric_limits<double>::quiet_NaN();
    e->onRailSeekers.clear();e->seekerAttributionsV3.clear();e->pulseManagerV1.reset();
    if(auto* sensor=dynamic_cast<ms::components::SeekerExecutionV2*>(e->seekerProvider.get()))sensor->resetTracking();
    if(auto* guidance=dynamic_cast<ms::components::GuidanceStateResetV1*>(e->guidance.get()))guidance->resetGuidanceStateV1();
    // A pose reset invalidates this tick's captured history, but it is not a
    // new release and does not rearm a consumed contact-initiation channel.
    e->engagementPath.clear();
    e->engagementStates.clear();
    e->destruction = {};
    e->groundContact = {};
    if (e->groundContactCache.bound) {
        for (int i = 0; i < e->groundContactCache.boundWheelCount; ++i) {
            auto& wh = e->groundContactCache.wheels[static_cast<std::size_t>(i)];
            if (wh.lastFricScale != 1.0) {
                if (wh.muStatic.valid() && wh.baseMuStatic > 0.0) wh.muStatic.set(wh.baseMuStatic);
                if (wh.muDynamic.valid() && wh.baseMuDynamic > 0.0) wh.muDynamic.set(wh.baseMuDynamic);
            }
            if (wh.lastRollScale != 1.0 && wh.muRolling.valid() && wh.baseMuRolling > 0.0) {
                wh.muRolling.set(wh.baseMuRolling);
            }
        }
    }
    e->groundContactCache = {};
    e->lastSyncedHookCmd = false;
    e->slidePoseActive = false;
    e->slideSparkAccumS = 0.0;
    e->wreckCarrierId = effects::kNoCarrier;
    e->wreckOnCarrierDeck = false;
    e->wreckShipLocalPosM[0] = e->wreckShipLocalPosM[1] = e->wreckShipLocalPosM[2] = 0.0;
    e->wreckShipLocalVelMs[0] = e->wreckShipLocalVelMs[1] = e->wreckShipLocalVelMs[2] = 0.0;
    e->impactedHandled = false;
    e->engagementCg.clear();
    e->engagementMatterCount = 0;
    // A pose-bound terrain initiation cannot survive teleportation. This
    // cancels its pending burst, without resetting the consumed contact latch.
    e->arrestedBurst.reset();
    e->groundBurstAgeS.reset();
    e->matterAtmosphere = {};
    e->matterFuelBound=false;e->matterFuelReads.clear();
    if (e->fuzeAdapter) e->fuzeAdapter->resetTurnHistory();
    else e->fuzeTurn.reset();
    e->proximityTurnsV1.clear();
    e->inputs.setThrottleAll(e->info.role == ms::Role::Weapon
                                ? (e->info.initial.enginesRunning ? 1.0 : 0.0)
                                : (e->info.initial.onGround ? 0.0 : 0.65));
    e->inputs.gearDown = e->info.initial.onGround ? 1.0 : 0.0;
    e->stack.setInitialInputs(e->inputs);
    e->stack.reset();
    e->host.onReset();
    for (auto& fx : e->effects) fx->onReset();
    // whole again: what a hit or a ground strike broke, holed and set alight is forgotten with the flight it was in
    // (its flight model's reset put its mass and its inertia back)
    e->damage.reset();
    e->crewLost = false;
    e->crewEjected = false;
    e->pilot.reset();
    e->icing.reset();
    e->fuelFeed.reset();
    e->turbineStall.reset();
    e->ms.setMainBusPower(true, simTime_);
    e->fireBlowoffAccumS = 0.0;
    e->lastPilotNzG = 1.0;
    e->pilotEventMask = 0;
    e->damageReads = {};
    e->fireRates.clear();
    e->wreckFireUntilS = 0.0;
    e->wreckFireName.clear();
    e->pntCoupling = {};
    const auto restoredEnergy=model.energy();
    const double restoredIxx = e->rollInertia.valid() ? e->rollInertia.get() : std::numeric_limits<double>::quiet_NaN();
    e->host.setLoad(restoredEnergy.massKg,restoredEnergy.fuelKg,restoredIxx);
    e->storeFlight.loadPublished();
    poolInputs_[e->slot] = e->inputs;
    model.state(e->working);
    e->hadPositiveFuel = (std::isfinite(e->working.fuelKg) && e->working.fuelKg > 1.0);
    e->powerBus = sim::evaluatePowerBus(e->working.engineCount, e->working.engineCount, 0,
                                        e->working.onGround, e->working.airspeedCalibratedMs);
    e->irStoresRev = ~0ull;
    e->sensed.state = e->working;
    pool_->refreshState(e->slot);
    resetWeaponNavigationV1(*e);
    ++e->info.generation;
    publishVehicle(*e);
    return true;
}

bool World::alive(std::uint32_t id) const noexcept { return entry(id) != nullptr; }

const VehicleInfo* World::info(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? &e->info : nullptr;
}

std::uint32_t World::find(const std::string& name) const noexcept {
    for (const auto& e : entries_)
        if (e && e->info.name == name) return e->info.id;
    return 0;
}

std::vector<std::uint32_t> World::vehicleIds() const {
    std::vector<std::uint32_t> ids;
    for (const auto& e : entries_)
        if (e) ids.push_back(e->info.id);
    std::sort(ids.begin(), ids.end());
    return ids;
}

World::Entry* World::entry(std::uint32_t id) noexcept {
    const auto it = idToSlot_.find(id);
    return it == idToSlot_.end() ? nullptr : entries_[it->second].get();
}

const World::Entry* World::entry(std::uint32_t id) const noexcept {
    const auto it = idToSlot_.find(id);
    return it == idToSlot_.end() ? nullptr : entries_[it->second].get();
}

control::Reason World::agentRefusal(std::uint32_t vehicle, control::ControllerId controller, const control::Command* command,
                                    const control::MustFlyCommand* mustFly) const {
    for (const AgentRecord& a : agents_) {
        if (a.controller != controller) continue;
        if (a.vehicle != vehicle) return control::Reason::NotAllowed;
        const AgentIdentity who{a.vehicle, a.controller, {}};
        if (command) return agentCommand(who, *command, this);
        if (mustFly) return agentMustFly(who, *mustFly, this);
        return control::Reason::None;
    }
    return control::Reason::None;
}

control::ControllerId World::mintAgent(std::uint32_t vehicle, const std::string& name) {
    const VehicleInfo* i = info(vehicle);
    if ((!i || !i->alive || i->role != ms::Role::Aircraft) && !c2Node(vehicle)) return 0; // (an aircraft, or a C2 node: AB-4)
    const auto controller = kAgentControllers + static_cast<control::ControllerId>(agents_.size()) + 1;
    agents_.push_back({vehicle, controller, name, {}, {}});
    return controller;
}

bool World::bindMaService(const MaServiceBinding& binding, std::string& error) {
    const auto refuse = [&](std::string why) {
        error = "MA service " + std::to_string(binding.serviceId) + ": " + std::move(why);
        return false;
    };
    const AgentRecord* agent = nullptr;
    for (const AgentRecord& a : agents_)
        if (a.controller == binding.controller) agent = &a;
    if (!agent) return refuse("controller " + std::to_string(binding.controller) + " is not one this world minted for an agent");
    if (agent->vehicle != binding.platform)
        return refuse("controller " + std::to_string(binding.controller) + " was minted for entity " + std::to_string(agent->vehicle) +
                      ", not for platform " + std::to_string(binding.platform));
    Entry* e = entry(binding.platform);
    if (!e && !c2Node(binding.platform)) return refuse("platform " + std::to_string(binding.platform) + " is gone");
    // What the platform offers for command: its flight capabilities and its Mission Systems capability instances.
    std::vector<std::string> offered;
    if (e) {
        for (const control::CapabilityDescriptor& d : e->catalog->descriptors())
            if ((d.interactions & control::kCommand) && d.kind != control::CapabilityKind::Status) offered.push_back(d.id);
        for (const ms::CapabilityInfo& c : e->ms.capabilities()) offered.emplace_back(c.id);
    }
    for (const std::string& c : binding.capabilities) {
        if (c == "*") {
            if (!e) return refuse("a C2 node has no command capability to bind");
            continue;
        }
        if (std::find(offered.begin(), offered.end(), c) == offered.end())
            return refuse(c + " is not a command capability of platform " + std::to_string(binding.platform));
    }
    if (std::string why = maServices_.refusal(binding); !why.empty()) return refuse(std::move(why));
    // Nothing above changed anything; nothing below can fail.
    maServices_.add(binding);
    if (!e) return true; // (a C2 node: its DMS sides alone)
    settleMaOwnership(*e, binding.platform, binding.controller);
    return true;
}

void World::settleMaOwnership(Entry& e, std::uint32_t platform, control::ControllerId bound) {
    // What stood before a binding gives way to it. For each capability a policy can hold a grant of - flight and
    // Mission Systems alike - a grant that is not its bound owner's, or a live or waiting policy activity that is not,
    // is taken back as the platform takes anything back: the grant revoked, the policy's activities of that capability
    // ending Canceled(Revoked). An unowned capability has no owner: no controller's grant or policy activity stands,
    // the default policy's (controller 0) no more than another's. What the newly bound service owns is then asked
    // for in its name. Its own activities, flown before the platform was under grants, go on under it on a capability
    // nothing was taken back from; where another controller held or acted on the same capability, the revoke - which
    // is of the capability, every controller's activities - ended the owner's with the other's. A capability the
    // platform does not allow or cannot give now stays ungranted, its owner's to ask for later. Last, the platform is
    // under grants. The platform's own sources (autopilot, override) need no grant and are not touched.
    const auto others = [&](const control::ControlStatus& status, control::ControllerId owner) {
        return status.granted && (owner == 0 || status.holder != owner);
    };
    const auto settle = [&](const std::string& id, bool taken, control::ControllerId owner) {
        if (taken) revokeControl(platform, id);
        if (owner != 0 && owner == bound) requestControl(platform, id, owner);
    };
    const std::vector<control::ActivityRecord> flown = e.host.activities(); // (flying, waiting, then ended)
    const auto& descriptors = e.catalog->descriptors();
    for (std::size_t i = 0; i < descriptors.size(); ++i) {
        if (!(descriptors[i].interactions & control::kCommand)) continue;
        const std::string id = descriptors[i].id;
        const control::ControllerId owner = maServices_.owner(platform, id);
        bool taken = others(e.host.controlStatus(i), owner);
        for (const control::ActivityRecord& r : flown)
            taken = taken || (r.live() && r.capability == i && r.source == control::Source::Policy && (owner == 0 || r.controller != owner));
        settle(id, taken, owner);
    }
    const std::vector<ms::ActivityRecord> working = e.ms.activities();
    const auto& instances = e.ms.capabilities();
    for (std::size_t i = 0; i < instances.size(); ++i) {
        const std::string id = instances[i].id;
        const control::ControllerId owner = maServices_.owner(platform, id);
        bool taken = others(e.ms.controlStatus(i), owner);
        for (const ms::ActivityRecord& r : working)
            taken = taken || (r.live() && r.capability == i && r.source == control::Source::Policy && (owner == 0 || r.controller != owner));
        settle(id, taken, owner);
    }
    setControlMode(platform, control::ControlMode::Granted);
}

// --- Systems, nets and the DMS (ADR-31, AB-4) -----------------------------------------------------------------------

std::uint32_t World::createC2Node(const comm::C2NodeSpec& spec) {
    if (!std::isfinite(spec.latitudeRad) || !std::isfinite(spec.longitudeRad) || !std::isfinite(spec.altitudeMslM) ||
        std::abs(spec.latitudeRad) > 1.5707963267948966)
        return 0;
    c2Nodes_.push_back({spec, true});
    const std::uint32_t id = kC2Nodes + static_cast<std::uint32_t>(c2Nodes_.size());
    if (c2Nodes_.back().spec.name.empty()) c2Nodes_.back().spec.name = "c2-" + std::to_string(c2Nodes_.size());
    return id;
}

bool World::removeC2Node(std::uint32_t id) {
    if (!c2Node(id)) return false;
    c2Nodes_[id - kC2Nodes - 1].alive = false;
    dms_.removeEntity(id);
    maCore_.retireEntity(id);
    maServices_.release(id);
    return true;
}

const comm::C2NodeSpec* World::c2Node(std::uint32_t id) const noexcept {
    if (id <= kC2Nodes || id - kC2Nodes > c2Nodes_.size()) return nullptr;
    const C2Node& n = c2Nodes_[id - kC2Nodes - 1];
    return n.alive ? &n.spec : nullptr;
}

std::vector<std::uint32_t> World::c2Nodes() const {
    std::vector<std::uint32_t> out;
    for (std::size_t i = 0; i < c2Nodes_.size(); ++i)
        if (c2Nodes_[i].alive) out.push_back(kC2Nodes + static_cast<std::uint32_t>(i) + 1);
    return out;
}

bool World::joinNet(std::uint32_t entity, comm::NetId net) {
    if (!entry(entity) && !c2Node(entity)) return false;
    return dms_.join(entity, net);
}

comm::SystemId World::assignSystem(std::uint32_t entity, comm::SystemId want, const std::string& tailNumber) {
    if (!entry(entity) && !c2Node(entity)) return comm::kNoSystem;
    return dms_.assign(entity, want, tailNumber);
}

std::vector<std::uint64_t> World::publishNative(std::uint32_t entity, comm::Topic topic, std::uint16_t payload,
                                                const std::vector<comm::SystemId>& destinations, comm::DmsReason& why) {
    std::vector<std::uint64_t> sent;
    why = comm::DmsReason::None;
    comm::DmsMessage m;
    m.topic = topic, m.destinations = destinations;
    auto send = [&]() {
        if (const std::uint64_t id = dms_.send(entity, m, simTime_, why, true)) sent.push_back(id);
    };
    if (topic == comm::topic::kPositionReport) {
        comm::PositionReport p;
        p.timeS = simTime_;
        if (const effects::SensedState* s = sensedState(entity)) { // (its own ship as its navigation reports it)
            const OwnShip o = ownShipOf(*s);
            p.latitudeRad = o.latitudeRad, p.longitudeRad = o.longitudeRad, p.altitudeMslM = o.altitudeMslM;
            for (int i = 0; i < 3; ++i) p.velocityNedMs[i] = o.velocityNedMs[i];
            p.headingRad = o.eulerRad[2];
            p.airspeedTrueMs = o.airspeedTrueMs, p.airspeedCalibratedMs = o.airspeedCalibratedMs, p.mach = o.mach;
        } else if (const comm::C2NodeSpec* n = c2Node(entity)) {
            p.latitudeRad = n->latitudeRad, p.longitudeRad = n->longitudeRad, p.altitudeMslM = n->altitudeMslM;
        } else {
            why = comm::DmsReason::NoSystem;
            return sent;
        }
        m.bytes = comm::encode(p);
        send();
    } else if (topic == comm::topic::kSystemStatus) {
        comm::SystemStatusReport h;
        h.timeS = simTime_;
        const std::string tail = dms_.tailNumber(dms_.systemOf(entity));
        std::memcpy(h.tailNumber, tail.data(), std::min(tail.size(), sizeof h.tailNumber - 1));
        m.bytes = comm::encode(h);
        send();
    } else if (topic == comm::topic::kEntity) {
        const Entry* e = entry(entity);
        if (!e) {
            why = comm::DmsReason::NoSystem;
            return sent;
        }
        for (const ms::PayloadInfo& p : e->ms.payloads()) {
            if (p.family != ms::Family::AirRadar || (payload != 0xFFFFu && p.index != payload)) continue;
            const auto* radar=e->ms.radar(p.index);
            if(!radar)continue;
            for (const auto& track : radar->tracks()) { // original measurement epoch, never refreshed by prediction
                const auto measured=radar->measurementReport(track,pool_->states()[e->slot]);
                if(!measured)continue;
                const auto& t=*measured;
                comm::EntityReport r;
                r.track = t.id, r.payload = p.index, r.updates = t.updates, r.timeS = t.timeS;
                r.latitudeRad = t.latitudeRad, r.longitudeRad = t.longitudeRad, r.heightM = t.heightM;
                for (int i = 0; i < 3; ++i) r.velocityNedMs[i] = t.velocityNedMs[i];
                r.positionSigmaM = t.positionSigmaM, r.velocitySigmaMs = t.velocitySigmaMs;
                m.bytes = comm::encode(r);
                send();
            }
        }
    } else {
        why = comm::DmsReason::ReservedTopic;
    }
    return sent;
}

void World::stepDms() {
    refreshFastEntryTable();
    // what each system's Data Dissemination Plan has due: its MA core publishes it from the platform's own reports
    comm::DmsReason why;
    for (const Dms::Due& d : dms_.due(simTime_)) {
        if (const Entry* e = entryFast(d.entity)) {
            const sim::VehicleState& st = pool_->states()[e->slot];
            if (st.crashed || st.diverged) continue;
        }
        if (d.status) publishNative(d.entity, comm::topic::kSystemStatus, 0, {}, why);
        if (d.position) publishNative(d.entity, comm::topic::kPositionReport, 0, {}, why);
        if (d.tracks) publishNative(d.entity, comm::topic::kEntity, 0xFFFFu, {}, why);
    }
    // where each system is: a vehicle's true position, a C2 node's own (the delivery's physics, as a radar's echo)
    struct Where final : Dms::Locator {
        const World& world;
        struct RxJamKey {
            std::uint32_t to = 0;
            double freqHz = 0.0;
            double ssLoHz = 0.0;
            double ssHiHz = 0.0;
            double rxGainDbi = 0.0;
            double processingGainDb = 0.0;
            bool lineOfSight = false;
            bool operator==(const RxJamKey& o) const noexcept {
                return to == o.to && freqHz == o.freqHz && ssLoHz == o.ssLoHz && ssHiHz == o.ssHiHz &&
                       rxGainDbi == o.rxGainDbi && processingGainDb == o.processingGainDb && lineOfSight == o.lineOfSight;
            }
        };
        struct RxJamKeyHash {
            std::size_t operator()(const RxJamKey& k) const noexcept {
                std::uint64_t f = 0, lo = 0, hi = 0;
                std::memcpy(&f, &k.freqHz, sizeof f);
                std::memcpy(&lo, &k.ssLoHz, sizeof lo);
                std::memcpy(&hi, &k.ssHiHz, sizeof hi);
                std::uint64_t h = static_cast<std::uint64_t>(k.to) * 0x9E3779B97F4A7C15ull ^
                                  f * 0xC2B2AE3D27D4EB4Full ^ (lo >> 1) ^ (hi << 1) ^ (k.lineOfSight ? 1ull : 0ull);
                return static_cast<std::size_t>(h ^ (h >> 29));
            }
        };
        mutable std::unordered_map<RxJamKey, double, RxJamKeyHash> rxJamCache_;
        explicit Where(const World& w) : world(w) {}
        bool locate(std::uint32_t entity, double& lat, double& lon, double& h) const override {
            if (const Entry* e = world.entryFast(entity)) {
                const sim::VehicleState& s = world.pool_->states()[e->slot];
                if (s.crashed || s.diverged) return false;
                lat = s.latitudeRad, lon = s.longitudeRad, h = s.altitudeMslM;
                return true;
            }
            if (const comm::C2NodeSpec* n = world.c2Node(entity)) {
                lat = n->latitudeRad, lon = n->longitudeRad, h = n->altitudeMslM;
                return true;
            }
            return false;
        }
        bool jammed(std::uint32_t from, std::uint32_t to, const comm::NetSpec& spec,
                    double rangeM, double) const override {
            const Entry* txE = world.entryFast(from);
            const Entry* rxE = world.entryFast(to);
            // Explicitly failed in-band CommTerminal on either endpoint breaks link closure.
            if ((txE && txE->ms.commLinkFailedForFrequency(spec.frequencyHz)) ||
                (rxE && rxE->ms.commLinkFailedForFrequency(spec.frequencyHz))) {
                return true;
            }
            // Non-LOS SATCOM / HF skywave nets do not use direct slant terrestrial link budgets unless jammed.
            if (world.noiseJammers_.empty() && !spec.lineOfSight) return false;

            constexpr double kPi = 3.14159265358979323846;
            constexpr double kLight = 299792458.0;
            // Minimum post-despreading Eb/(N0 + J0) for coded tactical QPSK/MSK packet decode (8 dB threshold).
            constexpr double kRequiredSirDb = 8.0;
            // Tactical avionics LNA/receiver thermal noise floor: k_B * T0 (-204 dBW/Hz at 290 K) + 6 dB NF + 10*log10(R_b).
            constexpr double kThermalNoiseDensityDbwHz = -204.0 + 6.0;

            // Resolve physical RF link parameters from operating CommTerminal payloads on tx/rx;
            // fall back to NetSpec tactical baseline ONLY for C2 nodes or aircraft without operating comm payloads.
            ms::CommLinkParams txParams{};
            const bool hasTxTerm = txE && txE->ms.commLinkForFrequency(spec.frequencyHz, txParams);
            ms::CommLinkParams rxParams{};
            const bool hasRxTerm = rxE && rxE->ms.commLinkForFrequency(spec.frequencyHz, rxParams);

            const double txPowerW = hasTxTerm ? txParams.txPowerW : 200.0;
            const double txGainDbi = hasTxTerm ? txParams.rxGainDbi : 0.0;
            const double rxGainDbi = hasRxTerm ? rxParams.rxGainDbi : 0.0;
            // RTCA DO-181F / MIL-STD-6016 monopole blade-antenna elevation pattern & airframe bank shadowing
            // on LOS omnidirectional tactical links (0.0 dB within +-45 deg of wing plane, -15 dB at +-90 deg).
            double bladeTxDb = 0.0, bladeRxDb = 0.0;
            if (spec.lineOfSight && (txGainDbi <= 6.0 || rxGainDbi <= 6.0)) {
                double txEcef[3] = {}, rxEcef[3] = {};
                bool haveTx = false, haveRx = false;
                const sim::VehicleState* txState = nullptr;
                const sim::VehicleState* rxState = nullptr;
                if (txE && txE->slot < world.pool_->states().size()) {
                    txState = &world.pool_->states()[txE->slot];
                    txEcef[0] = txState->positionEcef[0]; txEcef[1] = txState->positionEcef[1]; txEcef[2] = txState->positionEcef[2];
                    haveTx = true;
                } else {
                    double la = 0.0, lo = 0.0, h = 0.0;
                    if (locate(from, la, lo, h)) { ms::rf::geodeticToEcef(la, lo, h, txEcef); haveTx = true; }
                }
                if (rxE && rxE->slot < world.pool_->states().size()) {
                    rxState = &world.pool_->states()[rxE->slot];
                    rxEcef[0] = rxState->positionEcef[0]; rxEcef[1] = rxState->positionEcef[1]; rxEcef[2] = rxState->positionEcef[2];
                    haveRx = true;
                } else {
                    double la = 0.0, lo = 0.0, h = 0.0;
                    if (locate(to, la, lo, h)) { ms::rf::geodeticToEcef(la, lo, h, rxEcef); haveRx = true; }
                }
                if (haveTx && haveRx) {
                    if (txState && txGainDbi <= 6.0) bladeTxDb = ms::comm_payload::bladeAntennaGainTowardsDb(*txState, rxEcef);
                    if (rxState && rxGainDbi <= 6.0) bladeRxDb = ms::comm_payload::bladeAntennaGainTowardsDb(*rxState, txEcef);
                }
            }
            const double rxBwHz = hasRxTerm
                                      ? std::max(1.0e3, rxParams.channelBwHz)
                                      : std::clamp(spec.dataRateBps * 50.0, 250.0e3, 3.0e6);
            // Baseline compatibility margin: 18 dB processing gain - 8 dB SIR = 10 dB J/S margin (matches prior NetSpec).
            const double processingGainDb = hasRxTerm ? rxParams.processingGainDb : 18.0;
            const double thermalNoiseDbw =
                kThermalNoiseDensityDbwHz + 10.0 * std::log10(std::max(spec.dataRateBps, 2400.0));
            const double sigFsplDb =
                20.0 * std::log10(4.0 * kPi * std::max(rangeM, 1.0) * std::max(spec.frequencyHz, 1.0) / kLight);
            const double clearAirRxDbw =
                10.0 * std::log10(std::max(txPowerW, 1e-12)) + txGainDbi + bladeTxDb + rxGainDbi + bladeRxDb - sigFsplDb;

            // Exact conservative O(1) fast-path for unjammed clear-air sub-10 GHz links with abundant thermal SNR margin
            // (Where::locate + Dms terrain LOS already enforces horizon/terrain clearance; ITU-R P.676/P.838/P.840 loss < 2 dB).
            if (world.noiseJammers_.empty() && world.environment_.precipitation <= 0.01 &&
                world.environment_.cloudCover <= 0.01 &&
                spec.frequencyHz < 10.0e9 && (clearAirRxDbw - thermalNoiseDbw) > (kRequiredSirDb + 15.0)) {
                return false;
            }

            // Textbook FHSS / spread-spectrum jamming budget (Torrieri / Poisel):
            // Effective spread passband W_ss = B_ch * G_p centered at spec.frequencyHz (clamped inside the
            // terminal's RF tuning band when the terminal spans >= W_ss). Post-despreading jammer power in
            // channel B_ch is J_eff = P_rx_in_spread / G_p = P_rx_in_spread * (B_ch / W_ss), matching spot
            // jamming (P_rx / G_p), partial-band jamming, and full-band barrage jamming ((P_rx / B_J) * B_ch)
            // without double-discounting processingGainDb.
            double effJamDbw = -std::numeric_limits<double>::infinity();
            if (!world.noiseJammers_.empty()) {
                const double gpLin = std::pow(10.0, std::max(0.0, processingGainDb) / 10.0);
                const double spreadBwHz = rxBwHz * gpLin;
                double ssLoHz = spec.frequencyHz - 0.5 * spreadBwHz;
                double ssHiHz = spec.frequencyHz + 0.5 * spreadBwHz;
                if (hasRxTerm && (rxParams.bandMaxHz - rxParams.bandMinHz) >= spreadBwHz &&
                    spec.frequencyHz >= rxParams.bandMinHz && spec.frequencyHz <= rxParams.bandMaxHz) {
                    if (ssLoHz < rxParams.bandMinHz) {
                        ssLoHz = rxParams.bandMinHz;
                        ssHiHz = ssLoHz + spreadBwHz;
                    } else if (ssHiHz > rxParams.bandMaxHz) {
                        ssHiHz = rxParams.bandMaxHz;
                        ssLoHz = ssHiHz - spreadBwHz;
                    }
                }

                // Effective post-processing jammer power (dBW) at `to` depends solely on receiver geometry, spread band,
                // and jammers, never on `from` — cache per step so N-to-N broadcasts evaluate each receiver once.
                // Accumulate in dBW via log-sum-exp so heavy Ku/Ka-band rain attenuation (>300 dB) never underflows or
                // gets distorted by an artificial linear power floor.
                const RxJamKey rjk{to, spec.frequencyHz, ssLoHz, ssHiHz, rxGainDbi, processingGainDb, spec.lineOfSight};
                if (const auto it = rxJamCache_.find(rjk); it != rxJamCache_.end()) {
                    effJamDbw = it->second;
                } else {
                    double latB = 0.0, lonB = 0.0, hB = 0.0;
                    if (locate(to, latB, lonB, hB)) {
                        double rxEcef[3];
                        if (rxE) {
                            const sim::VehicleState& rs = world.pool_->states()[rxE->slot];
                            rxEcef[0] = rs.positionEcef[0], rxEcef[1] = rs.positionEcef[1], rxEcef[2] = rs.positionEcef[2];
                        } else {
                            ms::rf::geodeticToEcef(latB, lonB, hB, rxEcef);
                        }
                        const double gpDb = std::max(0.0, processingGainDb);
                        for (const ms::Emission& em : world.noiseJammers_) {
                            if (!em.state || em.entity == to || !(em.powerW > 0.0)) continue;
                            const double jBwHz = std::max(1.0, em.bandwidthHz);
                            const double jLo = em.frequencyHz - 0.5 * jBwHz;
                            const double jHi = em.frequencyHz + 0.5 * jBwHz;
                            const double ovSpreadHz = std::min(jHi, ssHiHz) - std::max(jLo, ssLoHz);
                            if (!(ovSpreadHz > 0.0)) continue;
                            const double dx = rxEcef[0] - em.state->positionEcef[0];
                            const double dy = rxEcef[1] - em.state->positionEcef[1];
                            const double dz = rxEcef[2] - em.state->positionEcef[2];
                            const double jamRangeM = std::max(1.0, std::sqrt(dx * dx + dy * dy + dz * dz));
                            const double fsplDb = 20.0 * std::log10(4.0 * kPi * jamRangeM * std::max(spec.frequencyHz, 1.0) / kLight);
                            double jamLossDb = fsplDb;
                            if (spec.lineOfSight) {
                                const bool fwd = em.entity < to;
                                const PathKey pkey{fwd ? em.entity : to, fwd ? to : em.entity, spec.frequencyHz};
                                if (const PathExcess* cached = world.pathExcess_.find(pkey);
                                    cached && cached->hasLoss && world.simTime_ - cached->timeS < 1.0) {
                                    jamLossDb = fsplDb + cached->excessDb;
                                } else {
                                    ms::rf::PathOptions po;
                                    po.frequencyHz = spec.frequencyHz;
                                    po.ground = world.ground_.get();
                                    world.applyEnvironmentRain(po);
                                    const ms::rf::Terminal tA{em.state->latitudeRad, em.state->longitudeRad, em.state->altitudeMslM};
                                    const ms::rf::Terminal tB{latB, lonB, hB};
                                    const auto path = fwd ? ms::rf::computePath(tA, tB, po) : ms::rf::computePath(tB, tA, po);
                                    if (!std::isfinite(path.totalDb) || !std::isfinite(path.freeSpaceDb)) {
                                        world.pathExcess_.put(pkey, PathExcess{world.simTime_, 0.0, path.terrainMasked, false});
                                        continue;
                                    }
                                    const double excess = std::max(0.0, path.totalDb - path.freeSpaceDb);
                                    world.pathExcess_.put(pkey, PathExcess{world.simTime_, excess, path.terrainMasked, true});
                                    jamLossDb = fsplDb + excess;
                                }
                            }
                            const double jTxGainDbi = em.gainTowardsDbi(rxEcef);
                            const double jRxBladeDb = (spec.lineOfSight && rxGainDbi <= 6.0 && rxE && rxE->slot < world.pool_->states().size())
                                                          ? ms::comm_payload::bladeAntennaGainTowardsDb(world.pool_->states()[rxE->slot], em.state->positionEcef)
                                                          : 0.0;
                            const double frac = std::clamp(ovSpreadHz / jBwHz, 0.0, 1.0);
                            if (!(frac > 0.0)) continue;
                            const double jDbw = 10.0 * std::log10(em.powerW) + jTxGainDbi + rxGainDbi + jRxBladeDb - jamLossDb
                                              + 10.0 * std::log10(frac) - gpDb;
                            if (!std::isfinite(jDbw)) continue;
                            if (!std::isfinite(effJamDbw)) {
                                effJamDbw = jDbw;
                            } else {
                                const double hi = std::max(effJamDbw, jDbw);
                                const double lo = std::min(effJamDbw, jDbw);
                                effJamDbw = hi + 10.0 * std::log10(1.0 + std::pow(10.0, (lo - hi) / 10.0));
                            }
                        }
                    }
                    rxJamCache_.emplace(rjk, effJamDbw);
                }
            }

            double sigLossDb = sigFsplDb;
            // Apply symmetric full-path excess loss (ITU-R P.528 diffraction + P.676 gas + P.838-3 rain) to the
            // friendly signal path even when unjammed so Ku/Ka-band links (e.g. MADL 15 GHz) degrade honestly in heavy rain!
            if (spec.lineOfSight) {
                const bool sFwd = from < to;
                const PathKey sKey{sFwd ? from : to, sFwd ? to : from, spec.frequencyHz};
                if (const PathExcess* cached = world.pathExcess_.find(sKey);
                    cached && cached->hasLoss && world.simTime_ - cached->timeS < 1.0) {
                    sigLossDb = sigFsplDb + cached->excessDb;
                } else {
                    double latA = 0.0, lonA = 0.0, hA = 0.0;
                    double latB = 0.0, lonB = 0.0, hB = 0.0;
                    if (locate(from, latA, lonA, hA) && locate(to, latB, lonB, hB)) {
                        ms::rf::PathOptions po;
                        po.frequencyHz = spec.frequencyHz;
                        po.ground = world.ground_.get();
                        world.applyEnvironmentRain(po);
                        const ms::rf::Terminal tA{latA, lonA, hA};
                        const ms::rf::Terminal tB{latB, lonB, hB};
                        const auto path = sFwd ? ms::rf::computePath(tA, tB, po) : ms::rf::computePath(tB, tA, po);
                        if (std::isfinite(path.totalDb) && std::isfinite(path.freeSpaceDb)) {
                            const double excess = std::max(0.0, path.totalDb - path.freeSpaceDb);
                            world.pathExcess_.put(sKey, PathExcess{world.simTime_, excess, path.terrainMasked, true});
                            sigLossDb = sigFsplDb + excess;
                        }
                    }
                }
            }
            const double rxSignalDbw = 10.0 * std::log10(std::max(txPowerW, 1e-12)) + txGainDbi + bladeTxDb + rxGainDbi + bladeRxDb - sigLossDb;
            // Combine receiver thermal noise N_th and post-despreading jammer J_eff via exact log-sum-exp.
            double totalNoiseJamDbw = thermalNoiseDbw;
            if (std::isfinite(effJamDbw)) {
                const double hi = std::max(thermalNoiseDbw, effJamDbw);
                const double lo = std::min(thermalNoiseDbw, effJamDbw);
                totalNoiseJamDbw = hi + 10.0 * std::log10(1.0 + std::pow(10.0, (lo - hi) / 10.0));
            }
            const double sinrEffDb = rxSignalDbw - totalNoiseJamDbw;
            return sinrEffDb < kRequiredSirDb;
        }
    };
    dms_.step(simTime_, Where(*this), ground_.get(), dmsRng_);
    maCore_.step(*this); // (C2's commands, as each platform's MA core takes them)
}

std::uint32_t World::vehicles(std::uint32_t* ids, std::uint32_t max) const noexcept {
    std::uint32_t n = 0; // (by slot: the same order every step)
    for (const auto& e : entries_)
        if (e) {
            if (n < max) ids[n] = e->info.id;
            ++n;
        }
    return n;
}

const sim::VehicleState* World::vehicleState(std::uint32_t id) const noexcept {
    if (id >= kDesignations) [[unlikely]] { // (a designation: its track's estimate, AB-2b)
        const Designation* d = designation(id);
        return d && d->valid ? &d->estimate : nullptr;
    }
    const Entry* e = entry(id);
    if (!e) return nullptr;
    return e->slidePoseActive ? &e->slideState : &pool_->states()[e->slot];
}

const sim::VehicleState* World::StepView::vehicleState(std::uint32_t id) const noexcept {
    if (id >= kDesignations) [[unlikely]] { // (its estimate as the step began: refreshed before it)
        const Designation* d = world_.designation(id);
        return d && d->valid ? &d->estimate : nullptr;
    }
    const Entry* e = world_.entry(id);
    return e ? &world_.stepStates_[e->slot] : nullptr;
}

std::uint32_t World::designateLink(std::uint32_t owner, comm::SystemId source, std::uint16_t payload, std::uint64_t track) {
    if (!entry(owner)) return 0;
    const comm::LinkTrack* t = dms_.linkTrack(owner, source, payload, track);
    if (!t) return 0;
    const auto estimate=estimateOf(*t,simTime_);
    if (!estimate) return 0;
    Designation d;
    d.id = kDesignations + static_cast<std::uint32_t>(designations_.size()) + 1;
    d.owner = owner, d.payload = payload, d.track = track, d.source = source, d.valid = true, d.estimate = *estimate;
    designations_.push_back(d);
    return d.id;
}

std::uint32_t World::designate(std::uint32_t owner, std::uint16_t payload, std::uint64_t track) {
    if (!entry(owner)) return 0;
    for (const ms::AmtiTrack& t : amtiTracks(owner, payload))
        if (t.id == track) {
            const auto estimate=estimateOf(t);
            if (!estimate) return 0;
            Designation d;
            d.id = kDesignations + static_cast<std::uint32_t>(designations_.size()) + 1;
            d.owner = owner, d.payload = payload, d.track = track, d.valid = true, d.estimate = *estimate;
            designations_.push_back(d);
            return d.id;
        }
    return 0;
}

bool World::undesignate(std::uint32_t owner, std::uint32_t target) {
    if (target <= kDesignations || target - kDesignations > designations_.size()) return false;
    Designation& d = designations_[target - kDesignations - 1];
    if (d.owner != owner || !d.valid) return false;
    d.valid = false;d.retiredV1=true;
    return true;
}

const World::Designation* World::designation(std::uint32_t target) const noexcept {
    if (target <= kDesignations || target - kDesignations > designations_.size()) return nullptr;
    return &designations_[target - kDesignations - 1];
}

std::vector<World::Designation> World::designations(std::uint32_t owner) const {
    std::vector<Designation> out;
    for (const Designation& d : designations_)
        if (d.owner == owner && !d.fusedEntityV1) out.push_back(d);
    return out;
}

void World::refreshDesignations() {
    for (Designation& d : designations_) {
        if (!d.valid) continue;
        d.valid = false; // (lapsed, unless its track is still held)
        if (!entry(d.owner)) continue;
        if(d.fusedEntityV1) {
            if(const auto fused=fusedWeaponInputV1(d.owner,d.id)) {
                sim::VehicleState state{};
                if(resolveWeaponTarget(d.owner,d.id,state))d.estimate=state,d.valid=true;
            }
            continue;
        }
        if (d.source != comm::kNoSystem) { // (a network track: its last report, carried forward)
            if (const comm::LinkTrack* t = dms_.linkTrack(d.owner, d.source, d.payload, d.track))
                if (const auto estimate=estimateOf(*t,simTime_)) d.estimate=*estimate,d.valid=true;
            continue;
        }
        for (const ms::AmtiTrack& t : amtiTracks(d.owner, d.payload))
            if (t.id == d.track) {
                if (const auto estimate=estimateOf(t)) d.estimate=*estimate,d.valid=true;
                break;
            }
    }
}

const effects::SensedState* World::sensedState(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? &e->sensed : nullptr;
}

sim::FlightModel* World::model(std::uint32_t id) noexcept {
    Entry* e = entry(id);
    return e ? &pool_->vehicle(e->slot) : nullptr;
}

const sim::ControlInputs* World::inputs(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? &e->inputs : nullptr;
}

bool World::command(std::uint32_t id, const control::Command& command) {
    Entry* e = entry(id);
    if (!e) return false;
    if (e->host.updateLegacy(command)) return true; // the per-step path: a new setpoint, same activity
    return commandResult(id, command).accepted();
}

bool World::command(std::uint32_t id, const control::Command& command, control::ControllerId controller) {
    Entry* e = entry(id);
    if (!e) return false;
    if (controller > kAgentControllers && (std::holds_alternative<control::BehaviorCommand>(command) ||
                                           std::holds_alternative<control::MustFlyCommand>(command)) &&
        agentRefusal(id, controller, &command) != control::Reason::None)
        return false;
    if (std::holds_alternative<control::BehaviorCommand>(command)) e->catalog->refresh();
    // (the per-step path: an update of the live activity - a new setpoint - else a NEW as the controller's)
    const control::CommandResult r = e->host.command(command, pool_->states()[e->slot], simTime_, controller);
    if (r.accepted() && r.activity != e->commanded) { // a new activity (an update keeps its level)
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r.accepted();
}

control::CommandResult World::commandResult(std::uint32_t id, const control::Command& command) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        return r;
    }
    if (std::holds_alternative<control::BehaviorCommand>(command)) e->catalog->refresh();
    const control::CommandResult r = e->host.command(command, pool_->states()[e->slot], simTime_);
    if (r.accepted() && r.activity != e->commanded) { // a new activity (an update keeps its level)
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::Command& command, const control::CommandOptions& options) {
    if (options.controller > kAgentControllers) [[unlikely]] { // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(id, options.controller, &command, nullptr); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = options.commandId;
            return r;
        }
        // C2's overrides in force: its HSA flies them (AB-5b)
        if (std::holds_alternative<control::HsaCommand>(command) && maCore_.hasOverrides(id)) {
            control::HsaCommand h = std::get<control::HsaCommand>(command);
            maCore_.applyOverrides(id, h);
            return submitChecked(id, control::Command(h), options);
        }
    }
    return submitChecked(id, command, options);
}

control::CommandResult World::submitChecked(std::uint32_t id, const control::Command& command, const control::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    if (std::holds_alternative<control::BehaviorCommand>(command)) e->catalog->refresh();
    control::CommandResult r = e->host.submit(command, options, pool_->states()[e->slot], simTime_);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::RouteCommand& route, Span<const control::Waypoint> waypoints,
                                     const control::CommandOptions& options, Span<const control::RouteLoiter> loiters,
                                     Span<const control::RouteState> states, Span<const control::RoutePath> paths,
                                     Span<const control::RouteBranch> branches, Span<const control::RouteTerminator> terminators) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    std::vector<control::Waypoint> overridden; // (an agent's route flies C2's overrides in force: AB-5b)
    if (options.controller > kAgentControllers && maCore_.hasOverrides(id)) [[unlikely]] {
        overridden.assign(waypoints.begin(), waypoints.end());
        maCore_.applyOverrides(id, overridden);
        waypoints = Span<const control::Waypoint>(overridden.data(), overridden.size());
    }
    control::CommandResult r =
        e->host.submit(route, waypoints, options, pool_->states()[e->slot], simTime_, loiters, states, paths, branches, terminators);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::MustFlyCommand& mustFly, const control::OpZone& zone,
                                     const control::CommandOptions& options) {
    if (options.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(id, options.controller, nullptr, &mustFly); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = options.commandId;
            return r;
        }
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    control::CommandResult r = e->host.submit(mustFly, &zone, options, pool_->states()[e->slot], simTime_);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::MustFlyCommand& mustFly, const control::OpLine& line,
                                     const control::CommandOptions& options) {
    if (options.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(id, options.controller, nullptr, &mustFly); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = options.commandId;
            return r;
        }
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    control::CommandResult r = e->host.submit(mustFly, &line, options, pool_->states()[e->slot], simTime_);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::MustFlyCommand& mustFly, const control::OpVolume& volume,
                                     const control::CommandOptions& options) {
    if (options.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(id, options.controller, nullptr, &mustFly); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = options.commandId;
            return r;
        }
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    control::CommandResult r = e->host.submit(mustFly, &volume, options, pool_->states()[e->slot], simTime_);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::PatternCommand& pattern, const control::PatternShape& shape,
                                     const control::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    control::CommandResult r = e->host.submit(pattern, shape, options, pool_->states()[e->slot], simTime_);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::CurveCommand& curve, Span<const control::BezierSegment> segments,
                                     const control::CommandOptions& options, const control::CurveShape* shape) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    control::CommandResult r = e->host.submit(curve, segments, options, pool_->states()[e->slot], simTime_, shape);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::CurveCommand& curve, Span<const control::NurbsSegment> segments,
                                     const control::CommandOptions& options, const control::CurveShape* shape) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    control::CommandResult r = e->host.submit(curve, segments, options, pool_->states()[e->slot], simTime_, shape);
    r.commandId = options.commandId;
    if (r.accepted()) {
        e->commanded = r.activity;
        levelChanged(*e);
    }
    return r;
}

control::CommandResult World::submit(std::uint32_t id, const control::SupportCommand& command, const control::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    control::CommandResult r = e->host.submit(command, options, pool_->states()[e->slot], simTime_);
    r.commandId = options.commandId;
    if (r.accepted() && std::holds_alternative<control::EnginesCommand>(command)) levelChanged(*e); // thrust left the cascade
    return r;
}

control::Reason World::setVehicleDefault(std::uint32_t id, control::VehicleDefault mode) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    const control::Reason r = e->host.setVehicleDefault(mode);
    if (r == control::Reason::None) levelChanged(*e);
    return r;
}

control::VehicleDefault World::vehicleDefault(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? e->host.vehicleDefault() : control::VehicleDefault::Neutral;
}

control::Reason World::setProtection(std::uint32_t id, control::ProtectionMode mode) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    e->host.setProtection(mode);
    return control::Reason::None;
}

control::ProtectionMode World::protection(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? e->host.protection() : control::ProtectionMode::Off;
}

control::EnvelopeStatus World::envelope(std::uint32_t id) {
    Entry* e = entry(id);
    return e ? e->host.envelope() : control::EnvelopeStatus{};
}

namespace {

control::CommandResult unknownActivity(control::ActivityId activity) {
    control::CommandResult r;
    r.reason = control::Reason::UnknownActivity;
    r.activity = activity;
    return r;
}

} // namespace

namespace {

/// A refused UPDATE or CANCEL echoes the command id of the activity it addressed, as an accepted one does.
void echo(const control::CapabilityHost& host, control::CommandResult& r) noexcept {
    if (r.status == control::CommandStatus::Rejected && r.activity && !r.commandId)
        if (const control::ActivityRecord* a = host.activity(r.activity)) r.commandId = a->commandId;
}

} // namespace

std::vector<control::CommandResult> World::submitBatch(std::uint32_t id, Span<const control::BatchCommand> batch,
                                                       std::vector<control::CommandDetails>* details) {
    std::vector<control::CommandResult> out;
    out.reserve(batch.size());
    if (details) details->clear(), details->reserve(batch.size());
    for (const control::BatchCommand& b : batch) {
        if (b.marshall) { // (in place of its command: 4.46)
            out.push_back(submit(id, *b.marshall, b.shape ? *b.shape : control::PatternShape{}, b.options));
        } else if (b.intercept) { // (likewise: 4.47)
            out.push_back(submit(id, *b.intercept, b.options));
        } else if (const auto* support = std::get_if<control::SupportCommand>(&b.command)) {
            out.push_back(submit(id, *support, b.options));
        } else {
            const control::Command& c = std::get<control::Command>(b.command);
            if (const auto* route = std::get_if<control::RouteCommand>(&c))
                out.push_back(submit(id, *route, b.waypoints, b.options, b.loiters, b.states, b.paths, b.branches, b.terminators));
            else if (const auto* curve = std::get_if<control::CurveCommand>(&c))
                out.push_back(b.nurbs.empty() ? submit(id, *curve, b.segments, b.options, b.curveShape) : submit(id, *curve, b.nurbs, b.options, b.curveShape));
            else if (const auto* pattern = std::get_if<control::PatternCommand>(&c); pattern && b.shape) out.push_back(submit(id, *pattern, *b.shape, b.options));
            else if (const auto* mustFly = std::get_if<control::MustFlyCommand>(&c); mustFly && (b.zone || b.line || b.volume)) {
                if ((b.zone ? 1 : 0) + (b.line ? 1 : 0) + (b.volume ? 1 : 0) > 1) { // (a zone, a corridor or a volume: one)
                    control::CommandResult r;
                    r.reason = control::Reason::InvalidParameter, r.commandId = b.options.commandId;
                    out.push_back(r);
                } else {
                    out.push_back(b.zone   ? submit(id, *mustFly, *b.zone, b.options)
                                  : b.line ? submit(id, *mustFly, *b.line, b.options)
                                           : submit(id, *mustFly, *b.volume, b.options));
                }
            }
            else out.push_back(submit(id, c, b.options));
        }
        if (details) {
            const control::CommandDetails* d = commandDetails(id);
            details->push_back(d ? *d : control::CommandDetails{});
        }
    }
    return out;
}

const control::CommandDetails* World::commandDetails(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? &e->host.details() : nullptr;
}

control::CommandResult World::update(control::ActivityId activity, const control::SupportCommand& setpoint) {
    return update(control::Source::Policy, activity, setpoint);
}

control::CommandResult World::update(control::ActivityId activity, const control::Command& setpoint) {
    return update(control::Source::Policy, activity, setpoint);
}

control::CommandResult World::update(control::ActivityId activity, const control::RouteCommand& route, Span<const control::Waypoint> waypoints,
                                     Span<const control::RouteLoiter> loiters, Span<const control::RouteState> states,
                                     Span<const control::RoutePath> paths, Span<const control::RouteBranch> branches,
                                     Span<const control::RouteTerminator> terminators) {
    return update(control::Source::Policy, activity, route, waypoints, loiters, states, paths, branches, terminators);
}

control::CommandResult World::update(control::ActivityId activity, const control::CurveCommand& curve, Span<const control::BezierSegment> segments,
                                     const control::CurveShape* shape) {
    return update(control::Source::Policy, activity, curve, segments, shape);
}

control::CommandResult World::update(control::ActivityId activity, const control::CurveCommand& curve, Span<const control::NurbsSegment> segments,
                                     const control::CurveShape* shape) {
    return update(control::Source::Policy, activity, curve, segments, shape);
}

control::CommandResult World::update(control::ActivityId activity, const control::PatternCommand& pattern, const control::PatternShape& shape) {
    return update(control::Source::Policy, activity, pattern, shape);
}

control::CommandResult World::update(control::ActivityId activity, const control::MustFlyCommand& mustFly, const control::OpZone& zone) {
    return update(control::Source::Policy, activity, mustFly, zone);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::MustFlyCommand& mustFly,
                                     const control::OpZone& zone) {
    if (caller.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(control::activityVehicle(activity), caller.controller, nullptr, &mustFly); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = 0;
            return r;
        }
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, mustFly, &zone, pool_->states()[e->slot], caller);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::update(control::ActivityId activity, const control::MustFlyCommand& mustFly, const control::OpLine& line) {
    return update(control::Source::Policy, activity, mustFly, line);
}

control::CommandResult World::update(control::ActivityId activity, const control::MustFlyCommand& mustFly, const control::OpVolume& volume) {
    return update(control::Source::Policy, activity, mustFly, volume);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::MustFlyCommand& mustFly,
                                     const control::OpVolume& volume) {
    if (caller.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(control::activityVehicle(activity), caller.controller, nullptr, &mustFly); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = 0;
            return r;
        }
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, mustFly, &volume, pool_->states()[e->slot], caller);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::MustFlyCommand& mustFly,
                                     const control::OpLine& line) {
    if (caller.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(control::activityVehicle(activity), caller.controller, nullptr, &mustFly); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = 0;
            return r;
        }
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, mustFly, &line, pool_->states()[e->slot], caller);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::cancel(control::ActivityId activity) { return cancel(control::Source::Policy, activity); }

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::SupportCommand& setpoint) {
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, setpoint, caller);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::Command& setpoint) {
    if (caller.controller > kAgentControllers) [[unlikely]] // (ADR-31: an agent's command names no other aircraft)
        if (const auto refused = agentRefusal(control::activityVehicle(activity), caller.controller, &setpoint, nullptr); refused != control::Reason::None) {
            control::CommandResult r;
            r.reason = refused, r.commandId = 0;
            return r;
        }
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, setpoint, pool_->states()[e->slot], caller);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::RouteCommand& route,
                                     Span<const control::Waypoint> waypoints, Span<const control::RouteLoiter> loiters,
                                     Span<const control::RouteState> states, Span<const control::RoutePath> paths,
                                     Span<const control::RouteBranch> branches, Span<const control::RouteTerminator> terminators) {
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r =
            e->host.update(activity, route, waypoints, pool_->states()[e->slot], caller, loiters, states, paths, branches, terminators);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::CurveCommand& curve,
                                     Span<const control::BezierSegment> segments, const control::CurveShape* shape) {
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, curve, segments, pool_->states()[e->slot], caller, shape);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::CurveCommand& curve,
                                     Span<const control::NurbsSegment> segments, const control::CurveShape* shape) {
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, curve, segments, pool_->states()[e->slot], caller, shape);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::update(control::Caller caller, control::ActivityId activity, const control::PatternCommand& pattern,
                                     const control::PatternShape& shape) {
    if (Entry* e = entry(control::activityVehicle(activity))) {
        control::CommandResult r = e->host.update(activity, pattern, shape, pool_->states()[e->slot], caller);
        echo(e->host, r);
        return r;
    }
    return unknownActivity(activity);
}

control::CommandResult World::cancel(control::Caller caller, control::ActivityId activity) {
    Entry* e = entry(control::activityVehicle(activity));
    if (!e) return unknownActivity(activity);
    control::CommandResult r = e->host.cancel(activity, pool_->states()[e->slot], simTime_, caller);
    echo(e->host, r);
    if (r.status == control::CommandStatus::Canceled) levelChanged(*e);
    return r;
}

control::CommandResult World::activityCommand(control::Caller caller, control::ActivityId activity, control::ActivityCommand command,
                                              control::Rank rank) {
    Entry* e = entry(control::activityVehicle(activity));
    if (!e) return unknownActivity(activity);
    control::CommandResult r = e->host.activityCommand(activity, command, rank, pool_->states()[e->slot], simTime_, caller);
    echo(e->host, r);
    if (r.accepted()) levelChanged(*e); // (what flew may have stopped, or what waited started)
    return r;
}

control::CommandResult World::commandBranch(control::Caller caller, control::ActivityId activity, std::uint32_t branch, bool commanded) {
    Entry* e = entry(control::activityVehicle(activity));
    if (!e) return unknownActivity(activity);
    control::CommandResult r = e->host.commandBranch(activity, branch, commanded, caller);
    echo(e->host, r);
    return r;
}

control::Reason World::storeTask(std::uint32_t id, control::TaskId task, const control::Command& command, Span<const control::Waypoint> waypoints,
                                 Span<const control::BezierSegment> segments, control::TaskRepetition repetition, const control::PatternShape* shape) {
    control::BatchCommand item;
    item.command = command, item.waypoints = waypoints, item.segments = segments, item.shape = shape;
    return storeTask(id, task, item, repetition);
}

control::Reason World::storeTask(std::uint32_t id, control::TaskId task, const control::BatchCommand& item, control::TaskRepetition repetition) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    const auto* command = std::get_if<control::Command>(&item.command);
    if (!command) return control::Reason::InvalidParameter; // (a flight or guidance command is kept)
    if (item.marshall) return control::Reason::InvalidParameter; // (a marshall's slot is its stack's at its NEW: never a task - 4.46)
    if (item.intercept) return control::Reason::NotImplemented;  // (a route intercept kept as a task: not built - 4.47)
    if (std::holds_alternative<control::BehaviorCommand>(*command)) e->catalog->refresh();
    std::vector<control::NurbsSegment> made; // (Bezier segments, each made one)
    if (item.nurbs.empty())
        for (const control::BezierSegment& b : item.segments) made.push_back(control::NurbsSegment::of(b));
    const Span<const control::NurbsSegment> segments = item.nurbs.empty() ? Span<const control::NurbsSegment>(made) : item.nurbs;
    return e->host.storeTask(task, *command, item.waypoints, segments, repetition, item.shape, item.curveShape, item.loiters, item.states,
                             item.paths, item.branches, item.terminators, item.zone, item.line, item.volume);
}

control::CommandResult World::commandTask(std::uint32_t id, control::TaskId task, const control::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        r.commandId = options.commandId;
        return r;
    }
    e->catalog->refresh(); // (a behaviour's)
    control::CommandResult r = e->host.commandTask(task, options, pool_->states()[e->slot], simTime_);
    r.commandId = options.commandId;
    if (r.accepted()) levelChanged(*e);
    return r;
}

control::CommandResult World::cancelTask(std::uint32_t id, control::TaskId task, control::Caller caller) {
    Entry* e = entry(id);
    if (!e) {
        control::CommandResult r;
        r.reason = control::Reason::UnknownVehicle;
        return r;
    }
    control::CommandResult r = e->host.cancelTask(task, pool_->states()[e->slot], simTime_, caller);
    if (r.status == control::CommandStatus::Canceled) levelChanged(*e);
    return r;
}

control::Reason World::removeTask(std::uint32_t id, control::TaskId task) {
    Entry* e = entry(id);
    return e ? e->host.removeTask(task) : control::Reason::UnknownVehicle;
}

std::optional<control::TaskStatus> World::taskStatus(std::uint32_t id, control::TaskId task) {
    Entry* e = entry(id);
    control::TaskStatus s;
    if (!e || !e->host.taskStatus(task, s)) return std::nullopt;
    return s;
}

std::vector<control::TaskStatus> World::tasks(std::uint32_t id) {
    Entry* e = entry(id);
    return e ? e->host.tasks() : std::vector<control::TaskStatus>{};
}

control::Reason World::publishPlan(std::uint32_t id, const control::RoutePlan& plan) {
    Entry* e = entry(id);
    return e ? e->host.publishPlan(plan) : control::Reason::UnknownVehicle;
}

control::PlanCommandResult World::planCommand(std::uint32_t id, control::PlanId plan, control::PlanCommand command,
                                              const control::CommandOptions& options) {
    Entry* e = entry(id);
    if (!e) {
        control::PlanCommandResult r;
        r.plan = plan, r.command = command, r.reason = control::Reason::UnknownVehicle;
        r.check.commandId = options.commandId;
        return r;
    }
    control::PlanCommandResult r = e->host.planCommand(plan, command, options, pool_->states()[e->slot], simTime_);
    r.check.commandId = options.commandId;
    if (r.completed && (command == control::PlanCommand::Activate || command == control::PlanCommand::Deactivate)) levelChanged(*e);
    return r;
}

control::PlanCommandResult World::abortPlan(std::uint32_t id, control::PlanId plan, control::Reason reason) {
    Entry* e = entry(id);
    if (!e) {
        control::PlanCommandResult r;
        r.plan = plan, r.command = control::PlanCommand::Deactivate, r.reason = control::Reason::UnknownVehicle;
        return r;
    }
    control::PlanCommandResult r = e->host.abortPlan(plan, reason, pool_->states()[e->slot], simTime_);
    if (r.completed) levelChanged(*e);
    return r;
}

control::Reason World::removePlan(std::uint32_t id, control::PlanId plan) {
    Entry* e = entry(id);
    return e ? e->host.removePlan(plan) : control::Reason::UnknownVehicle;
}

std::optional<control::PlanStatus> World::planStatus(std::uint32_t id, control::PlanId plan) const {
    const Entry* e = entry(id);
    control::PlanStatus s;
    if (!e || !e->host.planStatus(plan, s)) return std::nullopt;
    return s;
}

std::vector<control::PlanStatus> World::plans(std::uint32_t id) const {
    const Entry* e = entry(id);
    return e ? e->host.plans() : std::vector<control::PlanStatus>{};
}

std::optional<control::RoutePlan> World::plan(std::uint32_t id, control::PlanId plan) const {
    const Entry* e = entry(id);
    control::RoutePlan p;
    if (!e || !e->host.plan(plan, p)) return std::nullopt;
    return p;
}

control::Reason World::loadPlan(std::uint32_t id, const control::RoutePlan& plan) {
    Entry* e = entry(id);
    return e ? e->host.loadPlan(plan) : control::Reason::UnknownVehicle;
}

control::Reason World::loadAirfield(std::uint32_t id, const control::Airfield& airfield) {
    Entry* e = entry(id);
    return e ? e->host.loadAirfield(airfield) : control::Reason::UnknownVehicle;
}

std::vector<control::Airfield> World::airfields(std::uint32_t id) const {
    const Entry* e = entry(id);
    return e ? e->host.airfields() : std::vector<control::Airfield>{};
}

std::optional<control::Airfield> World::airfield(std::uint32_t id, control::AirfieldId airfield) const {
    const Entry* e = entry(id);
    control::Airfield a;
    if (!e || !e->host.airfield(airfield, a)) return std::nullopt;
    return a;
}

control::PlanValidationResult World::validatePlan(std::uint32_t id, const control::RoutePlan& plan, const control::PlanValidation& v) {
    Entry* e = entry(id);
    if (!e) {
        control::PlanValidationResult r;
        r.check.reason = control::Reason::UnknownVehicle;
        return r;
    }
    return e->host.validatePlan(plan, v, pool_->states()[e->slot], simTime_);
}

control::PlanValidationResult World::validatePlan(std::uint32_t id, control::PlanId plan, const control::PlanValidation& v) {
    Entry* e = entry(id);
    if (!e) {
        control::PlanValidationResult r;
        r.check.reason = control::Reason::UnknownVehicle;
        return r;
    }
    return e->host.validatePlan(plan, v, pool_->states()[e->slot], simTime_);
}

bool World::activitySetpoint(control::ActivityId activity, control::Setpoint& out) const {
    const Entry* e = entry(control::activityVehicle(activity));
    return e && e->host.setpoint(activity, out);
}

bool World::activityArrival(control::ActivityId activity, control::ArrivalEstimate& out) const {
    const Entry* e = entry(control::activityVehicle(activity));
    return e && e->host.arrival(activity, out);
}

std::vector<control::EndPoint> World::endPoints(control::ActivityId activity, std::size_t max) const {
    const Entry* e = entry(control::activityVehicle(activity));
    return e ? e->host.endPoints(activity, max) : std::vector<control::EndPoint>{};
}

control::VehicleCommandState World::commandState(std::uint32_t id) const {
    const Entry* e = entry(id);
    return e ? e->host.commandState(pool_->states()[e->slot]) : control::VehicleCommandState{};
}

const control::ActivityRecord* World::activity(control::ActivityId activity) const noexcept {
    const Entry* e = entry(control::activityVehicle(activity));
    return e ? e->host.activity(activity) : nullptr;
}

std::vector<control::ActivityRecord> World::activities(std::uint32_t id) const {
    const Entry* e = entry(id);
    return e ? e->host.activities() : std::vector<control::ActivityRecord>{};
}

const std::vector<control::CapabilityDescriptor>& World::capabilities(std::uint32_t id) {
    static const std::vector<control::CapabilityDescriptor> none;
    Entry* e = entry(id);
    if (!e) return none;
    e->catalog->refresh();
    return e->catalog->descriptors();
}

control::CapabilityStatus World::capabilityStatus(std::uint32_t id, std::string_view capability) const {
    const Entry* e = entry(id);
    const int index = e ? e->catalog->find(capability) : -1;
    if (e && index >= 0) return e->host.status(static_cast<std::size_t>(index), pool_->states()[e->slot]);
    // what it does not offer: why (never Disabled, which means switched off)
    control::CapabilityStatus out;
    out.availability = control::Availability::Unavailable;
    out.reason = e ? e->support->refusal(capability) : control::Reason::UnknownVehicle;
    out.reasons = control::reasonBit(out.reason);
    out.description = control::reasonDescription(out.reason);
    return out;
}

const control::SupportInfo* World::support(std::uint32_t id, std::string_view feature) const noexcept {
    const Entry* e = entry(id);
    return e ? e->support->find(feature) : nullptr;
}

const control::SupportTable* World::supportTable(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? e->support.get() : nullptr;
}

const control::VehicleProfile* World::profile(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? e->profile.get() : nullptr;
}

void World::levelChanged(Entry& e) {
    static_assert(static_cast<int>(control::Level::Count) == ipc::kControlLevels,
                  "the stream names every control level (WorldLayout.h, kControlLevelNames)");
    const auto level = e.stack.activeLevel();
    if (publisher_) publisher_->setControlLevel(static_cast<std::uint32_t>(e.slot), static_cast<std::uint8_t>(level));
    if (level != e.level) {
        e.level = level;
        recordVehicle(e); // the level shows in replays too
    }
}

control::ControlStack* World::controls(std::uint32_t id) noexcept {
    Entry* e = entry(id);
    return e ? &e->stack : nullptr;
}

const control::ControlStack* World::controls(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? &e->stack : nullptr;
}

const control::Performance* World::performance(std::uint32_t id) noexcept {
    Entry* e = entry(id);
    if (!e) return nullptr;
    e->host.refreshPerformance();
    return &e->host.performance();
}

control::Reason World::setControlMode(std::uint32_t id, control::ControlMode mode) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    // A platform with configured MA services stays under grants: open, every controller would command every capability.
    if (mode != control::ControlMode::Granted && maServices_.bound(id)) [[unlikely]] return control::Reason::NotAllowed;
    e->host.setControlMode(mode, pool_->states()[e->slot], simTime_);
    e->ms.setControlMode(mode);
    levelChanged(*e); // (what the policy flew without a grant has ended)
    return control::Reason::None;
}

control::ControlMode World::controlMode(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    return e ? e->host.controlMode() : control::ControlMode::Open;
}

control::Reason World::requestControl(std::uint32_t id, std::string_view capability, control::ControllerId controller) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    // On a platform with configured MA services a capability's grant is its bound owner's or no one's: not another
    // agent's, not the default policy's (controller 0), not any number's; an unowned capability's is no one's.
    // (A capability the platform does not have is refused as ever, by what follows.)
    if (maServices_.bound(id)) [[unlikely]] {
        const bool known = isMission(capability) ? e->ms.find(capability) >= 0 : e->catalog->find(capability) >= 0;
        const control::ControllerId owner = maServices_.owner(id, capability);
        if (known && (owner == 0 || owner != controller)) return control::Reason::NotAllowed;
    }
    if (isMission(capability)) return missionControl(e->ms, capability, [&](std::size_t i) { return e->ms.requestControl(i, controller); });
    const int index = e->catalog->find(capability);
    if (index < 0) return e->support->refusal(capability);
    return e->host.requestControl(static_cast<std::size_t>(index), pool_->states()[e->slot], controller);
}

control::Reason World::releaseControl(std::uint32_t id, std::string_view capability, control::ControllerId controller) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    if (isMission(capability))
        return missionControl(e->ms, capability, [&](std::size_t i) { return e->ms.releaseControl(i, controller, simTime_); });
    const int index = e->catalog->find(capability);
    if (index < 0) return e->support->refusal(capability);
    const control::Reason r = e->host.releaseControl(static_cast<std::size_t>(index), pool_->states()[e->slot], simTime_, controller);
    levelChanged(*e);
    return r;
}

control::Reason World::revokeControl(std::uint32_t id, std::string_view capability, control::Reason reason) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    if (isMission(capability)) return missionControl(e->ms, capability, [&](std::size_t i) { return e->ms.revokeControl(i, simTime_); });
    const int index = e->catalog->find(capability);
    if (index < 0) return e->support->refusal(capability);
    const control::Reason r = e->host.revokeControl(static_cast<std::size_t>(index), reason, pool_->states()[e->slot], simTime_);
    levelChanged(*e);
    return r;
}

control::Reason World::setAllowed(std::uint32_t id, std::string_view capability, bool allowed) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    if (isMission(capability)) return missionControl(e->ms, capability, [&](std::size_t i) { return e->ms.setAllowed(i, allowed, simTime_); });
    const int index = e->catalog->find(capability);
    if (index < 0) return e->support->refusal(capability);
    const control::Reason r = e->host.setAllowed(static_cast<std::size_t>(index), allowed, pool_->states()[e->slot], simTime_);
    levelChanged(*e);
    return r;
}

control::Reason World::setCapabilityPrecedence(std::uint32_t id, std::string_view capability, std::uint32_t precedence) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    const int index = e->catalog->find(capability);
    if (index < 0) return e->support->refusal(capability);
    const control::Reason r = e->host.setPrecedence(static_cast<std::size_t>(index), precedence, pool_->states()[e->slot], simTime_);
    levelChanged(*e); // (what waited may have started)
    return r;
}

std::uint32_t World::capabilityPrecedence(std::uint32_t id, std::string_view capability) const {
    const Entry* e = entry(id);
    const int index = e ? e->catalog->find(capability) : -1;
    return index < 0 ? 0 : e->host.precedence(static_cast<std::size_t>(index));
}

control::ControlStatus World::controlStatus(std::uint32_t id, std::string_view capability) const {
    const Entry* e = entry(id);
    if (e && isMission(capability)) {
        const int index = e->ms.find(capability);
        return index < 0 ? control::ControlStatus{false, false} : e->ms.controlStatus(static_cast<std::size_t>(index));
    }
    const int index = e ? e->catalog->find(capability) : -1;
    return index < 0 ? control::ControlStatus{false, false} : e->host.controlStatus(static_cast<std::size_t>(index));
}

control::Reason World::setAvailability(std::uint32_t id, std::string_view capability, control::Availability availability, control::Reason reason,
                                       std::uint64_t associated, double nextAvailableS) {
    Entry* e = entry(id);
    if (!e) return control::Reason::UnknownVehicle;
    if (isMission(capability)) return missionControl(e->ms, capability, [&](std::size_t i) { return e->ms.setAvailability(i, availability); });
    const int index = e->catalog->find(capability);
    if (index < 0) return e->support->refusal(capability);
    return e->host.setAvailability(static_cast<std::size_t>(index), availability, reason, associated, nextAvailableS);
}

std::uint32_t World::controlRevision(std::uint32_t id) noexcept {
    Entry* e = entry(id);
    if (!e) return 0;
    e->host.refreshPerformance();
    return e->host.controlRevision();
}

bool World::addEffect(std::uint32_t id, std::unique_ptr<effects::Effect> effect) {
    Entry* e = entry(id);
    if (!e || !effect) return false;
    e->effects.push_back(std::move(effect));
    return true;
}

void World::addEffectToAll(EffectFactory factory) {
    if (!factory) return;
    for (auto& e : entries_)
        if (e) e->effects.push_back(factory());
    worldEffects_.push_back(std::move(factory));
}

void World::clearEffects(std::uint32_t id) {
    if (Entry* e = entry(id)) e->effects.clear();
}

void World::setEnvironment(const sim::EnvironmentState& environment) {
    environment_ = environment;
    environment_.revision = appliedEnvironment_ == ~0ull ? 1 : appliedEnvironment_ + 1;
    // Invalidate cached RF excess losses because precipitation/cloud-top changes ITU-R P.838-3 rain attenuation.
    pathExcess_.clear();
    if (publisher_) publisher_->setEnvironment(environment_);
    if (carriers_) {
        carriers_->setEnvironment(environment_.windDirectionDeg, environment_.windSpeedMs,
                                  environment_.windGustMs, environment_.turbulence,
                                  environment_.precipitation);
    }
    for (auto& e : entries_) // (the air every altimeter reads, and a barometric altitude is flown in, from the next step: 4.20)
        if (e) {
            control::Altimeter a = e->host.altimeter();
            a.air = air();
            e->host.setAltimeter(a);
        }
}

void World::applyEnvironment(sim::FlightModel& model) const {
    const auto& env = environment_;
    // Meteorological convention: the direction the wind blows FROM.
    const double dir = units::degreesToRadians(env.windDirectionDeg);
    model.setWindNed(-env.windSpeedMs * std::cos(dir), -env.windSpeedMs * std::sin(dir), 0.0);
    model.setTurbulence(env.turbulence, std::max(env.windSpeedMs, 1.0));
    model.setAtmosphere(env.temperatureSeaLevelK, env.pressureSeaLevelPa);
}

void World::applyEnvironmentRain(ms::rf::PathOptions& po) const noexcept {
    const double cloudBase = std::isfinite(environment_.cloudBaseM) ? std::max(0.0, environment_.cloudBaseM) : 2000.0;
    if (environment_.precipitation > 0.0 && std::isfinite(environment_.precipitation)) {
        const double p = std::clamp(environment_.precipitation, 0.0, 1.0);
        // Marshall-Palmer precipitation rate (mm/h) consistent with OpticalSensor.cpp:
        // p=0.25 -> ~5.4 mm/h (moderate), p=0.50 -> ~16.5 mm/h (heavy), p=1.0 -> 50 mm/h (thunderstorm).
        po.rainRateMmH = 50.0 * std::pow(p, 1.6);
        po.rainHeightM = std::clamp(cloudBase + 1500.0, 1000.0, 8000.0);
    }
    if (environment_.cloudCover > 0.0 && std::isfinite(environment_.cloudCover)) {
        // ITU-R P.840-8/9 cloud liquid water density M (g/m^3) consistent with Pruppacher-Klett /
        // Salonen-Uppala (scattered fair cumulus ~0.12 g/m^3, stratocumulus ~0.5 g/m^3, dense overcast/cumulus 1.0 g/m^3).
        const double c = std::clamp(environment_.cloudCover, 0.0, 1.0);
        const double thickM = 800.0 + 2200.0 * c;
        po.cloudLwcGm3 = 0.15 * c + 0.85 * c * c;
        po.cloudBaseM = cloudBase;
        po.cloudTopM = cloudBase + thickM;
        const double tSl = std::isfinite(environment_.temperatureSeaLevelK) ? environment_.temperatureSeaLevelK : 288.15;
        const double hMidM = cloudBase + 0.5 * thickM;
        po.cloudTempK = std::clamp(tSl - 0.0065 * std::min(hMidM, 11000.0), 243.15, 310.0);
    }
    // ITU-R P.453-14 surface refractivity N_s: exact 0-ULP 301.0 (k = 4/3) in default clear ISA;
    // adjusts effective Earth radius k(N_s) for humid maritime super-refraction or cold/dry sub-refraction.
    const bool nonDefaultAtm =
        (std::isfinite(environment_.humidity) && environment_.humidity > 0.0) ||
        (std::isfinite(environment_.temperatureSeaLevelK) && std::fabs(environment_.temperatureSeaLevelK - 288.15) > 0.5) ||
        (std::isfinite(environment_.pressureSeaLevelPa) && std::fabs(environment_.pressureSeaLevelPa - 101325.0) > 200.0);
    if (nonDefaultAtm) {
        po.surfaceRefractivity = ms::radar::MeasurementErrors::surfaceRefractivityN(
            environment_.temperatureSeaLevelK, environment_.pressureSeaLevelPa, environment_.humidity);
    }
}

void World::preStep(std::size_t slot, int subStep, sim::FlightModel& model, sim::ControlInputs& inputs) {
    Entry* e = entries_[slot].get();
    if (!e) return;
    const bool needState = captureEngagementMotion_ || subStep==0 || e->guidance || !e->effects.empty() || e->stack.activeLevel() != control::Level::Actuator;
    if (needState) {
        model.state(e->working);
        if (e->jsbsimModel) e->jsbsimModel->primePreStepStateV1(e->working);
    } else e->working = pool_->states()[slot];
    {
        // Boundary history is available to SDK historical queries even when
        // no weapon needs a complete native trajectory. Advance only ordinal
        // bookkeeping at the unsampled callbacks in that cheaper mode.
        const auto offset=e->engagementCaptureEpoch.capture(static_cast<unsigned>(subStep),options_.dt,
            e->working.crashed || e->working.diverged);
        if (offset && (captureEngagementMotion_ || subStep==0))
        {
            e->engagementPath.push_back({*offset,{e->working.positionEcef[0],e->working.positionEcef[1],e->working.positionEcef[2]}});
            e->engagementStates.push_back(e->working);
            e->engagementCg.push_back(capturedCg(model));
            pushEngagementMatter(*e,model);
        }
    }
    const double t = simTime_ + subStep * options_.dt;

    // Effects: sensed state starts as truth, wind/force contributions accumulate.
    e->sensed.state = e->working;
    e->sensed.gnssValid = e->sensed.airDataValid = true;
    e->sensed.positionErrorM = 0.0;
    // the force channel's push this sub-step: an effect's, and its damage's (MS-7g) - set once
    double push[3] = {0, 0, 0}, turn[3] = {0, 0, 0};
    bool pushed = false;
    if (!e->effects.empty()) {
        effects::EffectContext ctx(e->info.id, e->working, e->sensed, model, environment_, e->rng, options_.dt, t);
        for (auto& fx : e->effects)
            if (fx->enabled) fx->apply(ctx);
        if (ctx.windTouched()) {
            const double dir = units::degreesToRadians(environment_.windDirectionDeg);
            const double* w = ctx.windNed();
            if (ctx.windOverride()) model.setWindNed(w[0], w[1], w[2]);
            else model.setWindNed(w[0] - environment_.windSpeedMs * std::cos(dir), w[1] - environment_.windSpeedMs * std::sin(dir), w[2]);
            e->windApplied = true;
        } else if (e->windApplied) {
            applyEnvironment(model);
            e->windApplied = false;
        }
        if (ctx.forceTouched()) {
            for (int k = 0; k < 3; ++k) push[k] += ctx.force()[k], turn[k] += ctx.moment()[k];
            pushed = true;
        }
    }
    applyPntCouplingToSensed(*e, t);
    if (e->damage) { // (what its damage takes off the aerodynamic force)
        ms::damage::Flight f;
        damageFlight(*e, f);
        ms::damage::V3 F, M;
        e->damage->aeroLoss(f, F, M);
        // (its moment is about the model's origin; the force acts at the CG: about the CG, less the offset's moment)
        double cg[3];
        model.cgFromOriginBodyM(cg);
        M = M - ms::damage::cross(ms::damage::V3{cg[0], cg[1], cg[2]}, F);
        push[0] += F.x, push[1] += F.y, push[2] += F.z;
        turn[0] += M.x, turn[1] += M.y, turn[2] += M.z;
        pushed = true;
    }
    if (options_.storeDrag && e->storeFlight.addDrag(e->working, model, push, turn)) pushed = true;
    if (e->guidance) {
        const bool navigationReadyV2=advanceWeaponNavigationReadV2(*e,e->working,t,e->sensed.gnssValid);
        if(navigationReadyV2)applyWeaponPulseV1(*e,model,simTime_+subStep*options_.dt);
        // Guidance requests specific acceleration. The finite native FCS and
        // fin aerodynamics alone realise it; no guidance external reaction.
        e->inputs.aileron = e->inputs.elevator = e->inputs.rudder = 0;
        e->finControllerAvailable=false;
        e->finControllerTimeS=simTime_+subStep*options_.dt;
        e->finNavigationTimeS=std::numeric_limits<double>::quiet_NaN();
        const auto& r = e->finControl;
        const auto& s = e->working;
        const bool totalAxialRequired=e->plantAdapter.configured&&e->plantAdapter.control.version==1;
        const double totalAxialN=totalAxialRequired&&r.totalAxialForce.valid()?
            r.totalAxialForce.get()*4.4482216152605:std::numeric_limits<double>::quiet_NaN();
        double cg[3]{};
        const double derivativeVersion=e->plantAdapter.configured && (e->plantAdapter.implementations[0]==2||e->plantAdapter.implementations[0]==3) ? 2.:1.;
        if (navigationReadyV2 && r.version.get() == derivativeVersion && model.cgFromOriginBodyM(cg) &&
            (!totalAxialRequired||std::isfinite(totalAxialN)) &&
            (!r.referenceVersion.valid() || (r.referenceVersion.get()==1 && r.aeroReferenceX.valid() && std::isfinite(r.aeroReferenceX.get()))) &&
            std::all_of(r.aeroForce.begin(),r.aeroForce.end(),[](const auto& p){return p.valid();}) &&
            std::all_of(r.aeroMoment.begin(),r.aeroMoment.end(),[](const auto& p){return p.valid();})) {
            ms::weapon::AutopilotInput in;
            ms::geom::toBody(s, e->guidanceDemand, in.demandBody.data());
            const double gravity[3] = {-9.80665 * std::cos(s.latitudeRad) * std::cos(s.longitudeRad),
                -9.80665 * std::cos(s.latitudeRad) * std::sin(s.longitudeRad), -9.80665 * std::sin(s.latitudeRad)};
            ms::geom::toBody(s, gravity, in.gravityBody.data());
            const auto navigationBinding=weaponLinksV1_.find(e->info.id);
            const bool strapdown=navigationBinding!=weaponLinksV1_.end()&&navigationBinding->second.strapdownNavigation;
            if(strapdown) {
                const auto pose=weaponNavigationPoseV1(*e);
                if(pose.valid)e->finNavigationTimeS=pose.timeS;
                const auto resolve=[&](const double* value,std::array<double,3>& body) {
                    if(!pose.valid){body.fill(std::numeric_limits<double>::quiet_NaN());return;}
                    for(std::size_t k=0;k<3;++k)body[k]=pose.bodyToEcef[k].x*value[0]+pose.bodyToEcef[k].y*value[1]+pose.bodyToEcef[k].z*value[2];
                };
                resolve(e->guidanceDemand,in.demandBody);
                const auto vertical=ms::weapon::navigationGravityVerticalV2(pose.position);
                const double estimatedGravity[3]={vertical.x,vertical.y,vertical.z};
                resolve(estimatedGravity,in.gravityBody);
            }
            in.massKg = model.energy().massKg;
            in.speedMs = s.airspeedTrueMs;
            in.alphaRad = s.alphaRad; in.betaRad = s.betaRad;
            in.actuatorLagS = 1 / r.lag.get();
            for (std::size_t k = 0; k < 3; ++k) {
                in.ratesRadS[k] = s.angularRateBodyRadS[k];
                if(strapdown) {
                    const auto& navigation=*navigationBinding->second.strapdownNavigation;
                    const auto imu=navigation.imuSample();const auto bias=navigation.gyroBiasBodyRadS();
                    const double gyro[3]={imu.gyroRadS.x-bias.x,imu.gyroRadS.y-bias.y,imu.gyroRadS.z-bias.z};
                    const auto pose=weaponNavigationPoseV1(*e);
                    in.ratesRadS[k]=imu.valid&&pose.valid?gyro[k]-7.292115e-5*pose.bodyToEcef[k].z:std::numeric_limits<double>::quiet_NaN();
                }
                in.inertiaKgM2[k] = r.inertia[k].get() * 1.3558179483314;
                in.limitsRad[k] = r.limits[k].get();
            }
            const double qS = r.qbar.get() * r.area.get() * 4.4482216152605;
            const double chord = r.diameter.get() * .3048,span=r.span.get()*.3048;
            const double qSc=qS*chord,qSb=qS*span;
            const double pitchDamping=qSc*chord/(2*std::max(in.speedMs,1.));
            const double lateralDamping=qSb*span/(2*std::max(in.speedMs,1.));
            const double lever=cg[0]-(r.referenceVersion.valid()?r.aeroReferenceX.get():0.);
            auto c = [&](std::size_t k) { return r.derivatives[k].get(); };
            in.pitch = {qS*c(0), qS*c(7), qSc*c(2)+lever*qS*c(0),
                        qSc*c(9)+lever*qS*c(7), pitchDamping*c(4)};
            in.yaw = {qS*c(1), qS*c(8), qSb*c(3)-lever*qS*c(1),
                      qSb*c(10)-lever*qS*c(8), lateralDamping*c(5)};
            in.rollMomentPerRad = qSb*c(11); in.rollDamping = lateralDamping*c(6);
            ms::weapon::AeroFeedback measured;
            measured.controlRad={s.aileronRad,s.elevatorRad,s.rudderRad};
            for (std::size_t k=0;k<3;++k) {
                measured.forceBodyN[k]=r.aeroForce[k].get()*4.4482216152605;
                // JSBSim already reports aerodynamic moments about current CG.
                measured.momentBodyNm[k]=r.aeroMoment[k].get()*1.3558179483314;
            }
            // Configured directional kinematics need the native total
            // non-gravity axial force, including thrust on non-TVC missiles.
            // Transverse and moment residuals retain their aero/TVC roles.
            if(totalAxialRequired)measured.forceBodyN[0]=totalAxialN;
            in.measured=measured;
            const auto& control=e->guidance->spec().control;
            bool vectorReady=!control.thrustVector && !r.vectorVersion.valid();
            if(control.thrustVector) {
                vectorReady=r.vectorVersion.valid() && r.vectorVersion.get()==1 &&
                    r.vectorLimit.valid() && r.vectorLimit.get()==control.thrustVectorLimitRad &&
                    r.vectorRate.valid() && r.vectorRate.get()==control.thrustVectorRateRadS &&
                    r.vectorPitchGain.valid() && r.vectorYawGain.valid() && r.vectorExitX.valid() &&
                    r.vectorPitch.valid() && r.vectorYaw.valid() &&
                    std::all_of(r.propulsionForce.begin(),r.propulsionForce.end(),[](const auto& h){return h.valid();}) &&
                    std::all_of(r.propulsionMoment.begin(),r.propulsionMoment.end(),[](const auto& h){return h.valid();});
                if(vectorReady) {
                    const double pitch=r.vectorPitch.get(),yaw=r.vectorYaw.get(),thrust=s.thrustN[0];
                    const double pitchGain=r.vectorPitchGain.get(),yawGain=r.vectorYawGain.get();
                    const double arm=r.vectorExitX.get()-cg[0];
                    vectorReady=std::isfinite(pitch)&&std::isfinite(yaw)&&std::isfinite(thrust)&&
                        std::isfinite(pitchGain)&&std::isfinite(yawGain)&&std::isfinite(arm)&&
                        std::abs(pitch)<=control.thrustVectorLimitRad+1e-12 &&
                        std::abs(yaw)<=control.thrustVectorLimitRad+1e-12;
                    if(vectorReady) {
                        const double fz=-thrust*std::cos(pitch)*pitchGain;
                        const double fy=thrust*std::cos(pitch)*std::cos(yaw)*yawGain;
                        in.pitch.forceControl+=fz;in.pitch.momentControl-=arm*fz;
                        in.yaw.forceControl+=fy;in.yaw.momentControl+=arm*fy;
                        for(std::size_t k=0;k<3;++k) {
                            if(k!=0||!totalAxialRequired)
                                in.measured->forceBodyN[k]+=r.propulsionForce[k].get()*4.4482216152605;
                            in.measured->momentBodyNm[k]+=r.propulsionMoment[k].get()*1.3558179483314;
                        }
                    }
                }
            }
            ms::weapon::ControlStopsV1 stops;
            const auto metadataVersion=[](const PropertyHandle& handle) -> unsigned {
                if (!handle.valid()) return 0;
                return handle.get()==1 ? 1u : 2u;
            };
            stops.version=metadataVersion(r.normalizationVersion);
            stops.actuatorVersion=metadataVersion(r.actuatorVersion);
            if (stops.version==1 &&
                (!std::all_of(r.lowerStops.begin(),r.lowerStops.end(),[](const auto& h){return h.valid();}) ||
                 !std::all_of(r.upperStops.begin(),r.upperStops.end(),[](const auto& h){return h.valid();}))) stops.version=2;
            const double count=r.finCount.get();
            if (stops.actuatorVersion==1 && (!r.finCount.valid() || !std::isfinite(count) || count<1 ||
                count>ipc::kWeaponControlMaxFins || count!=std::floor(count) || count!=static_cast<double>(r.finRates.size()+r.passiveFinCountV1)))
                stops.actuatorVersion=2;
            stops.channelRateRadS=r.channelRate.get();
            for (std::size_t k=0;k<3;++k) {
                stops.lowerRad[k]=r.lowerStops[k].get(); stops.upperRad[k]=r.upperStops[k].get();
            }
            for (const auto& rate : r.finRates) stops.finRateRadS.push_back(rate.get());
            ms::weapon::FinCommands commands;
            const auto observeControl=[&](const ms::weapon::OperatingPointInputV1* point,bool dispatched) noexcept {
                const auto& observer=ms::weapon::controlObserverV1;
                if(observer.model!=&model||!observer.observe)return;
                const unsigned code=e->plantAdapter.configured?e->plantAdapter.implementations[0]:ms::weapon::ControlMechanism::kUnconfigured;
                const char* mechanism=code==ms::weapon::ControlMechanism::kOperatingPointBounded?"fsim.control.operating_point_bounded.v1":
                    code==ms::weapon::ControlMechanism::kActuatorAwareCascade?"fsim.control.actuator_aware_cascade.v1":
                    code==ms::weapon::ControlMechanism::kLoadFeedbackCascade?"fsim.control.load_feedback_cascade":
                    e->plantAdapter.configured?"configured-unknown":"legacy-unconfigured-finCommands";
                const auto& selected=e->plantAdapter.configured?e->plantAdapter.control:control;
                observer.observe(observer.context,{model,e->info.id,e->info.generation,e->finControllerTimeS,
                    options_.dt,code,mechanism,dispatched,in,selected,stops,point,commands});
            };
            const bool isOperatingPoint=e->plantAdapter.configured&&e->plantAdapter.implementations[0]==ms::weapon::ControlMechanism::kOperatingPointBounded;
            bool controlDispatched=false;
            if(vectorReady) {
                if(!e->plantAdapter.configured) {
                    commands=ms::weapon::finCommands(in,e->guidance->spec().control,stops);controlDispatched=true;
                } else if(!isOperatingPoint) {
                    commands=e->plantProviders.commands(e->plantAdapter,in,stops,nativePlantIdentity(*e));
                    controlDispatched=true;
                }
            }
            if(!isOperatingPoint)observeControl(nullptr,controlDispatched);
            if(isOperatingPoint) {
                const auto identity=nativePlantIdentity(*e);
                const double substeps=r.operatingSubsteps.get();
                bool ready=vectorReady&&r.operatingVersion.valid()&&r.operatingVersion.get()==1&&
                    r.operatingSubsteps.valid()&&std::isfinite(substeps)&&substeps>=1&&substeps<=1024&&substeps==std::floor(substeps)&&
                    r.operatingFins.size()==r.finRates.size()&&!r.operatingFins.empty();
                ms::weapon::OperatingPointInputV1 point;point.plant=in;point.stops=stops;point.dtS=options_.dt;
                if(ready)point.actuatorSubsteps=static_cast<unsigned>(substeps);
                const auto readFailure=[](const std::array<PropertyHandle,3>& handles,ms::weapon::OperatingFailureV1& failure) {
                    for(const auto& handle:handles)if(!handle.valid()||(handle.get()!=0&&handle.get()!=1))return false;
                    failure={handles[0].get()!=0,handles[1].get()!=0,handles[2].get()!=0};return true;
                };
                for(std::size_t axis=0;ready&&axis<3;++axis) {
                    ready=readFailure(r.operatingFailure[axis],point.channelFailure[axis])&&r.operatingInput[axis].valid()&&r.operatingLag[axis].valid()&&r.operatingChannel[axis].valid();
                    if(ready){point.channelInputRad[axis]=r.operatingInput[axis].get();point.channelLagRad[axis]=r.operatingLag[axis].get();point.channelActualRad[axis]=r.operatingChannel[axis].get();}
                }
                for(const auto& source:r.operatingFins) {
                    if(!ready)break;
                    ready=source.actual.valid()&&source.minimum.valid()&&source.maximum.valid()&&source.rate.valid()&&source.loads.size()==source.angles.size();
                    if(!ready)break;
                    ms::weapon::OperatingFinV1 fin;ready=readFailure(source.failure,fin.failure);
                    fin.actualRad=source.actual.get();fin.minimumRad=source.minimum.get();fin.maximumRad=source.maximum.get();fin.rateRadS=source.rate.get();
                    for(std::size_t axis=0;axis<3;++axis){ready=ready&&source.mixer[axis].valid();if(ready)fin.mixer[axis]=source.mixer[axis].get();}
                    for(std::size_t knot=0;ready&&knot<source.angles.size();++knot) {
                        ready=source.angles[knot].valid()&&std::all_of(source.loads[knot].begin(),source.loads[knot].end(),[](const auto& h){return h.valid();});
                        if(!ready)break;
                        fin.anglesRad.push_back(source.angles[knot].get());
                        std::array<double,6> load{};for(std::size_t k=0;k<6;++k)load[k]=source.loads[knot][k].get()*(k<3?4.4482216152605:1.3558179483314);
                        fin.momentsNm.push_back(ms::weapon::operatingPointBodyMomentV1(load,s.alphaRad,s.betaRad,{lever,cg[1],cg[2]}));
                    }
                    point.fins.push_back(std::move(fin));
                }
                if(ready)commands=e->plantProviders.commandsOperatingPointV1(e->plantAdapter,point,identity);
                observeControl(&point,ready);
            }
            e->finControllerAvailable=commands.available;
            if(commands.available)e->finDemandBodyMs2=in.demandBody;
            e->inputs.aileron = commands.aileron;
            e->inputs.elevator = commands.elevator;
            e->inputs.rudder = commands.rudder;
        }
    }
    // Persistent asymmetric drag force/torque from burst landing gear tire or collapsed strut (Req #2).
    if ((e->groundContact.anyTireBurst || e->groundContact.anyStrutCollapsed) && e->working.onGround) {
        const double* fd = e->groundContact.faultDragForceBodyN;
        const double* md = e->groundContact.faultDragMomentBodyNm;
        if (std::abs(fd[0]) + std::abs(fd[1]) + std::abs(fd[2]) + std::abs(md[0]) + std::abs(md[1]) + std::abs(md[2]) > 1e-3) {
            for (int k = 0; k < 3; ++k) {
                push[k] += fd[k];
                turn[k] += md[k];
            }
            pushed = true;
        }
    }
    // Structural airframe in-flight icing accretion, Bragg (2005) aerodynamic drag/lift penalties,
    // HP compressor thermal anti-ice bleed penalty, and Pitot-static probe icing blockage
    // (exact O(1) 0-ULP no-op in clear air when ice-free).
    if (e->info.role == ms::Role::Aircraft && !e->working.crashed && !e->working.diverged &&
        (environment_.cloudCover > 0.0 || environment_.precipitation > 0.0 ||
         e->icing.hasIce() || e->icing.hasPitotIce() || e->icing.state().bleedAntiIceOn)) {
        sim::AirframeIcingEnv iceEnv{};
        iceEnv.altitudeMslM = e->working.altitudeMslM;
        iceEnv.airspeedTrueMs = e->working.airspeedTrueMs;
        iceEnv.mach = e->working.mach;
        iceEnv.seaLevelTempK = environment_.temperatureSeaLevelK;
        iceEnv.cloudCover = environment_.cloudCover;
        iceEnv.cloudBaseM = environment_.cloudBaseM;
        iceEnv.precipitation = environment_.precipitation;
        iceEnv.onGround = e->working.onGround;
        iceEnv.antiIceActive = !(e->damage && e->damage->anyEngineOut()) && e->powerBus.mainBusPowered;
        iceEnv.pitotHeatActive = iceEnv.antiIceActive;
        iceEnv.ambientPressurePa = sim::PilotPhysiology::isaPressurePa(
            e->working.altitudeMslM, environment_.temperatureSeaLevelK, environment_.pressureSeaLevelPa);
        e->icing.step(iceEnv, options_.dt);
        const auto& iceSt = e->icing.state();
        if (iceSt.pitotRamBlocked) {
            double indCas = 0.0, indTas = 0.0, indMach = 0.0;
            const double ts = sim::AirframeIcing::staticTemperatureK(
                e->working.altitudeMslM, environment_.temperatureSeaLevelK);
            sim::AirframeIcing::computeBlockedAirData(
                iceSt.pitotDrainBlocked, iceSt.pitotTrappedTotalPa, iceEnv.ambientPressurePa, ts,
                indCas, indTas, indMach);
            e->sensed.state.airspeedCalibratedMs = indCas;
            e->sensed.state.airspeedTrueMs = indTas;
            e->sensed.state.mach = indMach;
            e->sensed.airDataValid = false;
        }
        if (e->icing.hasIce() && !e->working.onGround && e->aeroQbar.valid()) {
            constexpr double kPsfToPa = 47.880258888889;
            const double qPa = e->aeroQbar.get() * kPsfToPa;
            if (std::isfinite(qPa) && qPa > 1.0) {
                const double sRef = e->icing.spec().refWingAreaM2;
                const double ca = std::cos(e->working.alphaRad), sa = std::sin(e->working.alphaRad);
                const double cb = std::cos(e->working.betaRad), sb = std::sin(e->working.betaRad);
                const double dragN = qPa * sRef * iceSt.deltaCd;
                // Parasitic drag opposite relative airflow in body axes
                push[0] -= dragN * (ca * cb);
                push[1] -= dragN * sb;
                push[2] -= dragN * (sa * cb);
                // Proportional wing lift degradation along body-lift normal (downward +Z_body in upright flight)
                if (iceSt.liftLossFrac > 0.0 && e->working.loadFactor > 0.05) {
                    const double massKg = model.energy().massKg;
                    if (std::isfinite(massKg) && massKg > 0.0) {
                        const double liftLossN = iceSt.liftLossFrac * massKg * 9.80665 * std::clamp(e->working.loadFactor, 0.0, 9.0);
                        push[0] -= liftLossN * sa;
                        push[2] += liftLossN * ca;
                    }
                }
                pushed = true;
            }
        }
    }
    // MIL-STD-704F main electrical bus / RAT hydraulic authority & ESDU 81009 dead-engine
    // windmilling / locked-rotor parasitic drag and asymmetric OEI yaw/pitch moments.
    // Exact O(1) 0-ULP skip during normal powered flight when all engines are healthy.
    if (e->info.role == ms::Role::Aircraft && e->working.engineCount > 0 &&
        !e->working.crashed && !e->working.diverged) {
        const bool anyEngDmg = (e->damage && e->damage->anyEngineOut());
        const bool flamedOut = e->turbineStall.state().flamedOut;
        const bool fuelDry = (e->hadPositiveFuel && !e->working.onGround && e->working.fuelKg <= 0.05);
        if (anyEngDmg || flamedOut || fuelDry) {
            if (stepDeadEnginePowerBusAndAero(*e, model, anyEngDmg, flamedOut, fuelDry, push, turn)) {
                pushed = true;
            }
        } else if (!e->powerBus.mainBusPowered || e->powerBus.ratDeployed ||
                   e->powerBus.enginesRunning != e->working.engineCount) {
            e->powerBus = sim::evaluatePowerBus(e->working.engineCount, e->working.engineCount, 0,
                                                e->working.onGround, e->working.airspeedCalibratedMs);
        }
    }
    if (pushed) {
        model.setExternalForceBody(push, turn);
        e->forceApplied = true;
    } else if (e->forceApplied) {
        const double zero[3] = {0, 0, 0};
        model.setExternalForceBody(zero, zero);
        e->forceApplied = false;
    }

    // Read exact body-spine normal load factor Nz once for pilot G-LOC/hypoxia, negative-G fuel feed, and structural loads.
    double pilotNzG = e->working.onGround ? std::max(1.0, e->working.loadFactor) : e->working.loadFactor;
    if (e->info.role == ms::Role::Aircraft && !e->working.crashed && !e->working.diverged && e->pilotNz.valid()) {
        const double rawNz = e->pilotNz.get();
        if (std::isfinite(rawNz)) pilotNzG = rawNz;
    }
    e->lastPilotNzG = pilotNzG;

    // Step physiological pilot G-tolerance, cabin pressurization, hypoxia & G-LOC model on manned aircraft.
    if (e->info.role == ms::Role::Aircraft && e->pilot.manned() && !e->crewLost &&
        !e->working.crashed && !e->working.diverged) {
        bool cabinBreached = false;
        if (e->damage && e->crewSectionIndex >= 0 &&
            static_cast<std::size_t>(e->crewSectionIndex) < e->damage->sections().size()) {
            const auto& sec = e->damage->sections()[static_cast<std::size_t>(e->crewSectionIndex)];
            cabinBreached = sec.separated || sec.tornM2 > 0.0 || sec.holeM2 > 1e-5;
        }
        const double ambPa = sim::PilotPhysiology::isaPressurePa(
            e->working.altitudeMslM, environment_.temperatureSeaLevelK, environment_.pressureSeaLevelPa);
        const bool toggled = e->pilot.step(pilotNzG, options_.dt, ambPa, cabinBreached, true);
        if (toggled) {
            const bool incapacitated = e->pilot.state().gloc || e->pilot.state().hypoxicIncapacitation;
            e->pilotEventMask = static_cast<std::uint8_t>(
                e->pilotEventMask | (incapacitated ? 0x01u : 0x02u));
        }
    }

    // Step negative-G / inverted-flight baffled fuel collector tank model (0-ULP no-op in positive-G flight).
    if (e->info.role == ms::Role::Aircraft && e->fuelFeed.spec().enabled &&
        !e->working.crashed && !e->working.diverged && !e->working.onGround) {
        double liveFlowKgS = 0.0;
        if (pilotNzG < e->fuelFeed.spec().unportThresholdG) {
            for (int eng = 0; eng < e->working.engineCount; ++eng) {
                liveFlowKgS += model.engineFuelFlowKgS(eng);
            }
        }
        e->fuelFeed.step(pilotNzG, liveFlowKgS, options_.dt);
    }

    // Released weapons retain their launch/reset inputs. Their flight
    // capabilities are restricted; an empty aircraft cascade would replace
    // ignition throttle with neutral before the first native motor step.
    // Aircraft control still runs at the configured FDM rate; lost, G-LOC or hypoxic crews release the stick.
    const bool pilotIncapacitated =
        (e->info.role == ms::Role::Aircraft && e->pilot.manned() &&
         (e->pilot.state().gloc || e->pilot.state().hypoxicIncapacitation));
    if (e->info.role != ms::Role::Weapon && static_cast<unsigned>(subStep) % e->controlDivider == 0 && !e->crewLost && !pilotIncapacitated) {
        control::ControlContext ctx{e->info.id, e->working, e->sensed.state, options_.dt * e->controlDivider, &stepView_, &e->rng};
        control::OwnRotorPlant rotor;
        double acceleration[3],lag[3];
        if(auto* native=e->jsbsimModel;
           native && native->ownRotorAirframeAccelerationV1(acceleration,lag,rotor.specificForceBody,rotor.passiveForceIncluded)) {
            const double elapsed=e->working.simTime-e->rotorAirframeTimeS;
            const bool consecutive=std::isfinite(elapsed) && elapsed>0 && elapsed<=1.5*ctx.dt;
            rotor.available=true;
            for(unsigned k=0;k<3;++k) {
                // First-order actuator inverse of the modeled disturbance:
                // f + tau*f_dot. The secant uses consecutive native epochs;
                // a reset/gap starts without a derivative impulse.
                rotor.angularAcceleration[k]=acceleration[k]+(consecutive ? lag[k]*(acceleration[k]-e->rotorAirframeAcceleration[k])/elapsed : 0.0);
                rotor.available=rotor.available && std::isfinite(rotor.angularAcceleration[k]);
                e->rotorAirframeAcceleration[k]=acceleration[k];
            }
            e->rotorAirframeTimeS=e->working.simTime;
        } else e->rotorAirframeTimeS=std::numeric_limits<double>::quiet_NaN();
        const auto& runtime=e->stack.config();
        const auto courseOwner=runtime.owner[static_cast<std::size_t>(control::Axis::Roll)];
        bool completeCourseOwner=courseOwner<control::kSlotCount;
        for(auto axis:{control::Axis::Pitch,control::Axis::Yaw,control::Axis::Thrust})
            completeCourseOwner=completeCourseOwner && runtime.owner[static_cast<std::size_t>(axis)]==courseOwner;
        if(completeCourseOwner && e->profile && e->profile->hover.header.present()) {
            const auto* velocity=dynamic_cast<const control::RotorVelocity*>(e->stack.controller(control::Level::Velocity));
            const auto* attitude=dynamic_cast<const control::RotorAttitude*>(e->stack.controller(control::Level::Attitude));
            const auto* allocation=dynamic_cast<const control::RotorAllocation*>(e->stack.controller(control::Level::Acceleration));
            if(velocity && attitude && allocation) {
                const auto& hover=e->profile->hover;
                rotor.courseBandwidthRadS=control::rotorCourseResponseV1(*velocity,*attitude,*allocation,
                    hover.roll,hover.pitch,ctx.dt);
                rotor.coursePerformance=&e->stack.config().performance;
                rotor.positionController=dynamic_cast<const control::RotorPosition*>(e->stack.controller(control::Level::Position));
            }
        }
        control::OwnRotorPlantScope ownPlant(&stepView_,e->info.id,rotor);
        e->stack.update(ctx, e->inputs);
        // Smooth stick authority attenuation during physiological greyout / blackout / post-GLOC confusion
        // and RAT emergency hydraulic pressure reduction when all engines are inoperative.
        if (e->info.role == ms::Role::Aircraft) {
            double auth = e->pilot.manned() ? e->pilot.state().controlAuthority : 1.0;
            if (e->powerBus.hydraulicAuthority < auth) auth = e->powerBus.hydraulicAuthority;
            if (auth < 0.999) {
                e->inputs.aileron *= auth;
                e->inputs.elevator *= auth;
                e->inputs.rudder *= auth;
            }
        }
        // the effectors ControlInputs has no room for, when their demand changes
        const auto& fx = e->stack.effectors();
        auto differs = [](double a, double b) { return !(a == b || (std::isnan(a) && std::isnan(b))); };
        if (differs(fx.speedbrake, e->effectors.speedbrake) || differs(fx.pitchTrim, e->effectors.pitchTrim)) {
            model.setEffectors(fx);
            e->effectors = fx;
        }
    } else if (pilotIncapacitated) {
        // Unconscious pilot releases stick toward neutral (throttle stays where left), unloading G naturally.
        const double decay = std::exp(-options_.dt / 0.35);
        e->inputs.aileron *= decay;
        e->inputs.elevator *= decay;
        e->inputs.rudder *= decay;
    }
    inputs = e->inputs;
    if (e->info.role == ms::Role::Aircraft && e->icing.state().bleedAntiIceOn &&
        e->icing.state().bleedThrustScale < 0.9999) {
        const double scale = e->icing.state().bleedThrustScale;
        for (double& th : inputs.throttle) th *= scale;
    }
    if (e->info.role == ms::Role::Aircraft && e->fuelFeed.state().starved) {
        const double scale = e->fuelFeed.state().throttleScale;
        for (double& th : inputs.throttle) th *= scale;
    }
    // Step jet inlet-distortion compressor stall / flameout / windmill relight & heavy-rain water ingestion
    // (exact 0-ULP no-op in normal flight).
    if (e->info.role == ms::Role::Aircraft && e->turbineStall.spec().enabled &&
        !e->working.crashed && !e->working.diverged && !e->working.onGround) {
        const double meanThr = inputs.throttle[0];
        const auto& tsSpec = e->turbineStall.spec();
        double heavyRainMmH = 0.0;
        if (environment_.precipitation > 0.65) {
            const double cb = std::isfinite(environment_.cloudBaseM) ? std::max(0.0, environment_.cloudBaseM) : 2000.0;
            const double rainTopM = std::clamp(cb + 1500.0, 1000.0, 8000.0);
            const double tSl = std::isfinite(environment_.temperatureSeaLevelK) ? environment_.temperatureSeaLevelK : 288.15;
            const double freezeM = std::clamp((tSl - 273.15) / 0.0065, 0.0, 8000.0);
            const double liquidTopM = std::min(rainTopM, freezeM + 800.0);
            if (e->working.altitudeMslM <= liquidTopM) {
                const double baseRain = 50.0 * std::pow(std::clamp(environment_.precipitation, 0.0, 1.0), 1.6);
                const double liquidFrac = (e->working.altitudeMslM <= freezeM)
                                              ? 1.0
                                              : std::clamp((liquidTopM - e->working.altitudeMslM) / 800.0, 0.0, 1.0);
                heavyRainMmH = baseRain * liquidFrac;
            }
        }
        if (!e->turbineStall.active() &&
            std::abs(e->working.alphaRad) <= tsSpec.alphaOnsetRad &&
            std::abs(e->working.betaRad) <= tsSpec.betaDeadbandRad &&
            e->working.altitudeMslM < 15000.0 &&
            !(heavyRainMmH > 25.0)) {
            e->turbineStall.trackNominalThrottle(meanThr);
        } else {
            sim::TurbineStallEnv tsEnv{};
            tsEnv.alphaRad = e->working.alphaRad;
            tsEnv.betaRad = e->working.betaRad;
            tsEnv.airspeedTrueMs = e->working.airspeedTrueMs;
            tsEnv.airspeedCalibratedMs = e->working.airspeedCalibratedMs;
            tsEnv.altitudeMslM = e->working.altitudeMslM;
            tsEnv.airPressurePa = sim::PilotPhysiology::isaPressurePa(
                e->working.altitudeMslM, environment_.temperatureSeaLevelK, environment_.pressureSeaLevelPa);
            tsEnv.throttle = meanThr;
            tsEnv.onGround = e->working.onGround;
            tsEnv.rainRateMmH = heavyRainMmH;
            e->turbineStall.step(tsEnv, options_.dt);
            const auto& tsSt = e->turbineStall.state();
            if (tsSt.stalled || tsSt.flamedOut) {
                for (double& th : inputs.throttle) th *= tsSt.thrustScale;
            }
        }
    }
}

sim::PilotPhysiologyState World::pilotPhysiology(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    if (!e) return {};
    return e->pilot.state();
}

sim::AirframeIcingState World::airframeIcing(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    if (!e) return {};
    return e->icing.state();
}

sim::NegativeGFuelState World::fuelFeedState(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    if (!e) return {};
    return e->fuelFeed.state();
}

sim::TurbineStallState World::turbineStallState(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    if (!e) return {};
    return e->turbineStall.state();
}

sim::PowerBusState World::powerBusState(std::uint32_t id) const noexcept {
    const Entry* e = entry(id);
    if (!e) return {};
    return e->powerBus;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
bool World::stepDeadEnginePowerBusAndAero(Entry& e, sim::FlightModel& model, bool anyEngDmg, bool flamedOut,
                                          bool fuelDry, double push[3], double turn[3]) noexcept {
    const int nEng = std::min(e.working.engineCount, sim::VehicleState::kMaxEngines);
    int seized = 0;
    int deadCount = 0;
    sim::DeadEngineGeometry deadBuf[8]{};
    for (int ei = 0; ei < nEng; ++ei) {
        const bool isSeized = (anyEngDmg && e.damage->engineOut(ei));
        const bool isWindmilling = (!isSeized && (flamedOut || fuelDry));
        if (isSeized) ++seized;
        if (isSeized || isWindmilling) {
            sim::DeadEngineGeometry dg{};
            dg.seized = isSeized;
            bool matched = false;
            for (const auto& ce : e.cachedEngines) {
                if (ce.engineIndex == ei) {
                    for (int k = 0; k < 3; ++k) dg.centreBodyM[k] = ce.centreBodyM[k];
                    dg.inletAreaM2 = ce.inletAreaM2;
                    matched = true;
                    break;
                }
            }
            if (!matched && static_cast<std::size_t>(ei) < e.cachedEngines.size()) {
                const auto& ce = e.cachedEngines[static_cast<std::size_t>(ei)];
                for (int k = 0; k < 3; ++k) dg.centreBodyM[k] = ce.centreBodyM[k];
                dg.inletAreaM2 = ce.inletAreaM2;
            }
            if (deadCount < 8) deadBuf[deadCount++] = dg;
        }
    }
    const int running = std::max(0, nEng - deadCount);
    e.powerBus = sim::evaluatePowerBus(nEng, running, seized, e.working.onGround, e.working.airspeedCalibratedMs);
    if (e.working.onGround || deadCount <= 0 || !e.aeroQbar.valid()) return false;
    constexpr double kPsfToPa = 47.880258888889;
    const double qPa = e.aeroQbar.get() * kPsfToPa;
    double cg[3] = {0.0, 0.0, 0.0};
    model.cgFromOriginBodyM(cg);
    const double ca = std::cos(e.working.alphaRad), sa = std::sin(e.working.alphaRad);
    const double cb = std::cos(e.working.betaRad), sb = std::sin(e.working.betaRad);
    const double vAirBody[3] = {
        e.working.airspeedTrueMs * ca * cb,
        e.working.airspeedTrueMs * sb,
        e.working.airspeedTrueMs * sa * cb};
    return sim::accumulateDeadEngineAero(deadBuf, static_cast<std::size_t>(deadCount),
                                         qPa, e.working.mach, e.highBypassTurbofan,
                                         vAirBody, cg, push, turn);
}

void World::step(unsigned n) {
    for (unsigned k = 0; k < n; ++k) {
        const std::int64_t stepStartNs = publisher_ ? platform::Clock::nanoseconds() : 0;
        if (environment_.revision != appliedEnvironment_) {
            for (std::size_t s = 0; s < entries_.size(); ++s)
                if (entries_[s]) applyEnvironment(pool_->vehicle(s));
            appliedEnvironment_ = environment_.revision;
        }
        // behaviours that follow another vehicle read it as the step began (StepView); a designated track, its estimate
        if (!designations_.empty()) refreshDesignations();
        sampleOnRailSeekers();
        prepareWeaponLinksV1();
        evaluateWeaponGnssJamming();
        prepareEngagements();
        const auto before = pool_->states();
        std::copy(before.begin(), before.end(), stepStates_.begin());
        captureEngagementMotion_=pendingDetonationEffects()||std::any_of(entries_.begin(),entries_.end(),
            [](const auto& e){return e && e->info.role==ms::Role::Weapon && !e->weaponEnded;});
        for (auto& e : entries_) if (e) {
            e->engagementCaptureEpoch={};
            e->engagementPath.clear();
            e->engagementStates.clear();
            e->engagementCg.clear();
            e->engagementMatterCount = 0;
            const auto samples=captureEngagementMotion_ ? static_cast<std::size_t>(options_.frameSkip)+1 : 2;
            e->engagementPath.reserve(samples);
            e->engagementStates.reserve(samples);
            e->engagementCg.reserve(samples);
            e->engagementMatter.reserve(samples);
            e->engagementModelTimeS=before[e->slot].simTime;
        }
        transferFuel();
        applyStoreMasses();
        if (carriers_ && carriers_->carrierCount() > 0) {
            carriers_->step(options_.dt * options_.frameSkip);
            for (auto& e : entries_) {
                if (!e || !e->carrierDeckEffect) continue;
                const bool hookCmd = control::arresterHookCommand(&stepView_, e->info.id) ||
                                     control::arresterHookCommand(this, e->info.id);
                if (hookCmd != e->lastSyncedHookCmd) {
                    e->carrierDeckEffect->setHookCommand(hookCmd, false);
                    e->lastSyncedHookCmd = hookCmd;
                }
            }
        }
        pool_->step(Span<const sim::ControlInputs>(poolInputs_), options_.frameSkip);
        simTime_ += options_.dt * options_.frameSkip;
        {
            // the contract layer reads what the runtimes flew (docs/control-architecture.md, 6.4)
            const auto liveAfter = pool_->states();
            afterStates_.assign(liveAfter.begin(),liveAfter.end());
            const auto& after=afterStates_;
            for (auto& e : entries_) if (e) {
                const auto& state=after[e->slot];
                // In boundary-only mode a newly terminal final snapshot does
                // not prove a moving segment from the opening pose. Keep the
                // real opening boundary and refuse that unknown interval.
                const auto offset=pool_->active(e->slot) &&
                    (captureEngagementMotion_ || (!state.crashed && !state.diverged))
                    ? e->engagementCaptureEpoch.capture(static_cast<unsigned>(options_.frameSkip),options_.dt,state.crashed || state.diverged)
                    : std::nullopt;
                if (offset)
                {
                    e->engagementPath.push_back({*offset,{state.positionEcef[0],state.positionEcef[1],state.positionEcef[2]}});
                    e->engagementStates.push_back(state);
                    e->engagementCg.push_back(capturedCg(pool_->vehicle(e->slot)));
                    pushEngagementMatter(*e,pool_->vehicle(e->slot));
                }
            }
            const bool weigh = (loadTick_++ & 7u) == 0;
            for (std::size_t s = 0; s < entries_.size(); ++s)
                if (Entry* e = entries_[s].get()) {
                    // its weight to its host, as its fuel burns (every eighth step) and once its stores have changed (their
                    // point masses were set before this step: the flight model's weight has them now) - 7.3
                    if (weigh || e->storeFlight.loadChanged()) {
                        const sim::EnergyOnBoard energy = pool_->vehicle(s).energy();
                        const double ixx = e->rollInertia.valid() ? e->rollInertia.get() : std::numeric_limits<double>::quiet_NaN();
                        e->host.setLoad(energy.massKg, energy.fuelKg, ixx);
                        e->storeFlight.loadPublished();
                    }
                    control::EffectorPositions positions;
                    if (e->host.awaitsPosition()) {
                        positions.gear = after[s].gearPosition;
                        if (e->flapsPosition.valid()) positions.flaps = e->flapsPosition.get();
                    }
                    if (e->host.afterStep(after[s], positions, simTime_)) levelChanged(*e); // (what waited started)
                    if (e->info.role == ms::Role::Aircraft && e->powerBus.mainBusPowered != e->ms.mainBusPowered()) {
                        e->ms.setMainBusPower(e->powerBus.mainBusPowered, simTime_);
                    }
                    e->ms.step(simTime_);
                    e->ms.takeDispenseRequests(dispenseReqBuf_);
                    for (const auto& req : dispenseReqBuf_) {
                        const ms::Reason dr = dispense(e->info.id, req.flare);
                        e->ms.dispenseResult(req.activity, req.flare, dr, simTime_);
                    }
                    e->ms.finalizeSalvos(simTime_);
                }
            advanceWeaponNavigationBoundaryV2();
            sense();
            stepGunProjectiles(options_.dt * options_.frameSkip);
            advanceWeaponNavigationV1();
            finishEngagements();
            // Boundary C: all engagement sources/contacts are collected. Their
            // B-to-C material response commits before ground/release ownership
            // and mass transitions; later stepDamage cannot publish C twice.
            advanceDetonationEffects();
            // a weapon that struck the ground has ended (its fuze and warhead: MS-7)
            stepImpactsBuf_.clear();
            for (std::size_t s = 0; s < entries_.size(); ++s)
                if (Entry* e = entries_[s].get(); e && s < after.size() && e->info.role == ms::Role::Weapon && after[s].crashed) {
                    if(e->arrestedBurst)continue; // a native contact delay owns the stationary release
                    sim::VehicleState at = after[s]; // (where it struck; its speed as the step began: the strike stopped it)
                    const auto& history=e->engagementStates;
                    auto prior=captureEngagementMotion_ && history.size()>1 && history.back().crashed
                        ? history[history.size()-2] : stepStates_[s];
                    if (const auto* source = dynamic_cast<const sim::TerrainStrikeSourceV1*>(&pool_->vehicle(s)))
                        source->terrainStrikeStateV1(prior);
                    std::copy(std::begin(prior.velocityNedMs), std::end(prior.velocityNedMs), std::begin(at.velocityNedMs));
                    // (a store's strike is a strike: what it does - a tank's fuel left bursting into fire - is told
                    // before it ends there)
                    if (s < stepStates_.size() && !stepStates_[s].crashed) impacted(*e, prior, after[s]);
                    if(e->groundBurstAgeS) {
                        double cg[3];
                        if(pool_->vehicle(s).cgFromOriginBodyM(cg)) {
                            auto point=ms::weapon::materialPoint(after[s],{cg[0],cg[1],cg[2]},
                                e->burstFromOriginBodyM.value_or(ms::damage::V3{cg[0],cg[1],cg[2]}));
                            if(point.valid)e->arrestedBurst=point;
                        }
                    }
                    if(!e->arrestedBurst)endWeapon(*e, ms::WeaponEnd::Impact, at);
                    if(e->weaponEnded)stepImpactsBuf_.push_back(e->info.id);
                }
            for (const std::uint32_t id : stepImpactsBuf_) removeVehicle(id);
            const double stepDtS = options_.dt * options_.frameSkip;
            // Req #3: continuous swept aircraft-to-aircraft mid-air physical collision solver.
            stepVehicleCollisions(stepDtS);
            // Req #2: wheel rotational spin-up smoke/spray/dust, DeckContactProvider hook,
            // graded extremity scrape / hard-landing mechanics, and B-54 catastrophic terrain arrest.
            stepGroundContacts(stepDtS);
            // an aircraft, or a piece of one, that struck the ground: what the strike does to it (MS-7g)
            for (std::size_t s = 0; s < entries_.size() && s < after.size() && s < stepStates_.size(); ++s)
                if (Entry* e = entries_[s].get(); e && e->info.role != ms::Role::Weapon && after[s].crashed && !stepStates_[s].crashed &&
                    !e->impactedHandled && !e->surfaceModel)
                    impacted(*e, stepStates_[s], after[s]);
            // Enforce physical subsystem kill on damaged ground SAM sites:
            // once radar or launcher is knocked out or site is destroyed, fail those payloads immediately.
            for (std::size_t s = 0; s < entries_.size(); ++s) {
                Entry* e = entries_[s].get();
                if (!e) continue;
                if (e->pilotEventMask != 0) {
                    if (e->pilotEventMask & 0x01u) {
                        // Unconscious pilot releases the gun trigger immediately without wasting remaining ammo.
                        const auto& payloads = e->ms.payloads();
                        for (const auto& act : e->ms.activities()) {
                            if (act.live() && act.payload < payloads.size() &&
                                payloads[act.payload].family == ms::Family::Gun) {
                                (void)e->ms.cancel(control::Caller{act.source, act.controller}, act.id, simTime_);
                            }
                        }
                        recordEngagement("pilot_gloc", *e, e->info.id, "gloc_onset", false);
                        LOG_INFO("session") << e->info.name << ": pilot entered G-LOC (blood_supply=0, recovery="
                                            << e->pilot.state().incapacitationRemainingS << " s)";
                    }
                    if (e->pilotEventMask & 0x02u) {
                        recordEngagement("pilot_recovered", *e, e->info.id, "gloc_recovered", false);
                        LOG_INFO("session") << e->info.name << ": pilot regained consciousness after G-LOC";
                    }
                    e->pilotEventMask = 0;
                }
                const auto* surf = e->surfaceModel;
                if (!surf) continue;
                const auto& dm = surf->damageState();
                if (dm.radarDisabled || dm.launcherDisabled || dm.destroyed) {
                    for (const auto& p : e->ms.payloads()) {
                        if ((dm.radarDisabled || dm.destroyed) && p.family == ms::Family::AirRadar && p.state != ms::PayloadState::Failed) {
                            e->ms.setFailed(p.index, true, simTime_);
                        }
                        if ((dm.launcherDisabled || dm.destroyed) && p.family == ms::Family::StoreStation && p.state != ms::PayloadState::Failed) {
                            e->ms.setFailed(p.index, true, simTime_);
                        }
                    }
                }
            }
            flyReleases(); // (the stores the store management released this step)
            stepDamage();  // (the damaged: their leaks, fires and loads - MS-7g)
            // Enforce same-tick MIL-STD-704F main-bus load-shedding if battle damage just killed the final engine.
            for (std::size_t s = 0; s < entries_.size() && s < after.size(); ++s) {
                Entry* e = entries_[s].get();
                if (!e || e->info.role != ms::Role::Aircraft || !e->damage || !e->damage->anyEngineOut()) continue;
                const int nEng = std::min(after[s].engineCount, sim::VehicleState::kMaxEngines);
                if (nEng <= 0) continue;
                int seized = 0;
                for (int ei = 0; ei < nEng; ++ei)
                    if (e->damage->engineOut(ei)) ++seized;
                if (seized >= nEng) {
                    e->powerBus = sim::evaluatePowerBus(nEng, 0, seized, after[s].onGround, after[s].airspeedCalibratedMs);
                    if (e->ms.mainBusPowered()) e->ms.setMainBusPower(false, simTime_);
                }
            }
            debrisField_.step(options_.dt * options_.frameSkip, baseGround_.get(), environment_, simTime_, carriers_.get());
        }
        // Keep the tiles around every vehicle warm (background loaders) so the
        // workers seldom block on a download.
        if (terrain_ && worldSteps_ % 30 == 0) {
            const auto states = pool_->states();
            for (std::size_t s = 0; s < entries_.size(); ++s)
                if (entries_[s]) terrain_->requestAround(states[s].latitudeRad, states[s].longitudeRad);
        }
        vehicleSteps_ += liveCount_ * static_cast<std::uint64_t>(options_.frameSkip);
        ++worldSteps_;
        network_.step(simTime_, options_.dt * options_.frameSkip, this, rng_);
        if (dms_.active()) stepDms();
        fuseTracksV1();
        finishWeaponLinksV1();
        sampleOnRailSeekers();
        recordFrame();
        if (publisher_) {
            for (std::size_t s = 0; s < entries_.size(); ++s)
                if (entries_[s]) poolInputs_[s] = entries_[s]->inputs;
            publisher_->addSteps(liveCount_ * static_cast<std::uint64_t>(options_.frameSkip), 1);
            if (publisher_->due()) { // (its vehicles' flight status worked out only as a snapshot is copied)
                fillStatus();
                const auto rawStates = pool_->states();
                pubStatesBuf_.assign(rawStates.begin(), rawStates.end());
                for (std::size_t s = 0; s < entries_.size() && s < pubStatesBuf_.size(); ++s)
                    applySlidePose(s, pubStatesBuf_[s]);
                publisher_->setDebris(collectDebrisFrame());
                publisher_->setCombatVfx(collectCombatVfxFrame());
                publisher_->setTacticalOverlay(collectTacticalOverlayFrame());
                publisher_->setAvionicsShowcase(collectAvionicsShowcaseFrame());
                const auto wCtrls = collectWeaponControls();
                if (publisher_->publish(simTime_, Span<const sim::VehicleState>(pubStatesBuf_), Span<const sim::ControlInputs>(poolInputs_), false,
                                        Span<const ipc::FlightStatus>(poolStatus_), wCtrls)) {
                    publishMission();
                    publishWeaponDiagnosticsV1();
                }
            }
            const std::int64_t stepEndNs = platform::Clock::nanoseconds();
            const std::int64_t elapsedNs = std::max<std::int64_t>(0, stepEndNs - stepStartNs);
            const std::uint32_t lastUs = static_cast<std::uint32_t>(
                std::min<std::int64_t>(elapsedNs / 1000, 60000000LL));
            if (stepTimeEmaUs_ <= 0.0) stepTimeEmaUs_ = static_cast<double>(lastUs);
            else stepTimeEmaUs_ = 0.88 * stepTimeEmaUs_ + 0.12 * static_cast<double>(lastUs);
            if (stepPeakWindowStartNs_ == 0) {
                stepPeakWindowStartNs_ = stepEndNs;
                stepTimePeakWindowUs_ = lastUs;
                stepTimePeakHeldUs_ = lastUs;
            } else {
                if (lastUs > stepTimePeakWindowUs_) stepTimePeakWindowUs_ = lastUs;
                if (stepEndNs - stepPeakWindowStartNs_ >= 1000000000LL) {
                    stepTimePeakHeldUs_ = stepTimePeakWindowUs_;
                    stepTimePeakWindowUs_ = lastUs;
                    stepPeakWindowStartNs_ = stepEndNs;
                } else if (stepTimePeakWindowUs_ > stepTimePeakHeldUs_) {
                    stepTimePeakHeldUs_ = stepTimePeakWindowUs_;
                }
            }
            const std::uint32_t budgetUs = static_cast<std::uint32_t>(
                std::clamp(options_.dt * std::max(1, options_.frameSkip) * 1e6, 1.0, 60000000.0));
            publisher_->recordStepTimingUs(
                lastUs,
                static_cast<std::uint32_t>(stepTimeEmaUs_ + 0.5),
                std::max(stepTimePeakHeldUs_, stepTimePeakWindowUs_),
                budgetUs);
        }
    }
}

void World::publishNow() {
    if (!publisher_) return;
    for (std::size_t s = 0; s < entries_.size(); ++s)
        if (entries_[s]) poolInputs_[s] = entries_[s]->inputs;
    fillStatus();
    const auto rawStates = pool_->states();
    std::vector<sim::VehicleState> pubStates(rawStates.begin(), rawStates.end());
    for (std::size_t s = 0; s < entries_.size() && s < pubStates.size(); ++s)
        applySlidePose(s, pubStates[s]);
    publisher_->setDebris(collectDebrisFrame());
    publisher_->setCombatVfx(collectCombatVfxFrame());
    publisher_->setTacticalOverlay(collectTacticalOverlayFrame());
    publisher_->setAvionicsShowcase(collectAvionicsShowcaseFrame());
    publisher_->publish(simTime_, Span<const sim::VehicleState>(pubStates), Span<const sim::ControlInputs>(poolInputs_), true, Span<const ipc::FlightStatus>(poolStatus_),collectWeaponControls());
    publishMission();
    publishWeaponDiagnosticsV1();
}

void World::fillStatus() {
    // what the viewer shows of each vehicle's Vehicle Interface (docs/architecture/modules/simulation/vehicle-interface.md, 7.3): its weight, the least
    // airspeeds that leaves it, its speed floor, the bank its airspeed leaves a turn, its activities' flags
    if (poolStatus_.size() != entries_.size()) poolStatus_.resize(entries_.size());
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        double* d = poolStatus_[s].derived;
        const Entry* e = entries_[s].get();
        if (!e) {
            std::fill(d, d + ipc::kDerivedCount, 0.0);
            continue;
        }
        // Observational V1 sidecar: copy native fusion knowledge, never rebuild
        // association or sensor truth in a viewer/client.
        if(publisher_) {
            ipc::FusionRecordV1 fusion;
            fusion.vehicleId=e->info.id;fusion.generation=e->info.generation;fusion.timeS=simTime_;
            fusion.rejectedInputs=e->fusion.rejected();fusion.capacityRefusals=e->fusion.capacityRefusals();
            const auto picture=e->fusion.snapshot();fusion.total=static_cast<std::uint32_t>(picture.size());
            for(const auto& source:picture) {
                if(fusion.count>=ipc::kFusionDisplayEntitiesV1)break;
                auto& target=fusion.entities[fusion.count++];target.id=source.id;target.state=static_cast<std::uint32_t>(source.state);
                target.sourceCount=static_cast<std::uint32_t>(source.sources.size());
                for(const auto& contributor:source.sources)target.sourceKinds|=1u<<static_cast<unsigned>(contributor.kind);
                target.identityKnown=source.identityKnown?1u:0u;target.standardIdentity=source.standardIdentity;
                target.lastUpdateS=source.lastUpdateS;target.validUntilS=source.validUntilS;
                std::copy(std::begin(source.stateEcef),std::end(source.stateEcef),target.stateEcef);
                std::copy(std::begin(source.covarianceEcef),std::end(source.covarianceEcef),target.covarianceEcef);
            }
            publisher_->setFusion(static_cast<std::uint32_t>(s),fusion);
        }
        const control::Performance& p = e->host.performance();
        const double mass = e->host.massKg();
        d[ipc::kDerivedMassKg] = std::isfinite(mass) ? mass : 0.0;
        d[ipc::kDerivedStallCasMs] = p.hovers ? std::numeric_limits<double>::quiet_NaN() : p.minCasMs;
        d[ipc::kDerivedLeastCasMs] = p.hovers ? std::numeric_limits<double>::quiet_NaN() : p.leastCasMs();
        d[ipc::kDerivedFloorCasMs] = e->stack.speedFloorCasMs();
        d[ipc::kDerivedBankCapRad] = e->stack.bankCapRad();
        static_assert(control::kActivityLowEnergy == ipc::kConstraintLowEnergy &&
                          control::kActivityDeviating == ipc::kConstraintDeviating &&
                          control::kActivityUpset == ipc::kConstraintUpset,
                      "the published constraint bits are the wire contract's");
        d[ipc::kDerivedConstraints] = static_cast<double>(e->host.constraints());
        d[ipc::kDerivedLoadRatio] = p.loadSpeedRatio;
        // where its CG is from its model's origin: what the viewer hangs its picture from (its stores on their stations)
        const auto& model = pool_->vehicle(e->slot);
        model.cgFromOriginBodyM(d + ipc::kDerivedCgFromOriginM);
        // what each engine burns: what the viewer lays its contrails and its smoke from
        for (int k = 0; k < sim::VehicleState::kMaxEngines; ++k) d[ipc::kDerivedFuelFlowKgS + static_cast<std::size_t>(k)] = model.engineFuelFlowKgS(k);
    }
}

void World::publishMission() {
    for (std::size_t s = 0; s < entries_.size() && s < publisher_->capacity(); ++s) {
        Entry* e = entries_[s].get();
        if (!e) continue;
        const ms::Host& host = e->ms;
        // what the record would show: the payloads' states and progress, the radars' scans and detections
        std::uint64_t sig = 1469598103934665603ull;
        auto mix = [&](std::uint64_t v) { sig = (sig ^ v) * 1099511628211ull; };
        mix(e->info.id);
        bool progressing = false; // (a warm-up or a BIT: its progress shown)
        for (const auto& p : host.payloads()) {
            mix(static_cast<std::uint64_t>(p.state));
            progressing |= p.state == ms::PayloadState::Starting || p.state == ms::PayloadState::Bit;
        }
        if (progressing)
            for (const auto& a : host.activities())
                if (a.live() && std::isfinite(a.percent)) mix(static_cast<std::uint64_t>(a.percent));
        for (std::uint16_t i = 0; i < host.payloads().size(); ++i)
            if (const auto* r = host.radar(i)) {
                mix(r->dwells()), mix(r->detectionCount()), mix(r->active() ? 1u + static_cast<unsigned>(r->searching().mode) : 0u);
                mix(r->tracks().size()), mix(r->tentativeTracks());
            }
        mix(host.storeRevision()); // (its stores: loaded, released)
        mix(host.doorsRevision()); // (its bays' doors moving)
        for (const auto& st : host.stores()) mix(static_cast<std::uint64_t>(st.status));
        if (sig == e->missionSignature) continue;
        e->missionSignature = sig;
        if (!missionScratch_) missionScratch_ = std::make_unique<ipc::MissionRecord>(); // (some 9 KiB: off the stack, made once)
        ipc::MissionRecord& m = *missionScratch_;
        m.~MissionRecord(), new (&m) ipc::MissionRecord(); // (empty again: its SeqLock is not assignable)
        m.vehicleId = e->info.id;
        m.simTime = simTime_;
        const auto& payloads = host.payloads();
        if (e->cachedPayloadCapStrings.size() != payloads.size()) {
            const auto& caps = host.capabilities();
            e->cachedPayloadCapStrings.resize(payloads.size());
            for (std::size_t pi = 0; pi < payloads.size(); ++pi) {
                std::string list;
                for (const auto& c : caps) {
                    if (c.payload != payloads[pi].index || c.type == ms::CapabilityType::Status) continue;
                    std::string id = ms::capabilityTypeId(c.type);
                    id = id.substr(id.rfind('.') + 1);
                    if (c.support != control::Support::Supported) id += " (MS-" + std::to_string(c.stage) + ")";
                    list += (list.empty() ? "" : ", ") + id;
                }
                e->cachedPayloadCapStrings[pi] = std::move(list);
            }
        }
        for (std::size_t pi = 0; pi < payloads.size(); ++pi) {
            const auto& p = payloads[pi];
            if (m.payloadCount >= ipc::kMissionPayloads) break;
            ipc::MissionPayload& out = m.payloads[m.payloadCount++];
            copyName(out.name, sizeof out.name, p.name);
            copyName(out.designation, sizeof out.designation, p.designation);
            copyName(out.capabilities, sizeof out.capabilities, e->cachedPayloadCapStrings[pi]);
            static_assert(static_cast<std::uint32_t>(ms::Family::Count) == ipc::kMissionFamilies,
                          "the published family codes are the wire contract's");
            out.family = static_cast<std::uint8_t>(p.family);
            out.state = static_cast<std::uint8_t>(p.state);
            out.count = p.count;
            out.percent = std::numeric_limits<float>::quiet_NaN();
            for (const auto& a : host.activities())
                if (a.live() && a.payload == p.index && std::isfinite(a.percent)) out.percent = static_cast<float>(a.percent);
        }
        for (const auto& st : host.stores()) {
            if (m.storeCount >= ipc::kMissionStores) break;
            ipc::MissionStore& o = m.stores[m.storeCount++];
            o.station = static_cast<std::uint8_t>(st.station);
            o.status = static_cast<std::uint8_t>(st.status);
            o.bayDoors = static_cast<std::uint8_t>(std::lround(255.0 * std::clamp(st.bayDoors, 0.0, 1.0)));
            copyName(o.mnemonic, sizeof o.mnemonic, st.mnemonic);
            copyName(o.store, sizeof o.store, st.store);
        }
        for (std::uint16_t i = 0; i < host.payloads().size() && m.radarCount < ipc::kMissionRadars; ++i) {
            const auto* r = host.radar(i);
            if (!r) continue;
            const ms::RadarStatus st = host.radarStatus(i);
            ipc::MissionRadar& out = m.radars[m.radarCount++];
            out.payload = i;
            out.searching = st.searching ? 1 : 0, out.mode = static_cast<std::uint8_t>(st.mode);
            out.rotodome = st.rotodome ? 1 : 0, out.electronic = st.electronic ? 1 : 0, out.bars = static_cast<std::uint8_t>(st.bars);
            out.signalLevel = st.signalLevel ? 1 : 0;
            out.task = static_cast<std::uint8_t>(st.task), out.acquiring = st.acquiring ? 1 : 0, out.illuminating = st.illuminating ? 1 : 0;
            if (st.searching && st.signalLevel && r->snapshot().kept && m.rangeDoppler.radar == 0xFF)
                publishRangeDoppler(*r, static_cast<std::uint8_t>(m.radarCount - 1), m.rangeDoppler);
            out.beamAzimuthRad = static_cast<float>(st.beamAzimuthRad), out.beamElevationRad = static_cast<float>(st.beamElevationRad);
            out.framePeriodS = static_cast<float>(st.framePeriodS);
            out.azimuthCentreRad = static_cast<float>(st.azimuthCentreRad), out.azimuthHalfWidthRad = static_cast<float>(st.azimuthHalfWidthRad);
            out.elevationCentreRad = static_cast<float>(st.elevationCentreRad), out.rangeScaleM = static_cast<float>(st.rangeScaleM);
            out.azimuthLimitRad = static_cast<float>(st.azimuthLimitRad), out.elevationLimitRad = static_cast<float>(st.elevationLimitRad);
            out.instrumentedRangeM = static_cast<float>(st.instrumentedRangeM);
            out.beamwidthAzimuthRad = static_cast<float>(st.beamwidthAzimuthRad), out.beamwidthElevationRad = static_cast<float>(st.beamwidthElevationRad);
            out.frequencyHz = st.frequencyHz;
            out.dwells = st.dwells, out.detections = st.detections;
            const auto& kept = r->detections();
            const std::size_t first = kept.size() > ipc::kMissionDetections ? kept.size() - ipc::kMissionDetections : 0;
            for (std::size_t k = first; k < kept.size(); ++k) {
                const auto& d = kept[k];
                ipc::MissionDetection& o = out.recent[out.recentCount++];
                o.timeS = d.timeS;
                o.rangeM = static_cast<float>(d.rangeM), o.azimuthRad = static_cast<float>(d.azimuthRad);
                o.elevationRad = static_cast<float>(d.elevationRad), o.rangeRateMs = static_cast<float>(d.rangeRateMs);
                o.snrDb = static_cast<float>(d.snrDb), o.truth = d.truth;
            }
            // its tracks, from the carrier now
            out.falseAlarms = st.falseAlarms;
            out.tentativeTracks = st.tentativeTracks;
            const sim::VehicleState& own = pool_->states()[s];
            double rb[9];
            sim::attitude::bodyToEcefFromQuaternion(own.attitudeEcefToBody, rb);
            auto tracks = host.amtiTracks(i, simTime_, own);
            // (the track it follows first: shown whatever the display's count)
            const auto followed = std::find_if(tracks.begin(), tracks.end(), [&](const ms::AmtiTrack& t) { return st.designatedTrack && t.id == st.designatedTrack; });
            if (followed != tracks.end()) std::rotate(tracks.begin(), followed, followed + 1);
            for (const ms::AmtiTrack& t : tracks) {
                if (out.trackCount >= ipc::kMissionTracks) break;
                ipc::MissionTrack& o = out.tracks[out.trackCount++];
                o.id = static_cast<std::uint32_t>(t.id), o.updates = t.updates, o.truth = t.truth;
                o.flags = st.designatedTrack && t.id == st.designatedTrack ? ipc::kMissionTrackDesignated : 0u;
                o.rangeM = static_cast<float>(t.rangeM), o.azimuthRad = static_cast<float>(t.azimuthRad);
                o.elevationRad = static_cast<float>(t.elevationRad), o.rangeRateMs = static_cast<float>(t.rangeRateMs);
                const double v[3] = {t.stateEcef[1], t.stateEcef[3], t.stateEcef[5]};
                const double vb[2] = {rb[0] * v[0] + rb[3] * v[1] + rb[6] * v[2], rb[1] * v[0] + rb[4] * v[1] + rb[7] * v[2]};
                o.headingRad = static_cast<float>(std::atan2(vb[1], vb[0]));
                o.speedMs = static_cast<float>(std::hypot(t.velocityNedMs[0], t.velocityNedMs[1]));
                o.sigmaM = static_cast<float>(t.positionSigmaM);
                o.sinceUpdateS = static_cast<float>(simTime_ - t.lastUpdateS);
            }
        }
        publisher_->setMission(static_cast<std::uint32_t>(s), m);
    }
}

void World::recordVehicle(const Entry& e) {
    if (!recorder_.isOpen()) return;
    ipc::RecordedVehicle r;
    r.id = e.info.id;
    r.generation = e.info.generation;
    r.alive = e.info.alive ? 1 : 0;
    r.controlLevel = static_cast<std::uint8_t>(e.stack.activeLevel());
    copyName(r.name, ipc::kNameLength, e.info.name);
    copyName(r.type, ipc::kTypeLength, e.info.type);
    copyName(r.model, ipc::kPathLength, e.info.model);
    r.initialLatitudeDeg = e.info.initial.latitudeDeg;
    r.initialLongitudeDeg = e.info.initial.longitudeDeg;
    r.initialAltitudeMslM = e.info.initial.altitudeMslM;
    r.initialHeadingDeg = e.info.initial.headingDeg;
    recorder_.writeVehicle(static_cast<std::uint32_t>(e.slot), r);
}

void World::recordFrame() {
    if (!recorder_.isOpen()) return;
    if (lastRecordedTime_ >= 0.0 && simTime_ - lastRecordedTime_ < options_.recordIntervalSeconds - 1e-9) return;
    lastRecordedTime_ = simTime_;
    const auto states = pool_->states();
    std::vector<std::pair<std::uint32_t, ipc::VehicleSample>> samples;
    samples.reserve(liveCount_);
    // (a replay shows of each vehicle what a live viewer is told: its flight status - its weight, its least airspeeds,
    // its floor, its flags - its model hung from its origin, what its engines burn)
    fillStatus();
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        if (!entries_[s]) continue;
        ipc::VehicleSample v;
        v.state = states[s];
        applySlidePose(s, v.state);
        v.inputs = entries_[s]->inputs;
        std::copy(poolStatus_[s].derived, poolStatus_[s].derived + ipc::kDerivedCount, v.derived);
        samples.emplace_back(static_cast<std::uint32_t>(s), v);
    }

    // the environment, where it changed since it was last recorded (a replay's air and weather)
    if (environment_.revision != recordedEnvironment_) {
        recorder_.writeEnvironment(environment_);
        recordedEnvironment_ = environment_.revision;
    }
    // the stores, where they changed since they were last recorded (in force from this snapshot)
    if (recordedStores_.size() < entries_.size()) recordedStores_.resize(entries_.size());
    for (std::size_t s = 0; s < entries_.size(); ++s) {
        std::vector<ipc::MissionStore> now;
        if (entries_[s])
            for (const auto& st : entries_[s]->ms.stores()) {
                if (now.size() >= ipc::kMissionStores) break;
                ipc::MissionStore& o = now.emplace_back();
                o.station = static_cast<std::uint8_t>(st.station);
                o.status = static_cast<std::uint8_t>(st.status);
                o.bayDoors = static_cast<std::uint8_t>(std::lround(255.0 * std::clamp(st.bayDoors, 0.0, 1.0)));
                copyName(o.mnemonic, sizeof o.mnemonic, st.mnemonic);
                copyName(o.store, sizeof o.store, st.store);
            }
        auto& was = recordedStores_[s];
        const bool same = was.size() == now.size() &&
                          (now.empty() || std::memcmp(was.data(), now.data(), now.size() * sizeof(ipc::MissionStore)) == 0);
        if (!same) {
            recorder_.writeStores(static_cast<std::uint32_t>(s), now);
            was = std::move(now);
        }
    }
    recorder_.writeWeaponControls(simTime_,collectWeaponControls());
    recorder_.writeSnapshot(simTime_, samples);
    // Optional companion .debris sidecar (VIS-M11): in LightweightDebris mode record 1-to-1 aligned frames from t=0
    // so replay seeking and detonation/impact transitions have exact zero-offset synchronization with .fsrec.
    const auto debrisFrame = collectDebrisFrame();
    const bool wantDebrisSidecar = destructionMode_ == DestructionModeV1::LightweightDebris ||
                                   !debrisFrame.bodies.empty() || !debrisFrame.vehicles.empty() || debrisRecorder_.isOpen();
    if (wantDebrisSidecar) {
        if (!debrisRecorder_.isOpen() && !options_.recordPath.empty())
            debrisRecorder_.open(options_.recordPath.string() + ".debris");
        if (debrisRecorder_.isOpen()) debrisRecorder_.write(debrisFrame);
    }
    // Optional companion .vfx sidecar (VIS-M13): lazy-opened on first combat projectile, decoy, or VFX event
    // so non-combat recordings produce zero extra files while combat replays have exact frame-aligned visuals.
    const auto vfxFrame = collectCombatVfxFrame();
    const bool wantVfxSidecar = !vfxFrame.projectiles.empty() || !vfxFrame.decoys.empty() ||
                                !vfxFrame.events.empty() || combatVfxRecorder_.isOpen();
    if (wantVfxSidecar) {
        if (!combatVfxRecorder_.isOpen() && !options_.recordPath.empty())
            combatVfxRecorder_.open(options_.recordPath.string() + ".vfx");
        if (combatVfxRecorder_.isOpen()) combatVfxRecorder_.write(vfxFrame);
    }
    // Optional companion .tact sidecar (VIS-M14): lazy-opened on first tactical/EMSO/extended-propulsion record
    // so legacy recordings produce zero extra files while tactical replays carry exact native overlay frames.
    const auto tactFrame = collectTacticalOverlayFrame();
    const bool wantTactSidecar = !tactFrame.empty() || tacticalRecorder_.isOpen();
    if (wantTactSidecar) {
        if (!tacticalRecorder_.isOpen() && !options_.recordPath.empty())
            tacticalRecorder_.open(options_.recordPath.string() + ".tact");
        if (tacticalRecorder_.isOpen()) tacticalRecorder_.write(tactFrame);
    }
    // Optional companion .m15 sidecar (VIS-M15): lazy-opened for Live+Replay avionics/X-Ray/kill-cam parity.
    const auto avFrame = collectAvionicsShowcaseFrame();
    const bool wantAvSidecar = !avFrame.empty() || avionicsRecorder_.isOpen();
    if (wantAvSidecar) {
        if (!avionicsRecorder_.isOpen() && !options_.recordPath.empty())
            avionicsRecorder_.open(options_.recordPath.string() + ".m15");
        if (avionicsRecorder_.isOpen()) avionicsRecorder_.write(avFrame);
    }
}

void World::publishVehicle(const Entry& e) {
    recordVehicle(e);
    if (!publisher_) return;
    ipc::VehicleRecord r;
    r.id = e.info.id;
    r.generation = e.info.generation;
    r.alive = e.info.alive ? 1 : 0;
    r.controlLevel = static_cast<std::uint8_t>(e.stack.activeLevel());
    copyName(r.name, ipc::kNameLength, e.info.name);
    copyName(r.type, ipc::kTypeLength, e.info.type);
    copyName(r.model, ipc::kPathLength, e.info.model);
    r.initialLatitudeDeg = e.info.initial.latitudeDeg;
    r.initialLongitudeDeg = e.info.initial.longitudeDeg;
    r.initialAltitudeMslM = e.info.initial.altitudeMslM;
    r.initialHeadingDeg = e.info.initial.headingDeg;
    publisher_->setVehicle(static_cast<std::uint32_t>(e.slot), r);
    publishNow();
}

namespace {

class CarrierDeckContactBridge final : public DeckContactProvider {
public:
    explicit CarrierDeckContactBridge(std::shared_ptr<const effects::CarrierFleet> fleet)
        : fleet_(std::move(fleet)) {}

    bool sampleDeckContact(const double pointEcefM[3], double /*simTimeS*/,
                           DeckContactSample& out) const noexcept override {
        if (!fleet_ || fleet_->carrierCount() == 0) return false;
        const double x = pointEcefM[0], y = pointEcefM[1], z = pointEcefM[2];
        const double p = std::hypot(x, y);
        if (!(p > 1.0) && !(std::abs(z) > 1.0)) return false;
        constexpr double a = effects::carrier_math::kWgs84A;
        constexpr double f = effects::carrier_math::kWgs84F;
        constexpr double e2 = effects::carrier_math::kWgs84E2;
        const double b = a * (1.0 - f);
        const double ep2 = (a * a - b * b) / (b * b);
        const double lon = std::atan2(y, x);
        const double theta = std::atan2(z * a, p * b);
        const double sT = std::sin(theta), cT = std::cos(theta);
        const double lat = std::atan2(z + ep2 * b * sT * sT * sT, p - e2 * a * cT * cT * cT);
        const double sLat = std::sin(lat), cLat = std::cos(lat);
        const double n = a / std::sqrt(1.0 - e2 * sLat * sLat);
        const double alt = (std::abs(cLat) > 1e-6)
            ? (p / cLat - n)
            : (std::abs(z) / std::max(std::abs(sLat), 1e-6) - n * (1.0 - e2));

        effects::DeckContactSample cs{};
        if (!fleet_->sampleDeckContactEcef(pointEcefM, lat, lon, alt, cs) || !cs.onDeckFootprint) {
            return false;
        }
        out.onDeck = true;
        out.deckHeightMslM = cs.deckHeightMslM;
        out.signedClearanceM = cs.heightAboveDeckM;
        for (int k = 0; k < 3; ++k) {
            out.deckNormalEcef[k] = cs.deckNormalEcef[k];
            out.deckVelocityEcef[k] = cs.deckVelocityEcefMs[k];
        }
        out.frictionScale = cs.frictionCoeff / 0.85;
        out.wet = cs.frictionCoeff < 0.70;
        out.carrierId = cs.carrierId;
        return true;
    }

private:
    std::shared_ptr<const effects::CarrierFleet> fleet_;
};

} // namespace

effects::CarrierId World::addCarrier(const effects::CarrierSpec& spec) {
    if (!carriers_) carriers_ = std::make_shared<effects::CarrierFleet>();
    if (environment_.windSpeedMs > 0.0 || environment_.windGustMs > 0.0 ||
        environment_.turbulence > 0.0 || environment_.precipitation > 0.0) {
        carriers_->setEnvironment(environment_.windDirectionDeg, environment_.windSpeedMs,
                                  environment_.windGustMs, environment_.turbulence,
                                  environment_.precipitation);
    }
    const effects::CarrierId id = carriers_->addCarrier(spec);
    if (id != effects::kNoCarrier) {
        control::bindCarrierQuery(this, carriers_.get(), false);
        control::bindCarrierQuery(&stepView_, carriers_.get(), false);
        if (!deckContactProvider_) {
            if (!defaultCarrierDeckContact_) {
                defaultCarrierDeckContact_ = std::make_shared<CarrierDeckContactBridge>(carriers_);
            }
            deckContactProvider_ = defaultCarrierDeckContact_;
        }
    }
    return id;
}

bool World::removeCarrier(effects::CarrierId id) {
    if (!carriers_) return false;
    const bool removed = carriers_->removeCarrier(id);
    if (carriers_->carrierCount() == 0) {
        control::unbindCarrierQuery(&stepView_);
        control::unbindCarrierQuery(this);
        if (deckContactProvider_ == defaultCarrierDeckContact_) {
            deckContactProvider_.reset();
        }
    }
    return removed;
}

bool World::carrierState(effects::CarrierId id, effects::CarrierState& out) const noexcept {
    return carriers_ && carriers_->carrierState(id, out);
}

std::vector<effects::CarrierState> World::carriers() const {
    return carriers_ ? carriers_->snapshot() : std::vector<effects::CarrierState>{};
}

std::vector<effects::CarrierVisualOverlayState> World::carrierOverlays() const {
    std::vector<effects::CarrierVisualOverlayState> out;
    if (!carriers_) return out;
    const auto snap = carriers_->snapshot();
    out.reserve(snap.size());
    for (const auto& st : snap) out.push_back(carriers_->visualOverlay(st.id));
    return out;
}

std::optional<effects::CarrierDeckTelemetry> World::carrierDeckTelemetry(std::uint32_t vehicleId) const {
    const Entry* e = entry(vehicleId);
    if (!e || !e->carrierDeckEffect) return std::nullopt;
    return e->carrierDeckEffect->telemetry();
}

bool World::armCarrierCatapult(std::uint32_t vehicleId, int catIndex, double targetEndAirspeedMs) {
    Entry* e = entry(vehicleId);
    if (!e || !e->carrierDeckEffect) return false;
    e->carrierDeckEffect->armCatapult(catIndex, targetEndAirspeedMs);
    return true;
}

bool World::fireCarrierCatapult(std::uint32_t vehicleId) {
    Entry* e = entry(vehicleId);
    if (!e || !e->carrierDeckEffect) return false;
    e->carrierDeckEffect->fireCatapult();
    return true;
}

bool World::setCarrierHook(std::uint32_t vehicleId, bool deploy, bool immediate) {
    Entry* e = entry(vehicleId);
    if (!e || !e->carrierDeckEffect) return false;
    e->carrierDeckEffect->setHookCommand(deploy, immediate);
    e->lastSyncedHookCmd = deploy;
    control::setArresterHookCommand(&stepView_, vehicleId, deploy);
    return true;
}

bool World::releaseCarrierArrestment(std::uint32_t vehicleId) {
    Entry* e = entry(vehicleId);
    if (!e || !e->carrierDeckEffect) return false;
    e->carrierDeckEffect->releaseArrestment();
    return true;
}

bool World::setRefuelProbe(std::uint32_t vehicleId, bool deploy, bool immediate) {
    Entry* e = entry(vehicleId);
    if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft) return false;
    const auto* hw = ms::refuel::lookupRefuelHardware(e->info.aircraft);
    if (!hw || hw->kind == ms::refuel::ReceptacleKind::None) return false;
    if (ms::refuel::aircraftHasFixedRefuelProbe(e->info.aircraft)) {
        e->refuelProbeCommanded = true;
        e->refuelProbeExplicit = true;
        e->refuelProbePos01 = 1.0;
        return true;
    }
    if (e->refuelProbeDamaged) return false;
    e->refuelProbeCommanded = deploy;
    e->refuelProbeExplicit = true;
    if (immediate) e->refuelProbePos01 = deploy ? 1.0 : 0.0;
    return true;
}

double World::refuelProbePosition(std::uint32_t vehicleId) const noexcept {
    const Entry* e = entry(vehicleId);
    if (!e || !e->info.alive) return 0.0;
    return e->refuelProbePos01;
}

bool World::refuelProbeDamaged(std::uint32_t vehicleId) const noexcept {
    const Entry* e = entry(vehicleId);
    if (!e || !e->info.alive) return false;
    return e->refuelProbeDamaged;
}

ms::RefuelVisualCueV1 World::refuelVisualCue(std::uint32_t vehicleId) const {
    ms::RefuelVisualCueV1 out{};
    const Entry* e = entry(vehicleId);
    if (!e || !e->info.alive || e->refuelVisualHistory.empty()) return out;
    // Realistic human/optical VisNav visual-processing & neuromuscular transport latency (0.16 s)
    constexpr double kVisualTransportDelayS = 0.16;
    const double targetTime = simTime_ - kVisualTransportDelayS;
    const ms::RefuelVisualCueV1* chosen = &e->refuelVisualHistory.front();
    for (const auto& sample : e->refuelVisualHistory) {
        if (sample.sampleTimeS <= targetTime + 1e-6) {
            chosen = &sample;
        } else {
            break;
        }
    }
    return *chosen;
}

} // namespace fsim::session
