#include "simulation/mission_systems/refuel/AerialRefuel.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <limits>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace fsim::ms::refuel {

namespace {

constexpr double kDegToRad = geom::kPi / 180.0;
constexpr double kGravityMs2 = 9.80665;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

double refuelAirDensityKgM3(double altitudeMslM, double seaLevelTempK, double seaLevelPressurePa) noexcept {
    const double h = std::isfinite(altitudeMslM) ? std::clamp(altitudeMslM, -500.0, 51000.0) : 0.0;
    const double t0 = (std::isfinite(seaLevelTempK) && seaLevelTempK > 180.0 && seaLevelTempK < 340.0)
                          ? seaLevelTempK
                          : 288.15;
    const double p0 = (std::isfinite(seaLevelPressurePa) && seaLevelPressurePa > 50000.0 && seaLevelPressurePa < 120000.0)
                          ? seaLevelPressurePa
                          : 101325.0;
    if (t0 == 288.15 && p0 == 101325.0 && h >= 0.0) {
        return 1.225 * geom::densityRatio(h);
    }
    // Exact U.S. Standard Atmosphere 1976 / ICAO Doc 7488 multi-layer profile (0..51 km)
    // anchored to live sea-level (T0, P0), consistent with geom::densityRatio & OpticalSensor.
    constexpr double kGasConstAir = 287.05287;
    constexpr double kLapseRateKM = 0.0065;
    constexpr double kTropopauseM = 11000.0;
    constexpr double kExp = kGravityMs2 / (kGasConstAir * kLapseRateKM);
    const double tTrop = std::max(180.0, t0 - kLapseRateKM * kTropopauseM);
    if (h <= kTropopauseM) {
        const double temp = std::max(180.0, t0 - kLapseRateKM * h);
        const double pressure = p0 * std::pow(temp / t0, kExp);
        return pressure / (kGasConstAir * temp);
    }
    const double pTrop = p0 * std::pow(tTrop / t0, kExp);
    if (h <= 20000.0) {
        const double pressure = pTrop * std::exp(-kGravityMs2 * (h - kTropopauseM) / (kGasConstAir * tTrop));
        return std::max(1e-5, pressure / (kGasConstAir * tTrop));
    }
    const double p20 = pTrop * std::exp(-kGravityMs2 * (20000.0 - kTropopauseM) / (kGasConstAir * tTrop));
    constexpr double kExp2 = -kGravityMs2 / (0.0010 * kGasConstAir);
    if (h <= 32000.0) {
        const double temp = tTrop + 0.0010 * (h - 20000.0);
        const double pressure = p20 * std::pow(temp / tTrop, kExp2);
        return std::max(1e-5, pressure / (kGasConstAir * temp));
    }
    const double t32 = tTrop + 12.0;
    const double p32 = p20 * std::pow(t32 / tTrop, kExp2);
    constexpr double kExp3 = -kGravityMs2 / (0.0028 * kGasConstAir);
    if (h <= 47000.0) {
        const double temp = t32 + 0.0028 * (h - 32000.0);
        const double pressure = p32 * std::pow(temp / t32, kExp3);
        return std::max(1e-5, pressure / (kGasConstAir * temp));
    }
    const double t47 = t32 + 42.0;
    const double p47 = p32 * std::pow(t47 / t32, kExp3);
    const double pressure = p47 * std::exp(-kGravityMs2 * (h - 47000.0) / (kGasConstAir * t47));
    return std::max(1e-5, pressure / (kGasConstAir * t47));
}

// Mechanical & aerodynamic actuator limits (real KC-135R / KC-46A flying boom and hose-drogue physics).
constexpr double kBoomStowedElRad = -6.0 * kDegToRad;    ///< Stowed boom tucked under aft ventral tailcone
constexpr double kBoomTrailElRad = -30.0 * kDegToRad;    ///< Nominal ready trail elevation (-30 deg)
constexpr double kBoomTrailExtM = 2.6;                   ///< Mid-stroke operational trail extension when Ready (~10.8 m total)
constexpr double kBoomMaxSlewRadS = 12.0 * kDegToRad;    ///< Ruddevator aerodynamic slew rate cap (12 deg/s)
constexpr double kBoomMaxExtRateMs = 1.2;                ///< Telescoping tube actuator rate cap (1.2 m/s)
constexpr double kBoomCaptureRadiusM = 0.065;            ///< Physical 4-inch UARRSI socket bore radius (m) — zero teleport snap!
constexpr double kBoomLatchMaxRelSpeedMs = 0.85;         ///< Max relative closure speed for boom latch (m/s)
constexpr double kBoomBreakawayElRad = -18.0 * kDegToRad;

constexpr double kHoseReelRateMs = 1.5;                  ///< Hose-drum payout/retraction rate (~1.5 m/s)
constexpr double kHoseReelTakeupRateMs = 0.95;           ///< Active constant-tension HDU take-up motor rate cap (m/s)
constexpr double kDrogueCaptureRadiusM = 0.085;          ///< Physical MA-2 aluminum throat coupler bore radius (m) — zero teleport!
constexpr double kDrogueFunnelMouthRadiusM = 0.40;       ///< Factual 32-in (0.81 m dia) NATO MA-2 conical funnel mouth radius (m)
constexpr double kDrogueRimOuterRadiusM = 0.51;          ///< Factual 32-in outer stabilization hoop + probe collar impact radius (m)
constexpr double kDrogueLatchMaxRelSpeedMs = 1.50;       ///< Safe probe-to-drogue stab closure cap matching 3 kt (1.5 m/s) NATOPS envelope
constexpr double kDrogueRimShearSpeedMs = 2.60;          ///< High-energy rim strike threshold that shears/jams probe (m/s)
constexpr double kDrogueAzLimitRad = 22.0 * kDegToRad;   ///< Lateral hose cone breakaway limit
constexpr double kDrogueElMinRad = -44.0 * kDegToRad;    ///< Lower hose cone breakaway limit
constexpr double kDrogueElMaxRad = -2.0 * kDegToRad;     ///< Upper hose cone breakaway limit
constexpr double kDrogueMaxPushInM = 4.0;                ///< Max hose reel take-up before hose whip/kink breakaway
constexpr double kDrogueMaxTautOverpullM = 0.60;         ///< Mechanical coupling disconnect when pulled taut past reel cushion
constexpr int kHoseSegments = 10;                        ///< Ro & Kamman finite-segment hose discretization (10 segs / 11 nodes)
constexpr int kHoseNodes = kHoseSegments + 1;
constexpr double kBoomMaxRuddervatorRad = 22.0 * kDegToRad; ///< Max V-ruddervator flap deflection (rad)
constexpr double kBoomTubeStrikeRadiusM = 0.65;          ///< Rigid outer boom barrel (0.18 m) + canopy crown (0.47 m) contact radius (m)

// Complete 35-aircraft factual aerial refueling hardware table.
// All portFromOriginBodyM coordinates are in airframe model-origin body frame (+x fwd, +y right/starboard, +z down),
// verified against each aircraft's Hangar .glb vertex skin and published public technical references.
constexpr std::array<AircraftRefuelHardware, 35> kFleetHardware = {{
    // --- Flying Boom UARRSI Receptacle (12 aircraft, exact .glb triangle-raycasted top skin) ---
    {"a10c", ReceptacleKind::FlyingBoomUarrsi, {6.35, 0.0, -0.843}, 32.0, 0.62, 17.60,
     "A-10C Thunderbolt II: forward nose dorsal centerline UARRSI receptacle ahead of windscreen"},
    {"b52h", ReceptacleKind::FlyingBoomUarrsi, {11.50, 0.0, -1.634}, 55.0, 1.35, 56.40,
     "B-52H Stratofortress: dorsal forward fuselage centerline UARRSI receptacle aft of flight deck"},
    {"c17a", ReceptacleKind::FlyingBoomUarrsi, {13.50, 0.0, -2.599}, 55.0, 2.20, 51.80,
     "C-17A Globemaster III: dorsal forward fuselage centerline UARRSI receptacle aft of flight deck"},
    {"e3g", ReceptacleKind::FlyingBoomUarrsi, {13.50, 0.0, -1.703}, 50.0, 1.75, 44.44,
     "E-3G Sentry: dorsal forward fuselage centerline UARRSI receptacle aft of flight deck"},
    {"e7a", ReceptacleKind::FlyingBoomUarrsi, {9.00, 0.0, -1.761}, 50.0, 1.70, 34.56,
     "E-7A Wedgetail: dorsal forward fuselage centerline UARRSI receptacle forward of MESA array"},
    {"ec130h", ReceptacleKind::FlyingBoomUarrsi, {7.00, 0.0, -1.220}, 42.0, 1.85, 40.42,
     "EC-130H Compass Call: dorsal forward fuselage centerline UARRSI receptacle above flight deck"},
    {"f15c", ReceptacleKind::FlyingBoomUarrsi, {1.85, -1.12, -0.601}, 45.0, 0.72, 13.05,
     "F-15C Eagle: port (left) wing-root glove UARRSI receptacle"},
    {"f16c", ReceptacleKind::FlyingBoomUarrsi, {-0.85, 0.0, -0.658}, 35.0, 0.58, 9.78,
     "F-16C Fighting Falcon: dorsal spine centerline UARRSI receptacle aft of canopy"},
    {"f22a", ReceptacleKind::FlyingBoomUarrsi, {-1.10, 0.0, -0.982}, 45.0, 0.72, 13.57,
     "F-22A Raptor: dorsal spine centerline UARRSI receptacle behind flush doors"},
    {"f35a", ReceptacleKind::FlyingBoomUarrsi, {-0.95, 0.0, -1.093}, 42.0, 0.68, 10.70,
     "F-35A Lightning II (CTOL): dorsal spine centerline UARRSI receptacle ONLY (no probe)"},
    {"kc46a", ReceptacleKind::FlyingBoomUarrsi, {16.50, 0.0, -3.208}, 55.0, 2.15, 47.58,
     "KC-46A Pegasus: flush forward dorsal centerline UARRSI receiver receptacle"},
    {"rc135w", ReceptacleKind::FlyingBoomUarrsi, {12.50, 0.0, -2.427}, 50.0, 1.75, 39.90,
     "RC-135W Rivet Joint: dorsal forward fuselage centerline UARRSI receptacle above flight deck"},

    // --- Probe-and-Drogue (9 aircraft, GLB-verified extended probe tips with >= +0.14 m MA-2 basket clearance) ---
    {"ea18g", ReceptacleKind::ProbeAndDrogue, {7.60, 0.95, -0.70}, 22.0, 0.68, 13.28,
     "EA-18G Growler: retractable starboard forward nose refueling probe"},
    {"fa18c", ReceptacleKind::ProbeAndDrogue, {6.90, 1.13, -0.68}, 22.0, 0.64, 12.01,
     "F/A-18C Hornet: retractable starboard forward nose refueling probe"},
    {"gripen", ReceptacleKind::ProbeAndDrogue, {4.85, -1.15, -0.72}, 18.0, 0.55, 8.82,
     "JAS 39 Gripen: retractable port (left) forward shoulder refueling probe"},
    {"j10a", ReceptacleKind::ProbeAndDrogue, {6.80, 1.13, -0.82}, 20.0, 0.58, 9.71,
     "J-10A: fixed starboard forward nose refueling probe"},
    {"j20a", ReceptacleKind::ProbeAndDrogue, {8.20, 1.17, -0.92}, 22.0, 0.75, 13.01,
     "J-20A: retractable starboard dorsal-nose refueling probe beside cockpit"},
    {"mirage2000", ReceptacleKind::ProbeAndDrogue, {6.10, 1.09, -0.66}, 18.0, 0.52, 9.34,
     "Mirage 2000: fixed starboard forward nose refueling probe"},
    {"rafale", ReceptacleKind::ProbeAndDrogue, {6.00, 1.09, -0.72}, 20.0, 0.58, 11.08,
     "Dassault Rafale: fixed starboard forward nose refueling probe"},
    {"su57", ReceptacleKind::ProbeAndDrogue, {8.00, -1.31, -0.88}, 22.0, 0.78, 14.10,
     "Su-57 Felon: retractable port (left) forward nose refueling probe"},
    {"typhoon", ReceptacleKind::ProbeAndDrogue, {6.50, 1.11, -0.78}, 20.0, 0.60, 11.06,
     "Eurofighter Typhoon: retractable starboard forward nose refueling probe"},

    // --- No Aerial Refueling Hardware (14 aircraft) ---
    {"c130j", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 1.85, 40.42,
     "Baseline USAF C-130J tactical airlifter has no standard UARRSI (unlike MC-130J/HC-130J)"},
    {"c172", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.55, 10.97,
     "Cessna 172 general aviation light aircraft: no aerial refueling hardware"},
    {"cf2", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.05, 0.10,
     "Crazyflie 2 micro-quadrotor: no aerial refueling hardware"},
    {"h6k", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 1.35, 32.91,
     "Baseline H-6K bomber has no aerial refueling probe (only H-6N variant adds fixed nose probe)"},
    {"iris", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.18, 0.70,
     "Iris quadrotor UAV: no aerial refueling hardware"},
    {"kc135r", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 1.75, 39.90,
     "Standard KC-135R tanker has no receiver UARRSI receptacle (only rare KC-135R(RT) modification)"},
    {"mig29a", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.62, 11.36,
     "MiG-29A (9.12) baseline Fulcrum has no aerial refueling probe"},
    {"rq4b", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.72, 39.90,
     "RQ-4B Global Hawk HALE UAV: no aerial refueling hardware"},
    {"skua", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.25, 4.00,
     "Skua target/research UAV: no aerial refueling hardware"},
    {"su25", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.60, 14.40,
     "Su-25 Frogfoot attack aircraft: no aerial refueling probe"},
    {"su27s", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.75, 14.98,
     "Baseline Su-27S (Flanker-B) has no aerial refueling probe (unlike Su-27SM/Su-30/Su-33)"},
    {"u2s", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.55, 31.39,
     "Modern U-2S Dragon Lady has no aerial refueling receptacle (abandoned after 1960s U-2E/U-2F)"},
    {"uh1h", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.75, 14.71,
     "UH-1H Huey utility helicopter: no aerial refueling probe"},
    {"uh60", ReceptacleKind::None, {0.0, 0.0, 0.0}, 0.0, 0.85, 16.36,
     "Standard UH-60A/L Black Hawk has no aerial refueling probe (unlike SOAR MH-60M)"},
}};

std::string normalizeAircraftId(std::string_view raw) {
    // Strip optional "jsbsim:" (or "<family>:") prefix.
    const std::size_t colon = raw.rfind(':');
    if (colon != std::string_view::npos) raw = raw.substr(colon + 1);
    std::string out;
    out.reserve(raw.size());
    for (char rawCh : raw) {
        const unsigned char ch = static_cast<unsigned char>(rawCh);
        if (std::isalnum(ch)) out.push_back(static_cast<char>(std::tolower(ch)));
    }
    if (out == "c172x" || out == "c172p" || out == "c172r") return "c172";
    return out;
}

std::mutex& bindingMutex() noexcept {
    static std::mutex m;
    return m;
}

std::unordered_map<const sim::VehicleState*, VehicleRefuelBinding>& bindingMap() {
    static std::unordered_map<const sim::VehicleState*, VehicleRefuelBinding> map;
    return map;
}

bool methodSupported(const RefuelEnvelopeV1& env, RefuelMethodV1 method) noexcept {
    switch (method) {
    case RefuelMethodV1::FlyingBoom:
        return env.maxBoomRateKgS > 0.0 &&
               (env.method == RefuelMethodV1::FlyingBoom || env.method == RefuelMethodV1::BoomAndDrogue);
    case RefuelMethodV1::ProbeAndDrogue:
        return env.maxDrogueRateKgS > 0.0 &&
               (env.method == RefuelMethodV1::ProbeAndDrogue || env.method == RefuelMethodV1::BoomAndDrogue);
    case RefuelMethodV1::BoomAndDrogue:
    case RefuelMethodV1::Count:
        return false;
    }
    return false;
}

double maxRateForMethod(const RefuelEnvelopeV1& env, RefuelMethodV1 method) noexcept {
    if (method == RefuelMethodV1::ProbeAndDrogue) return env.maxDrogueRateKgS;
    return env.maxBoomRateKgS;
}

double moveToward(double cur, double target, double maxDelta) noexcept {
    const double d = target - cur;
    if (std::fabs(d) <= maxDelta) return target;
    return cur + std::copysign(maxDelta, d);
}

void computePivotAndPortDeltaBody(const sim::VehicleState& tanker,
                                  const sim::VehicleState& receiver,
                                  const double tankerPivotOriginM[3],
                                  const double tankerCgOriginM[3],
                                  const double receiverPortOriginM[3],
                                  const double receiverCgOriginM[3],
                                  double deltaBodyOut[3],
                                  double* recOriginInTankerBodyOut = nullptr) noexcept {
    const double pivotFromCg[3] = {
        tankerPivotOriginM[0] - tankerCgOriginM[0],
        tankerPivotOriginM[1] - tankerCgOriginM[1],
        tankerPivotOriginM[2] - tankerCgOriginM[2]};
    double pivotOffEcef[3]{};
    geom::toEcef(tanker, pivotFromCg, pivotOffEcef);
    const double pivotEcef[3] = {
        tanker.positionEcef[0] + pivotOffEcef[0],
        tanker.positionEcef[1] + pivotOffEcef[1],
        tanker.positionEcef[2] + pivotOffEcef[2]};

    const double portFromCg[3] = {
        receiverPortOriginM[0] - receiverCgOriginM[0],
        receiverPortOriginM[1] - receiverCgOriginM[1],
        receiverPortOriginM[2] - receiverCgOriginM[2]};
    double portOffEcef[3]{};
    geom::toEcef(receiver, portFromCg, portOffEcef);
    const double portEcef[3] = {
        receiver.positionEcef[0] + portOffEcef[0],
        receiver.positionEcef[1] + portOffEcef[1],
        receiver.positionEcef[2] + portOffEcef[2]};

    const double deltaEcef[3] = {
        portEcef[0] - pivotEcef[0],
        portEcef[1] - pivotEcef[1],
        portEcef[2] - pivotEcef[2]};
    geom::toBody(tanker, deltaEcef, deltaBodyOut);

    if (recOriginInTankerBodyOut) {
        const double negRecCg[3] = {-receiverCgOriginM[0], -receiverCgOriginM[1], -receiverCgOriginM[2]};
        double recOriginOffEcef[3]{};
        geom::toEcef(receiver, negRecCg, recOriginOffEcef);
        const double recOriginEcef[3] = {
            receiver.positionEcef[0] + recOriginOffEcef[0],
            receiver.positionEcef[1] + recOriginOffEcef[1],
            receiver.positionEcef[2] + recOriginOffEcef[2]};
        const double dOrig[3] = {
            recOriginEcef[0] - pivotEcef[0],
            recOriginEcef[1] - pivotEcef[1],
            recOriginEcef[2] - pivotEcef[2]};
        geom::toBody(tanker, dOrig, recOriginInTankerBodyOut);
    }
}

// Transform a flexible drogue equilibrium vector (-aft, 0, +drop) from gravity/track horizon axes
// into tanker body axes so a flexible hose hangs under Earth gravity and freestream drag rather than
// pivoting rigidly with tanker angle of attack.
void drogueEquilibriumRelPivotBody(const sim::VehicleState& tanker,
                                   const HoseDrogueSolution& cat,
                                   double outBody[3]) noexcept {
    const double phi = std::isfinite(tanker.eulerRad[0]) ? tanker.eulerRad[0] : 0.0;
    const double theta = std::isfinite(tanker.eulerRad[1]) ? tanker.eulerRad[1] : 0.0;
    const double cP = std::cos(theta), sP = std::sin(theta);
    const double cR = std::cos(phi), sR = std::sin(phi);
    const double hx = -cat.aftXM;
    const double hz = cat.dropZM;
    outBody[0] = cP * hx - sP * hz;
    const double zPitch = sP * hx + cP * hz;
    outBody[1] = sR * zPitch;
    outBody[2] = cR * zPitch;
}

void computeBoomTipRelPivot(double totalLenM, double azRad, double elRad, double tipRelOut[3]) noexcept {
    const double cEl = std::cos(elRad);
    tipRelOut[0] = -totalLenM * cEl * std::cos(azRad);
    tipRelOut[1] =  totalLenM * cEl * std::sin(azRad);
    tipRelOut[2] = -totalLenM * std::sin(elRad);
}

class AerialRefuelModel final : public Model {
public:
    explicit AerialRefuelModel(const Card& card)
        : env_(envelopeOf(card)),
          reserveFuelKg_(env_.reserveFuelKg),
          boomStowedLenM_(std::clamp(card.value("boom_stowed_length_m", env_.boomMinLengthM), 4.0, 12.0)),
          boomMaxExtM_(std::max(1.0, env_.boomMaxLengthM - boomStowedLenM_)) {
        activeMethod_ = methodSupported(env_, RefuelMethodV1::FlyingBoom)
                            ? RefuelMethodV1::FlyingBoom
                            : RefuelMethodV1::ProbeAndDrogue;
        commandedRateKgS_ = maxRateForMethod(env_, activeMethod_);
        pivotOriginBodyM_[0] = env_.pivotBodyM[0];
        pivotOriginBodyM_[1] = env_.pivotBodyM[1];
        pivotOriginBodyM_[2] = env_.pivotBodyM[2];
        syncTipFromActuators();
    }

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::Refuel) return Reason::NotSupported;
        if (task.rounds < 0 || task.rounds > 2) return Reason::InvalidParameter;
        const auto action = static_cast<RefuelActionV1>(task.rounds);

        if (action == RefuelActionV1::Stow) {
            if (state_ == RefuelStateV1::Contact) {
                lastBreakaway_ = RefuelBreakawayReasonV1::Commanded;
            }
            disconnect();
            resetRigToStowed();
            if (lastTankerState_) unregisterRefuelRigVisual(lastTankerState_);
            refusalReason_ = RefuelRefusalReason::None;
            compatibleReceiver_ = false;
            selfEnded_ = true;
            finished_ = Reason::GoalReached;
            return Reason::None;
        }

        if (action == RefuelActionV1::Breakaway) {
            disconnect();
            state_ = RefuelStateV1::Breakaway;
            lastBreakaway_ = RefuelBreakawayReasonV1::Commanded;
            breakawayUntil_ = now + env_.breakawayCooldownS;
            selfEnded_ = true;
            finished_ = Reason::GoalReached;
            return Reason::None;
        }

        // Action == Deploy
        if (task.chaff < 0 || task.chaff > 1) return Reason::InvalidParameter;
        const RefuelMethodV1 requestedMethod =
            (task.chaff == 1) ? RefuelMethodV1::ProbeAndDrogue : RefuelMethodV1::FlyingBoom;
        if (!methodSupported(env_, requestedMethod)) return Reason::NotSupported;

        if (std::isfinite(task.rangeScaleM)) {
            if (task.rangeScaleM < 0.0) return Reason::InvalidParameter;
            reserveFuelKg_ = task.rangeScaleM;
        } else {
            reserveFuelKg_ = env_.reserveFuelKg;
        }

        const double maxRate = maxRateForMethod(env_, requestedMethod);
        if (std::isfinite(task.resolutionM)) {
            if (!(task.resolutionM > 0.0)) return Reason::InvalidParameter;
            commandedRateKgS_ = std::min(maxRate, task.resolutionM);
        } else {
            commandedRateKgS_ = maxRate;
        }

        selfEnded_ = false;
        finished_ = Reason::None;
        const bool methodChanged = (requestedMethod != activeMethod_);
        if (methodChanged) {
            disconnect();
            activeMethod_ = requestedMethod;
            state_ = RefuelStateV1::Deploying;
            deployReadyAt_ = now + effectiveDeployDurationS();
            if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
                hosePayoutM_ = 0.0;
                activeHoseLenM_ = 0.0;
                hoseSlackM_ = 0.0;
                bowWaveLatM_ = 0.0;
                bowWaveVertM_ = 0.0;
                whipLatM_ = 0.0;
                whipVertM_ = 0.0;
                whipPhaseRad_ = 0.0;
                hoseWhipActive_ = false;
                hoseInit_ = false;
            } else {
                boomAzRad_ = 0.0;
                boomElRad_ = kBoomStowedElRad;
                boomAzRateRadS_ = 0.0;
                boomElRateRadS_ = 0.0;
                boomExtM_ = 0.0;
                boomExtRateMs_ = 0.0;
                ruddervatorElevRad_ = 0.0;
                ruddervatorRudRad_ = 0.0;
            }
            deployProgressPct_ = 0.0;
            syncTipFromActuators();
            return Reason::None;
        }

        activeMethod_ = requestedMethod;
        if (state_ == RefuelStateV1::Stowed) {
            state_ = RefuelStateV1::Deploying;
            deployReadyAt_ = now + effectiveDeployDurationS();
            deployProgressPct_ = 0.0;
            if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
                hosePayoutM_ = 0.0;
                activeHoseLenM_ = 0.0;
                hoseSlackM_ = 0.0;
                bowWaveLatM_ = 0.0;
                bowWaveVertM_ = 0.0;
                whipLatM_ = 0.0;
                whipVertM_ = 0.0;
                whipPhaseRad_ = 0.0;
                hoseWhipActive_ = false;
                hoseInit_ = false;
            } else {
                boomAzRad_ = 0.0;
                boomElRad_ = kBoomStowedElRad;
                boomAzRateRadS_ = 0.0;
                boomElRateRadS_ = 0.0;
                boomExtM_ = 0.0;
                boomExtRateMs_ = 0.0;
                ruddervatorElevRad_ = 0.0;
                ruddervatorRudRad_ = 0.0;
            }
            if (effectiveDeployDurationS() <= 0.0) {
                state_ = RefuelStateV1::Ready;
                deployProgressPct_ = 100.0;
                if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
                    hosePayoutM_ = env_.drogueHoseLengthM;
                    activeHoseLenM_ = env_.drogueHoseLengthM;
                } else {
                    boomElRad_ = kBoomTrailElRad;
                    boomExtM_ = std::min(kBoomTrailExtM, boomMaxExtM_);
                }
            }
            syncTipFromActuators();
        } else if (state_ == RefuelStateV1::Breakaway && now + 1e-9 >= breakawayUntil_) {
            state_ = RefuelStateV1::Ready;
        }
        return Reason::None;
    }

    void stop(double now) override {
        (void)now;
        if (selfEnded_) {
            selfEnded_ = false;
            return;
        }
        if (state_ == RefuelStateV1::Contact) {
            lastBreakaway_ = RefuelBreakawayReasonV1::Commanded;
        }
        disconnect();
        resetRigToStowed();
        finished_ = Reason::None;
    }

    void idle(double now) override {
        (void)now;
        if (state_ == RefuelStateV1::Contact) {
            lastBreakaway_ = RefuelBreakawayReasonV1::PayloadStopped;
        }
        disconnect();
        resetRigToStowed();
        selfEnded_ = false;
        finished_ = Reason::None;
    }

    ~AerialRefuelModel() override {
        if (lastTankerState_) {
            unregisterRefuelCouplingByTanker(lastTankerState_);
            unregisterRefuelRigVisual(lastTankerState_);
            lastTankerState_ = nullptr;
        }
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        if (state_ == RefuelStateV1::Stowed) return 0.0;
        if (state_ == RefuelStateV1::Deploying) return deployProgressPct_;
        if (state_ == RefuelStateV1::Ready || state_ == RefuelStateV1::Contact) return 100.0;
        return kNan;
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        (void)rng;
        demand_ = {};
        if (lastTankerState_ && lastTankerState_ != &own) {
            unregisterRefuelCouplingByTanker(lastTankerState_);
            unregisterRefuelRigVisual(lastTankerState_);
        }
        lastTankerState_ = &own;
        unregisterRefuelCouplingByTanker(&own);
        hoseTensionN_ = 0.0;
        double dt = 0.0;
        if (std::isfinite(lastStepTimeS_) && now >= lastStepTimeS_) {
            dt = std::clamp(now - lastStepTimeS_, 0.0, 0.5);
        }
        lastStepTimeS_ = now;
        const auto& envState = scene.environment();
        seaLevelTempK_ = (std::isfinite(envState.temperatureSeaLevelK) && envState.temperatureSeaLevelK > 180.0 &&
                          envState.temperatureSeaLevelK < 340.0)
                             ? envState.temperatureSeaLevelK
                             : 288.15;
        seaLevelPressurePa_ = (std::isfinite(envState.pressureSeaLevelPa) && envState.pressureSeaLevelPa > 50000.0 &&
                               envState.pressureSeaLevelPa < 120000.0)
                                  ? envState.pressureSeaLevelPa
                                  : 101325.0;

        // Resolve live tanker identity, CG-from-origin offset, and ambient turbulence intensity.
        VehicleRefuelBinding tankerBind{};
        const bool haveTankerBind = lookupVehicleRefuelBinding(&own, tankerBind);
        double turb01 = 0.0;
        if (haveTankerBind) {
            turb01 = std::clamp(tankerBind.turbulence01, 0.0, 1.0);
            tankerPivotFromOriginBodyM(tankerBind.aircraftId, env_, pivotOriginBodyM_);
            // On a real Boeing KC-46A Pegasus, the Centerline Drogue System (CDS) HDU exits
            // from the ventral aft fuselage forward of the stowed flying boom (x = -16.8 m,
            // tucked flush into kc46a.glb ventral belly z_belly = +0.85 m -> z = +0.78 m),
            // while FlyingBoom uses x = -19.5 m, z = +0.18 m (z_belly = +0.24 m).
            if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue &&
                normalizeAircraftId(tankerBind.aircraftId) == "kc46a") {
                pivotOriginBodyM_[0] = -16.8;
                pivotOriginBodyM_[1] = 0.0;
                pivotOriginBodyM_[2] = 0.78;
            }
            tankerCgOriginM_[0] = tankerBind.cgFromOriginBodyM[0];
            tankerCgOriginM_[1] = tankerBind.cgFromOriginBodyM[1];
            tankerCgOriginM_[2] = tankerBind.cgFromOriginBodyM[2];
        } else {
            pivotOriginBodyM_[0] = env_.pivotBodyM[0];
            pivotOriginBodyM_[1] = env_.pivotBodyM[1];
            pivotOriginBodyM_[2] = env_.pivotBodyM[2];
            tankerCgOriginM_[0] = tankerCgOriginM_[1] = tankerCgOriginM_[2] = 0.0;
        }

        if (own.crashed || own.diverged) {
            if (state_ == RefuelStateV1::Contact) lastBreakaway_ = RefuelBreakawayReasonV1::PayloadStopped;
            disconnect();
            resetRigToStowed();
            unregisterRefuelRigVisual(&own);
            return;
        }

        const double tankerTas = (std::isfinite(own.airspeedTrueMs) && own.airspeedTrueMs > 20.0)
                                     ? own.airspeedTrueMs
                                     : std::max(geom::norm3(own.velocityBodyMs), 80.0);
        const double tankerAltM = std::isfinite(own.altitudeMslM) ? own.altitudeMslM : 0.0;

        // Advance Deploying / Breakaway mechanical actuator motion.
        if (state_ == RefuelStateV1::Deploying) {
            if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
                hosePayoutM_ = moveToward(hosePayoutM_, env_.drogueHoseLengthM, kHoseReelRateMs * dt);
                activeHoseLenM_ = std::max(hosePayoutM_, 0.5);
                const double pctLen = (env_.drogueHoseLengthM > 1e-3)
                                          ? (100.0 * hosePayoutM_ / env_.drogueHoseLengthM)
                                          : 100.0;
                const double dur = effectiveDeployDurationS();
                const double pctTime = (dur > 1e-3) ? (100.0 * (1.0 - std::max(0.0, deployReadyAt_ - now) / dur)) : 100.0;
                deployProgressPct_ = std::clamp(std::min(pctLen, pctTime), 0.0, 100.0);
                double tankerDragBody[3] = {0.0, 0.0, 0.0};
                double zeroBow[3] = {0.0, 0.0, 0.0};
                stepFlexibleHoseMultibody(now, dt, own, tankerAltM, tankerTas, turb01,
                                          nullptr, zeroBow, false, nullptr, tankerDragBody);
                publishTankerAeroDragOnly(&own, own, tankerDragBody);
                if (hosePayoutM_ >= env_.drogueHoseLengthM - 0.05 && now + 1e-9 >= deployReadyAt_) {
                    hosePayoutM_ = env_.drogueHoseLengthM;
                    activeHoseLenM_ = env_.drogueHoseLengthM;
                    state_ = RefuelStateV1::Ready;
                    deployProgressPct_ = 100.0;
                }
            } else {
                const double targetExt = std::min(kBoomTrailExtM, boomMaxExtM_);
                stepBoomRuddervator(now, dt, 0.0, kBoomTrailElRad, targetExt, tankerAltM, tankerTas, turb01, false);
                const double dur = effectiveDeployDurationS();
                const double pctTime = (dur > 1e-3) ? (100.0 * (1.0 - std::max(0.0, deployReadyAt_ - now) / dur)) : 100.0;
                const double angleFrac = std::clamp(
                    (boomElRad_ - kBoomStowedElRad) / std::min(-1e-3, kBoomTrailElRad - kBoomStowedElRad), 0.0, 1.0);
                deployProgressPct_ = std::clamp(std::min(pctTime, 100.0 * angleFrac), 0.0, 100.0);
                syncTipFromActuators();
                updatePdlBands();
                if (now + 1e-9 >= deployReadyAt_ && std::fabs(boomElRad_ - kBoomTrailElRad) <= 3.0 * kDegToRad) {
                    state_ = RefuelStateV1::Ready;
                    deployProgressPct_ = 100.0;
                }
            }
        } else if (state_ == RefuelStateV1::Breakaway) {
            if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
                hoseSlackM_ = 0.0;
                activeHoseLenM_ = moveToward(activeHoseLenM_, env_.drogueHoseLengthM, kHoseReelRateMs * dt);
                hosePayoutM_ = env_.drogueHoseLengthM;
                double tankerDragBody[3] = {0.0, 0.0, 0.0};
                double zeroBow[3] = {0.0, 0.0, 0.0};
                stepFlexibleHoseMultibody(now, dt, own, tankerAltM, tankerTas, turb01,
                                          nullptr, zeroBow, false, nullptr, tankerDragBody);
                publishTankerAeroDragOnly(&own, own, tankerDragBody);
            } else {
                stepBoomRuddervator(now, dt, 0.0, kBoomBreakawayElRad, 0.0, tankerAltM, tankerTas, turb01, false);
                syncTipFromActuators();
                updatePdlBands();
            }
            if (now + 1e-9 >= breakawayUntil_) {
                state_ = RefuelStateV1::Ready;
            }
        }

        if (state_ != RefuelStateV1::Ready && state_ != RefuelStateV1::Contact) {
            lastEval_ = {};
            tipErrM_ = kNan;
            actualRateKgS_ = 0.0;
            refusalReason_ = RefuelRefusalReason::None;
            compatibleReceiver_ = false;
            publishRigVisual(own, now);
            return;
        }

        std::uint32_t ids[256];
        const sim::VehicleState* states[256];
        const std::size_t n = scene.targets(ids, states, 256);

        if (activeMethod_ == RefuelMethodV1::FlyingBoom) {
            stepFlyingBoom(now, dt, own, tankerAltM, tankerTas, turb01, scene, ids, states, n);
        } else {
            stepProbeAndDrogue(now, dt, own, tankerAltM, tankerTas, turb01, scene, ids, states, n);
        }
        publishRigVisual(own, now);
    }

    bool refuelTransferDemand(RefuelTransferDemand& out) const override {
        if (!demand_.active || state_ != RefuelStateV1::Contact) return false;
        out = demand_;
        return true;
    }

    void recordRefuelTransfer(const RefuelTransferOutcome& outcome, double now) override {
        if (std::isfinite(outcome.tankerFuelRemainingKg)) {
            tankerFuelKg_ = outcome.tankerFuelRemainingKg;
        }
        if (outcome.transferredKg > 0.0 && std::isfinite(outcome.transferredKg)) {
            totalTransferredKg_ += outcome.transferredKg;
            actualRateKgS_ = (outcome.dtS > 0.0) ? (outcome.transferredKg / outcome.dtS) : 0.0;
        } else {
            actualRateKgS_ = 0.0;
        }
        if (outcome.tankerReserveHit) {
            triggerBreakaway(RefuelBreakawayReasonV1::TankerReserveReached, now);
        } else if (outcome.receiverFull) {
            triggerBreakaway(RefuelBreakawayReasonV1::ReceiverFull, now);
        }
    }

    void report(std::vector<PayloadValue>& out) const override {
        // Strictly Agent-safe telemetry: zero referee entity IDs or external truth.
        out.push_back({"state", static_cast<double>(state_), "enum"});
        out.push_back({"method", static_cast<double>(activeMethod_), "enum"});
        out.push_back({"receiver_in_box", lastEval_.inContactBox ? 1.0 : 0.0, "1"});
        out.push_back({"commanded_rate_kg_s", commandedRateKgS_, "kg/s"});
        out.push_back({"actual_transfer_rate_kg_s", actualRateKgS_, "kg/s"});
        out.push_back({"total_transferred_kg", totalTransferredKg_, "kg"});
        // Always report the ACTUAL physical actuator length / azimuth / elevation (never fake receiver teleport!).
        out.push_back({"boom_length_m", physicalLengthM_, "m"});
        out.push_back({"boom_az_rad", physicalAzRad_, "rad"});
        out.push_back({"boom_el_rad", physicalElRad_, "rad"});
        out.push_back({"relative_speed_ms", lastEval_.relativeSpeedMs, "m/s"});
        out.push_back({"reserve_fuel_kg", reserveFuelKg_, "kg"});
        out.push_back({"tanker_fuel_kg", tankerFuelKg_, "kg"});
        out.push_back({"last_breakaway", static_cast<double>(lastBreakaway_), "enum"});

        // Additive honest mechanical, multi-segment catenary, hose-whip, ruddervator, PDL & collision telemetry:
        out.push_back({"refusal_reason", static_cast<double>(refusalReason_), "enum"});
        out.push_back({"compatible_receiver", compatibleReceiver_ ? 1.0 : 0.0, "1"});
        out.push_back({"boom_ext_m", boomExtM_, "m"});
        out.push_back({"boom_max_length_m", boomStowedLenM_ + boomMaxExtM_, "m"});
        out.push_back({"drogue_hose_length_m", env_.drogueHoseLengthM, "m"});
        out.push_back({"boom_tip_err_m", tipErrM_, "m"});
        out.push_back({"boom_pivot_x_m", pivotOriginBodyM_[0], "m"});
        out.push_back({"boom_pivot_y_m", pivotOriginBodyM_[1], "m"});
        out.push_back({"boom_pivot_z_m", pivotOriginBodyM_[2], "m"});
        out.push_back({"boom_tip_x_m", tipOriginBodyM_[0], "m"});
        out.push_back({"boom_tip_y_m", tipOriginBodyM_[1], "m"});
        out.push_back({"boom_tip_z_m", tipOriginBodyM_[2], "m"});
        out.push_back({"tanker_cg_x_m", tankerCgOriginM_[0], "m"});
        out.push_back({"tanker_cg_y_m", tankerCgOriginM_[1], "m"});
        out.push_back({"tanker_cg_z_m", tankerCgOriginM_[2], "m"});
        out.push_back({"hose_payout_m", hosePayoutM_, "m"});
        out.push_back({"active_hose_len_m", activeHoseLenM_, "m"});
        out.push_back({"hose_sag_m", hoseSagM_, "m"});
        out.push_back({"hose_slack_m", hoseSlackM_, "m"});
        out.push_back({"hose_tension_n", hoseTensionN_, "N"});
        out.push_back({"bow_wave_lat_m", bowWaveLatM_, "m"});
        out.push_back({"bow_wave_vert_m", bowWaveVertM_, "m"});
        out.push_back({"hose_mode1_vert_m", hoseMode1VertM_, "m"});
        out.push_back({"hose_mode1_lat_m", hoseMode1LatM_, "m"});
        out.push_back({"hose_mode2_vert_m", hoseMode2VertM_, "m"});
        out.push_back({"hose_mode2_lat_m", hoseMode2LatM_, "m"});
        out.push_back({"hose_whip_active", hoseWhipActive_ ? 1.0 : 0.0, "1"});
        out.push_back({"basket_pitch_rad", basketPitchRad_, "rad"});
        out.push_back({"basket_yaw_rad", basketYawRad_, "rad"});
        out.push_back({"ruddervator_elev_rad", ruddervatorElevRad_, "rad"});
        out.push_back({"ruddervator_rud_rad", ruddervatorRudRad_, "rad"});
        out.push_back({"pdl_up_down", static_cast<double>(pdlUpDown_), "band"});
        out.push_back({"pdl_fwd_aft", static_cast<double>(pdlFwdAft_), "band"});
        out.push_back({"rim_strike_count", static_cast<double>(rimStrikeCount_), "count"});
        out.push_back({"boom_strike_count", static_cast<double>(boomStrikeCount_), "count"});
        const bool impactRecent = std::isfinite(lastStepTimeS_) &&
                                  ((lastStepTimeS_ - lastRimStrikeS_ < 3.5) || (lastStepTimeS_ - lastBoomStrikeS_ < 3.5));
        out.push_back({"impact_warning", impactRecent ? 1.0 : 0.0, "1"});
    }

private:
    void resetRigToStowed() noexcept {
        state_ = RefuelStateV1::Stowed;
        boomAzRad_ = 0.0;
        boomElRad_ = kBoomStowedElRad;
        boomAzRateRadS_ = 0.0;
        boomElRateRadS_ = 0.0;
        boomExtM_ = 0.0;
        boomExtRateMs_ = 0.0;
        boomAzInt_ = 0.0;
        boomElInt_ = 0.0;
        boomExtInt_ = 0.0;
        lastTrackId_ = 0;
        ruddervatorElevRad_ = 0.0;
        ruddervatorRudRad_ = 0.0;
        pdlUpDown_ = 0;
        pdlFwdAft_ = 0;
        hosePayoutM_ = 0.0;
        activeHoseLenM_ = 0.0;
        hoseSagM_ = 0.0;
        hoseSlackM_ = 0.0;
        hoseTensionN_ = 0.0;
        bowWaveLatM_ = 0.0;
        bowWaveVertM_ = 0.0;
        hoseMode1VertM_ = 0.0;
        hoseMode1LatM_ = 0.0;
        hoseMode2VertM_ = 0.0;
        hoseMode2LatM_ = 0.0;
        whipLatM_ = 0.0;
        whipVertM_ = 0.0;
        whipPhaseRad_ = 0.0;
        hoseWhipActive_ = false;
        basketPitchRad_ = 0.0;
        basketYawRad_ = 0.0;
        hoseInit_ = false;
        for (int i = 0; i < kHoseNodes; ++i) {
            nodePos_[i][0] = nodePos_[i][1] = nodePos_[i][2] = 0.0;
            nodeVel_[i][0] = nodeVel_[i][1] = nodeVel_[i][2] = 0.0;
        }
        deployProgressPct_ = 0.0;
        syncTipFromActuators();
    }

    void publishRigVisual(const sim::VehicleState& own, double now) const {
        if (state_ == RefuelStateV1::Stowed) {
            unregisterRefuelRigVisual(&own);
            return;
        }
        const double pivRelCg[3] = {
            pivotOriginBodyM_[0] - tankerCgOriginM_[0],
            pivotOriginBodyM_[1] - tankerCgOriginM_[1],
            pivotOriginBodyM_[2] - tankerCgOriginM_[2]};
        const double tipRelCg[3] = {
            tipOriginBodyM_[0] - tankerCgOriginM_[0],
            tipOriginBodyM_[1] - tankerCgOriginM_[1],
            tipOriginBodyM_[2] - tankerCgOriginM_[2]};
        double pivOff[3]{}, tipOff[3]{};
        geom::toEcef(own, pivRelCg, pivOff);
        geom::toEcef(own, tipRelCg, tipOff);

        RefuelRigVisualSnapshot snap{};
        snap.active = true;
        snap.method = activeMethod_;
        snap.state = state_;
        for (int k = 0; k < 3; ++k) {
            snap.pivotEcef[k] = own.positionEcef[k] + pivOff[k];
            snap.tipEcef[k] = own.positionEcef[k] + tipOff[k];
        }
        snap.tankerHeadingRad = std::isfinite(own.eulerRad[2]) ? own.eulerRad[2] : 0.0;
        snap.pdlUpDown = pdlUpDown_;
        snap.pdlFwdAft = pdlFwdAft_;
        snap.whipActive = hoseWhipActive_ || (now - lastRimStrikeS_ < 2.5);
        registerRefuelRigVisual(&own, snap);
    }

    void publishTankerAeroDragOnly(const sim::VehicleState* tankerPtr,
                                   const sim::VehicleState& own,
                                   const double tankerDragBodyN[3]) const {
        RefuelCouplingForce cf{};
        cf.active = true;
        cf.receiverState = nullptr; // Tanker-only drag (no coupled receiver)
        geom::toEcef(own, tankerDragBodyN, cf.tankerDragForceEcefN);
        cf.tankerArmBodyM[0] = pivotOriginBodyM_[0] - tankerCgOriginM_[0];
        cf.tankerArmBodyM[1] = pivotOriginBodyM_[1] - tankerCgOriginM_[1];
        cf.tankerArmBodyM[2] = pivotOriginBodyM_[2] - tankerCgOriginM_[2];
        cf.tensionN = hoseTensionN_;
        registerRefuelCouplingForce(tankerPtr, cf);
    }

    void updatePdlBands() noexcept {
        // Authentic KC-135R / KC-46A 5-band discrete Pilot Director Lights (PDL):
        //   Elevation centered at -30 deg (+-3.5 deg green, +-8.5 deg amber, outer red)
        //   Extension centered at mid-stroke (+-1.05 m green, +-2.05 m amber, outer red)
        const double elDeg = boomElRad_ / kDegToRad;
        const double elErr = elDeg - (-30.0); // positive = receiver too high -> command DN (+1/+2)
        if (elErr > 8.5) pdlUpDown_ = 2;
        else if (elErr > 3.5) pdlUpDown_ = 1;
        else if (elErr < -8.5) pdlUpDown_ = -2;
        else if (elErr < -3.5) pdlUpDown_ = -1;
        else pdlUpDown_ = 0;

        const double midExt = 0.50 * boomMaxExtM_;
        const double extErr = boomExtM_ - midExt; // positive = extended too far aft -> command FWD (+1/+2)
        if (extErr > 2.05) pdlFwdAft_ = 2;
        else if (extErr > 1.05) pdlFwdAft_ = 1;
        else if (extErr < -2.05) pdlFwdAft_ = -2;
        else if (extErr < -1.05) pdlFwdAft_ = -1;
        else pdlFwdAft_ = 0;
    }

    /// 2nd-order aerodynamic flying boom ruddervator flight dynamics + 1st-order hydraulic telescoping tube.
    /// Includes smooth target rate feedforward & bounded gust-trim integration (strictly within real +-22 deg
    /// V-ruddervator deflection, 0.08 s flap lag, 12 deg/s slew cap & 1.2 m/s telescoping hydraulic rate cap)
    /// so the physical nozzle flies continuously all the way into the 6.5 cm UARRSI socket bore with ZERO snap!
    void stepBoomRuddervator(double now, double dt, double cmdAz, double cmdEl, double cmdExt,
                             double tankerAltM, double tankerTas, double turb01, bool coupled,
                             double cmdAzRate = 0.0, double cmdElRate = 0.0, double cmdExtRate = 0.0,
                             bool fineAlign = false) noexcept {
        if (!(dt > 0.0)) return;
        const double rho = refuelAirDensityKgM3(tankerAltM, seaLevelTempK_, seaLevelPressurePa_);
        const double qInf = 0.5 * rho * tankerTas * tankerTas;
        const double qScale = std::clamp(qInf / 11500.0, 0.35, 1.85);
        const double wn = (coupled ? 4.8 : (fineAlign ? 5.2 : 3.8)) * std::sqrt(qScale);
        const double zeta = (coupled || fineAlign) ? 0.72 : 0.78;
        const double maxSlew = coupled ? (1.35 * kBoomMaxSlewRadS) : kBoomMaxSlewRadS;
        const double maxExtRate = coupled ? (1.45 * kBoomMaxExtRateMs) : kBoomMaxExtRateMs;
        const double ffAz = std::clamp(cmdAzRate, -maxSlew * 0.85, maxSlew * 0.85);
        const double ffEl = std::clamp(cmdElRate, -maxSlew * 0.85, maxSlew * 0.85);
        const double ffExt = std::clamp(cmdExtRate, -maxExtRate * 0.85, maxExtRate * 0.85);

        // Multi-frequency aerodynamic wake buffeting torque on outer boom barrel (scaled by turbulence)
        const double gustAmp = (0.012 + 0.095 * turb01) * qScale;
        const double gustAz = gustAmp * (0.60 * std::sin(now * 2.13 + 0.7) + 0.40 * std::cos(now * 4.71 + 1.9));
        const double gustEl = gustAmp * (0.55 * std::cos(now * 1.87 + 2.3) + 0.45 * std::sin(now * 4.19 + 0.4));

        const int nSub = std::max(2, static_cast<int>(std::ceil(dt / 0.005)));
        const double h = dt / static_cast<double>(nSub);
        constexpr double kDefl = 2.4;
        for (int s = 0; s < nSub; ++s) {
            const double azErr = cmdAz - boomAzRad_;
            const double elErr = cmdEl - boomElRad_;
            const double extErr = std::clamp(cmdExt, 0.0, boomMaxExtM_) - boomExtM_;
            if (fineAlign && std::fabs(azErr) < 0.08 && std::fabs(elErr) < 0.08) {
                boomAzInt_ = std::clamp(boomAzInt_ + azErr * h * 1.8, -0.045, 0.045);
                boomElInt_ = std::clamp(boomElInt_ + elErr * h * 1.8, -0.045, 0.045);
                boomExtInt_ = std::clamp(boomExtInt_ + extErr * h * 1.6, -0.35, 0.35);
            } else {
                const double decay = std::max(0.0, 1.0 - 2.5 * h);
                boomAzInt_ *= decay;
                boomElInt_ *= decay;
                boomExtInt_ *= decay;
            }

            // Boomer commands V-ruddervator surfaces with rate feedforward & gust-trim (clamped +-22 deg)
            const double invWn = 1.0 / std::max(wn, 1.0);
            const double rudDes = std::clamp(
                kDefl * (azErr + boomAzInt_) + (kDefl * 0.36 * invWn) * (ffAz - boomAzRateRadS_) +
                    (kDefl * 2.0 * zeta * invWn) * ffAz,
                -kBoomMaxRuddervatorRad, kBoomMaxRuddervatorRad);
            const double elevDes = std::clamp(
                kDefl * (elErr + boomElInt_) + (kDefl * 0.36 * invWn) * (ffEl - boomElRateRadS_) +
                    (kDefl * 2.0 * zeta * invWn) * ffEl,
                -kBoomMaxRuddervatorRad, kBoomMaxRuddervatorRad);
            // 1st-order ruddervator actuator lag (tau = 0.08 s)
            const double actAlpha = std::min(1.0, h / 0.08);
            ruddervatorRudRad_ += actAlpha * (rudDes - ruddervatorRudRad_);
            ruddervatorElevRad_ += actAlpha * (elevDes - ruddervatorElevRad_);

            // Aerodynamic moment from ruddervator deflection + pitch/yaw aero damping + gust buffeting
            const double azAcc = (wn * wn / kDefl) * ruddervatorRudRad_ - 2.0 * zeta * wn * boomAzRateRadS_ + gustAz;
            const double elAcc = (wn * wn / kDefl) * ruddervatorElevRad_ - 2.0 * zeta * wn * boomElRateRadS_ + gustEl;

            boomAzRateRadS_ = std::clamp(boomAzRateRadS_ + azAcc * h, -maxSlew, maxSlew);
            boomElRateRadS_ = std::clamp(boomElRateRadS_ + elAcc * h, -maxSlew, maxSlew);
            boomAzRad_ += boomAzRateRadS_ * h;
            boomElRad_ += boomElRateRadS_ * h;

            if (boomAzRad_ < -env_.boomAzLimitRad) { boomAzRad_ = -env_.boomAzLimitRad; boomAzRateRadS_ = std::max(0.0, boomAzRateRadS_); }
            if (boomAzRad_ > env_.boomAzLimitRad)  { boomAzRad_ =  env_.boomAzLimitRad; boomAzRateRadS_ = std::min(0.0, boomAzRateRadS_); }
            const double elMin = (state_ == RefuelStateV1::Stowed) ? kBoomStowedElRad : env_.boomElMinRad;
            const double elMax = (state_ == RefuelStateV1::Deploying || state_ == RefuelStateV1::Breakaway) ? kBoomStowedElRad : env_.boomElMaxRad;
            if (boomElRad_ < elMin) { boomElRad_ = elMin; boomElRateRadS_ = std::max(0.0, boomElRateRadS_); }
            if (boomElRad_ > elMax) { boomElRad_ = elMax; boomElRateRadS_ = std::min(0.0, boomElRateRadS_); }

            // 1st-order hydraulic telescoping inner-tube servo with velocity feedforward
            const double extRateCmd = std::clamp(ffExt + (extErr + boomExtInt_) / (fineAlign ? 0.14 : 0.18), -maxExtRate, maxExtRate);
            boomExtRateMs_ += std::min(1.0, h / 0.085) * (extRateCmd - boomExtRateMs_);
            boomExtM_ = std::clamp(boomExtM_ + boomExtRateMs_ * h, 0.0, boomMaxExtM_);
        }
    }
    double effectiveDeployDurationS() const noexcept {
        if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
            return std::max(env_.deployTimeS, env_.drogueHoseLengthM / kHoseReelRateMs);
        }
        return env_.deployTimeS;
    }

    void disconnect() noexcept {
        connectedReceiver_ = 0;
        lastTrackId_ = 0;
        demand_ = {};
        actualRateKgS_ = 0.0;
        hoseSlackM_ = 0.0;
        hoseTensionN_ = 0.0;
        if (lastTankerState_) unregisterRefuelCouplingByTanker(lastTankerState_);
    }

    /// Ro & Kamman (JGCD 2010) 10-segment (11-node) lumped-mass flexible hose-and-paradrogue solver:
    ///   - Node 0 fixed at HDU reel pivot (0, 0, 0) in tanker body frame;
    ///   - Nodes 1..9 = wet fuel-filled flexible rubber hose lumped masses (11.5 kg/m);
    ///   - Node 10 = 18 kg NATO MA-2 shuttlecock paradrogue basket + half-segment mass;
    ///   - Unilateral axial tension (T >= 0, zero compression -> genuine slack loops & hose-whip waves!);
    ///   - Pressurized rubber flexural bending stiffness (EI = 48 N*m^2) + structural damping;
    ///   - Per-segment normal & tangential crossflow aerodynamic drag + paradrogue drag with
    ///     NASA Dryden 22% aerodynamic drag relief during Contact;
    ///   - Exact Earth gravity rotated into tanker body frame + multi-frequency wake/turbulence gusts;
    ///   - 3-D Rankine half-body bow-wave aerodynamic wash acting on aft hose nodes & basket;
    ///   - Active HDU constant-tension take-up reel motor (0.95 m/s take-up, 1.35 m/s pay-out) whose
    ///     rate lag naturally generates hose-whip waves if receiver pushes in too aggressively!
    void stepFlexibleHoseMultibody(double now, double dt, const sim::VehicleState& own,
                                   double tankerAltM, double tankerTas, double turb01,
                                   const double* probeRelPivot,
                                   const double bowVelAftBodyMs[3],
                                   bool coupledContact,
                                   double* outReceiverForceTankerBody,
                                   double* outTankerDragBody,
                                   const double* approachProbeVelBody = nullptr) noexcept {
        const double Lnom = std::max(activeHoseLenM_, 1.0);
        const HoseDrogueSolution cat = solveHoseCatenary(Lnom, tankerAltM, tankerTas, seaLevelTempK_, seaLevelPressurePa_);
        double eqTip[3]{};
        drogueEquilibriumRelPivotBody(own, cat, eqTip);

        if (!hoseInit_) {
            for (int i = 0; i < kHoseNodes; ++i) {
                const double u = static_cast<double>(i) / static_cast<double>(kHoseSegments);
                const double sag = cat.catenarySagM * std::sin(geom::kPi * u);
                nodePos_[i][0] = eqTip[0] * u;
                nodePos_[i][1] = eqTip[1] * u;
                nodePos_[i][2] = eqTip[2] * u + sag;
                nodeVel_[i][0] = nodeVel_[i][1] = nodeVel_[i][2] = 0.0;
            }
            hoseInit_ = true;
        }
        nodePos_[0][0] = nodePos_[0][1] = nodePos_[0][2] = 0.0;
        nodeVel_[0][0] = nodeVel_[0][1] = nodeVel_[0][2] = 0.0;

        // Exact gravity vector in tanker body axes (roll phi, pitch theta)
        const double phi = std::isfinite(own.eulerRad[0]) ? own.eulerRad[0] : 0.0;
        const double theta = std::isfinite(own.eulerRad[1]) ? own.eulerRad[1] : 0.0;
        const double cP = std::cos(theta), sP = std::sin(theta);
        const double cR = std::cos(phi), sR = std::sin(phi);
        const double gBody[3] = {
            -kGravityMs2 * sP,
             kGravityMs2 * cP * sR,
             kGravityMs2 * cP * cR};

        // Freestream relative air velocity in tanker body frame (air flows aft along -x)
        const double vxFree = (std::isfinite(own.velocityBodyMs[0]) && own.velocityBodyMs[0] > 30.0)
                                  ? -own.velocityBodyMs[0]
                                  : -tankerTas;
        const double vyFree = std::isfinite(own.velocityBodyMs[1]) ? -own.velocityBodyMs[1] : 0.0;
        const double vzFree = std::isfinite(own.velocityBodyMs[2]) ? -own.velocityBodyMs[2] : 0.0;

        const double rho = refuelAirDensityKgM3(tankerAltM, seaLevelTempK_, seaLevelPressurePa_);
        const double qFree = 0.5 * rho * tankerTas * tankerTas;

        // Wet 3-inch flexible fuel hose & 32-in MA-2 paradrogue physical parameters (Ro & Kamman 2010 / NASA Dryden)
        constexpr double kHoseMassPerM = 11.5;      // kg/m wet pressurized hose
        constexpr double kBasketMassKg = 18.0;      // kg MA-2 paradrogue basket & coupler
        constexpr double kHoseDiamM = 0.08;         // m outer braided diameter
        constexpr double kCdNormal = 1.15;          // Hoerner cylinder crossflow drag
        constexpr double kCdTang = 0.030;           // braided skin friction drag
        constexpr double kSegAxialK = 24000.0;      // N/m unilateral braided-hose segment stiffness (CFL-safe at 2.8 ms!)
        constexpr double kSegAxialC = 320.0;        // N*s/m axial damping
        constexpr double kBendK = 52.0;             // N/m pressurized hose flexural bending restoring stiffness
        constexpr double kBendC = 14.0;             // N*s/m bending damping

        // NASA Dryden flight-test paradrogue drag area (200-450 lbf free-trail, 22% drag relief in Contact!)
        const double drogueCdS = coupledContact ? (0.24 * 0.78) : 0.24;

        const double hStep = (dt > 0.0) ? dt : 0.0;
        const int nSub = (hStep > 0.0) ? std::max(4, static_cast<int>(std::ceil(hStep / 0.0028))) : 1;
        const double subDt = hStep / static_cast<double>(nSub);

        double fRecSum[3] = {0.0, 0.0, 0.0};
        double fTankerSum[3] = {0.0, 0.0, 0.0};
        double peakReboundTensionN = 0.0;
        double lastReelTensionN = cat.tensionN;

        // Ambient turbulence + tanker wake unsteady buffeting velocity scale on hose nodes (m/s)
        const double gustScaleMs = 0.35 + 4.8 * turb01;

        for (int sub = 0; sub < nSub; ++sub) {
            const double tSub = now - hStep + (sub + 1) * subDt;
            const double segLen = std::max(activeHoseLenM_, 1.0) / static_cast<double>(kHoseSegments);
            const double segMass = std::max(kHoseMassPerM * segLen, 1.5);

            double fNode[kHoseNodes][3]{};

            // 1. Gravity + distributed segment/drogue aerodynamic drag + unsteady gusts + forebody bow-wave
            for (int i = 1; i < kHoseNodes; ++i) {
                const double u = static_cast<double>(i) / static_cast<double>(kHoseSegments);
                const double m_i = (i == kHoseSegments) ? (kBasketMassKg + 0.5 * segMass) : segMass;
                fNode[i][0] += m_i * gBody[0];
                fNode[i][1] += m_i * gBody[1];
                fNode[i][2] += m_i * gBody[2];

                // Unsteady correlated wake/atmosphere gust advected downstream at tankerTas (Taylor frozen turbulence)
                const double phaseAdv = tSub - (-nodePos_[i][0]) / std::max(tankerTas, 80.0);
                const double gLat = gustScaleMs * (0.55 * std::sin(phaseAdv * 2.41 + 1.1 * u) +
                                                   0.30 * std::cos(phaseAdv * 5.17 - 2.3 * u) +
                                                   0.15 * std::sin(phaseAdv * 9.31 + 0.7));
                const double gVert = gustScaleMs * (0.50 * std::cos(phaseAdv * 2.09 + 1.7 * u) +
                                                    0.32 * std::sin(phaseAdv * 4.63 - 1.9 * u) +
                                                    0.18 * std::cos(phaseAdv * 8.47 + 2.1));
                // Tanker near-tail downwash on hose (~1.2 m/s downward +z near belly)
                const double wakeDownMs = 1.15 * (1.0 - 0.35 * u);

                // Forebody Rankine bow-wave airmass wash acts progressively on aft hose nodes (i >= 7) & basket
                const double bowWeight = (i >= 7) ? std::pow((i - 6) / 4.0, 1.8) : 0.0;
                const double vRel[3] = {
                    vxFree + bowWeight * bowVelAftBodyMs[0] - nodeVel_[i][0],
                    vyFree + gLat + bowWeight * bowVelAftBodyMs[1] - nodeVel_[i][1],
                    vzFree + wakeDownMs + gVert + bowWeight * bowVelAftBodyMs[2] - nodeVel_[i][2]};

                // Segment tangent vector from node i-1 to i
                const double dx = nodePos_[i][0] - nodePos_[i - 1][0];
                const double dy = nodePos_[i][1] - nodePos_[i - 1][1];
                const double dz = nodePos_[i][2] - nodePos_[i - 1][2];
                const double dLen = std::sqrt(dx * dx + dy * dy + dz * dz);
                const double invL = (dLen > 1e-4) ? (1.0 / dLen) : 1.0;
                const double tx = dx * invL, ty = dy * invL, tz = dz * invL;

                const double vDotT = vRel[0] * tx + vRel[1] * ty + vRel[2] * tz;
                const double vn[3] = {vRel[0] - vDotT * tx, vRel[1] - vDotT * ty, vRel[2] - vDotT * tz};
                const double vnMag = geom::norm3(vn);

                // Normal crossflow pressure drag + tangential skin friction drag on hose segment
                const double areaN = kHoseDiamM * segLen;
                const double areaT = geom::kPi * kHoseDiamM * segLen;
                const double cN = 0.5 * rho * kCdNormal * areaN * vnMag;
                const double cT = 0.5 * rho * kCdTang * areaT * std::fabs(vDotT);
                fNode[i][0] += cN * vn[0] + cT * vDotT * tx;
                fNode[i][1] += cN * vn[1] + cT * vDotT * ty;
                fNode[i][2] += cN * vn[2] + cT * vDotT * tz;

                if (i == kHoseSegments) {
                    // MA-2 32-in paradrogue aerodynamic drag (axial + canopy transverse restoring damping)
                    const double vMag = geom::norm3(vRel);
                    const double cDrogue = 0.5 * rho * drogueCdS * vMag;
                    fNode[i][0] += cDrogue * vRel[0];
                    fNode[i][1] += cDrogue * vRel[1] * 1.35; // conical shuttlecock canopy transverse stability
                    fNode[i][2] += cDrogue * vRel[2] * 1.35;
                }
            }

            // 2. Unilateral axial hose tension (T >= 0: zero compression -> genuine slack & hose whip!)
            for (int k = 0; k < kHoseSegments; ++k) {
                const double dx = nodePos_[k + 1][0] - nodePos_[k][0];
                const double dy = nodePos_[k + 1][1] - nodePos_[k][1];
                const double dz = nodePos_[k + 1][2] - nodePos_[k][2];
                const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (dist > segLen && dist > 1e-4) {
                    const double invD = 1.0 / dist;
                    const double ux = dx * invD, uy = dy * invD, uz = dz * invD;
                    const double dvx = nodeVel_[k + 1][0] - nodeVel_[k][0];
                    const double dvy = nodeVel_[k + 1][1] - nodeVel_[k][1];
                    const double dvz = nodeVel_[k + 1][2] - nodeVel_[k][2];
                    const double relRate = dvx * ux + dvy * uy + dvz * uz;
                    const double T = std::clamp(kSegAxialK * (dist - segLen) + kSegAxialC * relRate, 0.0, 9000.0);
                    const double fx = T * ux, fy = T * uy, fz = T * uz;
                    if (k > 0) {
                        fNode[k][0] += fx;
                        fNode[k][1] += fy;
                        fNode[k][2] += fz;
                    } else {
                        // Tension at segment 0 pulls directly on the tanker HDU reel pivot (Newton's 3rd law!)
                        fTankerSum[0] += fx;
                        fTankerSum[1] += fy;
                        fTankerSum[2] += fz;
                        lastReelTensionN = T;
                    }
                    fNode[k + 1][0] -= fx;
                    fNode[k + 1][1] -= fy;
                    fNode[k + 1][2] -= fz;
                    if (T > peakReboundTensionN) peakReboundTensionN = T;
                }
            }

            // 3. Pressurized flexible rubber hose flexural bending stiffness & structural damping (interior nodes 1..9)
            for (int i = 1; i < kHoseSegments; ++i) {
                for (int c = 0; c < 3; ++c) {
                    const double midP = 0.5 * (nodePos_[i - 1][c] + nodePos_[i + 1][c]);
                    const double midV = 0.5 * (nodeVel_[i - 1][c] + nodeVel_[i + 1][c]);
                    const double fBend = kBendK * (midP - nodePos_[i][c]) + kBendC * (midV - nodeVel_[i][c]);
                    fNode[i][c] += fBend;
                    if (i > 1) fNode[i - 1][c] -= 0.5 * fBend;
                    fNode[i + 1][c] -= 0.5 * fBend;
                }
            }

            // 4. Physical Probe-to-Basket Coupling & Conical Funnel Wall Contact:
            //    - Coupled Contact: Node 10 (MA-2 coupler) is mechanically locked onto the steel probe nozzle
            //      (0.00 m air gap) and transfers the exact Lagrange reaction force via Newton's 3rd law.
            //    - Free-Trail Approach inside the 32-in MA-2 conical funnel (0.82 m cone, rRim = 0.40 m -> rThroat = 0.085 m):
            //      when an advancing steel probe enters the open aft cone wall, unilateral radial normal contact force
            //      smoothly glides the light 18 kg basket over the probe shaft down to the 8.5 cm throat coupler —
            //      ZERO instantaneous 40 cm teleport snap!
            if (coupledContact && probeRelPivot != nullptr) {
                fRecSum[0] += fNode[kHoseSegments][0];
                fRecSum[1] += fNode[kHoseSegments][1];
                fRecSum[2] += fNode[kHoseSegments][2];
            } else if (!coupledContact && probeRelPivot != nullptr) {
                const double tauRel = tSub - now; // linear interpolation of probe motion across [now - hStep, now]
                const double vpx = approachProbeVelBody ? approachProbeVelBody[0] : 0.0;
                const double vpy = approachProbeVelBody ? approachProbeVelBody[1] : 0.0;
                const double vpz = approachProbeVelBody ? approachProbeVelBody[2] : 0.0;
                const double px = probeRelPivot[0] + vpx * tauRel;
                const double py = probeRelPivot[1] + vpy * tauRel;
                const double pz = probeRelPivot[2] + vpz * tauRel;

                const double sAft = nodePos_[kHoseSegments][0] - px; // +0.82 m at open aft rim, 0.0 m at coupler throat
                const double dy = py - nodePos_[kHoseSegments][1];
                const double dz = pz - nodePos_[kHoseSegments][2];
                const double rTrans = std::hypot(dy, dz);
                if (sAft >= -0.08 && sAft <= 0.84 && rTrans <= kDrogueFunnelMouthRadiusM + 0.005) {
                    // Exact physical tapered inner wall of the 32-in MA-2 cone (0.38 m aft mouth -> 0.04 m throat bore):
                    // as the rigid 16-ton fighter's steel probe advances forward through the cone, contact against
                    // the sloped inner wall physically cams the light 18 kg basket radially onto the probe axis!
                    const double sFrac = std::clamp(sAft / 0.82, 0.0, 1.0);
                    const double rWall = 0.040 + (kDrogueFunnelMouthRadiusM - 0.060) * sFrac;
                    if (rTrans > rWall && rTrans > 1e-4) {
                        const double uy = dy / rTrans;
                        const double uz = dz / rTrans;
                        const double pen = rTrans - rWall;
                        const double vRad = (nodeVel_[kHoseSegments][1] - vpy) * uy +
                                            (nodeVel_[kHoseSegments][2] - vpz) * uz;
                        const double fWall = std::clamp(9500.0 * pen - 520.0 * vRad, 0.0, 4200.0);
                        fNode[kHoseSegments][1] += fWall * uy;
                        fNode[kHoseSegments][2] += fWall * uz;
                    }
                    // Solid aluminum MA-2 throat coupler bulkhead prevents the advancing steel probe from
                    // tunneling through the coupler between outer 10 Hz steps before latches click shut!
                    if (sAft < 0.025 && rTrans < 0.13) {
                        const double penX = 0.025 - sAft;
                        const double vRelX = nodeVel_[kHoseSegments][0] - vpx;
                        const double fAxial = std::clamp(9000.0 * penX - 480.0 * vRelX, 0.0, 3800.0);
                        fNode[kHoseSegments][0] += fAxial;
                        fNode[kHoseSegments][1] -= 220.0 * (nodeVel_[kHoseSegments][1] - vpy);
                        fNode[kHoseSegments][2] -= 220.0 * (nodeVel_[kHoseSegments][2] - vpz);
                    }
                }
            }

            // 5. Symplectic Euler integration + physical braided-hose inextensibility projection
            if (subDt > 0.0) {
                const int endFreeNode = (coupledContact && probeRelPivot != nullptr) ? kHoseSegments : kHoseNodes;
                for (int i = 1; i < endFreeNode; ++i) {
                    const double m_i = (i == kHoseSegments) ? (kBasketMassKg + 0.5 * segMass) : segMass;
                    for (int c = 0; c < 3; ++c) {
                        const double acc = std::clamp(fNode[i][c] / m_i, -350.0, 350.0);
                        nodeVel_[i][c] = std::clamp(nodeVel_[i][c] + acc * subDt, -35.0, 35.0);
                        nodePos_[i][c] += nodeVel_[i][c] * subDt;
                    }
                    // Keep every node physically behind the tanker HDU bulkhead
                    nodePos_[i][0] = std::min(nodePos_[i][0], -0.25 * static_cast<double>(i));
                }
                if (coupledContact && probeRelPivot != nullptr) {
                    const double invSub = 1.0 / subDt;
                    for (int c = 0; c < 3; ++c) {
                        const double targetP = probeRelPivot[c];
                        nodeVel_[kHoseSegments][c] = std::clamp((targetP - nodePos_[kHoseSegments][c]) * invSub, -12.0, 12.0);
                        nodePos_[kHoseSegments][c] = targetP;
                    }
                }
                // Physical braided-steel hose inextensibility projection (unilateral T >= 0):
                //   - Free-trail: 1 exact root-to-tip pass guarantees <= 1.2% stretch (15.38 m max) in O(N)!
                //   - Coupled Contact: 3 alternating passes enforce both HDU drum & probe-tip lock endpoints!
                const double maxSeg = segLen * 1.012;
                const bool pinTip = (coupledContact && probeRelPivot != nullptr);
                if (!pinTip) {
                    for (int k = 0; k < kHoseSegments; ++k) {
                        const double dx = nodePos_[k + 1][0] - nodePos_[k][0];
                        const double dy = nodePos_[k + 1][1] - nodePos_[k][1];
                        const double dz = nodePos_[k + 1][2] - nodePos_[k][2];
                        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                        if (dist > maxSeg && dist > 1e-4) {
                            const double s = maxSeg / dist;
                            nodePos_[k + 1][0] = nodePos_[k][0] + dx * s;
                            nodePos_[k + 1][1] = nodePos_[k][1] + dy * s;
                            nodePos_[k + 1][2] = nodePos_[k][2] + dz * s;
                        }
                    }
                } else {
                    for (int iter = 0; iter < 3; ++iter) {
                        for (int k = 0; k < kHoseSegments; ++k) {
                            const double dx = nodePos_[k + 1][0] - nodePos_[k][0];
                            const double dy = nodePos_[k + 1][1] - nodePos_[k][1];
                            const double dz = nodePos_[k + 1][2] - nodePos_[k][2];
                            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                            if (dist > maxSeg && dist > 1e-4) {
                                const double excess = dist - maxSeg;
                                const double ux = dx / dist, uy = dy / dist, uz = dz / dist;
                                if (k == 0) {
                                    nodePos_[1][0] -= excess * ux;
                                    nodePos_[1][1] -= excess * uy;
                                    nodePos_[1][2] -= excess * uz;
                                } else if (k == kHoseSegments - 1) {
                                    nodePos_[k][0] += excess * ux;
                                    nodePos_[k][1] += excess * uy;
                                    nodePos_[k][2] += excess * uz;
                                } else {
                                    nodePos_[k][0] += 0.5 * excess * ux;
                                    nodePos_[k][1] += 0.5 * excess * uy;
                                    nodePos_[k][2] += 0.5 * excess * uz;
                                    nodePos_[k + 1][0] -= 0.5 * excess * ux;
                                    nodePos_[k + 1][1] -= 0.5 * excess * uy;
                                    nodePos_[k + 1][2] -= 0.5 * excess * uz;
                                }
                            }
                        }
                    }
                }

                // 6. Active HDU constant-tension take-up reel motor during Contact:
                //    winds in slowly (<= 0.95 m/s) when tension drops below nominal setpoint, pays back out
                //    when tension rises — motor lag naturally creates real slack loops & hose whip on fast push-in!
                if (coupledContact) {
                    const double nominalT = std::clamp(0.5 * rho * 0.24 * tankerTas * tankerTas * 0.80, 900.0, 2200.0);
                    const double minLen = std::max(4.0, env_.drogueHoseLengthM - 3.2);
                    if (lastReelTensionN < nominalT * 0.68) {
                        activeHoseLenM_ = std::max(minLen, activeHoseLenM_ - kHoseReelTakeupRateMs * subDt);
                    } else if (lastReelTensionN > nominalT * 1.25) {
                        activeHoseLenM_ = std::min(env_.drogueHoseLengthM, activeHoseLenM_ + 1.35 * subDt);
                    }
                }
            }
        }

        // Extract exact geometric observables directly from the 11 physical hose nodes (ZERO hardcoded visual sag!)
        const double tipX = nodePos_[kHoseSegments][0];
        const double tipY = nodePos_[kHoseSegments][1];
        const double tipZ = nodePos_[kHoseSegments][2];
        const double chordLen = std::sqrt(tipX * tipX + tipY * tipY + tipZ * tipZ);
        hoseSlackM_ = std::max(0.0, activeHoseLenM_ - chordLen);
        hoseTensionN_ = std::clamp(std::max(lastReelTensionN, peakReboundTensionN * 0.75), 0.0, 9000.0);
        peakHoseTensionStepN_ = peakReboundTensionN;

        // Exact spatial Fourier projection (Mode 1 = sin(pi*u) sag/bow, Mode 2 = sin(2*pi*u) S-wave whip)
        // of the 9 interior physics nodes perpendicular to the straight chord pivot -> tip!
        double s1Vert = 0.0, s1Lat = 0.0, s2Vert = 0.0, s2Lat = 0.0;
        double maxVertSag = 0.0;
        for (int i = 1; i < kHoseSegments; ++i) {
            const double u = static_cast<double>(i) / static_cast<double>(kHoseSegments);
            const double devY = nodePos_[i][1] - tipY * u;
            const double devZ = nodePos_[i][2] - tipZ * u; // +z down in tanker body frame
            if (devZ > maxVertSag) maxVertSag = devZ;
            const double b1 = std::sin(geom::kPi * u);
            const double b2 = std::sin(2.0 * geom::kPi * u);
            s1Vert += devZ * b1;
            s1Lat += devY * b1;
            s2Vert += devZ * b2;
            s2Lat += devY * b2;
        }
        // Discrete orthogonal normalization: sum_{i=1}^{N-1} sin^2(k*pi*i/N) = N / 2
        const double normF = 2.0 / static_cast<double>(kHoseSegments);
        hoseMode1VertM_ = std::clamp(s1Vert * normF, -3.1, 3.1);
        hoseMode1LatM_ = std::clamp(s1Lat * normF, -2.5, 2.5);
        hoseMode2VertM_ = std::clamp(s2Vert * normF, -2.5, 2.5);
        hoseMode2LatM_ = std::clamp(s2Lat * normF, -2.5, 2.5);
        hoseSagM_ = std::max(0.0, maxVertSag);
        whipLatM_ = hoseMode2LatM_;
        whipVertM_ = hoseMode2VertM_;
        const double mode2Mag = std::hypot(hoseMode2LatM_, hoseMode2VertM_);
        const bool recentRim = std::isfinite(lastRimStrikeS_) && ((now - lastRimStrikeS_) < 1.2);
        hoseWhipActive_ = recentRim || (mode2Mag > (coupledContact ? 0.62 : 0.24));

        // Live basket pitch & yaw attitude:
        //   - Free-trail: weathervanes freely from aft hose tangent + shuttlecock flow (up to +-55 deg)
        //   - Coupled Contact: mechanically constrained by the MA-2 probe ball-socket swivel (+-8 deg compliance)
        const double aftDx = std::max(-(nodePos_[kHoseSegments][0] - nodePos_[kHoseSegments - 1][0]), 0.15);
        const double aftDy = nodePos_[kHoseSegments][1] - nodePos_[kHoseSegments - 1][1];
        const double aftDz = nodePos_[kHoseSegments][2] - nodePos_[kHoseSegments - 1][2];
        const double segYaw = std::atan2(aftDy, aftDx);
        const double segPitch = std::atan2(-aftDz, aftDx);
        if (coupledContact) {
            basketYawRad_ = std::clamp(0.22 * segYaw, -8.0 * kDegToRad, 8.0 * kDegToRad);
            basketPitchRad_ = std::clamp(0.22 * segPitch, -8.0 * kDegToRad, 8.0 * kDegToRad);
        } else {
            const double velYaw = std::atan2(-nodeVel_[kHoseSegments][1], std::max(tankerTas, 80.0));
            const double velPitch = std::atan2(nodeVel_[kHoseSegments][2], std::max(tankerTas, 80.0));
            basketYawRad_ = std::clamp(0.45 * segYaw + 1.8 * velYaw, -55.0 * kDegToRad, 55.0 * kDegToRad);
            basketPitchRad_ = std::clamp(0.45 * segPitch + 1.8 * velPitch, -55.0 * kDegToRad, 55.0 * kDegToRad);
        }

        bowWaveLatM_ = tipY - eqTip[1];
        bowWaveVertM_ = tipZ - eqTip[2];
        setDrogueTipFromRel(tipX, tipY, tipZ, std::atan2(std::max(tipZ, 0.0), std::max(-tipX, 0.5)));

        const double invN = 1.0 / static_cast<double>(nSub);
        if (outReceiverForceTankerBody != nullptr) {
            double fx = fRecSum[0] * invN;
            double fy = fRecSum[1] * invN;
            double fz = fRecSum[2] * invN;
            const double fMag = std::sqrt(fx * fx + fy * fy + fz * fz);
            if (fMag > 5800.0) {
                const double sc = 5800.0 / fMag;
                fx *= sc; fy *= sc; fz *= sc;
            }
            outReceiverForceTankerBody[0] = fx;
            outReceiverForceTankerBody[1] = fy;
            outReceiverForceTankerBody[2] = fz;
        }
        if (outTankerDragBody != nullptr) {
            // Segment 0 tension pulls aft/down directly on the tanker HDU pivot (real paradrogue drag + drag relief!)
            double tx = fTankerSum[0] * invN;
            double ty = fTankerSum[1] * invN;
            double tz = fTankerSum[2] * invN;
            if (geom::norm3(fTankerSum) < 1e-3 && qFree > 100.0) {
                tx = -qFree * drogueCdS;
            }
            outTankerDragBody[0] = std::clamp(tx, -6500.0, 2000.0);
            outTankerDragBody[1] = std::clamp(ty, -4000.0, 4000.0);
            outTankerDragBody[2] = std::clamp(tz, -4000.0, 4000.0);
        }
    }

    void triggerBreakaway(RefuelBreakawayReasonV1 reason, double now) noexcept {
        disconnect();
        state_ = RefuelStateV1::Breakaway;
        lastBreakaway_ = reason;
        breakawayUntil_ = now + env_.breakawayCooldownS;
    }

    void syncTipFromActuators() noexcept {
        if (activeMethod_ == RefuelMethodV1::FlyingBoom) {
            const double totalLen = boomStowedLenM_ + std::clamp(boomExtM_, 0.0, boomMaxExtM_);
            double rel[3]{};
            computeBoomTipRelPivot(totalLen, boomAzRad_, boomElRad_, rel);
            physicalLengthM_ = totalLen;
            physicalAzRad_ = boomAzRad_;
            physicalElRad_ = boomElRad_;
            tipOriginBodyM_[0] = pivotOriginBodyM_[0] + rel[0];
            tipOriginBodyM_[1] = pivotOriginBodyM_[1] + rel[1];
            tipOriginBodyM_[2] = pivotOriginBodyM_[2] + rel[2];
        } else {
            if (hoseInit_) {
                setDrogueTipFromRel(nodePos_[kHoseSegments][0], nodePos_[kHoseSegments][1], nodePos_[kHoseSegments][2], 0.3);
            } else {
                const double len = std::max(hosePayoutM_, 0.5);
                const double drop = env_.drogueDropZBodyM * (len / std::max(env_.drogueHoseLengthM, 1.0));
                const double aft = std::sqrt(std::max(len * len - drop * drop, 0.25));
                setDrogueTipFromRel(-aft, bowWaveLatM_, drop + bowWaveVertM_, std::atan2(drop, aft));
            }
        }
    }

    void setDrogueTipFromRel(double relX, double relY, double relZ, double /*trailAngle*/) noexcept {
        const double aft = std::max(-relX, 1e-3);
        physicalLengthM_ = std::sqrt(relX * relX + relY * relY + relZ * relZ);
        physicalAzRad_ = std::atan2(relY, aft);
        physicalElRad_ = std::atan2(-relZ, std::hypot(aft, relY));
        tipOriginBodyM_[0] = pivotOriginBodyM_[0] + relX;
        tipOriginBodyM_[1] = pivotOriginBodyM_[1] + relY;
        tipOriginBodyM_[2] = pivotOriginBodyM_[2] + relZ;
    }

    bool resolveReceiverHardware(const sim::VehicleState* st,
                                 const AircraftRefuelHardware*& hwOut,
                                 double cgOut[3],
                                 VehicleRefuelBinding* bindOut = nullptr) const {
        VehicleRefuelBinding bind{};
        if (!lookupVehicleRefuelBinding(st, bind)) {
            hwOut = nullptr;
            cgOut[0] = cgOut[1] = cgOut[2] = 0.0;
            if (bindOut) *bindOut = {};
            return false;
        }
        cgOut[0] = bind.cgFromOriginBodyM[0];
        cgOut[1] = bind.cgFromOriginBodyM[1];
        cgOut[2] = bind.cgFromOriginBodyM[2];
        hwOut = lookupRefuelHardware(bind.aircraftId);
        if (bindOut) *bindOut = std::move(bind);
        return true;
    }

    /// Check physical collision between nearby aircraft fuselages/canopies and the rigid flying boom barrel
    /// (segment t in [0.12, 0.84] away from the nozzle latch ball). Emits RefuelImpactEvent on strike!
    bool checkBoomTubeStrikes(double now, const sim::VehicleState& own, const Scene& scene,
                              const std::uint32_t* ids, const sim::VehicleState* const* states, std::size_t n) {
        if (now - lastBoomStrikeS_ < 0.75) return false;
        double tipRel[3]{};
        computeBoomTipRelPivot(boomStowedLenM_ + boomExtM_, boomAzRad_, boomElRad_, tipRel);
        const double segLen2 = tipRel[0] * tipRel[0] + tipRel[1] * tipRel[1] + tipRel[2] * tipRel[2];
        if (segLen2 < 4.0) return false;

        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t id = ids[i];
            const sim::VehicleState* st = states[i];
            if (!st || id >= kDecoyIds || st->crashed || st->diverged) continue;
            if (scene.role(id) != Role::Aircraft) continue;

            const AircraftRefuelHardware* hw = nullptr;
            double recCg[3]{};
            resolveReceiverHardware(st, hw, recCg);
            // Sample cockpit/canopy dorsal crown (forward of UARRSI on fighters) & fuselage center
            const double crownOrigin[3] = {hw ? std::max(hw->portFromOriginBodyM[0] + 1.8, 2.2) : 2.5, 0.0, -0.95};
            double ptBody[3]{};
            computePivotAndPortDeltaBody(own, *st, pivotOriginBodyM_, tankerCgOriginM_, crownOrigin, recCg, ptBody);
            const double tProj = (ptBody[0] * tipRel[0] + ptBody[1] * tipRel[1] + ptBody[2] * tipRel[2]) / segLen2;
            if (tProj < 0.10 || tProj > 0.78) continue;
            const double closest[3] = {tipRel[0] * tProj, tipRel[1] * tProj, tipRel[2] * tProj};
            const double diff[3] = {ptBody[0] - closest[0], ptBody[1] - closest[1], ptBody[2] - closest[2]};
            const double dist = geom::norm3(diff);
            if (dist >= kBoomTubeStrikeRadiusM) continue;

            double vT[3]{}, vR[3]{};
            geom::velocityEcef(own, vT);
            geom::velocityEcef(*st, vR);
            const double dv[3] = {vR[0] - vT[0], vR[1] - vT[1], vR[2] - vT[2]};
            const double closing = std::max(geom::norm3(dv), 1.5);

            // Physical impact normal pointing from boom tube out toward struck aircraft
            double nBody[3] = {diff[0], diff[1], diff[2]};
            const double nLen = geom::norm3(nBody);
            if (nLen > 1e-4) { nBody[0] /= nLen; nBody[1] /= nLen; nBody[2] /= nLen; }
            else { nBody[0] = 0.0; nBody[1] = 0.0; nBody[2] = 1.0; }

            RefuelImpactEvent ev{};
            ev.tankerState = &own;
            ev.receiverState = st;
            const double hitBodyFromCg[3] = {
                pivotOriginBodyM_[0] - tankerCgOriginM_[0] + closest[0],
                pivotOriginBodyM_[1] - tankerCgOriginM_[1] + closest[1],
                pivotOriginBodyM_[2] - tankerCgOriginM_[2] + closest[2]};
            double hitOffEcef[3]{};
            geom::toEcef(own, hitBodyFromCg, hitOffEcef);
            for (int k = 0; k < 3; ++k) ev.contactEcef[k] = own.positionEcef[k] + hitOffEcef[k];
            geom::toEcef(own, nBody, ev.normalEcef);
            const double jMag = std::clamp(2600.0 * closing, 2500.0, 18000.0);
            for (int k = 0; k < 3; ++k) ev.receiverImpulseEcefNs[k] = ev.normalEcef[k] * jMag;
            ev.receiverArmBodyM[0] = crownOrigin[0] - recCg[0];
            ev.receiverArmBodyM[1] = crownOrigin[1] - recCg[1];
            ev.receiverArmBodyM[2] = crownOrigin[2] - recCg[2];
            ev.closingSpeedMs = closing;
            ev.isBoomStrike = true;
            ev.probeSheared = (closing > 3.2);
            pushRefuelImpactEvent(ev);

            ++boomStrikeCount_;
            lastBoomStrikeS_ = now;
            boomElRateRadS_ += 0.45; // Boom recoils upward from impact!
            triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
            return true;
        }
        return false;
    }

    void stepFlyingBoom(double now, double dt, const sim::VehicleState& own,
                        double tankerAltM, double tankerTas, double turb01, const Scene& scene,
                        const std::uint32_t* ids, const sim::VehicleState* const* states, std::size_t n) {
        hosePayoutM_ = 0.0;
        activeHoseLenM_ = 0.0;
        hoseSagM_ = 0.0;
        hoseSlackM_ = 0.0;
        bowWaveLatM_ = 0.0;
        bowWaveVertM_ = 0.0;
        hoseMode1VertM_ = hoseMode1LatM_ = hoseMode2VertM_ = hoseMode2LatM_ = 0.0;
        hoseWhipActive_ = false;
        basketPitchRad_ = basketYawRad_ = 0.0;

        const double rho = refuelAirDensityKgM3(tankerAltM, seaLevelTempK_, seaLevelPressurePa_);
        const double qInf = 0.5 * rho * tankerTas * tankerTas;
        const double boomDragBody[3] = {-std::clamp(qInf * 0.12, 150.0, 2200.0), 0.0, 0.0};

        if (checkBoomTubeStrikes(now, own, scene, ids, states, n)) {
            syncTipFromActuators();
            updatePdlBands();
            publishTankerAeroDragOnly(&own, own, boomDragBody);
            return;
        }

        if (state_ == RefuelStateV1::Contact) {
            const sim::VehicleState* recSt = nullptr;
            for (std::size_t i = 0; i < n; ++i) {
                if (ids[i] == connectedReceiver_) {
                    recSt = states[i];
                    break;
                }
            }
            if (!recSt || recSt->crashed || recSt->diverged || scene.role(connectedReceiver_) != Role::Aircraft) {
                refusalReason_ = RefuelRefusalReason::OutOfMechanicalEnvelope;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                syncTipFromActuators();
                updatePdlBands();
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }
            const AircraftRefuelHardware* recHw = nullptr;
            double recCg[3]{};
            VehicleRefuelBinding recBind{};
            if (!resolveReceiverHardware(recSt, recHw, recCg, &recBind) || !recHw) {
                refusalReason_ = RefuelRefusalReason::NoReceiverHardware;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                syncTipFromActuators();
                updatePdlBands();
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }
            const RefuelRefusalReason hwRefusal = classifyHardwareCompatibility(RefuelMethodV1::FlyingBoom, recHw->kind);
            if (hwRefusal != RefuelRefusalReason::None) {
                refusalReason_ = hwRefusal;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                syncTipFromActuators();
                updatePdlBands();
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }
            if (recBind.probeDamaged || recBind.probePosition01 < 0.90) {
                refusalReason_ = RefuelRefusalReason::ProbeRetracted;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                syncTipFromActuators();
                updatePdlBands();
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }

            RefuelRefusalReason evalRefusal = RefuelRefusalReason::None;
            const RefuelGeometryEvalV1 eval = evaluateRefuelContact(
                env_, RefuelMethodV1::FlyingBoom, own, *recSt, *recHw,
                pivotOriginBodyM_, tankerCgOriginM_, recCg, &evalRefusal);
            lastEval_ = eval;
            compatibleReceiver_ = true;

            const double reqExt = eval.boomLengthM - boomStowedLenM_;
            const bool withinMechanicalStops =
                eval.inContactBox &&
                std::isfinite(reqExt) && reqExt >= 0.0 && reqExt <= boomMaxExtM_ &&
                std::fabs(eval.boomAzRad) <= env_.boomAzLimitRad &&
                eval.boomElRad >= env_.boomElMinRad && eval.boomElRad <= env_.boomElMaxRad;

            if (!withinMechanicalStops) {
                stepBoomRuddervator(now, dt,
                                    std::clamp(eval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad),
                                    std::clamp(eval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad),
                                    std::clamp(reqExt, 0.0, boomMaxExtM_),
                                    tankerAltM, tankerTas, turb01, true);
                syncTipFromActuators();
                updatePdlBands();
                refusalReason_ = RefuelRefusalReason::OutOfMechanicalEnvelope;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }
            if (!eval.velocityOk) {
                refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                syncTipFromActuators();
                updatePdlBands();
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }
            if (!eval.headingOk) {
                refusalReason_ = RefuelRefusalReason::HeadingMismatch;
                triggerBreakaway(RefuelBreakawayReasonV1::HeadingMismatch, now);
                syncTipFromActuators();
                updatePdlBands();
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }

            // Finite-bandwidth 2nd-order aerodynamic ruddervator servo evaluates true free-boom tracking shear!
            stepBoomRuddervator(now, dt,
                                std::clamp(eval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad),
                                std::clamp(eval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad),
                                std::clamp(reqExt, 0.0, boomMaxExtM_),
                                tankerAltM, tankerTas, turb01, true);

            double deltaBody[3]{};
            computePivotAndPortDeltaBody(own, *recSt, pivotOriginBodyM_, tankerCgOriginM_,
                                         recHw->portFromOriginBodyM, recCg, deltaBody);
            double tipRel[3]{};
            computeBoomTipRelPivot(boomStowedLenM_ + boomExtM_, boomAzRad_, boomElRad_, tipRel);
            const double errVec[3] = {deltaBody[0] - tipRel[0], deltaBody[1] - tipRel[1], deltaBody[2] - tipRel[2]};
            const double shearErrM = geom::norm3(errVec);
            if (shearErrM > 0.48) {
                // Toggle latches shear/disconnect if receiver pulls away faster than ruddervator/telescoping servo can follow.
                tipErrM_ = shearErrM;
                syncTipFromActuators();
                updatePdlBands();
                refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                publishTankerAeroDragOnly(&own, own, boomDragBody);
                return;
            }

            // While the mechanical steel toggle latches hold inside the UARRSI receptacle, the telescoping nozzle
            // ball-joint IS physically seated in the socket (0.00 m air gap) and transmits exact Newton's 3rd law
            // gimbal/latch elastic shear forces directly to both aircraft!
            boomAzRad_ = std::clamp(eval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad);
            boomElRad_ = std::clamp(eval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad);
            boomExtM_ = std::clamp(reqExt, 0.0, boomMaxExtM_);
            syncTipFromActuators();
            updatePdlBands();
            tipErrM_ = 0.0;

            // Bidirectional Newton's 3rd law flying-boom gimbal & toggle-latch compliance force
            // (non-zero elastic load whenever turbulence/maneuvering deflects the receiver relative to boom inertia!)
            double fBoomTankerBody[3] = {
                -4200.0 * errVec[0] - 240.0,
                -4200.0 * errVec[1],
                -4200.0 * errVec[2]};
            const double fBoomMag = geom::norm3(fBoomTankerBody);
            if (fBoomMag > 4800.0) {
                const double sc = 4800.0 / fBoomMag;
                for (int k = 0; k < 3; ++k) fBoomTankerBody[k] *= sc;
            }
            hoseTensionN_ = std::min(fBoomMag, 4800.0);
            RefuelCouplingForce cf{};
            cf.active = true;
            cf.receiverState = recSt;
            geom::toEcef(own, fBoomTankerBody, cf.forceEcefN);
            geom::toEcef(own, boomDragBody, cf.tankerDragForceEcefN);
            cf.armBodyM[0] = recHw->portFromOriginBodyM[0] - recCg[0];
            cf.armBodyM[1] = recHw->portFromOriginBodyM[1] - recCg[1];
            cf.armBodyM[2] = recHw->portFromOriginBodyM[2] - recCg[2];
            cf.tankerArmBodyM[0] = pivotOriginBodyM_[0] - tankerCgOriginM_[0];
            cf.tankerArmBodyM[1] = pivotOriginBodyM_[1] - tankerCgOriginM_[1];
            cf.tankerArmBodyM[2] = pivotOriginBodyM_[2] - tankerCgOriginM_[2];
            cf.tensionN = hoseTensionN_;
            registerRefuelCouplingForce(&own, cf);

            refusalReason_ = RefuelRefusalReason::None;
            demand_.active = true;
            demand_.receiver = connectedReceiver_;
            demand_.rateKgS = (recHw->maxAcceptRateKgS > 0.0)
                                  ? std::min(commandedRateKgS_, recHw->maxAcceptRateKgS)
                                  : commandedRateKgS_;
            demand_.reserveFuelKg = reserveFuelKg_;
            return;
        }

        // State == Ready: scan for closest compatible FlyingBoomUarrsi receiver inside tracking cone,
        // refuse incompatible hardware or closed UARRSI doors explicitly without chasing incompatible craft.
        std::uint32_t trackId = 0;
        const sim::VehicleState* trackSt = nullptr;
        const AircraftRefuelHardware* trackHw = nullptr;
        VehicleRefuelBinding trackBind{};
        double trackCg[3]{};
        RefuelGeometryEvalV1 trackEval{};
        double trackDistM = 45.0;

        RefuelRefusalReason nearestIncompatRefusal = RefuelRefusalReason::None;
        double nearestIncompatDistM = 45.0;

        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t id = ids[i];
            const sim::VehicleState* st = states[i];
            if (!st || id >= kDecoyIds || st->crashed || st->diverged) continue;
            if (scene.role(id) != Role::Aircraft) continue;

            const AircraftRefuelHardware* hw = nullptr;
            double recCg[3]{};
            VehicleRefuelBinding recBind{};
            const bool bound = resolveReceiverHardware(st, hw, recCg, &recBind);
            const ReceptacleKind kind = hw ? hw->kind : ReceptacleKind::None;
            const RefuelRefusalReason hwRefusal = classifyHardwareCompatibility(RefuelMethodV1::FlyingBoom, kind);

            double deltaBody[3]{};
            const double zeroPort[3] = {0.0, 0.0, 0.0};
            computePivotAndPortDeltaBody(own, *st, pivotOriginBodyM_, tankerCgOriginM_,
                                         hw ? hw->portFromOriginBodyM : zeroPort, recCg, deltaBody);
            const double aft = -deltaBody[0];
            const double distM = geom::norm3(deltaBody);
            if (!(aft > 3.0 && distM < 45.0)) continue;

            if (hwRefusal != RefuelRefusalReason::None) {
                if (bound && distM < nearestIncompatDistM) {
                    nearestIncompatDistM = distM;
                    nearestIncompatRefusal = hwRefusal;
                }
                continue;
            }

            RefuelRefusalReason evRef = RefuelRefusalReason::None;
            const RefuelGeometryEvalV1 eval = evaluateRefuelContact(
                env_, RefuelMethodV1::FlyingBoom, own, *st, *hw,
                pivotOriginBodyM_, tankerCgOriginM_, recCg, &evRef);
            if (std::isfinite(eval.boomLengthM) && eval.boomLengthM < trackDistM) {
                trackDistM = eval.boomLengthM;
                trackId = id;
                trackSt = st;
                trackHw = hw;
                trackBind = recBind;
                trackCg[0] = recCg[0]; trackCg[1] = recCg[1]; trackCg[2] = recCg[2];
                trackEval = eval;
            }
        }

        if (!trackSt || !trackHw) {
            lastTrackId_ = 0;
            const double targetExt = std::min(kBoomTrailExtM, boomMaxExtM_);
            stepBoomRuddervator(now, dt, 0.0, kBoomTrailElRad, targetExt, tankerAltM, tankerTas, turb01, false);
            syncTipFromActuators();
            updatePdlBands();
            publishTankerAeroDragOnly(&own, own, boomDragBody);
            lastEval_ = {};
            tipErrM_ = kNan;
            compatibleReceiver_ = false;
            refusalReason_ = nearestIncompatRefusal;
            actualRateKgS_ = 0.0;
            return;
        }

        compatibleReceiver_ = true;
        lastEval_ = trackEval;

        const double cmdAz = std::clamp(trackEval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad);
        const double cmdEl = std::clamp(trackEval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad);
        const bool doorReady = !trackBind.probeDamaged && (trackBind.probePosition01 >= 0.95);
        const bool inExtendZone =
            doorReady &&
            std::fabs(trackEval.boomAzRad) <= env_.boomAzLimitRad + 4.0 * kDegToRad &&
            trackEval.boomElRad >= env_.boomElMinRad - 4.0 * kDegToRad &&
            trackEval.boomElRad <= env_.boomElMaxRad + 4.0 * kDegToRad &&
            trackEval.boomLengthM <= env_.boomMaxLengthM + 2.5;
        const double cmdExt = inExtendZone
                                  ? std::clamp(trackEval.boomLengthM - boomStowedLenM_, 0.0, boomMaxExtM_)
                                  : std::min(kBoomTrailExtM, boomMaxExtM_);

        double cmdAzRate = 0.0, cmdElRate = 0.0, cmdExtRate = 0.0;
        if (lastTrackId_ == trackId && dt > 1e-4) {
            cmdAzRate = std::clamp((cmdAz - lastTrackAzRad_) / dt, -kBoomMaxSlewRadS, kBoomMaxSlewRadS);
            cmdElRate = std::clamp((cmdEl - lastTrackElRad_) / dt, -kBoomMaxSlewRadS, kBoomMaxSlewRadS);
            cmdExtRate = std::clamp((cmdExt - lastTrackExtM_) / dt, -kBoomMaxExtRateMs, kBoomMaxExtRateMs);
        }
        lastTrackId_ = trackId;
        lastTrackAzRad_ = cmdAz;
        lastTrackElRad_ = cmdEl;
        lastTrackExtM_ = cmdExt;

        stepBoomRuddervator(now, dt, cmdAz, cmdEl, cmdExt, tankerAltM, tankerTas, turb01, false,
                            cmdAzRate, cmdElRate, cmdExtRate, /*fineAlign=*/inExtendZone);
        syncTipFromActuators();
        updatePdlBands();
        publishTankerAeroDragOnly(&own, own, boomDragBody);

        double deltaBody[3]{};
        computePivotAndPortDeltaBody(own, *trackSt, pivotOriginBodyM_, tankerCgOriginM_,
                                     trackHw->portFromOriginBodyM, trackCg, deltaBody);
        double tipRel[3]{};
        computeBoomTipRelPivot(boomStowedLenM_ + boomExtM_, boomAzRad_, boomElRad_, tipRel);
        const double errVec[3] = {deltaBody[0] - tipRel[0], deltaBody[1] - tipRel[1], deltaBody[2] - tipRel[2]};
        tipErrM_ = geom::norm3(errVec);

        const bool latchSpeedOk = std::isfinite(trackEval.relativeSpeedMs) &&
                                  trackEval.relativeSpeedMs <= std::min(env_.maxRelativeSpeedMs, kBoomLatchMaxRelSpeedMs);

        if (!doorReady) {
            refusalReason_ = RefuelRefusalReason::ProbeRetracted;
            actualRateKgS_ = 0.0;
            return;
        }
        if (!trackEval.inContactBox) {
            refusalReason_ = RefuelRefusalReason::OutOfMechanicalEnvelope;
            actualRateKgS_ = 0.0;
            return;
        }
        if (!latchSpeedOk) {
            refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
            actualRateKgS_ = 0.0;
            return;
        }
        if (!trackEval.headingOk) {
            refusalReason_ = RefuelRefusalReason::HeadingMismatch;
            actualRateKgS_ = 0.0;
            return;
        }
        if (tipErrM_ > kBoomCaptureRadiusM) {
            refusalReason_ = RefuelRefusalReason::TipNotAligned;
            actualRateKgS_ = 0.0;
            return;
        }

        // Physical nozzle smoothly flew inside the 6.5 cm UARRSI socket bore at safe closure speed:
        // toggle latches click shut cleanly (<= 6.5 cm continuous slipway seating — ZERO teleport snap!).
        boomAzRad_ = std::clamp(trackEval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad);
        boomElRad_ = std::clamp(trackEval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad);
        boomExtM_ = std::clamp(trackEval.boomLengthM - boomStowedLenM_, 0.0, boomMaxExtM_);
        syncTipFromActuators();
        updatePdlBands();
        tipErrM_ = 0.0;
        state_ = RefuelStateV1::Contact;
        connectedReceiver_ = trackId;
        lastBreakaway_ = RefuelBreakawayReasonV1::None;
        refusalReason_ = RefuelRefusalReason::None;
        demand_.active = true;
        demand_.receiver = connectedReceiver_;
        demand_.rateKgS = (trackHw->maxAcceptRateKgS > 0.0)
                              ? std::min(commandedRateKgS_, trackHw->maxAcceptRateKgS)
                              : commandedRateKgS_;
        demand_.reserveFuelKg = reserveFuelKg_;
    }

    void stepProbeAndDrogue(double now, double dt, const sim::VehicleState& own,
                            double tankerAltM, double tankerTas, double turb01, const Scene& scene,
                            const std::uint32_t* ids, const sim::VehicleState* const* states, std::size_t n) {
        boomAzRad_ = 0.0;
        boomElRad_ = kBoomStowedElRad;
        boomAzRateRadS_ = 0.0;
        boomElRateRadS_ = 0.0;
        boomExtM_ = 0.0;
        boomExtRateMs_ = 0.0;
        boomAzInt_ = 0.0;
        boomElInt_ = 0.0;
        boomExtInt_ = 0.0;
        lastTrackId_ = 0;
        ruddervatorElevRad_ = 0.0;
        ruddervatorRudRad_ = 0.0;
        pdlUpDown_ = 0;
        pdlFwdAft_ = 0;

        hosePayoutM_ = moveToward(hosePayoutM_, env_.drogueHoseLengthM, kHoseReelRateMs * dt);
        if (activeHoseLenM_ < 1.0) activeHoseLenM_ = std::max(hosePayoutM_, 1.0);

        if (state_ == RefuelStateV1::Contact) {
            const sim::VehicleState* recSt = nullptr;
            for (std::size_t i = 0; i < n; ++i) {
                if (ids[i] == connectedReceiver_) {
                    recSt = states[i];
                    break;
                }
            }
            if (!recSt || recSt->crashed || recSt->diverged || scene.role(connectedReceiver_) != Role::Aircraft) {
                refusalReason_ = RefuelRefusalReason::OutOfMechanicalEnvelope;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                double zeroBow[3]{}, tankerDrag[3]{};
                stepFlexibleHoseMultibody(now, dt, own, tankerAltM, tankerTas, turb01, nullptr, zeroBow, false, nullptr, tankerDrag);
                publishTankerAeroDragOnly(&own, own, tankerDrag);
                return;
            }
            const AircraftRefuelHardware* recHw = nullptr;
            double recCg[3]{};
            VehicleRefuelBinding recBind{};
            if (!resolveReceiverHardware(recSt, recHw, recCg, &recBind) || !recHw) {
                refusalReason_ = RefuelRefusalReason::NoReceiverHardware;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                return;
            }
            const RefuelRefusalReason hwRefusal = classifyHardwareCompatibility(RefuelMethodV1::ProbeAndDrogue, recHw->kind);
            if (hwRefusal != RefuelRefusalReason::None) {
                refusalReason_ = hwRefusal;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                return;
            }
            if (recBind.probeDamaged || recBind.probePosition01 < 0.90) {
                refusalReason_ = RefuelRefusalReason::ProbeRetracted;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                return;
            }

            double deltaBody[3]{};
            computePivotAndPortDeltaBody(own, *recSt, pivotOriginBodyM_, tankerCgOriginM_,
                                         recHw->portFromOriginBodyM, recCg, deltaBody);
            const double aft = -deltaBody[0];
            const double right = deltaBody[1];
            const double down = deltaBody[2];
            const double chordLen = std::sqrt(aft * aft + right * right + down * down);
            const double azRad = std::atan2(right, std::max(aft, 1e-3));
            const double elRad = std::atan2(-down, std::hypot(aft, right));

            double vTanker[3]{}, vRec[3]{};
            geom::velocityEcef(own, vTanker);
            geom::velocityEcef(*recSt, vRec);
            const double dv[3] = {vRec[0] - vTanker[0], vRec[1] - vTanker[1], vRec[2] - vTanker[2]};
            const double relSpeed = geom::norm3(dv);

            const double fwdBody[3] = {1.0, 0.0, 0.0};
            double fwdT[3]{}, fwdR[3]{};
            geom::toEcef(own, fwdBody, fwdT);
            geom::toEcef(*recSt, fwdBody, fwdR);
            const double headingCos = geom::dot3(fwdT, fwdR);

            RefuelGeometryEvalV1 eval{};
            eval.boomLengthM = chordLen;
            eval.boomAzRad = azRad;
            eval.boomElRad = elRad;
            eval.relativeSpeedMs = relSpeed;
            eval.headingCos = headingCos;
            eval.velocityOk = std::isfinite(relSpeed) && relSpeed <= env_.maxRelativeSpeedMs;
            eval.headingOk = std::isfinite(headingCos) && headingCos >= env_.minHeadingCos;

            const double pushInM = env_.drogueHoseLengthM - chordLen;
            const bool withinHoseEnvelope =
                (aft > 2.0) &&
                (chordLen <= env_.drogueHoseLengthM + kDrogueMaxTautOverpullM) &&
                (pushInM <= kDrogueMaxPushInM) &&
                (std::fabs(azRad) <= kDrogueAzLimitRad) &&
                (elRad >= kDrogueElMinRad && elRad <= kDrogueElMaxRad);
            eval.inContactBox = withinHoseEnvelope;
            lastEval_ = eval;
            compatibleReceiver_ = true;

            if (!withinHoseEnvelope) {
                refusalReason_ = RefuelRefusalReason::OutOfMechanicalEnvelope;
                double zeroBow[3]{}, tankerDrag[3]{};
                stepFlexibleHoseMultibody(now, dt, own, tankerAltM, tankerTas, turb01, nullptr, zeroBow, false, nullptr, tankerDrag);
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                publishTankerAeroDragOnly(&own, own, tankerDrag);
                return;
            }
            if (!eval.velocityOk) {
                refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                return;
            }
            if (!eval.headingOk) {
                refusalReason_ = RefuelRefusalReason::HeadingMismatch;
                triggerBreakaway(RefuelBreakawayReasonV1::HeadingMismatch, now);
                return;
            }

            // Genuine 10-segment coupled flexible hose-and-drogue dynamics (Newton's 3rd law on BOTH aircraft!)
            double zeroBow[3] = {0.0, 0.0, 0.0};
            double fRecTankerBody[3] = {0.0, 0.0, 0.0};
            double tankerDragBody[3] = {0.0, 0.0, 0.0};
            stepFlexibleHoseMultibody(now, dt, own, tankerAltM, tankerTas, turb01,
                                      deltaBody, zeroBow, true, fRecTankerBody, tankerDragBody);

            const double whipMagM = std::hypot(hoseMode2LatM_, hoseMode2VertM_);
            const double recPullMag = geom::norm3(fRecTankerBody);
            tipErrM_ = 0.0;
            // Factual MA-2 emergency breakaway shear-pin load (~1,680 lbf = 7,500 N) & severe Mode 2 hose whip
            if (whipMagM > 1.55 || peakHoseTensionStepN_ > 7800.0 || recPullMag > 7200.0) {
                // Coupling toggle-latches shear/pop out on severe hose whip or rebound tension spike!
                refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                publishTankerAeroDragOnly(&own, own, tankerDragBody);
                return;
            }

            RefuelCouplingForce cf{};
            cf.active = true;
            cf.receiverState = recSt;
            geom::toEcef(own, fRecTankerBody, cf.forceEcefN);
            geom::toEcef(own, tankerDragBody, cf.tankerDragForceEcefN);
            cf.armBodyM[0] = recHw->portFromOriginBodyM[0] - recCg[0];
            cf.armBodyM[1] = recHw->portFromOriginBodyM[1] - recCg[1];
            cf.armBodyM[2] = recHw->portFromOriginBodyM[2] - recCg[2];
            cf.tankerArmBodyM[0] = pivotOriginBodyM_[0] - tankerCgOriginM_[0];
            cf.tankerArmBodyM[1] = pivotOriginBodyM_[1] - tankerCgOriginM_[1];
            cf.tankerArmBodyM[2] = pivotOriginBodyM_[2] - tankerCgOriginM_[2];
            cf.tensionN = hoseTensionN_;
            registerRefuelCouplingForce(&own, cf);
            refusalReason_ = RefuelRefusalReason::None;

            // Valve flow factor: opens progressively from 45% at seat to 100% across 0.5-1.5 m hose push-in zone.
            const double effectivePush = std::clamp(pushInM, 0.0, kDrogueMaxPushInM);
            const double valveOpen = std::clamp(0.45 + 0.55 * (effectivePush / 0.65), 0.45, 1.0);
            const double maxFlow = (recHw->maxAcceptRateKgS > 0.0)
                                       ? std::min(commandedRateKgS_, recHw->maxAcceptRateKgS)
                                       : commandedRateKgS_;
            demand_.active = true;
            demand_.receiver = connectedReceiver_;
            demand_.rateKgS = maxFlow * valveOpen;
            demand_.reserveFuelKg = reserveFuelKg_;
            return;
        }

        // State == Ready: smoothly return active hose length to full operational trail length
        activeHoseLenM_ = moveToward(activeHoseLenM_, env_.drogueHoseLengthM, kHoseReelRateMs * dt);

        // Evaluate 3-D Rankine half-body forebody bow-wave airmass perturbation velocity at LIVE basket position,
        // AND identify any compatible extended probe inside the 32-in MA-2 conical funnel volume so the 400 Hz
        // multibody solver computes genuine physical funnel-wall self-centering contact (ZERO 40 cm snap!).
        const double curBasket[3] = {
            hoseInit_ ? nodePos_[kHoseSegments][0] : -env_.drogueHoseLengthM,
            hoseInit_ ? nodePos_[kHoseSegments][1] : 0.0,
            hoseInit_ ? nodePos_[kHoseSegments][2] : env_.drogueDropZBodyM};
        double bowVelBodyMs[3] = {0.0, 0.0, 0.0};
        bool hasApproachProbe = false;
        double approachProbeRel[3] = {0.0, 0.0, 0.0};
        double approachProbeVel[3] = {0.0, 0.0, 0.0};
        double bestApproachDist = 2.5;
        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t id = ids[i];
            const sim::VehicleState* st = states[i];
            if (!st || id >= kDecoyIds || st->crashed || st->diverged) continue;
            if (scene.role(id) != Role::Aircraft) continue;

            const AircraftRefuelHardware* hw = nullptr;
            double recCg[3]{};
            VehicleRefuelBinding recBind{};
            resolveReceiverHardware(st, hw, recCg, &recBind);
            const double noseRadM = hw ? hw->noseRadiusM : 0.65;
            const double noseOriginBody[3] = {
                hw ? std::max(hw->portFromOriginBodyM[0] + 0.85, 4.5) : 5.5,
                0.0,
                0.20};
            double noseRelPivot[3]{};
            computePivotAndPortDeltaBody(own, *st, pivotOriginBodyM_, tankerCgOriginM_, noseOriginBody, recCg, noseRelPivot);

            const double dx = curBasket[0] - noseRelPivot[0];
            const double dy = curBasket[1] - noseRelPivot[1];
            const double dz = curBasket[2] - noseRelPivot[2];
            const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (r <= 9.5 && dx >= -2.0) {
                // Physical 3-D Rankine half-body forebody bow-wave + canopy upwash calibrated to NASA Dryden F/A-18
                // flight tests (AIAA 2004-4939): ~0.18-0.32 m outboard and slight upward basket deflection!
                const double rEff = std::max(r, std::max(noseRadM, 0.55));
                const double vScale = 0.13 * tankerTas * std::pow(noseRadM / rEff, 2.20);
                const double rTrans = std::hypot(dy, dz);
                bowVelBodyMs[0] += std::clamp(0.35 * vScale * (dx / rEff), -8.0, 8.0);
                if (rTrans > 0.08) {
                    bowVelBodyMs[1] += std::clamp(vScale * (dy / rTrans), -10.0, 10.0);
                    bowVelBodyMs[2] += std::clamp(0.75 * vScale * (dz / rTrans) - 0.25 * vScale, -10.0, 10.0);
                } else {
                    bowVelBodyMs[1] += std::clamp(0.28 * vScale, -8.0, 8.0);
                    bowVelBodyMs[2] -= std::clamp(0.38 * vScale, -8.0, 8.0);
                }
            }

            if (hw && hw->kind == ReceptacleKind::ProbeAndDrogue &&
                !recBind.probeDamaged && recBind.probePosition01 >= 0.85) {
                double probeRel[3]{};
                computePivotAndPortDeltaBody(own, *st, pivotOriginBodyM_, tankerCgOriginM_,
                                             hw->portFromOriginBodyM, recCg, probeRel);
                const double pd[3] = {
                    probeRel[0] - curBasket[0], probeRel[1] - curBasket[1], probeRel[2] - curBasket[2]};
                const double pDist = geom::norm3(pd);
                if (pDist < bestApproachDist) {
                    bestApproachDist = pDist;
                    hasApproachProbe = true;
                    approachProbeRel[0] = probeRel[0];
                    approachProbeRel[1] = probeRel[1];
                    approachProbeRel[2] = probeRel[2];
                    double vT[3]{}, vR[3]{};
                    geom::velocityEcef(own, vT);
                    geom::velocityEcef(*st, vR);
                    const double dvEcef[3] = {vR[0] - vT[0], vR[1] - vT[1], vR[2] - vT[2]};
                    geom::toBody(own, dvEcef, approachProbeVel);
                }
            }
        }

        double tankerDragBody[3] = {0.0, 0.0, 0.0};
        stepFlexibleHoseMultibody(now, dt, own, tankerAltM, tankerTas, turb01,
                                  hasApproachProbe ? approachProbeRel : nullptr,
                                  bowVelBodyMs, false, nullptr, tankerDragBody,
                                  hasApproachProbe ? approachProbeVel : nullptr);
        publishTankerAeroDragOnly(&own, own, tankerDragBody);

        const double basketRel[3] = {
            nodePos_[kHoseSegments][0],
            nodePos_[kHoseSegments][1],
            nodePos_[kHoseSegments][2]};

        // Evaluate receivers for strict ProbeAndDrogue hardware compatibility, probe extension,
        // physical rim-strike collision, and basket reception cone capture.
        std::uint32_t bestId = 0;
        const AircraftRefuelHardware* bestHw = nullptr;
        VehicleRefuelBinding bestBind{};
        RefuelGeometryEvalV1 bestEval{};
        double bestDeltaBody[3] = {0.0, 0.0, 0.0};
        double bestErrM = 45.0;

        RefuelRefusalReason nearestIncompatRefusal = RefuelRefusalReason::None;
        double nearestIncompatDistM = 45.0;

        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t id = ids[i];
            const sim::VehicleState* st = states[i];
            if (!st || id >= kDecoyIds || st->crashed || st->diverged) continue;
            if (scene.role(id) != Role::Aircraft) continue;

            const AircraftRefuelHardware* hw = nullptr;
            double recCg[3]{};
            VehicleRefuelBinding recBind{};
            const bool bound = resolveReceiverHardware(st, hw, recCg, &recBind);
            const ReceptacleKind kind = hw ? hw->kind : ReceptacleKind::None;
            const RefuelRefusalReason hwRefusal = classifyHardwareCompatibility(RefuelMethodV1::ProbeAndDrogue, kind);

            double deltaBody[3]{};
            const double zeroPort[3] = {0.0, 0.0, 0.0};
            computePivotAndPortDeltaBody(own, *st, pivotOriginBodyM_, tankerCgOriginM_,
                                         hw ? hw->portFromOriginBodyM : zeroPort, recCg, deltaBody);
            const double dBasket[3] = {
                deltaBody[0] - basketRel[0],
                deltaBody[1] - basketRel[1],
                deltaBody[2] - basketRel[2]};
            const double errM = geom::norm3(dBasket);
            if (!(errM < 45.0 && -deltaBody[0] > 3.0)) continue;

            if (hwRefusal != RefuelRefusalReason::None) {
                if (bound && errM < nearestIncompatDistM) {
                    nearestIncompatDistM = errM;
                    nearestIncompatRefusal = hwRefusal;
                }
                continue;
            }

            // Physical Basket Rim Strike check: extended probe crosses the 0.82 m cone / aft stabilization hoop
            // outside the 0.40 m funnel mouth (0.40 m < rTrans <= 0.51 m) -> slaps basket away & whips hose!
            const bool probeOut = !recBind.probeDamaged && (recBind.probePosition01 >= 0.85);
            const double sAft = basketRel[0] - deltaBody[0];
            const double rTrans = std::hypot(dBasket[1], dBasket[2]);
            if (probeOut && sAft >= -0.12 && sAft <= 0.92 &&
                rTrans > kDrogueFunnelMouthRadiusM && rTrans <= kDrogueRimOuterRadiusM &&
                (now - lastRimStrikeS_) > 0.65) {
                double vT[3]{}, vR[3]{};
                geom::velocityEcef(own, vT);
                geom::velocityEcef(*st, vR);
                const double dvEcef[3] = {vR[0] - vT[0], vR[1] - vT[1], vR[2] - vT[2]};
                double dvBody[3]{};
                geom::toBody(own, dvEcef, dvBody);
                // Only count as a rim strike if probe is moving forward into or laterally across the basket
                const double closingFwd = std::max(dvBody[0], 0.0);
                const double impactSpeed = std::hypot(closingFwd, std::hypot(dvBody[1], dvBody[2]));
                if (impactSpeed > 0.35 && dvBody[0] > 0.15) {
                    // Radial unit vector from probe tip toward basket center -> slaps basket away violently!
                    const double invR = 1.0 / std::max(rTrans, 1e-3);
                    const double slapY = -dBasket[1] * invR;
                    const double slapZ = -dBasket[2] * invR;
                    const double slapSpeed = std::clamp(2.2 + 1.35 * impactSpeed, 2.2, 8.5);
                    nodeVel_[kHoseSegments][0] += std::clamp(0.65 * closingFwd, 0.3, 3.5);
                    nodeVel_[kHoseSegments][1] += slapY * slapSpeed;
                    nodeVel_[kHoseSegments][2] += slapZ * slapSpeed - 0.55;
                    // Propagate initial transverse kick into adjacent aft hose node to seed traveling hose-whip wave!
                    nodeVel_[kHoseSegments - 1][1] += slapY * slapSpeed * 0.45;
                    nodeVel_[kHoseSegments - 1][2] += slapZ * slapSpeed * 0.45;

                    ++rimStrikeCount_;
                    lastRimStrikeS_ = now;
                    hoseWhipActive_ = true;

                    RefuelImpactEvent ev{};
                    ev.tankerState = &own;
                    ev.receiverState = st;
                    const double hitBodyFromCg[3] = {
                        pivotOriginBodyM_[0] - tankerCgOriginM_[0] + basketRel[0],
                        pivotOriginBodyM_[1] - tankerCgOriginM_[1] + basketRel[1],
                        pivotOriginBodyM_[2] - tankerCgOriginM_[2] + basketRel[2]};
                    double hitOffEcef[3]{};
                    geom::toEcef(own, hitBodyFromCg, hitOffEcef);
                    for (int k = 0; k < 3; ++k) ev.contactEcef[k] = own.positionEcef[k] + hitOffEcef[k];
                    const double nRecBody[3] = {-0.4, -slapY * 0.9, -slapZ * 0.9};
                    geom::toEcef(own, nRecBody, ev.normalEcef);
                    // Equal-and-opposite impulse felt by receiver nose probe (~18 kg basket * slapSpeed)
                    const double jMag = std::clamp(38.0 * slapSpeed, 80.0, 550.0);
                    for (int k = 0; k < 3; ++k) ev.receiverImpulseEcefNs[k] = ev.normalEcef[k] * jMag;
                    ev.receiverArmBodyM[0] = hw->portFromOriginBodyM[0] - recCg[0];
                    ev.receiverArmBodyM[1] = hw->portFromOriginBodyM[1] - recCg[1];
                    ev.receiverArmBodyM[2] = hw->portFromOriginBodyM[2] - recCg[2];
                    ev.closingSpeedMs = impactSpeed;
                    ev.isBoomStrike = false;
                    ev.probeSheared = (impactSpeed > kDrogueRimShearSpeedMs);
                    pushRefuelImpactEvent(ev);
                }
            }

            if (errM < bestErrM) {
                bestErrM = errM;
                bestId = id;
                bestHw = hw;
                bestBind = recBind;
                bestDeltaBody[0] = deltaBody[0];
                bestDeltaBody[1] = deltaBody[1];
                bestDeltaBody[2] = deltaBody[2];
                RefuelRefusalReason evRef = RefuelRefusalReason::None;
                bestEval = evaluateRefuelContact(
                    env_, RefuelMethodV1::ProbeAndDrogue, own, *st, *hw,
                    pivotOriginBodyM_, tankerCgOriginM_, recCg, &evRef);
                bestEval.inContactBox = (errM <= kDrogueCaptureRadiusM);
            }
        }

        if (bestId == 0 || !bestHw) {
            lastEval_ = {};
            tipErrM_ = kNan;
            compatibleReceiver_ = false;
            refusalReason_ = nearestIncompatRefusal;
            actualRateKgS_ = 0.0;
            return;
        }

        compatibleReceiver_ = true;
        lastEval_ = bestEval;
        tipErrM_ = bestErrM;

        const bool probeReady = !bestBind.probeDamaged && (bestBind.probePosition01 >= 0.95);
        if (!probeReady) {
            refusalReason_ = RefuelRefusalReason::ProbeRetracted;
            actualRateKgS_ = 0.0;
            return;
        }

        const bool latchSpeedOk = std::isfinite(bestEval.relativeSpeedMs) &&
                                  bestEval.relativeSpeedMs <= std::min(env_.maxRelativeSpeedMs, kDrogueLatchMaxRelSpeedMs);

        const double bestChordLen = geom::norm3(bestDeltaBody);
        if (bestErrM > kDrogueCaptureRadiusM || bestChordLen > env_.drogueHoseLengthM + kDrogueMaxTautOverpullM - 0.05) {
            refusalReason_ = (bestErrM <= 4.0) ? RefuelRefusalReason::TipNotAligned
                                               : RefuelRefusalReason::OutOfMechanicalEnvelope;
            actualRateKgS_ = 0.0;
            return;
        }
        if (!latchSpeedOk) {
            refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
            actualRateKgS_ = 0.0;
            return;
        }
        if (!bestEval.headingOk) {
            refusalReason_ = RefuelRefusalReason::HeadingMismatch;
            actualRateKgS_ = 0.0;
            return;
        }

        // Extended probe physically traveled down the 32-in MA-2 conical funnel and reached the 8.5 cm
        // aluminum throat coupler bore at safe closure speed: toggle latches click shut cleanly (<= 8.5 cm, ZERO snap!).
        const double seatDelta[3] = {
            bestDeltaBody[0] - nodePos_[kHoseSegments][0],
            bestDeltaBody[1] - nodePos_[kHoseSegments][1],
            bestDeltaBody[2] - nodePos_[kHoseSegments][2]};
        for (int i = 1; i <= kHoseSegments; ++i) {
            const double u = static_cast<double>(i) / static_cast<double>(kHoseSegments);
            const double w = u * u;
            nodePos_[i][0] += seatDelta[0] * w;
            nodePos_[i][1] += seatDelta[1] * w;
            nodePos_[i][2] += seatDelta[2] * w;
        }
        nodeVel_[kHoseSegments][0] = nodeVel_[kHoseSegments][1] = nodeVel_[kHoseSegments][2] = 0.0;
        setDrogueTipFromRel(bestDeltaBody[0], bestDeltaBody[1], bestDeltaBody[2],
                            std::atan2(std::max(bestDeltaBody[2], 0.0), std::max(-bestDeltaBody[0], 0.5)));
        tipErrM_ = 0.0;
        state_ = RefuelStateV1::Contact;
        connectedReceiver_ = bestId;
        lastBreakaway_ = RefuelBreakawayReasonV1::None;
        refusalReason_ = RefuelRefusalReason::None;
        const double maxFlow = (bestHw->maxAcceptRateKgS > 0.0)
                                   ? std::min(commandedRateKgS_, bestHw->maxAcceptRateKgS)
                                   : commandedRateKgS_;
        demand_.active = true;
        demand_.receiver = connectedReceiver_;
        demand_.rateKgS = 0.45 * maxFlow;
        demand_.reserveFuelKg = reserveFuelKg_;
    }

    RefuelEnvelopeV1 env_;
    RefuelStateV1 state_ = RefuelStateV1::Stowed;
    RefuelMethodV1 activeMethod_ = RefuelMethodV1::FlyingBoom;
    RefuelBreakawayReasonV1 lastBreakaway_ = RefuelBreakawayReasonV1::None;
    RefuelRefusalReason refusalReason_ = RefuelRefusalReason::None;
    bool compatibleReceiver_ = false;

    double reserveFuelKg_ = 12000.0;
    double commandedRateKgS_ = 50.0;
    double actualRateKgS_ = 0.0;
    double totalTransferredKg_ = 0.0;
    double tankerFuelKg_ = kNan;
    double deployReadyAt_ = 0.0;
    double deployProgressPct_ = 0.0;
    double breakawayUntil_ = 0.0;
    double lastStepTimeS_ = kNan;

    // Real 2nd-order aerodynamic flying boom + ruddervator actuator state (zero instantaneous jumps!)
    double boomStowedLenM_ = 8.2;
    double boomMaxExtM_ = 6.1;
    double boomAzRad_ = 0.0;
    double boomElRad_ = kBoomStowedElRad;
    double boomAzRateRadS_ = 0.0;
    double boomElRateRadS_ = 0.0;
    double boomExtM_ = 0.0;
    double boomExtRateMs_ = 0.0;
    double boomAzInt_ = 0.0;
    double boomElInt_ = 0.0;
    double boomExtInt_ = 0.0;
    std::uint32_t lastTrackId_ = 0;
    double lastTrackAzRad_ = 0.0;
    double lastTrackElRad_ = 0.0;
    double lastTrackExtM_ = 0.0;
    double ruddervatorElevRad_ = 0.0;
    double ruddervatorRudRad_ = 0.0;
    int pdlUpDown_ = 0;
    int pdlFwdAft_ = 0;

    // Real 10-segment (11-node) Ro & Kamman lumped-mass flexible hose-and-drogue state
    double hosePayoutM_ = 0.0;
    double activeHoseLenM_ = 0.0;
    double hoseSagM_ = 0.0;
    double hoseSlackM_ = 0.0;
    double hoseTensionN_ = 0.0;
    double peakHoseTensionStepN_ = 0.0;
    double bowWaveLatM_ = 0.0;
    double bowWaveVertM_ = 0.0;
    double hoseMode1VertM_ = 0.0;
    double hoseMode1LatM_ = 0.0;
    double hoseMode2VertM_ = 0.0;
    double hoseMode2LatM_ = 0.0;
    double whipLatM_ = 0.0;
    double whipVertM_ = 0.0;
    double whipPhaseRad_ = 0.0;
    bool hoseWhipActive_ = false;
    double basketPitchRad_ = 0.0;
    double basketYawRad_ = 0.0;
    bool hoseInit_ = false;
    double nodePos_[kHoseNodes][3] = {};
    double nodeVel_[kHoseNodes][3] = {};
    std::uint32_t rimStrikeCount_ = 0;
    std::uint32_t boomStrikeCount_ = 0;
    double lastRimStrikeS_ = -1e9;
    double lastBoomStrikeS_ = -1e9;
    const sim::VehicleState* lastTankerState_ = nullptr;

    // Authoritative physical pivot and nozzle/basket tip exported to WorldTacticalOverlays (zero snap!)
    double pivotOriginBodyM_[3] = {-15.0, 0.0, 0.42};
    double tankerCgOriginM_[3] = {0.0, 0.0, 0.0};
    double tipOriginBodyM_[3] = {-23.0, 0.0, 1.3};
    double physicalLengthM_ = 8.2;
    double physicalAzRad_ = 0.0;
    double physicalElRad_ = kBoomStowedElRad;
    double tipErrM_ = kNan;

    std::uint32_t connectedReceiver_ = 0;
    RefuelGeometryEvalV1 lastEval_{};
    RefuelTransferDemand demand_{};
    Reason finished_ = Reason::None;
    bool selfEnded_ = false;
    double seaLevelTempK_ = 288.15;
    double seaLevelPressurePa_ = 101325.0;
};

} // namespace

const char* receptacleKindName(ReceptacleKind kind) noexcept {
    switch (kind) {
    case ReceptacleKind::None: return "none";
    case ReceptacleKind::FlyingBoomUarrsi: return "flying_boom_uarrsi";
    case ReceptacleKind::ProbeAndDrogue: return "probe_and_drogue";
    }
    return "none";
}

const char* refuelRefusalReasonName(RefuelRefusalReason reason) noexcept {
    switch (reason) {
    case RefuelRefusalReason::None: return "none";
    case RefuelRefusalReason::NoReceiverHardware: return "no_receiver_hardware";
    case RefuelRefusalReason::IncompatibleBoomToProbe: return "incompatible_boom_to_probe";
    case RefuelRefusalReason::IncompatibleDrogueToBoom: return "incompatible_drogue_to_boom";
    case RefuelRefusalReason::OutOfMechanicalEnvelope: return "out_of_mechanical_envelope";
    case RefuelRefusalReason::ExcessClosureRate: return "excess_closure_rate";
    case RefuelRefusalReason::HeadingMismatch: return "heading_mismatch";
    case RefuelRefusalReason::TipNotAligned: return "tip_not_aligned";
    case RefuelRefusalReason::ProbeRetracted: return "probe_retracted";
    }
    return "none";
}

bool aircraftHasFixedRefuelProbe(std::string_view aircraftOrType) noexcept {
    const std::string key = normalizeAircraftId(aircraftOrType);
    // Factual fixed external nose probes (non-retractable): J-10A, Mirage 2000, Dassault Rafale
    return key == "j10a" || key == "mirage2000" || key == "rafale";
}

const AircraftRefuelHardware* lookupRefuelHardware(std::string_view aircraftOrType) noexcept {
    const std::string key = normalizeAircraftId(aircraftOrType);
    if (key.empty()) return nullptr;
    for (const auto& entry : kFleetHardware) {
        if (key == entry.aircraftId) return &entry;
    }
    return nullptr;
}

const AircraftRefuelHardware* fleetRefuelHardwareTable() noexcept {
    return kFleetHardware.data();
}

std::size_t fleetRefuelHardwareCount() noexcept {
    return kFleetHardware.size();
}

bool refuelHardwareCompatible(RefuelMethodV1 tankerMethod, ReceptacleKind receiverKind) noexcept {
    return classifyHardwareCompatibility(tankerMethod, receiverKind) == RefuelRefusalReason::None;
}

RefuelRefusalReason classifyHardwareCompatibility(RefuelMethodV1 tankerMethod, ReceptacleKind receiverKind) noexcept {
    if (receiverKind == ReceptacleKind::None) return RefuelRefusalReason::NoReceiverHardware;
    if (tankerMethod == RefuelMethodV1::FlyingBoom) {
        return (receiverKind == ReceptacleKind::FlyingBoomUarrsi)
                   ? RefuelRefusalReason::None
                   : RefuelRefusalReason::IncompatibleBoomToProbe;
    }
    if (tankerMethod == RefuelMethodV1::ProbeAndDrogue) {
        return (receiverKind == ReceptacleKind::ProbeAndDrogue)
                   ? RefuelRefusalReason::None
                   : RefuelRefusalReason::IncompatibleDrogueToBoom;
    }
    return RefuelRefusalReason::NoReceiverHardware;
}

void tankerPivotFromOriginBodyM(std::string_view tankerAircraftOrType,
                                const RefuelEnvelopeV1& fallbackEnv,
                                double outBodyM[3]) noexcept {
    const std::string key = normalizeAircraftId(tankerAircraftOrType);
    if (key == "kc135r") {
        // Flush into kc135r.glb lower aft ventral tailcone (measured z_belly = -0.01 m at x = -15.0 m).
        outBodyM[0] = -14.8;
        outBodyM[1] = 0.0;
        outBodyM[2] = -0.06;
        return;
    }
    if (key == "kc46a") {
        // Flush into kc46a.glb lower aft ventral tailcone (measured z_belly = +0.24 m at x = -19.5 m).
        outBodyM[0] = -19.5;
        outBodyM[1] = 0.0;
        outBodyM[2] = 0.18;
        return;
    }
    outBodyM[0] = fallbackEnv.pivotBodyM[0];
    outBodyM[1] = fallbackEnv.pivotBodyM[1];
    outBodyM[2] = fallbackEnv.pivotBodyM[2];
}

void registerVehicleRefuelBinding(const sim::VehicleState* statePtr, const VehicleRefuelBinding& binding) {
    if (!statePtr) return;
    std::lock_guard<std::mutex> lock(bindingMutex());
    bindingMap()[statePtr] = binding;
}

void unregisterVehicleRefuelBinding(const sim::VehicleState* statePtr) noexcept {
    if (!statePtr) return;
    std::lock_guard<std::mutex> lock(bindingMutex());
    bindingMap().erase(statePtr);
}

bool lookupVehicleRefuelBinding(const sim::VehicleState* statePtr, VehicleRefuelBinding& out) {
    if (!statePtr) return false;
    std::lock_guard<std::mutex> lock(bindingMutex());
    const auto it = bindingMap().find(statePtr);
    if (it == bindingMap().end()) return false;
    out = it->second;
    return true;
}

HoseDrogueSolution solveHoseCatenary(double payoutM, double altitudeMslM, double airspeedMs) noexcept {
    return solveHoseCatenary(payoutM, altitudeMslM, airspeedMs, 288.15, 101325.0);
}

HoseDrogueSolution solveHoseCatenary(double payoutM, double altitudeMslM, double airspeedMs,
                                     double seaLevelTempK, double seaLevelPressurePa) noexcept {
    HoseDrogueSolution sol{};
    const double L = std::max(payoutM, 0.1);
    const double rho = refuelAirDensityKgM3(altitudeMslM, seaLevelTempK, seaLevelPressurePa);
    const double v = std::max(std::isfinite(airspeedMs) ? airspeedMs : 180.0, 35.0);
    const double q = 0.5 * rho * v * v;
    sol.dynamicPressurePa = q;

    // Stabilized NATO 32-in shuttlecock drogue basket (~38 kg, Cd*S ~ 0.28 m^2)
    // and fuel-filled flexible 3-in hose (~11.5 kg/m, d = 0.08 m).
    constexpr double kDrogueCdSM2 = 0.28;
    constexpr double kDrogueWeightN = 38.0 * kGravityMs2;
    constexpr double kHoseWeightPerMN = 11.5 * kGravityMs2;
    constexpr double kHoseSkinDragCoeff = 0.03;
    constexpr double kHoseDiamM = 0.08;

    const double dragDrogueN = q * kDrogueCdSM2;
    const double dragHoseTangN = 0.25 * q * kHoseSkinDragCoeff * geom::kPi * kHoseDiamM * L;
    const double tensionEffN = std::max(dragDrogueN + dragHoseTangN, 250.0);
    const double weightEffN = kDrogueWeightN + 0.5 * kHoseWeightPerMN * L;

    sol.tensionN = tensionEffN;
    sol.trailAngleRad = std::clamp(std::atan2(weightEffN, tensionEffN), 4.0 * kDegToRad, 55.0 * kDegToRad);
    sol.dropZM = L * std::sin(sol.trailAngleRad);
    sol.aftXM = L * std::cos(sol.trailAngleRad);
    // Classical parabolic catenary mid-span sag: dz_sag = w * L^2 / (8 * T)
    sol.catenarySagM = std::clamp((kHoseWeightPerMN * L * L) / (8.0 * tensionEffN), 0.02, 0.25 * L);
    return sol;
}

TankerWakeSample evaluateTankerWake(const sim::VehicleState& tanker,
                                    double tankerMassKg,
                                    double tankerWingspanM,
                                    const sim::VehicleState& receiver,
                                    double seaLevelTempK,
                                    double seaLevelPressurePa) noexcept {
    TankerWakeSample out{};
    if (tanker.onGround || tanker.crashed || tanker.diverged ||
        receiver.onGround || receiver.crashed || receiver.diverged) {
        return out;
    }
    const double b = std::clamp(tankerWingspanM, 20.0, 80.0);
    const double massKg = (std::isfinite(tankerMassKg) && tankerMassKg > 20000.0) ? tankerMassKg : 110000.0;
    const double tas = (std::isfinite(tanker.airspeedTrueMs) && tanker.airspeedTrueMs > 50.0)
                           ? tanker.airspeedTrueMs
                           : std::max(geom::norm3(tanker.velocityBodyMs), 100.0);

    const double dEcef[3] = {
        receiver.positionEcef[0] - tanker.positionEcef[0],
        receiver.positionEcef[1] - tanker.positionEcef[1],
        receiver.positionEcef[2] - tanker.positionEcef[2]};
    double dBody[3]{};
    geom::toBody(tanker, dEcef, dBody);

    const double xAft = -dBody[0];
    const double y = dBody[1];
    const double z = dBody[2]; // +z down in tanker body frame

    // Active from behind generator tail (~0.45 b) through full 1.5..6.0 wingspans wake zone, tapering cleanly to zero.
    const double minX = 0.45 * b;
    const double maxX = 6.2 * b;
    if (!(xAft > minX && xAft < maxX) || std::fabs(y) > 1.8 * b || std::fabs(z) > 1.2 * b) {
        return out;
    }

    // Smooth entry/exit envelope (full strength inside 1.5..6.0 b, realistic near-field taper 0.45..1.5 b).
    const double rampIn = std::clamp((xAft - minX) / (1.05 * b), 0.28, 1.0);
    const double rampOut = std::clamp((maxX - xAft) / (0.6 * b), 0.0, 1.0);
    const double decay = std::exp(-0.07 * (xAft / b));
    const double envWeight = rampIn * rampOut * decay;

    // Live U.S. Standard Atmosphere 1976 density anchored to (seaLevelTempK, seaLevelPressurePa) and
    // Kutta-Joukowski lifting circulation Gamma_0 = (n_z * m * g) / (rho * V * b_0) (Burnham & Hallock 1982).
    const double rho = refuelAirDensityKgM3(std::max(tanker.altitudeMslM, 0.0), seaLevelTempK, seaLevelPressurePa);
    const double nz = (std::isfinite(tanker.loadFactor) && tanker.loadFactor > 0.05)
                          ? std::clamp(tanker.loadFactor, 0.2, 3.0)
                          : 1.0;
    const double b0 = (geom::kPi * 0.25) * b; // Elliptic-loading vortex spacing
    const double gamma0 = (nz * massKg * kGravityMs2) / std::max(rho * tas * b0, 1.0);

    // Vortex pair self-induced downward descent over wake age t = xAft / tas.
    const double wakeAgeS = xAft / tas;
    const double sinkRateMs = gamma0 / (2.0 * geom::kPi * b0);
    const double zVortex = 0.5 + sinkRateMs * wakeAgeS; // Wing trailing edge (~0.5 m below CG) + descent
    const double rc0 = 0.052 * b0; // Published Burnham-Hallock initial core radius
    const double rc2 = rc0 * rc0 + 0.12 * wakeAgeS; // Viscous/turbulent core diffusion
    const double halfB0 = 0.5 * b0;

    auto inducedWz = [&](double yy, double zz) noexcept -> double {
        const double dyR = halfB0 - yy;
        const double dyL = halfB0 + yy;
        const double dz = zz - zVortex;
        const double rR2 = dyR * dyR + dz * dz + rc2;
        const double rL2 = dyL * dyL + dz * dz + rc2;
        return (gamma0 / (2.0 * geom::kPi)) * (dyR / rR2 + dyL / rL2);
    };
    auto inducedWy = [&](double yy, double zz) noexcept -> double {
        const double dyR = halfB0 - yy;
        const double dyL = halfB0 + yy;
        const double dz = zz - zVortex;
        const double rR2 = dyR * dyR + dz * dz + rc2;
        const double rL2 = dyL * dyL + dz * dz + rc2;
        return (gamma0 / (2.0 * geom::kPi)) * dz * (1.0 / rR2 - 1.0 / rL2);
    };

    // Scale induced field smoothly so boom/drogue receivers below the vortex sheet experience authentic 1.0-3.5 m/s
    // downwash while aircraft crossing 1.5..6 b near the vortex cores experience stronger downwash & roll shear.
    const double sheetScale = 0.55 * envWeight;
    const double wz = std::clamp(sheetScale * inducedWz(y, z), -4.0, 7.5);
    const double wy = std::clamp(sheetScale * inducedWy(y, z), -4.5, 4.5);
    // Spanwise downwash gradient dw/dy across receiver wing (~4 m span sample) drives vortex rolling moment.
    const double dwDy = sheetScale * (inducedWz(y + 2.0, z) - inducedWz(y - 2.0, z)) / 4.0;

    // Engine exhaust jetwash plume behind inboard wing-mounted nacelles (~0.17 * wingspan: ~6.8 m on KC-135R, ~8.1 m on KC-46A).
    const double sigmaJet = 1.4 + 0.065 * xAft;
    const double nacelleY = 0.17 * b;
    const double jetZ = z - 1.2;
    const double plume =
        std::exp(-((y - nacelleY) * (y - nacelleY) + jetZ * jetZ) / (2.0 * sigmaJet * sigmaJet)) +
        std::exp(-((y + nacelleY) * (y + nacelleY) + jetZ * jetZ) / (2.0 * sigmaJet * sigmaJet));
    const double jetAft = std::clamp(envWeight * 5.5 * plume / std::pow(1.0 + xAft / 35.0, 1.1), 0.0, 6.0);

    out.active = (std::fabs(wz) > 0.05 || std::fabs(wy) > 0.05 || jetAft > 0.05);
    if (!out.active) return out;

    out.downwashBodyMs = wz;
    out.sidewashBodyMs = wy;
    out.jetwashAftMs = jetAft;
    out.rollGradientRadS = std::clamp(dwDy, -0.45, 0.45);

    // Transform tanker body-frame wake airmass velocity (-jetAft, wy, wz) into ECEF then local NED.
    const double wakeBody[3] = {-jetAft, wy, wz};
    double wakeEcef[3]{};
    geom::toEcef(tanker, wakeBody, wakeEcef);
    const double sl = std::sin(receiver.latitudeRad), cl = std::cos(receiver.latitudeRad);
    const double so = std::sin(receiver.longitudeRad), co = std::cos(receiver.longitudeRad);
    out.downwashNedMs[0] = -sl * co * wakeEcef[0] - sl * so * wakeEcef[1] + cl * wakeEcef[2];
    out.downwashNedMs[1] = -so * wakeEcef[0] + co * wakeEcef[1];
    out.downwashNedMs[2] = -cl * co * wakeEcef[0] - cl * so * wakeEcef[1] - sl * wakeEcef[2];
    return out;
}

TankerWakeSample evaluateTankerWake(const sim::VehicleState& tanker,
                                    double tankerMassKg,
                                    double tankerWingspanM,
                                    const sim::VehicleState& receiver) noexcept {
    return evaluateTankerWake(tanker, tankerMassKg, tankerWingspanM, receiver, 288.15, 101325.0);
}

RefuelEnvelopeV1 envelopeOf(const Card& card) noexcept {
    RefuelEnvelopeV1 e;
    const int methodInt = static_cast<int>(std::lround(card.value("method", 0.0)));
    if (methodInt == 1) e.method = RefuelMethodV1::ProbeAndDrogue;
    else if (methodInt == 2) e.method = RefuelMethodV1::BoomAndDrogue;
    else e.method = RefuelMethodV1::FlyingBoom;

    e.pivotBodyM[0] = card.value("boom_pivot_x_m", -15.0);
    e.pivotBodyM[1] = card.value("boom_pivot_y_m", 0.0);
    e.pivotBodyM[2] = card.value("boom_pivot_z_m", 0.42);
    e.boomMinLengthM = std::max(1.0, card.value("boom_min_length_m", 8.2));
    e.boomMaxLengthM = std::max(e.boomMinLengthM + 0.5, card.value("boom_max_length_m", 14.3));
    e.boomAzLimitRad = std::clamp(card.value("boom_azimuth_limit_deg", 30.0), 1.0, 89.0) * kDegToRad;
    e.boomElMinRad = std::clamp(card.value("boom_elevation_min_deg", -50.0), -85.0, 0.0) * kDegToRad;
    e.boomElMaxRad = std::clamp(card.value("boom_elevation_max_deg", -18.0), e.boomElMinRad / kDegToRad, 0.0) * kDegToRad;
    e.drogueHoseLengthM = std::max(3.0, card.value("drogue_hose_length_m", 15.2));
    e.drogueDropZBodyM = card.value("drogue_drop_z_m", 3.6);
    e.drogueBoxHalfM[0] = std::max(0.45, card.value("drogue_box_x_m", 2.0));
    e.drogueBoxHalfM[1] = std::max(0.45, card.value("drogue_box_y_m", 1.8));
    e.drogueBoxHalfM[2] = std::max(0.45, card.value("drogue_box_z_m", 1.8));
    e.maxRelativeSpeedMs = std::max(0.1, card.value("max_relative_speed_ms", 1.5));
    e.minHeadingCos = std::cos(std::clamp(card.value("max_heading_mismatch_deg", 20.0), 1.0, 85.0) * kDegToRad);
    e.maxBoomRateKgS = std::max(0.0, card.value("max_transfer_rate_kg_s", 50.0));
    e.maxDrogueRateKgS = std::max(0.0, card.value("drogue_transfer_rate_kg_s", 0.0));
    e.deployTimeS = std::max(0.0, card.value("deploy_time_s", 5.0));
    e.breakawayCooldownS = std::max(0.0, card.value("breakaway_cooldown_s", 4.0));
    e.reserveFuelKg = std::max(0.0, card.value("reserve_fuel_kg", 12000.0));
    return e;
}

RefuelGeometryEvalV1 evaluateRefuelContact(const RefuelEnvelopeV1& envelope,
                                           RefuelMethodV1 method,
                                           const sim::VehicleState& tanker,
                                           const sim::VehicleState& receiver,
                                           const AircraftRefuelHardware& receiverHw,
                                           const double tankerPivotOriginM[3],
                                           const double tankerCgOriginM[3],
                                           const double receiverCgOriginM[3],
                                           RefuelRefusalReason* refusalOut) noexcept {
    RefuelGeometryEvalV1 out{};

    double deltaBody[3]{};
    computePivotAndPortDeltaBody(tanker, receiver, tankerPivotOriginM, tankerCgOriginM,
                                 receiverHw.portFromOriginBodyM, receiverCgOriginM, deltaBody);

    const double aft = -deltaBody[0];
    const double right = deltaBody[1];
    const double down = deltaBody[2];
    const double lengthM = std::sqrt(aft * aft + right * right + down * down);
    const double azRad = std::atan2(right, aft);
    const double elRad = std::atan2(-down, std::hypot(aft, right));

    out.boomLengthM = lengthM;
    out.boomAzRad = azRad;
    out.boomElRad = elRad;

    double vTanker[3]{}, vReceiver[3]{};
    geom::velocityEcef(tanker, vTanker);
    geom::velocityEcef(receiver, vReceiver);
    const double dv[3] = {vReceiver[0] - vTanker[0], vReceiver[1] - vTanker[1], vReceiver[2] - vTanker[2]};
    out.relativeSpeedMs = geom::norm3(dv);
    out.velocityOk = std::isfinite(out.relativeSpeedMs) && out.relativeSpeedMs <= envelope.maxRelativeSpeedMs;

    const double fwdBody[3] = {1.0, 0.0, 0.0};
    double fwdTanker[3]{}, fwdReceiver[3]{};
    geom::toEcef(tanker, fwdBody, fwdTanker);
    geom::toEcef(receiver, fwdBody, fwdReceiver);
    out.headingCos = geom::dot3(fwdTanker, fwdReceiver);
    out.headingOk = std::isfinite(out.headingCos) && out.headingCos >= envelope.minHeadingCos;

    // Strict hardware compatibility refusal!
    const RefuelRefusalReason hwRefusal = classifyHardwareCompatibility(method, receiverHw.kind);
    if (hwRefusal != RefuelRefusalReason::None) {
        out.inContactBox = false;
        if (refusalOut) *refusalOut = hwRefusal;
        return out;
    }

    if (method == RefuelMethodV1::ProbeAndDrogue) {
        const double tankerTas = (std::isfinite(tanker.airspeedTrueMs) && tanker.airspeedTrueMs > 20.0)
                                     ? tanker.airspeedTrueMs
                                     : std::max(geom::norm3(tanker.velocityBodyMs), 180.0);
        const auto cat = solveHoseCatenary(envelope.drogueHoseLengthM,
                                           std::isfinite(tanker.altitudeMslM) ? tanker.altitudeMslM : 0.0,
                                           tankerTas);
        const double dx = deltaBody[0] - (-cat.aftXM);
        const double dy = deltaBody[1];
        const double dz = deltaBody[2] - cat.dropZM;
        const double basketDist = std::sqrt(dx * dx + dy * dy + dz * dz);
        out.inContactBox = (aft > 1.0) && (basketDist <= kDrogueCaptureRadiusM ||
                           (lengthM <= envelope.drogueHoseLengthM + kDrogueMaxTautOverpullM &&
                            lengthM >= std::max(3.0, envelope.drogueHoseLengthM - kDrogueMaxPushInM) &&
                            std::fabs(azRad) <= kDrogueAzLimitRad &&
                            elRad >= kDrogueElMinRad && elRad <= kDrogueElMaxRad));
    } else {
        out.inContactBox = (aft > 0.0) &&
                           lengthM >= envelope.boomMinLengthM &&
                           lengthM <= envelope.boomMaxLengthM &&
                           std::fabs(azRad) <= envelope.boomAzLimitRad &&
                           elRad >= envelope.boomElMinRad &&
                           elRad <= envelope.boomElMaxRad;
    }

    if (refusalOut) {
        if (!out.inContactBox) *refusalOut = RefuelRefusalReason::OutOfMechanicalEnvelope;
        else if (!out.velocityOk) *refusalOut = RefuelRefusalReason::ExcessClosureRate;
        else if (!out.headingOk) *refusalOut = RefuelRefusalReason::HeadingMismatch;
        else *refusalOut = RefuelRefusalReason::None;
    }
    return out;
}

RefuelGeometryEvalV1 evaluateRefuelContact(const RefuelEnvelopeV1& envelope,
                                           RefuelMethodV1 method,
                                           const sim::VehicleState& tanker,
                                           const sim::VehicleState& receiver,
                                           double receptacleFwdM) noexcept {
    // Legacy analytic geometry helper: constructs a synthetic compatible port at {receptacleFwdM, 0, 0}
    // relative to CG with zero CG offsets so existing analytic unit tests remain source/behavior compatible.
    AircraftRefuelHardware synth{};
    synth.aircraftId = "synthetic";
    synth.kind = (method == RefuelMethodV1::ProbeAndDrogue)
                     ? ReceptacleKind::ProbeAndDrogue
                     : ReceptacleKind::FlyingBoomUarrsi;
    synth.portFromOriginBodyM[0] = receptacleFwdM;
    synth.portFromOriginBodyM[1] = 0.0;
    synth.portFromOriginBodyM[2] = 0.0;
    const double zeroCg[3] = {0.0, 0.0, 0.0};
    return evaluateRefuelContact(envelope, method, tanker, receiver, synth,
                                 envelope.pivotBodyM, zeroCg, zeroCg, nullptr);
}

namespace {
std::mutex& couplingForceMutex() {
    static std::mutex m;
    return m;
}
std::unordered_map<const sim::VehicleState*, RefuelCouplingForce>& couplingForceMap() {
    static std::unordered_map<const sim::VehicleState*, RefuelCouplingForce> map;
    return map;
}
std::mutex& impactEventMutex() {
    static std::mutex m;
    return m;
}
std::unordered_map<const sim::VehicleState*, std::vector<RefuelImpactEvent>>& impactEventMap() {
    static std::unordered_map<const sim::VehicleState*, std::vector<RefuelImpactEvent>> map;
    return map;
}
std::mutex& rigVisualMutex() {
    static std::mutex m;
    return m;
}
std::unordered_map<const sim::VehicleState*, RefuelRigVisualSnapshot>& rigVisualMap() {
    static std::unordered_map<const sim::VehicleState*, RefuelRigVisualSnapshot> map;
    return map;
}
} // namespace

void registerRefuelCouplingForce(const sim::VehicleState* tankerState, const RefuelCouplingForce& force) {
    if (!tankerState) return;
    std::lock_guard<std::mutex> lock(couplingForceMutex());
    if (!force.active) {
        couplingForceMap().erase(tankerState);
    } else {
        couplingForceMap()[tankerState] = force;
    }
}

void unregisterRefuelCouplingByTanker(const sim::VehicleState* tankerState) noexcept {
    if (!tankerState) return;
    std::lock_guard<std::mutex> lock(couplingForceMutex());
    couplingForceMap().erase(tankerState);
}

bool sumRefuelCouplingForReceiver(const sim::VehicleState* receiverState, RefuelCouplingForce& out) noexcept {
    out = RefuelCouplingForce{};
    if (!receiverState) return false;
    std::lock_guard<std::mutex> lock(couplingForceMutex());
    if (couplingForceMap().empty()) return false;
    double wSum = 0.0;
    for (const auto& [tankerPtr, f] : couplingForceMap()) {
        (void)tankerPtr;
        if (!f.active || f.receiverState != receiverState) continue;
        out.active = true;
        out.receiverState = receiverState;
        out.forceEcefN[0] += f.forceEcefN[0];
        out.forceEcefN[1] += f.forceEcefN[1];
        out.forceEcefN[2] += f.forceEcefN[2];
        out.tensionN += f.tensionN;
        const double w = std::max(f.tensionN, 1.0);
        out.armBodyM[0] += f.armBodyM[0] * w;
        out.armBodyM[1] += f.armBodyM[1] * w;
        out.armBodyM[2] += f.armBodyM[2] * w;
        wSum += w;
    }
    if (out.active && wSum > 0.0) {
        out.armBodyM[0] /= wSum;
        out.armBodyM[1] /= wSum;
        out.armBodyM[2] /= wSum;
    }
    return out.active;
}

bool lookupRefuelCouplingForTanker(const sim::VehicleState* tankerState, RefuelCouplingForce& out) noexcept {
    out = RefuelCouplingForce{};
    if (!tankerState) return false;
    std::lock_guard<std::mutex> lock(couplingForceMutex());
    const auto it = couplingForceMap().find(tankerState);
    if (it == couplingForceMap().end() || !it->second.active) return false;
    out = it->second;
    return true;
}

void pushRefuelImpactEvent(const RefuelImpactEvent& ev) {
    if (!ev.tankerState) return;
    std::lock_guard<std::mutex> lock(impactEventMutex());
    auto& vec = impactEventMap()[ev.tankerState];
    if (vec.size() < 16u) vec.push_back(ev);
}

void drainRefuelImpactEventsForTanker(const sim::VehicleState* tankerState, std::vector<RefuelImpactEvent>& out) {
    out.clear();
    if (!tankerState) return;
    std::lock_guard<std::mutex> lock(impactEventMutex());
    const auto it = impactEventMap().find(tankerState);
    if (it == impactEventMap().end()) return;
    out = std::move(it->second);
    impactEventMap().erase(it);
}

void registerRefuelRigVisual(const sim::VehicleState* tankerState, const RefuelRigVisualSnapshot& snap) {
    if (!tankerState) return;
    std::lock_guard<std::mutex> lock(rigVisualMutex());
    if (!snap.active) {
        rigVisualMap().erase(tankerState);
    } else {
        rigVisualMap()[tankerState] = snap;
    }
}

void unregisterRefuelRigVisual(const sim::VehicleState* tankerState) noexcept {
    if (!tankerState) return;
    std::lock_guard<std::mutex> lock(rigVisualMutex());
    rigVisualMap().erase(tankerState);
}

bool lookupRefuelRigVisual(const sim::VehicleState* tankerState, RefuelRigVisualSnapshot& out) noexcept {
    out = RefuelRigVisualSnapshot{};
    if (!tankerState) return false;
    std::lock_guard<std::mutex> lock(rigVisualMutex());
    const auto it = rigVisualMap().find(tankerState);
    if (it == rigVisualMap().end() || !it->second.active) return false;
    out = it->second;
    return true;
}

std::unique_ptr<Model> makeAerialRefuel(const Card& card, std::uint16_t count) {
    (void)count;
    if (card.family != Family::Refuel) return nullptr;
    return std::make_unique<AerialRefuelModel>(card);
}

} // namespace fsim::ms::refuel
