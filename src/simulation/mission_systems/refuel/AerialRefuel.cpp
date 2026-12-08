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

// Mechanical & aerodynamic actuator limits (real KC-135R / KC-46A flying boom and hose-drogue physics).
constexpr double kBoomStowedElRad = -6.0 * kDegToRad;    ///< Stowed boom tucked under aft ventral tailcone
constexpr double kBoomTrailElRad = -30.0 * kDegToRad;    ///< Nominal ready trail elevation (-30 deg)
constexpr double kBoomTrailExtM = 2.6;                   ///< Mid-stroke operational trail extension when Ready (~10.8 m total)
constexpr double kBoomMaxSlewRadS = 12.0 * kDegToRad;    ///< Ruddevator aerodynamic slew rate cap (12 deg/s)
constexpr double kBoomMaxExtRateMs = 1.2;                ///< Telescoping tube actuator rate cap (1.2 m/s)
constexpr double kBoomCaptureRadiusM = 0.35;             ///< Physical nozzle-to-UARRSI latch capture radius (m)
constexpr double kBoomLatchMaxRelSpeedMs = 0.80;         ///< Max relative closure speed for boom latch (m/s)
constexpr double kBoomBreakawayElRad = -18.0 * kDegToRad;

constexpr double kHoseReelRateMs = 1.5;                  ///< Hose-drum payout/retraction rate (~1.5 m/s)
constexpr double kDrogueCaptureRadiusM = 0.45;           ///< 32-in NATO MA-2 basket reception cone radius (m)
constexpr double kDrogueLatchMaxRelSpeedMs = 1.20;       ///< Safe probe-to-drogue stab closure cap (m/s)
constexpr double kDrogueAzLimitRad = 22.0 * kDegToRad;   ///< Lateral hose cone breakaway limit
constexpr double kDrogueElMinRad = -44.0 * kDegToRad;    ///< Lower hose cone breakaway limit
constexpr double kDrogueElMaxRad = -2.0 * kDegToRad;     ///< Upper hose cone breakaway limit
constexpr double kDrogueMaxPushInM = 4.0;                ///< Max hose reel take-up before hose whip/kink breakaway
constexpr double kDrogueMaxTautOverpullM = 0.55;         ///< Mechanical coupling disconnect when pulled taut past reel cushion (> capture radius)

// Complete 35-aircraft factual aerial refueling hardware table.
// All portFromOriginBodyM coordinates are in airframe model-origin body frame (+x fwd, +y right/starboard, +z down),
// verified against each aircraft's Hangar .glb vertex skin and published public technical references.
constexpr std::array<AircraftRefuelHardware, 35> kFleetHardware = {{
    // --- Flying Boom UARRSI Receptacle (12 aircraft) ---
    {"a10c", ReceptacleKind::FlyingBoomUarrsi, {6.35, 0.0, -1.31}, 32.0, 0.62, 17.60,
     "A-10C Thunderbolt II: forward nose dorsal centerline UARRSI receptacle ahead of windscreen"},
    {"b52h", ReceptacleKind::FlyingBoomUarrsi, {11.50, 0.0, -1.72}, 55.0, 1.35, 56.40,
     "B-52H Stratofortress: dorsal forward fuselage centerline UARRSI receptacle aft of flight deck"},
    {"c17a", ReceptacleKind::FlyingBoomUarrsi, {13.50, 0.0, -2.62}, 55.0, 2.20, 51.80,
     "C-17A Globemaster III: dorsal forward fuselage centerline UARRSI receptacle aft of flight deck"},
    {"e3g", ReceptacleKind::FlyingBoomUarrsi, {13.50, 0.0, -1.72}, 50.0, 1.75, 44.44,
     "E-3G Sentry: dorsal forward fuselage centerline UARRSI receptacle aft of flight deck"},
    {"e7a", ReceptacleKind::FlyingBoomUarrsi, {9.00, 0.0, -1.80}, 50.0, 1.70, 34.56,
     "E-7A Wedgetail: dorsal forward fuselage centerline UARRSI receptacle forward of MESA array"},
    {"ec130h", ReceptacleKind::FlyingBoomUarrsi, {7.00, 0.0, -1.24}, 42.0, 1.85, 40.42,
     "EC-130H Compass Call: dorsal forward fuselage centerline UARRSI receptacle above flight deck"},
    {"f15c", ReceptacleKind::FlyingBoomUarrsi, {1.85, -1.12, -0.68}, 45.0, 0.72, 13.05,
     "F-15C Eagle: port (left) wing-root glove UARRSI receptacle"},
    {"f16c", ReceptacleKind::FlyingBoomUarrsi, {-0.85, 0.0, -0.70}, 35.0, 0.58, 9.78,
     "F-16C Fighting Falcon: dorsal spine centerline UARRSI receptacle aft of canopy"},
    {"f22a", ReceptacleKind::FlyingBoomUarrsi, {-1.10, 0.0, -0.98}, 45.0, 0.72, 13.57,
     "F-22A Raptor: dorsal spine centerline UARRSI receptacle behind flush doors"},
    {"f35a", ReceptacleKind::FlyingBoomUarrsi, {-0.95, 0.0, -1.10}, 42.0, 0.68, 10.70,
     "F-35A Lightning II (CTOL): dorsal spine centerline UARRSI receptacle ONLY (no probe)"},
    {"kc46a", ReceptacleKind::FlyingBoomUarrsi, {16.50, 0.0, -3.20}, 55.0, 2.15, 47.58,
     "KC-46A Pegasus: flush forward dorsal centerline UARRSI receiver receptacle"},
    {"rc135w", ReceptacleKind::FlyingBoomUarrsi, {12.50, 0.0, -2.44}, 50.0, 1.75, 39.90,
     "RC-135W Rivet Joint: dorsal forward fuselage centerline UARRSI receptacle above flight deck"},

    // --- Probe-and-Drogue (9 aircraft, GLB-verified extended probe tips with >= +0.14 m MA-2 basket clearance) ---
    {"ea18g", ReceptacleKind::ProbeAndDrogue, {7.60, 0.95, -0.70}, 22.0, 0.68, 13.28,
     "EA-18G Growler: retractable starboard forward nose refueling probe"},
    {"fa18c", ReceptacleKind::ProbeAndDrogue, {6.90, 1.13, -0.68}, 22.0, 0.64, 12.01,
     "F/A-18C Hornet: retractable starboard forward nose refueling probe"},
    {"gripen", ReceptacleKind::ProbeAndDrogue, {4.85, -1.07, -0.72}, 18.0, 0.55, 8.82,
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
            state_ = RefuelStateV1::Stowed;
            boomAzRad_ = 0.0;
            boomElRad_ = kBoomStowedElRad;
            boomExtM_ = 0.0;
            hosePayoutM_ = 0.0;
            hoseSagM_ = 0.0;
            hoseSlackM_ = 0.0;
            bowWaveLatM_ = 0.0;
            bowWaveVertM_ = 0.0;
            deployProgressPct_ = 0.0;
            refusalReason_ = RefuelRefusalReason::None;
            compatibleReceiver_ = false;
            syncTipFromActuators();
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
                hoseSlackM_ = 0.0;
                bowWaveLatM_ = 0.0;
                bowWaveVertM_ = 0.0;
            } else {
                boomAzRad_ = 0.0;
                boomElRad_ = kBoomStowedElRad;
                boomExtM_ = 0.0;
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
                hoseSlackM_ = 0.0;
                bowWaveLatM_ = 0.0;
                bowWaveVertM_ = 0.0;
            } else {
                boomAzRad_ = 0.0;
                boomElRad_ = kBoomStowedElRad;
                boomExtM_ = 0.0;
            }
            if (effectiveDeployDurationS() <= 0.0) {
                state_ = RefuelStateV1::Ready;
                deployProgressPct_ = 100.0;
                if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
                    hosePayoutM_ = env_.drogueHoseLengthM;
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
        state_ = RefuelStateV1::Stowed;
        boomAzRad_ = 0.0;
        boomElRad_ = kBoomStowedElRad;
        boomExtM_ = 0.0;
        hosePayoutM_ = 0.0;
        hoseSagM_ = 0.0;
        hoseSlackM_ = 0.0;
        hoseTensionN_ = 0.0;
        bowWaveLatM_ = 0.0;
        bowWaveVertM_ = 0.0;
        basketInit_ = false;
        basketVel_[0] = basketVel_[1] = basketVel_[2] = 0.0;
        deployProgressPct_ = 0.0;
        syncTipFromActuators();
        finished_ = Reason::None;
    }

    void idle(double now) override {
        (void)now;
        if (state_ == RefuelStateV1::Contact) {
            lastBreakaway_ = RefuelBreakawayReasonV1::PayloadStopped;
        }
        disconnect();
        state_ = RefuelStateV1::Stowed;
        boomAzRad_ = 0.0;
        boomElRad_ = kBoomStowedElRad;
        boomExtM_ = 0.0;
        hosePayoutM_ = 0.0;
        hoseSagM_ = 0.0;
        hoseSlackM_ = 0.0;
        hoseTensionN_ = 0.0;
        bowWaveLatM_ = 0.0;
        bowWaveVertM_ = 0.0;
        basketInit_ = false;
        basketVel_[0] = basketVel_[1] = basketVel_[2] = 0.0;
        deployProgressPct_ = 0.0;
        syncTipFromActuators();
        selfEnded_ = false;
        finished_ = Reason::None;
    }

    ~AerialRefuelModel() override {
        if (lastTankerState_) {
            unregisterRefuelCouplingByTanker(lastTankerState_);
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
        }
        lastTankerState_ = &own;
        unregisterRefuelCouplingByTanker(&own);
        hoseTensionN_ = 0.0;
        double dt = 0.0;
        if (std::isfinite(lastStepTimeS_) && now >= lastStepTimeS_) {
            dt = std::clamp(now - lastStepTimeS_, 0.0, 0.5);
        }
        lastStepTimeS_ = now;

        // Resolve live tanker identity & CG-from-origin offset so pivot matches .glb tailcone to the millimeter.
        VehicleRefuelBinding tankerBind{};
        const bool haveTankerBind = lookupVehicleRefuelBinding(&own, tankerBind);
        if (haveTankerBind) {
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
            state_ = RefuelStateV1::Stowed;
            syncTipFromActuators();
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
                const auto cat = solveHoseCatenary(std::max(hosePayoutM_, 0.5), tankerAltM, tankerTas);
                hoseSagM_ = cat.catenarySagM;
                hoseSlackM_ = 0.0;
                const double pctLen = (env_.drogueHoseLengthM > 1e-3)
                                          ? (100.0 * hosePayoutM_ / env_.drogueHoseLengthM)
                                          : 100.0;
                const double dur = effectiveDeployDurationS();
                const double pctTime = (dur > 1e-3) ? (100.0 * (1.0 - std::max(0.0, deployReadyAt_ - now) / dur)) : 100.0;
                deployProgressPct_ = std::clamp(std::min(pctLen, pctTime), 0.0, 100.0);
                basketRel_[0] = -cat.aftXM;
                basketRel_[1] = bowWaveLatM_;
                basketRel_[2] = cat.dropZM + bowWaveVertM_;
                basketVel_[0] = basketVel_[1] = basketVel_[2] = 0.0;
                basketInit_ = true;
                hoseTensionN_ = cat.tensionN;
                setDrogueTipFromRel(basketRel_[0], basketRel_[1], basketRel_[2], cat.trailAngleRad);
                if (hosePayoutM_ >= env_.drogueHoseLengthM - 0.05 && now + 1e-9 >= deployReadyAt_) {
                    hosePayoutM_ = env_.drogueHoseLengthM;
                    state_ = RefuelStateV1::Ready;
                    deployProgressPct_ = 100.0;
                }
            } else {
                const double targetExt = std::min(kBoomTrailExtM, boomMaxExtM_);
                boomAzRad_ = moveToward(boomAzRad_, 0.0, kBoomMaxSlewRadS * dt);
                boomElRad_ = moveToward(boomElRad_, kBoomTrailElRad, kBoomMaxSlewRadS * dt);
                boomExtM_ = moveToward(boomExtM_, targetExt, kBoomMaxExtRateMs * dt);
                const double dur = effectiveDeployDurationS();
                const double pctTime = (dur > 1e-3) ? (100.0 * (1.0 - std::max(0.0, deployReadyAt_ - now) / dur)) : 100.0;
                const double angleFrac = std::clamp(
                    (boomElRad_ - kBoomStowedElRad) / std::min(-1e-3, kBoomTrailElRad - kBoomStowedElRad), 0.0, 1.0);
                deployProgressPct_ = std::clamp(std::min(pctTime, 100.0 * angleFrac), 0.0, 100.0);
                syncTipFromActuators();
                if (now + 1e-9 >= deployReadyAt_ && std::fabs(boomElRad_ - kBoomTrailElRad) <= 2.0 * kDegToRad) {
                    state_ = RefuelStateV1::Ready;
                    deployProgressPct_ = 100.0;
                }
            }
        } else if (state_ == RefuelStateV1::Breakaway) {
            if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
                hoseSlackM_ = 0.0;
                const auto cat = solveHoseCatenary(std::max(hosePayoutM_, 1.0), tankerAltM, tankerTas);
                hoseSagM_ = cat.catenarySagM;
                double eqRel[3]{};
                drogueEquilibriumRelPivotBody(own, cat, eqRel);
                stepBasketPendulum(dt, eqRel, cat, tankerTas, nullptr, 0.0, 0.0, nullptr);
                setDrogueTipFromRel(basketRel_[0], basketRel_[1], basketRel_[2], cat.trailAngleRad);
            } else {
                boomAzRad_ = moveToward(boomAzRad_, 0.0, kBoomMaxSlewRadS * dt);
                boomElRad_ = moveToward(boomElRad_, kBoomBreakawayElRad, kBoomMaxSlewRadS * dt);
                boomExtM_ = moveToward(boomExtM_, 0.0, kBoomMaxExtRateMs * dt);
                syncTipFromActuators();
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
            return;
        }

        std::uint32_t ids[256];
        const sim::VehicleState* states[256];
        const std::size_t n = scene.targets(ids, states, 256);

        if (activeMethod_ == RefuelMethodV1::FlyingBoom) {
            stepFlyingBoom(now, dt, own, scene, ids, states, n);
        } else {
            stepProbeAndDrogue(now, dt, own, tankerAltM, tankerTas, scene, ids, states, n);
        }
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

        // Additive honest mechanical, catenary, bow-wave, and hardware-refusal telemetry:
        out.push_back({"refusal_reason", static_cast<double>(refusalReason_), "enum"});
        out.push_back({"compatible_receiver", compatibleReceiver_ ? 1.0 : 0.0, "1"});
        out.push_back({"boom_ext_m", boomExtM_, "m"});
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
        out.push_back({"hose_sag_m", hoseSagM_, "m"});
        out.push_back({"hose_slack_m", hoseSlackM_, "m"});
        out.push_back({"hose_tension_n", hoseTensionN_, "N"});
        out.push_back({"bow_wave_lat_m", bowWaveLatM_, "m"});
        out.push_back({"bow_wave_vert_m", bowWaveVertM_, "m"});
    }

private:
    double effectiveDeployDurationS() const noexcept {
        if (activeMethod_ == RefuelMethodV1::ProbeAndDrogue) {
            return std::max(env_.deployTimeS, env_.drogueHoseLengthM / kHoseReelRateMs);
        }
        return env_.deployTimeS;
    }

    void disconnect() noexcept {
        connectedReceiver_ = 0;
        demand_ = {};
        actualRateKgS_ = 0.0;
        hoseSlackM_ = 0.0;
        hoseTensionN_ = 0.0;
        if (lastTankerState_) unregisterRefuelCouplingByTanker(lastTankerState_);
    }

    /// Integrate the 2nd-order hose-and-drogue basket pendulum ODE (mass m_b = 18 kg,
    /// aerodynamic drag + catenary gravity restoring stiffness, forebody bow-wave wash,
    /// and optional mechanical probe ball-socket latch compliance during Contact).
    /// Writes Newton's 3rd law hose/drogue reaction force ON the receiver (tanker body frame)
    /// into `outReceiverForceTankerBody` when `probeRelPivot` is non-null.
    void stepBasketPendulum(double dt, const double eqRel[3], const HoseDrogueSolution& cat,
                            double tankerTas, const double* probeRelPivot,
                            double bowForceLatN, double bowForceVertN,
                            double* outReceiverForceTankerBody) noexcept {
        if (!basketInit_) {
            basketRel_[0] = eqRel[0];
            basketRel_[1] = eqRel[1];
            basketRel_[2] = eqRel[2];
            basketVel_[0] = basketVel_[1] = basketVel_[2] = 0.0;
            basketInit_ = true;
        }
        const double L = std::max(hosePayoutM_, 2.0);
        const double baseT = std::max(cat.tensionN, 350.0);
        constexpr double kBasketMassKg = 18.0;
        // Transverse catenary-pendulum restoring stiffness (T/L) + quadratic aero damping
        const double kTrans = std::max(baseT / L, 35.0);
        const double cTrans = 2.0 * 0.62 * std::sqrt(kTrans * kBasketMassKg);
        // Longitudinal take-up reel stiffness (taut hose is stiff; slack push-in loop is compliant)
        const double kAxialTaut = 1800.0;
        const double kAxialSlack = 210.0;
        const double cAxial = 2.0 * 0.72 * std::sqrt(kAxialSlack * kBasketMassKg);
        // Mechanical ball-socket latch stiffness/damping when probe is seated inside reception cone
        constexpr double kLatch = 7200.0;
        constexpr double cLatch = 520.0;

        const double hStep = (dt > 0.0) ? dt : 0.0;
        const int nSub = (hStep > 0.0) ? std::max(4, static_cast<int>(std::ceil(hStep / 0.005))) : 1;
        const double subDt = hStep / static_cast<double>(nSub);

        double fRecSum[3] = {0.0, 0.0, 0.0};
        double lastTension = baseT;
        for (int s = 0; s < nSub; ++s) {
            const double dxEq = basketRel_[0] - eqRel[0];
            const double dyEq = basketRel_[1] - eqRel[1];
            const double dzEq = basketRel_[2] - eqRel[2];
            const double curLen = geom::norm3(basketRel_);
            const double overPull = std::max(0.0, curLen - hosePayoutM_);
            const double kAx = (dxEq < 0.0 || overPull > 0.0) ? kAxialTaut : kAxialSlack;

            // Hose + aerodynamic drag restoring force on basket (tanker body frame)
            double fHose[3] = {
                -kAx * dxEq - cAxial * basketVel_[0],
                -kTrans * dyEq - cTrans * basketVel_[1] + bowForceLatN,
                -kTrans * dzEq - cTrans * basketVel_[2] + bowForceVertN
            };
            if (overPull > 1e-4 && curLen > 1e-3) {
                const double extraT = 3600.0 * overPull;
                fHose[0] -= extraT * (basketRel_[0] / curLen);
                fHose[1] -= extraT * (basketRel_[1] / curLen);
                fHose[2] -= extraT * (basketRel_[2] / curLen);
            }
            // Add realistic high-speed aerodynamic buffeting damping proportional to TAS
            const double aeroDragDamp = 0.14 * std::clamp(tankerTas / 160.0, 0.4, 2.0);
            fHose[1] -= aeroDragDamp * basketVel_[1];
            fHose[2] -= aeroDragDamp * basketVel_[2];

            double fLatchOnBasket[3] = {0.0, 0.0, 0.0};
            if (probeRelPivot != nullptr) {
                const double ex = probeRelPivot[0] - basketRel_[0];
                const double ey = probeRelPivot[1] - basketRel_[1];
                const double ez = probeRelPivot[2] - basketRel_[2];
                fLatchOnBasket[0] = kLatch * ex - cLatch * basketVel_[0];
                fLatchOnBasket[1] = kLatch * ey - cLatch * basketVel_[1];
                fLatchOnBasket[2] = kLatch * ez - cLatch * basketVel_[2];
                // Newton's 3rd law: force on receiver is -fLatchOnBasket (the hose/drogue pull felt by the probe!)
                fRecSum[0] -= fLatchOnBasket[0];
                fRecSum[1] -= fLatchOnBasket[1];
                fRecSum[2] -= fLatchOnBasket[2];
                lastTension = std::clamp(baseT + geom::norm3(fHose), 0.0, 6500.0);
            } else {
                lastTension = std::clamp(baseT + 0.5 * geom::norm3(fHose), 0.0, 4500.0);
            }

            if (subDt > 0.0) {
                for (int k = 0; k < 3; ++k) {
                    const double acc = std::clamp((fHose[k] + fLatchOnBasket[k]) / kBasketMassKg, -250.0, 250.0);
                    basketVel_[k] = std::clamp(basketVel_[k] + acc * subDt, -25.0, 25.0);
                    basketRel_[k] += basketVel_[k] * subDt;
                }
            }
            // Enforce taut hose kinematic radius ceiling smoothly
            const double maxLen = hosePayoutM_ + kDrogueMaxTautOverpullM + 0.35;
            const double rNow = geom::norm3(basketRel_);
            if (rNow > maxLen && rNow > 1e-3) {
                const double sc = maxLen / rNow;
                for (int k = 0; k < 3; ++k) basketRel_[k] *= sc;
            }
            basketRel_[0] = std::min(basketRel_[0], -1.5);
        }
        hoseTensionN_ = lastTension;
        bowWaveLatM_ = basketRel_[1] - eqRel[1];
        bowWaveVertM_ = basketRel_[2] - eqRel[2];
        if (outReceiverForceTankerBody != nullptr) {
            const double invN = 1.0 / static_cast<double>(nSub);
            // Clamp total physical coupling force to realistic MA-2 shear coupling limit (5200 N)
            double fx = fRecSum[0] * invN;
            double fy = fRecSum[1] * invN;
            double fz = fRecSum[2] * invN;
            const double fMag = std::sqrt(fx * fx + fy * fy + fz * fz);
            if (fMag > 5200.0) {
                const double sc = 5200.0 / fMag;
                fx *= sc; fy *= sc; fz *= sc;
            }
            outReceiverForceTankerBody[0] = fx;
            outReceiverForceTankerBody[1] = fy;
            outReceiverForceTankerBody[2] = fz;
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
            const double len = std::max(hosePayoutM_, 0.5);
            const double drop = env_.drogueDropZBodyM * (len / std::max(env_.drogueHoseLengthM, 1.0));
            const double aft = std::sqrt(std::max(len * len - drop * drop, 0.25));
            setDrogueTipFromRel(-aft, bowWaveLatM_, drop + bowWaveVertM_, std::atan2(drop, aft));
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
                                 double cgOut[3]) const {
        VehicleRefuelBinding bind{};
        if (!lookupVehicleRefuelBinding(st, bind)) {
            hwOut = nullptr;
            cgOut[0] = cgOut[1] = cgOut[2] = 0.0;
            return false;
        }
        cgOut[0] = bind.cgFromOriginBodyM[0];
        cgOut[1] = bind.cgFromOriginBodyM[1];
        cgOut[2] = bind.cgFromOriginBodyM[2];
        hwOut = lookupRefuelHardware(bind.aircraftId);
        return true;
    }

    void stepFlyingBoom(double now, double dt, const sim::VehicleState& own, const Scene& scene,
                        const std::uint32_t* ids, const sim::VehicleState* const* states, std::size_t n) {
        hosePayoutM_ = 0.0;
        hoseSagM_ = 0.0;
        hoseSlackM_ = 0.0;
        bowWaveLatM_ = 0.0;
        bowWaveVertM_ = 0.0;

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
                return;
            }
            const AircraftRefuelHardware* recHw = nullptr;
            double recCg[3]{};
            if (!resolveReceiverHardware(recSt, recHw, recCg) || !recHw) {
                refusalReason_ = RefuelRefusalReason::NoReceiverHardware;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                syncTipFromActuators();
                return;
            }
            const RefuelRefusalReason hwRefusal = classifyHardwareCompatibility(RefuelMethodV1::FlyingBoom, recHw->kind);
            if (hwRefusal != RefuelRefusalReason::None) {
                refusalReason_ = hwRefusal;
                compatibleReceiver_ = false;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                syncTipFromActuators();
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
                // Clamp boom at its physical mechanical stops and trigger mechanical disconnect!
                boomAzRad_ = std::clamp(eval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad);
                boomElRad_ = std::clamp(eval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad);
                boomExtM_ = std::clamp(reqExt, 0.0, boomMaxExtM_);
                syncTipFromActuators();
                refusalReason_ = RefuelRefusalReason::OutOfMechanicalEnvelope;
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                return;
            }
            if (!eval.velocityOk) {
                refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                syncTipFromActuators();
                return;
            }
            if (!eval.headingOk) {
                refusalReason_ = RefuelRefusalReason::HeadingMismatch;
                triggerBreakaway(RefuelBreakawayReasonV1::HeadingMismatch, now);
                syncTipFromActuators();
                return;
            }

            // Coupled nozzle tracks receiver's real UARRSI receptacle strictly inside mechanical envelope & follow rate.
            const double maxCoupledSlew = 1.6 * kBoomMaxSlewRadS * std::max(dt, 1e-3);
            const double maxCoupledExt = 2.0 * kBoomMaxExtRateMs * std::max(dt, 1e-3);
            boomAzRad_ = moveToward(boomAzRad_, std::clamp(eval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad), maxCoupledSlew);
            boomElRad_ = moveToward(boomElRad_, std::clamp(eval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad), maxCoupledSlew);
            boomExtM_ = moveToward(boomExtM_, std::clamp(reqExt, 0.0, boomMaxExtM_), maxCoupledExt);
            syncTipFromActuators();

            double deltaBody[3]{};
            computePivotAndPortDeltaBody(own, *recSt, pivotOriginBodyM_, tankerCgOriginM_,
                                         recHw->portFromOriginBodyM, recCg, deltaBody);
            double tipRel[3]{};
            computeBoomTipRelPivot(boomStowedLenM_ + boomExtM_, boomAzRad_, boomElRad_, tipRel);
            const double errVec[3] = {deltaBody[0] - tipRel[0], deltaBody[1] - tipRel[1], deltaBody[2] - tipRel[2]};
            tipErrM_ = geom::norm3(errVec);
            if (tipErrM_ > 0.65) {
                // Toggle latches shear/disconnect if receiver pulls away faster than boom can follow.
                refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                return;
            }

            // Physical flying-boom gimbal & toggle-latch compliance force on receiver UARRSI receptacle:
            // Restoring pull whenever the receiver drifts against the boom nozzle + slight aerodynamic drag load.
            double fBoomTankerBody[3] = {
                -2600.0 * errVec[0] - 180.0,
                -2600.0 * errVec[1],
                -2600.0 * errVec[2]
            };
            const double fBoomMag = geom::norm3(fBoomTankerBody);
            if (fBoomMag > 4500.0) {
                const double sc = 4500.0 / fBoomMag;
                for (int k = 0; k < 3; ++k) fBoomTankerBody[k] *= sc;
            }
            hoseTensionN_ = std::min(fBoomMag, 4500.0);
            RefuelCouplingForce cf{};
            cf.active = true;
            cf.receiverState = recSt;
            geom::toEcef(own, fBoomTankerBody, cf.forceEcefN);
            cf.armBodyM[0] = recHw->portFromOriginBodyM[0] - recCg[0];
            cf.armBodyM[1] = recHw->portFromOriginBodyM[1] - recCg[1];
            cf.armBodyM[2] = recHw->portFromOriginBodyM[2] - recCg[2];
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
        // and refuse incompatible hardware explicitly without moving the boom toward incompatible craft.
        std::uint32_t trackId = 0;
        const sim::VehicleState* trackSt = nullptr;
        const AircraftRefuelHardware* trackHw = nullptr;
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
            const bool bound = resolveReceiverHardware(st, hw, recCg);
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
                continue; // Strictly refuse Boom-to-Probe and None pairings!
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
                trackCg[0] = recCg[0]; trackCg[1] = recCg[1]; trackCg[2] = recCg[2];
                trackEval = eval;
            }
        }

        if (!trackSt || !trackHw) {
            // No compatible boom receiver in tracking cone: smoothly return boom to standby trail.
            const double targetExt = std::min(kBoomTrailExtM, boomMaxExtM_);
            boomAzRad_ = moveToward(boomAzRad_, 0.0, kBoomMaxSlewRadS * dt);
            boomElRad_ = moveToward(boomElRad_, kBoomTrailElRad, kBoomMaxSlewRadS * dt);
            boomExtM_ = moveToward(boomExtM_, targetExt, kBoomMaxExtRateMs * dt);
            syncTipFromActuators();
            lastEval_ = {};
            tipErrM_ = kNan;
            compatibleReceiver_ = false;
            refusalReason_ = nearestIncompatRefusal;
            actualRateKgS_ = 0.0;
            return;
        }

        // Boomer physically slews ruddevators (<= 12 deg/s) and extends telescoping tube (<= 1.2 m/s)
        // toward the compatible receiver's real UARRSI receptacle inside mechanical limits.
        compatibleReceiver_ = true;
        lastEval_ = trackEval;

        const double cmdAz = std::clamp(trackEval.boomAzRad, -env_.boomAzLimitRad, env_.boomAzLimitRad);
        const double cmdEl = std::clamp(trackEval.boomElRad, env_.boomElMinRad, env_.boomElMaxRad);
        const bool inExtendZone =
            std::fabs(trackEval.boomAzRad) <= env_.boomAzLimitRad + 4.0 * kDegToRad &&
            trackEval.boomElRad >= env_.boomElMinRad - 4.0 * kDegToRad &&
            trackEval.boomElRad <= env_.boomElMaxRad + 4.0 * kDegToRad &&
            trackEval.boomLengthM <= env_.boomMaxLengthM + 2.5;
        const double cmdExt = inExtendZone
                                  ? std::clamp(trackEval.boomLengthM - boomStowedLenM_, 0.0, boomMaxExtM_)
                                  : std::min(kBoomTrailExtM, boomMaxExtM_);

        boomAzRad_ = moveToward(boomAzRad_, cmdAz, kBoomMaxSlewRadS * dt);
        boomElRad_ = moveToward(boomElRad_, cmdEl, kBoomMaxSlewRadS * dt);
        boomExtM_ = moveToward(boomExtM_, cmdExt, kBoomMaxExtRateMs * dt);
        syncTipFromActuators();

        double deltaBody[3]{};
        computePivotAndPortDeltaBody(own, *trackSt, pivotOriginBodyM_, tankerCgOriginM_,
                                     trackHw->portFromOriginBodyM, trackCg, deltaBody);
        double tipRel[3]{};
        computeBoomTipRelPivot(boomStowedLenM_ + boomExtM_, boomAzRad_, boomElRad_, tipRel);
        const double errVec[3] = {deltaBody[0] - tipRel[0], deltaBody[1] - tipRel[1], deltaBody[2] - tipRel[2]};
        tipErrM_ = geom::norm3(errVec);

        const bool latchSpeedOk = std::isfinite(trackEval.relativeSpeedMs) &&
                                  trackEval.relativeSpeedMs <= std::min(env_.maxRelativeSpeedMs, kBoomLatchMaxRelSpeedMs);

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

        // Physical nozzle arrived within 0.35 m and <= 0.80 m/s closure of real UARRSI receptacle: LATCH!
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
                            double tankerAltM, double tankerTas, const Scene& scene,
                            const std::uint32_t* ids, const sim::VehicleState* const* states, std::size_t n) {
        boomAzRad_ = 0.0;
        boomElRad_ = kBoomStowedElRad;
        boomExtM_ = 0.0;

        // Keep hose reeled out at full operational trail length during Ready / Contact.
        hosePayoutM_ = moveToward(hosePayoutM_, env_.drogueHoseLengthM, kHoseReelRateMs * dt);
        const HoseDrogueSolution cat = solveHoseCatenary(std::max(hosePayoutM_, 1.0), tankerAltM, tankerTas);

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
                hoseSagM_ = cat.catenarySagM;
                double eqRel[3]{};
                drogueEquilibriumRelPivotBody(own, cat, eqRel);
                setDrogueTipFromRel(eqRel[0], eqRel[1] + bowWaveLatM_, eqRel[2] + bowWaveVertM_, cat.trailAngleRad);
                return;
            }
            const AircraftRefuelHardware* recHw = nullptr;
            double recCg[3]{};
            if (!resolveReceiverHardware(recSt, recHw, recCg) || !recHw) {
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

            const double slackM = hosePayoutM_ - chordLen;
            const bool withinHoseEnvelope =
                (aft > 2.0) &&
                (chordLen <= hosePayoutM_ + kDrogueMaxTautOverpullM) &&
                (slackM <= kDrogueMaxPushInM) &&
                (std::fabs(azRad) <= kDrogueAzLimitRad) &&
                (elRad >= kDrogueElMinRad && elRad <= kDrogueElMaxRad);
            eval.inContactBox = withinHoseEnvelope;
            lastEval_ = eval;
            compatibleReceiver_ = true;

            if (!withinHoseEnvelope) {
                refusalReason_ = RefuelRefusalReason::OutOfMechanicalEnvelope;
                hoseSlackM_ = 0.0;
                hoseSagM_ = cat.catenarySagM;
                double eqRel[3]{};
                drogueEquilibriumRelPivotBody(own, cat, eqRel);
                setDrogueTipFromRel(eqRel[0], eqRel[1] + bowWaveLatM_, eqRel[2] + bowWaveVertM_, cat.trailAngleRad);
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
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

            // Genuine 2nd-order coupled basket dynamics: probe-in-basket ball-socket latch couples the
            // physical basket ODE to the receiver probe (ZERO instant snapping!) and applies Newton's 3rd law
            // hose-tension & drag reaction force back onto the receiver aircraft in World.
            hoseSlackM_ = std::clamp(slackM, 0.0, kDrogueMaxPushInM);
            hoseSagM_ = cat.catenarySagM + 0.38 * std::sqrt(hoseSlackM_ * std::max(chordLen, 1.0));
            double eqRel[3]{};
            drogueEquilibriumRelPivotBody(own, cat, eqRel);
            double fRecTankerBody[3] = {0.0, 0.0, 0.0};
            stepBasketPendulum(dt, eqRel, cat, tankerTas, deltaBody, 0.0, 0.0, fRecTankerBody);
            setDrogueTipFromRel(basketRel_[0], basketRel_[1], basketRel_[2],
                                std::atan2(std::max(basketRel_[2], 0.0), std::max(-basketRel_[0], 0.5)));
            const double latchErrVec[3] = {
                deltaBody[0] - basketRel_[0],
                deltaBody[1] - basketRel_[1],
                deltaBody[2] - basketRel_[2]};
            tipErrM_ = geom::norm3(latchErrVec);
            if (tipErrM_ > 0.70) {
                refusalReason_ = RefuelRefusalReason::ExcessClosureRate;
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                return;
            }
            RefuelCouplingForce cf{};
            cf.active = true;
            cf.receiverState = recSt;
            geom::toEcef(own, fRecTankerBody, cf.forceEcefN);
            cf.armBodyM[0] = recHw->portFromOriginBodyM[0] - recCg[0];
            cf.armBodyM[1] = recHw->portFromOriginBodyM[1] - recCg[1];
            cf.armBodyM[2] = recHw->portFromOriginBodyM[2] - recCg[2];
            cf.tensionN = hoseTensionN_;
            registerRefuelCouplingForce(&own, cf);
            refusalReason_ = RefuelRefusalReason::None;

            // Valve flow factor: seats at contact and reaches 100% flow across the 0.5-1.5 m push-in slack zone.
            const double valveOpen = std::clamp(0.45 + 0.55 * (hoseSlackM_ / 0.50), 0.45, 1.0);
            const double maxFlow = (recHw->maxAcceptRateKgS > 0.0)
                                       ? std::min(commandedRateKgS_, recHw->maxAcceptRateKgS)
                                       : commandedRateKgS_;
            demand_.active = true;
            demand_.receiver = connectedReceiver_;
            demand_.rateKgS = maxFlow * valveOpen;
            demand_.reserveFuelKg = reserveFuelKg_;
            return;
        }

        // State == Ready (Free-trailing flexible hose under gravity + freestream drag + bow-wave perturbation).
        hoseSlackM_ = 0.0;
        hoseSagM_ = cat.catenarySagM;

        double eqBasket[3]{};
        drogueEquilibriumRelPivotBody(own, cat, eqBasket);

        // Evaluate aerodynamic forebody bow-wave wash force at the LIVE basket position (not static eq!).
        const double curBasket[3] = {
            basketInit_ ? basketRel_[0] : eqBasket[0],
            basketInit_ ? basketRel_[1] : eqBasket[1],
            basketInit_ ? basketRel_[2] : eqBasket[2]};
        double targetBowLatM = 0.0;
        double targetBowVertM = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t id = ids[i];
            const sim::VehicleState* st = states[i];
            if (!st || id >= kDecoyIds || st->crashed || st->diverged) continue;
            if (scene.role(id) != Role::Aircraft) continue;

            const AircraftRefuelHardware* hw = nullptr;
            double recCg[3]{};
            resolveReceiverHardware(st, hw, recCg);
            const double noseRadM = hw ? hw->noseRadiusM : 0.65;
            // Nose radome tip sits forward of probe/cockpit along receiver centerline (+x_nose ~ +8 m for fighters).
            const double noseOriginBody[3] = {
                hw ? std::max(hw->portFromOriginBodyM[0] + 2.5, 4.0) : 6.0,
                0.0,
                0.0};
            double noseRelPivot[3]{};
            computePivotAndPortDeltaBody(own, *st, pivotOriginBodyM_, tankerCgOriginM_, noseOriginBody, recCg, noseRelPivot);

            const double dx = curBasket[0] - noseRelPivot[0];
            const double dy = curBasket[1] - noseRelPivot[1];
            const double dz = curBasket[2] - noseRelPivot[2];
            const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (r > 10.0 || dx < -2.5) continue;

            // 3-D Rankine half-body bow-wave radial wash pushes the light drogue basket away from the radome.
            const double rEff = std::max(r, std::max(noseRadM, 0.60));
            const double qScale = std::clamp(tankerTas / 200.0, 0.5, 1.4);
            const double mag = std::clamp(0.45 * std::pow(noseRadM / rEff, 2.2) * qScale, 0.0, 0.65);
            const double rTrans = std::hypot(dy, dz);
            if (rTrans > 0.08) {
                targetBowLatM += mag * (dy / rTrans);
                targetBowVertM += mag * (dz / rTrans) - 0.15 * mag; // slight nose upwash lift (-z up)
            } else {
                // Dead-on centerline radome push deflects basket slightly upward & outboard.
                targetBowLatM += 0.25 * mag;
                targetBowVertM -= 0.45 * mag;
            }
        }
        targetBowLatM = std::clamp(targetBowLatM, -0.75, 0.75);
        targetBowVertM = std::clamp(targetBowVertM, -0.75, 0.75);

        // Convert bow-wave equilibrium deflection into aerodynamic transverse force acting on the 2nd-order basket ODE.
        const double kTransRef = std::max(std::max(cat.tensionN, 350.0) / std::max(hosePayoutM_, 2.0), 35.0);
        stepBasketPendulum(dt, eqBasket, cat, tankerTas, nullptr,
                           kTransRef * targetBowLatM, kTransRef * targetBowVertM, nullptr);

        const double basketRel[3] = {basketRel_[0], basketRel_[1], basketRel_[2]};
        setDrogueTipFromRel(basketRel[0], basketRel[1], basketRel[2], cat.trailAngleRad);

        // Evaluate receivers for strict ProbeAndDrogue hardware compatibility and basket reception cone capture.
        std::uint32_t bestId = 0;
        const AircraftRefuelHardware* bestHw = nullptr;
        RefuelGeometryEvalV1 bestEval{};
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
            const bool bound = resolveReceiverHardware(st, hw, recCg);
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
                continue; // Strictly refuse Drogue-to-UARRSI (e.g. F-35A!) and None pairings!
            }

            if (errM < bestErrM) {
                bestErrM = errM;
                bestId = id;
                bestHw = hw;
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

        const bool latchSpeedOk = std::isfinite(bestEval.relativeSpeedMs) &&
                                  bestEval.relativeSpeedMs <= std::min(env_.maxRelativeSpeedMs, kDrogueLatchMaxRelSpeedMs);

        if (bestErrM > kDrogueCaptureRadiusM) {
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

        // Probe physically stabbed inside the 0.45 m drogue reception cone at safe closure speed: COUPLE!
        state_ = RefuelStateV1::Contact;
        connectedReceiver_ = bestId;
        lastBreakaway_ = RefuelBreakawayReasonV1::None;
        refusalReason_ = RefuelRefusalReason::None;
        const double maxFlow = (bestHw->maxAcceptRateKgS > 0.0)
                                   ? std::min(commandedRateKgS_, bestHw->maxAcceptRateKgS)
                                   : commandedRateKgS_;
        demand_.active = true;
        demand_.receiver = connectedReceiver_;
        demand_.rateKgS = 0.45 * maxFlow; // Ramps to 100% as receiver pushes into 0.5-1.5 m hose slack zone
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

    // Real physical boom actuator state (zero instantaneous jumps!)
    double boomStowedLenM_ = 8.2;
    double boomMaxExtM_ = 6.1;
    double boomAzRad_ = 0.0;
    double boomElRad_ = kBoomStowedElRad;
    double boomExtM_ = 0.0;

    // Real physical flexible hose-and-drogue 2nd-order pendulum ODE state
    double hosePayoutM_ = 0.0;
    double hoseSagM_ = 0.0;
    double hoseSlackM_ = 0.0;
    double hoseTensionN_ = 0.0;
    double bowWaveLatM_ = 0.0;
    double bowWaveVertM_ = 0.0;
    bool basketInit_ = false;
    double basketRel_[3] = {-18.0, 0.0, 4.0};
    double basketVel_[3] = {0.0, 0.0, 0.0};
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
    }
    return "none";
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
    HoseDrogueSolution sol{};
    const double L = std::max(payoutM, 0.1);
    const double rho = 1.225 * geom::densityRatio(std::max(altitudeMslM, 0.0));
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
                                    const sim::VehicleState& receiver) noexcept {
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

    // Active from behind tanker tail (~0.45 b) through full 1.5..6.0 wingspans wake zone, tapering cleanly to zero.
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

    const double rho = 1.225 * geom::densityRatio(std::max(tanker.altitudeMslM, 0.0));
    const double b0 = (geom::kPi * 0.25) * b; // Elliptic-loading vortex spacing
    const double gamma0 = (massKg * kGravityMs2) / std::max(rho * tas * b0, 1.0);

    // Vortex pair self-induced downward descent over wake age t = xAft / tas.
    const double wakeAgeS = xAft / tas;
    const double sinkRateMs = gamma0 / (2.0 * geom::kPi * b0);
    const double zVortex = 0.5 + sinkRateMs * wakeAgeS; // Wing trailing edge (~0.5 m below CG) + descent
    const double rc0 = 0.055 * b0;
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

    // Engine exhaust jetwash plume behind inboard/outboard nacelles (Gaussian spreading jet).
    const double sigmaJet = 1.4 + 0.065 * xAft;
    const double jetZ = z - 1.2;
    const double plume =
        std::exp(-((y - 6.8) * (y - 6.8) + jetZ * jetZ) / (2.0 * sigmaJet * sigmaJet)) +
        std::exp(-((y + 6.8) * (y + 6.8) + jetZ * jetZ) / (2.0 * sigmaJet * sigmaJet));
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
} // namespace

void registerRefuelCouplingForce(const sim::VehicleState* tankerState, const RefuelCouplingForce& force) {
    if (!tankerState) return;
    std::lock_guard<std::mutex> lock(couplingForceMutex());
    if (!force.active || !force.receiverState) {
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

std::unique_ptr<Model> makeAerialRefuel(const Card& card, std::uint16_t count) {
    (void)count;
    if (card.family != Family::Refuel) return nullptr;
    return std::make_unique<AerialRefuelModel>(card);
}

} // namespace fsim::ms::refuel
