#include "simulation/flight_control/ReleaseEnvelope.h"

#include "simulation/flight_control/Atmosphere.h"
#include "simulation/flight_control/Profile.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>

namespace fsim::control {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

struct StoresKey {
    const WorldView* world = nullptr;
    std::uint32_t vehicleId = 0;

    bool operator<(const StoresKey& o) const noexcept {
        if (world != o.world) return world < o.world;
        return vehicleId < o.vehicleId;
    }
};

std::mutex& storesMutex() noexcept {
    static std::mutex m;
    return m;
}

std::map<StoresKey, std::vector<StoreStationStatus>>& storesMap() {
    static std::map<StoresKey, std::vector<StoreStationStatus>> m;
    return m;
}

bool excludedByR9(const VehicleProfile* profile) noexcept {
    if (!profile) return false;
    const ApplicabilitySection& a = profile->applicability;
    return declares(a, Characteristic::ReleasableStores) && a.releasableStores == ReleasableStores::None;
}

} // namespace

const char* storeReleaseCategoryName(StoreReleaseCategory cat) noexcept {
    switch (cat) {
    case StoreReleaseCategory::AirToAirMissile: return "air_to_air_missile";
    case StoreReleaseCategory::AirToGroundBomb: return "air_to_ground_bomb";
    case StoreReleaseCategory::CruiseMissile: return "cruise_missile";
    case StoreReleaseCategory::FuelTankJettison: return "fuel_tank_jettison";
    case StoreReleaseCategory::Countermeasure: return "countermeasure";
    case StoreReleaseCategory::Custom: return "custom";
    }
    return "custom";
}

ReleaseEnvelopeBounds defaultReleaseEnvelope(StoreReleaseCategory category) noexcept {
    ReleaseEnvelopeBounds b{};
    switch (category) {
    case StoreReleaseCategory::AirToAirMissile:
        b.machMin = 0.25;
        b.machMax = 1.80;
        b.qbarMinPa = 2500.0;
        b.qbarMaxPa = 85000.0;
        b.nzMinG = -1.0;
        b.nzMaxG = 7.0;
        b.alphaMinRad = -8.0 * kDeg;
        b.alphaMaxRad = 22.0 * kDeg;
        b.betaMaxRad = 12.0 * kDeg;
        b.rollMaxRad = 135.0 * kDeg;
        b.pitchMinRad = -65.0 * kDeg;
        b.pitchMaxRad = 65.0 * kDeg;
        b.minAglM = 30.0;
        break;
    case StoreReleaseCategory::AirToGroundBomb:
        b.machMin = 0.30;
        b.machMax = 0.98;
        b.qbarMinPa = 3500.0;
        b.qbarMaxPa = 55000.0;
        b.nzMinG = 0.2;
        b.nzMaxG = 4.0;
        b.alphaMinRad = -4.0 * kDeg;
        b.alphaMaxRad = 14.0 * kDeg;
        b.betaMaxRad = 8.0 * kDeg;
        b.rollMaxRad = 60.0 * kDeg;
        b.pitchMinRad = -45.0 * kDeg;
        b.pitchMaxRad = 45.0 * kDeg;
        b.minAglM = 120.0;
        break;
    case StoreReleaseCategory::CruiseMissile:
        b.machMin = 0.40;
        b.machMax = 0.92;
        b.qbarMinPa = 4000.0;
        b.qbarMaxPa = 48000.0;
        b.nzMinG = 0.5;
        b.nzMaxG = 2.5;
        b.alphaMinRad = -3.0 * kDeg;
        b.alphaMaxRad = 10.0 * kDeg;
        b.betaMaxRad = 5.0 * kDeg;
        b.rollMaxRad = 30.0 * kDeg;
        b.pitchMinRad = -20.0 * kDeg;
        b.pitchMaxRad = 20.0 * kDeg;
        b.minAglM = 200.0;
        break;
    case StoreReleaseCategory::FuelTankJettison:
        b.machMin = 0.25;
        b.machMax = 0.88;
        b.qbarMinPa = 2500.0;
        b.qbarMaxPa = 42000.0;
        b.nzMinG = 0.5;
        b.nzMaxG = 2.0;
        b.alphaMinRad = -3.0 * kDeg;
        b.alphaMaxRad = 12.0 * kDeg;
        b.betaMaxRad = 6.0 * kDeg;
        b.rollMaxRad = 30.0 * kDeg;
        b.pitchMinRad = -25.0 * kDeg;
        b.pitchMaxRad = 25.0 * kDeg;
        b.minAglM = 150.0;
        break;
    case StoreReleaseCategory::Countermeasure:
        b.machMin = 0.0;
        b.machMax = 2.20;
        b.qbarMinPa = 0.0;
        b.qbarMaxPa = 110000.0;
        b.nzMinG = -3.0;
        b.nzMaxG = 9.0;
        b.alphaMinRad = -15.0 * kDeg;
        b.alphaMaxRad = 35.0 * kDeg;
        b.betaMaxRad = 25.0 * kDeg;
        b.rollMaxRad = 180.0 * kDeg;
        b.pitchMinRad = -85.0 * kDeg;
        b.pitchMaxRad = 85.0 * kDeg;
        b.minAglM = 15.0;
        break;
    case StoreReleaseCategory::Custom:
    default:
        break;
    }
    return b;
}

ReleaseEnvelopeResult evaluateReleaseEnvelope(const sim::VehicleState& state,
                                              const ReleaseEnvelopeBounds& bounds,
                                              const VehicleProfile* profile) noexcept {
    ReleaseEnvelopeResult res{};
    const double sos = std::max(isa::speedOfSound(state.altitudeMslM), 1.0);
    const double rho = isa::kSeaLevelDensity * isa::densityRatio(state.altitudeMslM);
    res.mach = (std::isfinite(state.mach) && state.mach > 0.0) ? state.mach : (state.airspeedTrueMs / sos);
    res.qbarPa = 0.5 * rho * state.airspeedTrueMs * state.airspeedTrueMs;
    res.nzG = state.loadFactor;
    res.alphaRad = state.alphaRad;
    res.betaRad = state.betaRad;
    res.rollRad = state.eulerRad[0];
    res.pitchRad = state.eulerRad[1];
    res.aglM = state.altitudeAglM;

    if (excludedByR9(profile)) {
        res.allowed = false;
        res.reason = Reason::NotSupported;
        res.violations = kRelViolationNotSupportedR9;
        res.summary = "aircraft does not support releasable stores (R9)";
        return res;
    }

    auto addViolation = [&](std::uint32_t bit, Constraint c, const char* text) {
        res.violations |= bit;
        if (res.primaryConstraint == Constraint::None) res.primaryConstraint = c;
        if (!res.summary.empty()) res.summary += "; ";
        res.summary += text;
    };

    if (bounds.requireAirborne && state.onGround) {
        res.violations |= kRelViolationWeightOnWheels;
        res.reason = Reason::OnGround;
        res.summary = "weight-on-wheels release interlock active";
        res.allowed = false;
        return res;
    }

    if (res.mach < bounds.machMin) addViolation(kRelViolationMachLow, Constraint::MinAirspeed, "Mach below release minimum");
    if (res.mach > bounds.machMax) addViolation(kRelViolationMachHigh, Constraint::MaxAirspeed, "Mach above release maximum");
    if (res.qbarPa < bounds.qbarMinPa) addViolation(kRelViolationQbarLow, Constraint::MinAirspeed, "dynamic pressure below minimum");
    if (res.qbarPa > bounds.qbarMaxPa) addViolation(kRelViolationQbarHigh, Constraint::MaxAirspeed, "dynamic pressure above maximum");
    if (res.nzG < bounds.nzMinG) addViolation(kRelViolationNzLow, Constraint::MinAcceleration, "normal load factor below minimum");
    if (res.nzG > bounds.nzMaxG) addViolation(kRelViolationNzHigh, Constraint::MaxAcceleration, "normal load factor above maximum");
    if (res.alphaRad < bounds.alphaMinRad) addViolation(kRelViolationAlphaLow, Constraint::MaxOrientation, "angle of attack below minimum");
    if (res.alphaRad > bounds.alphaMaxRad) addViolation(kRelViolationAlphaHigh, Constraint::MaxOrientation, "angle of attack above maximum");
    if (std::abs(res.betaRad) > bounds.betaMaxRad) addViolation(kRelViolationBetaHigh, Constraint::MaxOrientation, "sideslip exceeds limit");
    if (std::abs(res.rollRad) > bounds.rollMaxRad) addViolation(kRelViolationRollHigh, Constraint::MaxOrientation, "bank angle exceeds release limit");
    if (res.pitchRad < bounds.pitchMinRad || res.pitchRad > bounds.pitchMaxRad) {
        addViolation(kRelViolationPitchOutOfRange, Constraint::MaxOrientation, "pitch angle outside release limits");
    }
    if (res.aglM < bounds.minAglM) addViolation(kRelViolationAglLow, Constraint::MinAltitude, "AGL below safe release floor");

    if (res.violations != kRelViolationNone) {
        res.allowed = false;
        res.reason = Reason::PerformanceLimit;
        return res;
    }

    res.allowed = true;
    res.reason = Reason::None;
    res.summary = "within release envelope";
    return res;
}

VehicleStoresSnapshot summarizeStores(const std::vector<StoreStationStatus>& stations,
                                      const VehicleProfile* profile) {
    VehicleStoresSnapshot snap{};
    snap.supportedR9 = !excludedByR9(profile);
    if (!snap.supportedR9) return snap;
    snap.stations = stations;
    for (const StoreStationStatus& st : stations) {
        const double m = st.currentMassKg();
        snap.totalStoresMassKg += m;
        snap.totalDragIndex += st.dragIndex * (st.quantityRemaining > 0 ? 1.0 : 0.25);
        snap.lateralAsymmetryKgM += m * st.lateralArmM;
        snap.totalReleasableCount += st.quantityRemaining;
        if (st.armed && !st.faulted && st.quantityRemaining > 0) ++snap.armedStationCount;
    }
    return snap;
}

ReleaseEnvelopeResult checkStationRelease(const std::vector<StoreStationStatus>& stations,
                                          std::uint32_t stationId,
                                          const sim::VehicleState& state,
                                          const VehicleProfile* profile) {
    if (excludedByR9(profile)) {
        return evaluateReleaseEnvelope(state, ReleaseEnvelopeBounds{}, profile);
    }
    for (const StoreStationStatus& st : stations) {
        if (st.stationId != stationId) continue;
        if (st.faulted || !st.armed || st.quantityRemaining == 0) {
            ReleaseEnvelopeResult res = evaluateReleaseEnvelope(state, st.envelope, profile);
            res.allowed = false;
            res.reason = Reason::Unavailable;
            res.violations |= kRelViolationStoreUnavailable;
            res.summary = st.faulted ? "station faulted" : (!st.armed ? "station not armed" : "station empty");
            return res;
        }
        return evaluateReleaseEnvelope(state, st.envelope, profile);
    }
    ReleaseEnvelopeResult miss{};
    miss.allowed = false;
    miss.reason = Reason::InvalidParameter;
    miss.violations = kRelViolationStoreUnavailable;
    miss.summary = "unknown store station";
    return miss;
}

StoreReleaseOutcome releaseFromStation(std::vector<StoreStationStatus>& stations,
                                       std::uint32_t stationId,
                                       const sim::VehicleState& state,
                                       const VehicleProfile* profile,
                                       std::uint32_t count) {
    StoreReleaseOutcome out{};
    out.stationId = stationId;
    out.envelope = checkStationRelease(stations, stationId, state, profile);
    if (!out.envelope.allowed || count == 0) return out;
    for (StoreStationStatus& st : stations) {
        if (st.stationId != stationId) continue;
        const std::uint32_t take = std::min(count, st.quantityRemaining);
        st.quantityRemaining -= take;
        out.released = take > 0;
        out.releasedCount = take;
        out.releasedMassKg = static_cast<double>(take) * st.unitMassKg;
        return out;
    }
    return out;
}

void setVehicleStores(const WorldView* world, std::uint32_t vehicleId,
                      std::vector<StoreStationStatus> stations) {
    std::lock_guard<std::mutex> lock(storesMutex());
    storesMap()[StoresKey{world, vehicleId}] = std::move(stations);
}

VehicleStoresSnapshot vehicleStores(const WorldView* world, std::uint32_t vehicleId,
                                    const VehicleProfile* profile) {
    std::vector<StoreStationStatus> copy;
    {
        std::lock_guard<std::mutex> lock(storesMutex());
        const auto& m = storesMap();
        if (const auto it = m.find(StoresKey{world, vehicleId}); it != m.end()) copy = it->second;
        else if (world != nullptr) {
            if (const auto fb = m.find(StoresKey{nullptr, vehicleId}); fb != m.end()) copy = fb->second;
        }
    }
    return summarizeStores(copy, profile);
}

StoreReleaseOutcome releaseVehicleStore(const WorldView* world, std::uint32_t vehicleId,
                                        std::uint32_t stationId, const sim::VehicleState& state,
                                        const VehicleProfile* profile,
                                        std::uint32_t count) {
    std::lock_guard<std::mutex> lock(storesMutex());
    auto& m = storesMap();
    auto it = m.find(StoresKey{world, vehicleId});
    if (it == m.end() && world != nullptr) it = m.find(StoresKey{nullptr, vehicleId});
    if (it == m.end()) {
        StoreReleaseOutcome out{};
        out.stationId = stationId;
        out.envelope = checkStationRelease({}, stationId, state, profile);
        return out;
    }
    return releaseFromStation(it->second, stationId, state, profile, count);
}

void clearVehicleStores(const WorldView* world, std::uint32_t vehicleId) noexcept {
    std::lock_guard<std::mutex> lock(storesMutex());
    storesMap().erase(StoresKey{world, vehicleId});
}

} // namespace fsim::control
