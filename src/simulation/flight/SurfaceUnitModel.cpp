#include "simulation/flight/SurfaceUnitModel.h"

#include "foundation/core/Geodesy.h"
#include "foundation/core/Log.h"
#include "foundation/core/Units.h"
#include "simulation/flight/Attitude.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace fsim::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84E2 = 0.0066943799901413165;

void geodeticToEcef(double latRad, double lonRad, double altMslM, double out[3]) noexcept {
    const double sl = std::sin(latRad), cl = std::cos(latRad);
    const double so = std::sin(lonRad), co = std::cos(lonRad);
    const double N = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sl * sl);
    out[0] = (N + altMslM) * cl * co;
    out[1] = (N + altMslM) * cl * so;
    out[2] = (N * (1.0 - kWgs84E2) + altMslM) * sl;
}

/// Compute row-major body->ECEF matrix R and passive ECEF->body quaternion q=(w,x,y,z)
/// matching JSBSim / core::attitude::bodyToEcefFromQuaternion conventions exactly.
void bodyToEcefAndQuatFromEuler(double latRad, double lonRad, double rollRad, double pitchRad, double yawRad,
                                double R[9], double q[4]) noexcept {
    const double sl = std::sin(latRad), cl = std::cos(latRad);
    const double so = std::sin(lonRad), co = std::cos(lonRad);
    const double n2e[3][3] = {
        {-sl * co, -so, -cl * co},
        {-sl * so,  co, -cl * so},
        {      cl, 0.0,      -sl},
    };
    const double cr = std::cos(rollRad), sr = std::sin(rollRad);
    const double cp = std::cos(pitchRad), sp = std::sin(pitchRad);
    const double cy = std::cos(yawRad), sy = std::sin(yawRad);
    const double b2n[3][3] = {
        {cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy},
        {cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy},
        {    -sp,                sr * cp,                cr * cp},
    };
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            R[3 * r + c] = n2e[r][0] * b2n[0][c] + n2e[r][1] * b2n[1][c] + n2e[r][2] * b2n[2][c];
        }
    }
    // M = R^T is passive ECEF -> body.
    const double m00 = R[0], m01 = R[3], m02 = R[6];
    const double m10 = R[1], m11 = R[4], m12 = R[7];
    const double m20 = R[2], m21 = R[5], m22 = R[8];
    const double tr = m00 + m11 + m22;
    if (tr > 0.0) {
        const double s = 2.0 * std::sqrt(tr + 1.0);
        q[0] = 0.25 * s;
        q[1] = (m12 - m21) / s;
        q[2] = (m20 - m02) / s;
        q[3] = (m01 - m10) / s;
    } else if (m00 > m11 && m00 > m22) {
        const double s = 2.0 * std::sqrt(std::max(1e-18, 1.0 + m00 - m11 - m22));
        q[0] = (m12 - m21) / s;
        q[1] = 0.25 * s;
        q[2] = (m01 + m10) / s;
        q[3] = (m02 + m20) / s;
    } else if (m11 > m22) {
        const double s = 2.0 * std::sqrt(std::max(1e-18, 1.0 + m11 - m00 - m22));
        q[0] = (m20 - m02) / s;
        q[1] = (m01 + m10) / s;
        q[2] = 0.25 * s;
        q[3] = (m12 + m21) / s;
    } else {
        const double s = 2.0 * std::sqrt(std::max(1e-18, 1.0 + m22 - m00 - m11));
        q[0] = (m01 - m10) / s;
        q[1] = (m02 + m20) / s;
        q[2] = (m12 + m21) / s;
        q[3] = 0.25 * s;
    }
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n > 0.0) {
        for (int k = 0; k < 4; ++k) q[k] /= n;
    }
}

std::string normalizeUnit(std::string_view raw) {
    std::string out;
    out.reserve(raw.size());
    for (char c : raw) {
        if (c >= 'A' && c <= 'Z') out.push_back(static_cast<char>(c - 'A' + 'a'));
        else if (c == '-') out.push_back('_');
        else out.push_back(c);
    }
    return out;
}

} // namespace

bool SurfaceUnitSpec::lookup(std::string_view unitName, SurfaceUnitSpec& out) noexcept {
    const std::string key = normalizeUnit(unitName);
    if (key == "ddg_burke" || key == "ddg51" || key == "arleigh_burke") {
        // Arleigh Burke Flight IIA DDG-51 class guided-missile destroyer
        out = SurfaceUnitSpec{};
        out.id = "ddg_burke";
        out.isShip = true;
        out.lengthM = 155.3;
        out.beamM = 20.1;
        out.heightM = 24.0;
        out.cgAboveSurfaceM = 5.0;
        out.massKg = 9200000.0;
        out.fuelCapacityKg = 1400000.0;
        out.maxSpeedMs = 16.0; // ~31 kt
        out.maxTurnRateRadS = 2.6 * units::kDegreesToRadians;
        out.accelTimeConstS = 26.0;
        out.rcsBowM2 = 2400.0;
        out.rcsBroadsideM2 = 7500.0;
        out.hullTntKillKg = 340.0; // ~1.5-2 Harpoon/YJ-12 SAP hits or 1 GBU-31 direct hit
        out.vlsClearanceM = 14.0;
        out.thermalSignatureWSr = 18000.0;
        return true;
    }
    if (key == "ddg_055" || key == "type055" || key == "renhai") {
        // PLAN Type 055 Renhai-class guided-missile cruiser / large destroyer
        out = SurfaceUnitSpec{};
        out.id = "ddg_055";
        out.isShip = true;
        out.lengthM = 180.0;
        out.beamM = 20.4;
        out.heightM = 27.0;
        out.cgAboveSurfaceM = 5.5;
        out.massKg = 12500000.0;
        out.fuelCapacityKg = 1800000.0;
        out.maxSpeedMs = 16.5; // ~32 kt
        out.maxTurnRateRadS = 2.3 * units::kDegreesToRadians;
        out.accelTimeConstS = 30.0;
        out.rcsBowM2 = 2100.0; // faceted stealth tumblehome superstructure
        out.rcsBroadsideM2 = 6800.0;
        out.hullTntKillKg = 420.0;
        out.vlsClearanceM = 15.0;
        out.thermalSignatureWSr = 21000.0;
        return true;
    }
    if (key == "sam_s400" || key == "s400" || key == "sam_hq9" || key == "hq9_battery") {
        // S-400 Triumf / HQ-9B long-range mobile SAM radar & TELAR battery
        out = SurfaceUnitSpec{};
        out.id = "sam_s400";
        out.isShip = false;
        out.lengthM = 22.0;
        out.beamM = 12.0;
        out.heightM = 11.0; // raised 92N6E mast + 5P85TE2 tubes
        out.cgAboveSurfaceM = 3.2;
        out.massKg = 84000.0;
        out.fuelCapacityKg = 1800.0;
        out.maxSpeedMs = 12.0; // road relocation up to ~43 km/h when ordered
        out.maxTurnRateRadS = 8.0 * units::kDegreesToRadians;
        out.accelTimeConstS = 6.0;
        out.rcsBowM2 = 30.0;
        out.rcsBroadsideM2 = 58.0;
        out.hullTntKillKg = 38.0; // 1 AGM-88E (66 kg blast-frag) or GBU-31/12 destroys radar/TELAR
        out.vlsClearanceM = 14.0;
        out.thermalSignatureWSr = 3200.0;
        return true;
    }
    if (key == "sam_patriot" || key == "patriot" || key == "mim104") {
        // MIM-104 Patriot AN/MPQ-65 phased-array radar & M901 launcher battery
        out = SurfaceUnitSpec{};
        out.id = "sam_patriot";
        out.isShip = false;
        out.lengthM = 20.0;
        out.beamM = 11.0;
        out.heightM = 8.5;
        out.cgAboveSurfaceM = 2.8;
        out.massKg = 68000.0;
        out.fuelCapacityKg = 1400.0;
        out.maxSpeedMs = 10.0;
        out.maxTurnRateRadS = 8.0 * units::kDegreesToRadians;
        out.accelTimeConstS = 6.0;
        out.rcsBowM2 = 26.0;
        out.rcsBroadsideM2 = 48.0;
        out.hullTntKillKg = 35.0;
        out.vlsClearanceM = 13.0;
        out.thermalSignatureWSr = 2800.0;
        return true;
    }
    return false;
}

SurfaceUnitModel::SurfaceUnitModel(double dt, std::shared_ptr<GroundProvider> ground)
    : dt_(dt > 0.0 ? dt : 1.0 / 120.0), ground_(std::move(ground)) {}

double SurfaceUnitModel::sampleSurfaceHeightM(double latRad, double lonRad) const noexcept {
    if (spec_.isShip) return 0.0; // open ocean calm sea level datum
    if (!ground_) return 0.0;
    const double h = ground_->pointHeightAboveEllipsoidM(latRad, lonRad);
    return std::isfinite(h) ? h : 0.0;
}

bool SurfaceUnitModel::load(const AircraftSpec& aircraft, const InitialConditions& ic) {
    if (!SurfaceUnitSpec::lookup(aircraft.name, spec_)) {
        LOG_ERROR("sim") << "SurfaceUnitModel: unknown surface unit '" << aircraft.name << "'";
        loaded_ = false;
        return false;
    }
    loaded_ = true;
    return reset(ic);
}

bool SurfaceUnitModel::reset(const InitialConditions& ic) {
    if (!loaded_) return false;
    simTime_ = 0.0;
    damage_ = SurfaceDamageState{};
    engineSeized_ = false;
    latRad_ = units::degreesToRadians(ic.latitudeDeg);
    lonRad_ = units::degreesToRadians(ic.longitudeDeg);
    headingRad_ = geo::wrapTwoPi(units::degreesToRadians(ic.headingDeg));
    pitchRad_ = 0.0;
    rollRad_ = 0.0;
    yawRateRadS_ = 0.0;
    fuelKg_ = spec_.fuelCapacityKg;
    listSign_ = ((seed_ & 1ull) == 0ull) ? 1.0 : -1.0;

    // Ships default to steaming at ic.airspeedTrueMs (clamped to [0, maxSpeedMs]);
    // ground SAM sites remain stationary at 0 m/s unless explicitly given relocation speed.
    const double initSpeed = std::isfinite(ic.airspeedTrueMs) ? std::max(0.0, ic.airspeedTrueMs) : 0.0;
    speedMs_ = std::min(initSpeed, spec_.maxSpeedMs);
    cmdSpeedMs_ = speedMs_;
    const double baseH = sampleSurfaceHeightM(latRad_, lonRad_);
    altMslM_ = baseH + spec_.cgAboveSurfaceM;

    rebuildState();
    return true;
}

void SurfaceUnitModel::setWindNed(double north, double east, double /*down*/) {
    windSpeedMs_ = std::hypot(north, east);
    windDirRad_ = std::atan2(east, north);
}

EnergyOnBoard SurfaceUnitModel::energy() const {
    EnergyOnBoard e;
    e.fuelKg = fuelKg_;
    e.fuelCapacityKg = spec_.fuelCapacityKg;
    e.fuelFlowKgS = (speedMs_ > 0.2 && !engineSeized_) ? (spec_.isShip ? 0.65 * (speedMs_ / std::max(spec_.maxSpeedMs, 1.0)) : 0.04) : 0.01;
    e.massKg = spec_.massKg;
    e.starved = (fuelKg_ <= 0.0);
    return e;
}

bool SurfaceUnitModel::seizeEngine(int /*engine*/) {
    engineSeized_ = true;
    cmdSpeedMs_ = 0.0;
    return true;
}

bool SurfaceUnitModel::applyHullDamage(double deltaDamage01, bool disablesRadar, bool ignitesFire) noexcept {
    if (!std::isfinite(deltaDamage01) || deltaDamage01 <= 0.0) return false;
    const bool wasAlive = !damage_.sunk && damage_.hullIntegrity > 0.05;
    damage_.hullIntegrity = std::clamp(damage_.hullIntegrity - deltaDamage01, 0.0, 1.0);
    if (ignitesFire || deltaDamage01 >= 0.22) damage_.onFire = true;
    if (disablesRadar || damage_.hullIntegrity <= 0.45) damage_.radarDisabled = true;
    if (damage_.hullIntegrity <= 0.30) damage_.launcherDisabled = true;

    if (spec_.isShip) {
        // Warship structural damage induces progressive hydrostatic flooding, heel/list, and speed loss.
        if (damage_.hullIntegrity <= 0.55) {
            const double severity = (0.55 - damage_.hullIntegrity) / 0.55;
            damage_.floodingRate = std::max(damage_.floodingRate, 0.04 + 0.38 * severity * severity);
        }
        if (damage_.hullIntegrity <= 0.05) {
            damage_.floodingRate = std::max(damage_.floodingRate, 0.55);
            engineSeized_ = true;
            cmdSpeedMs_ = 0.0;
        }
    } else {
        // Soft-skinned ground SAM battery: structural kill immediately knocks out radar and TELAR.
        if (damage_.hullIntegrity <= 0.15) {
            damage_.radarDisabled = true;
            damage_.launcherDisabled = true;
            damage_.sunk = true; // terminal kill flag for crashed state
            engineSeized_ = true;
            speedMs_ = 0.0;
        }
    }
    rebuildState();
    return wasAlive && (damage_.sunk || damage_.hullIntegrity <= 0.05);
}

double SurfaceUnitModel::aspectRcsM2(const double bodyDir[3]) const noexcept {
    const double sinAz = std::clamp(std::abs(bodyDir[1]) / std::max(1e-6, std::hypot(bodyDir[0], bodyDir[1])), 0.0, 1.0);
    // Smooth sin^2 broadside specular lobe + baseline bow/stern hull return.
    const double broadsideWeight = sinAz * sinAz;
    const double baseRcs = spec_.rcsBowM2 + (spec_.rcsBroadsideM2 - spec_.rcsBowM2) * broadsideWeight;
    // Sinking hull loses above-water freeboard radar cross-section smoothly.
    const double exposure = spec_.isShip ? std::clamp(1.0 - damage_.sinkDepthM / std::max(spec_.heightM, 1.0), 0.05, 1.0) : 1.0;
    return std::max(1.0, baseRcs * exposure);
}

void SurfaceUnitModel::step(const ControlInputs& inputs) {
    if (!loaded_) return;
    simTime_ += dt_;

    // Propulsion and helm response (ControlInputs optional: if throttle is left at default 0 and
    // unit initialized with steaming speed, maintain steady commanded speed unless explicitly driven).
    const double maxEffSpeed = engineSeized_ ? 0.0 : spec_.maxSpeedMs * std::clamp(0.25 + 0.75 * damage_.hullIntegrity, 0.0, 1.0);
    if (inputs.throttle[0] > 0.01 && !engineSeized_) {
        cmdSpeedMs_ = std::clamp(inputs.throttle[0], 0.0, 1.0) * maxEffSpeed;
    } else if (damage_.sunk || engineSeized_) {
        cmdSpeedMs_ = 0.0;
    } else {
        cmdSpeedMs_ = std::min(cmdSpeedMs_, maxEffSpeed);
    }

    const double tau = std::max(spec_.accelTimeConstS, 1.0);
    speedMs_ += (cmdSpeedMs_ - speedMs_) * (dt_ / tau);
    if (speedMs_ < 1e-4) speedMs_ = 0.0;

    // Helm rudder control (rudder or aileron input turns ship / relocating TELAR).
    const double helmCmd = std::clamp(std::abs(inputs.rudder) > 1e-4 ? inputs.rudder : inputs.aileron, -1.0, 1.0);
    const double speedAuthority = spec_.isShip ? std::clamp(speedMs_ / 3.0, 0.0, 1.0) : (speedMs_ > 0.2 ? 1.0 : 0.0);
    const double targetYawRate = helmCmd * spec_.maxTurnRateRadS * speedAuthority * (damage_.sunk ? 0.0 : 1.0);
    yawRateRadS_ += (targetYawRate - yawRateRadS_) * std::min(1.0, dt_ * 1.5);
    headingRad_ = geo::wrapTwoPi(headingRad_ + yawRateRadS_ * dt_);

    // Integrate surface horizontal position along WGS-84 tangent plane.
    if (speedMs_ > 1e-5) {
        const double dNorth = speedMs_ * std::cos(headingRad_) * dt_;
        const double dEast = speedMs_ * std::sin(headingRad_) * dt_;
        geo::offsetLatLon(latRad_, lonRad_, dNorth, dEast, latRad_, lonRad_);
    }

    // Fuel burn
    const double flow = energy().fuelFlowKgS;
    fuelKg_ = std::max(0.0, fuelKg_ - flow * dt_);

    if (spec_.isShip) {
        // Progressive hydrostatic flooding & capsizing list when hull is breached.
        if (damage_.floodingRate > 0.0) {
            damage_.sinkDepthM = std::min(spec_.heightM + 8.0, damage_.sinkDepthM + damage_.floodingRate * dt_);
            const double sinkFrac = std::clamp(damage_.sinkDepthM / std::max(spec_.heightM * 0.75, 1.0), 0.0, 1.0);
            const double targetList = listSign_ * (0.08 + 0.52 * sinkFrac); // up to ~34 deg heel
            const double targetTrim = -0.04 - 0.16 * sinkFrac;              // bow-down trim
            damage_.listRad += (targetList - damage_.listRad) * std::min(1.0, dt_ * 0.45);
            damage_.trimRad += (targetTrim - damage_.trimRad) * std::min(1.0, dt_ * 0.45);
            if (damage_.sinkDepthM >= spec_.cgAboveSurfaceM + 6.5) {
                damage_.sunk = true;
                damage_.radarDisabled = true;
                damage_.launcherDisabled = true;
                engineSeized_ = true;
            }
        }
        // Coupled sea-state multi-harmonic wave heave, roll, and pitch (Beaufort/Douglas scaled from windSpeedMs_).
        const double seaAmp = std::clamp(0.08 + 0.045 * windSpeedMs_, 0.08, 1.4);
        const double phase = static_cast<double>(seed_ % 97u) * 0.618;
        const double waveHeave = seaAmp * (0.65 * std::sin(0.62 * simTime_ + phase) + 0.35 * std::cos(0.91 * simTime_ - 0.4 * phase));
        const double waveRoll = seaAmp * 0.018 * std::sin(0.54 * simTime_ + 0.7 * phase);
        const double wavePitch = seaAmp * 0.008 * std::cos(0.73 * simTime_ - 0.5 * phase);
        const double turnHeel = -yawRateRadS_ * speedMs_ * 0.045;

        rollRad_ = std::clamp(damage_.listRad + waveRoll + turnHeel, -0.75, 0.75);
        pitchRad_ = std::clamp(damage_.trimRad + wavePitch, -0.45, 0.45);
        altMslM_ = spec_.cgAboveSurfaceM + waveHeave - damage_.sinkDepthM;
    } else {
        // Ground SAM battery sits strictly on WGS-84 terrain surface from GroundProvider.
        const double gndH = sampleSurfaceHeightM(latRad_, lonRad_);
        altMslM_ = gndH + spec_.cgAboveSurfaceM;
        rollRad_ = damage_.sunk ? (0.14 * listSign_) : 0.0;
        pitchRad_ = damage_.sunk ? -0.08 : 0.0;
    }

    rebuildState();
}

void SurfaceUnitModel::rebuildState() noexcept {
    VehicleState s{};
    s.simTime = simTime_;
    s.latitudeRad = latRad_;
    s.longitudeRad = lonRad_;
    s.altitudeMslM = altMslM_;
    const double surfH = sampleSurfaceHeightM(latRad_, lonRad_);
    s.altitudeAglM = std::max(0.0, altMslM_ - surfH);
    geodeticToEcef(latRad_, lonRad_, altMslM_, s.positionEcef);

    s.eulerRad[0] = rollRad_;
    s.eulerRad[1] = pitchRad_;
    s.eulerRad[2] = headingRad_;
    bodyToEcefAndQuatFromEuler(latRad_, lonRad_, rollRad_, pitchRad_, headingRad_,
                               s.rotationBodyToEcef, s.attitudeEcefToBody);

    const double vN = speedMs_ * std::cos(headingRad_);
    const double vE = speedMs_ * std::sin(headingRad_);
    const double vD = (spec_.isShip && damage_.floodingRate > 0.0) ? damage_.floodingRate : 0.0;
    s.velocityNedMs[0] = vN;
    s.velocityNedMs[1] = vE;
    s.velocityNedMs[2] = vD;
    s.velocityBodyMs[0] = speedMs_;
    s.velocityBodyMs[1] = 0.0;
    s.velocityBodyMs[2] = vD;
    s.angularRateBodyRadS[0] = 0.0;
    s.angularRateBodyRadS[1] = 0.0;
    s.angularRateBodyRadS[2] = yawRateRadS_;
    s.airspeedTrueMs = speedMs_;
    s.airspeedCalibratedMs = speedMs_;
    s.mach = speedMs_ / 340.29;
    s.loadFactor = 1.0;
    s.onGround = true;
    s.crashed = damage_.sunk;
    s.diverged = false;
    s.engineCount = spec_.isShip ? 2 : 1;
    for (int i = 0; i < s.engineCount; ++i) {
        s.throttlePosition[i] = (!engineSeized_ && spec_.maxSpeedMs > 0.0) ? std::clamp(speedMs_ / spec_.maxSpeedMs, 0.0, 1.0) : 0.0;
        s.engineN2[i] = engineSeized_ ? 0.0 : (damage_.sunk ? 0.0 : 55.0 + 40.0 * s.throttlePosition[i]);
    }
    cached_ = s;
}

void SurfaceUnitModel::state(VehicleState& out) const {
    out = cached_;
}

PropertyHandle SurfaceUnitModel::property(std::string_view /*path*/) {
    return PropertyHandle{};
}

std::vector<std::pair<std::string, double>> SurfaceUnitModel::properties(std::string_view prefix) const {
    if (prefix == "fsim/surface") {
        return {
            {"is_ship", spec_.isShip ? 1.0 : 0.0},
            {"length_m", spec_.lengthM},
            {"beam_m", spec_.beamM},
            {"height_m", spec_.heightM},
            {"hull_integrity", damage_.hullIntegrity},
            {"sink_depth_m", damage_.sinkDepthM},
            {"list_deg", units::radiansToDegrees(damage_.listRad)},
            {"on_fire", damage_.onFire ? 1.0 : 0.0},
            {"radar_disabled", damage_.radarDisabled ? 1.0 : 0.0},
            {"launcher_disabled", damage_.launcherDisabled ? 1.0 : 0.0},
            {"sunk", damage_.sunk ? 1.0 : 0.0},
        };
    }
    return {};
}

} // namespace fsim::sim
