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
    if (key == "sam_s400" || key == "s400" || key == "sam_hq9" || key == "hq9_battery") {
        // S-400 Triumf / HQ-9B long-range mobile SAM radar & TELAR battery
        out = SurfaceUnitSpec{};
        out.id = "sam_s400";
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
    if (!ground_) return 0.0;
    const double h = ground_->pointHeightAboveEllipsoidM(latRad, lonRad);
    return std::isfinite(h) ? h : 0.0;
}

void SurfaceUnitModel::computeTerrainSlope(double latRad, double lonRad, double headingRad,
                                           double& pitchRadOut, double& rollRadOut) const noexcept {
    pitchRadOut = 0.0;
    rollRadOut = 0.0;
    if (!ground_) return;
    const double halfL = std::max(0.5 * spec_.lengthM, 1.0);
    const double halfB = std::max(0.5 * spec_.beamM, 1.0);
    const double ch = std::cos(headingRad);
    const double sh = std::sin(headingRad);
    double fLat = latRad, fLon = lonRad, aLat = latRad, aLon = lonRad;
    double rLat = latRad, rLon = lonRad, lLat = latRad, lLon = lonRad;
    geo::offsetLatLon(latRad, lonRad, halfL * ch, halfL * sh, fLat, fLon);
    geo::offsetLatLon(latRad, lonRad, -halfL * ch, -halfL * sh, aLat, aLon);
    // Starboard (+right) is (-sin(hdg), +cos(hdg)) in (North, East); port (+left) is opposite.
    geo::offsetLatLon(latRad, lonRad, -halfB * sh, halfB * ch, rLat, rLon);
    geo::offsetLatLon(latRad, lonRad, halfB * sh, -halfB * ch, lLat, lLon);
    const double hFwd = sampleSurfaceHeightM(fLat, fLon);
    const double hAft = sampleSurfaceHeightM(aLat, aLon);
    const double hRight = sampleSurfaceHeightM(rLat, rLon);
    const double hLeft = sampleSurfaceHeightM(lLat, lLon);
    // Positive pitch = nose up (hFwd > hAft); positive roll = starboard down (hLeft > hRight).
    constexpr double kMaxChassisTiltRad = 35.0 * units::kDegreesToRadians;
    pitchRadOut = std::clamp(std::atan2(hFwd - hAft, 2.0 * halfL), -kMaxChassisTiltRad, kMaxChassisTiltRad);
    rollRadOut = std::clamp(std::atan2(hLeft - hRight, 2.0 * halfB), -kMaxChassisTiltRad, kMaxChassisTiltRad);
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
    fuelKg_ = (std::isfinite(ic.fuelFraction) && ic.fuelFraction >= 0.0 && ic.fuelFraction <= 1.0)
                  ? (spec_.fuelCapacityKg * ic.fuelFraction)
                  : spec_.fuelCapacityKg;
    tiltSign_ = ((seed_ & 1ull) == 0ull) ? 1.0 : -1.0;

    // Ground SAM sites remain stationary at 0 m/s unless explicitly given a road relocation speed
    // within [0, maxSpeedMs]. Ignore aircraft-default InitialConditions::airspeedTrueMs (60.0 m/s)
    // so deployed SAM batteries never drive away at full road speed unintentionally.
    const bool explicitRoadSpeed = std::isfinite(ic.airspeedTrueMs) &&
                                   ic.airspeedTrueMs >= 0.0 &&
                                   ic.airspeedTrueMs <= spec_.maxSpeedMs;
    speedMs_ = explicitRoadSpeed ? ic.airspeedTrueMs : 0.0;
    cmdSpeedMs_ = speedMs_;
    const double baseH = sampleSurfaceHeightM(latRad_, lonRad_);
    altMslM_ = baseH + spec_.cgAboveSurfaceM;
    computeTerrainSlope(latRad_, lonRad_, headingRad_, pitchRad_, rollRad_);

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
    const bool engineDead = engineSeized_ || damage_.destroyed || !(fuelKg_ > 0.0);
    e.fuelFlowKgS = engineDead ? 0.0 : (speedMs_ > 0.2 ? 0.04 : 0.01);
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
    const bool wasAlive = !damage_.destroyed && damage_.hullIntegrity > 0.05;
    damage_.hullIntegrity = std::clamp(damage_.hullIntegrity - deltaDamage01, 0.0, 1.0);
    if (ignitesFire || deltaDamage01 >= 0.22) damage_.onFire = true;
    if (disablesRadar || damage_.hullIntegrity <= 0.45) damage_.radarDisabled = true;
    if (damage_.hullIntegrity <= 0.30) damage_.launcherDisabled = true;

    // Soft-skinned ground SAM battery: structural kill immediately knocks out radar and TELAR.
    if (damage_.hullIntegrity <= 0.15) {
        damage_.radarDisabled = true;
        damage_.launcherDisabled = true;
        damage_.destroyed = true;
        engineSeized_ = true;
        speedMs_ = 0.0;
    }
    rebuildState();
    return wasAlive && (damage_.destroyed || damage_.hullIntegrity <= 0.05);
}

double SurfaceUnitModel::aspectRcsM2(const double bodyDir[3]) const noexcept {
    const double sinAz = std::clamp(std::abs(bodyDir[1]) / std::max(1e-6, std::hypot(bodyDir[0], bodyDir[1])), 0.0, 1.0);
    // Smooth sin^2 broadside specular lobe + baseline front/rear vehicle return.
    const double broadsideWeight = sinAz * sinAz;
    const double baseRcs = spec_.rcsBowM2 + (spec_.rcsBroadsideM2 - spec_.rcsBowM2) * broadsideWeight;
    return std::max(1.0, baseRcs);
}

void SurfaceUnitModel::step(const ControlInputs& inputs) {
    if (!loaded_) return;
    simTime_ += dt_;

    // Sample local terrain pitch/roll and enforce Wong (Theory of Ground Vehicles) / NRMM
    // grade-resistance tractive mobility limits (~58% / 30 deg max gradeability for heavy 8x8 SAM launchers).
    double terrainPitchRad = 0.0, terrainRollRad = 0.0;
    computeTerrainSlope(latRad_, lonRad_, headingRad_, terrainPitchRad, terrainRollRad);
    constexpr double kMaxClimbGrade = 0.58; // ~30 deg hard-ground max gradeability (MAZ-543 / M983 HEMTT)
    constexpr double kImpassableGrade = 0.65; // ~33 deg cliff barrier
    const double tanPitch = std::tan(terrainPitchRad);
    const double gradeScale = (tanPitch > 0.0) ? std::clamp(1.0 - tanPitch / kMaxClimbGrade, 0.0, 1.0) : 1.0;

    const bool engineDead = engineSeized_ || damage_.destroyed || !(fuelKg_ > 0.0);
    const double maxEffSpeed = engineDead
                                   ? 0.0
                                   : spec_.maxSpeedMs * std::clamp(0.25 + 0.75 * damage_.hullIntegrity, 0.0, 1.0) * gradeScale;
    if (inputs.throttle[0] > 0.01 && !engineDead) {
        cmdSpeedMs_ = std::clamp(inputs.throttle[0], 0.0, 1.0) * maxEffSpeed;
    } else if (engineDead) {
        cmdSpeedMs_ = 0.0;
    } else {
        cmdSpeedMs_ = std::min(cmdSpeedMs_, maxEffSpeed);
    }

    const double tau = std::max(spec_.accelTimeConstS, 1.0);
    speedMs_ += (cmdSpeedMs_ - speedMs_) * (dt_ / tau);
    if (speedMs_ < 1e-4) speedMs_ = 0.0;

    // Road steering control when relocating.
    const double steerCmd = std::clamp(std::abs(inputs.rudder) > 1e-4 ? inputs.rudder : inputs.aileron, -1.0, 1.0);
    const double speedAuthority = (speedMs_ > 0.2 ? 1.0 : 0.0);
    const double targetYawRate = steerCmd * spec_.maxTurnRateRadS * speedAuthority * (damage_.destroyed ? 0.0 : 1.0);
    yawRateRadS_ += (targetYawRate - yawRateRadS_) * std::min(1.0, dt_ * 1.5);
    headingRad_ = geo::wrapTwoPi(headingRad_ + yawRateRadS_ * dt_);

    if (speedMs_ > 1e-5) {
        const double curGndH = sampleSurfaceHeightM(latRad_, lonRad_);
        const double horizStep = speedMs_ * std::cos(terrainPitchRad) * dt_;
        const double dNorth = horizStep * std::cos(headingRad_);
        const double dEast = horizStep * std::sin(headingRad_);
        double nextLat = latRad_, nextLon = lonRad_;
        geo::offsetLatLon(latRad_, lonRad_, dNorth, dEast, nextLat, nextLon);
        const double nextGndH = sampleSurfaceHeightM(nextLat, nextLon);
        const double stepGrade = (horizStep > 1e-6) ? ((nextGndH - curGndH) / horizStep) : 0.0;
        const bool blockedByCliff = (std::fabs(stepGrade) > kImpassableGrade || std::fabs(tanPitch) > kImpassableGrade);
        const bool blockedByWater = (curGndH >= -0.05 && nextGndH < -0.5);
        if (blockedByCliff || blockedByWater) {
            speedMs_ = 0.0;
            cmdSpeedMs_ = 0.0;
        } else {
            latRad_ = nextLat;
            lonRad_ = nextLon;
        }
    }

    const double flow = energy().fuelFlowKgS;
    fuelKg_ = std::max(0.0, fuelKg_ - flow * dt_);

    // Ground SAM battery sits strictly on WGS-84 terrain surface from GroundProvider with true slope attitude.
    const double gndH = sampleSurfaceHeightM(latRad_, lonRad_);
    altMslM_ = gndH + spec_.cgAboveSurfaceM;
    computeTerrainSlope(latRad_, lonRad_, headingRad_, terrainPitchRad, terrainRollRad);
    rollRad_ = terrainRollRad + (damage_.destroyed ? (0.14 * tiltSign_) : 0.0);
    pitchRad_ = terrainPitchRad + (damage_.destroyed ? -0.08 : 0.0);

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

    const double cp = std::cos(pitchRad_);
    const double sp = std::sin(pitchRad_);
    const double vN = speedMs_ * cp * std::cos(headingRad_);
    const double vE = speedMs_ * cp * std::sin(headingRad_);
    const double vD = -speedMs_ * sp;
    s.velocityNedMs[0] = vN;
    s.velocityNedMs[1] = vE;
    s.velocityNedMs[2] = vD;
    s.velocityBodyMs[0] = speedMs_;
    s.velocityBodyMs[1] = 0.0;
    s.velocityBodyMs[2] = 0.0;
    s.angularRateBodyRadS[0] = 0.0;
    s.angularRateBodyRadS[1] = 0.0;
    s.angularRateBodyRadS[2] = yawRateRadS_;
    s.airspeedTrueMs = speedMs_;
    s.airspeedCalibratedMs = speedMs_;
    const double tempK = 288.15 - 0.0065 * std::clamp(altMslM_, 0.0, 11000.0);
    const double soundMs = std::sqrt(1.4 * 287.05287 * tempK);
    s.mach = speedMs_ / soundMs;
    s.loadFactor = 1.0;
    s.onGround = true;
    s.crashed = damage_.destroyed;
    s.diverged = false;
    s.engineCount = 1;
    const bool engineDead = engineSeized_ || damage_.destroyed || !(fuelKg_ > 0.0);
    s.throttlePosition[0] = (!engineDead && spec_.maxSpeedMs > 0.0) ? std::clamp(speedMs_ / spec_.maxSpeedMs, 0.0, 1.0) : 0.0;
    s.engineN2[0] = engineDead ? 0.0 : (55.0 + 40.0 * s.throttlePosition[0]);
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
            {"length_m", spec_.lengthM},
            {"beam_m", spec_.beamM},
            {"height_m", spec_.heightM},
            {"hull_integrity", damage_.hullIntegrity},
            {"on_fire", damage_.onFire ? 1.0 : 0.0},
            {"radar_disabled", damage_.radarDisabled ? 1.0 : 0.0},
            {"launcher_disabled", damage_.launcherDisabled ? 1.0 : 0.0},
            {"destroyed", damage_.destroyed ? 1.0 : 0.0},
        };
    }
    return {};
}

} // namespace fsim::sim
