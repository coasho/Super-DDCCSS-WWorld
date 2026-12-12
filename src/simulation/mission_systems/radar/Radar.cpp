#include "simulation/mission_systems/radar/Radar.h"

#include "fsim/VehicleState.h"
#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/comm/CommTerminal.h"
#include "simulation/mission_systems/radar/Detection.h"
#include "simulation/mission_systems/rf/Path.h"
#include "foundation/core/Attitude.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <cmath>

namespace fsim::ms::radar {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kLight = 299792458.0;
constexpr double kKT0DbW = -203.977; // 10 log10(k 290 K), dBW/Hz
constexpr std::size_t kKeep = 2048;
constexpr double kMaxTargetSpeedMs = 1000.0; ///< the range rates a radar's Doppler filters search, beyond its own speed

double dot(const double a[3], const double b[3]) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

/// North, east, down at a geodetic point, in ECEF.
void ned(double lat, double lon, double n[3], double e[3], double d[3]) noexcept {
    const double sl = std::sin(lat), cl = std::cos(lat), so = std::sin(lon), co = std::cos(lon);
    n[0] = -sl * co, n[1] = -sl * so, n[2] = cl;
    e[0] = -so, e[1] = co, e[2] = 0.0;
    d[0] = -cl * co, d[1] = -cl * so, d[2] = -sl;
}

void velocityEcef(const sim::VehicleState& s, double v[3]) noexcept {
    double n[3], e[3], d[3];
    ned(s.latitudeRad, s.longitudeRad, n, e, d);
    for (int i = 0; i < 3; ++i) v[i] = s.velocityNedMs[0] * n[i] + s.velocityNedMs[1] * e[i] + s.velocityNedMs[2] * d[i];
}

/// ECEF to geodetic (WGS-84; Bowring's method, two iterations).
void geodetic(const double p[3], double& lat, double& lon, double& h) noexcept {
    constexpr double a = 6378137.0, e2 = 6.69437999014e-3, b = a * 0.99664718933525;
    const double ep2 = (a * a - b * b) / (b * b), r = std::hypot(p[0], p[1]);
    lon = std::atan2(p[1], p[0]);
    double beta = std::atan2(p[2] * a, r * b);
    for (int i = 0; i < 2; ++i) {
        lat = std::atan2(p[2] + ep2 * b * std::pow(std::sin(beta), 3), r - e2 * a * std::pow(std::cos(beta), 3));
        beta = std::atan2(b * std::sin(lat), a * std::cos(lat));
    }
    const double sl = std::sin(lat), nr = a / std::sqrt(1.0 - e2 * sl * sl);
    h = r * std::cos(lat) + (p[2] + e2 * nr * sl) * sl - nr;
}

/// A measurement's standard deviation with its floor (SIM-M01): the thermal term and the floor in quadrature - or the
/// thermal term itself, to the bit, where there is no floor.
double floored(double thermal, double floor) noexcept { return floor > 0.0 ? std::hypot(thermal, floor) : thermal; }

/// Evaluate an explicitly authored multi-face electronic aperture in the face
/// selected by the transmitted beam, not independently for each target/clutter
/// direction. Uniform equivalent faces are an engineering approximation; this
/// transform supplies no measured per-face gain or hardware sector boundary.
double multiFaceGain(const rf::Pattern& pattern,unsigned faces,const double direction[3],const double beam[3]) noexcept {
    const double spacing=2*kPi/faces;
    const double centre=std::round(std::atan2(beam[1],beam[0])/spacing)*spacing;
    const double c=std::cos(centre),s=std::sin(centre);
    const double local[3]={c*direction[0]+s*direction[1],-s*direction[0]+c*direction[1],direction[2]};
    return pattern.gain(local,-s*beam[0]+c*beam[1],beam[2]);
}

} // namespace

Spec specOf(const Card& c) {
    Spec s;
    if (c.family != Family::AirRadar || !(c.value("average_power_w", 0.0) > 0.0) || !(c.value("frequency_hz", 0.0) > 0.0)) return s;
    s.frequencyHz = c.value("frequency_hz", s.frequencyHz);
    s.polarizationRad = c.value("polarization_deg", 0.0) * kDeg;
    const double diameter = c.value("aperture_diameter_m", 0.0);
    if (diameter > 0.0) {
        s.aperture.shape = rf::ApertureShape::Circular;
        s.aperture.widthM = s.aperture.heightM = diameter;
        s.aperture.taper = rf::Taper::Parabolic;
        s.aperture.pedestal = c.value("aperture_pedestal", 0.3);
    } else {
        s.aperture.shape = rf::ApertureShape::Rectangular;
        s.aperture.widthM = c.value("aperture_width_m", 0.7);
        s.aperture.heightM = c.value("aperture_height_m", s.aperture.widthM);
        const double sll = c.value("taylor_sidelobe_db", 0.0);
        s.aperture.taper = sll > 13.27 ? rf::Taper::Taylor : rf::Taper::Uniform;
        s.aperture.taylorSidelobeDb = sll;
    }
    s.aperture.electronic = c.value("electronic", 0.0) != 0.0;
    const double faces=c.value("azimuth_faces",1);
    if(!std::isfinite(faces)||faces<1||faces>64||faces!=std::floor(faces)||(!s.aperture.electronic&&faces!=1))return s;
    s.azimuthFaces=static_cast<unsigned>(faces);
    s.aperture.scanExponent = c.value("scan_exponent", 1.5);
    s.aperture.efficiency = c.value("aperture_efficiency", 0.7);
    s.aperture.peakGainDbi = c.value("peak_gain_dbi", 0.0);
    s.aperture.floorDbi = c.value("sidelobe_floor_dbi", -5.0);
    s.aperture.backDbi = c.value("back_lobe_dbi", -15.0);
    s.averagePowerW = c.value("average_power_w", s.averagePowerW);
    s.noiseFigureDb = c.value("noise_figure_db", s.noiseFigureDb);
    s.systemLossDb = c.value("system_loss_db", s.systemLossDb);
    s.dwellS = c.value("dwell_s", s.dwellS);
    s.scanRateDegS = c.value("scan_rate_deg_s", s.scanRateDegS);
    s.rotationRpm = c.value("rotation_rpm", 0.0);
    s.azimuthLimitDeg = c.value("azimuth_limit_deg", s.rotationRpm > 0.0 ? 180.0 : s.azimuthLimitDeg);
    s.elevationLimitDeg = c.value("elevation_limit_deg", s.elevationLimitDeg);
    s.falseAlarmTimeS = c.value("false_alarm_time_s", s.falseAlarmTimeS);
    s.rangeResolutionM = c.value("range_resolution_m", s.rangeResolutionM);
    s.instrumentedRangeM = c.value("instrumented_range_m", s.instrumentedRangeM);
    s.notchMs = c.value("notch_ms", s.notchMs);
    s.sidelobeClutterDb = c.value("sidelobe_clutter_db", s.sidelobeClutterDb);
    s.monopulseSlope = c.value("monopulse_slope", s.monopulseSlope);
    s.classCalibrationDb = c.value("class_calibration_db", 0.0);
    s.mediumPrfs = static_cast<int>(c.value("medium_prfs", s.mediumPrfs));
    s.mediumM = static_cast<int>(c.value("medium_m_of_n", s.mediumM));
    s.highPrfs = static_cast<int>(c.value("high_prfs", s.highPrfs));
    s.highM = static_cast<int>(c.value("high_m_of_n", s.highM));
    s.trackCapacity = static_cast<std::size_t>(c.value("track_capacity", s.rotationRpm > 0.0 ? 400.0 : static_cast<double>(s.trackCapacity)));
    s.trackProcessNoise = c.value("track_process_noise", s.trackProcessNoise);
    s.trackGate = c.value("track_gate", s.trackGate);
    s.trackConfirm = static_cast<int>(c.value("track_confirm", s.trackConfirm));
    s.trackDropLooks = static_cast<int>(c.value("track_drop_looks", s.trackDropLooks));
    s.trackMemoryS = c.value("track_memory_s", s.trackMemoryS);
    s.trackUpdateS = c.value("track_update_s", s.trackUpdateS);
    s.acquireDwells = static_cast<int>(c.value("acquire_dwells", s.acquireDwells));
    s.iffCapable = c.value("iff_capable", 0.0) > 0.5;
    s.iffMode5 = c.value("iff_mode5", 0.0) > 0.5;
    s.iffErpDbw = c.value("iff_erp_dbw", s.iffErpDbw);
    s.iffRxGainDbi = c.value("iff_rx_gain_dbi", s.iffRxGainDbi);
    s.sectorStareBoostDb = std::max(0.0, c.value("sector_stare_boost_db", 0.0));
    s.angleFloorBeamwidths = c.value("angle_floor_beamwidths", 0.0);
    s.rangeFloorResolutions = c.value("range_floor_resolutions", 0.0);
    s.rangeRateFloorResolutions = c.value("range_rate_floor_resolutions", 0.0);
    s.trackManeuverNoise = c.value("track_maneuver_noise", 0.0);
    s.trackModelSojournS = c.value("track_model_sojourn_s", s.trackModelSojournS);
    s.errors.azimuthBiasRad=c.value("boresight_az_bias_deg",0)*kDeg;
    s.errors.elevationBiasRad=c.value("boresight_el_bias_deg",0)*kDeg;
    s.errors.radomeAzimuthSlope=c.value("radome_az_slope",0);
    s.errors.radomeElevationSlope=c.value("radome_el_slope",0);
    s.errors.driftStdRad=c.value("boresight_drift_std_deg",0)*kDeg;
    s.errors.correlationS=c.value("boresight_correlation_s",60);
    s.errors.glintExtentFraction=c.value("glint_target_rms_fraction",0);
    s.errors.reflectionCoefficient=c.value("multipath_reflection_coefficient",0);
    s.errors.multipathStdRad=c.value("multipath_std_deg",0)*kDeg;
    if(!s.errors.valid())return s;
    // (a floor below zero or not a number describes no radar: refused, never read as none)
    for (const double f : {s.angleFloorBeamwidths, s.rangeFloorResolutions, s.rangeRateFloorResolutions,s.trackManeuverNoise,s.trackProcessNoise})
        if (!std::isfinite(f) || f < 0.0) return s;
    if (!std::isfinite(s.trackModelSojournS) || s.trackModelSojournS<=0) return s;
    s.ok = true;
    return s;
}

Radar::Radar(const Spec& spec, std::uint64_t seed)
    : spec_(spec), pattern_(spec.aperture, spec.frequencyHz), rng_(seed), signalStream_(seed ^ kSignalStream),errors_(spec.errors,seed^0x4d30314552524f52ull) {
    rf::preparePath(spec.frequencyHz); // (its paths' tables built with the vehicle, not in the step of its first look)
    clearTracks();
}

track::TrackerSettings Radar::trackerSettings() const {
    track::TrackerSettings t;
    // the unscented filter: a new track's loose velocity makes the range rate too curved for one linearisation (an
    // EKF's update lands outside its own covariance, and the target's next look in the same pass starts a duplicate)
    t.filter = track::Filter::Ukf;
    for (double& q : t.motion.q) q = spec_.trackProcessNoise;
    t.maneuverNoise = spec_.trackManeuverNoise;
    t.modelSojournS = spec_.trackModelSojournS;
    t.association = track::Association::Gnn;
    t.missedDistance = t.initiatorMissedDistance = spec_.trackGate;
    // a new track: its position and range rate from its first detection, its velocity across the line of sight unknown
    const double v2 = spec_.trackVelocitySigma * spec_.trackVelocitySigma;
    for (std::size_t k = 0; k < 3; ++k) t.prior.p(2 * k + 1, 2 * k + 1) = v2;
    t.minPoints = spec_.trackConfirm;
    t.initiatorDeleter.steps = 2;
    t.deleter.steps = spec_.trackDropLooks;
    return t;
}

AmtiTrack Radar::report(const track::Track& tr, double now, const sim::VehicleState& own) const {
    const track::Gaussian g = [&] {
        if (tr.imm) {auto bank=*tr.imm;bank.predictTo(std::max(now,tr.state().t));return bank.state();}
        return track::predict(tr.state(),std::max(now,tr.state().t),tracker_.settings().motion);
    }();
    return reportAt(tr,g,own);
}

std::optional<AmtiTrack> Radar::measurementReport(const track::Track& tr, const sim::VehicleState& own) const {
    for(auto it=tr.points.rbegin();it!=tr.points.rend();++it)
        if(it->update)return reportAt(tr,it->g,own);
    return std::nullopt; // no retained measured posterior: never relabel a prediction
}

AmtiTrack Radar::reportAt(const track::Track& tr, const track::Gaussian& g, const sim::VehicleState& own) const {
    AmtiTrack out;
    out.id = tr.id;
    out.timeS = g.t;
    out.updates = tr.updates;
    out.lastUpdateS = tr.lastUpdateT; // retained even when bounded history contains predictions only
    for (auto it = tr.points.rbegin(); it != tr.points.rend(); ++it)
        if (it->update) {
            out.lastUpdateS = it->g.t;
            out.truth = it->truth;
            break;
        }
    for (std::size_t i = 0; i < 6; ++i) out.stateEcef[i] = g.x.a[i];
    for (std::size_t i = 0; i < 36; ++i) out.covarianceEcef[i] = g.p.a[i];
    const double p[3] = {g.x.a[0], g.x.a[2], g.x.a[4]}, v[3] = {g.x.a[1], g.x.a[3], g.x.a[5]};
    geodetic(p, out.latitudeRad, out.longitudeRad, out.heightM);
    double n[3], e[3], d[3];
    ned(out.latitudeRad, out.longitudeRad, n, e, d);
    out.velocityNedMs[0] = dot(v, n), out.velocityNedMs[1] = dot(v, e), out.velocityNedMs[2] = dot(v, d);
    out.positionSigmaM = std::sqrt((g.p(0, 0) + g.p(2, 2) + g.p(4, 4)) / 3.0);
    out.velocitySigmaMs = std::sqrt((g.p(1, 1) + g.p(3, 3) + g.p(5, 5)) / 3.0);
    // from the carrier, in its body axes
    double r[9];
    core::attitude::bodyToEcefFromQuaternion(own.attitudeEcefToBody, r);
    double rel[3] = {p[0] - own.positionEcef[0], p[1] - own.positionEcef[1], p[2] - own.positionEcef[2]};
    out.rangeM = std::sqrt(dot(rel, rel));
    if (out.rangeM > 0.0) {
        for (double& c : rel) c /= out.rangeM;
        const double db[3] = {r[0] * rel[0] + r[3] * rel[1] + r[6] * rel[2], r[1] * rel[0] + r[4] * rel[1] + r[7] * rel[2],
                              r[2] * rel[0] + r[5] * rel[1] + r[8] * rel[2]};
        out.azimuthRad = std::atan2(db[1], db[0]);
        out.elevationRad = std::atan2(-db[2], std::hypot(db[0], db[1]));
        double vOwn[3];
        velocityEcef(own, vOwn);
        out.rangeRateMs = (v[0] - vOwn[0]) * rel[0] + (v[1] - vOwn[1]) * rel[1] + (v[2] - vOwn[2]) * rel[2];
    }
    return out;
}

void Radar::clearTracks() {
    unfoldLooks_.clear();
    iffReplies_.clear();
    const double coast = tracker_.settings().coastS;
    tracker_ = track::MultiTargetTracker(trackerSettings());
    tracker_.setCapacity(spec_.trackCapacity, 4096);
    tracker_.setCoast(coast);
}

void Radar::interrogateIff(std::uint32_t targetId, const sim::VehicleState& targetState,
                           double time, const sim::VehicleState& own, const Scene& scene) {
    if (!spec_.iffCapable || targetId == 0 || targetId >= kDecoyIds) return;
    constexpr double kIffInterrogateHz = 1030.0e6;
    constexpr double kIffReplyHz = 1090.0e6;
    constexpr double kTransponderErpDbw = 27.0;
    constexpr double kTransponderMtlDbm = -74.0;
    constexpr double kInterrogatorMtlDbm = -80.0;

    ++iffInterrogations_;
    if (!scene.iffTransponderActive(targetId)) {
        iffReplies_[targetId] = {IffReply::NoReply, time};
        return;
    }
    const double tgtBladeDb = comm_payload::bladeAntennaGainTowardsDb(targetState, own.positionEcef);
    const double loss1030 = scene.pathLossDb(targetId, kIffInterrogateHz);
    const double loss1090 = scene.pathLossDb(targetId, kIffReplyHz);
    const double jam1030 = scene.iffJammingDegDb(targetId, kIffInterrogateHz, spec_.iffMode5, 0.0, own);
    const double jam1090 = scene.iffJammingDegDb(targetId, kIffReplyHz, spec_.iffMode5, spec_.iffRxGainDbi, own);
    const double uplinkMarginDb = (spec_.iffErpDbw + 30.0) - loss1030 + tgtBladeDb - (kTransponderMtlDbm + jam1030);
    const double downlinkMarginDb = (kTransponderErpDbw + tgtBladeDb + 30.0) - loss1090 + spec_.iffRxGainDbi - (kInterrogatorMtlDbm + jam1090);

    IffReply reply = IffReply::NoReply;
    if (uplinkMarginDb >= 0.0 && downlinkMarginDb >= 0.0) {
        reply = IffReply::FriendlyMode5;
    } else if (jam1030 > 15.0 || jam1090 > 15.0) {
        reply = IffReply::Jammed;
    }
    iffReplies_[targetId] = {reply, time};
}

IffReply Radar::trackIff(std::uint64_t trackId) const noexcept {
    if (!spec_.iffCapable) return IffReply::Unknown;
    const track::Track* tr = held(trackId);
    if (!tr) return IffReply::Unknown;
    std::uint32_t truthId = 0;
    for (auto it = tr->points.rbegin(); it != tr->points.rend(); ++it) {
        if (it->update) {
            truthId = it->truth;
            break;
        }
    }
    if (!truthId) return IffReply::Unknown;
    const auto it = iffReplies_.find(truthId);
    if (it == iffReplies_.end()) return IffReply::Unknown;
    const double validAge = std::max(15.0, 2.0 * framePeriod_);
    if (clock_ - it->second.timeS > validAge) return IffReply::Unknown;
    return it->second.status;
}

void Radar::payloadReport(std::vector<PayloadValue>& out) const {
    const double validAge = std::max(15.0, 2.0 * framePeriod_);
    std::size_t friendlyTracks = 0, noReplyTracks = 0, jammedTracks = 0;
    for (const auto& tr : tracker_.tracks()) {
        switch (trackIff(tr.id)) {
        case IffReply::FriendlyMode5: ++friendlyTracks; break;
        case IffReply::NoReply: ++noReplyTracks; break;
        case IffReply::Jammed: ++jammedTracks; break;
        case IffReply::Unknown: break;
        }
    }
    std::size_t friendlyReplies = 0, noReplyReplies = 0, jammedReplies = 0;
    for (const auto& [id, rec] : iffReplies_) {
        (void)id;
        if (clock_ - rec.timeS > validAge) continue;
        switch (rec.status) {
        case IffReply::FriendlyMode5: ++friendlyReplies; break;
        case IffReply::NoReply: ++noReplyReplies; break;
        case IffReply::Jammed: ++jammedReplies; break;
        case IffReply::Unknown: break;
        }
    }
    const bool stareOn = sectorStareActive();
    out.push_back({"iff_capable", spec_.iffCapable ? 1.0 : 0.0, "1"});
    out.push_back({"iff_mode5", spec_.iffMode5 ? 1.0 : 0.0, "1"});
    out.push_back({"iff_interrogations", static_cast<double>(iffInterrogations_), "1"});
    out.push_back({"iff_friendly_tracks", static_cast<double>(friendlyTracks), "1"});
    out.push_back({"iff_no_reply_tracks", static_cast<double>(noReplyTracks), "1"});
    out.push_back({"iff_jammed_tracks", static_cast<double>(jammedTracks), "1"});
    out.push_back({"iff_friendly_replies", static_cast<double>(friendlyReplies), "1"});
    out.push_back({"iff_no_reply_replies", static_cast<double>(noReplyReplies), "1"});
    out.push_back({"iff_jammed_replies", static_cast<double>(jammedReplies), "1"});
    out.push_back({"sector_stare_active", stareOn ? 1.0 : 0.0, "1"});
    out.push_back({"sector_stare_boost_db", stareOn ? spec_.sectorStareBoostDb : 0.0, "dB"});
    out.push_back({"sector_stare_az_centre_rad", stareOn ? search_.azimuthCentreRad : std::numeric_limits<double>::quiet_NaN(), "rad"});
    out.push_back({"sector_stare_az_half_width_rad", stareOn ? search_.azimuthHalfWidthRad : std::numeric_limits<double>::quiet_NaN(), "rad"});
}

void Radar::search(const Search& s, double simTime) {
    search_ = s;
    const bool wantStare = s.sectorStare && spec_.aperture.electronic && spec_.sectorStareBoostDb > 0.0;
    if (spec_.rotationRpm > 0.0) {
        search_.mode = Mode::Surveillance;
        search_.task = Task::Volume;
        search_.sectorStare = wantStare;
    } else {
        search_.sectorStare = false;
    }
    task_ = search_.task;
    designated_ = task_ == Task::Track ? search_.track : 0;
    lost_ = acquiring_ = false;
    acquireLeft_ = 0;
    plan();
    waveform_ = search_.mode==Mode::VelocitySearch
        ? signal::highPrf(spec_.frequencyHz,dwellS_,spec_.highPrfs,spec_.highM,spec_.rangeResolutionM,kDuty,kMaxTargetSpeedMs+kNominalSpeedMs)
        : signal::mediumPrf(spec_.frequencyHz,dwellS_,spec_.mediumPrfs,spec_.mediumM,spec_.rangeResolutionM,kDuty);
    signalQ_=0;
    unfoldLooks_.clear();
    for(double& loss:signalLossDb_)loss=std::numeric_limits<double>::quiet_NaN();
    // a track not updated for its drop looks' frames, and one more, is dropped - one that left the scan's coverage too.
    // Every dwell on one track, it goes by the radar's memory time instead; an acquisition's small volume (a frame of
    // a few dwells) keeps the tracks it had for that long at least.
    const double scan = (spec_.trackDropLooks + 1) * framePeriod_;
    tracker_.setCoast(staring() ? spec_.trackMemoryS : task_ == Task::Volume ? scan : std::max(scan, spec_.trackMemoryS));
    if (!active_) clock_ = simTime; // (a running scan carries on from where it is: its next dwell on the new pattern)
    next_ = 0;
    trackDwellAt_ = clock_;
    active_ = true;
}

const track::Track* Radar::held(std::uint64_t id) const noexcept {
    if (id)
        for (const auto& t : tracker_.tracks())
            if (t.id == id) return &t;
    return nullptr;
}

bool Radar::hasTrack(std::uint64_t id) const noexcept { return held(id) != nullptr; }

bool Radar::bearing(std::uint64_t id, double time, const sim::VehicleState& own, double& az, double& el) const {
    const track::Track* t = held(id);
    if (!t) return false;
    const track::Gaussian& g = t->state();
    const double dt = time - g.t;
    double d[3];
    for (std::size_t i = 0; i < 3; ++i) d[i] = g.x.a[2 * i] + g.x.a[2 * i + 1] * dt - own.positionEcef[i];
    double r[9];
    core::attitude::bodyToEcefFromQuaternion(own.attitudeEcefToBody, r);
    const double db[3] = {r[0] * d[0] + r[3] * d[1] + r[6] * d[2], r[1] * d[0] + r[4] * d[1] + r[7] * d[2], r[2] * d[0] + r[5] * d[1] + r[8] * d[2]};
    az = std::atan2(db[1], db[0]);
    el = std::atan2(-db[2], std::hypot(db[0], db[1]));
    return true;
}

void Radar::recentre(double az, double el) {
    const double limAz = spec_.azimuthLimitDeg * kDeg, limEl = spec_.elevationLimitDeg * kDeg;
    const double half = std::min(search_.azimuthHalfWidthRad, limAz);
    search_.azimuthCentreRad = std::clamp(az, -limAz + half, limAz - half); // (the whole volume inside its field of regard)
    search_.elevationCentreRad = std::clamp(el, -limEl, limEl);
    plan();
}

void Radar::stare(std::uint64_t id) {
    task_ = Task::Track;
    search_.mode = Mode::SingleTargetTrack;
    designated_ = id;
    acquiring_ = false;
    tracker_.setCoast(spec_.trackMemoryS);
}

void Radar::acquire(double time, const sim::VehicleState& own, std::uint64_t firstNew) {
    // acquired: a confirmed track this dwell updated - the one it was cued on, else the nearest
    const track::Track* best = nullptr;
    double bestRange = std::numeric_limits<double>::infinity();
    for (const auto& t : tracker_.tracks()) {
        if (t.lastUpdateT != time) continue;
        if (search_.track && t.id == search_.track) {
            best = &t;
            break;
        }
        const track::Gaussian& g = t.state();
        const double d[3] = {g.x.a[0] - own.positionEcef[0], g.x.a[2] - own.positionEcef[1], g.x.a[4] - own.positionEcef[2]};
        const double range = std::sqrt(dot(d, d));
        if (range < bestRange) bestRange = range, best = &t;
    }
    if (best) return stare(best->id);
    // not yet: the dwell's nearest detection is looked at again, where it was measured - for a few dwells, each with a
    // detection moving the beam onto it; then the scan again, from where it left it
    const Detection* nearest = nullptr;
    for (auto it = detections_.rbegin(); it != detections_.rend() && it->serial >= firstNew; ++it)
        if (!nearest || it->rangeM < nearest->rangeM) nearest = &*it;
    const bool was = acquiring_;
    if (nearest) {
        const double limAz = spec_.azimuthLimitDeg * kDeg, limEl = spec_.elevationLimitDeg * kDeg;
        if (!was) acquireLeft_ = std::max(1, spec_.acquireDwells);
        acquiring_ = true;
        acquireAz_ = std::clamp(nearest->azimuthRad, -limAz, limAz), acquireEl_ = std::clamp(nearest->elevationRad, -limEl, limEl);
    }
    if (was && --acquireLeft_ <= 0) acquiring_ = false;
}

double Radar::nominalDwellS() const noexcept {
    // a beam position's time on target: an electronic beam's dwell; a mechanical one's, the beamwidth swept at its rate
    const double bw = pattern_.beamwidthRad(false);
    if (spec_.rotationRpm > 0.0) return bw / (spec_.rotationRpm * 2.0 * kPi / 60.0);
    return spec_.aperture.electronic ? spec_.dwellS : bw / (spec_.scanRateDegS * kDeg);
}

void Radar::plan() {
    positions_.clear();
    const double bwAz = pattern_.beamwidthRad(false), bwEl = pattern_.beamwidthRad(true);
    // an electronic beam steps 0.8 of a beamwidth; a swept antenna's dwells a beamwidth apart (its sweep, a beamwidth at a time)
    const bool electronic = spec_.aperture.electronic && spec_.rotationRpm <= 0.0;
    const double stepAz = (electronic ? 0.8 : 1.0) * bwAz, stepEl = 0.8 * bwEl;
    const double limAz = spec_.azimuthLimitDeg * kDeg, limEl = spec_.elevationLimitDeg * kDeg;
    int bars = std::max(1, search_.bars);
    if (std::isfinite(search_.elevationHalfWidthRad) && spec_.rotationRpm <= 0.0) // (a volume's height given: the bars that cover it)
        bars = std::clamp(static_cast<int>(std::ceil(2.0 * search_.elevationHalfWidthRad / stepEl - 1e-9)), 1, 64);
    bars_ = bars;
    if (spec_.rotationRpm > 0.0) { // a rotodome: 360 deg, its bars stacked electronically at each azimuth
        const auto n = static_cast<int>(std::ceil(2.0 * kPi / stepAz));
        for (int i = 0; i < n; ++i)
            for (int b = 0; b < bars; ++b)
                positions_.emplace_back(-kPi + (i + 0.5) * 2.0 * kPi / n,
                                        std::clamp(search_.elevationCentreRad + (b - 0.5 * (bars - 1)) * stepEl, -limEl, limEl));
        dwellS_ = nominalDwellS() / bars;
    } else {
        const double lo = std::clamp(search_.azimuthCentreRad - search_.azimuthHalfWidthRad, -limAz, limAz);
        const double hi = std::clamp(search_.azimuthCentreRad + search_.azimuthHalfWidthRad, -limAz, limAz);
        const int n = std::max(1, static_cast<int>(std::ceil((hi - lo) / stepAz)));
        for (int b = 0; b < bars; ++b) {
            const double el = std::clamp(search_.elevationCentreRad + (b - 0.5 * (bars - 1)) * stepEl, -limEl, limEl);
            for (int i = 0; i < n; ++i) {
                const int k = (b % 2 == 0) ? i : n - 1 - i; // (a raster: each bar back the other way)
                positions_.emplace_back(lo + (k + 0.5) * (hi - lo) / n, el);
            }
        }
        dwellS_ = nominalDwellS();
    }
    framePeriod_ = dwellS_ * static_cast<double>(positions_.size());
}

double Radar::snrDb(double sigma, double range) const noexcept {
    const double lambda = kLight / spec_.frequencyHz;
    const double lfs = 20.0 * std::log10(4.0 * kPi * range / lambda);
    return 10.0 * std::log10(spec_.averagePowerW) + 2.0 * pattern_.peakGainDbi() + 10.0 * std::log10(4.0 * kPi * sigma / (lambda * lambda)) -
           2.0 * lfs + 10.0 * std::log10(nominalDwellS()) - kKT0DbW - spec_.noiseFigureDb - spec_.systemLossDb + spec_.classCalibrationDb;
}

double Radar::rateSpanMs(Mode mode, double ownSpeedMs) const noexcept {
    return (mode == Mode::VelocitySearch ? 1.0 : 2.0) * (ownSpeedMs + kMaxTargetSpeedMs);
}

double Radar::resolutionCells(Mode mode, double dwellS, double rangeScaleM, double ownSpeedMs) const noexcept {
    const int prfs = std::max(1, mode == Mode::VelocitySearch ? spec_.highPrfs : spec_.mediumPrfs);
    const double dv = kLight / spec_.frequencyHz / (2.0 * dwellS / prfs); // (a coherent interval's Doppler resolution)
    return std::max(1.0, rangeScaleM / spec_.rangeResolutionM) * std::max(1.0, rateSpanMs(mode, ownSpeedMs) / dv);
}

double Radar::dwellPfa(Mode mode, double dwellS, double rangeScaleM, double ownSpeedMs) const noexcept {
    // one false alarm in its false-alarm time: dwellS / T of them a dwell, among its cells
    return std::min(0.5, dwellS / (spec_.falseAlarmTimeS * resolutionCells(mode, dwellS, rangeScaleM, ownSpeedMs)));
}

double Radar::detectionIntervalPfa(Mode mode, double dwellPfa) const noexcept {
    const bool high = mode == Mode::VelocitySearch;
    const int n = std::max(1, high ? spec_.highPrfs : spec_.mediumPrfs), m = std::clamp(high ? spec_.highM : spec_.mediumM, 1, n);
    // each interval's false-alarm rate: C(n, m) pfa^m = the dwell's
    double c = 1.0;
    for (int k = 0; k < m; ++k) c *= static_cast<double>(n - k) / static_cast<double>(k + 1);
    return std::min(std::pow(dwellPfa / c, 1.0 / m), 0.5);
}

double Radar::dwellPd(double snrDb, Fluctuation f, Mode mode, double dwellPfa) const noexcept {
    const bool high = mode == Mode::VelocitySearch;
    const int n = std::max(1, high ? spec_.highPrfs : spec_.mediumPrfs), m = std::clamp(high ? spec_.highM : spec_.mediumM, 1, n);
    const double p = probabilityOfDetection(std::pow(10.0, snrDb / 10.0) / n, detectionIntervalPfa(mode, dwellPfa), f);
    // at least m of n
    double total = 0.0, binom = 1.0;
    for (int k = 0; k <= n; ++k) {
        if (k > 0) binom *= static_cast<double>(n - k + 1) / static_cast<double>(k);
        if (k >= m) total += binom * std::pow(p, k) * std::pow(1.0 - p, n - k);
    }
    return std::clamp(total, 0.0, 1.0);
}

double Radar::detectionRangeM(double sigma, double pd, int fluctuation, Mode mode) const noexcept {
    // Fast-path O(1) cache for the canonical 5.0 m^2 Pd=0.5 Swerling-1 tactical overlay reference range
    // (depends solely on immutable spec_ / pattern_ and mode; 0-ULP identical to the 80-step bisection).
    const std::size_t modeIdx = static_cast<std::size_t>(mode);
    const bool isRef5m2 = (sigma == 5.0 && pd == 0.5 && fluctuation == 1 && modeIdx < 4u);
    if (isRef5m2 && refRange5m2Cache_[modeIdx] > 0.0) {
        return refRange5m2Cache_[modeIdx];
    }
    // the whole dwell's SNR that makes its M of N detect with probability pd
    const double pfa = dwellPfa(mode, nominalDwellS(), spec_.instrumentedRangeM, kNominalSpeedMs);
    double lo = -30.0, hi = 60.0;
    for (int i = 0; i < 80; ++i) {
        const double mid = 0.5 * (lo + hi);
        (dwellPd(mid, static_cast<Fluctuation>(fluctuation), mode, pfa) < pd ? lo : hi) = mid;
    }
    const double need = hi;
    // SNR falls 40 dB a decade of range: from 1 km
    const double rng = 1000.0 * std::pow(10.0, (snrDb(sigma, 1000.0) - need) / 40.0);
    if (isRef5m2) refRange5m2Cache_[modeIdx] = rng;
    return rng;
}

void Radar::step(double simTime, const sim::VehicleState& carrier, const Scene& scene) {
    if (!active_ || positions_.empty()) return;
    // the dwells that end by now, each at its beam position (a mechanical antenna's sweep taken a beamwidth at a time)
    const double limAz = spec_.rotationRpm > 0.0 ? kPi : spec_.azimuthLimitDeg * kDeg, limEl = spec_.elevationLimitDeg * kDeg;
    // the carrier at each dwell's own time: its state is the step's, a dwell ends up to a step before it (lag_)
    const sim::VehicleState& now = carrier;
    sim::VehicleState own = now;
    double vNow[3];
    velocityEcef(now, vNow);
    int guard = 0;
    while (clock_ + dwellS_ <= simTime + 1e-12 && guard++ < 100000) {
        // The scheduling comparison tolerates floating-point equality. Keep
        // its accepted dwell epoch causal: strict downstream sample-age and
        // future-input validation must not receive a timestamp beyond now.
        clock_ = std::min(clock_ + dwellS_, simTime);
        lag_ = std::max(0.0, simTime - clock_);
        for (int i = 0; i < 3; ++i) own.positionEcef[i] = now.positionEcef[i] - vNow[i] * lag_;
        double az = 0.0, el = 0.0;
        if (staring()) {
            // single-target track: the beam where the track says the target is - as far as the antenna reaches
            if (!bearing(designated_, clock_, own, az, el)) return lose();
            az = std::clamp(az, -limAz, limAz), el = std::clamp(el, -limEl, limEl);
        } else if (acquiring_) {
            az = acquireAz_, el = acquireEl_;
        } else {
            if (designated_ && !held(designated_)) return lose(); // (the track its scan was kept on is gone)
            // a scan about a track - the one it follows, or the one a cued search was given: each frame's volume on it
            const std::uint64_t about = designated_ ? designated_ : task_ == Task::Cued ? search_.track : 0;
            double trackAz = 0.0, trackEl = 0.0;
            const bool have = about && bearing(about, clock_, own, trackAz, trackEl);
            if (have && next_ == 0) recentre(trackAz, trackEl);
            if (have && designated_ && spec_.aperture.electronic && clock_ - trackDwellAt_ >= spec_.trackUpdateS - 1e-9) {
                // an electronic array's look at its designated track, between two of its search dwells
                az = std::clamp(trackAz, -limAz, limAz), el = std::clamp(trackEl, -limEl, limEl);
                trackDwellAt_ = clock_;
            } else {
                az = positions_[next_].first, el = positions_[next_].second;
                next_ = (next_ + 1) % positions_.size();
            }
        }
        beamAz_ = az, beamEl_ = el;
        const std::uint64_t firstNew = detectionCount_;
        dwell(clock_, az, el, own, scene);
        ++dwells_;
        if (staring()) {
            if (!held(designated_)) return lose(); // (not updated for its memory time: the tracker let it go)
        } else if (task_ == Task::Cued) {
            acquire(clock_, own, firstNew);
        }
    }
}

double Radar::seaGammaDb(double windSpeedMs, double windGustMs) noexcept {
    const double meanW = (std::isfinite(windSpeedMs) && windSpeedMs > 0.0) ? windSpeedMs : 0.0;
    const double gustW = (std::isfinite(windGustMs) && windGustMs > 0.0) ? windGustMs : 0.0;
    const double wEff = meanW + 0.4 * gustW;
    if (!(wEff > 0.0)) return kGammaSeaDb; // Exact 0-ULP match on calm / default environments
    const double norm = std::min(wEff, 22.0) / 22.0;
    const double deltaDb = std::clamp(20.0 * std::pow(norm, 0.9), 0.0, 20.0);
    return kGammaSeaDb + deltaDb;
}

double Radar::rainVolumeClutterRcsM2(double rainRateMmH, double frequencyHz, double rangeM,
                                     double bwAzRad, double bwElRad, double rangeResM,
                                     double altM, double freezingLevelM, double rainTopM) noexcept {
    if (!std::isfinite(rainRateMmH) || !(rainRateMmH > 0.0) ||
        !std::isfinite(frequencyHz) || !(frequencyHz > 0.0) ||
        !std::isfinite(rangeM) || !(rangeM > 1.0) ||
        !std::isfinite(bwAzRad) || !(bwAzRad > 0.0) ||
        !std::isfinite(bwElRad) || !(bwElRad > 0.0) ||
        !std::isfinite(rangeResM) || !(rangeResM > 0.0)) {
        return 0.0;
    }
    const double topM = std::isfinite(rainTopM) ? std::max(0.0, rainTopM) : 3500.0;
    const double beamHeightM = std::max(1.0, rangeM * bwElRad);
    const double zBottom = (std::isfinite(altM) ? altM : 0.0) - 0.5 * beamHeightM;
    const double fillFrac = std::clamp((topM - zBottom) / beamHeightM, 0.0, 1.0);
    if (!(fillFrac > 0.0)) return 0.0;

    // Probert-Jones (1962) Gaussian two-way radar resolution volume:
    //   V = (pi / (8 ln 2)) * R^2 * theta_az * theta_el * dR
    constexpr double kProbertJones = kPi / (8.0 * 0.6931471805599453);
    const double volumeM3 = kProbertJones * rangeM * rangeM * bwAzRad * bwElRad * rangeResM * fillFrac;

    // Marshall-Palmer (1948) Z-R relation: Z = 200 * R^1.6 mm^6/m^3 -> * 1e-18 m^3
    const double rClamped = std::min(rainRateMmH, 200.0);
    const double zM3 = 200.0 * std::pow(rClamped, 1.6) * 1.0e-18;

    // Dielectric factor |K|^2: liquid water (0.93) below freezing level, glaciated ice (0.197) above +1 km
    const double frzM = std::isfinite(freezingLevelM) ? freezingLevelM : 3500.0;
    const double iceFrac = std::clamp(((std::isfinite(altM) ? altM : 0.0) - frzM) / 1000.0, 0.0, 1.0);
    const double kSq = 0.93 * (1.0 - iceFrac) + 0.197 * iceFrac;

    // Rayleigh volume reflectivity eta = (pi^5 |K|^2 / lambda^4) * Z with smooth Mie roll-off above ~30 GHz
    constexpr double kPi5 = kPi * kPi * kPi * kPi * kPi;
    const double lambda = kLight / frequencyHz;
    const double lambda2 = lambda * lambda;
    const double lambda4 = lambda2 * lambda2;
    const double dropDiamM = 0.0012 * std::pow(rClamped, 0.21);
    const double mieParam = (kPi * dropDiamM) / std::max(lambda, 1e-6);
    const double mieParam2 = mieParam * mieParam;
    const double mieFactor = 1.0 / (1.0 + mieParam2 * mieParam2);
    const double etaPerM = (kPi5 * kSq / lambda4) * zM3 * mieFactor;
    return etaPerM * volumeM3;
}

double Radar::rainDopplerOverlapFactor(double targetRateMs, double rainMeanRateMs,
                                       double rainSpreadMs, double dopplerResMs) noexcept {
    if (!std::isfinite(targetRateMs) || !std::isfinite(rainMeanRateMs) ||
        !std::isfinite(rainSpreadMs) || !std::isfinite(dopplerResMs)) {
        return 0.0;
    }
    const double sigma = std::max(0.5, rainSpreadMs);
    const double dv = targetRateMs - rainMeanRateMs;
    const double halfBin = 0.5 * std::max(0.25, dopplerResMs);
    if (std::fabs(dv) > 6.5 * sigma + halfBin) return 0.0;
    constexpr double kInvSqrt2 = 0.7071067811865475;
    const double hi = (dv + halfBin) * (kInvSqrt2 / sigma);
    const double lo = (dv - halfBin) * (kInvSqrt2 / sigma);
    return std::clamp(0.5 * (std::erf(hi) - std::erf(lo)), 0.0, 1.0);
}

namespace {

/// Evaluate coherent two-way multipath propagation SNR delta (40*log10(F) dB) for a target in the radar beam
/// using Fishback/Blake 4/3-Earth spherical reflection geometry, ITU-R P.527-6 Fresnel permittivity,
/// Miller-Brown-Vegh rough-sea specular attenuation, and the real antenna pattern voltage ratio g_img / g_dir.
double evaluateTwoWayMultipathSnrDb(const Spec& spec, const rf::Pattern& pattern,
                                    const sim::VehicleState& own, const double r[9],
                                    const double beamBody[3], double sy, double sz,
                                    const double up[3], double h1, double seaSigmaHM, double wavelengthM,
                                    const sim::VehicleState& target, const double dUnit[3], double rangeM,
                                    double directGainDb, const Scene& scene) {
    constexpr double kWgs84A = 6378137.0;
    constexpr double kWgs84E2 = 6.69437999014e-3;
    constexpr double kRe43 = (4.0 / 3.0) * 6371000.0;
    if (!(h1 > 0.0) || !(rangeM > 1.0)) return 0.0;
    const double tgtGround = scene.surfaceHeightM(target.latitudeRad, target.longitudeRad);
    if (!std::isfinite(tgtGround)) return 0.0;
    const double sl = std::sin(target.latitudeRad), cl = std::cos(target.latitudeRad);
    const double tu[3] = {cl * std::cos(target.longitudeRad), cl * std::sin(target.longitudeRad), sl};
    const double nTgt = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sl * sl);
    const double h2 = dot(target.positionEcef, tu) - nTgt * (1.0 - kWgs84E2 * sl * sl) - tgtGround;
    if (!(h2 > 0.0)) return 0.0;

    const double dVec[3] = {dUnit[0] * rangeM, dUnit[1] * rangeM, dUnit[2] * rangeM};
    const double dUp = dot(dVec, up);
    const double horiz[3] = {dVec[0] - dUp * up[0], dVec[1] - dUp * up[1], dVec[2] - dUp * up[2]};
    const double horizLen = std::sqrt(horiz[0] * horiz[0] + horiz[1] * horiz[1] + horiz[2] * horiz[2]);
    if (!(horizLen > 1.0)) return 0.0;

    const double gDist = std::sqrt(std::max(rangeM * rangeM - (h2 - h1) * (h2 - h1), 1.0));
    const double horizonDist = std::sqrt(2.0 * kRe43 * h1) + std::sqrt(2.0 * kRe43 * h2);
    if (gDist >= horizonDist) return 0.0;

    // Fishback / Blake (1986) spherical specular reflection point (G1, G2)
    const double p = std::sqrt((4.0 / 3.0) * (kRe43 * (h1 + h2) + 0.25 * gDist * gDist));
    const double sinArg = std::clamp((2.0 * kRe43 * gDist * (h2 - h1)) / std::max(p * p * p, 1e-9), -1.0, 1.0);
    const double zeta = std::asin(sinArg);
    const double g1 = 0.5 * gDist - p * std::sin(zeta / 3.0);
    const double g2 = gDist - g1;
    if (!(g1 > 1e-3 && g2 > 1e-3)) return 0.0;

    const double h1Eff = h1 - (g1 * g1) / (2.0 * kRe43);
    const double h2Eff = h2 - (g2 * g2) / (2.0 * kRe43);
    if (!(h1Eff > 0.0 && h2Eff > 0.0)) return 0.0;

    const double sinPsi = (h1Eff + h2Eff) / std::hypot(gDist, h1Eff + h2Eff);
    // Specular two-way lobing/nulling is physically significant at low grazing angles (< ~8 deg)
    if (!(sinPsi > 1e-6) || sinPsi >= 0.14) return 0.0;

    const double reflFrac = std::clamp(g1 / gDist, 0.0, 1.0);
    const double reflEcef[3] = {
        own.positionEcef[0] + reflFrac * dVec[0],
        own.positionEcef[1] + reflFrac * dVec[1],
        own.positionEcef[2] + reflFrac * dVec[2]};
    double reflLat = 0.0, reflLon = 0.0, reflAlt = 0.0;
    geodetic(reflEcef, reflLat, reflLon, reflAlt);
    const double reflGround = scene.surfaceHeightM(reflLat, reflLon);
    const bool overSea = std::isfinite(reflGround) && reflGround <= 0.0;
    if (!overSea && spec.errors.reflectionCoefficient == 0.0) return 0.0;

    const double thetaImg = std::atan2(h1 + (g1 * g1) / (2.0 * kRe43), g1);
    const double cImg = std::cos(thetaImg), sImg = std::sin(thetaImg);
    const double imDirEcef[3] = {
        cImg * horiz[0] / horizLen - sImg * up[0],
        cImg * horiz[1] / horizLen - sImg * up[1],
        cImg * horiz[2] / horizLen - sImg * up[2]};
    const double imBody[3] = {
        r[0] * imDirEcef[0] + r[3] * imDirEcef[1] + r[6] * imDirEcef[2],
        r[1] * imDirEcef[0] + r[4] * imDirEcef[1] + r[7] * imDirEcef[2],
        r[2] * imDirEcef[0] + r[5] * imDirEcef[1] + r[8] * imDirEcef[2]};

    double imGainLin = 0.0;
    if (spec.aperture.electronic) {
        imGainLin = (spec.azimuthFaces == 1)
                        ? pattern.gain(imBody, sy, sz)
                        : multiFaceGain(pattern, spec.azimuthFaces, imBody, beamBody);
    } else {
        double y[3] = {-beamBody[1], beamBody[0], 0.0};
        const double yl = std::hypot(y[0], y[1]);
        if (yl < 1e-9) y[0] = 0.0, y[1] = 1.0, y[2] = 0.0;
        else y[0] /= yl, y[1] /= yl;
        const double z[3] = {beamBody[1] * y[2] - beamBody[2] * y[1],
                             beamBody[2] * y[0] - beamBody[0] * y[2],
                             beamBody[0] * y[1] - beamBody[1] * y[0]};
        const double face[3] = {dot(imBody, beamBody), dot(imBody, y), dot(imBody, z)};
        imGainLin = pattern.gain(face);
    }
    const double dirGainLin = std::pow(10.0, directGainDb / 10.0);
    const double gImgOverDir = (dirGainLin > 1e-12 && imGainLin > 0.0) ? std::sqrt(imGainLin / dirGainLin) : 0.0;
    if (!(gImgOverDir > 1e-3)) return 0.0;

    const double divergenceD = 1.0 / std::sqrt(1.0 + (2.0 * g1 * g2) / (kRe43 * gDist * sinPsi));
    const double pathDiffM = (4.0 * h1Eff * h2Eff) / (std::hypot(gDist, h1Eff + h2Eff) + std::hypot(gDist, h2Eff - h1Eff));
    const std::complex<double> gamma = overSea
                                           ? MeasurementErrors::fresnelReflection(sinPsi, spec.frequencyHz, spec.polarizationRad, true)
                                           : std::complex<double>(spec.errors.reflectionCoefficient, 0.0);
    const double roughnessRhoS = overSea
                                     ? MeasurementErrors::roughSurfaceSpecularFactor(seaSigmaHM, sinPsi, wavelengthM)
                                     : 1.0;
    return MeasurementErrors::twoWayMultipathSnrDb(pathDiffM, wavelengthM, gamma, divergenceD, roughnessRhoS, gImgOverDir);
}

} // namespace

void Radar::dwell(double time, double az, double el, const sim::VehicleState& own, const Scene& scene) {
    if (search_.signalLevel) return dwellSignal(time, az, el, own, scene);
    constexpr std::size_t kMax = 512;
    std::uint32_t ids[kMax];
    const sim::VehicleState* states[kMax];
    const std::size_t n = scene.targets(ids, states, kMax);
    double r[9];
    core::attitude::bodyToEcefFromQuaternion(own.attitudeEcefToBody, r); // ecef = r body
    const double beamBody[3] = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), -std::sin(el)};
    double beam[3];
    for (int i = 0; i < 3; ++i) beam[i] = r[3 * i] * beamBody[0] + r[3 * i + 1] * beamBody[1] + r[3 * i + 2] * beamBody[2];
    double vOwn[3];
    velocityEcef(own, vOwn);
    const double speed = std::sqrt(dot(vOwn, vOwn));
    double north[3], east[3], down[3];
    ned(own.latitudeRad, own.longitudeRad, north, east, down);
    // The main beam's ground clutter on a 4/3-Earth refracted sphere (consistent with clutterMap()):
    // a shallow look-down beam that passes above the 4/3-Earth radar horizon hits zero ground and
    // must not falsely notch targets against empty sky.
    constexpr double kEffEarthR = (4.0 / 3.0) * 6371e3;
    const double sinDep = std::clamp(dot(beam, down), -1.0, 1.0);
    bool mainBeamClutter = false;
    if (scene.hasGround() && sinDep > 0.0) {
        const double hAgl = std::max(0.0, own.altitudeAglM);
        const double rOwn = kEffEarthR + hAgl;
        const double disc = rOwn * rOwn * sinDep * sinDep - hAgl * (2.0 * kEffEarthR + hAgl);
        if (disc >= 0.0) {
            const double groundRangeM = rOwn * sinDep - std::sqrt(disc);
            mainBeamClutter = groundRangeM < search_.rangeScaleM;
        }
    }
    const double clutterRate = -dot(vOwn, beam); // (a ground point's range rate along the beam: positive opening)
    const double lambda = kLight / spec_.frequencyHz;
    const double bwAz = pattern_.beamwidthRad(false), bwEl = pattern_.beamwidthRad(true);
    const double sy = beamBody[1], sz = beamBody[2];
    // the dwell's threshold: its false-alarm time's, among its resolution cells
    const double cells = resolutionCells(search_.mode, dwellS_, search_.rangeScaleM, speed);
    const double pfa = dwellPfa(search_.mode, dwellS_, search_.rangeScaleM, speed);
    // External noise jamming (SIM-M05 / MS-9b): raises effective noise PSD
    // from N0 = k*T0*F to N0 + J0, degrading SNR by 10*log10(1 + J0/N0) dB.
    const double rxBwHz = std::max(1.0 / std::max(dwellS_, 1e-6), 0.5 * kLight / std::max(spec_.rangeResolutionM, 1.0));
    const double j0WHz = scene.jammingDensityWHz(spec_.frequencyHz, rxBwHz, az, el, pattern_,
                                                 spec_.azimuthFaces, spec_.aperture.electronic, own);
    const double n0WHz = std::pow(10.0, (kKT0DbW + spec_.noiseFigureDb) / 10.0);
    const double jamDegradationDb = (j0WHz > 0.0 && n0WHz > 0.0) ? (10.0 * std::log10(1.0 + j0WHz / n0WHz)) : 0.0;
    const double stareBoostDb =
        (search_.sectorStare && spec_.sectorStareBoostDb > 0.0 &&
         std::fabs(std::remainder(az - search_.azimuthCentreRad, 2.0 * kPi)) <= search_.azimuthHalfWidthRad)
            ? spec_.sectorStareBoostDb
            : 0.0;
    auto& found = dwellFoundBuf_;
    found.clear();
    // a measurement's errors, as its SNR (linear) gives them (range resolution, monopulse beam splitting, Doppler
    // resolution), none below its card's floors (SIM-M01): the same draws scaled, so the floors change no detection
    auto measured = [&](Detection& det, double s, double dwellTime) {
        const double root = std::sqrt(2.0 * std::max(s, 1.0));
        const double doppler = lambda / 2.0 / dwellTime;
        det.sigma[0] = floored(bwEl / (spec_.monopulseSlope * root), spec_.angleFloorBeamwidths * bwEl);
        det.sigma[1] = floored(bwAz / (spec_.monopulseSlope * root), spec_.angleFloorBeamwidths * bwAz);
        det.sigma[2] = floored(spec_.rangeResolutionM / root, spec_.rangeFloorResolutions * spec_.rangeResolutionM);
        det.sigma[3] = floored(doppler / root, spec_.rangeRateFloorResolutions * doppler);
    };
    const double maxOffRad = 3.0 * std::max(bwAz, bwEl);
    const double cosMaxOff = maxOffRad < kPi ? std::cos(maxOffRad) : -2.0;
    const double coarseRangeM = search_.rangeScaleM + 2000.0;
    const double coarseRangeSq = coarseRangeM * coarseRangeM;
    const double dwell = dwellS_;
    const double invLambda2_4Pi = (4.0 * kPi) / (lambda * lambda);
    const double baseSnrDb = 10.0 * std::log10(spec_.averagePowerW) + 10.0 * std::log10(dwell) -
                             kKT0DbW - spec_.noiseFigureDb - spec_.systemLossDb +
                             spec_.classCalibrationDb + stareBoostDb - jamDegradationDb;
    // Hoist dwell-invariant precipitation volume clutter parameters once per dwell (zero cost when clear).
    const double rainRateMmH = scene.rainRateMmH();
    const bool hasRainClutter = std::isfinite(rainRateMmH) && rainRateMmH > 0.0;
    double rainTopM = 3500.0, rainFreezeM = 3500.0, rainTurb01 = 0.0, rainPeakGainDb = 0.0;
    double rainWindEcef[3] = {0.0, 0.0, 0.0};
    double rainDopplerResMs = 0.0;
    if (hasRainClutter) {
        rainTopM = scene.rainTopM();
        rainFreezeM = scene.freezingLevelM();
        rainTurb01 = std::clamp(scene.turbulence01(), 0.0, 1.0);
        double wNed[3] = {0.0, 0.0, 0.0};
        scene.windNedMs(wNed);
        for (int i = 0; i < 3; ++i) {
            rainWindEcef[i] = wNed[0] * north[i] + wNed[1] * east[i] + wNed[2] * down[i];
        }
        const int prfN = std::max(1, search_.mode == Mode::VelocitySearch ? spec_.highPrfs : spec_.mediumPrfs);
        rainDopplerResMs = lambda / (2.0 * std::max(dwell / static_cast<double>(prfN), 1e-4));
        if (spec_.aperture.electronic) {
            rainPeakGainDb = spec_.azimuthFaces == 1
                                 ? pattern_.gainDbi(beamBody, sy, sz)
                                 : 10.0 * std::log10(multiFaceGain(pattern_, spec_.azimuthFaces, beamBody, beamBody));
        } else {
            const double onAxis[3] = {1.0, 0.0, 0.0};
            rainPeakGainDb = pattern_.gainDbi(onAxis);
        }
    }
    // Hoist dwell-invariant multipath ownship geometry once per dwell (0-ULP no-op when !hasGround or surfaceHeight is NaN).
    const double mpUp[3] = {-down[0], -down[1], -down[2]};
    double mpH1 = 0.0, mpSeaSigmaHM = 0.0;
    bool mpEnabled = false;
    if (scene.hasGround()) {
        const double ownGround = scene.surfaceHeightM(own.latitudeRad, own.longitudeRad);
        if (std::isfinite(ownGround)) {
            constexpr double kWgs84A = 6378137.0, kWgs84E2 = 6.69437999014e-3;
            const double so = std::sin(own.latitudeRad);
            const double nOwn = kWgs84A / std::sqrt(1.0 - kWgs84E2 * so * so);
            mpH1 = dot(own.positionEcef, mpUp) - nOwn * (1.0 - kWgs84E2 * so * so) - ownGround;
            if (mpH1 > 0.0) {
                mpSeaSigmaHM = MeasurementErrors::seaRmsHeightFromWindM(scene.surfaceWindMs());
                mpEnabled = true;
            }
        }
    }
    for (std::size_t k = 0; k < n; ++k) {
        const sim::VehicleState& t = *states[k];
        const double rawDx = t.positionEcef[0] - own.positionEcef[0];
        const double rawDy = t.positionEcef[1] - own.positionEcef[1];
        const double rawDz = t.positionEcef[2] - own.positionEcef[2];
        const double rawDistSq = rawDx * rawDx + rawDy * rawDy + rawDz * rawDz;
        if (rawDistSq > coarseRangeSq) continue;
        // Exact conservative cone pre-cull using dot(d, beam) == dot(db, beamBody) and |vt*lag| <= L1(vNed)*lag:
        // eliminates 4x sin/cos velocityEcef() and matrix rotation for the ~95% of targets far outside the 3*bw main lobe
        // with zero physical approximation (0-ULP bit-identical detections and RNG consumption).
        if (cosMaxOff > 0.0) {
            const double lagPad = (std::fabs(t.velocityNedMs[0]) + std::fabs(t.velocityNedMs[1]) + std::fabs(t.velocityNedMs[2]) + 1.0) * lag_;
            const double proj = rawDx * beam[0] + rawDy * beam[1] + rawDz * beam[2];
            if (proj + lagPad <= 0.0) continue;
            const double rawDist = std::sqrt(rawDistSq);
            if (rawDist > lagPad + 1.0 && (proj + lagPad) < (cosMaxOff - 1e-9) * (rawDist - lagPad)) continue;
        }
        double vt[3];
        velocityEcef(t, vt);
        double d[3] = {rawDx - vt[0] * lag_, rawDy - vt[1] * lag_,
                       rawDz - vt[2] * lag_}; // (where it was at the dwell's time: lag_)
        const double range = std::sqrt(dot(d, d));
        if (!(range > 1.0) || range > search_.rangeScaleM) continue;
        for (double& c : d) c /= range;
        // the target in the body axes; far off the beam: none of its main lobe
        const double db[3] = {r[0] * d[0] + r[3] * d[1] + r[6] * d[2], r[1] * d[0] + r[4] * d[1] + r[7] * d[2], r[2] * d[0] + r[5] * d[1] + r[8] * d[2]};
        if (dot(db, beamBody) < cosMaxOff) continue;
        if (spec_.iffCapable && ids[k] < kDecoyIds) {
            interrogateIff(ids[k], t, time, own, scene);
        }
        double gain;
        if (spec_.aperture.electronic) {
            gain = spec_.azimuthFaces==1?pattern_.gainDbi(db, sy, sz):10*std::log10(multiFaceGain(pattern_,spec_.azimuthFaces,db,beamBody));
        } else { // the antenna pointed along the beam: the target in its own frame
            double y[3] = {-beamBody[1], beamBody[0], 0.0};
            const double yl = std::hypot(y[0], y[1]);
            if (yl < 1e-9) y[0] = 0.0, y[1] = 1.0, y[2] = 0.0;
            else y[0] /= yl, y[1] /= yl;
            const double z[3] = {beamBody[1] * y[2] - beamBody[2] * y[1], beamBody[2] * y[0] - beamBody[0] * y[2], beamBody[0] * y[1] - beamBody[1] * y[0]};
            const double face[3] = {dot(db, beamBody), dot(db, y), dot(db, z)};
            gain = pattern_.gainDbi(face);
        }
        double fluct = 1.0;
        const double sigma = scene.sigma(ids[k], spec_.frequencyHz, spec_.polarizationRad, fluct);
        if (!(sigma > 0.0)) continue;
        const double rate = (vt[0] - vOwn[0]) * d[0] + (vt[1] - vOwn[1]) * d[1] + (vt[2] - vOwn[2]) * d[2]; // positive opening
        // pulse-Doppler clutter
        if (mainBeamClutter && std::fabs(rate - clutterRate) < spec_.notchMs) continue;     // notched with the main beam's
        const bool inSidelobeBand = std::fabs(rate) < speed;                                 // the side lobes' band
        if (search_.mode == Mode::VelocitySearch && (inSidelobeBand || rate > 0.0)) continue; // (high PRF: closing, clear of it)
        const double loss = scene.pathLossDb(ids[k], spec_.frequencyHz);
        double snr = baseSnrDb + 2.0 * gain + 10.0 * std::log10(invLambda2_4Pi * sigma) - 2.0 * loss;
        if (mpEnabled) {
            snr += evaluateTwoWayMultipathSnrDb(spec_, pattern_, own, r, beamBody, sy, sz,
                                                mpUp, mpH1, mpSeaSigmaHM, lambda,
                                                t, d, range, gain, scene);
        }
        if (scene.hasGround() && inSidelobeBand && search_.mode != Mode::VelocitySearch) snr -= spec_.sidelobeClutterDb;
        if (hasRainClutter) {
            const double sigmaRain = rainVolumeClutterRcsM2(
                rainRateMmH, spec_.frequencyHz, range, bwAz, bwEl,
                spec_.rangeResolutionM, t.altitudeMslM, rainFreezeM, rainTopM);
            if (sigmaRain > 0.0) {
                // Gunn-Kinzer terminal drop fall speed (~4-9 m/s rain, ~1.5 m/s snow above freezing level)
                const double fallMs = (t.altitudeMslM <= rainFreezeM)
                                          ? std::min(9.0, 4.0 + 0.12 * rainRateMmH)
                                          : 1.5;
                const double vRainEcef[3] = {
                    rainWindEcef[0] + fallMs * down[0],
                    rainWindEcef[1] + fallMs * down[1],
                    rainWindEcef[2] + fallMs * down[2]};
                const double rainMeanRate = (vRainEcef[0] - vOwn[0]) * d[0] +
                                            (vRainEcef[1] - vOwn[1]) * d[1] +
                                            (vRainEcef[2] - vOwn[2]) * d[2];
                // Nathanson (1999) Eq. 6.24 rain Doppler spread: turbulence + vertical wind shear across beam + fall dispersion
                const double sigTurb = 1.0 + 3.0 * rainTurb01;
                const double sigShear = std::min(6.0, 0.002 * range * bwEl);
                const double sigRain = std::sqrt(sigTurb * sigTurb + sigShear * sigShear + 1.0);
                const double overlap = rainDopplerOverlapFactor(rate, rainMeanRate, sigRain, rainDopplerResMs);
                if (overlap > 1e-12) {
                    const double cnrRainDb = baseSnrDb + 2.0 * rainPeakGainDb +
                                             10.0 * std::log10(invLambda2_4Pi * sigmaRain * overlap) - 2.0 * loss;
                    if (cnrRainDb > -30.0) {
                        snr -= 10.0 * std::log10(1.0 + std::pow(10.0, std::min(cnrRainDb, 120.0) / 10.0));
                    }
                }
            }
        }
        const double s = std::pow(10.0, snr / 10.0);
        const double pd = dwellPd(snr, fluctuationOf(fluct), search_.mode, pfa);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        if (u(rng_) >= pd) continue;
        // measured: errors that shrink with the SNR
        std::normal_distribution<double> g(0.0, 1.0);
        Detection det;
        det.timeS = time;
        det.truth = ids[k];
        measured(det, s, dwell);
        det.rangeM = range + g(rng_) * det.sigma[2];
        det.azimuthRad = std::atan2(db[1], db[0]) + g(rng_) * det.sigma[1];
        det.elevationRad = std::atan2(-db[2], std::hypot(db[0], db[1])) + g(rng_) * det.sigma[0];
        det.rangeRateMs = rate + g(rng_) * det.sigma[3];
        det.snrDb = snr;
        found.push_back(det);
    }
    // Coherent DRFM false targets / RGPO / VGPO repeater echoes (evaluated through the same
    // pulse-Doppler notch, sidelobe clutter, detection probability, and measurement noise).
    {
        auto& drfm = dwellDrfmBuf_;
        drfm.clear();
        scene.deceptionEchoes(spec_.frequencyHz, rxBwHz, spec_.averagePowerW, dwellS_,
                              spec_.noiseFigureDb, spec_.systemLossDb, spec_.classCalibrationDb,
                              az, el, pattern_, spec_.azimuthFaces, spec_.aperture.electronic,
                              own, r, vOwn, drfm);
        for (const FalseEcho& fe : drfm) {
            if (!(fe.rangeM > 1.0) || fe.rangeM > search_.rangeScaleM) continue;
            if (mainBeamClutter && std::fabs(fe.rangeRateMs - clutterRate) < spec_.notchMs) continue;
            const bool inSidelobeBand = std::fabs(fe.rangeRateMs) < speed;
            if (search_.mode == Mode::VelocitySearch && (inSidelobeBand || fe.rangeRateMs > 0.0)) continue;
            double snr = fe.snrDb + stareBoostDb - jamDegradationDb;
            if (scene.hasGround() && inSidelobeBand && search_.mode != Mode::VelocitySearch) snr -= spec_.sidelobeClutterDb;
            const double s = std::pow(10.0, snr / 10.0);
            const double pd = dwellPd(snr, fluctuationOf(fe.fluctuation), search_.mode, pfa);
            std::uniform_real_distribution<double> u(0.0, 1.0);
            if (u(rng_) >= pd) continue;
            std::normal_distribution<double> g(0.0, 1.0);
            Detection det;
            det.timeS = time;
            det.truth = fe.id;
            measured(det, s, dwellS_);
            det.rangeM = fe.rangeM + g(rng_) * det.sigma[2];
            det.azimuthRad = fe.azimuthRad + g(rng_) * det.sigma[1];
            det.elevationRad = fe.elevationRad + g(rng_) * det.sigma[0];
            det.rangeRateMs = fe.rangeRateMs + g(rng_) * det.sigma[3];
            det.snrDb = snr;
            found.push_back(det);
        }
    }
    // false alarms: each of the dwell's resolution cells - its range bins within the range scale, by its Doppler
    // filters over the range rates it searches - crosses the threshold with the dwell's probability (its M of N's)
    {
        const bool high = search_.mode == Mode::VelocitySearch;
        const double span = rateSpanMs(search_.mode, speed);
        std::poisson_distribution<int> count(cells * pfa);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        const int alarms = count(rng_);
        const double threshold = 10.0 * std::log10(-std::log(pfa)); // (noise over the threshold: an SNR at it)
        for (int a = 0; a < alarms; ++a) {
            Detection det;
            det.timeS = time;
            det.truth = 0;
            det.rangeM = u(rng_) * search_.rangeScaleM;
            det.azimuthRad = az + (u(rng_) - 0.5) * bwAz;
            det.elevationRad = el + (u(rng_) - 0.5) * bwEl;
            det.rangeRateMs = high ? -u(rng_) * span : (u(rng_) - 0.5) * span;
            det.snrDb = threshold;
            measured(det, std::pow(10.0, threshold / 10.0), dwellS_);
            found.push_back(det);
            ++falseAlarms_;
        }
    }
    finish(time, az, el, own, r, vOwn, found,scene);
}

void Radar::finish(double time, double az, double el, const sim::VehicleState& own, const double r[9], const double vOwn[3],
                   std::vector<Detection>& found,const Scene& scene) {
    if(spec_.errors.enabled()) {
        errors_.advance(time);
        std::uint32_t ids[512];const sim::VehicleState* targets[512];
        const auto count=scene.targets(ids,targets,512);
        const double up[3]={std::cos(own.latitudeRad)*std::cos(own.longitudeRad),std::cos(own.latitudeRad)*std::sin(own.longitudeRad),std::sin(own.latitudeRad)};
        // Hoist dwell-invariant ownship ground elevation, WGS-84 height AGL, wavelength, and sea-surface roughness
        // once outside the per-detection loop (zero redundant terrain queries per detection).
        constexpr double kWgs84A=6378137.,kWgs84E2=6.69437999014e-3;
        constexpr double kRe43=(4.0/3.0)*6371000.0; // Blake/Barton 4/3 effective Earth radius (m)
        const bool multipathEligible = (spec_.errors.reflectionCoefficient != 0.0 && scene.hasGround());
        const double ownGround = multipathEligible ? scene.surfaceHeightM(own.latitudeRad, own.longitudeRad) : std::numeric_limits<double>::quiet_NaN();
        const double so = std::sin(own.latitudeRad);
        const double nOwn = kWgs84A / std::sqrt(1.0 - kWgs84E2 * so * so);
        const double h1 = std::isfinite(ownGround) ? (dot(own.positionEcef, up) - nOwn * (1.0 - kWgs84E2 * so * so) - ownGround) : 0.0;
        const double wavelengthM = kLight / spec_.frequencyHz;
        const double seaSigmaHM = multipathEligible ? MeasurementErrors::seaRmsHeightFromWindM(scene.surfaceWindMs()) : 0.0;
        auto& corrected = finishCorrectedBuf_;
        corrected.clear();
        corrected.reserve(found.size());
        for(auto det:found) {
            const double extent=det.truth?scene.targetExtentRmsM(det.truth):0;
            const auto bias=errors_.bias(det.azimuthRad,det.elevationRad,det.rangeM,extent);
            bool multipath=false,valid=true;
            if(multipathEligible && det.truth && h1 > 0.0)for(std::size_t i=0;i<count;++i)if(ids[i]==det.truth) {
                const auto& target=*targets[i];const double ground=scene.surfaceHeightM(target.latitudeRad,target.longitudeRad);
                if(!std::isfinite(ground))break;
                // Exact WGS-84 ellipsoid height AGL for target (avoids flat-Earth zenith drift at range).
                const double sl=std::sin(target.latitudeRad),cl=std::cos(target.latitudeRad);
                const double tu[3]={cl*std::cos(target.longitudeRad),cl*std::sin(target.longitudeRad),sl};
                const double nTgt=kWgs84A/std::sqrt(1.0-kWgs84E2*sl*sl);
                const double h2=dot(target.positionEcef,tu)-nTgt*(1.0-kWgs84E2*sl*sl)-ground;
                if(!(h2>0.0))break;

                double d[3],rd2=0.0;
                for(int k=0;k<3;++k){d[k]=target.positionEcef[k]-own.positionEcef[k];rd2+=d[k]*d[k];}
                const double rd=std::sqrt(rd2);
                if(!(rd>1.0))break;
                const double dUp=dot(d,up);
                const double horiz[3]={d[0]-dUp*up[0],d[1]-dUp*up[1],d[2]-dUp*up[2]};
                const double horizLen=std::sqrt(horiz[0]*horiz[0]+horiz[1]*horiz[1]+horiz[2]*horiz[2]);
                if(!(horizLen>1.0))break;

                // Great-circle ground distance G and 4/3-Earth radio-horizon specular occlusion test
                const double gDist=std::sqrt(std::max(rd2-(h2-h1)*(h2-h1),1.0));
                const double horizonDist=std::sqrt(2.0*kRe43*h1)+std::sqrt(2.0*kRe43*h2);
                if(gDist>=horizonDist)break;

                // Fishback / Blake (1986) exact spherical specular reflection ground distances (G1, G2)
                const double p=std::sqrt(4.0/3.0*(kRe43*(h1+h2)+0.25*gDist*gDist));
                const double sinArg=std::clamp((2.0*kRe43*gDist*(h2-h1))/std::max(p*p*p,1e-9),-1.0,1.0);
                const double zeta=std::asin(sinArg);
                const double g1=0.5*gDist-p*std::sin(zeta/3.0);
                const double g2=gDist-g1;
                if(!(g1>1e-3 && g2>1e-3))break;

                // Curvature-reduced heights above the tangent plane at the specular reflection point
                const double h1Eff=h1-(g1*g1)/(2.0*kRe43);
                const double h2Eff=h2-(g2*g2)/(2.0*kRe43);
                if(!(h1Eff>0.0 && h2Eff>0.0))break;

                const double sinPsi=(h1Eff+h2Eff)/std::hypot(gDist,h1Eff+h2Eff);
                if(!(sinPsi>1e-6))break;
                // Blake / Barton spherical-Earth convex-surface divergence factor D in (0, 1]
                const double divergenceD=1.0/std::sqrt(1.0+(2.0*g1*g2)/(kRe43*gDist*sinPsi));
                // Miller-Brown-Vegh (1984) rough-sea coherent specular attenuation rho_s = exp(-2 g^2) I_0(2 g^2)
                // when specular bounce occurs over wind-roughened ocean (seaSigmaHM == 0 -> rho_s == 1.0 bit-exact).
                double roughnessRhoS = 1.0;
                if (seaSigmaHM > 0.0) {
                    const double reflFrac = std::clamp(g1 / gDist, 0.0, 1.0);
                    const double reflEcef[3] = {
                        own.positionEcef[0] + reflFrac * d[0],
                        own.positionEcef[1] + reflFrac * d[1],
                        own.positionEcef[2] + reflFrac * d[2]};
                    double reflLat = 0.0, reflLon = 0.0, reflAlt = 0.0;
                    geodetic(reflEcef, reflLat, reflLon, reflAlt);
                    const double reflGround = scene.surfaceHeightM(reflLat, reflLon);
                    if (std::isfinite(reflGround) && reflGround <= 0.0) {
                        roughnessRhoS = MeasurementErrors::roughSurfaceSpecularFactor(seaSigmaHM, sinPsi, wavelengthM);
                    }
                }
                const double effRefl=spec_.errors.reflectionCoefficient*divergenceD*roughnessRhoS;
                // Numerically stable spherical specular vs direct path-length difference
                const double difference=(4.0*h1Eff*h2Eff)/(std::hypot(gDist,h1Eff+h2Eff)+std::hypot(gDist,h2Eff-h1Eff));

                // Specular reflection point depression angle below ownship's local horizontal plane
                const double thetaImg=std::atan2(h1+(g1*g1)/(2.0*kRe43),g1);
                const double cImg=std::cos(thetaImg),sImg=std::sin(thetaImg);
                const double imDirEcef[3]={cImg*horiz[0]/horizLen-sImg*up[0],
                                           cImg*horiz[1]/horizLen-sImg*up[1],
                                           cImg*horiz[2]/horizLen-sImg*up[2]};
                std::array<double,3> direct{},image{},mixed{};
                for(std::size_t k=0;k<3;++k)for(std::size_t j=0;j<3;++j){
                    direct[k]+=r[3*j+k]*d[j]/rd;
                    image[k]+=r[3*j+k]*imDirEcef[j];
                }
                valid=MeasurementErrors::reflectedDirection(direct,image,difference,wavelengthM,effRefl,mixed);
                if(valid) {
                    det.azimuthRad+=std::remainder(std::atan2(mixed[1],mixed[0])-std::atan2(direct[1],direct[0]),2*kPi);
                    det.elevationRad+=std::atan2(-mixed[2],std::hypot(mixed[0],mixed[1]))-std::atan2(-direct[2],std::hypot(direct[0],direct[1]));
                    multipath=true;
                }
                break;
            }
            const double variance=errors_.angularVariance(det.rangeM,extent,multipath);
            det.azimuthRad+=bias[0];det.elevationRad+=bias[1];
            det.sigma[0]=std::sqrt(det.sigma[0]*det.sigma[0]+variance);det.sigma[1]=std::sqrt(det.sigma[1]*det.sigma[1]+variance);
            if(valid&&std::isfinite(det.azimuthRad)&&std::isfinite(det.elevationRad)&&std::isfinite(variance))corrected.push_back(det);
        }
        found.swap(corrected);
    }
    const double surfaceNs = (scene.hasGround() && !found.empty()) ? scene.surfaceRefractivityN() : 0.0;
    double upBody[3] = {0.0, 0.0, -1.0};
    if (surfaceNs > 0.0) {
        const double upEcef[3] = {
            std::cos(own.latitudeRad) * std::cos(own.longitudeRad),
            std::cos(own.latitudeRad) * std::sin(own.longitudeRad),
            std::sin(own.latitudeRad)};
        for (int k = 0; k < 3; ++k) {
            upBody[k] = r[k] * upEcef[0] + r[3 + k] * upEcef[1] + r[6 + k] * upEcef[2];
        }
    }
    for (Detection& det : found) {
        if (surfaceNs > 0.0 && det.rangeM > 1.0 && std::isfinite(det.azimuthRad) && std::isfinite(det.elevationRad)) {
            const double ca = std::cos(det.azimuthRad), sa = std::sin(det.azimuthRad);
            const double ce = std::cos(det.elevationRad), se = std::sin(det.elevationRad);
            const double dirBody[3] = {ce * ca, ce * sa, -se};
            const double sinElEarth = std::clamp(dot(dirBody, upBody), -1.0, 1.0);
            const double h1Msl = std::max(0.0, std::isfinite(own.altitudeMslM) ? own.altitudeMslM : 0.0);
            constexpr double kEarthR = 6371000.0;
            const double cosElSq = std::max(0.0, 1.0 - sinElEarth * sinElEarth);
            const double h2Msl = std::max(0.0, h1Msl + det.rangeM * sinElEarth +
                                                   (det.rangeM * det.rangeM * cosElSq) / (2.0 * kEarthR));
            const double bendRad = MeasurementErrors::troposphericElevationBendingRad(h1Msl, h2Msl, det.rangeM, surfaceNs);
            if (bendRad > 0.0) {
                double zenTang[3] = {
                    upBody[0] - sinElEarth * dirBody[0],
                    upBody[1] - sinElEarth * dirBody[1],
                    upBody[2] - sinElEarth * dirBody[2]};
                const double ztNorm = std::sqrt(dot(zenTang, zenTang));
                if (ztNorm > 1e-6) {
                    const double cb = std::cos(bendRad), sb = std::sin(bendRad) / ztNorm;
                    const double refr[3] = {
                        dirBody[0] * cb + zenTang[0] * sb,
                        dirBody[1] * cb + zenTang[1] * sb,
                        dirBody[2] * cb + zenTang[2] * sb};
                    det.azimuthRad = std::atan2(refr[1], refr[0]);
                    det.elevationRad = std::atan2(-refr[2], std::hypot(refr[0], refr[1]));
                }
            }
        }
        det.serial = detectionCount_++;
        const double mb[3] = {std::cos(det.elevationRad) * std::cos(det.azimuthRad), std::cos(det.elevationRad) * std::sin(det.azimuthRad),
                              -std::sin(det.elevationRad)};
        double p[3];
        for (int i = 0; i < 3; ++i) p[i] = own.positionEcef[i] + det.rangeM * (r[3 * i] * mb[0] + r[3 * i + 1] * mb[1] + r[3 * i + 2] * mb[2]);
        geodetic(p, det.latitudeRad, det.longitudeRad, det.heightM);
        detections_.push_back(det);
        if (detections_.size() > kKeep) detections_.pop_front();
    }
    if (search_.mode == Mode::VelocitySearch) {
        // A velocity-only look supplies no Cartesian update. Existing tracks
        // still age and expire; switching modes cannot freeze their lifetime.
        tracker_.step(time,{},[](const track::Track&){return track::MultiTargetTracker::Not;});
        return;
    }
    track(time, az, el, own, r, vOwn, found);
}

void Radar::dwellSignal(double time, double az, double el, const sim::VehicleState& own, const Scene& scene) {
    constexpr std::size_t kMax = 512;
    std::uint32_t ids[kMax];
    const sim::VehicleState* states[kMax];
    const std::size_t n = scene.targets(ids, states, kMax);
    double r[9];
    core::attitude::bodyToEcefFromQuaternion(own.attitudeEcefToBody, r); // ecef = r body
    const double beamBody[3] = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), -std::sin(el)};
    double beam[3];
    for (int i = 0; i < 3; ++i) beam[i] = r[3 * i] * beamBody[0] + r[3 * i + 1] * beamBody[1] + r[3 * i + 2] * beamBody[2];
    double vOwn[3];
    velocityEcef(own, vOwn);
    const double speed = std::sqrt(dot(vOwn, vOwn));
    const double lambda = kLight / spec_.frequencyHz;
    const double bwAz = pattern_.beamwidthRad(false), bwEl = pattern_.beamwidthRad(true);
    const double sy = beamBody[1], sz = beamBody[2];
    // Hoist dwell-invariant jamming PSD and sector-stare boost once per dwell (matches Radar::dwell).
    const double rxBwHz = std::max(1.0 / std::max(dwellS_, 1e-6), 0.5 * kLight / std::max(spec_.rangeResolutionM, 1.0));
    const double j0WHz = scene.jammingDensityWHz(spec_.frequencyHz, rxBwHz, az, el, pattern_,
                                                 spec_.azimuthFaces, spec_.aperture.electronic, own);
    const double n0WHz = std::pow(10.0, (kKT0DbW + spec_.noiseFigureDb) / 10.0);
    const double jamDegradationDb = (j0WHz > 0.0 && n0WHz > 0.0) ? (10.0 * std::log10(1.0 + j0WHz / n0WHz)) : 0.0;
    const double stareBoostDb =
        (search_.sectorStare && spec_.sectorStareBoostDb > 0.0 &&
         std::fabs(std::remainder(az - search_.azimuthCentreRad, 2.0 * kPi)) <= search_.azimuthHalfWidthRad)
            ? spec_.sectorStareBoostDb
            : 0.0;
    // the targets as the dwell's samples carry them: their SNR the radar equation's (as the detection level's, without
    // its clutter penalties: the signal level's clutter is its own), their monopulse ratios from their offset
    auto& echoes = signalEchoBuf_;
    echoes.clear();
    const double maxOffRad = 3.0 * std::max(bwAz, bwEl);
    const double cosMaxOff = maxOffRad < kPi ? std::cos(maxOffRad) : -2.0;
    const double invLambda2_4Pi = (4.0 * kPi) / (lambda * lambda);
    const double baseSnrDb = 10.0 * std::log10(spec_.averagePowerW) + 10.0 * std::log10(dwellS_) -
                             kKT0DbW - spec_.noiseFigureDb - spec_.systemLossDb +
                             spec_.classCalibrationDb + stareBoostDb - jamDegradationDb;
    double sigMpUp[3] = {0.0, 0.0, 1.0};
    double sigMpH1 = 0.0, sigMpSeaSigmaHM = 0.0;
    bool sigMpEnabled = false;
    if (scene.hasGround()) {
        const double ownGround = scene.surfaceHeightM(own.latitudeRad, own.longitudeRad);
        if (std::isfinite(ownGround)) {
            constexpr double kWgs84A = 6378137.0, kWgs84E2 = 6.69437999014e-3;
            const double so = std::sin(own.latitudeRad), co = std::cos(own.latitudeRad);
            sigMpUp[0] = co * std::cos(own.longitudeRad);
            sigMpUp[1] = co * std::sin(own.longitudeRad);
            sigMpUp[2] = so;
            const double nOwn = kWgs84A / std::sqrt(1.0 - kWgs84E2 * so * so);
            sigMpH1 = dot(own.positionEcef, sigMpUp) - nOwn * (1.0 - kWgs84E2 * so * so) - ownGround;
            if (sigMpH1 > 0.0) {
                sigMpSeaSigmaHM = MeasurementErrors::seaRmsHeightFromWindM(scene.surfaceWindMs());
                sigMpEnabled = true;
            }
        }
    }
    for (std::size_t k = 0; k < n; ++k) {
        const sim::VehicleState& t = *states[k];
        const double rawDx = t.positionEcef[0] - own.positionEcef[0];
        const double rawDy = t.positionEcef[1] - own.positionEcef[1];
        const double rawDz = t.positionEcef[2] - own.positionEcef[2];
        if (cosMaxOff > 0.0) {
            const double lagPad = (std::fabs(t.velocityNedMs[0]) + std::fabs(t.velocityNedMs[1]) + std::fabs(t.velocityNedMs[2]) + 1.0) * lag_;
            const double proj = rawDx * beam[0] + rawDy * beam[1] + rawDz * beam[2];
            if (proj + lagPad <= 0.0) continue;
            const double rawDist = std::sqrt(rawDx * rawDx + rawDy * rawDy + rawDz * rawDz);
            if (rawDist > lagPad + 1.0 && (proj + lagPad) < (cosMaxOff - 1e-9) * (rawDist - lagPad)) continue;
        }
        double vt[3];
        velocityEcef(t, vt);
        double d[3] = {rawDx - vt[0] * lag_, rawDy - vt[1] * lag_,
                       rawDz - vt[2] * lag_}; // (where it was at the dwell's time: lag_)
        const double range = std::sqrt(dot(d, d));
        if (!(range > 1.0)) continue;
        for (double& c : d) c /= range;
        const double db[3] = {r[0] * d[0] + r[3] * d[1] + r[6] * d[2], r[1] * d[0] + r[4] * d[1] + r[7] * d[2], r[2] * d[0] + r[5] * d[1] + r[8] * d[2]};
        if (dot(db, beamBody) < cosMaxOff) continue;
        if (spec_.iffCapable && ids[k] < kDecoyIds) {
            interrogateIff(ids[k], t, time, own, scene);
        }
        double gain;
        if (spec_.aperture.electronic) {
            gain = spec_.azimuthFaces==1?pattern_.gainDbi(db, sy, sz):10*std::log10(multiFaceGain(pattern_,spec_.azimuthFaces,db,beamBody));
        } else {
            double y[3] = {-beamBody[1], beamBody[0], 0.0};
            const double yl = std::hypot(y[0], y[1]);
            if (yl < 1e-9) y[0] = 0.0, y[1] = 1.0, y[2] = 0.0;
            else y[0] /= yl, y[1] /= yl;
            const double z[3] = {beamBody[1] * y[2] - beamBody[2] * y[1], beamBody[2] * y[0] - beamBody[0] * y[2], beamBody[0] * y[1] - beamBody[1] * y[0]};
            const double face[3] = {dot(db, beamBody), dot(db, y), dot(db, z)};
            gain = pattern_.gainDbi(face);
        }
        double fluct = 1.0;
        const double sigma = scene.sigma(ids[k], spec_.frequencyHz, spec_.polarizationRad, fluct);
        if (!(sigma > 0.0)) continue;
        const double loss = scene.pathLossDb(ids[k], spec_.frequencyHz);
        double snr = baseSnrDb + 2.0 * gain + 10.0 * std::log10(invLambda2_4Pi * sigma) - 2.0 * loss;
        if (sigMpEnabled) {
            snr += evaluateTwoWayMultipathSnrDb(spec_, pattern_, own, r, beamBody, sy, sz,
                                                sigMpUp, sigMpH1, sigMpSeaSigmaHM, lambda,
                                                t, d, range, gain, scene);
        }
        signal::Echo e;
        e.rangeM = range;
        e.rangeRateMs = (vt[0] - vOwn[0]) * d[0] + (vt[1] - vOwn[1]) * d[1] + (vt[2] - vOwn[2]) * d[2];
        e.snr = std::pow(10.0, snr / 10.0);
        const Fluctuation f = fluctuationOf(fluct);
        e.fluctuation = f == Fluctuation::Steady ? 0 : f == Fluctuation::Rayleigh ? 1 : 2;
        double dAz = std::atan2(db[1], db[0]) - az;
        if (spec_.rotationRpm > 0.0) dAz = std::remainder(dAz, 2.0 * kPi);
        const double dEl = std::atan2(-db[2], std::hypot(db[0], db[1])) - el;
        e.monopulseAz = spec_.monopulseSlope * dAz / bwAz;
        e.monopulseEl = spec_.monopulseSlope * dEl / bwEl;
        e.truth = ids[k];
        echoes.push_back(e);
    }
    // Coherent DRFM deception echoes into signal-level range-Doppler CFAR processing.
    {
        auto& drfm = dwellDrfmBuf_;
        drfm.clear();
        scene.deceptionEchoes(spec_.frequencyHz, rxBwHz, spec_.averagePowerW, dwellS_,
                              spec_.noiseFigureDb, spec_.systemLossDb, spec_.classCalibrationDb,
                              az, el, pattern_, spec_.azimuthFaces, spec_.aperture.electronic,
                              own, r, vOwn, drfm);
        for (const FalseEcho& fe : drfm) {
            if (!(fe.rangeM > 1.0)) continue;
            signal::Echo e;
            e.rangeM = fe.rangeM;
            e.rangeRateMs = fe.rangeRateMs;
            e.snr = std::pow(10.0, (fe.snrDb + stareBoostDb - jamDegradationDb) / 10.0);
            const Fluctuation f = fluctuationOf(fe.fluctuation);
            e.fluctuation = f == Fluctuation::Steady ? 0 : f == Fluctuation::Rayleigh ? 1 : 2;
            double dAz = fe.azimuthRad - az;
            if (spec_.rotationRpm > 0.0) dAz = std::remainder(dAz, 2.0 * kPi);
            const double dEl = fe.elevationRad - el;
            e.monopulseAz = spec_.monopulseSlope * dAz / bwAz;
            e.monopulseEl = spec_.monopulseSlope * dEl / bwEl;
            e.truth = fe.id;
            echoes.push_back(e);
        }
    }
    signal::Settings set;
    set.reportAmbiguities=true;
    const bool high=search_.mode==Mode::VelocitySearch;
    set.velocityOnly=high;set.knownNoiseThreshold=high;
    const int intervals = static_cast<int>(waveform_.intervals.size());
    // the interval threshold for the false-alarm time: its peak survival (a simulation, ~20 ms) kept while the
    // threshold stays within 20 % of where it was found - it changes slowly with it
    const double pfaDwell = dwellPfa(search_.mode, dwellS_, search_.rangeScaleM, speed);
    double receiverCells=0;
    for(const auto& iv:waveform_.intervals)receiverCells+=static_cast<double>(iv.gates-iv.blankedGates)*iv.pulses;
    // A known receiver-power threshold controls the union of tested high-PRF
    // cells. Range is ambiguous and is not a CA-CFAR reference dimension.
    double p = high ? std::min(.5,-std::expm1(-dwellS_/spec_.falseAlarmTimeS)/std::max(1.,receiverCells))
                    : signalQ_ > 0.0 ? signal::intervalPfa(pfaDwell, waveform_, set.coincidence, signalQ_) : 0.0;
    if (!high && (!(signalQ_ > 0.0) || std::fabs(p / signalQAt_ - 1.0) > 0.2)) {
        p = signal::intervalPfa(pfaDwell, waveform_, set.coincidence, set.cfarCells);
        signalQ_ = signal::peakSurvival(p, set.cfarCells), signalQAt_ = p;
        for (double& l : signalLossDb_) l = std::numeric_limits<double>::quiet_NaN();
    }
    // the detection level's SNR is the calibrated one, its losses (processing among them) lumped: the chain takes its
    // own processing loss look by look, so it is given back its mean for the target's fluctuation - against the
    // detection level as it detects, at its own interval threshold (it counts the PRFs' false agreements as C(n, m)
    // alone; the chain's, designed for the same false-alarm time, is the higher: every way they agree, the gates lost
    // while transmitting, the peaks' share) - so on average both levels detect alike
    auto lossDb = [&](int fluctuation) {
        double& l = signalLossDb_[static_cast<std::size_t>(std::clamp(fluctuation, 0, 2))];
        if (std::isnan(l)) l = signal::processingLossDb(waveform_, p, set.cfarCells, fluctuation, detectionIntervalPfa(search_.mode, pfaDwell),high);
        return l;
    };
    for (signal::Echo& e : echoes) e.snr *= std::pow(10.0, lossDb(e.fluctuation) / 10.0);
    // Ground clutter normalized to the same effective noise floor (N0 + J0) and sector-stare dwell
    // energy as target echoes (Richards / Skolnik SINR: S / (N0 + J0 + C) = (S/(N0+J0)) / (1 + C/(N0+J0))).
    const double scaleDb = 10.0 * std::log10(spec_.averagePowerW) + 10.0 * std::log10(dwellS_) - kKT0DbW - spec_.noiseFigureDb - spec_.systemLossDb +
                           spec_.classCalibrationDb + stareBoostDb - jamDegradationDb + lossDb(1); // (clutter: many scatterers, Rayleigh)
    if (scene.hasGround() || scene.rainRateMmH() > 0.0) {
        const auto t0 = std::chrono::steady_clock::now();
        clutterMap(own, r, vOwn, beamBody, scene, scaleDb, clutter_, set.mainBeamRateMs, set.altitudeM);
        signalStats_.clutterS += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        set.notchMs = scene.hasGround() ? spec_.notchMs : 0.0;
    } else {
        clutter_.clear();
    }
    set.pfaInterval = p;
    set.rangeScaleM = search_.rangeScaleM;
    set.maxRateMs = rateSpanMs(search_.mode, speed) / 2.0, set.minRateMs = -set.maxRateMs;
    if(high)set.minRateMs=std::max(set.minRateMs,-waveform_.intervals.front().ambiguousRateMs/2),set.maxRateMs=-speed;
    const auto hits = signal::dwell(waveform_, echoes, set, signalStream_, &signalStats_, &clutter_, &snapshot_);
    snapshotTimeS_ = time;
    // the processor's detections, measured as it measured them
    auto& found = dwellFoundBuf_;
    found.clear();
    found.reserve(hits.size());
    while(!unfoldLooks_.empty()&&time-unfoldLooks_.front().timeS>spec_.trackMemoryS)unfoldLooks_.pop_front();
    auto& thisLook = dwellUnfoldBuf_;
    auto& lookDetections = dwellLookDetBuf_;
    thisLook.clear();
    lookDetections.clear();
    for (const auto& h : hits) {
        Detection det;
        det.timeS = time;
        det.truth = h.truth;
        det.rangeM = h.rangeM;
        det.rangeRateMs = h.rangeRateMs;
        const double mAz = std::clamp(h.monopulseAz / spec_.monopulseSlope, -1.0, 1.0), mEl = std::clamp(h.monopulseEl / spec_.monopulseSlope, -1.0, 1.0);
        det.azimuthRad = az + mAz * bwAz;
        det.elevationRad = el + mEl * bwEl;
        det.snrDb = 10.0 * std::log10(std::max(h.snr, 1e-3));
        const double root = std::sqrt(2.0 * std::max(h.snr, 1.0));
        const double doppler = lambda / 2.0 / (dwellS_ / std::max(1, intervals));
        det.sigma[0] = bwEl / (spec_.monopulseSlope * root);
        det.sigma[1] = bwAz / (spec_.monopulseSlope * root);
        det.sigma[2] = spec_.rangeResolutionM / root;
        det.sigma[3] = doppler / root;
        if(!high) {
            // Temporal resolution uses raw receiver positions and their full
            // thermal covariance, before the separately modeled floor/glint/
            // boresight/multipath corrections in finish().
            double minimum=det.rangeM,maximum=det.rangeM;
            for(const auto& alias:h.hypotheses)minimum=std::min(minimum,alias[0]),maximum=std::max(maximum,alias[0]);
            const bool rangeResolved=maximum-minimum<waveform_.gateM/2;
            det.resolved=h.hypotheses.size()<=1;
            if(rangeResolved) {
                det.sigma[2]=std::hypot(det.sigma[2],std::max(maximum-det.rangeM,det.rangeM-minimum));
                const double ca=std::cos(det.azimuthRad),sa=std::sin(det.azimuthRad),ce=std::cos(det.elevationRad),se=std::sin(det.elevationRad);
                const double derivatives[3][3]={{ce*ca,ce*sa,-se},
                    {-det.rangeM*ce*sa,det.rangeM*ce*ca,0},{-det.rangeM*se*ca,-det.rangeM*se*sa,-det.rangeM*ce}};
                UnfoldCandidate current;current.look.timeS=time;current.rateSigmaMs=det.sigma[3];
                current.aliases=h.hypotheses;
                if(current.aliases.empty())current.aliases.push_back({det.rangeM,det.rangeRateMs});
                std::array<std::array<double,3>,3> axes{};
                for(std::size_t i=0;i<3;++i) {
                    current.ownVelocity[i]=vOwn[i];
                    for(std::size_t j=0;j<3;++j)for(std::size_t k=0;k<3;++k)axes[k][i]+=r[3*i+j]*derivatives[k][j];
                    current.direction[i]=axes[0][i];
                    current.look.position[i]=own.positionEcef[i]+det.rangeM*current.direction[i];
                }
                const double sigma[3]={det.sigma[2],det.sigma[1],det.sigma[0]};
                for(std::size_t i=0;i<3;++i)for(std::size_t j=0;j<3;++j)for(std::size_t k=0;k<3;++k)
                    current.look.covariance[3*i+j]+=axes[k][i]*axes[k][j]*sigma[k]*sigma[k];
                thisLook.push_back(std::move(current));lookDetections.push_back(found.size());
            }
        }
        if(high)det.sigma[2]=search_.rangeScaleM/std::sqrt(12.); // folded range is not a resolved position
        if (h.truth == 0) ++falseAlarms_;
        found.push_back(det);
    }
    const auto resolved=resolveAliases(thisLook,{unfoldLooks_.begin(),unfoldLooks_.end()},
        kMaxTargetSpeedMs,spec_.trackGate,std::max(spec_.trackProcessNoise,spec_.trackManeuverNoise));
    for(std::size_t i=0;i<thisLook.size();++i) {
        auto& det=found[lookDetections[i]];
        if(!det.resolved&&resolved[i])det.rangeM=(*resolved[i])[0],det.rangeRateMs=(*resolved[i])[1],det.resolved=true;
    }
    for(auto& det:found)if(!det.resolved) {
        // Legacy reports expose sigma rather than an alias list. Bound the
        // entire declared domain and exclude unresolved returns from tracks.
        det.sigma[2]=std::max(det.sigma[2],search_.rangeScaleM);
        det.sigma[3]=std::max(det.sigma[3],set.maxRateMs-set.minRateMs);
    }
    for(const auto& look:thisLook) {if(unfoldLooks_.size()>=512)unfoldLooks_.pop_front();unfoldLooks_.push_back(look.look);}
    // its floors (SIM-M01): an error the processing's own does not shrink below, each drawn from the signal level's
    // stream after the dwell's own draws (none at all where the card gives no floor), its spread added to what the
    // processing reports
    const double floors[4] = {spec_.angleFloorBeamwidths * bwEl, spec_.angleFloorBeamwidths * bwAz, spec_.rangeFloorResolutions * spec_.rangeResolutionM,
                              spec_.rangeRateFloorResolutions * lambda / 2.0 / (dwellS_ / std::max(1, intervals))};
    if (floors[0] > 0.0 || floors[1] > 0.0 || floors[2] > 0.0 || floors[3] > 0.0)
        for (Detection& det : found) {
            double* value[4] = {&det.elevationRad, &det.azimuthRad, &det.rangeM, &det.rangeRateMs};
            for (int k = 0; k < 4; ++k)
                if (floors[k] > 0.0) {
                    *value[k] += floors[k] * signalStream_.normal();
                    det.sigma[k] = floored(det.sigma[k], floors[k]);
                }
        }
    finish(time, az, el, own, r, vOwn, found,scene);
}

void Radar::clutterMap(const sim::VehicleState& own, const double r[9], const double vOwn[3], const double beamBody[3], const Scene& scene,
                       double scaleDb, signal::ClutterMap& out, double& mainBeamRateMs, double& altitudeM) const {
    const int n = static_cast<int>(waveform_.intervals.size());
    out.resize(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        const signal::Interval& iv = waveform_.intervals[static_cast<std::size_t>(i)];
        out[static_cast<std::size_t>(i)].assign(static_cast<std::size_t>(std::max(0, iv.gates - iv.blankedGates)) * static_cast<std::size_t>(iv.pulses), 0.0);
    }
    const double lambda = kLight / spec_.frequencyHz;
    const double bwAz = pattern_.beamwidthRad(false), bwEl = pattern_.beamwidthRad(true);
    // the local frame, the ground below and the sphere it lies on (4/3 the Earth's radius: refraction)
    double north[3], east[3], down[3];
    ned(own.latitudeRad, own.longitudeRad, north, east, down);
    const double below = scene.surfaceHeightM(own.latitudeRad, own.longitudeRad);
    const double h = std::max(1.0, std::isfinite(below) ? own.altitudeMslM - std::max(below, 0.0) : own.altitudeAglM);
    altitudeM = h;
    const double a = 4.0 / 3.0 * 6371e3;
    const double horizon = std::sqrt((a + h) * (a + h) - a * a);
    const double rMax = std::min({horizon, kClutterRangeM});
    // the beam in the local frame
    double beam[3];
    for (int i = 0; i < 3; ++i) beam[i] = r[3 * i] * beamBody[0] + r[3 * i + 1] * beamBody[1] + r[3 * i + 2] * beamBody[2];
    const double beamAz = std::atan2(dot(beam, east), dot(beam, north));
    const double beamDep = std::asin(std::clamp(dot(beam, down), -1.0, 1.0));
    mainBeamRateMs = beamDep > -bwEl ? -dot(vOwn, beam) : std::numeric_limits<double>::quiet_NaN();
    const double sy = beamBody[1], sz = beamBody[2];
    // Hoist mechanical antenna face axes once per dwell (previously rebuilt for every azimuth patch).
    double mechY[3] = {-beamBody[1], beamBody[0], 0.0};
    {
        const double yl = std::hypot(mechY[0], mechY[1]);
        if (yl < 1e-9) mechY[0] = 0.0, mechY[1] = 1.0, mechY[2] = 0.0;
        else mechY[0] /= yl, mechY[1] /= yl;
    }
    const double mechZ[3] = {beamBody[1] * mechY[2] - beamBody[2] * mechY[1],
                             beamBody[2] * mechY[0] - beamBody[0] * mechY[2],
                             beamBody[0] * mechY[1] - beamBody[1] * mechY[0]};
    auto gain2 = [&](const double db[3]) { // the two-way gain (linear) towards a body direction, the beam as it points now
        double g;
        if (spec_.aperture.electronic) {
            g = spec_.azimuthFaces==1?pattern_.gain(db, sy, sz):multiFaceGain(pattern_,spec_.azimuthFaces,db,beamBody);
        } else {
            const double face[3] = {dot(db, beamBody), dot(db, mechY), dot(db, mechZ)};
            g = pattern_.gain(face);
        }
        return g * g;
    };
    // Hoist dwell-invariant NED->body basis vectors and ownship NED velocity projections:
    // eliminates repeated 3x3 matrix-vector products and ECEF dot products across ~10^4 clutter patches/dwell.
    const double nBody[3] = {r[0] * north[0] + r[3] * north[1] + r[6] * north[2],
                             r[1] * north[0] + r[4] * north[1] + r[7] * north[2],
                             r[2] * north[0] + r[5] * north[1] + r[8] * north[2]};
    const double eBody[3] = {r[0] * east[0] + r[3] * east[1] + r[6] * east[2],
                             r[1] * east[0] + r[4] * east[1] + r[7] * east[2],
                             r[2] * east[0] + r[5] * east[1] + r[8] * east[2]};
    const double dBody[3] = {r[0] * down[0] + r[3] * down[1] + r[6] * down[2],
                             r[1] * down[0] + r[4] * down[1] + r[7] * down[2],
                             r[2] * down[0] + r[5] * down[1] + r[8] * down[2]};
    const double vNorth = dot(vOwn, north), vEast = dot(vOwn, east), vDown = dot(vOwn, down);
    const double radarScale = std::pow(10.0, scaleDb / 10.0);
    const double freqDb = 5.0 * std::log10(spec_.frequencyHz / 10e9);
    const double gammaLand = std::pow(10.0, (kGammaLandDb + freqDb) / 10.0);
    const double gammaSea = std::pow(10.0, (seaGammaDb(scene.surfaceWindMs()) + freqDb) / 10.0);
    const bool seaBelow = std::isfinite(below) && below <= 0.0;
    const double gate = waveform_.gateM;
    // Hoist dwell-invariant ring scratch sizing and 48-sector coarse unit-circle trig table.
    struct CoarseRingTrig {
        double edgeCos[49]{}, edgeSin[49]{};
        double midCos[48]{}, midSin[48]{};
        CoarseRingTrig() {
            for (int j = 0; j <= 48; ++j) {
                const double phi = j * 2.0 * kPi / 48.0;
                edgeCos[j] = std::cos(phi);
                edgeSin[j] = std::sin(phi);
            }
            for (int j = 0; j < 48; ++j) {
                const double mid = (j + 0.5) * 2.0 * kPi / 48.0;
                midCos[j] = std::cos(mid);
                midSin[j] = std::sin(mid);
            }
        }
    };
    static const CoarseRingTrig kCoarseTrig;
    std::size_t width = 0;
    for (const auto& iv : waveform_.intervals) width += static_cast<std::size_t>(iv.pulses);
    const double speed = std::sqrt(dot(vOwn, vOwn));
    thread_local std::vector<double> profile; // a ring's power over each interval's filters, before its gates
    thread_local std::vector<int> lo, hi, reach; // (each interval's filters the ring touched; its unfolded half-width)
    thread_local std::vector<std::vector<double>> diff, ends;
    lo.resize(static_cast<std::size_t>(n));
    hi.resize(static_cast<std::size_t>(n));
    reach.resize(static_cast<std::size_t>(n));
    diff.resize(static_cast<std::size_t>(n));
    ends.resize(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        const signal::Interval& iv = waveform_.intervals[static_cast<std::size_t>(i)];
        reach[static_cast<std::size_t>(i)] = static_cast<int>(std::ceil(2.0 * speed / lambda / iv.prfHz * iv.pulses)) + 2;
        const std::size_t size = static_cast<std::size_t>(2 * reach[static_cast<std::size_t>(i)] + 3);
        diff[static_cast<std::size_t>(i)].assign(size, 0.0);
        ends[static_cast<std::size_t>(i)].assign(size, 0.0);
    }
    bool scratchDirty = false;
    // the rings: a gate wide out to 40 gates past the altitude, then 1.5 % of their range (the ring's power falls as R^-4)
    if (scene.hasGround()) for (double r0 = h; r0 < rMax;) {
        const double dr = r0 < h + 40.0 * gate ? gate : std::max(gate, 0.015 * r0);
        const double rc = std::min(r0 + 0.5 * dr, rMax);
        r0 += dr;
        const double sinEps = std::clamp(((a + h) * (a + h) + rc * rc - a * a) / (2.0 * (a + h) * rc), -1.0, 1.0);
        const double sinPsi = ((a + h) * (a + h) - rc * rc - a * a) / (2.0 * a * rc);
        if (!(sinPsi > 0.0)) break; // (past the horizon)
        const double cosPsi = std::sqrt(std::max(1e-9, 1.0 - sinPsi * sinPsi));
        const double cosBeta = std::clamp(((a + h) * (a + h) + a * a - rc * rc) / (2.0 * a * (a + h)), -1.0, 1.0);
        const double radius = a * std::sqrt(std::max(0.0, 1.0 - cosBeta * cosBeta)); // (the ring's radius on the ground)
        const double eps = std::asin(sinEps), cosEps = std::sqrt(std::max(0.0, 1.0 - sinEps * sinEps));
        // its azimuths: every 7.5 deg, and a quarter beamwidth apart in the main beam's footprint
        const bool footprint = std::fabs(eps - beamDep) < 3.0 * bwEl;
        const double fineHalf = footprint ? std::min(kPi, 3.0 * bwAz / std::max(0.05, cosEps)) : 0.0;
        double gamma = seaBelow ? gammaSea : gammaLand;
        if (footprint) { // the ground the main beam meets: land or sea, there
            double u[3], p[3];
            const double cBA = std::cos(beamAz), sBA = std::sin(beamAz);
            for (int i = 0; i < 3; ++i) u[i] = cosEps * (cBA * north[i] + sBA * east[i]) + sinEps * down[i];
            for (int i = 0; i < 3; ++i) p[i] = own.positionEcef[i] + rc * u[i];
            double lat, lon, hh;
            geodetic(p, lat, lon, hh);
            const double s = scene.surfaceHeightM(lat, lon);
            if (std::isfinite(s)) gamma = s <= 0.0 ? gammaSea : gammaLand;
        }
        const double sigma0 = gamma * sinPsi;
        // a patch's power a pulse in each interval (over the noise), but for its two-way gain and its azimuth width:
        // the radar equation's terms, the ring's reflectivity and area per radian, its range's fourth power
        const double ringFactor = radarScale * 4.0 * kPi * sigma0 * radius * dr / cosPsi / (lambda * lambda) / std::pow(4.0 * kPi * rc / lambda, 4) / n;
        // the ring's patches, each its power into each interval's filters (its gates come after): spread evenly over
        // the Doppler from one edge of the patch to the other (a patch is many scatterers, not a line) - its unfolded
        // filters a difference array (the filters it covers whole) and its two ends, folded into the PRF's once a ring
        if (scratchDirty) {
            for (int i = 0; i < n; ++i) {
                std::fill(diff[static_cast<std::size_t>(i)].begin(), diff[static_cast<std::size_t>(i)].end(), 0.0);
                std::fill(ends[static_cast<std::size_t>(i)].begin(), ends[static_cast<std::size_t>(i)].end(), 0.0);
            }
            scratchDirty = false;
        }
        const double rateDown = sinEps * vDown;
        auto rateFromCosSin = [&](double cPhi, double sPhi) noexcept {
            return -(cosEps * (cPhi * vNorth + sPhi * vEast) + rateDown);
        };
        auto rateAt = [&](double phi) noexcept {
            return rateFromCosSin(std::cos(phi), std::sin(phi));
        };
        bool any = false;
        auto patchCosSin = [&](double cMid, double sMid, double dphi, double rate0, double rate1) {
            const double db[3] = {
                cosEps * (cMid * nBody[0] + sMid * eBody[0]) + sinEps * dBody[0],
                cosEps * (cMid * nBody[1] + sMid * eBody[1]) + sinEps * dBody[1],
                cosEps * (cMid * nBody[2] + sMid * eBody[2]) + sinEps * dBody[2]};
            const double p = ringFactor * dphi * gain2(db); // (each interval 1/n of the dwell's energy)
            if (p < 1e-3) return; // (30 dB below the noise a pulse, and spread: nothing a cell would show)
            any = true;
            for (int i = 0; i < n; ++i) {
                const signal::Interval& iv = waveform_.intervals[static_cast<std::size_t>(i)];
                const int m = iv.pulses, x = reach[static_cast<std::size_t>(i)];
                const double toFilters = -2.0 / lambda / iv.prfHz * m;
                double x0 = rate0 * toFilters, x1 = rate1 * toFilters;
                if (x0 > x1) std::swap(x0, x1);
                x0 = std::clamp(x0, -x + 1.0, x - 1.0), x1 = std::clamp(x1, -x + 1.0, x - 1.0);
                // an unwindowed filter's power for a tone of per-pulse power p/m: m p (m^2 (p / m)), shared by overlap
                const double total = m * p, span = x1 - x0;
                auto& D = diff[static_cast<std::size_t>(i)];
                auto& E = ends[static_cast<std::size_t>(i)];
                const int f0 = static_cast<int>(std::floor(x0)), f1 = static_cast<int>(std::floor(x1));
                if (span < 1e-6) { // (a line: between the two filters about it)
                    const double f = x0 - f0;
                    E[static_cast<std::size_t>(f0 + x)] += total * (1.0 - f);
                    E[static_cast<std::size_t>(f0 + 1 + x)] += total * f;
                } else if (f0 == f1) {
                    E[static_cast<std::size_t>(f0 + x)] += total;
                } else {
                    const double d = total / span;
                    E[static_cast<std::size_t>(f0 + x)] += d * (f0 + 1 - x0); // (its first filter, in part)
                    E[static_cast<std::size_t>(f1 + x)] += d * (x1 - f1);     // (its last, in part)
                    if (f0 + 1 <= f1 - 1) {                                      // (those between, whole)
                        D[static_cast<std::size_t>(f0 + 1 + x)] += d;
                        D[static_cast<std::size_t>(f1 + x)] -= d;
                    }
                }
            }
        };
        auto patch = [&](double phi0, double phi1, double rate0, double rate1) {
            const double phi = 0.5 * (phi0 + phi1);
            patchCosSin(std::cos(phi), std::sin(phi), phi1 - phi0, rate0, rate1);
        };
        if (fineHalf > 0.0) {
            // a quarter beamwidth apart within 1.5 beamwidths of the beam's azimuth (its main lobe), half a beamwidth out
            // to 3 (its near side lobes)
            const double scaleAz = 1.0 / std::max(0.05, cosEps);
            const double inner = std::min(fineHalf, 1.5 * bwAz * scaleAz);
            double phi0 = beamAz - fineHalf, rate0 = rateAt(phi0);
            auto run = [&](double to, double step) {
                const int count = std::max(1, static_cast<int>(std::ceil((to - phi0) / step - 1e-9)));
                const double d = (to - phi0) / count;
                const double from = phi0;
                for (int j = 0; j < count; ++j) {
                    const double phi1 = from + (j + 1) * d, rate1 = rateAt(phi1);
                    patch(phi0, phi1, rate0, rate1);
                    phi0 = phi1, rate0 = rate1;
                }
            };
            if (beamAz - inner > phi0 + 1e-12) run(beamAz - inner, 0.5 * bwAz * scaleAz);
            run(beamAz + inner, 0.25 * bwAz * scaleAz);
            if (beamAz + fineHalf > phi0 + 1e-12) run(beamAz + fineHalf, 0.5 * bwAz * scaleAz);
            // the rest of the ring, coarse
            const double rest = 2.0 * kPi - 2.0 * fineHalf;
            if (rest > 1e-6) {
                const int coarse = std::max(1, static_cast<int>(std::ceil(rest / (7.5 * kDeg))));
                for (int j = 0; j < coarse; ++j) {
                    const double phi1 = beamAz + fineHalf + (j + 1) * rest / coarse, rate1 = rateAt(phi1);
                    patch(phi0, phi1, rate0, rate1);
                    phi0 = phi1, rate0 = rate1;
                }
            }
        } else {
            constexpr double kCoarseStep = 2.0 * kPi / 48.0;
            double rate0 = rateFromCosSin(kCoarseTrig.edgeCos[0], kCoarseTrig.edgeSin[0]);
            for (int j = 0; j < 48; ++j) {
                const double rate1 = rateFromCosSin(kCoarseTrig.edgeCos[j + 1], kCoarseTrig.edgeSin[j + 1]);
                patchCosSin(kCoarseTrig.midCos[j], kCoarseTrig.midSin[j], kCoarseStep, rate0, rate1);
                rate0 = rate1;
            }
        }
        if (!any) continue; // (the ring is below the noise everywhere)
        scratchDirty = true;
        profile.assign(width, 0.0);
        lo.assign(static_cast<std::size_t>(n), 1 << 30);
        hi.assign(static_cast<std::size_t>(n), -1);
        // each interval's unfolded filters summed and folded into its PRF's
        {
            std::size_t base = 0;
            for (int i = 0; i < n; ++i) {
                const signal::Interval& iv = waveform_.intervals[static_cast<std::size_t>(i)];
                const int m = iv.pulses, x = reach[static_cast<std::size_t>(i)];
                auto& D = diff[static_cast<std::size_t>(i)];
                auto& E = ends[static_cast<std::size_t>(i)];
                double run = 0.0;
                for (std::size_t j = 0; j < D.size(); ++j) {
                    run += D[j];
                    const double v = run + E[j];
                    if (v != 0.0) {
                        const int unfolded = static_cast<int>(j) - x;
                        const int k = ((unfolded % m) + m) % m;
                        profile[base + static_cast<std::size_t>(k)] += v;
                        lo[static_cast<std::size_t>(i)] = std::min(lo[static_cast<std::size_t>(i)], k), hi[static_cast<std::size_t>(i)] = std::max(hi[static_cast<std::size_t>(i)], k);
                    }
                }
                base += static_cast<std::size_t>(m);
            }
        }
        // the ring's gates in each interval: its range folded, a gate at a time across its width, eclipsed where it
        // meets a transmission
        const int sub = std::max(1, static_cast<int>(std::lround(dr / gate)));
        std::size_t base = 0;
        for (int i = 0; i < n; ++i) {
            const signal::Interval& iv = waveform_.intervals[static_cast<std::size_t>(i)];
            const int m = iv.pulses, g0 = iv.blankedGates, rows = iv.gates - g0;
            auto& map = out[static_cast<std::size_t>(i)];
            const int k0 = lo[static_cast<std::size_t>(i)], k1 = hi[static_cast<std::size_t>(i)];
            if (k1 < k0) {
                base += static_cast<std::size_t>(m);
                continue; // (the ring left nothing in this interval)
            }
            const double chips = iv.pulseS * kLight / 2.0 / gate, period = iv.ambiguousRangeM / gate;
            for (int s = 0; s < sub; ++s) {
                const double range = rc - 0.5 * dr + (s + 0.5) * dr / sub;
                const double folded = std::fmod(range, iv.ambiguousRangeM);
                const double x = folded / gate;
                const int g = static_cast<int>(std::floor(x));
                const int gs[2] = {g - g0, g + 1 - g0};
                for (int t = 0; t < 2; ++t) {
                    if (gs[t] < 0 || gs[t] >= rows) continue;
                    const double response = signal::gateResponse(x, g + t, chips, period); // (straddle and eclipse)
                    if (!(response > 0.0)) continue;
                    const double scale = response * response / sub; // (power, for clutter)
                    double* row = map.data() + static_cast<std::size_t>(gs[t]) * static_cast<std::size_t>(m);
                    for (int k = k0; k <= k1; ++k) row[k] += scale * profile[base + static_cast<std::size_t>(k)];
                }
            }
            base += static_cast<std::size_t>(m);
        }
    }
    // Signal-level precipitation volume clutter (Probert-Jones / Marshall-Palmer / Nathanson Doppler spread)
    // folded into each interval's range-Doppler clutter map when rain is active (0-ULP no-op when clear).
    const double rainRateMmH = scene.rainRateMmH();
    if (std::isfinite(rainRateMmH) && rainRateMmH > 0.0) {
        const double rainTopM = scene.rainTopM();
        const double rainFreezeM = scene.freezingLevelM();
        const double rainTurb01 = std::clamp(scene.turbulence01(), 0.0, 1.0);
        double wNed[3] = {0.0, 0.0, 0.0};
        scene.windNedMs(wNed);
        const double wEcef[3] = {
            wNed[0] * north[0] + wNed[1] * east[0] + wNed[2] * down[0],
            wNed[0] * north[1] + wNed[1] * east[1] + wNed[2] * down[1],
            wNed[0] * north[2] + wNed[1] * east[2] + wNed[2] * down[2]};
        const double beamUp = -dot(beam, down);
        const double g2Peak = gain2(beamBody);
        const double rainMaxRangeM = std::min(search_.rangeScaleM, kClutterRangeM);
        const double startR = std::max(gate, 500.0);
        for (double r0 = startR; r0 < rainMaxRangeM;) {
            const double dr = r0 < 40.0 * gate ? gate : std::max(gate, 0.025 * r0);
            const double rc = std::min(r0 + 0.5 * dr, rainMaxRangeM);
            r0 += dr;
            const double altM = own.altitudeMslM + rc * beamUp + (rc * rc) / (2.0 * a);
            if (altM < -200.0 || altM - 0.5 * rc * bwEl > rainTopM) continue;
            const double sigmaRain = rainVolumeClutterRcsM2(
                rainRateMmH, spec_.frequencyHz, rc, bwAz, bwEl, dr, altM, rainFreezeM, rainTopM);
            if (!(sigmaRain > 0.0)) continue;
            const double fspl4 = std::pow(4.0 * kPi * rc / lambda, 4);
            const double pTotal = radarScale * g2Peak * 4.0 * kPi * sigmaRain / (lambda * lambda) / fspl4 / n;
            if (pTotal < 1e-4) continue;
            const double fallMs = (altM <= rainFreezeM) ? std::min(9.0, 4.0 + 0.12 * rainRateMmH) : 1.5;
            const double vRainEcef[3] = {
                wEcef[0] + fallMs * down[0], wEcef[1] + fallMs * down[1], wEcef[2] + fallMs * down[2]};
            const double rainMeanRate = (vRainEcef[0] - vOwn[0]) * beam[0] +
                                        (vRainEcef[1] - vOwn[1]) * beam[1] +
                                        (vRainEcef[2] - vOwn[2]) * beam[2];
            const double sigTurb = 1.0 + 3.0 * rainTurb01;
            const double sigShear = std::min(6.0, 0.002 * rc * bwEl);
            const double sigRain = std::sqrt(sigTurb * sigTurb + sigShear * sigShear + 1.0);
            const int sub = std::max(1, static_cast<int>(std::lround(dr / gate)));
            for (int i = 0; i < n; ++i) {
                const signal::Interval& iv = waveform_.intervals[static_cast<std::size_t>(i)];
                const int m = iv.pulses, g0 = iv.blankedGates, rows = iv.gates - g0;
                const double dvFilter = lambda * iv.prfHz / (2.0 * std::max(1, m));
                const double centerBin = (-2.0 / lambda / iv.prfHz * m) * rainMeanRate;
                const double sigmaBins = std::max(0.25, sigRain / std::max(dvFilter, 1e-3));
                const int halfSpan = std::min(m / 2, static_cast<int>(std::ceil(3.5 * sigmaBins)) + 1);
                const int cIdx = static_cast<int>(std::lround(centerBin));
                double wSum = 0.0;
                double weights[65]{};
                const int countBins = std::min(65, 2 * halfSpan + 1);
                const int effHalf = countBins / 2;
                for (int j = -effHalf; j <= effHalf; ++j) {
                    const double z = (static_cast<double>(cIdx + j) - centerBin) / sigmaBins;
                    const double w = std::exp(-0.5 * z * z);
                    weights[j + effHalf] = w;
                    wSum += w;
                }
                if (!(wSum > 0.0)) continue;
                const double filterPower = static_cast<double>(m) * pTotal / wSum;
                const double chips = iv.pulseS * kLight / 2.0 / gate;
                const double period = iv.ambiguousRangeM / gate;
                auto& map = out[static_cast<std::size_t>(i)];
                for (int s = 0; s < sub; ++s) {
                    const double range = rc - 0.5 * dr + (s + 0.5) * dr / sub;
                    const double folded = std::fmod(range, iv.ambiguousRangeM);
                    const double x = folded / gate;
                    const int g = static_cast<int>(std::floor(x));
                    const int gs[2] = {g - g0, g + 1 - g0};
                    for (int t = 0; t < 2; ++t) {
                        if (gs[t] < 0 || gs[t] >= rows) continue;
                        const double response = signal::gateResponse(x, g + t, chips, period);
                        if (!(response > 0.0)) continue;
                        const double scale = response * response / sub;
                        double* row = map.data() + static_cast<std::size_t>(gs[t]) * static_cast<std::size_t>(m);
                        for (int j = -effHalf; j <= effHalf; ++j) {
                            const int k = (((cIdx + j) % m) + m) % m;
                            row[k] += scale * filterPower * weights[j + effHalf];
                        }
                    }
                }
            }
        }
    }
}

void Radar::track(double time, double az, double el, const sim::VehicleState& own, const double r[9], const double vOwn[3],
                  const std::vector<Detection>& found) {
    // the dwell's detections as the tracker measures them: elevation, bearing (Stone Soup's: left positive) and range in
    // the sensor's frame - the body's x forward, y left, z up - from its pose at the dwell, in the ECEF frame
    track::RadarMeasurement model;
    const double m[3] = {1.0, -1.0, -1.0};
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j) model.rotation(i, j) = m[i] * r[3 * j + i]; // (body = R^T ecef)
    for (std::size_t i = 0; i < 3; ++i) model.translation[i] = own.positionEcef[i], model.velocity[i] = vOwn[i];
    auto& dets = trackerDetBuf_;
    dets.clear();
    dets.reserve(found.size());
    for (const Detection& d : found) {
        if(!d.resolved)continue;
        track::Detection t;
        t.t = time;
        t.z.a = {d.elevationRad, -d.azimuthRad, d.rangeM, d.rangeRateMs};
        t.model = model;
        for (std::size_t i = 0; i < 4; ++i) t.model.noise(i, i) = d.sigma[i] * d.sigma[i];
        t.id = d.serial;
        t.truth = d.truth;
        dets.push_back(t);
    }
    // which tracks this dwell looked at: predicted inside its half-power beam (a detection expected), or near enough
    // for a detection of them (the main lobe's skirt, the next beam position's overlap)
    const double bwAz = pattern_.beamwidthRad(false), bwEl = pattern_.beamwidthRad(true);
    const bool rotodome = spec_.rotationRpm > 0.0;
    // (first a cone about the beam's axis: within 1.5 beamwidths in azimuth and in elevation is within 1.5 (bw_az + bw_el)
    // of it - an arc along each, no shorter than the great circle - so a track outside that cone is outside the test)
    const double beamBody[3] = {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), -std::sin(el)};
    double beam[3];
    for (std::size_t i = 0; i < 3; ++i) beam[i] = r[3 * i] * beamBody[0] + r[3 * i + 1] * beamBody[1] + r[3 * i + 2] * beamBody[2];
    const double cone = std::cos(std::min(kPi, 1.5 * (bwAz + bwEl) + 1e-9));
    const bool byTime = staring() || acquiring_;
    auto looked = [&](const track::Track& tr) {
        // STT gives its designated track the dwell. Other picture tracks
        // coast even inside the same beam; they cannot consume its return.
        // The existing measurement-validation gate still applies unchanged.
        if (staring() && tr.id != designated_) return track::MultiTargetTracker::Not;
        const track::Gaussian& g = tr.state();
        const double dt = time - g.t;
        double d[3];
        for (std::size_t i = 0; i < 3; ++i) d[i] = g.x.a[2 * i] + g.x.a[2 * i + 1] * dt - own.positionEcef[i];
        const double range = std::sqrt(dot(d, d));
        if (!(range > 1.0) || range > search_.rangeScaleM) return track::MultiTargetTracker::Not;
        if (dot(d, beam) < cone * range) return track::MultiTargetTracker::Not;
        const double db[3] = {(r[0] * d[0] + r[3] * d[1] + r[6] * d[2]) / range, (r[1] * d[0] + r[4] * d[1] + r[7] * d[2]) / range,
                              (r[2] * d[0] + r[5] * d[1] + r[8] * d[2]) / range};
        double dAz = std::atan2(db[1], db[0]) - az;
        if (rotodome) dAz = std::remainder(dAz, 2.0 * kPi);
        const double dEl = std::atan2(-db[2], std::hypot(db[0], db[1])) - el;
        const double off = std::hypot(dAz / bwAz, dEl / bwEl); // (in beamwidths)
        // (a dwell after a dwell on one place - single-target track, an acquisition's looks: a confirmed track's miss is
        // not counted, it goes when it has not been updated for the memory time. One not yet confirmed is held to its
        // looks as in a scan: a stray detection's is gone two dwells on, not seconds)
        if (off <= 0.5 && (!byTime || static_cast<int>(tr.updates) < spec_.trackConfirm)) return track::MultiTargetTracker::Expected;
        return off <= 1.5 ? track::MultiTargetTracker::Possible : track::MultiTargetTracker::Not;
    };
    tracker_.step(time, dets, looked);
}

} // namespace fsim::ms::radar
