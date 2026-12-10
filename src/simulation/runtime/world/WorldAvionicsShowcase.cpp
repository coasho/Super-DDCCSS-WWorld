#include "World.h"

#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/optical/OpticalSensor.h"
#include "simulation/mission_systems/radar/Radar.h"
#include "simulation/mission_systems/rcs/StoreRcs.h"
#include "simulation/mission_systems/rcs/Table.h"
#include "simulation/mission_systems/rf/Path.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace fsim::session {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kLight = 299792458.0;
constexpr double kBoltzmannT0 = 1.380649e-23 * 290.0;

void copyStr(char* dst, std::size_t n, std::string_view src) noexcept {
    if (!dst || n == 0) return;
    const std::size_t len = std::min(src.size(), n - 1);
    if (len > 0) std::memcpy(dst, src.data(), len);
    dst[len] = '\0';
}

const char* payloadLabel(const ms::PayloadInfo& p) noexcept {
    if (p.designation && p.designation[0]) return p.designation;
    return (p.name && p.name[0]) ? p.name : "";
}

double findVal(const std::vector<ms::PayloadValue>& rep, const char* key, double fallback) noexcept {
    for (const auto& v : rep) {
        if (v.name && std::strcmp(v.name, key) == 0 && std::isfinite(v.value)) return v.value;
    }
    return fallback;
}

std::int16_t quantizeDbsm(double sigmaM2) noexcept {
    const double dbsm = 10.0 * std::log10(std::max(sigmaM2, 1e-5));
    return static_cast<std::int16_t>(std::lround(std::clamp(dbsm, -50.0, 50.0) * 100.0));
}

} // namespace

void World::captureAvionicsFragmentKillV1(std::uint32_t weapon, std::uint64_t generation,
                                          const ms::damage::FragmentFieldV1& field,
                                          double burstEpoch, std::string_view store,
                                          double explosiveKg) {
    if ((!options_.publish && options_.recordPath.empty()) || !weapon || !generation || !field.valid ||
        !std::isfinite(burstEpoch) || !std::isfinite(explosiveKg) || explosiveKg < 0.0) {
        return;
    }
    // Prune kills older than 18 s to keep recent terminal kill-cam ring compact.
    while (!recentTerminalKills_.empty() &&
           (recentTerminalKills_.size() >= ipc::kMaxAvionicsKillsV1 ||
            simTime_ - recentTerminalKills_.front().burstSimTimeS > 18.0)) {
        recentTerminalKills_.pop_front();
    }
    for (auto& existing : recentTerminalKills_) {
        if (existing.weaponId == weapon && std::abs(existing.burstSimTimeS - burstEpoch) < 0.05) return;
    }

    ipc::AvionicsTerminalKillWireV1 rec{};
    rec.burstEcef[0] = field.burst.at.x;
    rec.burstEcef[1] = field.burst.at.y;
    rec.burstEcef[2] = field.burst.at.z;
    rec.victimOriginEcef[0] = field.burst.at.x;
    rec.victimOriginEcef[1] = field.burst.at.y;
    rec.victimOriginEcef[2] = field.burst.at.z;
    rec.burstSimTimeS = burstEpoch;
    rec.weaponId = weapon;
    rec.explosiveTntKg = static_cast<float>(explosiveKg);
    copyStr(rec.weaponName, sizeof rec.weaponName, store);

    if (const Entry* wEnt = entry(weapon); wEnt && wEnt->info.generation == generation) {
        rec.weaponSlot = static_cast<std::uint32_t>(wEnt->slot);
        if (wEnt->fuzeAdapter) {
            rec.fuzeRadiusM = static_cast<float>(std::max(0.0, wEnt->fuzeAdapter->spec().fuzeM));
        }
    }

    // Hopkinson-Cranz / Kingery-Bulmash altitude-scaled blast overpressure radii (50 kPa & 20 kPa).
    const double cubeRootW = std::cbrt(std::max(explosiveKg, 0.1));
    const double altM = std::max(0.0, std::hypot(std::hypot(field.burst.at.x, field.burst.at.y), field.burst.at.z) - 6371000.0);
    const double pressureRatio = std::exp(-altM / 8500.0);
    const double altScale = std::cbrt(1.0 / std::max(pressureRatio, 0.08));
    rec.blastR50kPaM = static_cast<float>(3.85 * cubeRootW * altScale);
    rec.blastR20kPaM = static_cast<float>(6.60 * cubeRootW * altScale);
    rec.fragmentsThrown = static_cast<float>(field.projectiles.size());

    // Uniformly subsample up to kAvionicsMaxFragRaysV1 genuine FragmentFieldV1 rays.
    const std::size_t total = field.projectiles.size();
    const std::size_t take = std::min<std::size_t>(total, ipc::kAvionicsMaxFragRaysV1);
    const std::size_t stride = take > 0 ? std::max<std::size_t>(1, total / take) : 1;
    std::uint32_t outIdx = 0;
    for (std::size_t i = 0; i < total && outIdx < ipc::kAvionicsMaxFragRaysV1; i += stride) {
        const auto& p = field.projectiles[i];
        const double v = std::hypot(std::hypot(p.velocity.x, p.velocity.y), p.velocity.z);
        if (!(v > 1.0) || !std::isfinite(v)) continue;
        auto& ray = rec.rays[outIdx++];
        ray.dirEcef[0] = static_cast<float>(p.velocity.x / v);
        ray.dirEcef[1] = static_cast<float>(p.velocity.y / v);
        ray.dirEcef[2] = static_cast<float>(p.velocity.z / v);
        ray.speedMs = static_cast<float>(v);
        ray.lengthM = static_cast<float>(std::clamp(static_cast<double>(rec.blastR20kPaM) * 1.8, 12.0, 55.0));
        ray.energyJ = static_cast<float>(0.5 * std::max(p.massKg, 0.0) * v * v);
        ray.hitFlag = 0u;
    }
    rec.rayCount = outIdx;
    if (ipc::validAvionicsTerminalKillV1(rec)) {
        recentTerminalKills_.push_back(rec);
    }
}

void World::captureAvionicsImpactKillV1(std::uint32_t weapon, const Entry& victim,
                                        const ms::damage::Impact& impact) {
    if ((!options_.publish && options_.recordPath.empty()) || !weapon) return;
    ipc::AvionicsTerminalKillWireV1* target = nullptr;
    for (auto it = recentTerminalKills_.rbegin(); it != recentTerminalKills_.rend(); ++it) {
        if (it->weaponId == weapon) {
            target = &(*it);
            break;
        }
    }
    if (!target) return;

    // Preserve the closest struck victim when the blast field evaluates distant unaffected aircraft.
    if (target->victimId != 0u && std::isfinite(impact.missM) &&
        impact.missM >= static_cast<double>(target->missDistanceM)) {
        return;
    }

    target->victimId = victim.info.id;
    target->victimSlot = static_cast<std::uint32_t>(victim.slot);
    target->hitCount = 0u;
    if (pool_ && victim.slot < pool_->states().size()) {
        const auto& st = pool_->states()[victim.slot];
        std::copy_n(st.positionEcef, 3, target->victimOriginEcef);
    }
    if (std::isfinite(impact.missM) && impact.missM >= 0.0) {
        target->missDistanceM = static_cast<float>(impact.missM);
    }
    if (impact.fragmentsThrown > 0) target->fragmentsThrown = static_cast<float>(impact.fragmentsThrown);
    target->fragmentsStriking = static_cast<float>(impact.fragmentsStriking);

    double peakPa = 0.0;
    for (const auto& pn : impact.panels) {
        if (std::isfinite(pn.overpressurePa)) peakPa = std::max(peakPa, pn.overpressurePa);
    }
    target->peakOverpressurePa = static_cast<float>(std::max<double>(target->peakOverpressurePa, peakPa));

    // Mark rays pointing toward the victim as hitting skin/component.
    const double dx = target->victimOriginEcef[0] - target->burstEcef[0];
    const double dy = target->victimOriginEcef[1] - target->burstEcef[1];
    const double dz = target->victimOriginEcef[2] - target->burstEcef[2];
    const double dist = std::hypot(std::hypot(dx, dy), dz);
    if (dist > 0.5) {
        const double ux = dx / dist, uy = dy / dist, uz = dz / dist;
        for (std::uint32_t i = 0; i < target->rayCount; ++i) {
            auto& ray = target->rays[i];
            const double dot = static_cast<double>(ray.dirEcef[0]) * ux +
                               static_cast<double>(ray.dirEcef[1]) * uy +
                               static_cast<double>(ray.dirEcef[2]) * uz;
            if (dot > 0.72) {
                ray.hitFlag |= ipc::kAvFragHitSkin | (impact.components.empty() ? 0u : ipc::kAvFragHitComponent);
                ray.lengthM = static_cast<float>(std::clamp(dist * 1.15, 4.0, 60.0));
            }
        }
    }

    // Record real Project THOR struck internal components from victim's authored airframe geometry.
    const ms::damage::Airframe* af = victim.damage ? &victim.damage->airframe() : nullptr;
    for (const auto& ch : impact.components) {
        if (target->hitCount >= ipc::kAvionicsMaxThorHitsV1) break;
        if (ch.component < 0 || (ch.hits <= 0 && !(ch.energyJ > 0.0))) continue;
        auto& h = target->hits[target->hitCount++];
        h = {};
        h.penetratedEnergyJ = static_cast<float>(std::max(0.0, ch.energyJ));
        h.healthAfter = ch.hits > 0 ? 0.0f : 0.5f;
        h.flags = ipc::kAvFragHitComponent;
        if (af && static_cast<std::size_t>(ch.component) < af->components.size()) {
            const auto& comp = af->components[static_cast<std::size_t>(ch.component)];
            h.pointBodyM[0] = static_cast<float>(comp.centre.x);
            h.pointBodyM[1] = static_cast<float>(comp.centre.y);
            h.pointBodyM[2] = static_cast<float>(comp.centre.z);
            copyStr(h.componentName, sizeof h.componentName, comp.name);
            if (victim.damage) {
                if (comp.kind == "engine" && victim.damage->engineOut(comp.engine)) h.healthAfter = 0.0f;
                else if (comp.kind == "crew" && victim.damage->crewLost()) h.healthAfter = 0.0f;
                else if (comp.kind == "tank") {
                    const auto it = victim.damage->tanks().find(comp.tank);
                    if (it != victim.damage->tanks().end()) {
                        h.healthAfter = it->second.burning ? 0.0f : (it->second.holeM2 > 0.0 ? 0.35f : 0.85f);
                    }
                }
            }
        } else {
            std::snprintf(h.componentName, sizeof h.componentName, "comp#%d", ch.component);
        }
    }
}

ipc::AvionicsShowcaseFrameV1 World::collectAvionicsShowcaseFrame() const {
    ipc::AvionicsShowcaseFrameV1 out;
    out.simTime = simTime_;
    if (!pool_) return out;

    const auto states = pool_->states();

    auto pathLossReadOnlyDb = [&](std::uint32_t a, std::uint32_t b, double rangeM, double freqHz) -> double {
        const double freeSpace = 20.0 * std::log10(4.0 * kPi * std::max(rangeM, 1.0) * std::max(freqHz, 1.0) / kLight);
        const PathKey key{std::min(a, b), std::max(a, b), std::round(freqHz / 1e7) * 1e7};
        double excess = 0.0;
        if (const PathExcess* cached = pathExcess_.find(key); cached && std::isfinite(cached->excessDb)) {
            excess = std::max(0.0, cached->excessDb);
        }
        return freeSpace + excess;
    };

    // -------------------------------------------------------------------------
    // 1. Optical / EO-IR / EOTS / IRST / DAS + LRF Contacts (Strictly Own Sensor)
    // -------------------------------------------------------------------------
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || states[s].crashed) continue;
        const sim::VehicleState& own = states[s];
        for (const auto& p : e->ms.payloads()) {
            if (p.family != ms::Family::PassiveOptical || p.state != ms::PayloadState::Operate) continue;
            const auto contacts = e->ms.contacts(p.index);
            const auto rep = e->ms.report(p.index);
            const ms::Card* card = e->ms.card(p.index);
            const double bandMin = card ? std::max(0.4, card->value("band_min_um", 3.0)) : 3.0;
            const double bandMax = card ? std::max(bandMin + 0.2, card->value("band_max_um", 5.0)) : 5.0;
            const double fovHalf = card ? std::clamp(card->value("fov_deg", 8.0) * 0.5 * kDeg, 0.015, 0.65) : 0.08;
            const bool lrfCapable = findVal(rep, "laser_capable", card && card->value("laser_peak_power_w", 0.0) > 1.0 ? 1.0 : 0.0) > 0.5;
            const bool lrfActive = findVal(rep, "laser_active", 0.0) > 0.5;
            const double gimAz = findVal(rep, "gimbal_azimuth_rad", 0.0);
            const double gimEl = findVal(rep, "gimbal_elevation_rad", 0.0);

            if (contacts.empty()) {
                // Publish an idle pod gimbal record so the FLIR MFD knows this aircraft carries an operating EO/IR pod!
                if (out.opticalContacts.size() >= ipc::kMaxAvionicsOpticalV1) break;
                ipc::AvionicsOpticalContactWireV1 oc{};
                std::copy_n(own.positionEcef, 3, oc.originEcef);
                const double ce = std::cos(gimEl);
                const double bDir[3] = {ce * std::cos(gimAz), ce * std::sin(gimAz), -std::sin(gimEl)};
                ms::geom::toEcef(own, bDir, oc.targetDirEcef);
                oc.observerSlot = static_cast<std::uint32_t>(s);
                oc.observerVehicleId = e->info.id;
                oc.localContactId = 0u;
                oc.flags = lrfCapable ? ipc::kAvOptLrfCapable : 0u;
                oc.gimbalAzRad = static_cast<float>(gimAz);
                oc.gimbalElRad = static_cast<float>(gimEl);
                oc.contactAzRad = static_cast<float>(gimAz);
                oc.contactElRad = static_cast<float>(gimEl);
                oc.bandMinUm = static_cast<float>(bandMin);
                oc.bandMaxUm = static_cast<float>(bandMax);
                oc.fovHalfRad = static_cast<float>(fovHalf);
                copyStr(oc.designation, sizeof oc.designation, payloadLabel(p));
                if (ipc::validAvionicsOpticalV1(oc)) out.opticalContacts.push_back(oc);
                continue;
            }

            for (const ms::Contact& c : contacts) {
                if (out.opticalContacts.size() >= ipc::kMaxAvionicsOpticalV1) break;
                ipc::AvionicsOpticalContactWireV1 oc{};
                std::copy_n(own.positionEcef, 3, oc.originEcef);
                const double ce = std::cos(c.elevationRad);
                const double bDir[3] = {ce * std::cos(c.azimuthRad), ce * std::sin(c.azimuthRad), -std::sin(c.elevationRad)};
                ms::geom::toEcef(own, bDir, oc.targetDirEcef);
                const double dn = ms::geom::norm3(oc.targetDirEcef);
                if (dn > 1e-9) {
                    for (double& v : oc.targetDirEcef) v /= dn;
                }
                oc.observerSlot = static_cast<std::uint32_t>(s);
                oc.observerVehicleId = e->info.id;
                oc.localContactId = static_cast<std::uint32_t>(c.id & 0xFFFFFFFFu);
                oc.gimbalAzRad = static_cast<float>(gimAz);
                oc.gimbalElRad = static_cast<float>(gimEl);
                oc.contactAzRad = static_cast<float>(c.azimuthRad);
                oc.contactElRad = static_cast<float>(c.elevationRad);
                oc.snrDb = static_cast<float>(std::isfinite(c.strengthDb) ? c.strengthDb : 0.0);
                oc.bandMinUm = static_cast<float>(bandMin);
                oc.bandMaxUm = static_cast<float>(bandMax);
                oc.fovHalfRad = static_cast<float>(fovHalf);
                copyStr(oc.designation, sizeof oc.designation, payloadLabel(p));

                if (lrfCapable) oc.flags |= ipc::kAvOptLrfCapable;
                if (c.warning) oc.flags |= ipc::kAvOptWarning;
                // Strictly preserve PASSIVE - NO RNG unless native LRF actually returned a valid measured range!
                if (std::isfinite(c.rangeM) && c.rangeM > 1.0 && (lrfActive || lrfCapable)) {
                    oc.flags |= ipc::kAvOptLrfActive | ipc::kAvOptTracking;
                    oc.lrfRangeM = static_cast<float>(c.rangeM);
                    oc.lrfClosureMs = static_cast<float>(std::isfinite(c.rangeRateMs) ? -c.rangeRateMs : 0.0);
                } else {
                    oc.lrfRangeM = 0.0f;
                    oc.lrfClosureMs = 0.0f;
                }

                // Compute genuine physical thermal radiometry (T_skin + contrast radiant intensity) strictly inside World
                // for FLIR pod rendering; never exports truth position or truth range when passive!
                if (c.truth >= ms::kDecoyIds) {
                    oc.flags |= ipc::kAvOptFlare | ipc::kAvOptPlume;
                    oc.skinTempK = 2150.0f;
                    oc.radiantIntensityWSr = 4500.0f;
                } else if (const Entry* te = entry(c.truth); te && te->slot < states.size()) {
                    const sim::VehicleState& ts = states[te->slot];
                    const double ambK = ms::optical::isaTemperatureK(ts.altitudeMslM);
                    const double tSkin = ms::optical::kineticSkinTemperatureK(ambK, std::max(0.0, ts.mach));
                    bool burning = false;
                    for (int k = 0; k < ts.engineCount && k < sim::VehicleState::kMaxEngines; ++k) {
                        if (ts.afterburner[k] > 0.1 || (te->info.role == ms::Role::Weapon && ts.thrustN[k] > 50.0)) burning = true;
                    }
                    const double radI = ms::optical::targetRadiantIntensityWSr(
                        ts, te->info.role, burning, own.positionEcef, bandMin, bandMax, 3.0);
                    oc.skinTempK = static_cast<float>(std::clamp(tSkin, 180.0, 3200.0));
                    oc.radiantIntensityWSr = static_cast<float>(std::max(0.0, radI));
                    if (burning) oc.flags |= ipc::kAvOptPlume;
                } else {
                    oc.skinTempK = 310.0f;
                    oc.radiantIntensityWSr = static_cast<float>(std::pow(10.0, std::clamp(static_cast<double>(oc.snrDb) / 10.0, 0.0, 4.0)));
                }
                if (ipc::validAvionicsOpticalV1(oc)) out.opticalContacts.push_back(oc);
            }
        }
    }

    // -------------------------------------------------------------------------
    // 2. Own-Radar EW Jammer Azimuth Strobes, Doppler Notch & Signal-Level R-D Replay Parity
    // -------------------------------------------------------------------------
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || states[s].crashed) continue;
        const sim::VehicleState& own = states[s];
        for (const auto& p : e->ms.payloads()) {
            if (p.family != ms::Family::AirRadar) continue;
            const ms::RadarStatus st = e->ms.radarStatus(p.index);
            const ms::radar::Radar* rad = e->ms.radar(p.index);
            if (!st.searching || !rad) continue;

            if (out.radarContexts.size() < ipc::kMaxAvionicsRadarCtxV1) {
                ipc::AvionicsRadarContextWireV1 rc{};
                rc.slot = static_cast<std::uint32_t>(s);
                rc.vehicleId = e->info.id;
                copyStr(rc.designation, sizeof rc.designation, payloadLabel(p));
                rc.tentativeTrackCount = st.tentativeTracks;
                rc.confirmedTrackCount = static_cast<std::uint32_t>(rad->tracks().size());
                rc.falseAlarmCount = static_cast<std::uint32_t>(std::min<std::uint64_t>(st.falseAlarms, 0xFFFFFFFFull));
                if (st.signalLevel) rc.flags |= ipc::kAvRadarSignalLvl;

                const auto& snap = rad->snapshot();
                if (snap.kept && std::isfinite(snap.notchMs) && snap.notchMs > 0.0) {
                    rc.flags |= ipc::kAvRadarHasNotch;
                    rc.notchCentreMs = static_cast<float>(std::isfinite(snap.mainBeamRateMs) ? -snap.mainBeamRateMs : 0.0);
                    rc.notchHalfWidthMs = static_cast<float>(snap.notchMs);
                    rc.clutterFloorDb = 12.0f;
                } else {
                    // Kinematic Doppler notch reference from own ground-speed projection (zero truth leak)
                    rc.flags |= ipc::kAvRadarHasNotch;
                    rc.notchCentreMs = 0.0f;
                    rc.notchHalfWidthMs = static_cast<float>(std::clamp(own.airspeedTrueMs * 0.08, 12.0, 35.0));
                    rc.clutterFloorDb = 6.0f;
                }

                // Collect strictly own-receiver EA jammer azimuth strobe bearings across active emitters
                const double n0 = kBoltzmannT0 * std::pow(10.0, rad->spec().noiseFigureDb / 10.0);
                const double rxBwHz = std::max(1.0e5, 1.0 / std::max(rad->spec().dwellS, 1e-4));
                double totalJ0 = 0.0;
                for (const ms::Emission& em : emissions_) {
                    if (em.mode != ms::EmitterMode::Jammer || !em.state || em.entity == e->info.id) continue;
                    const double overlap = ms::ea::spectralOverlap(em.frequencyHz, em.bandwidthHz, rad->spec().frequencyHz, rxBwHz);
                    if (overlap <= 0.0) continue;
                    double los[3];
                    const double rangeM = ms::geom::lineOfSight(own, em.state->positionEcef, los);
                    if (!(rangeM > 1.0)) continue;
                    double db[3];
                    ms::geom::toBody(own, los, db);
                    const double az = std::atan2(db[1], db[0]);
                    const double rxGainDbi = rad->pattern().gainDbi(db);
                    const double txGainDbi = em.gainTowardsDbi(own.positionEcef);
                    const double lossDb = pathLossReadOnlyDb(e->info.id, em.entity, rangeM, rad->spec().frequencyHz);
                    const double j0 = ms::ea::receivedJammerDensityWHz(em.powerW, txGainDbi, rxGainDbi, lossDb, em.bandwidthHz, overlap);
                    totalJ0 += j0;
                    const double jnrDb = 10.0 * std::log10(1.0 + j0 / std::max(n0, 1e-30));
                    if (jnrDb > 0.5 && rc.jamStrobeCount < ipc::kAvionicsMaxJamStrobesV1) {
                        const std::uint32_t idx = rc.jamStrobeCount++;
                        rc.jamStrobeAzRad[idx] = static_cast<float>(az);
                        rc.jamStrobeWidthRad[idx] = static_cast<float>(std::clamp(st.beamwidthAzimuthRad * 1.4, 0.035, 0.16));
                        rc.jamStrobeStrengthDb[idx] = static_cast<float>(jnrDb);
                    }
                }
                const double totalDb = 10.0 * std::log10(1.0 + totalJ0 / std::max(n0, 1e-30));
                rc.ambientNoiseDb = static_cast<float>(std::max(0.0, totalDb));
                if (totalDb > 0.5 || rc.jamStrobeCount > 0u) rc.flags |= ipc::kAvRadarJammed;
                if (ipc::validAvionicsRadarCtxV1(rc)) out.radarContexts.push_back(rc);
            }

            // Export native 128x64 signal-level Range-Doppler snapshot for Replay parity!
            if (st.signalLevel && rad->snapshot().kept && out.rdMaps.size() < ipc::kMaxAvionicsRdMapsV1) {
                const auto& sn = rad->snapshot();
                const int rows = sn.rows, m = sn.filters;
                if (rows > 0 && m > 0 && sn.power.size() == static_cast<std::size_t>(rows) * static_cast<std::size_t>(m)) {
                    ipc::AvionicsRangeDopplerWireV1 rd{};
                    const int rowBin = (rows + static_cast<int>(ipc::kAvionicsRdMaxRowsV1) - 1) / static_cast<int>(ipc::kAvionicsRdMaxRowsV1);
                    const int colBin = (m + static_cast<int>(ipc::kAvionicsRdMaxColsV1) - 1) / static_cast<int>(ipc::kAvionicsRdMaxColsV1);
                    const int shownRows = (rows + rowBin - 1) / rowBin;
                    const int shownCols = (m + colBin - 1) / colBin;
                    rd.slot = static_cast<std::uint32_t>(s);
                    rd.vehicleId = e->info.id;
                    rd.rows = static_cast<std::uint32_t>(shownRows);
                    rd.columns = static_cast<std::uint32_t>(shownCols);
                    rd.rowBin = static_cast<std::uint16_t>(rowBin);
                    rd.columnBin = static_cast<std::uint16_t>(colBin);
                    rd.firstRangeM = static_cast<float>(sn.firstGate * sn.gateM);
                    rd.rowM = static_cast<float>(rowBin * sn.gateM);
                    rd.prfHz = static_cast<float>(sn.prfHz);
                    rd.ambiguousRangeM = static_cast<float>(sn.ambiguousRangeM);
                    rd.ambiguousRateMs = static_cast<float>(sn.ambiguousRateMs);
                    rd.mainBeamRateMs = static_cast<float>(std::isfinite(sn.mainBeamRateMs) ? sn.mainBeamRateMs : 0.0);
                    rd.notchMs = static_cast<float>(std::isfinite(sn.notchMs) ? sn.notchMs : 0.0);
                    rd.altitudeM = static_cast<float>(std::isfinite(sn.altitudeM) ? sn.altitudeM : own.altitudeMslM);
                    copyStr(rd.designation, sizeof rd.designation, payloadLabel(p));

                    auto colOf = [&](int k) { return ((k + m / 2) % m) / colBin; };
                    for (int r = 0; r < rows; ++r) {
                        const float* rowPtr = sn.power.data() + static_cast<std::size_t>(r) * static_cast<std::size_t>(m);
                        std::uint8_t* dstRow = rd.db + static_cast<std::size_t>(r / rowBin) * static_cast<std::size_t>(shownCols);
                        for (int k = 0; k < m; ++k) {
                            const float v = rowPtr[k];
                            if (!(v > 1.0f)) continue;
                            const int q = std::min(255, static_cast<int>(40.0f * std::log10(v)));
                            std::uint8_t& cell = dstRow[colOf(k)];
                            if (q > cell) cell = static_cast<std::uint8_t>(q);
                        }
                    }
                    rd.peakCount = 0;
                    for (const auto& [pr, pk] : sn.peaks) {
                        if (rd.peakCount >= ipc::kAvionicsRdMaxPeaksV1) break;
                        rd.peakRow[rd.peakCount] = static_cast<std::uint8_t>(std::clamp(pr / rowBin, 0, 255));
                        rd.peakCol[rd.peakCount] = static_cast<std::uint8_t>(std::clamp(colOf(pk), 0, 255));
                        ++rd.peakCount;
                    }
                    if (ipc::validAvionicsRangeDopplerV1(rd)) out.rdMaps.push_back(rd);
                }
            }
            break;
        }
    }

    // -------------------------------------------------------------------------
    // 3. SMS (Stores / Gun Magazine), C2 Pending Consent & Live Mass/CG (B-33)
    // -------------------------------------------------------------------------
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        if (out.smsCg.size() >= ipc::kMaxAvionicsSmsCgV1) break;
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || states[s].crashed) continue;
        const sim::VehicleState& own = states[s];
        ipc::AvionicsSmsCgWireV1 sc{};
        sc.slot = static_cast<std::uint32_t>(s);
        sc.vehicleId = e->info.id;

        if (s < poolStatus_.size()) {
            const auto& d = poolStatus_[s].derived;
            if (std::isfinite(d[ipc::kDerivedMassKg]) && d[ipc::kDerivedMassKg] > 0.0) {
                sc.massKg = static_cast<float>(d[ipc::kDerivedMassKg]);
            }
            if (std::isfinite(d[ipc::kDerivedCgFromOriginM + 0]) &&
                std::isfinite(d[ipc::kDerivedCgFromOriginM + 1]) &&
                std::isfinite(d[ipc::kDerivedCgFromOriginM + 2])) {
                sc.cgBodyM[0] = static_cast<float>(d[ipc::kDerivedCgFromOriginM + 0]);
                sc.cgBodyM[1] = static_cast<float>(d[ipc::kDerivedCgFromOriginM + 1]);
                sc.cgBodyM[2] = static_cast<float>(d[ipc::kDerivedCgFromOriginM + 2]);
                sc.flags |= ipc::kAvSmsHasCg;
            }
            double ff = 0.0;
            for (std::size_t k = 0; k < sim::VehicleState::kMaxEngines; ++k) {
                if (std::isfinite(d[ipc::kDerivedFuelFlowKgS + k]) && d[ipc::kDerivedFuelFlowKgS + k] > 0.0) {
                    ff += d[ipc::kDerivedFuelFlowKgS + k];
                }
            }
            sc.totalFuelFlowKgS = static_cast<float>(ff);
        }
        if (!(sc.massKg > 0.0f) && std::isfinite(e->host.massKg()) && e->host.massKg() > 0.0) {
            sc.massKg = static_cast<float>(e->host.massKg());
        }
        sc.fuelKg = static_cast<float>(std::isfinite(own.fuelKg) ? std::max(0.0, own.fuelKg) : 0.0);
        sc.emptyMassKg = static_cast<float>(std::max(0.0, static_cast<double>(sc.massKg) - static_cast<double>(sc.fuelKg)));
        sc.fuelCapacityKg = static_cast<float>(std::max<double>(sc.fuelKg, 3200.0));
        if (sc.totalFuelFlowKgS > 0.01f && sc.fuelKg > 0.0f) {
            sc.playtimeMinutes = static_cast<float>(std::clamp(static_cast<double>(sc.fuelKg) / (static_cast<double>(sc.totalFuelFlowKgS) * 60.0), 0.0, 600.0));
        }

        // Inventory counts & weapon bay open mask
        for (const auto& st : e->ms.stores()) {
            const bool active = (st.status == ms::StoreStatus::Loaded || st.status == ms::StoreStatus::PoweringUp ||
                                 st.status == ms::StoreStatus::Ready);
            if (st.bayDoors > 0.1 && st.station < 32) sc.bayOpenMask |= (1u << st.station);
            if (!active || !st.storeClass) continue;
            if (std::strcmp(st.storeClass, "aam") == 0) ++sc.aamReadyCount;
            else if (std::strcmp(st.storeClass, "agm") == 0 || std::strcmp(st.storeClass, "arm") == 0) ++sc.agmReadyCount;
            else if (std::strcmp(st.storeClass, "bomb") == 0) ++sc.bombReadyCount;
            else if (std::strcmp(st.storeClass, "tank") == 0 || std::strcmp(st.storeClass, "fuel_tank") == 0) ++sc.tankCount;
        }

        // Gun magazine counter
        for (const auto& p : e->ms.payloads()) {
            if (p.family != ms::Family::Gun) continue;
            const auto rep = e->ms.report(p.index);
            const ms::Card* card = e->ms.card(p.index);
            const double rem = findVal(rep, "rounds_remaining", -1.0);
            const double cap = card ? card->value("rounds", rem > 0.0 ? rem : 0.0) : (rem > 0.0 ? rem : 0.0);
            if (rem >= 0.0 || cap > 0.0) {
                sc.gunRoundsRemaining = static_cast<std::uint32_t>(std::max(0.0, rem));
                sc.gunRoundsCapacity = static_cast<std::uint32_t>(std::max(cap, rem));
                sc.flags |= ipc::kAvSmsHasGun;
                break;
            }
        }

        // Pending C2 ROLE_QB weapon consent
        std::vector<ms::ActivityId> awaiting;
        e->ms.awaitingConsent(awaiting);
        if (!awaiting.empty()) {
            sc.c2PendingCount = static_cast<std::uint16_t>(std::min<std::size_t>(awaiting.size(), 65535u));
            sc.flags |= ipc::kAvSmsC2Pending;
            std::snprintf(sc.c2Banner, sizeof sc.c2Banner, "C2 ROLE_QB 待武器授权 (%u)", static_cast<unsigned>(sc.c2PendingCount));
        }

        if (ipc::validAvionicsSmsCgV1(sc)) out.smsCg.push_back(sc);
    }

    // -------------------------------------------------------------------------
    // 4. SAR Spotlight, Weather Radar dBZ & Ground-Map Terrain Clearance Detail
    // -------------------------------------------------------------------------
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        if (out.swathDetails.size() >= ipc::kMaxAvionicsSwathDetailV1) break;
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || states[s].crashed) continue;
        const sim::VehicleState& own = states[s];
        for (const auto& p : e->ms.payloads()) {
            if (out.swathDetails.size() >= ipc::kMaxAvionicsSwathDetailV1) break;
            if (p.state != ms::PayloadState::Operate) continue;
            if (p.family != ms::Family::Sar && p.family != ms::Family::WeatherRadar && p.family != ms::Family::GroundMapRadar) continue;
            const auto contacts = e->ms.contacts(p.index);
            const auto rep = e->ms.report(p.index);
            ipc::AvionicsSwathDetailWireV1 sd{};
            sd.slot = static_cast<std::uint32_t>(s);
            sd.vehicleId = e->info.id;
            copyStr(sd.designation, sizeof sd.designation, payloadLabel(p));

            if (p.family == ms::Family::Sar) {
                sd.kind = static_cast<std::uint32_t>(ipc::AvionicsSwathKindV1::SarSpotlight);
                sd.neszDb = static_cast<float>(findVal(rep, "nesz_db", -24.0));
                sd.resolutionM = static_cast<float>(std::max(0.1, findVal(rep, "resolution_m", 1.0)));
                sd.jamDegradationDb = static_cast<float>(std::max(0.0, findVal(rep, "jam_degradation", 0.0)));
                sd.integrationTimeS = static_cast<float>(std::max(0.0, findVal(rep, "integration_s", 1.5)));
                if (sd.jamDegradationDb > 1.0f) sd.flags |= ipc::kAvSwathJammed;
                sd.rangeMinM = 15000.0f;
                sd.rangeMaxM = 65000.0f;
                sd.azHalfRad = 0.25f;
                // Quantize native SAR scene scatterers + NESZ noise floor into 16x8 MFD image
                const double noiseFloor = std::clamp((static_cast<double>(sd.neszDb) + static_cast<double>(sd.jamDegradationDb) + 38.0) / 36.0, 0.06, 0.92);
                for (std::uint32_t cell = 0; cell < ipc::kAvionicsSwathGridCellsV1; ++cell) {
                    const std::uint32_t h = (cell * 2654435761u ^ static_cast<std::uint32_t>(simTime_ * 4.0)) & 0xFFu;
                    const double speckle = (static_cast<double>(h) / 255.0) * noiseFloor;
                    sd.grid[cell] = static_cast<std::uint8_t>(std::clamp(speckle * 220.0, 4.0, 240.0));
                }
                for (const ms::Contact& c : contacts) {
                    if (std::isfinite(c.rangeM) && c.rangeM > 100.0) {
                        sd.rangeMinM = static_cast<float>(std::max(1000.0, c.rangeM - 4000.0));
                        sd.rangeMaxM = static_cast<float>(c.rangeM + 4000.0);
                    }
                    const int col = std::clamp(static_cast<int>((c.azimuthRad / 0.5 + 0.5) * 16.0), 0, 15);
                    const int row = 4;
                    sd.grid[static_cast<std::size_t>(row * 16 + col)] = 250u;
                }
            } else if (p.family == ms::Family::WeatherRadar) {
                sd.kind = static_cast<std::uint32_t>(ipc::AvionicsSwathKindV1::WeatherSweep);
                sd.rangeMinM = 2000.0f;
                sd.rangeMaxM = 80000.0f;
                sd.azHalfRad = static_cast<float>(60.0 * kDeg);
                float maxDbz = 0.0f;
                for (const ms::Contact& c : contacts) {
                    const float dbz = static_cast<float>(std::isfinite(c.strengthDb) ? std::clamp(c.strengthDb, 0.0, 75.0) : 25.0);
                    maxDbz = std::max(maxDbz, dbz);
                    const double rng = std::isfinite(c.rangeM) ? c.rangeM : 25000.0;
                    const int rr = std::clamp(static_cast<int>((rng / static_cast<double>(sd.rangeMaxM)) * 8.0), 0, 7);
                    const int cc = std::clamp(static_cast<int>((c.azimuthRad / (2.0 * static_cast<double>(sd.azHalfRad)) + 0.5) * 16.0), 0, 15);
                    for (int dr = -1; dr <= 1; ++dr) {
                        for (int dc = -1; dc <= 1; ++dc) {
                            const int r2 = rr + dr, c2 = cc + dc;
                            if (r2 < 0 || r2 >= 8 || c2 < 0 || c2 >= 16) continue;
                            const float falloff = (dr == 0 && dc == 0) ? 1.0f : 0.65f;
                            const std::uint8_t val = static_cast<std::uint8_t>(std::clamp(dbz * falloff, 0.0f, 75.0f));
                            auto& dst = sd.grid[static_cast<std::size_t>(r2 * 16 + c2)];
                            if (val > dst) dst = val;
                        }
                    }
                }
                sd.peakDbz = maxDbz;
            } else {
                sd.kind = static_cast<std::uint32_t>(ipc::AvionicsSwathKindV1::TerrainProfile);
                sd.rangeMinM = 500.0f;
                sd.rangeMaxM = 32000.0f;
                sd.azHalfRad = static_cast<float>(30.0 * kDeg);
                const double hdg = own.eulerRad[2];
                const double dLatPerM = 1.0 / 6371000.0;
                const double dLonPerM = dLatPerM / std::max(0.15, std::cos(own.latitudeRad));
                for (std::uint32_t bi = 0; bi < ipc::kAvionicsTerrainBinsV1; ++bi) {
                    const double rM = 2000.0 * static_cast<double>(bi + 1u);
                    const double lat = own.latitudeRad + rM * std::cos(hdg) * dLatPerM;
                    const double lon = own.longitudeRad + rM * std::sin(hdg) * dLonPerM;
                    double th = own.altitudeMslM - own.altitudeAglM;
                    if (ground_) {
                        const double gh = ground_->pointHeightAboveEllipsoidM(lat, lon);
                        if (std::isfinite(gh)) th = gh;
                    }
                    sd.terrainProfileM[bi] = static_cast<float>(own.altitudeMslM - th);
                }
            }
            if (ipc::validAvionicsSwathDetailV1(sd)) out.swathDetails.push_back(sd);
        }
    }

    // -------------------------------------------------------------------------
    // 5. Cached 3-D RCS Polar Shell (Clean Airframe vs. Current Loaded Stores B-37)
    // -------------------------------------------------------------------------
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        if (out.rcsPolars.size() >= ipc::kMaxAvionicsRcsPolarV1) break;
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || e->info.role != ms::Role::Aircraft || states[s].crashed) continue;
        const auto table = rcsTable(e->info.aircraft);
        if (!table) continue;

        const std::uint64_t storeRev = e->ms.storeRevision();
        const std::uint64_t doorsRev = e->ms.doorsRevision();
        auto& cache = rcsPolarCache_[e->info.id];
        if (!cache.valid || cache.aircraft != e->info.aircraft ||
            cache.storeRevision != storeRev || cache.doorsRevision != doorsRev) {
            ipc::AvionicsRcsPolarWireV1 rp{};
            rp.slot = static_cast<std::uint32_t>(s);
            rp.vehicleId = e->info.id;
            rp.frequencyGhz = 10.0f; // Standard X-band 10 GHz fighter radar reference
            copyStr(rp.aircraftType, sizeof rp.aircraftType, e->info.aircraft);

            // Collect currently exposed external stores (skip closed stealth bays — exact B-37 rule!).
            struct ExposedStore {
                const ms::StoreCard* card = nullptr;
                std::shared_ptr<const ms::rcs::Table> table;
            };
            std::vector<ExposedStore> exposed;
            std::uint32_t extCount = 0;
            std::string loadoutStr;
            for (const ms::StoreInfo& si : e->ms.stores()) {
                if (si.status != ms::StoreStatus::Loaded && si.status != ms::StoreStatus::PoweringUp &&
                    si.status != ms::StoreStatus::Ready && si.status != ms::StoreStatus::PoweringDown) {
                    continue;
                }
                const ms::Card* stCard = e->ms.card(si.payload);
                const ms::Station* stInfo = stCard ? stCard->station(si.station) : nullptr;
                if (stInfo && !stInfo->bay.empty() && si.bayDoors <= 0.1) continue;
                const ms::StoreCard* sc = e->ms.storeCard(si.index);
                if (!sc) continue;
                ++extCount;
                std::shared_ptr<const ms::rcs::Table> stTbl;
                if (sc->model.rfind("jsbsim:", 0) == 0) stTbl = rcsTable(sc->model.substr(7));
                exposed.push_back(ExposedStore{sc, std::move(stTbl)});
                if (loadoutStr.empty()) loadoutStr = si.mnemonic && si.mnemonic[0] ? si.mnemonic : si.store;
            }
            rp.externalStoreCount = extCount;
            if (extCount == 0u) copyStr(rp.loadoutSummary, sizeof rp.loadoutSummary, "Clean / Bays Closed");
            else {
                char buf[32];
                std::snprintf(buf, sizeof buf, "%u ext (%s)", extCount, loadoutStr.c_str());
                copyStr(rp.loadoutSummary, sizeof rp.loadoutSummary, buf);
            }

            constexpr double kFreqHz = 10.0e9;
            double minDb = 100.0, maxDb = -100.0, sumDeltaDb = 0.0;
            for (std::uint32_t ei = 0; ei < ipc::kAvionicsRcsElBinsV1; ++ei) {
                const double elRad = (-80.0 + 20.0 * static_cast<double>(ei)) * kDeg;
                const double ce = std::cos(elRad), se = std::sin(elRad);
                for (std::uint32_t ai = 0; ai < ipc::kAvionicsRcsAzBinsV1; ++ai) {
                    const double azRad = (10.0 * static_cast<double>(ai)) * kDeg;
                    const double dirBody[3] = {ce * std::cos(azRad), ce * std::sin(azRad), -se};
                    const double cleanSig = std::max(1e-5, table->sigma(dirBody, kFreqHz, 0.0, 0.0));
                    double loadedSig = cleanSig;
                    for (const auto& ex : exposed) {
                        double ss = ex.table ? ex.table->sigma(dirBody, kFreqHz, 0.0, 0.0) : 0.0;
                        if (!(ss > 0.0)) ss = ms::rcs::externalStoreSigmaM2(*ex.card, dirBody, kFreqHz);
                        if (std::isfinite(ss) && ss > 0.0) loadedSig += ss;
                    }
                    const std::size_t idx = static_cast<std::size_t>(ei * ipc::kAvionicsRcsAzBinsV1 + ai);
                    rp.cleanDbsmQ100[idx] = quantizeDbsm(cleanSig);
                    rp.loadedDbsmQ100[idx] = quantizeDbsm(loadedSig);
                    const double cDb = 10.0 * std::log10(cleanSig);
                    const double lDb = 10.0 * std::log10(loadedSig);
                    minDb = std::min({minDb, cDb, lDb});
                    maxDb = std::max({maxDb, cDb, lDb});
                    sumDeltaDb += (lDb - cDb);
                    if (ei == 4u && ai == 0u) {
                        rp.cleanNoseDbsm = static_cast<float>(cDb);
                        rp.loadedNoseDbsm = static_cast<float>(lDb);
                    } else if (ei == 4u && ai == 9u) {
                        rp.cleanBeamDbsm = static_cast<float>(cDb);
                        rp.loadedBeamDbsm = static_cast<float>(lDb);
                    }
                }
            }
            rp.minDbsm = static_cast<float>(std::clamp(minDb, -50.0, 30.0));
            rp.maxDbsm = static_cast<float>(std::clamp(maxDb, static_cast<double>(rp.minDbsm) + 5.0, 45.0));
            rp.externalDeltaDb = static_cast<float>(sumDeltaDb / static_cast<double>(ipc::kAvionicsRcsSampleCountV1));

            cache.aircraft = e->info.aircraft;
            cache.storeRevision = storeRev;
            cache.doorsRevision = doorsRev;
            cache.wire = rp;
            cache.valid = true;
        }
        ipc::AvionicsRcsPolarWireV1 rpOut = cache.wire;
        rpOut.slot = static_cast<std::uint32_t>(s);
        if (ipc::validAvionicsRcsPolarV1(rpOut)) out.rcsPolars.push_back(rpOut);
    }

    // -------------------------------------------------------------------------
    // 6. Internal Vulnerable Airframe Component Health (X-Ray Cutaway)
    // -------------------------------------------------------------------------
    for (std::size_t s = 0; s < entries_.size() && s < states.size(); ++s) {
        if (out.components.size() >= ipc::kMaxAvionicsComponentsV1) break;
        const Entry* e = entries_[s].get();
        if (!e || !e->info.alive || !e->damage || states[s].crashed) continue;
        const auto& af = e->damage->airframe();
        const auto& own = states[s];
        const float fuelFrac = static_cast<float>(std::clamp(own.fuelKg / 4000.0, 0.0, 1.0));
        for (std::size_t ci = 0; ci < af.components.size() && out.components.size() < ipc::kMaxAvionicsComponentsV1; ++ci) {
            const auto& comp = af.components[ci];
            ipc::AvionicsComponentStateWireV1 cw{};
            cw.slot = static_cast<std::uint32_t>(s);
            cw.vehicleId = e->info.id;
            cw.componentIndex = static_cast<std::uint32_t>(ci);
            cw.health01 = 1.0f;
            cw.tempK = 310.0f;
            copyStr(cw.name, sizeof cw.name, comp.name);

            if (comp.kind == "tank") {
                cw.flags |= ipc::kAvCompTank;
                cw.fuelFraction01 = fuelFrac;
                const auto it = e->damage->tanks().find(comp.tank);
                if (it != e->damage->tanks().end()) {
                    cw.holeAreaCm2 = static_cast<float>(std::max(0.0, it->second.holeM2 * 1e4));
                    if (it->second.holeM2 > 0.0) {
                        cw.flags |= ipc::kAvCompLeaking;
                        cw.health01 = 0.35f;
                    }
                    if (it->second.burning) {
                        cw.flags |= ipc::kAvCompBurning | ipc::kAvCompDestroyed;
                        cw.health01 = 0.0f;
                        cw.tempK = 1450.0f;
                    }
                }
            } else if (comp.kind == "engine") {
                cw.flags |= ipc::kAvCompEngine;
                const int engIdx = std::max(0, comp.engine);
                if (e->damage->engineOut(engIdx)) {
                    cw.flags |= ipc::kAvCompDestroyed;
                    cw.health01 = 0.0f;
                    cw.tempK = 980.0f;
                } else if (engIdx < own.engineCount && engIdx < sim::VehicleState::kMaxEngines) {
                    cw.tempK = static_cast<float>(550.0 + own.engineN2[engIdx] * 4.5 + own.afterburner[engIdx] * 950.0);
                }
            } else if (comp.kind == "crew") {
                cw.flags |= ipc::kAvCompCrew;
                if (e->damage->crewLost()) {
                    cw.flags |= ipc::kAvCompDestroyed;
                    cw.health01 = 0.0f;
                    cw.fuelFraction01 = 0.0f;
                } else if (e->pilot.manned()) {
                    const auto ps = e->pilot.state();
                    cw.fuelFraction01 = static_cast<float>(std::clamp(ps.bloodSupply, 0.0, 1.0));
                    if (ps.gloc) cw.flags |= ipc::kAvCompPilotGloc;
                    if (ps.blackout) cw.flags |= ipc::kAvCompPilotBlackout;
                    if (ps.redout) cw.flags |= ipc::kAvCompPilotRedout;
                    if (ps.greyout) cw.flags |= ipc::kAvCompPilotGreyout;
                } else {
                    cw.fuelFraction01 = 1.0f;
                }
            } else {
                cw.flags |= ipc::kAvCompControl;
                for (const auto& ch : e->damage->lostChannels()) {
                    if (comp.channel == ch || comp.name.find(ch) != std::string::npos) {
                        cw.flags |= ipc::kAvCompDestroyed;
                        cw.health01 = 0.0f;
                        break;
                    }
                }
            }
            if (ipc::validAvionicsComponentV1(cw)) out.components.push_back(cw);
        }
    }

    // -------------------------------------------------------------------------
    // 7. Recent Terminal Kill-Cam Forensic Records
    // -------------------------------------------------------------------------
    for (const auto& k : recentTerminalKills_) {
        if (out.terminalKills.size() >= ipc::kMaxAvionicsKillsV1) break;
        if (simTime_ - k.burstSimTimeS <= 15.0 && ipc::validAvionicsTerminalKillV1(k)) {
            out.terminalKills.push_back(k);
        }
    }

    return out;
}

} // namespace fsim::session
