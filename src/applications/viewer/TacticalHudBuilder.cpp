#include "applications/viewer/TacticalHudBuilder.h"

#include "foundation/transport/WorldMirror.h"
#include "visualization/vfx/effects/TacticalVolumes.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace fsim::app {

TacticalHudBuilder::TacticalHudBuilder()
    : fogMission_(std::make_unique<ipc::MissionRecord>()),
      fogFusion_(std::make_unique<ipc::FusionRecordV1>()) {}

void TacticalHudBuilder::reset() {
    fogMissionSlot_ = -1;
    fogMissionRev_ = ~0ull;
    fogMissionValid_ = false;
    if (fogMission_) fogMission_ = std::make_unique<ipc::MissionRecord>();
    if (fogFusion_) *fogFusion_ = ipc::FusionRecordV1{};
}

std::vector<ui::MonitorGui::Label> TacticalHudBuilder::buildLabels(const SessionFrame& frame,
                                                                   const ipc::WorldMirror* liveMirror,
                                                                   int selectedSlot,
                                                                   const vsg::dmat4& viewMat,
                                                                   const vsg::dmat4& projMat,
                                                                   std::uint32_t width,
                                                                   std::uint32_t height,
                                                                   const vsg::dvec3& eyeEcef) {
    std::vector<ui::MonitorGui::Label> labels;
    if (!frame.hasBatch || !frame.alive || selectedSlot < 0) return labels;

    const auto& states = frame.drawnStates;
    const auto& alive = *frame.alive;
    const std::size_t selIdx = static_cast<std::size_t>(selectedSlot);
    if (selIdx >= states.size() || selIdx >= alive.size() || !alive[selIdx]) return labels;

    const std::size_t slots = alive.size();
    static const std::vector<ui::MonitorGui::VehicleMeta> kEmptyMeta;
    const auto& meta = frame.vehicleMeta ? *frame.vehicleMeta : kEmptyMeta;

    auto glyphForSlot = [&](std::size_t idx) -> ui::MonitorGui::LabelGlyph {
        if (idx >= meta.size()) return ui::MonitorGui::LabelGlyph::Auto;
        return ui::MonitorGui::classifyVehicleGlyph(meta[idx].type, meta[idx].name);
    };
    auto iconForSlot = [&](std::size_t idx) -> std::uint8_t {
        if (idx >= meta.size()) return 0u;
        const auto g = glyphForSlot(idx);
        if (g == ui::MonitorGui::LabelGlyph::Missile || g == ui::MonitorGui::LabelGlyph::BombStore) return 3u;
        const auto side = world::TacticalVolumes::inferSide(meta[idx].name);
        return side == world::TacticalVolumes::Side::Blue ? 1u
             : side == world::TacticalVolumes::Side::Red  ? 2u : 0u;
    };
    auto sideForSlot = [&](std::size_t idx) {
        return idx < meta.size() ? world::TacticalVolumes::inferSide(meta[idx].name)
                                 : world::TacticalVolumes::Side::Neutral;
    };

    const auto& own = states[selIdx];
    const vsg::dvec3 ownPos(own.positionEcef[0], own.positionEcef[1], own.positionEcef[2]);
    const auto selSide = sideForSlot(selIdx);

    std::vector<unsigned char> knownPeers(slots, 0u);
    knownPeers[selIdx] = 1u;

    // Identify active same-side modeled datalink / C2 peers.
    if (frame.tacticalFrame) {
        for (const auto& lk : frame.tacticalFrame->links) {
            const auto kind = static_cast<ipc::TacticalLinkKindV1>(lk.kind);
            if (kind != ipc::TacticalLinkKindV1::Link16Dms && kind != ipc::TacticalLinkKindV1::C2Consent) continue;
            int peer = -1;
            if (static_cast<int>(lk.fromSlot) == selectedSlot && lk.toSlot < slots) peer = static_cast<int>(lk.toSlot);
            else if (static_cast<int>(lk.toSlot) == selectedSlot && lk.fromSlot < slots) peer = static_cast<int>(lk.fromSlot);
            if (peer >= 0 && static_cast<std::size_t>(peer) != selIdx &&
                static_cast<std::size_t>(peer) < states.size() && alive[static_cast<std::size_t>(peer)]) {
                const auto peerSide = sideForSlot(static_cast<std::size_t>(peer));
                if (selSide == world::TacticalVolumes::Side::Neutral || peerSide == selSide) {
                    knownPeers[static_cast<std::size_t>(peer)] = 1u;
                }
            }
        }
    }

    // 1. Own-ship label (with off-screen edge indicator if Free camera pans away)
    {
        ui::MonitorGui::Label l;
        ui::MonitorGui::projectLabel(ownPos, viewMat, projMat, width, height, l);
        l.text = (selIdx < meta.size() && !meta[selIdx].name.empty() ? meta[selIdx].name : "v" + std::to_string(selIdx))
               + (own.diverged ? " !" : "");
        l.selected = true;
        l.iconKind = iconForSlot(selIdx);
        l.glyph = glyphForSlot(selIdx);
        l.rangeKm = static_cast<float>(vsg::length(ownPos - eyeEcef) * 1e-3);
        if (frame.flightStatus && selIdx < frame.flightStatus->size() && !own.onGround) {
            const char* word = "";
            l.severity = ui::MonitorGui::severity((*frame.flightStatus)[selIdx], &word);
            if (l.severity > 0) {
                l.text += "  ";
                l.text += word;
            }
        }
        labels.push_back(std::move(l));
    }

    // 2. Active same-side modeled datalink / C2 peers
    std::vector<vsg::dvec3> emittedPos;
    emittedPos.reserve(32);
    emittedPos.push_back(ownPos);
    for (std::size_t i = 0; i < states.size() && i < slots; ++i) {
        if (i == selIdx || !knownPeers[i] || !alive[i]) continue;
        const vsg::dvec3 pos(states[i].positionEcef[0], states[i].positionEcef[1], states[i].positionEcef[2]);
        ui::MonitorGui::Label l;
        ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
        l.text = (i < meta.size() && !meta[i].name.empty() ? meta[i].name : "v" + std::to_string(i))
               + (states[i].diverged ? " !" : "");
        l.selected = false;
        l.iconKind = iconForSlot(i);
        l.glyph = glyphForSlot(i);
        l.rangeKm = static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
        labels.push_back(std::move(l));
        emittedPos.push_back(pos);
    }

    auto nearEmitted = [&](const vsg::dvec3& p, double tolM) {
        const double tol2 = tolM * tolM;
        for (const auto& q : emittedPos) {
            if (vsg::length2(p - q) <= tol2) return true;
        }
        return false;
    };

    bool emittedOwnTrack = false;

    // 3. Live mirror own-ship radar tracks, raw dwell echoes, and multi-sensor fused tracks
    if (liveMirror && liveMirror->valid()) {
        if (fogMissionSlot_ != selectedSlot) {
            fogMissionSlot_ = selectedSlot;
            fogMissionRev_ = ~0ull;
            fogMissionValid_ = false;
        }
        if (liveMirror->mission(static_cast<std::uint32_t>(selectedSlot), *fogMission_, fogMissionRev_)) {
            fogMissionRev_ = fogMission_->revision;
            fogMissionValid_ = (fogMission_->vehicleId != 0u);
        }
        if (fogMissionValid_) {
            const double* R = own.rotationBodyToEcef;
            auto radarPosEcef = [&](double rngM, double azRad, double elRad) {
                const double ca = std::cos(azRad), sa = std::sin(azRad);
                const double ce = std::cos(elRad), se = std::sin(elRad);
                const double bx = rngM * ce * ca;
                const double by = rngM * ce * sa;
                const double bz = -rngM * se;
                return vsg::dvec3(
                    ownPos.x + R[0] * bx + R[1] * by + R[2] * bz,
                    ownPos.y + R[3] * bx + R[4] * by + R[5] * bz,
                    ownPos.z + R[6] * bx + R[7] * by + R[8] * bz);
            };
            const std::uint32_t rCount = std::min(fogMission_->radarCount, ipc::kMissionRadars);
            for (std::uint32_t ri = 0; ri < rCount; ++ri) {
                const auto& mr = fogMission_->radars[ri];
                const std::uint32_t tCount = std::min(mr.trackCount, ipc::kMissionTracks);
                for (std::uint32_t ti = 0; ti < tCount; ++ti) {
                    const auto& tr = mr.tracks[ti];
                    if (!std::isfinite(tr.rangeM) || tr.rangeM <= 50.0f) continue;
                    const vsg::dvec3 pos = radarPosEcef(tr.rangeM, tr.azimuthRad, tr.elevationRad);
                    const bool desig = (tr.flags & ipc::kMissionTrackDesignated) != 0u;
                    ui::MonitorGui::Label l;
                    ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
                    char buf[48];
                    std::snprintf(buf, sizeof buf, "%s T#%u", desig ? "锁定航迹" : "雷达航迹", tr.id);
                    l.text = buf;
                    l.iconKind = 4u;
                    l.glyph = desig ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
                    l.rangeKm = tr.rangeM * 1e-3f;
                    labels.push_back(std::move(l));
                    emittedPos.push_back(pos);
                    emittedOwnTrack = true;
                }
                const std::uint32_t dCount = std::min(mr.recentCount, ipc::kMissionDetections);
                for (std::uint32_t di = 0; di < dCount; ++di) {
                    const auto& det = mr.recent[di];
                    if (!std::isfinite(det.rangeM) || det.rangeM <= 50.0f) continue;
                    if (fogMission_->simTime - det.timeS > 2.5 || det.timeS > fogMission_->simTime + 0.5) continue;
                    const vsg::dvec3 pos = radarPosEcef(det.rangeM, det.azimuthRad, det.elevationRad);
                    if (nearEmitted(pos, 650.0)) continue;
                    ui::MonitorGui::Label l;
                    ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
                    l.text = "雷达回波";
                    l.iconKind = 4u;
                    l.glyph = ui::MonitorGui::LabelGlyph::RadarEcho;
                    l.rangeKm = det.rangeM * 1e-3f;
                    labels.push_back(std::move(l));
                    emittedPos.push_back(pos);
                    emittedOwnTrack = true;
                }
            }
        }
        if (liveMirror->fusion(static_cast<std::uint32_t>(selectedSlot), *fogFusion_) &&
            ipc::validFusionRecordV1(*fogFusion_)) {
            for (std::uint32_t fi = 0; fi < fogFusion_->count; ++fi) {
                const auto& fe = fogFusion_->entities[fi];
                if (fe.state >= 2u) continue;
                const vsg::dvec3 pos(fe.stateEcef[0], fe.stateEcef[1], fe.stateEcef[2]);
                if (vsg::length2(pos) < 1e10 || nearEmitted(pos, 750.0)) continue;
                ui::MonitorGui::Label l;
                ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
                char buf[56];
                const bool linkOnly = (fe.sourceKinds == 2u);
                const char* prefix = linkOnly ? "链路航迹" : "融合航迹";
                if (fe.identityKnown == 1u && fe.standardIdentity == 2u) {
                    std::snprintf(buf, sizeof buf, "友机 %s #%llu", prefix, static_cast<unsigned long long>(fe.id));
                    l.iconKind = (selSide == world::TacticalVolumes::Side::Red) ? 2u : 1u;
                } else if (fe.identityKnown == 1u && fe.standardIdentity == 3u) {
                    std::snprintf(buf, sizeof buf, "敌机 %s #%llu", prefix, static_cast<unsigned long long>(fe.id));
                    l.iconKind = 4u;
                } else {
                    std::snprintf(buf, sizeof buf, "%s #%llu", prefix, static_cast<unsigned long long>(fe.id));
                    l.iconKind = 4u;
                }
                l.glyph = linkOnly ? ui::MonitorGui::LabelGlyph::LinkTrack : ui::MonitorGui::LabelGlyph::FusedTrack;
                l.text = buf;
                l.rangeKm = static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
                labels.push_back(std::move(l));
                emittedPos.push_back(pos);
                emittedOwnTrack = true;
            }
        }
    } else if (frame.tacticalFrame) {
        // Replay own-ship radar tracks & raw dwell detections (including electronic false targets / chaff)
        for (const auto& rt : frame.tacticalFrame->radarTracks) {
            if (static_cast<int>(rt.slot) != selectedSlot) continue;
            if ((rt.flags & ipc::kTactTrackConfirmed) == 0u) continue;
            const vsg::dvec3 pos(rt.positionEcef[0], rt.positionEcef[1], rt.positionEcef[2]);
            if (vsg::length2(pos) < 1e10) continue;
            ui::MonitorGui::Label l;
            ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
            char buf[48];
            const bool desig = (rt.flags & ipc::kTactTrackDesignated) != 0u;
            std::snprintf(buf, sizeof buf, "%s T#%u", desig ? "锁定航迹" : "雷达航迹", rt.trackId);
            l.text = buf;
            l.iconKind = 4u;
            l.glyph = desig ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
            l.rangeKm = rt.rangeM > 1.0f ? rt.rangeM * 1e-3f : static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
            labels.push_back(std::move(l));
            emittedPos.push_back(pos);
            emittedOwnTrack = true;
        }
        for (const auto& rt : frame.tacticalFrame->radarTracks) {
            if (static_cast<int>(rt.slot) != selectedSlot) continue;
            if ((rt.flags & ipc::kTactTrackConfirmed) != 0u) continue;
            const vsg::dvec3 pos(rt.positionEcef[0], rt.positionEcef[1], rt.positionEcef[2]);
            if (vsg::length2(pos) < 1e10 || nearEmitted(pos, 650.0)) continue;
            ui::MonitorGui::Label l;
            ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
            l.text = "雷达回波";
            l.iconKind = 4u;
            l.glyph = ui::MonitorGui::LabelGlyph::RadarEcho;
            l.rangeKm = rt.rangeM > 1.0f ? rt.rangeM * 1e-3f : static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
            labels.push_back(std::move(l));
            emittedPos.push_back(pos);
            emittedOwnTrack = true;
        }
    }

    // 4. Unified missile seeker tracked/midcourse target & legacy .tact fallback (identical across Live & Replay!)
    if (frame.tacticalFrame) {
        for (const auto& r : frame.tacticalFrame->radars) {
            if (static_cast<int>(r.slot) != selectedSlot || (r.flags & ipc::kTactRadarHasTarget) == 0u) continue;
            const bool isSeeker = (r.flags & ipc::kTactRadarSeeker) != 0u;
            if (!isSeeker && emittedOwnTrack) continue;
            // Passive bearing-only IR seeker: never fabricate a range dot.
            if (isSeeker && r.targetRangeM <= 1.0f) continue;
            const vsg::dvec3 pos(r.targetEcef[0], r.targetEcef[1], r.targetEcef[2]);
            if (vsg::length2(pos) < 1e10 || nearEmitted(pos, 400.0)) continue;
            ui::MonitorGui::Label l;
            ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
            if (isSeeker) {
                const bool trk = (r.flags & ipc::kTactRadarSttLock) != 0u;
                l.text = trk ? "导引头锁定" : "中段目标";
                l.glyph = trk ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
            } else {
                const bool locked = (r.flags & (ipc::kTactRadarSttLock | ipc::kTactRadarIlluminating)) != 0u;
                l.text = locked ? "锁定目标" : "雷达目标";
                l.glyph = locked ? ui::MonitorGui::LabelGlyph::RadarLock : ui::MonitorGui::LabelGlyph::RadarTrack;
            }
            l.iconKind = 4u;
            l.rangeKm = r.targetRangeM > 1.0f ? r.targetRangeM * 1e-3f : static_cast<float>(vsg::length(pos - ownPos) * 1e-3);
            labels.push_back(std::move(l));
            emittedPos.push_back(pos);
        }
    }

    return labels;
}

} // namespace fsim::app
