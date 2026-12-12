#include "applications/viewer/TacticalHudBuilder.h"

#include "foundation/transport/WorldMirror.h"
#include "visualization/vfx/effects/TacticalVolumes.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <string>

namespace fsim::app {

namespace {

/// Formats raw simulator type slugs (e.g. "jsbsim:fa18c", "f22a", "aim120c") into
/// crisp Tacview callout designations ("F/A-18C", "F-22A", "AIM-120C").
std::string formatShortTypeCode(const std::string& rawType) {
    if (rawType.empty()) return {};
    std::string s = rawType;
    if (const auto colon = s.rfind(':'); colon != std::string::npos) s = s.substr(colon + 1);
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (s == "f22a") return "F-22A";
    if (s == "f35a") return "F-35A";
    if (s == "f35c") return "F-35C";
    if (s == "fa18c") return "F/A-18C";
    if (s == "fa18e") return "F/A-18E";
    if (s == "ea18g") return "EA-18G";
    if (s == "f15c") return "F-15C";
    if (s == "f15e") return "F-15E";
    if (s == "f16c") return "F-16C";
    if (s == "f14d") return "F-14D";
    if (s == "a10c") return "A-10C";
    if (s == "j20a") return "J-20A";
    if (s == "j16") return "J-16";
    if (s == "j15") return "J-15";
    if (s == "j11b") return "J-11B";
    if (s == "j10c") return "J-10C";
    if (s == "su27s") return "Su-27S";
    if (s == "su30sm") return "Su-30SM";
    if (s == "su35s") return "Su-35S";
    if (s == "su57") return "Su-57";
    if (s == "su25") return "Su-25";
    if (s == "mig29") return "MiG-29";
    if (s == "e7a") return "E-7A";
    if (s == "e3g") return "E-3G";
    if (s == "e2d") return "E-2D";
    if (s == "kj500") return "KJ-500";
    if (s == "kc135r") return "KC-135R";
    if (s == "kc46a") return "KC-46A";
    if (s == "il78") return "Il-78";
    if (s == "c17a") return "C-17A";
    if (s == "c130j") return "C-130J";
    if (s == "b2a") return "B-2A";
    if (s == "b52h") return "B-52H";
    if (s == "h6k") return "H-6K";
    if (s == "u2s") return "U-2S";
    if (s == "mq9") return "MQ-9";
    if (s == "uh60") return "UH-60";
    if (s == "uh1h") return "UH-1H";
    if (s == "ah64") return "AH-64";
    if (s == "ch47") return "CH-47";
    if (s == "aim120c") return "AIM-120C";
    if (s == "aim120d") return "AIM-120D";
    if (s == "aim9x") return "AIM-9X";
    if (s == "aim54c") return "AIM-54C";
    if (s == "pl15") return "PL-15";
    if (s == "pl10") return "PL-10";
    if (s == "r77") return "R-77";
    if (s == "r77m") return "R-77M";
    if (s == "r73") return "R-73";
    if (s == "agm88") return "AGM-88";
    if (s == "gbu31") return "GBU-31";
    std::string out;
    out.reserve(std::min<std::size_t>(s.size(), 10u));
    for (std::size_t i = 0; i < s.size() && out.size() < 10u; ++i) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(s[i]))));
    }
    return out;
}

/// Strips redundant team prefix ("blue-", "red-") in Tacview tags where badge color already identifies force.
std::string compactTacviewCallsign(const std::string& callsign) {
    auto startsWithICase = [](const std::string& s, const char* prefix) {
        const std::size_t n = std::char_traits<char>::length(prefix);
        if (s.size() <= n) return false;
        for (std::size_t i = 0; i < n; ++i) {
            if (std::tolower(static_cast<unsigned char>(s[i])) != prefix[i]) return false;
        }
        return true;
    };
    if (startsWithICase(callsign, "blue-")) return callsign.substr(5);
    if (startsWithICase(callsign, "blue_")) return callsign.substr(5);
    if (startsWithICase(callsign, "red-"))  return callsign.substr(4);
    if (startsWithICase(callsign, "red_"))  return callsign.substr(4);
    return callsign;
}

/// Extracts trailing numeric launch serial (e.g. "red-dragon-1-pl15-14" -> "#14") if present.
std::string extractTrailingSerial(const std::string& callsign) {
    if (callsign.empty() || !std::isdigit(static_cast<unsigned char>(callsign.back()))) return {};
    std::size_t end = callsign.size();
    std::size_t start = end;
    while (start > 0 && std::isdigit(static_cast<unsigned char>(callsign[start - 1]))) --start;
    if (start > 0 && (callsign[start - 1] == '-' || callsign[start - 1] == '#' || callsign[start - 1] == '_')) {
        return "#" + callsign.substr(start, end - start);
    }
    return {};
}

} // namespace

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
        l.vehicleSlot = selectedSlot;
        l.hasWorldPos = true;
        l.worldPosEcef[0] = ownPos.x;
        l.worldPosEcef[1] = ownPos.y;
        l.worldPosEcef[2] = ownPos.z;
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
        l.vehicleSlot = static_cast<int>(i);
        l.hasWorldPos = true;
        l.worldPosEcef[0] = pos.x;
        l.worldPosEcef[1] = pos.y;
        l.worldPosEcef[2] = pos.z;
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
                    l.hasWorldPos = true;
                    l.worldPosEcef[0] = pos.x;
                    l.worldPosEcef[1] = pos.y;
                    l.worldPosEcef[2] = pos.z;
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
                    l.hasWorldPos = true;
                    l.worldPosEcef[0] = pos.x;
                    l.worldPosEcef[1] = pos.y;
                    l.worldPosEcef[2] = pos.z;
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
                // FusionEntityWireV1::stateEcef[6] uses interleaved [x, vx, y, vy, z, vz] layout.
                const vsg::dvec3 pos(fe.stateEcef[0], fe.stateEcef[2], fe.stateEcef[4]);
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
                l.hasWorldPos = true;
                l.worldPosEcef[0] = pos.x;
                l.worldPosEcef[1] = pos.y;
                l.worldPosEcef[2] = pos.z;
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
            l.hasWorldPos = true;
            l.worldPosEcef[0] = pos.x;
            l.worldPosEcef[1] = pos.y;
            l.worldPosEcef[2] = pos.z;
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
            l.hasWorldPos = true;
            l.worldPosEcef[0] = pos.x;
            l.worldPosEcef[1] = pos.y;
            l.worldPosEcef[2] = pos.z;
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
            l.hasWorldPos = true;
            l.worldPosEcef[0] = pos.x;
            l.worldPosEcef[1] = pos.y;
            l.worldPosEcef[2] = pos.z;
            labels.push_back(std::move(l));
            emittedPos.push_back(pos);
        }
    }

    return labels;
}

std::vector<ui::MonitorGui::Label> TacticalHudBuilder::buildTacviewLabels(
    const SessionFrame& frame,
    const ipc::WorldMirror* liveMirror,
    int selectedSlot,
    bool strictAgentFog,
    const std::vector<unsigned char>* agentVisibleMask,
    const vsg::dmat4& viewMat,
    const vsg::dmat4& projMat,
    std::uint32_t width,
    std::uint32_t height,
    const vsg::dvec3& eyeEcef) {
    std::vector<ui::MonitorGui::Label> labels;
    if (!frame.hasBatch || !frame.alive) return labels;

    const auto& states = frame.drawnStates;
    const auto& alive = *frame.alive;
    const std::size_t slots = std::min(states.size(), alive.size());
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

    const bool hasSelected = selectedSlot >= 0 && static_cast<std::size_t>(selectedSlot) < slots &&
                             alive[static_cast<std::size_t>(selectedSlot)];
    const vsg::dvec3 refPos = hasSelected
        ? vsg::dvec3(states[static_cast<std::size_t>(selectedSlot)].positionEcef[0],
                     states[static_cast<std::size_t>(selectedSlot)].positionEcef[1],
                     states[static_cast<std::size_t>(selectedSlot)].positionEcef[2])
        : eyeEcef;

    for (std::size_t i = 0; i < slots; ++i) {
        if (!alive[i]) continue;
        if (strictAgentFog && agentVisibleMask &&
            (i >= agentVisibleMask->size() || (*agentVisibleMask)[i] == 0u)) {
            continue; // Strict zero-truth-leakage in Agent Fog-of-War mode
        }
        const auto& st = states[i];
        const vsg::dvec3 pos(st.positionEcef[0], st.positionEcef[1], st.positionEcef[2]);
        if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z) || vsg::length2(pos) < 1e10) {
            continue;
        }

        ui::MonitorGui::Label l;
        ui::MonitorGui::projectLabel(pos, viewMat, projMat, width, height, l);
        l.selected = (static_cast<int>(i) == selectedSlot);
        l.iconKind = iconForSlot(i);
        l.glyph = glyphForSlot(i);
        l.tacviewGlyph = true;
        l.rangeKm = static_cast<float>(vsg::length(pos - (l.selected ? eyeEcef : refPos)) * 1e-3);
        l.vehicleSlot = static_cast<int>(i);
        l.hasWorldPos = true;
        l.worldPosEcef[0] = pos.x;
        l.worldPosEcef[1] = pos.y;
        l.worldPosEcef[2] = pos.z;

        const std::string callsign = (i < meta.size() && !meta[i].name.empty())
            ? meta[i].name
            : ("v" + std::to_string(i));
        const std::string typeCode = (i < meta.size() && !meta[i].type.empty())
            ? formatShortTypeCode(meta[i].type)
            : std::string();
        const double mach = std::isfinite(st.mach) && st.mach > 0.01
            ? st.mach
            : (std::isfinite(st.airspeedTrueMs) ? st.airspeedTrueMs / 340.3 : 0.0);
        const double altM = std::isfinite(st.altitudeMslM) ? st.altitudeMslM : 0.0;
        const double loadG = std::isfinite(st.loadFactor) ? st.loadFactor : 1.0;

        char altBuf[20];
        if (std::abs(altM) >= 1000.0) std::snprintf(altBuf, sizeof altBuf, "%.1fk", altM * 1e-3);
        else std::snprintf(altBuf, sizeof altBuf, "%.0fm", altM);

        const std::string shortCall = compactTacviewCallsign(callsign);
        char tag[128];
        if (l.iconKind == 3u) {
            // Compact weapon callout: never repeat full launcher callsign when 10-20 missiles are airborne.
            const std::string wpnName = !typeCode.empty() ? typeCode : shortCall;
            if (l.selected) {
                const std::string serial = extractTrailingSerial(callsign);
                if (!serial.empty()) {
                    std::snprintf(tag, sizeof tag, "%s %s M%.1f %s", wpnName.c_str(), serial.c_str(), mach, altBuf);
                } else {
                    std::snprintf(tag, sizeof tag, "%s M%.1f %s", wpnName.c_str(), mach, altBuf);
                }
            } else {
                std::snprintf(tag, sizeof tag, "%s M%.1f", wpnName.c_str(), mach);
            }
        } else {
            const bool showG = l.selected || std::abs(loadG) >= 3.5;
            if (!typeCode.empty()) {
                if (showG) {
                    std::snprintf(tag, sizeof tag, "%s %s M%.1f %s %.1fG",
                                  shortCall.c_str(), typeCode.c_str(), mach, altBuf, loadG);
                } else {
                    std::snprintf(tag, sizeof tag, "%s %s M%.1f %s",
                                  shortCall.c_str(), typeCode.c_str(), mach, altBuf);
                }
            } else if (showG) {
                std::snprintf(tag, sizeof tag, "%s M%.1f %s %.1fG", shortCall.c_str(), mach, altBuf, loadG);
            } else {
                std::snprintf(tag, sizeof tag, "%s M%.1f %s", shortCall.c_str(), mach, altBuf);
            }
        }
        l.text = tag;
        if (st.diverged) l.text += " !";

        if (frame.flightStatus && i < frame.flightStatus->size() && !st.onGround) {
            const char* word = "";
            l.severity = ui::MonitorGui::severity((*frame.flightStatus)[i], &word);
        }

        // Project 3-D velocity lookahead vector for on-screen entities
        if (!l.offscreen) {
            const double* R = st.rotationBodyToEcef;
            vsg::dvec3 velEcef(
                R[0] * st.velocityBodyMs[0] + R[1] * st.velocityBodyMs[1] + R[2] * st.velocityBodyMs[2],
                R[3] * st.velocityBodyMs[0] + R[4] * st.velocityBodyMs[1] + R[5] * st.velocityBodyMs[2],
                R[6] * st.velocityBodyMs[0] + R[7] * st.velocityBodyMs[1] + R[8] * st.velocityBodyMs[2]);
            double speed = vsg::length(velEcef);
            if (!(speed > 5.0) && std::isfinite(st.airspeedTrueMs) && st.airspeedTrueMs > 5.0) {
                velEcef = vsg::dvec3(R[0], R[3], R[6]) * st.airspeedTrueMs;
                speed = st.airspeedTrueMs;
            }
            if (speed > 5.0 && std::isfinite(speed)) {
                // Scale lookahead time with camera distance so velocity arrows stay informative at both WVR and 60 km BVR
                const double eyeDist = vsg::length(pos - eyeEcef);
                const double lookAheadM = std::clamp(eyeDist * 0.045, speed * 2.5, speed * 14.0);
                const vsg::dvec3 tipPos = pos + (velEcef / speed) * lookAheadM;
                ui::MonitorGui::Label tipProj;
                ui::MonitorGui::projectLabel(tipPos, viewMat, projMat, width, height, tipProj);
                if (!tipProj.offscreen) {
                    const float dx = tipProj.x - l.x;
                    const float dy = tipProj.y - l.y;
                    const float segPx = std::hypot(dx, dy);
                    if (segPx > 3.0f) {
                        const float clampedPx = std::clamp(segPx, 18.0f, 88.0f);
                        l.hasVelocityVec = true;
                        l.velTipX = l.x + (dx / segPx) * clampedPx;
                        l.velTipY = l.y + (dy / segPx) * clampedPx;
                    }
                }
            }
        }

        labels.push_back(std::move(l));
    }

    // In Agent Fog-of-War mode, also append sensor/link tracks from buildLabels (excluding duplicate entity badges)
    if (strictAgentFog && hasSelected) {
        auto sensorLabels = buildLabels(frame, liveMirror, selectedSlot, viewMat, projMat, width, height, eyeEcef);
        for (auto& sl : sensorLabels) {
            if (sl.iconKind == 4u) labels.push_back(std::move(sl));
        }
    }

    return labels;
}

} // namespace fsim::app
