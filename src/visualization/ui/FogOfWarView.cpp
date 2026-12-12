#include "visualization/ui/FogOfWarView.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/MandatoryPanel.h"

#include "foundation/transport/WorldMirror.h"
#include "visualization/vfx/effects/TacticalVolumes.h"

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace fsim::ui {

namespace {

constexpr double kPi = 3.14159265358979323846;

void ecefDeltaEn(const sim::VehicleState& own, const double posEcef[3], double& eastM, double& northM) noexcept {
    const double dx = posEcef[0] - own.positionEcef[0];
    const double dy = posEcef[1] - own.positionEcef[1];
    const double dz = posEcef[2] - own.positionEcef[2];
    const double sl = std::sin(own.latitudeRad), cl = std::cos(own.latitudeRad);
    const double sp = std::sin(own.longitudeRad), cp = std::cos(own.longitudeRad);
    eastM = -sp * dx + cp * dy;
    northM = -sl * cp * dx - sl * sp * dy + cl * dz;
}

double ecefDirToAzNorth(const sim::VehicleState& own, const double dirEcef[3]) noexcept {
    const double sl = std::sin(own.latitudeRad), cl = std::cos(own.latitudeRad);
    const double sp = std::sin(own.longitudeRad), cp = std::cos(own.longitudeRad);
    const double east = -sp * dirEcef[0] + cp * dirEcef[1];
    const double north = -sl * cp * dirEcef[0] - sl * sp * dirEcef[1] + cl * dirEcef[2];
    return std::atan2(east, north);
}

int toSideInt(world::TacticalVolumes::Side s) noexcept {
    return s == world::TacticalVolumes::Side::Blue ? 1 : s == world::TacticalVolumes::Side::Red ? 2 : 0;
}

bool projectPoint(const vsg::dvec3& posEcef, const vsg::dmat4& view, const vsg::dmat4& proj,
                  std::uint32_t originX, std::uint32_t originY,
                  std::uint32_t width, std::uint32_t height, ImVec2& out) noexcept {
    if (width == 0 || height == 0) return false;
    const vsg::dvec4 clip = proj * (view * vsg::dvec4(posEcef.x, posEcef.y, posEcef.z, 1.0));
    if (!std::isfinite(clip.w) || clip.w <= 1e-4) return false;
    const double nx = clip.x / clip.w;
    const double ny = clip.y / clip.w;
    if (!std::isfinite(nx) || !std::isfinite(ny)) return false;
    out.x = static_cast<float>(static_cast<double>(originX) + (nx * 0.5 + 0.5) * static_cast<double>(width));
    out.y = static_cast<float>(static_cast<double>(originY) + (ny * 0.5 + 0.5) * static_cast<double>(height));
    return nx >= -1.25 && nx <= 1.25 && ny >= -1.25 && ny <= 1.25;
}

} // namespace

std::vector<unsigned char> computeAgentVisibleSlots(
    std::size_t slotCount,
    int selectedSlot,
    const std::vector<unsigned char>& alive,
    const std::vector<MonitorGui::VehicleMeta>& meta,
    const ipc::TacticalOverlayFrameV1* tactical) {
    std::vector<unsigned char> mask(slotCount, 0u);
    if (selectedSlot < 0 || static_cast<std::size_t>(selectedSlot) >= slotCount) return mask;
    const std::size_t sel = static_cast<std::size_t>(selectedSlot);
    if (sel < alive.size() && alive[sel]) mask[sel] = 1u;

    const auto selSide = sel < meta.size()
        ? world::TacticalVolumes::inferSide(meta[sel].name)
        : world::TacticalVolumes::Side::Neutral;

    // Strictly ONLY same-side modeled Link 16 / C2 datalink peers (never enemy truth slots!)
    if (tactical) {
        for (const auto& lk : tactical->links) {
            const auto kind = static_cast<ipc::TacticalLinkKindV1>(lk.kind);
            if (kind != ipc::TacticalLinkKindV1::Link16Dms && kind != ipc::TacticalLinkKindV1::C2Consent) continue;
            int peer = -1;
            if (static_cast<int>(lk.fromSlot) == selectedSlot && lk.toSlot < slotCount) peer = static_cast<int>(lk.toSlot);
            else if (static_cast<int>(lk.toSlot) == selectedSlot && lk.fromSlot < slotCount) peer = static_cast<int>(lk.fromSlot);
            if (peer < 0 || static_cast<std::size_t>(peer) == sel) continue;
            const auto pIdx = static_cast<std::size_t>(peer);
            if (pIdx >= alive.size() || !alive[pIdx]) continue;
            const auto peerSide = pIdx < meta.size()
                ? world::TacticalVolumes::inferSide(meta[pIdx].name)
                : world::TacticalVolumes::Side::Neutral;
            if (selSide == world::TacticalVolumes::Side::Neutral || peerSide == selSide) {
                mask[pIdx] = 1u;
            }
        }
    }
    return mask;
}

FogOfWarView::FogOfWarView(std::shared_ptr<ViewerControls> controls)
    : controls_(std::move(controls)), fusionScratch_(std::make_unique<ipc::FusionRecordV1>()) {}

void FogOfWarView::reset() {
    activeMode_ = 0;
    selectedSlot_ = -1;
    selectedName_.clear();
    simTime_ = 0.0;
    hasOwn_ = false;
    ownState_ = sim::VehicleState{};
    originX_ = 0;
    originY_ = 0;
    truthEntities_.clear();
    agentPeerEntities_.clear();
    agentTracks_.clear();
    agentRays_.clear();
    ownRadar_.reset();
    ownSmsCg_.reset();
    if (fusionScratch_) *fusionScratch_ = ipc::FusionRecordV1{};
}

void FogOfWarView::update(const ipc::WorldMirror* mirror,
                          const ipc::AvionicsShowcaseFrameV1* avionics,
                          const ipc::TacticalOverlayFrameV1* tactical,
                          const std::vector<sim::VehicleState>* states,
                          const std::vector<unsigned char>* alive,
                          const std::vector<MonitorGui::VehicleMeta>* meta,
                          int selectedSlot,
                          const vsg::dmat4& viewMat,
                          const vsg::dmat4& projMat,
                          std::uint32_t width,
                          std::uint32_t height,
                          double simTime,
                          std::uint32_t viewportX,
                          std::uint32_t viewportY) {
    activeMode_ = controls_ ? std::clamp(controls_->fogOfWarMode.load(std::memory_order_relaxed), 0, kFogOfWarModeCount - 1) : 0;
    if (activeMode_ == static_cast<int>(FogOfWarMode::RefereeTruth)) {
        return; // Zero overhead when OFF!
    }

    selectedSlot_ = selectedSlot;
    simTime_ = simTime;
    viewMat_ = viewMat;
    projMat_ = projMat;
    originX_ = viewportX;
    originY_ = viewportY;
    width_ = width;
    height_ = height;
    truthEntities_.clear();
    agentPeerEntities_.clear();
    agentTracks_.clear();
    agentRays_.clear();
    ownRadar_.reset();
    ownSmsCg_.reset();
    hasOwn_ = false;

    if (!states || !alive || selectedSlot < 0 ||
        static_cast<std::size_t>(selectedSlot) >= states->size() ||
        static_cast<std::size_t>(selectedSlot) >= alive->size() ||
        !(*alive)[static_cast<std::size_t>(selectedSlot)]) {
        return;
    }

    const std::size_t sel = static_cast<std::size_t>(selectedSlot);
    ownState_ = (*states)[sel];
    hasOwn_ = true;
    static const std::vector<MonitorGui::VehicleMeta> kEmptyMeta;
    const auto& vm = meta ? *meta : kEmptyMeta;
    selectedName_ = (sel < vm.size() && !vm[sel].name.empty()) ? vm[sel].name : ("v" + std::to_string(sel));

    const auto agentMask = computeAgentVisibleSlots(states->size(), selectedSlot, *alive, vm, tactical);

    // 1. Truth entities (ONLY populated for SplitComparison's left Referee pane — NEVER read by Agent pane!)
    if (activeMode_ == static_cast<int>(FogOfWarMode::SplitComparison)) {
        for (std::size_t i = 0; i < states->size() && i < alive->size(); ++i) {
            if (!(*alive)[i]) continue;
            const auto& st = (*states)[i];
            TruthEntity te;
            te.slot = static_cast<std::uint32_t>(i);
            te.name = (i < vm.size() && !vm[i].name.empty()) ? vm[i].name : ("v" + std::to_string(i));
            te.type = (i < vm.size()) ? vm[i].type : std::string();
            ecefDeltaEn(ownState_, st.positionEcef, te.relEastM, te.relNorthM);
            te.altitudeM = st.altitudeMslM;
            te.headingRad = st.eulerRad[2];
            te.side = toSideInt(world::TacticalVolumes::inferSide(te.name));
            const auto g = MonitorGui::classifyVehicleGlyph(te.type, te.name);
            te.isMissile = (g == MonitorGui::LabelGlyph::Missile || g == MonitorGui::LabelGlyph::BombStore);
            te.isSelected = (i == sel);
            truthEntities_.push_back(te);
            if (i < agentMask.size() && agentMask[i] && i != sel) {
                agentPeerEntities_.push_back(te);
            }
        }
    }

    // 2. Strictly Agent-legal perceived tracks (own FusionRecordV1 or own tactical radar tracks)
    bool hasFusion = false;
    if (mirror && mirror->valid() && fusionScratch_ &&
        mirror->fusion(static_cast<std::uint32_t>(selectedSlot), *fusionScratch_) &&
        ipc::validFusionRecordV1(*fusionScratch_)) {
        hasFusion = true;
        for (std::uint32_t i = 0; i < fusionScratch_->count; ++i) {
            const auto& fe = fusionScratch_->entities[i];
            if (fe.state >= 2u) continue;
            AgentTrack at;
            // FusionEntityWireV1::stateEcef[6] is interleaved [x, vx, y, vy, z, vz];
            // position diagonals of row-major 6x6 covarianceEcef[36] are (0,0)=0, (2,2)=14, (4,4)=28.
            at.worldEcef[0] = fe.stateEcef[0];
            at.worldEcef[1] = fe.stateEcef[2];
            at.worldEcef[2] = fe.stateEcef[4];
            ecefDeltaEn(ownState_, at.worldEcef, at.relEastM, at.relNorthM);
            const double varPos = std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[14] + fe.covarianceEcef[28]);
            at.uncertaintyM = static_cast<float>(std::clamp(std::sqrt(varPos), 120.0, 12000.0));
            at.trackId = fe.id;
            at.linkOnly = (fe.sourceKinds == 2u);
            at.identity = fe.identityKnown == 1u ? static_cast<int>(fe.standardIdentity) : 0;
            agentTracks_.push_back(at);
        }
    }
    if (!hasFusion && tactical) {
        for (const auto& rt : tactical->radarTracks) {
            if (static_cast<int>(rt.slot) != selectedSlot) continue;
            AgentTrack at;
            at.worldEcef[0] = rt.positionEcef[0];
            at.worldEcef[1] = rt.positionEcef[1];
            at.worldEcef[2] = rt.positionEcef[2];
            ecefDeltaEn(ownState_, rt.positionEcef, at.relEastM, at.relNorthM);
            at.uncertaintyM = (rt.flags & ipc::kTactTrackConfirmed) ? 350.0f : 1100.0f;
            at.trackId = rt.trackId;
            at.designated = (rt.flags & ipc::kTactTrackDesignated) != 0u;
            agentTracks_.push_back(at);
        }
    }

    // 3. Strictly own radar wedge + own RWR/ESM bearing-only rays + own EO/IR optical rays
    if (tactical) {
        for (const auto& r : tactical->radars) {
            if (static_cast<int>(r.slot) == selectedSlot && (r.flags & ipc::kTactRadarSeeker) == 0u) {
                ownRadar_ = r;
                break;
            }
        }
        for (const auto& e : tactical->esmRays) {
            if (static_cast<int>(e.observerSlot) != selectedSlot) continue;
            AgentBearingRay ray;
            ray.dirEcef[0] = static_cast<double>(e.rayDirEcef[0]);
            ray.dirEcef[1] = static_cast<double>(e.rayDirEcef[1]);
            ray.dirEcef[2] = static_cast<double>(e.rayDirEcef[2]);
            ray.azNorthRad = ecefDirToAzNorth(ownState_, ray.dirEcef);
            ray.isOptical = false;
            ray.isWarning = (e.flags & ipc::kTactEsmWarning) != 0u;
            std::snprintf(ray.label, sizeof ray.label, "%s", ray.isWarning ? "RWR 告警" : "RWR 测向");
            agentRays_.push_back(ray);
        }
    }
    if (avionics) {
        for (const auto& o : avionics->opticalContacts) {
            if (static_cast<int>(o.observerSlot) != selectedSlot) continue;
            AgentBearingRay ray;
            ray.dirEcef[0] = o.targetDirEcef[0];
            ray.dirEcef[1] = o.targetDirEcef[1];
            ray.dirEcef[2] = o.targetDirEcef[2];
            ray.azNorthRad = ecefDirToAzNorth(ownState_, ray.dirEcef);
            ray.isOptical = true;
            ray.isWarning = (o.flags & ipc::kAvOptWarning) != 0u;
            ray.hasLrfRange = (o.flags & ipc::kAvOptLrfActive) != 0u && o.lrfRangeM > 1.0f;
            ray.lrfRangeM = ray.hasLrfRange ? o.lrfRangeM : 0.0f;
            if (ray.hasLrfRange) {
                std::snprintf(ray.label, sizeof ray.label, "LRF %.1fkm", static_cast<double>(ray.lrfRangeM) * 1e-3);
            } else {
                std::snprintf(ray.label, sizeof ray.label, "EO/IR 被动");
            }
            agentRays_.push_back(ray);
        }
        for (const auto& s : avionics->smsCg) {
            if (static_cast<int>(s.slot) == selectedSlot) {
                ownSmsCg_ = s;
                break;
            }
        }
    }
}

void FogOfWarView::record(vsg::CommandBuffer&) const {
    if (!controls_ || !hasOwn_) return;
    if (activeMode_ == static_cast<int>(FogOfWarMode::AgentFogOfWar)) {
        drawAgentHudOverlay();
    } else if (activeMode_ == static_cast<int>(FogOfWarMode::SplitComparison)) {
        drawSplitComparisonCanvas();
    }
}

void FogOfWarView::drawAgentHudOverlay() const {
    const float k = uiScale();
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    const float vpX = static_cast<float>(originX_);
    const float vpY = static_cast<float>(originY_);
    const float vpW = (width_ > 0u) ? static_cast<float>(width_) : display.x;
    const float vpH = (height_ > 0u) ? static_cast<float>(height_) : display.y;
    const float vpR = vpX + vpW;
    const float vpB = vpY + vpH;
    const bool plan2Mode = controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed);
    const bool subRectActive = (originX_ > 0u || originY_ > 0u || plan2Mode ||
                                (width_ > 0u && vpW < display.x - 1.0f) ||
                                (height_ > 0u && vpH < display.y - 1.0f));

    const float topBarBottom = controls_->topBarBottomPx.load(std::memory_order_relaxed);
    const float topY = subRectActive
                           ? std::max(vpY + 10.0f * k,
                                      (topBarBottom > vpY && topBarBottom < vpB - 60.0f * k) ? (topBarBottom + 8.0f * k) : (vpY + 10.0f * k))
                           : std::max(topBarBottom + 8.0f * k, 46.0f * k);
    const float vpCenterX = vpX + vpW * 0.5f;
    ImDrawList* bg = ImGui::GetBackgroundDrawList();
    if (subRectActive) {
        bg->PushClipRect(ImVec2(vpX, vpY), ImVec2(vpR, vpB), true);
    }

    // 1. Top-center Agent Fog-of-War status banner (strictly bounded within active viewport sub-rect)
    char ribbon[160];
    std::snprintf(ribbon, sizeof ribbon,
                  "纯智能体视角 · AGENT FOG-OF-WAR (truth=0) · %s · 航迹 %zu · 测向 %zu  [按 F 切换]",
                  selectedName_.c_str(), agentTracks_.size(), agentRays_.size());
    const ImVec2 rSz = ImGui::CalcTextSize(ribbon);
    const float padX = 14.0f * k, padY = 5.0f * k;
    const float minEdgeX = vpX + 6.0f * k;
    const float maxEdgeX = std::max(minEdgeX + 20.0f, vpR - 6.0f * k);
    const float rx0 = std::max(minEdgeX, vpCenterX - rSz.x * 0.5f - padX);
    const float rx1 = std::min(maxEdgeX, vpCenterX + rSz.x * 0.5f + padX);
    const float ry0 = topY;
    const float ry1 = std::min(vpB - 6.0f * k, topY + rSz.y + padY * 2.0f);
    bg->AddRectFilled(ImVec2(rx0, ry0), ImVec2(rx1, ry1), colour(12, 32, 42, 224), 10.0f * k);
    bg->AddRect(ImVec2(rx0, ry0), ImVec2(rx1, ry1), colour(68, 218, 242, 220), 10.0f * k, 1.3f * k, 0);
    bg->AddText(ImVec2(rx0 + padX, ry0 + padY), colour(198, 246, 255, 255), ribbon);

    // 2. Pending C2 ROLE_QB consent alert banner (strictly own C2 queue)
    if (ownSmsCg_ && (ownSmsCg_->flags & ipc::kAvSmsC2Pending) != 0u && ownSmsCg_->c2PendingCount > 0u) {
        char c2Buf[128];
        std::snprintf(c2Buf, sizeof c2Buf, "C2 ROLE_QB 待授权 (%u): %s",
                      static_cast<unsigned>(ownSmsCg_->c2PendingCount),
                      ownSmsCg_->c2Banner[0] ? ownSmsCg_->c2Banner : "等待武器释放许可");
        const ImVec2 cSz = ImGui::CalcTextSize(c2Buf);
        const float cx0 = std::max(minEdgeX, vpCenterX - cSz.x * 0.5f - padX);
        const float cx1 = std::min(maxEdgeX, vpCenterX + cSz.x * 0.5f + padX);
        const float cy0 = ry1 + 6.0f * k;
        const float cy1 = std::min(vpB - 6.0f * k, cy0 + cSz.y + padY * 2.0f);
        bg->AddRectFilled(ImVec2(cx0, cy0), ImVec2(cx1, cy1), colour(64, 38, 8, 232), 8.0f * k);
        bg->AddRect(ImVec2(cx0, cy0), ImVec2(cx1, cy1), colour(255, 206, 62, 245), 8.0f * k, 1.5f * k, 0);
        bg->AddText(ImVec2(cx0 + padX, cy0 + padY), colour(255, 234, 152, 255), c2Buf);
    }

    // 3. Projected 3-D covariance uncertainty circles for fused / radar tracks
    const vsg::dvec3 ownPos(ownState_.positionEcef[0], ownState_.positionEcef[1], ownState_.positionEcef[2]);
    ImVec2 ownPt;
    const bool ownOnScreen = projectPoint(ownPos, viewMat_, projMat_, originX_, originY_, width_, height_, ownPt);

    for (const auto& tr : agentTracks_) {
        const vsg::dvec3 p(tr.worldEcef[0], tr.worldEcef[1], tr.worldEcef[2]);
        ImVec2 pt;
        if (!projectPoint(p, viewMat_, projMat_, originX_, originY_, width_, height_, pt)) continue;
        // Project a 1-sigma lateral point to compute perspective-accurate screen radius
        const vsg::dvec3 up = vsg::normalize(p);
        const vsg::dvec3 east = vsg::normalize(vsg::cross(vsg::dvec3(0.0, 0.0, 1.0), up));
        ImVec2 edgePt;
        float radPx = 18.0f * k;
        if (projectPoint(p + east * static_cast<double>(tr.uncertaintyM), viewMat_, projMat_, originX_, originY_, width_, height_, edgePt)) {
            radPx = std::clamp(std::hypot(edgePt.x - pt.x, edgePt.y - pt.y), 10.0f * k, 95.0f * k);
        }
        const ImU32 col = tr.designated ? colour(255, 210, 68, 235)
                        : (tr.identity == 3) ? colour(255, 92, 82, 220)
                        : (tr.identity == 2) ? colour(68, 224, 168, 220)
                                             : colour(92, 212, 255, 220);
        bg->AddCircle(pt, radPx, col, 32, 1.6f * k);
        bg->AddCircleFilled(pt, radPx, (col & 0x00FFFFFFu) | 0x20000000u, 32);
    }

    // 4. Projected bearing-only RWR & EO/IR azimuth rays in viewport
    if (ownOnScreen) {
        for (const auto& ray : agentRays_) {
            const double rayLen = ray.hasLrfRange ? static_cast<double>(ray.lrfRangeM) : 32000.0;
            const vsg::dvec3 farPt(ownPos.x + ray.dirEcef[0] * rayLen,
                                   ownPos.y + ray.dirEcef[1] * rayLen,
                                   ownPos.z + ray.dirEcef[2] * rayLen);
            ImVec2 endPt;
            if (!projectPoint(farPt, viewMat_, projMat_, originX_, originY_, width_, height_, endPt)) continue;
            const ImU32 rCol = ray.isWarning ? colour(255, 78, 72, 235)
                             : ray.isOptical ? colour(255, 198, 76, 220)
                                             : colour(234, 118, 255, 210);
            constexpr int kDashes = 10;
            for (int d = 0; d < kDashes; ++d) {
                const float t0 = static_cast<float>(d) / static_cast<float>(kDashes);
                const float t1 = (static_cast<float>(d) + 0.55f) / static_cast<float>(kDashes);
                bg->AddLine(ImVec2(ownPt.x + (endPt.x - ownPt.x) * t0, ownPt.y + (endPt.y - ownPt.y) * t0),
                            ImVec2(ownPt.x + (endPt.x - ownPt.x) * t1, ownPt.y + (endPt.y - ownPt.y) * t1),
                            rCol, 1.7f * k);
            }
            bg->AddText(ImVec2(endPt.x + 5.0f * k, endPt.y - ImGui::GetTextLineHeight() * 0.5f), rCol, ray.label);
        }
    }
    if (subRectActive) {
        bg->PopClipRect();
    }
}

void FogOfWarView::drawSplitComparisonCanvas() const {
    const float k = uiScale();
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    const float vpX = static_cast<float>(originX_);
    const float vpY = static_cast<float>(originY_);
    const float vpW = (width_ > 0u) ? static_cast<float>(width_) : display.x;
    const float vpH = (height_ > 0u) ? static_cast<float>(height_) : display.y;
    const float vpR = vpX + vpW;
    const float vpB = vpY + vpH;
    const bool plan2Mode = controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed);
    const bool subRectActive = (originX_ > 0u || originY_ > 0u || plan2Mode ||
                                (width_ > 0u && vpW < display.x - 1.0f) ||
                                (height_ > 0u && vpH < display.y - 1.0f));

    float leftX = 0.0f, rightX = 0.0f, topY = 0.0f, botY = 0.0f;
    if (subRectActive) {
        const float pad = std::min(10.0f * k, std::min(vpW, vpH) * 0.04f);
        leftX = vpX + pad;
        rightX = vpR - pad;
        topY = vpY + pad;
        botY = vpB - pad;
    } else {
        topY = std::max(controls_->topBarBottomPx.load(std::memory_order_relaxed) + 10.0f * k, 50.0f * k);
        leftX = std::max(14.0f * k, controls_->leftDockRightPx.load(std::memory_order_relaxed) + 10.0f * k);
        const float rightL = controls_->rightDockLeftPx.load(std::memory_order_relaxed);
        rightX = (rightL > 40.0f && rightL < display.x - 14.0f * k) ? (rightL - 10.0f * k) : (display.x - 14.0f * k);
        const float botTop = controls_->bottomBarTopPx.load(std::memory_order_relaxed);
        botY = (botTop > 100.0f) ? (botTop - 10.0f * k) : (display.y - 14.0f * k);
    }

    const float rawAvailW = std::max(1.0f, rightX - leftX);
    const float rawAvailH = std::max(1.0f, botY - topY);
    const float availW = subRectActive ? rawAvailW : std::max(460.0f * k, rawAvailW);
    const float availH = subRectActive ? rawAvailH : std::max(280.0f * k, rawAvailH);
    const float winW = std::min(availW, subRectActive ? (availW * 0.92f) : std::max(560.0f * k, display.x * 0.58f));
    const float winH = std::min(availH, subRectActive ? (availH * 0.84f) : std::max(340.0f * k, display.y * 0.54f));
    const float winX = leftX + std::max(0.0f, (availW - winW) * 0.5f);
    const float winY = topY + std::max(0.0f, (availH - winH) * 0.5f);

    ImGui::SetNextWindowPos(ImVec2(winX, winY), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(winW, winH), ImGuiCond_Always);
    if (!beginMandatoryPanel("裁判真值 vs 纯智能体战争迷雾 (truth=0) 同步分屏对比###fow_split",
                             ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        ImGui::End();
        return;
    }

    // Header summary + quick mode buttons
    ImGui::TextColored(tint(0.96f, 0.78f, 0.36f), "左: 裁判真值 (Referee Truth · %zu 实体)", truthEntities_.size());
    ImGui::SameLine(0.0f, 18.0f * k);
    ImGui::TextColored(tint(0.38f, 0.92f, 1.0f), "右: 纯智能体感知 (%s · 航迹 %zu · 测向 %zu)",
                       selectedName_.c_str(), agentTracks_.size(), agentRays_.size());
    ImGui::SameLine();
    const float btnW = ImGui::CalcTextSize("切回真值 [F]").x + 14.0f * k;
    if (ImGui::GetContentRegionAvail().x > btnW) {
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - btnW);
    }
    if (ImGui::SmallButton("切回真值 [F]")) {
        controls_->fogOfWarMode.store(static_cast<int>(FogOfWarMode::RefereeTruth), std::memory_order_relaxed);
    }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float splitGap = 8.0f * k;
    const float paneW = std::max(16.0f, (avail.x - splitGap) * 0.5f);
    const float paneH = std::max(16.0f, avail.y - 1.5f * ImGui::GetTextLineHeightWithSpacing());
    const ImVec2 base = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("fow_split_canvas", ImVec2(avail.x, paneH));
    ImDrawList* dl = ImGui::GetWindowDrawList();

    // Auto-compute shared map range so both panes remain 100% geometrically synchronized
    double maxDistM = 10000.0;
    for (const auto& te : truthEntities_) {
        maxDistM = std::max(maxDistM, std::hypot(te.relEastM, te.relNorthM) * 1.25);
    }
    for (const auto& tr : agentTracks_) {
        maxDistM = std::max(maxDistM, std::hypot(tr.relEastM, tr.relNorthM) * 1.25);
    }
    const double scaleM = std::clamp(maxDistM, 10000.0, 180000.0);

    const ImVec2 l0(base.x, base.y), l1(base.x + paneW, base.y + paneH);
    const ImVec2 r0(l1.x + splitGap, base.y), r1(r0.x + paneW, base.y + paneH);
    const ImVec2 lc((l0.x + l1.x) * 0.5f, (l0.y + l1.y) * 0.5f);
    const ImVec2 rc((r0.x + r1.x) * 0.5f, (r0.y + r1.y) * 0.5f);
    const float rad = std::min(paneW, paneH) * 0.44f;

    auto placeLabelY = [&](std::vector<ImVec2>& placed, float lx, float ly, float minY, float maxY) -> float {
        const float lineH = ImGui::GetTextLineHeight() + 2.0f * k;
        float y = std::clamp(ly, minY, maxY);
        for (int tries = 0; tries < 6; ++tries) {
            bool hit = false;
            for (const auto& p : placed) {
                if (std::abs(p.x - lx) < 92.0f * k && std::abs(p.y - y) < lineH) {
                    y += (tries % 2 == 0) ? lineH : -lineH * 1.5f;
                    y = std::clamp(y, minY, maxY);
                    hit = true;
                    break;
                }
            }
            if (!hit) break;
        }
        placed.push_back(ImVec2(lx, y));
        return y;
    };

    auto drawBackdrop = [&](ImVec2 p0, ImVec2 p1, ImVec2 c, ImU32 borderCol, const char* badge) {
        dl->AddRectFilled(p0, p1, colour(6, 13, 21, 248), 5.0f * k);
        dl->AddCircle(c, rad, colour(34, 70, 96, 155), 56, 1.0f);
        dl->AddCircle(c, rad * 0.5f, colour(28, 56, 78, 120), 48, 1.0f);
        dl->AddLine(ImVec2(c.x - rad, c.y), ImVec2(c.x + rad, c.y), colour(28, 56, 78, 110));
        dl->AddLine(ImVec2(c.x, c.y - rad), ImVec2(c.x, c.y + rad), colour(28, 56, 78, 110));
        dl->AddRect(p0, p1, borderCol, 5.0f * k, 1.5f * k, 0);
        dl->AddText(ImVec2(p0.x + 8.0f * k, p0.y + 6.0f * k), borderCol, badge);
    };

    auto mapPt = [&](ImVec2 c, double eM, double nM) -> ImVec2 {
        return ImVec2(c.x + static_cast<float>(std::clamp(eM / scaleM, -1.0, 1.0)) * rad,
                      c.y - static_cast<float>(std::clamp(nM / scaleM, -1.0, 1.0)) * rad);
    };

    // LEFT PANE: REFEREE TRUTH (all aircraft, stealth enemies, missiles, true names)
    drawBackdrop(l0, l1, lc, colour(246, 192, 68, 225), "REFEREE TRUTH · 全真值世界");
    std::vector<ImVec2> placedLeft;
    for (const auto& te : truthEntities_) {
        const ImVec2 pt = mapPt(lc, te.relEastM, te.relNorthM);
        const ImU32 col = te.isSelected ? colour(255, 255, 255, 255)
                        : te.isMissile  ? colour(255, 178, 56, 250)
                        : (te.side == 1) ? colour(68, 196, 255, 248)
                        : (te.side == 2) ? colour(255, 86, 78, 248)
                                         : colour(196, 214, 228, 240);
        const float sz = te.isMissile ? (3.5f * k) : (5.0f * k);
        const float hx = static_cast<float>(std::sin(te.headingRad));
        const float hy = -static_cast<float>(std::cos(te.headingRad));
        dl->AddLine(pt, ImVec2(pt.x + hx * sz * 2.2f, pt.y + hy * sz * 2.2f), col, 1.4f * k);
        if (te.side == 2) {
            const ImVec2 dia[4] = {{pt.x, pt.y - sz}, {pt.x + sz, pt.y}, {pt.x, pt.y + sz}, {pt.x - sz, pt.y}};
            dl->AddPolyline(dia, 4, col, ImDrawFlags_Closed, 1.6f * k);
        } else {
            dl->AddCircleFilled(pt, sz * 0.85f, col, 14);
        }
        const float lx = std::min(pt.x + sz + 4.0f * k, l1.x - 84.0f * k);
        const float ly = placeLabelY(placedLeft, lx, pt.y - ImGui::GetTextLineHeight() * 0.5f, l0.y + 22.0f * k, l1.y - 18.0f * k);
        dl->AddText(ImVec2(lx, ly), col, te.name.c_str());
    }

    // RIGHT PANE: STRICT AGENT FOG-OF-WAR (truth == 0; own radar wedge, own peers, fused covariance rings, DF rays, C2)
    drawBackdrop(r0, r1, rc, colour(66, 220, 248, 235), "AGENT FOG-OF-WAR · 仅本机感知 (truth=0)");
    std::vector<ImVec2> placedRight;
    if (ownRadar_ && (ownRadar_->flags & ipc::kTactRadarSearching) != 0u) {
        const double hdg = ownState_.eulerRad[2];
        const double aMid = hdg + static_cast<double>(ownRadar_->azimuthCentreRad);
        const double aHalf = std::max(0.15, static_cast<double>(ownRadar_->azimuthHalfWidthRad));
        const float rLen = static_cast<float>(std::clamp(static_cast<double>(ownRadar_->detectionRangeM) / scaleM, 0.15, 0.98)) * rad;
        const ImVec2 pA(rc.x + static_cast<float>(std::sin(aMid - aHalf)) * rLen, rc.y - static_cast<float>(std::cos(aMid - aHalf)) * rLen);
        const ImVec2 pB(rc.x + static_cast<float>(std::sin(aMid + aHalf)) * rLen, rc.y - static_cast<float>(std::cos(aMid + aHalf)) * rLen);
        const bool jammed = (ownRadar_->flags & ipc::kTactRadarJammed) != 0u;
        dl->AddTriangleFilled(rc, pA, pB, jammed ? colour(186, 58, 168, 46) : colour(42, 184, 152, 42));
        dl->AddLine(rc, pA, colour(78, 224, 186, 175), 1.2f * k);
        dl->AddLine(rc, pB, colour(78, 224, 186, 175), 1.2f * k);
        if (jammed && ownRadar_->burnThroughRangeM > 100.0f) {
            const float btR = static_cast<float>(std::clamp(static_cast<double>(ownRadar_->burnThroughRangeM) / scaleM, 0.08, 0.95)) * rad;
            dl->PathArcTo(rc, btR, static_cast<float>(aMid - aHalf - kPi * 0.5), static_cast<float>(aMid + aHalf - kPi * 0.5), 18);
            dl->PathStroke(colour(255, 206, 58, 235), 0, 1.8f * k);
        }
    }
    // Own-ship center marker
    dl->AddCircleFilled(rc, 4.8f * k, colour(255, 255, 255, 255), 16);
    {
        const float lx = rc.x + 7.0f * k;
        const float ly = placeLabelY(placedRight, lx, rc.y - ImGui::GetTextLineHeight() * 0.5f, r0.y + 22.0f * k, r1.y - 18.0f * k);
        dl->AddText(ImVec2(lx, ly), colour(220, 246, 255, 255), selectedName_.c_str());
    }

    // Modeled same-side Link 16 peers ONLY
    for (const auto& peer : agentPeerEntities_) {
        const ImVec2 pt = mapPt(rc, peer.relEastM, peer.relNorthM);
        dl->AddLine(rc, pt, colour(56, 204, 242, 72), 1.0f);
        dl->AddCircle(pt, 4.5f * k, colour(68, 218, 255, 245), 14, 1.5f * k);
        const float lx = std::min(pt.x + 6.0f * k, r1.x - 84.0f * k);
        const float ly = placeLabelY(placedRight, lx, pt.y - ImGui::GetTextLineHeight() * 0.5f, r0.y + 22.0f * k, r1.y - 18.0f * k);
        dl->AddText(ImVec2(lx, ly), colour(142, 228, 255, 240), peer.name.c_str());
    }
    // Bearing-only RWR & EO/IR rays (dashed to perimeter when passive!)
    for (const auto& ray : agentRays_) {
        const float rFrac = ray.hasLrfRange ? static_cast<float>(std::clamp(static_cast<double>(ray.lrfRangeM) / scaleM, 0.1, 0.98)) : 0.96f;
        const ImVec2 ep(rc.x + static_cast<float>(std::sin(ray.azNorthRad)) * rad * rFrac,
                        rc.y - static_cast<float>(std::cos(ray.azNorthRad)) * rad * rFrac);
        const ImU32 rCol = ray.isWarning ? colour(255, 78, 72, 240)
                         : ray.isOptical ? colour(255, 198, 76, 225)
                                         : colour(232, 118, 255, 220);
        dl->AddLine(rc, ep, rCol, 1.5f * k);
        dl->AddText(ImVec2(std::clamp(ep.x - 18.0f * k, r0.x + 4.0f, r1.x - 54.0f * k),
                           std::clamp(ep.y - 6.0f * k, r0.y + 18.0f * k, r1.y - 16.0f * k)),
                    rCol, ray.label);
    }
    // Own fused / radar tracks + uncertainty circles (zero truth IDs!)
    for (const auto& tr : agentTracks_) {
        const ImVec2 pt = mapPt(rc, tr.relEastM, tr.relNorthM);
        const float uncPx = std::clamp(static_cast<float>(static_cast<double>(tr.uncertaintyM) / scaleM) * rad, 5.5f * k, 28.0f * k);
        const ImU32 col = tr.designated ? colour(255, 210, 68, 250) : colour(98, 228, 255, 245);
        dl->AddCircle(pt, uncPx, (col & 0x00FFFFFFu) | 0x99000000u, 22, 1.2f * k);
        dl->AddCircleFilled(pt, uncPx, (col & 0x00FFFFFFu) | 0x22000000u, 22);
        const float d = 4.5f * k;
        const ImVec2 dia[4] = {{pt.x, pt.y - d}, {pt.x + d, pt.y}, {pt.x, pt.y + d}, {pt.x - d, pt.y}};
        dl->AddPolyline(dia, 4, col, ImDrawFlags_Closed, 1.6f * k);
        char tid[32];
        std::snprintf(tid, sizeof tid, "%s#%llu", tr.linkOnly ? "L16" : "T", static_cast<unsigned long long>(tr.trackId));
        dl->AddText(ImVec2(pt.x + uncPx + 3.0f * k, pt.y - ImGui::GetTextLineHeight() * 0.5f), col, tid);
    }

    ImGui::TextDisabled("共享比例尺 %.0f km · 右侧严格隔离裁判真值，未探测隐身/地形遮蔽目标完全隐藏", scaleM * 1e-3);
    ImGui::End();
}

} // namespace fsim::ui
