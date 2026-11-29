#include "visualization/ui/AvionicsMfdGui.h"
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
constexpr double kDeg = kPi / 180.0;

ImU32 flirGrey(float v01, bool blackHot, int alpha = 255) noexcept {
    const float t = std::clamp(blackHot ? (1.0f - v01) : v01, 0.0f, 1.0f);
    const int g = static_cast<int>(std::clamp(t * 255.0f, 0.0f, 255.0f));
    return colour(g, g, g, alpha);
}

ImU32 ironbowHeat(float v01) noexcept {
    const float t = std::clamp(v01, 0.0f, 1.0f);
    const float r = std::clamp(2.2f * t - 0.15f, 0.0f, 1.0f);
    const float g = std::clamp(2.4f * t - 0.95f, 0.0f, 1.0f);
    const float b = std::clamp(t < 0.45f ? (t * 1.9f) : (1.5f - t * 1.8f), 0.0f, 1.0f);
    return colour(static_cast<int>(r * 255.0f), static_cast<int>(g * 255.0f), static_cast<int>(b * 255.0f), 255);
}

ImU32 weatherDbzColor(float dbz) noexcept {
    if (dbz < 18.0f) return colour(0, 0, 0, 0);
    if (dbz < 30.0f) return colour(46, 204, 92, 215);   // Light precipitation (green)
    if (dbz < 40.0f) return colour(242, 210, 48, 230);  // Moderate (yellow)
    if (dbz < 50.0f) return colour(236, 62, 52, 240);   // Heavy / convective (red)
    return colour(228, 66, 238, 248);                   // Extreme hail / turbulence (magenta)
}

void ecefDeltaToLocalEn(const sim::VehicleState& own, const double targetEcef[3],
                        double& eastM, double& northM) noexcept {
    const double dx = targetEcef[0] - own.positionEcef[0];
    const double dy = targetEcef[1] - own.positionEcef[1];
    const double dz = targetEcef[2] - own.positionEcef[2];
    const double sl = std::sin(own.latitudeRad), cl = std::cos(own.latitudeRad);
    const double sp = std::sin(own.longitudeRad), cp = std::cos(own.longitudeRad);
    eastM = -sp * dx + cp * dy;
    northM = -sl * cp * dx - sl * sp * dy + cl * dz;
}

} // namespace

AvionicsMfdGui::AvionicsMfdGui(std::shared_ptr<ViewerControls> controls)
    : controls_(std::move(controls)), ownFusion_(std::make_unique<ipc::FusionRecordV1>()) {}

void AvionicsMfdGui::reset() {
    activeSession_ = false;
    slot_ = -1;
    name_.clear();
    type_.clear();
    simTime_ = 0.0;
    hasOwnState_ = false;
    ownState_ = sim::VehicleState{};
    ownOptical_.clear();
    ownSmsCg_.reset();
    ownSwaths_.clear();
    activeSeekers_.clear();
    ownRadarTracks_.clear();
    ownPeers_.clear();
    fusionValid_ = false;
    if (ownFusion_) *ownFusion_ = ipc::FusionRecordV1{};
    weaponDiag_.reset();
}

void AvionicsMfdGui::update(const ipc::WorldMirror* mirror,
                            const ipc::AvionicsShowcaseFrameV1* avionics,
                            const ipc::TacticalOverlayFrameV1* tactical,
                            std::shared_ptr<const ipc::WeaponDiagnosticFrameV1> weaponDiag,
                            const sim::VehicleState* ownState,
                            const std::vector<sim::VehicleState>* allStates,
                            const std::vector<unsigned char>* alive,
                            const std::vector<MonitorGui::VehicleMeta>* meta,
                            int slot,
                            const std::string& name,
                            const std::string& type,
                            double simTime) {
    slot_ = slot;
    name_ = name;
    type_ = type;
    simTime_ = simTime;
    hasOwnState_ = (ownState != nullptr);
    if (ownState) ownState_ = *ownState;
    activeSession_ = (slot >= 0 && hasOwnState_);
    weaponDiag_ = std::move(weaponDiag);

    ownOptical_.clear();
    ownSmsCg_.reset();
    ownSwaths_.clear();
    activeSeekers_.clear();
    ownRadarTracks_.clear();
    ownPeers_.clear();
    fusionValid_ = false;

    if (!activeSession_) return;

    if (mirror && mirror->valid() && ownFusion_) {
        fusionValid_ = mirror->fusion(static_cast<std::uint32_t>(slot), *ownFusion_) &&
                       ipc::validFusionRecordV1(*ownFusion_);
    }

    if (avionics) {
        for (const auto& o : avionics->opticalContacts) {
            if (static_cast<int>(o.observerSlot) == slot) ownOptical_.push_back(o);
        }
        for (const auto& s : avionics->smsCg) {
            if (static_cast<int>(s.slot) == slot) {
                ownSmsCg_ = s;
                break;
            }
        }
        for (const auto& sw : avionics->swathDetails) {
            if (static_cast<int>(sw.slot) == slot) ownSwaths_.push_back(sw);
        }
    }

    if (tactical) {
        // Seeker PiP: prefer focused missile seeker, else any active seeker on own side
        const auto ownSide = world::TacticalVolumes::inferSide(name);
        for (const auto& r : tactical->radars) {
            if ((r.flags & ipc::kTactRadarSeeker) == 0u) continue;
            if (static_cast<int>(r.slot) == slot) {
                activeSeekers_.insert(activeSeekers_.begin(), r);
            } else if (meta && r.slot < meta->size()) {
                const auto side = world::TacticalVolumes::inferSide((*meta)[r.slot].name);
                if (ownSide == world::TacticalVolumes::Side::Neutral || side == ownSide) {
                    activeSeekers_.push_back(r);
                }
            }
        }
        // Own radar tracks strictly for slot
        for (const auto& tr : tactical->radarTracks) {
            if (static_cast<int>(tr.slot) == slot) ownRadarTracks_.push_back(tr);
        }
        // Strictly modeled same-side Link 16 / C2 peers ONLY (zero enemy truth!)
        if (allStates && alive && meta) {
            std::vector<unsigned char> seen(allStates->size(), 0u);
            if (static_cast<std::size_t>(slot) < seen.size()) seen[static_cast<std::size_t>(slot)] = 1u;
            for (const auto& lk : tactical->links) {
                const auto kind = static_cast<ipc::TacticalLinkKindV1>(lk.kind);
                if (kind != ipc::TacticalLinkKindV1::Link16Dms && kind != ipc::TacticalLinkKindV1::C2Consent) continue;
                int peer = -1;
                if (static_cast<int>(lk.fromSlot) == slot) peer = static_cast<int>(lk.toSlot);
                else if (static_cast<int>(lk.toSlot) == slot) peer = static_cast<int>(lk.fromSlot);
                if (peer < 0 || static_cast<std::size_t>(peer) >= allStates->size() ||
                    static_cast<std::size_t>(peer) >= alive->size() ||
                    !(*alive)[static_cast<std::size_t>(peer)] || seen[static_cast<std::size_t>(peer)]) continue;
                const auto pSide = static_cast<std::size_t>(peer) < meta->size()
                    ? world::TacticalVolumes::inferSide((*meta)[static_cast<std::size_t>(peer)].name)
                    : world::TacticalVolumes::Side::Neutral;
                if (ownSide != world::TacticalVolumes::Side::Neutral && pSide != ownSide) continue;
                seen[static_cast<std::size_t>(peer)] = 1u;
                PeerSummary ps;
                ps.slot = static_cast<std::uint32_t>(peer);
                ps.name = static_cast<std::size_t>(peer) < meta->size() ? (*meta)[static_cast<std::size_t>(peer)].name
                                                                        : ("v" + std::to_string(peer));
                ecefDeltaToLocalEn(ownState_, (*allStates)[static_cast<std::size_t>(peer)].positionEcef,
                                   ps.relEastM, ps.relNorthM);
                ps.headingRad = (*allStates)[static_cast<std::size_t>(peer)].eulerRad[2];
                ps.isC2 = (kind == ipc::TacticalLinkKindV1::C2Consent);
                ownPeers_.push_back(std::move(ps));
            }
        }
    }
}

void AvionicsMfdGui::drawDismissButton(std::uint32_t panelBit, std::uint32_t activePanels) const {
    if (!controls_) return;
    const float btnW = ImGui::CalcTextSize("隐藏").x + ImGui::GetStyle().FramePadding.x * 2.0f;
    const float availX = ImGui::GetContentRegionAvail().x;
    if (availX > btnW + 8.0f) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + availX - btnW);
    ImGui::PushStyleColor(ImGuiCol_Button, tint(0.14f, 0.19f, 0.27f, 0.70f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.42f, 0.16f, 0.18f, 0.90f));
    if (ImGui::SmallButton("隐藏")) {
        controls_->customPanelMask.store(activePanels & ~panelBit, std::memory_order_relaxed);
        controls_->workspacePreset.store(static_cast<int>(WorkspacePreset::Custom), std::memory_order_relaxed);
    }
    ImGui::PopStyleColor(2);
}

void AvionicsMfdGui::record(vsg::CommandBuffer&) const {
    if (!activeSession_ || !controls_) return;

    const auto preset = static_cast<WorkspacePreset>(
        std::clamp(controls_->workspacePreset.load(std::memory_order_relaxed), 0, kWorkspacePresetCount - 1));
    const std::uint32_t activePanels = panelsForWorkspace(preset, controls_->customPanelMask.load(std::memory_order_relaxed));
    constexpr std::uint32_t kMfdBits = kPanelEoir | kPanelSeekerPip | kPanelSarWx | kPanelHsdSms;
    if ((activePanels & kMfdBits) == 0u) return; // Zero cost when unchecked!

    struct DockSlot {
        std::uint32_t bit = 0u;
        float weight = 1.0f;
    };
    std::vector<DockSlot> docked;
    docked.reserve(4);
    if ((activePanels & kPanelEoir) != 0u)      docked.push_back({kPanelEoir, 1.05f});
    if ((activePanels & kPanelSeekerPip) != 0u) docked.push_back({kPanelSeekerPip, 1.00f});
    if ((activePanels & kPanelSarWx) != 0u)     docked.push_back({kPanelSarWx, 1.00f});
    if ((activePanels & kPanelHsdSms) != 0u)    docked.push_back({kPanelHsdSms, 1.15f});
    if (docked.empty()) return;

    const float k = uiScale();
    const float pScale = std::clamp(controls_->panelScale.load(std::memory_order_relaxed), 0.75f, 1.35f);
    const float dockBaseW = std::clamp(controls_->rightDockWidthPx.load(std::memory_order_relaxed), 280.0f, 520.0f);
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    const float margin = 10.0f * k;
    const float gap = 8.0f * k;
    const float colW = std::min(dockBaseW * k * (0.58f + 0.38f * pScale), display.x * 0.34f);

    const float existingRightL = controls_->rightDockLeftPx.load(std::memory_order_relaxed);
    const float topBarY = controls_->topBarBottomPx.load(std::memory_order_relaxed);
    const float startY = std::max({display.y * 0.095f, topBarY + gap, margin});
    const float availH = std::max(180.0f * k, display.y - margin - startY);

    const std::size_t col1Count = std::min<std::size_t>(docked.size(), 2u);
    const std::size_t col2Count = docked.size() > 2u ? (docked.size() - 2u) : 0u;
    const float anchorRight = (existingRightL > 20.0f && existingRightL < display.x - 10.0f)
        ? (existingRightL - gap)
        : (display.x - margin);
    const float col1X = std::max(margin, anchorRight - colW);
    const float col2X = std::max(margin, col1X - gap - colW);
    controls_->rightDockLeftPx.store(col2Count > 0u ? col2X : col1X, std::memory_order_relaxed);

    auto dispatchColumn = [&](std::size_t beginIdx, std::size_t count, float colX) {
        if (count == 0u) return;
        float totalW = 0.0f;
        for (std::size_t i = 0; i < count; ++i) totalW += docked[beginIdx + i].weight;
        const float usableH = std::max(140.0f * k, availH - gap * static_cast<float>(count - 1u));
        const float maxSingleH = (count == 1u) ? std::min(usableH, 360.0f * k * pScale) : usableH;
        float curY = startY;
        for (std::size_t i = 0; i < count; ++i) {
            const float share = (count == 1u) ? maxSingleH : (usableH * (docked[beginIdx + i].weight / totalW));
            const DockRect r{colX, curY, colW, share, pScale};
            curY += share + gap;
            switch (docked[beginIdx + i].bit) {
            case kPanelEoir:      drawEoirPanel(r, activePanels); break;
            case kPanelSeekerPip: drawSeekerPipPanel(r, activePanels); break;
            case kPanelSarWx:     drawSarWxPanel(r, activePanels); break;
            case kPanelHsdSms:    drawHsdSmsPanel(r, activePanels); break;
            default: break;
            }
        }
    };

    dispatchColumn(0u, col1Count, col1X);
    if (col2Count > 0u) dispatchColumn(col1Count, col2Count, col2X);
}

// ============================================================================
// MFD 1: Live EO/IR / EOTS / IRST Targeting Pod FLIR (WHOT/BHOT + LRF/PASSIVE)
// ============================================================================
void AvionicsMfdGui::drawEoirPanel(const DockRect& rect, std::uint32_t activePanels) const {
    const float k = uiScale() * rect.fontScale;
    ImGui::SetNextWindowPos(ImVec2(rect.x, rect.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(rect.w, rect.h), ImGuiCond_Always);
    const char* podName = (!ownOptical_.empty() && ownOptical_[0].designation[0]) ? ownOptical_[0].designation : "FLIR/EOTS";
    char title[128];
    std::snprintf(title, sizeof title, "EO/IR 热成像吊舱 %s###eoir_mfd", podName);
    if (!beginMandatoryPanel(title, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        ImGui::End();
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    bool blackHot = controls_->eoirBlackHot.load(std::memory_order_relaxed);
    if (ImGui::SmallButton(blackHot ? "BHOT 黑热" : "WHOT 白热")) {
        blackHot = !blackHot;
        controls_->eoirBlackHot.store(blackHot, std::memory_order_relaxed);
    }
    ImGui::SameLine();

    const ipc::AvionicsOpticalContactWireV1* primary = ownOptical_.empty() ? nullptr : &ownOptical_[0];
    const bool lrfActive = primary && (primary->flags & ipc::kAvOptLrfActive) != 0u && primary->lrfRangeM > 1.0f;
    if (primary) {
        if (lrfActive) {
            ImGui::TextColored(tint(0.32f, 0.96f, 0.58f), "LRF %.1f km · Vc %+.0f m/s",
                               static_cast<double>(primary->lrfRangeM) * 1e-3,
                               static_cast<double>(primary->lrfClosureMs));
        } else {
            ImGui::TextColored(cautionText(), "PASSIVE · NO RNG");
        }
    } else {
        ImGui::TextDisabled("被动红外待机 · PASSIVE");
    }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float footerH = 2.6f * ImGui::GetTextLineHeightWithSpacing();
    const float h = std::max(72.0f * k, avail.y - footerH);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 sz(avail.x, h);
    ImGui::InvisibleButton("eoir_flir_view", sz);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);

    // Thermal sky/horizon backdrop (pure luminance scale inverted cleanly in Black-Hot!)
    const ImU32 skyTop = flirGrey(0.11f, blackHot);
    const ImU32 skyBot = flirGrey(0.24f, blackHot);
    const ImU32 gndCol = flirGrey(0.34f, blackHot);
    const float horizonY = std::clamp(p0.y + sz.y * (0.50f + static_cast<float>(ownState_.eulerRad[1]) * 0.85f),
                                      p0.y + 8.0f, p1.y - 8.0f);
    dl->AddRectFilledMultiColor(p0, ImVec2(p1.x, horizonY), skyTop, skyTop, skyBot, skyBot);
    dl->AddRectFilled(ImVec2(p0.x, horizonY), p1, gndCol);

    // Subtle FLIR raster scanlines
    const ImU32 scanCol = blackHot ? colour(255, 255, 255, 14) : colour(0, 0, 0, 26);
    for (float y = p0.y + 3.0f; y < p1.y; y += std::max(3.0f, 3.5f * k)) {
        dl->AddLine(ImVec2(p0.x, y), ImVec2(p1.x, y), scanCol, 1.0f);
    }

    // Center gimbal reticle & FOV corner brackets
    const ImVec2 ctr(p0.x + sz.x * 0.5f, p0.y + sz.y * 0.5f);
    const ImU32 hudCol = blackHot ? colour(18, 30, 22, 235) : colour(182, 248, 206, 235);
    const float gapC = 9.0f * k;
    const float armC = 26.0f * k;
    dl->AddLine(ImVec2(ctr.x - armC, ctr.y), ImVec2(ctr.x - gapC, ctr.y), hudCol, 1.4f * k);
    dl->AddLine(ImVec2(ctr.x + gapC, ctr.y), ImVec2(ctr.x + armC, ctr.y), hudCol, 1.4f * k);
    dl->AddLine(ImVec2(ctr.x, ctr.y - armC), ImVec2(ctr.x, ctr.y - gapC), hudCol, 1.4f * k);
    dl->AddLine(ImVec2(ctr.x, ctr.y + gapC), ImVec2(ctr.x, ctr.y + armC), hudCol, 1.4f * k);

    // Plot genuine native optical contacts scaled by physical T_skin & contrast radiant intensity (W/sr)
    const double fovHalf = (primary && primary->fovHalfRad > 1e-3f) ? static_cast<double>(primary->fovHalfRad) : 0.14;
    const double gimAz = primary ? static_cast<double>(primary->gimbalAzRad) : 0.0;
    const double gimEl = primary ? static_cast<double>(primary->gimbalElRad) : 0.0;

    for (std::size_t i = 0; i < std::min<std::size_t>(ownOptical_.size(), 12u); ++i) {
        const auto& c = ownOptical_[i];
        const double dAz = static_cast<double>(c.contactAzRad) - gimAz;
        const double dEl = static_cast<double>(c.contactElRad) - gimEl;
        const float nx = static_cast<float>(std::clamp(dAz / fovHalf, -0.92, 0.92));
        const float ny = static_cast<float>(std::clamp(-dEl / fovHalf, -0.88, 0.88));
        const ImVec2 pt(ctr.x + nx * sz.x * 0.46f, ctr.y + ny * sz.y * 0.46f);

        const bool isFlare = (c.flags & ipc::kAvOptFlare) != 0u;
        const bool hasPlume = (c.flags & ipc::kAvOptPlume) != 0u;
        const bool tracking = (c.flags & ipc::kAvOptTracking) != 0u;
        const bool warning = (c.flags & ipc::kAvOptWarning) != 0u;

        // Thermal brightness from physical skin temperature + log10(W/sr) contrast intensity
        const float tempNorm = std::clamp((c.skinTempK - 240.0f) / 140.0f, 0.15f, 1.0f);
        const float radNorm = std::clamp(std::log10(std::max(1.0f, c.radiantIntensityWSr)) / 4.2f, 0.15f, 1.0f);
        const float hot = isFlare ? 1.0f : std::clamp(0.45f * tempNorm + 0.55f * radNorm, 0.25f, 1.0f);
        const float baseR = (isFlare ? 6.8f : hasPlume ? 5.6f : 4.2f) * k * (0.75f + 0.55f * radNorm);

        // Multi-ring physical IR bloom
        dl->AddCircleFilled(pt, baseR * 2.4f, flirGrey(hot, blackHot, 48), 20);
        dl->AddCircleFilled(pt, baseR * 1.45f, flirGrey(hot, blackHot, 130), 18);
        dl->AddCircleFilled(pt, baseR * 0.72f, flirGrey(1.0f, blackHot, 250), 14);
        if (hasPlume && !isFlare) {
            dl->AddCircleFilled(ImVec2(pt.x + baseR * 0.8f, pt.y + baseR * 0.45f), baseR * 1.15f,
                                flirGrey(0.95f, blackHot, 165), 14);
        }

        // Tracking gate or flare / MAWS marker
        if (tracking) {
            const float g = baseR * 2.1f + 4.0f * k;
            dl->AddRect(ImVec2(pt.x - g, pt.y - g), ImVec2(pt.x + g, pt.y + g), hudCol, 0.0f, 0, 1.5f * k);
        }
        char tag[32];
        if (isFlare) std::snprintf(tag, sizeof tag, "FLR %.0fW/sr", static_cast<double>(c.radiantIntensityWSr));
        else if (warning) std::snprintf(tag, sizeof tag, "MAWS #%u", static_cast<unsigned>(c.localContactId));
        else std::snprintf(tag, sizeof tag, "IR#%u %.0fK", static_cast<unsigned>(c.localContactId), static_cast<double>(c.skinTempK));
        dl->AddText(ImVec2(std::min(p1.x - 62.0f * k, pt.x + baseR + 4.0f * k), pt.y - ImGui::GetTextLineHeight() * 0.5f),
                    warning ? colour(255, 84, 72, 255) : hudCol, tag);
    }

    // Top-left & bottom-left FLIR symbology
    char bandBuf[48];
    if (primary) {
        std::snprintf(bandBuf, sizeof bandBuf, "%.1f-%.1fum · FOV %.1f° · GIM %+.0f°/%+.0f°",
                      static_cast<double>(primary->bandMinUm), static_cast<double>(primary->bandMaxUm),
                      fovHalf * 2.0 / kDeg, gimAz / kDeg, gimEl / kDeg);
    } else {
        std::snprintf(bandBuf, sizeof bandBuf, "MWIR 3.0-5.0um · FOV 16.0°");
    }
    dl->AddText(ImVec2(p0.x + 6.0f * k, p0.y + 4.0f * k), hudCol, bandBuf);
    dl->AddRect(p0, p1, colour(74, 118, 96, 175), 3.0f * k, 0, 1.2f);

    if (primary) {
        ImGui::TextDisabled("目标 %zu · T_skin %.0f K · %.0f W/sr · SNR %.1f dB",
                            ownOptical_.size(), static_cast<double>(primary->skinTempK),
                            static_cast<double>(primary->radiantIntensityWSr), static_cast<double>(primary->snrDb));
    } else {
        ImGui::TextDisabled("当前视场内无红外热辐射目标（纯本机光学感知）");
    }
    drawDismissButton(kPanelEoir, activePanels);
    ImGui::End();
}

// ============================================================================
// MFD 2: Live Missile Seeker-Head Terminal PiP (Thermal 128x128 / RF R-D / FOV)
// ============================================================================
void AvionicsMfdGui::drawSeekerPipPanel(const DockRect& rect, std::uint32_t activePanels) const {
    const float k = uiScale() * rect.fontScale;
    ImGui::SetNextWindowPos(ImVec2(rect.x, rect.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(rect.w, rect.h), ImGuiCond_Always);
    if (!beginMandatoryPanel("导弹导引头实时画面 PiP###seeker_pip_mfd", ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        ImGui::End();
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    const bool hasThermalDiag = weaponDiag_ &&
                                weaponDiag_->thermal.stamp.status == ipc::WeaponDiagnosticStatusV1::Available &&
                                weaponDiag_->thermal.width > 0 && weaponDiag_->thermal.height > 0;
    const bool hasRfDiag = weaponDiag_ &&
                           weaponDiag_->rf.stamp.status == ipc::WeaponDiagnosticStatusV1::Available &&
                           weaponDiag_->rf.rows > 0 && weaponDiag_->rf.columns > 0;

    if (hasThermalDiag) {
        const auto& t = weaponDiag_->thermal;
        if (ImGui::SmallButton(seekerIronbow_ ? "铁红 IRON" : "白热 WHOT")) seekerIronbow_ = !seekerIronbow_;
        ImGui::SameLine();
        ImGui::TextColored(tint(0.35f, 0.94f, 0.56f), "原生焦平面 %u×%u · FOV ±%.1f°",
                           t.width, t.height, t.horizontalHalfAngleRad / kDeg);

        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float footerH = 2.4f * ImGui::GetTextLineHeightWithSpacing();
        const float side = std::max(72.0f * k, std::min(avail.x, avail.y - footerH));
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("seeker_pip_thermal", ImVec2(avail.x, side));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 sq0(p0.x + (avail.x - side) * 0.5f, p0.y);
        const ImVec2 sq1(sq0.x + side, sq0.y + side);

        // Downsample cleanly to <= 48x48 cells for compact PiP (keeps ImGui vertex count lightweight at 4K 160 FPS!)
        const std::uint32_t strideX = std::max(1u, t.width / 48u);
        const std::uint32_t strideY = std::max(1u, t.height / 48u);
        const std::uint32_t cellsX = std::max(1u, (t.width + strideX - 1u) / strideX);
        const std::uint32_t cellsY = std::max(1u, (t.height + strideY - 1u) / strideY);
        const std::size_t count = static_cast<std::size_t>(t.width) * t.height;
        const auto limits = std::minmax_element(t.measuredElectrons, t.measuredElectrons + count);
        const double low = (t.flags & ipc::WeaponDiagnosticNativeDisplayScaleV1) ? t.displayMinimumElectrons : *limits.first;
        const double high = (t.flags & ipc::WeaponDiagnosticNativeDisplayScaleV1) ? t.displayMaximumElectrons : *limits.second;
        const double span = std::max(1e-6, high - low);
        const float cw = side / static_cast<float>(cellsX);
        const float ch = side / static_cast<float>(cellsY);

        for (std::uint32_t cy = 0; cy < cellsY; ++cy) {
            for (std::uint32_t cx = 0; cx < cellsX; ++cx) {
                double peak = low;
                for (std::uint32_t dy = 0; dy < strideY && cy * strideY + dy < t.height; ++dy) {
                    for (std::uint32_t dx = 0; dx < strideX && cx * strideX + dx < t.width; ++dx) {
                        const auto idx = static_cast<std::size_t>(cy * strideY + dy) * t.width + (cx * strideX + dx);
                        peak = std::max(peak, static_cast<double>(t.measuredElectrons[idx]));
                    }
                }
                const float v = static_cast<float>(std::clamp((peak - low) / span, 0.0, 1.0));
                const float x = sq0.x + static_cast<float>(cx) * cw;
                const float y = sq0.y + static_cast<float>(cy) * ch;
                dl->AddRectFilled(ImVec2(x, y), ImVec2(x + cw + 0.5f, y + ch + 0.5f),
                                  seekerIronbow_ ? ironbowHeat(v) : flirGrey(v, false));
            }
        }
        if ((t.flags & ipc::WeaponDiagnosticCentroidV1) != 0u) {
            const float x = sq0.x + static_cast<float>((t.centroidColumn + 0.5) / static_cast<double>(t.width)) * side;
            const float y = sq0.y + static_cast<float>((t.centroidRow + 0.5) / static_cast<double>(t.height)) * side;
            const float g = 8.0f * k;
            dl->AddRect(ImVec2(x - g, y - g), ImVec2(x + g, y + g), colour(52, 255, 212, 255), 0.0f, 0, 1.8f * k);
            dl->AddLine(ImVec2(x - g * 1.5f, y), ImVec2(x + g * 1.5f, y), colour(52, 255, 212, 220), 1.2f * k);
            dl->AddLine(ImVec2(x, y - g * 1.5f), ImVec2(x, y + g * 1.5f), colour(52, 255, 212, 220), 1.2f * k);
        }
        dl->AddRect(sq0, sq1, colour(92, 168, 146, 220), 3.0f * k, 0, 1.4f);
        ImGui::TextDisabled("质心 SNR %.1f · 选中团块 #%u", t.centroidSnrAmplitude, static_cast<unsigned>(t.selectedBlob));
    } else if (hasRfDiag) {
        const auto& rf = weaponDiag_->rf;
        ImGui::TextColored(tint(0.35f, 0.94f, 0.56f), "RF 导引头 %.2f GHz · 峰值 %u",
                           rf.frequencyHz * 1e-9, static_cast<unsigned>(rf.peakCount));
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float h = std::max(72.0f * k, avail.y - 2.4f * ImGui::GetTextLineHeightWithSpacing());
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, h);
        ImGui::InvisibleButton("seeker_pip_rf", sz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
        dl->AddRectFilled(p0, p1, colour(0, 0, 0, 255));
        const std::uint32_t sR = std::max(1u, rf.rows / 32u);
        const std::uint32_t sC = std::max(1u, rf.columns / 32u);
        const std::uint32_t cR = std::max(1u, (rf.rows + sR - 1u) / sR);
        const std::uint32_t cC = std::max(1u, (rf.columns + sC - 1u) / sC);
        const float cw = sz.x / static_cast<float>(cC);
        const float ch = sz.y / static_cast<float>(cR);
        for (std::uint32_t r = 0; r < cR; ++r) {
            for (std::uint32_t c = 0; c < cC; ++c) {
                const auto srcR = std::min(rf.rows - 1u, r * sR);
                const auto srcC = std::min(rf.columns - 1u, c * sC);
                const double pwr = rf.powerNoiseRelative[static_cast<std::size_t>(srcR) * rf.columns + srcC];
                const float lvl = static_cast<float>(std::clamp(10.0 * std::log10(std::max(pwr, 1e-30)) / 40.0, 0.0, 1.0));
                if (lvl < 0.08f) continue;
                const float x = p0.x + static_cast<float>(c) * cw;
                const float y = p1.y - static_cast<float>(r + 1u) * ch;
                dl->AddRectFilled(ImVec2(x, y), ImVec2(x + cw, y + ch), ironbowHeat(lvl));
            }
        }
        dl->AddRect(p0, p1, colour(74, 118, 128, 200), 3.0f * k);
        ImGui::TextDisabled("PRF %.1f kHz · CFAR 截获 %u", rf.prfHz * 1e-3, static_cast<unsigned>(rf.peakCount));
    } else if (!activeSeekers_.empty()) {
        // Native seeker FOV & boresight lock display directly from TacticalRadarVolumeWireV1 (kTactRadarSeeker)
        const auto& sk = activeSeekers_[0];
        const bool isIr = (sk.mode == 3u || sk.mode == 4u);
        const bool stt = (sk.flags & ipc::kTactRadarSttLock) != 0u;
        const bool hasTgt = (sk.flags & ipc::kTactRadarHasTarget) != 0u;
        ImGui::TextColored(isIr ? tint(1.0f, 0.72f, 0.28f) : tint(0.36f, 0.94f, 0.62f),
                           "%s 导引头 · %s",
                           sk.mode == 1u ? "ARH 主动雷达" : sk.mode == 2u ? "SARH 半主动" : sk.mode == 4u ? "IIR 红外成像" : "IR 红外",
                           stt ? "末段锁定" : "中段/搜索");

        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float h = std::max(72.0f * k, avail.y - 2.4f * ImGui::GetTextLineHeightWithSpacing());
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, h);
        ImGui::InvisibleButton("seeker_pip_fov", sz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
        const ImVec2 ctr(p0.x + sz.x * 0.5f, p0.y + sz.y * 0.5f);
        const float rad = std::min(sz.x, sz.y) * 0.43f;
        dl->AddRectFilled(p0, p1, isIr ? colour(14, 11, 8, 252) : colour(5, 14, 18, 252), 4.0f * k);
        const ImU32 ringCol = isIr ? colour(255, 178, 66, 200) : colour(72, 232, 166, 200);
        dl->AddCircle(ctr, rad, ringCol, 48, 1.4f * k);
        dl->AddCircle(ctr, rad * 0.42f, (ringCol & 0x00FFFFFFu) | 0x70000000u, 32, 1.0f);
        dl->AddLine(ImVec2(ctr.x - rad, ctr.y), ImVec2(ctr.x + rad, ctr.y), (ringCol & 0x00FFFFFFu) | 0x55000000u);
        dl->AddLine(ImVec2(ctr.x, ctr.y - rad), ImVec2(ctr.x, ctr.y + rad), (ringCol & 0x00FFFFFFu) | 0x55000000u);

        const float maxGim = std::max(0.2f, sk.azimuthHalfWidthRad);
        const float gx = ctr.x + std::clamp(sk.beamAzimuthRad / maxGim, -0.88f, 0.88f) * rad;
        const float gy = ctr.y - std::clamp(sk.beamElevationRad / maxGim, -0.88f, 0.88f) * rad;
        const float box = 8.0f * k;
        dl->AddRect(ImVec2(gx - box, gy - box), ImVec2(gx + box, gy + box),
                    stt ? colour(255, 84, 72, 255) : ringCol, 0.0f, 0, 1.8f * k);
        if (hasTgt) {
            dl->AddCircleFilled(ImVec2(gx, gy), 3.6f * k, stt ? colour(255, 226, 92, 255) : ringCol);
        }
        dl->AddRect(p0, p1, colour(72, 112, 126, 170), 4.0f * k);
        if (sk.targetRangeM > 1.0f) {
            ImGui::TextDisabled("框架角 %+.1f°/%+.1f° · 斜距 %.1f km",
                                static_cast<double>(sk.beamAzimuthRad) / kDeg,
                                static_cast<double>(sk.beamElevationRad) / kDeg,
                                static_cast<double>(sk.targetRangeM) * 1e-3);
        } else {
            ImGui::TextDisabled("框架角 %+.1f°/%+.1f° · 被动测角无斜距",
                                static_cast<double>(sk.beamAzimuthRad) / kDeg,
                                static_cast<double>(sk.beamElevationRad) / kDeg);
        }
    } else {
        ImGui::TextDisabled("当前无在飞导弹导引头回传");
        ImGui::TextWrapped("发射空空/空地导弹或接入 .wdiag 诊断流后，本窗口将实时呈现 128×128 导引头热成像焦平面或 RF 距离-多普勒门。");
    }
    drawDismissButton(kPanelSeekerPip, activePanels);
    ImGui::End();
}

// ============================================================================
// MFD 3: SAR Spotlight, Weather dBZ Sweep & Terrain Clearance Elevation Profile
// ============================================================================
void AvionicsMfdGui::drawSarWxPanel(const DockRect& rect, std::uint32_t activePanels) const {
    const float k = uiScale() * rect.fontScale;
    ImGui::SetNextWindowPos(ImVec2(rect.x, rect.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(rect.w, rect.h), ImGuiCond_Always);
    if (!beginMandatoryPanel("SAR / 气象 / 地形雷达 MFD###sar_wx_mfd", ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        ImGui::End();
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    const ipc::AvionicsSwathDetailWireV1* sar = nullptr;
    const ipc::AvionicsSwathDetailWireV1* wx = nullptr;
    const ipc::AvionicsSwathDetailWireV1* terr = nullptr;
    for (const auto& sw : ownSwaths_) {
        const auto kind = static_cast<ipc::AvionicsSwathKindV1>(sw.kind);
        if (kind == ipc::AvionicsSwathKindV1::SarSpotlight && !sar) sar = &sw;
        else if (kind == ipc::AvionicsSwathKindV1::WeatherSweep && !wx) wx = &sw;
        else if (kind == ipc::AvionicsSwathKindV1::TerrainProfile && !terr) terr = &sw;
    }

    const ipc::AvionicsSwathDetailWireV1* primary = sar ? sar : (wx ? wx : terr);
    if (!primary) {
        ImGui::TextDisabled("当前载具未开启 SAR / 气象 / 地形测绘雷达");
        ImGui::TextWrapped("切换至装备 ASARS-2 / AN/APN-241 / AN/APQ-166 的载具后自动呈现聚束成像、dBZ 气象扇扫与离地高程剖面。");
        drawDismissButton(kPanelSarWx, activePanels);
        ImGui::End();
        return;
    }

    const auto kind = static_cast<ipc::AvionicsSwathKindV1>(primary->kind);
    if (kind == ipc::AvionicsSwathKindV1::SarSpotlight) {
        const bool jam = (primary->flags & ipc::kAvSwathJammed) != 0u;
        ImGui::TextColored(tint(0.38f, 0.88f, 1.0f), "SAR 聚束 %s · 分辨率 %.1f m",
                           primary->designation[0] ? primary->designation : "ASARS-2",
                           static_cast<double>(primary->resolutionM));
        if (jam) {
            ImGui::SameLine();
            ImGui::TextColored(warningText(), "受干扰 +%.1f dB", static_cast<double>(primary->jamDegradationDb));
        }
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float h = std::max(70.0f * k, avail.y - 2.4f * ImGui::GetTextLineHeightWithSpacing());
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, h);
        ImGui::InvisibleButton("sar_spotlight_canvas", sz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
        dl->AddRectFilled(p0, p1, colour(8, 12, 16, 252));
        const float cw = sz.x / 16.0f;
        const float ch = sz.y / 8.0f;
        for (int r = 0; r < 8; ++r) {
            for (int c = 0; c < 16; ++c) {
                const int v = primary->grid[static_cast<std::size_t>(r) * 16u + static_cast<std::size_t>(c)];
                const float x = p0.x + static_cast<float>(c) * cw;
                const float y = p1.y - static_cast<float>(r + 1) * ch;
                dl->AddRectFilled(ImVec2(x, y), ImVec2(x + cw, y + ch),
                                  colour(v, static_cast<int>(static_cast<float>(v) * 0.98f),
                                         static_cast<int>(static_cast<float>(v) * 0.92f), 255));
            }
        }
        dl->AddRect(p0, p1, colour(82, 166, 198, 200), 2.0f * k);
        ImGui::TextDisabled("NESZ %.1f dB · 积分 %.2f s · 距离 %.0f-%.0f km",
                            static_cast<double>(primary->neszDb), static_cast<double>(primary->integrationTimeS),
                            static_cast<double>(primary->rangeMinM) * 1e-3, static_cast<double>(primary->rangeMaxM) * 1e-3);
    } else if (kind == ipc::AvionicsSwathKindV1::WeatherSweep) {
        ImGui::TextColored(tint(0.36f, 0.94f, 0.56f), "气象雷达 %s · 峰值 %.0f dBZ",
                           primary->designation[0] ? primary->designation : "AN/APN-241",
                           static_cast<double>(primary->peakDbz));
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float h = std::max(70.0f * k, avail.y - 2.4f * ImGui::GetTextLineHeightWithSpacing());
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, h);
        ImGui::InvisibleButton("wx_sweep_canvas", sz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
        dl->AddRectFilled(p0, p1, colour(4, 11, 16, 252), 3.0f * k);
        const ImVec2 apex(p0.x + sz.x * 0.5f, p1.y - 6.0f * k);
        const float maxR = std::min(sz.x * 0.48f, sz.y - 12.0f * k);
        const double azHalf = std::clamp(static_cast<double>(primary->azHalfRad), 0.35, 1.15);
        for (int r = 0; r < 8; ++r) {
            const float r0 = maxR * (static_cast<float>(r) / 8.0f);
            const float r1 = maxR * (static_cast<float>(r + 1) / 8.0f);
            for (int c = 0; c < 16; ++c) {
                const float dbz = static_cast<float>(primary->grid[static_cast<std::size_t>(r) * 16u + static_cast<std::size_t>(c)]) * 0.30f;
                const ImU32 col = weatherDbzColor(dbz);
                if ((col >> 24) == 0u) continue;
                const double a0 = -azHalf + (2.0 * azHalf) * (static_cast<double>(c) / 16.0);
                const double a1 = -azHalf + (2.0 * azHalf) * (static_cast<double>(c + 1) / 16.0);
                const ImVec2 q[4] = {
                    {apex.x + r0 * static_cast<float>(std::sin(a0)), apex.y - r0 * static_cast<float>(std::cos(a0))},
                    {apex.x + r1 * static_cast<float>(std::sin(a0)), apex.y - r1 * static_cast<float>(std::cos(a0))},
                    {apex.x + r1 * static_cast<float>(std::sin(a1)), apex.y - r1 * static_cast<float>(std::cos(a1))},
                    {apex.x + r0 * static_cast<float>(std::sin(a1)), apex.y - r0 * static_cast<float>(std::cos(a1))},
                };
                dl->AddConvexPolyFilled(q, 4, col);
            }
        }
        // Range arcs
        for (int ring = 1; ring <= 4; ++ring) {
            const float rr = maxR * (static_cast<float>(ring) / 4.0f);
            dl->PathArcTo(apex, rr, static_cast<float>(-kPi * 0.5 - azHalf), static_cast<float>(-kPi * 0.5 + azHalf), 24);
            dl->PathStroke(colour(64, 114, 134, 145), 0, 1.0f);
        }
        dl->AddRect(p0, p1, colour(64, 114, 134, 165), 3.0f * k);
        ImGui::TextDisabled("绿<30 · 黄30-40 · 红40-50 · 紫>50 dBZ · 量程 %.0f km",
                            static_cast<double>(primary->rangeMaxM) * 1e-3);
    } else {
        // Terrain Clearance Profile (AN/APQ-166)
        ImGui::TextColored(tint(0.95f, 0.78f, 0.34f), "地形净空剖面 %s",
                           primary->designation[0] ? primary->designation : "AN/APQ-166");
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float h = std::max(70.0f * k, avail.y - 2.4f * ImGui::GetTextLineHeightWithSpacing());
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, h);
        ImGui::InvisibleButton("terrain_profile_canvas", sz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
        dl->AddRectFilled(p0, p1, colour(7, 13, 18, 252), 3.0f * k);
        const float bw = sz.x / static_cast<float>(ipc::kAvionicsTerrainBinsV1);
        float minClr = 1e9f;
        for (std::uint32_t i = 0; i < ipc::kAvionicsTerrainBinsV1; ++i) {
            const float clrM = primary->terrainProfileM[i];
            minClr = std::min(minClr, clrM);
            // Higher bar means closer terrain (lower clearance)
            const float danger01 = std::clamp(1.0f - clrM / 3000.0f, 0.05f, 0.95f);
            const float x0 = p0.x + static_cast<float>(i) * bw + 1.0f;
            const float x1 = p0.x + static_cast<float>(i + 1u) * bw - 1.0f;
            const float yTop = p1.y - danger01 * sz.y;
            const ImU32 col = clrM < 300.0f ? colour(238, 66, 60, 220)
                            : clrM < 900.0f ? colour(242, 192, 48, 210)
                                            : colour(66, 198, 126, 200);
            dl->AddRectFilled(ImVec2(x0, yTop), ImVec2(x1, p1.y), col);
        }
        dl->AddRect(p0, p1, colour(76, 120, 140, 175), 3.0f * k);
        ImGui::TextDisabled("前向最低净空 %.0f m AGL · 探测距离 %.0f km",
                            static_cast<double>(minClr < 1e8f ? minClr : 0.0f),
                            static_cast<double>(primary->rangeMaxM) * 1e-3);
    }

    drawDismissButton(kPanelSarWx, activePanels);
    ImGui::End();
}

// ============================================================================
// MFD 4: HSD (Link 16 / Fused Tracks / Playtime / C2) + SMS / Gun / Live CG (B-33)
// ============================================================================
void AvionicsMfdGui::drawHsdSmsPanel(const DockRect& rect, std::uint32_t activePanels) const {
    const float k = uiScale() * rect.fontScale;
    ImGui::SetNextWindowPos(ImVec2(rect.x, rect.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(rect.w, rect.h), ImGuiCond_Always);
    if (!beginMandatoryPanel("HSD 态势与 SMS 弹药/质心###hsd_sms_mfd", ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        ImGui::End();
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    // Pending C2 ROLE_QB consent alert banner (strictly own C2 queue)
    if (ownSmsCg_ && (ownSmsCg_->flags & ipc::kAvSmsC2Pending) != 0u && ownSmsCg_->c2PendingCount > 0u) {
        ImGui::PushStyleColor(ImGuiCol_Text, tint(1.0f, 0.88f, 0.34f));
        ImGui::TextWrapped("C2 待授权 (%u): %s", static_cast<unsigned>(ownSmsCg_->c2PendingCount),
                           ownSmsCg_->c2Banner[0] ? ownSmsCg_->c2Banner : "ROLE_QB 武器释放许可请求");
        ImGui::PopStyleColor();
    }

    // Top section: HSD Horizontal Situation Display (own-centered, Link 16 peers, fused tracks + covariance rings, playtime ring)
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float smsReserve = 128.0f * k;
    const float hsdH = std::max(80.0f * k, avail.y - smsReserve);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 sz(avail.x, hsdH);
    ImGui::InvisibleButton("hsd_scope", sz);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
    dl->AddRectFilled(p0, p1, colour(5, 13, 21, 250), 4.0f * k);
    dl->AddRect(p0, p1, colour(56, 108, 146, 175), 4.0f * k);

    const ImVec2 ctr(p0.x + sz.x * 0.5f, p0.y + sz.y * 0.54f);
    const float radius = std::min(sz.x * 0.44f, sz.y * 0.43f);
    constexpr double kHsdScaleM = 80000.0; // 80 km display radius
    const double hdg = ownState_.eulerRad[2];
    const double ch = std::cos(hdg), sh = std::sin(hdg);

    // Compass rings
    dl->AddCircle(ctr, radius, colour(42, 92, 126, 165), 48, 1.1f);
    dl->AddCircle(ctr, radius * 0.5f, colour(34, 72, 102, 125), 40, 1.0f);

    // Fuel playtime range ring (if fuel flow > 0)
    if (ownSmsCg_ && ownSmsCg_->playtimeMinutes > 0.1f && ownState_.airspeedTrueMs > 30.0) {
        const double maxRangeM = static_cast<double>(ownSmsCg_->playtimeMinutes) * 60.0 * ownState_.airspeedTrueMs;
        const float frac = static_cast<float>(std::clamp(maxRangeM / kHsdScaleM, 0.15, 0.98));
        dl->AddCircle(ctr, radius * frac, colour(74, 216, 168, 130), 48, 1.2f * k);
    }

    auto projectRel = [&](double relE, double relN) -> ImVec2 {
        // Heading-up rotation: forward = (sin hdg, cos hdg), right = (cos hdg, -sin hdg)
        const double fwd = relE * sh + relN * ch;
        const double rgt = relE * ch - relN * sh;
        const float px = ctr.x + static_cast<float>(std::clamp(rgt / kHsdScaleM, -1.0, 1.0)) * radius;
        const float py = ctr.y - static_cast<float>(std::clamp(fwd / kHsdScaleM, -1.0, 1.0)) * radius;
        return ImVec2(px, py);
    };

    // Own-ship center marker (heading-up white/cyan chevron)
    const float ow = 5.5f * k;
    const ImVec2 ownTri[3] = {{ctr.x, ctr.y - ow * 1.4f}, {ctr.x - ow, ctr.y + ow}, {ctr.x + ow, ctr.y + ow}};
    dl->AddPolyline(ownTri, 3, colour(224, 248, 255, 255), ImDrawFlags_Closed, 1.6f * k);

    // Modeled same-side Link 16 / C2 peers (cyan circles)
    for (const auto& peer : ownPeers_) {
        const ImVec2 pt = projectRel(peer.relEastM, peer.relNorthM);
        dl->AddCircle(pt, 4.2f * k, peer.isC2 ? colour(255, 210, 74, 245) : colour(66, 218, 255, 245), 14, 1.5f * k);
        dl->AddLine(ctr, pt, colour(56, 198, 240, 68), 1.0f);
    }

    // Own multi-sensor fused tracks + covariance uncertainty rings (strictly Agent-legal!)
    if (fusionValid_ && ownFusion_) {
        for (std::uint32_t i = 0; i < ownFusion_->count; ++i) {
            const auto& fe = ownFusion_->entities[i];
            if (fe.state >= 2u) continue;
            double eM = 0.0, nM = 0.0;
            ecefDeltaToLocalEn(ownState_, fe.stateEcef, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const double varPos = std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[7] + fe.covarianceEcef[14]);
            const float uncPx = std::clamp(static_cast<float>(std::sqrt(varPos) / kHsdScaleM) * radius, 4.5f * k, 24.0f * k);
            const ImU32 col = (fe.identityKnown == 1u && fe.standardIdentity == 2u) ? colour(74, 224, 168, 240)
                            : (fe.identityKnown == 1u && fe.standardIdentity == 3u) ? colour(255, 92, 82, 245)
                                                                                    : colour(255, 206, 72, 240);
            dl->AddCircle(pt, uncPx, (col & 0x00FFFFFFu) | 0x88000000u, 20, 1.1f * k);
            const float d = 4.2f * k;
            const ImVec2 dia[4] = {{pt.x, pt.y - d}, {pt.x + d, pt.y}, {pt.x, pt.y + d}, {pt.x - d, pt.y}};
            dl->AddPolyline(dia, 4, col, ImDrawFlags_Closed, 1.5f * k);
        }
    } else {
        // Replay parity: strictly own radar tracks
        for (const auto& tr : ownRadarTracks_) {
            double eM = 0.0, nM = 0.0;
            ecefDeltaToLocalEn(ownState_, tr.positionEcef, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const ImU32 col = (tr.flags & ipc::kTactTrackDesignated) ? colour(255, 208, 66, 250) : colour(112, 224, 255, 230);
            dl->AddRect(ImVec2(pt.x - 3.8f * k, pt.y - 3.8f * k), ImVec2(pt.x + 3.8f * k, pt.y + 3.8f * k), col, 0.0f, 0, 1.4f * k);
        }
    }

    char hsdLbl[48];
    std::snprintf(hsdLbl, sizeof hsdLbl, "HSD 80km · HDG %03.0f° · 友链 %zu",
                  std::fmod(hdg / kDeg + 360.0, 360.0), ownPeers_.size());
    dl->AddText(ImVec2(p0.x + 6.0f * k, p0.y + 4.0f * k), colour(168, 212, 238, 235), hsdLbl);

    // Bottom section: SMS Stores / Gun Magazine / Fuel Playtime / Live CG Balance (B-33)
    ImGui::Separator();
    if (ownSmsCg_) {
        const auto& s = *ownSmsCg_;
        ImGui::Text("挂载 AAM:%u  AGM:%u  BOMB:%u  副油箱:%u%s",
                    static_cast<unsigned>(s.aamReadyCount), static_cast<unsigned>(s.agmReadyCount),
                    static_cast<unsigned>(s.bombReadyCount), static_cast<unsigned>(s.tankCount),
                    s.bayOpenMask != 0u ? "  [弹舱开]" : "");
        if ((s.flags & ipc::kAvSmsHasGun) != 0u && s.gunRoundsCapacity > 0u) {
            const float frac = std::clamp(static_cast<float>(s.gunRoundsRemaining) / static_cast<float>(s.gunRoundsCapacity), 0.0f, 1.0f);
            char gunBuf[48];
            std::snprintf(gunBuf, sizeof gunBuf, "机炮 %u / %u 发",
                          static_cast<unsigned>(s.gunRoundsRemaining), static_cast<unsigned>(s.gunRoundsCapacity));
            ImGui::ProgressBar(frac, ImVec2(-1.0f, 14.0f * k), gunBuf);
        }
        ImGui::TextDisabled("总重 %.0f kg · 油量 %.0f kg · 留空 %.0f min",
                            static_cast<double>(s.massKg), static_cast<double>(s.fuelKg),
                            static_cast<double>(s.playtimeMinutes));
        if ((s.flags & ipc::kAvSmsHasCg) != 0u) {
            const float dx = s.cgBodyM[0] - s.emptyCgBodyM[0];
            const float barW = ImGui::GetContentRegionAvail().x;
            const float barH = 12.0f * k;
            const ImVec2 c0 = ImGui::GetCursorScreenPos();
            ImGui::InvisibleButton("cg_gauge", ImVec2(barW, barH));
            ImDrawList* cdl = ImGui::GetWindowDrawList();
            cdl->AddRectFilled(c0, ImVec2(c0.x + barW, c0.y + barH), colour(18, 28, 40, 230), 3.0f * k);
            const float midX = c0.x + barW * 0.5f;
            cdl->AddLine(ImVec2(midX, c0.y), ImVec2(midX, c0.y + barH), colour(116, 146, 174, 180), 1.0f);
            const float cgNorm = std::clamp(dx / 0.80f, -0.92f, 0.92f);
            const float cgX = midX + cgNorm * (barW * 0.46f);
            cdl->AddRectFilled(ImVec2(cgX - 3.5f * k, c0.y + 1.0f), ImVec2(cgX + 3.5f * k, c0.y + barH - 1.0f),
                               colour(76, 232, 162, 255), 2.0f * k);
            cdl->AddRect(c0, ImVec2(c0.x + barW, c0.y + barH), colour(76, 110, 142, 150), 3.0f * k);
            ImGui::TextDisabled("质心 CG X:%+.2fm Y:%+.2fm (较空机 %+.2fm)",
                                static_cast<double>(s.cgBodyM[0]), static_cast<double>(s.cgBodyM[1]),
                                static_cast<double>(dx));
        }
    } else {
        ImGui::TextDisabled("燃油 %.0f kg · 等待原生 SMS/质心流", ownState_.fuelKg);
    }

    drawDismissButton(kPanelHsdSms, activePanels);
    ImGui::End();
}

} // namespace fsim::ui
