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

double bodyDirAzimuthRad(const sim::VehicleState& own, const double dirEcef[3]) noexcept {
    const double* R = own.rotationBodyToEcef;
    const double fwd = R[0] * dirEcef[0] + R[3] * dirEcef[1] + R[6] * dirEcef[2];
    const double right = R[1] * dirEcef[0] + R[4] * dirEcef[1] + R[7] * dirEcef[2];
    return std::atan2(right, fwd);
}

double bodyRayAzimuthRad(const sim::VehicleState& own, const float dirEcef[3]) noexcept {
    const double d[3] = {static_cast<double>(dirEcef[0]), static_cast<double>(dirEcef[1]), static_cast<double>(dirEcef[2])};
    return bodyDirAzimuthRad(own, d);
}

} // namespace

AvionicsMfdGui::AvionicsMfdGui(std::shared_ptr<ViewerControls> controls)
    : controls_(std::move(controls)),
      ownFusion_(std::make_unique<ipc::FusionRecordV1>()),
      ownMission_(std::make_unique<ipc::MissionRecord>()) {}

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
    ownRadars_.clear();
    ownRadarTracks_.clear();
    ownEsmRays_.clear();
    ownWeapons_.clear();
    ownLinks_.clear();
    ownPeers_.clear();
    fusionValid_ = false;
    missionValid_ = false;
    if (ownFusion_) *ownFusion_ = ipc::FusionRecordV1{};
    if (ownMission_) ownMission_ = std::make_unique<ipc::MissionRecord>();
}

void AvionicsMfdGui::update(const ipc::WorldMirror* mirror,
                            const ipc::AvionicsShowcaseFrameV1* avionics,
                            const ipc::TacticalOverlayFrameV1* tactical,
                            std::shared_ptr<const ipc::WeaponDiagnosticFrameV1> /*weaponDiag*/,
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

    ownOptical_.clear();
    ownSmsCg_.reset();
    ownRadars_.clear();
    ownRadarTracks_.clear();
    ownEsmRays_.clear();
    ownWeapons_.clear();
    ownLinks_.clear();
    ownPeers_.clear();
    fusionValid_ = false;
    missionValid_ = false;

    if (!activeSession_) return;

    if (mirror && mirror->valid()) {
        if (ownFusion_) {
            fusionValid_ = mirror->fusion(static_cast<std::uint32_t>(slot), *ownFusion_) &&
                           ipc::validFusionRecordV1(*ownFusion_);
        }
        if (ownMission_) {
            missionValid_ = mirror->mission(static_cast<std::uint32_t>(slot), *ownMission_, ~0ull);
        }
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
    }

    if (tactical) {
        const auto ownSide = world::TacticalVolumes::inferSide(name);
        for (const auto& r : tactical->radars) {
            if (static_cast<int>(r.slot) == slot) ownRadars_.push_back(r);
        }
        for (const auto& tr : tactical->radarTracks) {
            if (static_cast<int>(tr.slot) == slot) ownRadarTracks_.push_back(tr);
        }
        for (const auto& e : tactical->esmRays) {
            if (static_cast<int>(e.observerSlot) == slot) ownEsmRays_.push_back(e);
        }
        for (const auto& w : tactical->weapons) {
            if (static_cast<int>(w.slot) == slot) ownWeapons_.push_back(w);
        }
        for (const auto& l : tactical->links) {
            const auto kind = static_cast<ipc::TacticalLinkKindV1>(l.kind);
            const bool match = (static_cast<int>(l.fromSlot) == slot) ||
                               ((kind == ipc::TacticalLinkKindV1::Link16Dms || kind == ipc::TacticalLinkKindV1::C2Consent) &&
                                static_cast<int>(l.toSlot) == slot);
            if (match) ownLinks_.push_back(l);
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
        controls_->customPanelMask.store(normalizePanelMask(activePanels & ~panelBit), std::memory_order_relaxed);
        controls_->workspacePreset.store(static_cast<int>(WorkspacePreset::Custom), std::memory_order_relaxed);
    }
    ImGui::PopStyleColor(2);
}

void AvionicsMfdGui::record(vsg::CommandBuffer&) const {
    if (!controls_) return;

    const bool plan2 = controls_->plan2DockMode.load(std::memory_order_relaxed);
    if (plan2) {
        // Hosted directly inside ScenarioHubGui's modular customizable Right Dock.
        return;
    }

    if (!activeSession_) return;

    const auto preset = static_cast<WorkspacePreset>(
        std::clamp(controls_->workspacePreset.load(std::memory_order_relaxed), 0, kWorkspacePresetCount - 1));
    const std::uint32_t activePanels = panelsForWorkspace(preset, controls_->customPanelMask.load(std::memory_order_relaxed));
    if ((activePanels & kPanelHsdSms) == 0u) return; // Zero cost when unchecked!

    const float k = uiScale();
    const float pScale = std::clamp(controls_->panelScale.load(std::memory_order_relaxed), 0.75f, 1.35f);
    const float dockBaseW = std::clamp(controls_->rightDockWidthPx.load(std::memory_order_relaxed), 280.0f, 520.0f);
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    const float margin = 10.0f * k;
    const float gap = 8.0f * k;
    const float colW = std::min(dockBaseW * k * (0.62f + 0.38f * pScale), display.x * 0.36f);

    const float existingRightL = controls_->rightDockLeftPx.load(std::memory_order_relaxed);
    const float topBarY = controls_->topBarBottomPx.load(std::memory_order_relaxed);
    const float startY = std::max({display.y * 0.095f, topBarY + gap, margin});
    const float availH = std::max(240.0f * k, display.y - margin - startY);
    const float panelH = std::min(availH, 540.0f * k * pScale);

    const float anchorRight = (existingRightL > 20.0f && existingRightL < display.x - 10.0f)
        ? (existingRightL - gap)
        : (display.x - margin);
    const float colX = std::max(margin, anchorRight - colW);
    controls_->rightDockLeftPx.store(colX, std::memory_order_relaxed);

    drawHsdSmsPanel(DockRect{colX, startY, colW, panelH, pScale}, activePanels);
}

// ============================================================================
// Unified Tactical MFD: HSD (Link 16 / Fused / Passive IRST & RWR Bearings / PNT)
//                     + 5-D Fire-Control DLZ / LCOS / CCIP
//                     + SMS Stores / Gun Magazine / Fuel / Live CG Balance
// ============================================================================
void AvionicsMfdGui::drawHsdSmsPanel(const DockRect& rect, std::uint32_t activePanels) const {
    const float k = uiScale() * rect.fontScale;
    ImGui::SetNextWindowPos(ImVec2(rect.x, rect.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(rect.w, rect.h), ImGuiCond_Always);
    if (rect.dockedBorderless) {
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f * k, 8.0f * k));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, palette::p2DockV4());
        ImGui::PushStyleColor(ImGuiCol_Border, tint(35.0f / 255.0f, 45.0f / 255.0f, 64.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Separator, tint(35.0f / 255.0f, 45.0f / 255.0f, 64.0f / 255.0f, 1.0f));
    }
    const ImGuiWindowFlags winFlags = rect.dockedBorderless
        ? (ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
           ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings)
        : (ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove);
    if (!beginMandatoryPanel("HSD 战术态势与火控挂载###hsd_sms_mfd", winFlags)) {
        ImGui::End();
        if (rect.dockedBorderless) {
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
        }
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    if (rect.dockedBorderless && !activeSession_) {
        const ImVec2 av = ImGui::GetContentRegionAvail();
        const char* msg = "当前无聚焦载具";
        const ImVec2 tsz = ImGui::CalcTextSize(msg);
        ImGui::SetCursorPos(ImVec2(std::max(8.0f, (av.x - tsz.x) * 0.5f), std::max(12.0f, (av.y - tsz.y) * 0.45f)));
        ImGui::TextDisabled("%s", msg);
        ImGui::End();
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(3);
        return;
    }

    // 1. Header strip: Range scale selector + Link 16 / C2 / IFF / PNT GNSS readout
    static constexpr double kScalesM[3] = {40000.0, 80000.0, 160000.0};
    static constexpr const char* kScaleLabels[3] = {"40 km", "80 km", "160 km"};
    hsdRangeIdx_ = std::clamp(hsdRangeIdx_, 0, 2);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5.0f * k);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7.0f * k, 2.5f * k));
    ImGui::PushStyleColor(ImGuiCol_Button, tint(23.0f / 255.0f, 30.0f / 255.0f, 43.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(32.0f / 255.0f, 42.0f / 255.0f, 60.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, tint(20.0f / 255.0f, 42.0f / 255.0f, 66.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(38.0f / 255.0f, 50.0f / 255.0f, 71.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Text, tint(226.0f / 255.0f, 232.0f / 255.0f, 240.0f / 255.0f, 1.0f));
    if (ImGui::SmallButton(kScaleLabels[hsdRangeIdx_])) {
        hsdRangeIdx_ = (hsdRangeIdx_ + 1) % 3;
    }
    ImGui::PopStyleColor(5);
    ImGui::PopStyleVar(3);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("点击切换 HSD 态势图量程 (40 / 80 / 160 km)");

    int link16Count = 0, c2Count = 0, iffCount = 0;
    bool hasPnt = false, pntJammed = false, pntLocked = false;
    double pntErrM = 0.0;
    for (const auto& l : ownLinks_) {
        const auto kind = static_cast<ipc::TacticalLinkKindV1>(l.kind);
        if (kind == ipc::TacticalLinkKindV1::Link16Dms) ++link16Count;
        else if (kind == ipc::TacticalLinkKindV1::C2Consent) ++c2Count;
        else if (kind == ipc::TacticalLinkKindV1::Mode5IffInterrogate || kind == ipc::TacticalLinkKindV1::Mode5IffReply) ++iffCount;
        else if (kind == ipc::TacticalLinkKindV1::PntGnssDrift) {
            hasPnt = true;
            pntJammed = (l.flags & ipc::kTactLinkJammed) != 0u;
            pntLocked = (l.flags & ipc::kTactLinkGnssLocked) != 0u;
            pntErrM = static_cast<double>(l.param);
        }
    }
    ImGui::SameLine();
    ImGui::TextDisabled("L16:%d · C2:%d · IFF:%d", link16Count, c2Count, iffCount);
    if (hasPnt) {
        ImGui::SameLine();
        ImGui::TextColored(pntJammed ? warningText() : tint(0.36f, 0.94f, 0.58f),
                           pntJammed ? "GNSS干扰 %.0fm" : (pntLocked ? "GNSS锁星" : "惯导 %.0fm"),
                           pntErrM);
    }

    // Pending C2 ROLE_QB consent alert banner (strictly own C2 queue)
    if (ownSmsCg_ && (ownSmsCg_->flags & ipc::kAvSmsC2Pending) != 0u && ownSmsCg_->c2PendingCount > 0u) {
        ImGui::PushStyleColor(ImGuiCol_Text, tint(1.0f, 0.88f, 0.34f));
        ImGui::TextWrapped("C2 待授权 (%u): %s", static_cast<unsigned>(ownSmsCg_->c2PendingCount),
                           ownSmsCg_->c2Banner[0] ? ownSmsCg_->c2Banner : "ROLE_QB 武器释放许可请求");
        ImGui::PopStyleColor();
    }

    // Determine bottom reserve dynamically based on active DLZ & SMS data
    const bool hasDlz = !ownWeapons_.empty() &&
                        ((ownWeapons_[0].flags & ipc::kTactWeaponHasDlz) != 0u && ownWeapons_[0].rMaxM > 100.0f);
    const bool hasGunOrBombCue = !ownWeapons_.empty() &&
                                 ((ownWeapons_[0].flags & (ipc::kTactWeaponHasLcos | ipc::kTactWeaponHasCcip)) != 0u);
    const bool hasMissionStores = missionValid_ && ownMission_ && ownMission_->storeCount > 0u;
    const float lowerReserve = (hasDlz ? 58.0f : 0.0f) * k +
                               (hasGunOrBombCue ? 20.0f : 0.0f) * k +
                               (ownSmsCg_ ? 116.0f : (hasMissionStores ? 62.0f : 42.0f)) * k;

    // 2. Heading-Up HSD Tactical Situation Scope
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float hsdH = std::max(108.0f * k, avail.y - lowerReserve);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 sz(avail.x, hsdH);
    ImGui::InvisibleButton("hsd_scope", sz);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
    dl->AddRectFilled(p0, p1, colour(9, 13, 20, 255), 5.0f * k);
    dl->PushClipRect(p0, p1, true);

    const ImVec2 ctr(p0.x + sz.x * 0.5f, p0.y + sz.y * 0.54f);
    const float radius = std::min(sz.x * 0.44f, sz.y * 0.43f);
    const double scaleM = kScalesM[hsdRangeIdx_];
    const double hdg = ownState_.eulerRad[2];
    const double ch = std::cos(hdg), sh = std::sin(hdg);

    // Concentric range rings & 30° heading ticks
    dl->AddCircle(ctr, radius, colour(44, 98, 134, 175), 56, 1.15f);
    dl->AddCircle(ctr, radius * 0.5f, colour(34, 74, 104, 125), 44, 1.0f);
    for (int deg = 0; deg < 360; deg += 30) {
        const double rel = deg * kDeg - hdg;
        const float sn = static_cast<float>(std::sin(rel));
        const float cs = static_cast<float>(std::cos(rel));
        const bool card = (deg % 90 == 0);
        const float rIn = card ? radius * 0.87f : radius * 0.93f;
        dl->AddLine(ImVec2(ctr.x + sn * rIn, ctr.y - cs * rIn),
                    ImVec2(ctr.x + sn * radius, ctr.y - cs * radius),
                    card ? colour(104, 174, 214, 210) : colour(52, 98, 132, 145), card ? 1.3f * k : 1.0f);
        if (card) {
            const char* lbl = (deg == 0) ? "N" : (deg == 90) ? "E" : (deg == 180) ? "S" : "W";
            const ImVec2 tsz = ImGui::CalcTextSize(lbl);
            dl->AddText(ImVec2(ctr.x + sn * (radius * 0.77f) - tsz.x * 0.5f,
                               ctr.y - cs * (radius * 0.77f) - tsz.y * 0.5f),
                        deg == 0 ? colour(255, 214, 92, 235) : colour(132, 184, 218, 210), lbl);
        }
    }

    // Fuel playtime endurance ring
    if (ownSmsCg_ && ownSmsCg_->playtimeMinutes > 0.1f && ownState_.airspeedTrueMs > 30.0) {
        const double maxRangeM = static_cast<double>(ownSmsCg_->playtimeMinutes) * 60.0 * ownState_.airspeedTrueMs;
        const float frac = static_cast<float>(std::clamp(maxRangeM / scaleM, 0.14, 0.98));
        dl->AddCircle(ctr, radius * frac, colour(74, 216, 168, 120), 48, 1.2f * k);
    }

    // Passive EO/IR / IRST bearing-only strobes (amber dashed rays, never fabricate range!)
    for (std::size_t i = 0; i < std::min<std::size_t>(ownOptical_.size(), 8u); ++i) {
        const auto& c = ownOptical_[i];
        const double az = bodyDirAzimuthRad(ownState_, c.targetDirEcef);
        const float sn = static_cast<float>(std::sin(az));
        const float cs = static_cast<float>(std::cos(az));
        const ImU32 col = (c.flags & ipc::kAvOptWarning) ? colour(255, 86, 72, 210) : colour(255, 192, 68, 180);
        for (int s = 1; s < 9; s += 2) {
            const float f0 = radius * (static_cast<float>(s) / 9.0f);
            const float f1 = radius * (static_cast<float>(s + 1) / 9.0f);
            dl->AddLine(ImVec2(ctr.x + sn * f0, ctr.y - cs * f0),
                        ImVec2(ctr.x + sn * f1, ctr.y - cs * f1), col, 1.2f * k);
        }
        dl->AddCircleFilled(ImVec2(ctr.x + sn * radius * 0.94f, ctr.y - cs * radius * 0.94f), 2.6f * k, col);
    }

    // Passive RWR threat bearing ticks on perimeter (bearing-only)
    for (std::size_t i = 0; i < std::min<std::size_t>(ownEsmRays_.size(), 8u); ++i) {
        const auto& e = ownEsmRays_[i];
        const double az = bodyRayAzimuthRad(ownState_, e.rayDirEcef);
        const float sn = static_cast<float>(std::sin(az));
        const float cs = static_cast<float>(std::cos(az));
        const bool crit = (e.flags & ipc::kTactEsmWarning) != 0u || e.emitterMode == 2u || e.emitterMode == 5u;
        const ImU32 col = crit ? colour(255, 76, 74, 215) : colour(245, 206, 72, 155);
        dl->AddLine(ImVec2(ctr.x + sn * radius * 0.72f, ctr.y - cs * radius * 0.72f),
                    ImVec2(ctr.x + sn * radius, ctr.y - cs * radius), col, crit ? 1.8f * k : 1.1f * k);
    }

    auto projectRel = [&](double relE, double relN) -> ImVec2 {
        const double fwd = relE * sh + relN * ch;
        const double rgt = relE * ch - relN * sh;
        const float px = ctr.x + static_cast<float>(std::clamp(rgt / scaleM, -1.0, 1.0)) * radius;
        const float py = ctr.y - static_cast<float>(std::clamp(fwd / scaleM, -1.0, 1.0)) * radius;
        return ImVec2(px, py);
    };

    // Modeled same-side Link 16 / C2 peers
    for (const auto& peer : ownPeers_) {
        const ImVec2 pt = projectRel(peer.relEastM, peer.relNorthM);
        const ImU32 col = peer.isC2 ? colour(255, 210, 74, 245) : colour(66, 218, 255, 245);
        dl->AddLine(ctr, pt, colour(56, 198, 240, 62), 1.0f);
        dl->AddCircle(pt, 4.2f * k, col, 14, 1.5f * k);
        // Heading vector tick
        const double relH = peer.headingRad - hdg;
        dl->AddLine(pt, ImVec2(pt.x + static_cast<float>(std::sin(relH)) * 9.0f * k,
                               pt.y - static_cast<float>(std::cos(relH)) * 9.0f * k), col, 1.3f * k);
    }

    // Own multi-sensor fused tracks + 1σ covariance uncertainty rings (strictly Agent-legal!)
    std::uint32_t trackDisplayCount = 0u;
    if (fusionValid_ && ownFusion_) {
        for (std::uint32_t i = 0; i < ownFusion_->count; ++i) {
            const auto& fe = ownFusion_->entities[i];
            if (fe.state >= 2u) continue;
            ++trackDisplayCount;
            double eM = 0.0, nM = 0.0;
            ecefDeltaToLocalEn(ownState_, fe.stateEcef, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const double varPos = std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[7] + fe.covarianceEcef[14]);
            const float uncPx = std::clamp(static_cast<float>(std::sqrt(varPos) / scaleM) * radius, 4.5f * k, 22.0f * k);
            const ImU32 col = (fe.identityKnown == 1u && fe.standardIdentity == 2u) ? colour(74, 224, 168, 240)
                            : (fe.identityKnown == 1u && fe.standardIdentity == 3u) ? colour(255, 92, 82, 245)
                                                                                    : colour(255, 206, 72, 240);
            dl->AddCircle(pt, uncPx, (col & 0x00FFFFFFu) | 0x82000000u, 20, 1.1f * k);
            const float d = 4.2f * k;
            const ImVec2 dia[4] = {{pt.x, pt.y - d}, {pt.x + d, pt.y}, {pt.x, pt.y + d}, {pt.x - d, pt.y}};
            dl->AddPolyline(dia, 4, col, 1.5f * k, ImDrawFlags_Closed);
        }
    } else {
        for (const auto& tr : ownRadarTracks_) {
            ++trackDisplayCount;
            double eM = 0.0, nM = 0.0;
            ecefDeltaToLocalEn(ownState_, tr.positionEcef, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const bool falseTgt = (tr.flags & ipc::kTactTrackFalseTarget) != 0u;
            if (falseTgt) {
                const float d = 4.2f * k;
                const ImVec2 dia[4] = {{pt.x, pt.y - d}, {pt.x + d, pt.y}, {pt.x, pt.y + d}, {pt.x - d, pt.y}};
                dl->AddPolyline(dia, 4, colour(255, 112, 232, 240), 1.5f * k, ImDrawFlags_Closed);
            } else {
                const ImU32 col = (tr.flags & ipc::kTactTrackDesignated) ? colour(255, 208, 66, 250) : colour(112, 224, 255, 230);
                dl->AddRect(ImVec2(pt.x - 3.8f * k, pt.y - 3.8f * k), ImVec2(pt.x + 3.8f * k, pt.y + 3.8f * k), col, 0.0f, 1.4f * k, ImDrawFlags_None);
            }
        }
    }

    // Own-ship center marker (heading-up white/cyan chevron)
    const float ow = 5.5f * k;
    const ImVec2 ownTri[3] = {{ctr.x, ctr.y - ow * 1.45f}, {ctr.x - ow, ctr.y + ow}, {ctr.x + ow, ctr.y + ow}};
    dl->AddPolyline(ownTri, 3, colour(224, 248, 255, 255), 1.6f * k, ImDrawFlags_Closed);

    char hsdLbl[72];
    std::snprintf(hsdLbl, sizeof hsdLbl, "HDG %03.0f° · 友链 %zu · 航迹 %u%s",
                  std::fmod(hdg / kDeg + 360.0, 360.0), ownPeers_.size(),
                  static_cast<unsigned>(trackDisplayCount),
                  ownOptical_.empty() ? "" : " · IRST");
    dl->AddText(ImVec2(p0.x + 6.0f * k, p0.y + 4.0f * k), colour(168, 212, 238, 235), hsdLbl);

    dl->PopClipRect();
    dl->AddRect(p0, p1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    // 3. Fire-Control 5-D DLZ / Gun LCOS / Bomb CCIP (absorbed cleanly from old Weapon panel)
    if (hasDlz || hasGunOrBombCue) {
        ImGui::Separator();
        const auto& w = ownWeapons_[0];
        if (hasDlz) {
            const bool inNez = (w.flags & ipc::kTactWeaponInNez) != 0u;
            ImGui::Text("%s", w.storeName[0] ? w.storeName : "火控武器");
            ImGui::SameLine();
            ImGui::TextColored(inNez ? tint(0.32f, 0.94f, 0.56f) : cautionText(),
                               inNez ? "[不可逃逸区 · 可发射]" : "[射程包线解算中]");

            const float barW = ImGui::GetContentRegionAvail().x;
            const float barH = 15.0f * k;
            const ImVec2 b0 = ImGui::GetCursorScreenPos();
            ImGui::InvisibleButton("hsd_dlz_bar", ImVec2(barW, barH));
            ImDrawList* bdl = ImGui::GetWindowDrawList();
            const double span = std::max({static_cast<double>(w.rAeroM), static_cast<double>(w.rMaxM), 1000.0});
            auto xOf = [&](double m) { return b0.x + static_cast<float>(std::clamp(m / span, 0.0, 1.0)) * barW; };
            bdl->AddRectFilled(b0, ImVec2(b0.x + barW, b0.y + barH), palette::p2Base(), 3.0f * k);
            bdl->AddRectFilled(b0, ImVec2(xOf(w.rMinM), b0.y + barH), colour(224, 58, 62, 195), 3.0f * k);
            bdl->AddRectFilled(ImVec2(xOf(w.rMinM), b0.y), ImVec2(xOf(w.rNeM), b0.y + barH), colour(36, 208, 118, 210));
            bdl->AddRectFilled(ImVec2(xOf(w.rNeM), b0.y), ImVec2(xOf(w.rMaxM), b0.y + barH), colour(232, 176, 46, 175));
            if (!ownRadars_.empty() && (ownRadars_[0].flags & ipc::kTactRadarHasTarget) != 0u) {
                const float tx = xOf(ownRadars_[0].targetRangeM);
                bdl->AddLine(ImVec2(tx, b0.y - 2.0f), ImVec2(tx, b0.y + barH + 2.0f), colour(255, 255, 255, 255), 2.0f * k);
            }
            bdl->AddRect(b0, ImVec2(b0.x + barW, b0.y + barH), palette::p2Divider(), 3.0f * k, 1.0f, ImDrawFlags_None);
            ImGui::TextDisabled("Rmin %.1f · NEZ %.1f · Rmax %.1f · Raero %.1f km",
                                static_cast<double>(w.rMinM) * 1e-3, static_cast<double>(w.rNeM) * 1e-3,
                                static_cast<double>(w.rMaxM) * 1e-3, static_cast<double>(w.rAeroM) * 1e-3);
        }
        if ((w.flags & ipc::kTactWeaponHasLcos) != 0u) {
            ImGui::TextDisabled("机炮 LCOS: 初速 %.0f m/s", static_cast<double>(w.gunMuzzleSpeedMs));
        }
        if ((w.flags & ipc::kTactWeaponHasCcip) != 0u) {
            ImGui::TextDisabled("炸弹 CCIP 落点预测已激活");
        }
    }

    // 4. SMS Stores, Gun Magazine, Fuel Playtime & Live CG Balance Gauge (B-33)
    ImGui::Separator();
    if (ownSmsCg_) {
        const auto& s = *ownSmsCg_;
        // Compact inline instrument tags for stores (replaces cramped default text)
        {
            ImDrawList* sdl = ImGui::GetWindowDrawList();
            const float availW = std::max(80.0f, ImGui::GetContentRegionAvail().x);
            const ImVec2 startP = ImGui::GetCursorScreenPos();
            const float txtH = ImGui::GetTextLineHeight();
            const float tagH = std::round(txtH + 5.0f * k);
            const float tagGapX = std::round(5.0f * k);
            const float tagGapY = std::round(4.0f * k);
            float tx = startP.x;
            float ty = startP.y;

            struct StoreTag { const char* name; unsigned count; };
            const StoreTag tags[4] = {
                {"AAM", static_cast<unsigned>(s.aamReadyCount)},
                {"AGM", static_cast<unsigned>(s.agmReadyCount)},
                {"BOMB", static_cast<unsigned>(s.bombReadyCount)},
                {"副油箱", static_cast<unsigned>(s.tankCount)},
            };
            const ImU32 tagBg = palette::p2Card();            // #141a24
            const ImU32 tagBdr = palette::p2Divider();        // #232d40
            const ImU32 lblCol = colour(148, 163, 184, 255);  // #94a3b8
            const ImU32 valZero = colour(203, 213, 225, 255); // #cbd5e1
            const ImU32 valHot = colour(125, 211, 252, 255);  // #7dd3fc

            for (const auto& tg : tags) {
                char numBuf[16];
                std::snprintf(numBuf, sizeof numBuf, "%u", tg.count);
                const ImVec2 lSz = ImGui::CalcTextSize(tg.name);
                const ImVec2 nSz = ImGui::CalcTextSize(numBuf);
                const float tw = std::round(lSz.x + 5.0f * k + nSz.x + 12.0f * k);
                if (tx > startP.x && tx + tw > startP.x + availW) {
                    tx = startP.x;
                    ty += tagH + tagGapY;
                }
                const ImVec2 lo(tx, ty);
                const ImVec2 hi(tx + tw, ty + tagH);
                sdl->AddRectFilled(lo, hi, tagBg, 4.0f * k);
                sdl->AddRect(lo, hi, tagBdr, 4.0f * k, 1.0f, ImDrawFlags_None);
                sdl->AddText(ImVec2(tx + 6.0f * k, ty + (tagH - txtH) * 0.5f), lblCol, tg.name);
                sdl->AddText(ImVec2(tx + 6.0f * k + lSz.x + 5.0f * k, ty + (tagH - txtH) * 0.5f),
                             tg.count > 0u ? valHot : valZero, numBuf);
                tx += tw + tagGapX;
            }
            if (s.bayOpenMask != 0u) {
                const char* bayLbl = "弹舱开";
                const ImVec2 bSz = ImGui::CalcTextSize(bayLbl);
                const float tw = std::round(bSz.x + 12.0f * k);
                if (tx > startP.x && tx + tw > startP.x + availW) {
                    tx = startP.x;
                    ty += tagH + tagGapY;
                }
                sdl->AddRectFilled(ImVec2(tx, ty), ImVec2(tx + tw, ty + tagH), colour(43, 33, 14, 255), 4.0f * k);
                sdl->AddRect(ImVec2(tx, ty), ImVec2(tx + tw, ty + tagH), colour(110, 82, 27, 255), 4.0f * k, 1.0f, ImDrawFlags_None);
                sdl->AddText(ImVec2(tx + 6.0f * k, ty + (tagH - txtH) * 0.5f), colour(253, 230, 138, 255), bayLbl);
            }
            ImGui::Dummy(ImVec2(availW, (ty - startP.y) + tagH + 2.0f * k));
        }

        if ((s.flags & ipc::kAvSmsHasGun) != 0u && s.gunRoundsCapacity > 0u) {
            // Custom sleek dark aerospace telemetry bar (replaces neon-yellow ImGui::ProgressBar)
            const float frac = std::clamp(static_cast<float>(s.gunRoundsRemaining) / static_cast<float>(s.gunRoundsCapacity), 0.0f, 1.0f);
            const float barW = std::max(60.0f, ImGui::GetContentRegionAvail().x);
            const float txtH = ImGui::GetTextLineHeight();
            const float barH = std::max(std::round(18.0f * k), std::round(txtH + 5.0f * k));
            const ImVec2 g0 = ImGui::GetCursorScreenPos();
            const ImVec2 g1(g0.x + barW, g0.y + barH);
            ImGui::InvisibleButton("hsd_gun_mag_bar", ImVec2(barW, barH));
            ImDrawList* gdl = ImGui::GetWindowDrawList();
            const float rad = 4.0f * k;
            gdl->AddRectFilled(g0, g1, palette::p2Base(), rad); // #0b0e14 recessed track
            if (frac > 0.005f) {
                const float fillW = std::max(4.0f * k, barW * frac);
                const ImVec2 f1(std::min(g1.x, g0.x + fillW), g1.y);
                gdl->AddRectFilled(g0, f1, colour(84, 64, 22, 255), rad); // #544016 muted aerospace gold-amber
                const float hiH = std::max(2.0f, std::round(2.0f * k));
                gdl->AddRectFilled(ImVec2(g0.x + 1.0f, g0.y + 1.0f),
                                   ImVec2(std::max(g0.x + 2.0f, f1.x - 1.0f), g0.y + 1.0f + hiH),
                                   colour(234, 179, 8, 255), 1.0f); // #eab308 sleek 2px top highlight
            }
            gdl->AddRect(g0, g1, palette::p2Divider(), rad, 1.0f, ImDrawFlags_None); // #232d40 border

            const float textY = g0.y + (barH - txtH) * 0.5f;
            gdl->AddText(ImVec2(g0.x + 8.0f * k, textY), colour(203, 213, 225, 255), "机炮");
            char roundsBuf[36];
            std::snprintf(roundsBuf, sizeof roundsBuf, "%u / %u 发",
                          static_cast<unsigned>(s.gunRoundsRemaining), static_cast<unsigned>(s.gunRoundsCapacity));
            const ImVec2 rSz = ImGui::CalcTextSize(roundsBuf);
            gdl->AddText(ImVec2(g1.x - 8.0f * k - rSz.x, textY), colour(241, 245, 249, 255), roundsBuf);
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
            cdl->AddRectFilled(c0, ImVec2(c0.x + barW, c0.y + barH), palette::p2Base(), 3.0f * k);
            const float midX = c0.x + barW * 0.5f;
            cdl->AddLine(ImVec2(midX, c0.y), ImVec2(midX, c0.y + barH), colour(71, 85, 105, 255), 1.0f);
            const float cgNorm = std::clamp(dx / 0.80f, -0.92f, 0.92f);
            const float cgX = midX + cgNorm * (barW * 0.46f);
            cdl->AddRectFilled(ImVec2(cgX - 3.5f * k, c0.y + 1.0f), ImVec2(cgX + 3.5f * k, c0.y + barH - 1.0f),
                               colour(52, 211, 153, 255), 2.0f * k);
            cdl->AddRect(c0, ImVec2(c0.x + barW, c0.y + barH), palette::p2Divider(), 3.0f * k, 1.0f, ImDrawFlags_None);
            ImGui::TextDisabled("质心 CG X:%+.2fm Y:%+.2fm (较空机 %+.2fm)",
                                static_cast<double>(s.cgBodyM[0]), static_cast<double>(s.cgBodyM[1]),
                                static_cast<double>(dx));
        }
    } else if (hasMissionStores) {
        ImGui::TextDisabled("挂点 (%u):", static_cast<unsigned>(ownMission_->storeCount));
        for (std::uint32_t i = 0; i < ownMission_->storeCount && i < ipc::kMissionStores; ++i) {
            const auto& st = ownMission_->stores[i];
            const bool gone = (st.status == 4 || st.status == 5 || st.status == 7);
            if (i > 0) ImGui::SameLine(0.0f, 8.0f * k);
            if (ImGui::GetContentRegionAvail().x < 84.0f * k) ImGui::NewLine();
            if (gone) ImGui::TextDisabled("%u %s", static_cast<unsigned>(st.station), st.mnemonic);
            else ImGui::TextColored(st.status == 2 ? tint(0.35f, 0.94f, 0.54f) : tint(0.86f, 0.90f, 0.96f),
                                    "%u %s", static_cast<unsigned>(st.station), st.mnemonic);
        }
        ImGui::TextDisabled("燃油 %.0f kg · Ma %.2f", ownState_.fuelKg, ownState_.mach);
    } else {
        ImGui::TextDisabled("燃油 %.0f kg · Ma %.2f · 高度 %.0f m",
                            ownState_.fuelKg, ownState_.mach, ownState_.altitudeMslM);
    }

    if (!rect.dockedBorderless) {
        drawDismissButton(kPanelHsdSms, activePanels);
    }
    ImGui::End();
    if (rect.dockedBorderless) {
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(3);
    }
}

void AvionicsMfdGui::drawInlineHsdBody(float fontScale) const {
    const float k = uiScale() * std::clamp(fontScale, 0.75f, 1.35f);
    if (!activeSession_ || !hasOwnState_) {
        const ImVec2 av = ImGui::GetContentRegionAvail();
        const char* msg = "当前无聚焦载具";
        const ImVec2 tsz = ImGui::CalcTextSize(msg);
        ImGui::SetCursorPos(ImVec2(std::max(8.0f, (av.x - tsz.x) * 0.5f), std::max(12.0f, (av.y - tsz.y) * 0.45f)));
        ImGui::TextDisabled("%s", msg);
        return;
    }

    static constexpr double kScalesM[3] = {40000.0, 80000.0, 160000.0};
    static constexpr const char* kScaleLabels[3] = {"40 km", "80 km", "160 km"};
    hsdRangeIdx_ = std::clamp(hsdRangeIdx_, 0, 2);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5.0f * k);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7.0f * k, 2.5f * k));
    ImGui::PushStyleColor(ImGuiCol_Button, tint(23.0f / 255.0f, 30.0f / 255.0f, 43.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(32.0f / 255.0f, 42.0f / 255.0f, 60.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, tint(20.0f / 255.0f, 42.0f / 255.0f, 66.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(38.0f / 255.0f, 50.0f / 255.0f, 71.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Text, tint(226.0f / 255.0f, 232.0f / 255.0f, 240.0f / 255.0f, 1.0f));
    if (ImGui::SmallButton(kScaleLabels[hsdRangeIdx_])) {
        hsdRangeIdx_ = (hsdRangeIdx_ + 1) % 3;
    }
    ImGui::PopStyleColor(5);
    ImGui::PopStyleVar(3);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("点击切换 HSD 态势图量程 (40 / 80 / 160 km)");

    int link16Count = 0, c2Count = 0, iffCount = 0;
    for (const auto& l : ownLinks_) {
        const auto kind = static_cast<ipc::TacticalLinkKindV1>(l.kind);
        if (kind == ipc::TacticalLinkKindV1::Link16Dms) ++link16Count;
        else if (kind == ipc::TacticalLinkKindV1::C2Consent) ++c2Count;
        else if (kind == ipc::TacticalLinkKindV1::Mode5IffInterrogate || kind == ipc::TacticalLinkKindV1::Mode5IffReply) ++iffCount;
    }
    ImGui::SameLine();
    ImGui::TextDisabled("L16:%d · C2:%d · IFF:%d · %s", link16Count, c2Count, iffCount,
                        name_.empty() ? "本机" : name_.c_str());

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float hsdH = std::max(115.0f * k, avail.y - 2.0f * k);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 sz(std::max(80.0f, avail.x), hsdH);
    ImGui::InvisibleButton("##inline_hsd_scope", sz);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
    dl->AddRectFilled(p0, p1, colour(9, 13, 20, 255), 5.0f * k);
    dl->PushClipRect(p0, p1, true);

    const ImVec2 ctr(p0.x + sz.x * 0.5f, p0.y + sz.y * 0.54f);
    const float radius = std::min(sz.x * 0.44f, sz.y * 0.43f);
    const double scaleM = kScalesM[hsdRangeIdx_];
    const double hdg = ownState_.eulerRad[2];
    const double ch = std::cos(hdg), sh = std::sin(hdg);

    dl->AddCircle(ctr, radius, colour(44, 98, 134, 175), 56, 1.15f);
    dl->AddCircle(ctr, radius * 0.5f, colour(34, 74, 104, 125), 44, 1.0f);
    for (int deg = 0; deg < 360; deg += 30) {
        const double rel = deg * kDeg - hdg;
        const float sn = static_cast<float>(std::sin(rel));
        const float cs = static_cast<float>(std::cos(rel));
        const bool card = (deg % 90 == 0);
        const float rIn = card ? radius * 0.87f : radius * 0.93f;
        dl->AddLine(ImVec2(ctr.x + sn * rIn, ctr.y - cs * rIn),
                    ImVec2(ctr.x + sn * radius, ctr.y - cs * radius),
                    card ? colour(104, 174, 214, 210) : colour(52, 98, 132, 145), card ? 1.3f * k : 1.0f);
        if (card) {
            const char* lbl = (deg == 0) ? "N" : (deg == 90) ? "E" : (deg == 180) ? "S" : "W";
            const ImVec2 tsz = ImGui::CalcTextSize(lbl);
            dl->AddText(ImVec2(ctr.x + sn * (radius * 0.77f) - tsz.x * 0.5f,
                               ctr.y - cs * (radius * 0.77f) - tsz.y * 0.5f),
                        deg == 0 ? colour(255, 214, 92, 235) : colour(132, 184, 218, 210), lbl);
        }
    }

    if (ownSmsCg_ && ownSmsCg_->playtimeMinutes > 0.1f && ownState_.airspeedTrueMs > 30.0) {
        const double maxRangeM = static_cast<double>(ownSmsCg_->playtimeMinutes) * 60.0 * ownState_.airspeedTrueMs;
        const float frac = static_cast<float>(std::clamp(maxRangeM / scaleM, 0.14, 0.98));
        dl->AddCircle(ctr, radius * frac, colour(74, 216, 168, 120), 48, 1.2f * k);
    }

    for (std::size_t i = 0; i < std::min<std::size_t>(ownOptical_.size(), 8u); ++i) {
        const auto& c = ownOptical_[i];
        const double az = bodyDirAzimuthRad(ownState_, c.targetDirEcef);
        const float sn = static_cast<float>(std::sin(az));
        const float cs = static_cast<float>(std::cos(az));
        const ImU32 col = (c.flags & ipc::kAvOptWarning) ? colour(255, 86, 72, 210) : colour(255, 192, 68, 180);
        for (int seg = 1; seg < 9; seg += 2) {
            const float f0 = radius * (static_cast<float>(seg) / 9.0f);
            const float f1 = radius * (static_cast<float>(seg + 1) / 9.0f);
            dl->AddLine(ImVec2(ctr.x + sn * f0, ctr.y - cs * f0),
                        ImVec2(ctr.x + sn * f1, ctr.y - cs * f1), col, 1.2f * k);
        }
        dl->AddCircleFilled(ImVec2(ctr.x + sn * radius * 0.94f, ctr.y - cs * radius * 0.94f), 2.6f * k, col);
    }

    for (std::size_t i = 0; i < std::min<std::size_t>(ownEsmRays_.size(), 8u); ++i) {
        const auto& e = ownEsmRays_[i];
        const double az = bodyRayAzimuthRad(ownState_, e.rayDirEcef);
        const float sn = static_cast<float>(std::sin(az));
        const float cs = static_cast<float>(std::cos(az));
        const bool crit = (e.flags & ipc::kTactEsmWarning) != 0u || e.emitterMode == 2u || e.emitterMode == 5u;
        const ImU32 col = crit ? colour(255, 76, 74, 215) : colour(245, 206, 72, 155);
        dl->AddLine(ImVec2(ctr.x + sn * radius * 0.72f, ctr.y - cs * radius * 0.72f),
                    ImVec2(ctr.x + sn * radius, ctr.y - cs * radius), col, crit ? 1.8f * k : 1.1f * k);
    }

    auto projectRel = [&](double relE, double relN) -> ImVec2 {
        const double fwd = relE * sh + relN * ch;
        const double rgt = relE * ch - relN * sh;
        const float px = ctr.x + static_cast<float>(std::clamp(rgt / scaleM, -1.0, 1.0)) * radius;
        const float py = ctr.y - static_cast<float>(std::clamp(fwd / scaleM, -1.0, 1.0)) * radius;
        return ImVec2(px, py);
    };

    for (const auto& peer : ownPeers_) {
        const ImVec2 pt = projectRel(peer.relEastM, peer.relNorthM);
        const ImU32 col = peer.isC2 ? colour(255, 210, 74, 245) : colour(66, 218, 255, 245);
        dl->AddLine(ctr, pt, colour(56, 198, 240, 62), 1.0f);
        dl->AddCircle(pt, 4.2f * k, col, 14, 1.5f * k);
        const double relH = peer.headingRad - hdg;
        dl->AddLine(pt, ImVec2(pt.x + static_cast<float>(std::sin(relH)) * 9.0f * k,
                               pt.y - static_cast<float>(std::cos(relH)) * 9.0f * k), col, 1.3f * k);
    }

    std::uint32_t trackDisplayCount = 0u;
    if (fusionValid_ && ownFusion_) {
        for (std::uint32_t i = 0; i < ownFusion_->count; ++i) {
            const auto& fe = ownFusion_->entities[i];
            if (fe.state >= 2u) continue;
            ++trackDisplayCount;
            double eM = 0.0, nM = 0.0;
            ecefDeltaToLocalEn(ownState_, fe.stateEcef, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const double varPos = std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[7] + fe.covarianceEcef[14]);
            const float uncPx = std::clamp(static_cast<float>(std::sqrt(varPos) / scaleM) * radius, 4.5f * k, 22.0f * k);
            const ImU32 col = (fe.identityKnown == 1u && fe.standardIdentity == 2u) ? colour(74, 224, 168, 240)
                            : (fe.identityKnown == 1u && fe.standardIdentity == 3u) ? colour(255, 92, 82, 245)
                                                                                    : colour(255, 206, 72, 240);
            dl->AddCircle(pt, uncPx, (col & 0x00FFFFFFu) | 0x82000000u, 20, 1.1f * k);
            const float d = 4.2f * k;
            const ImVec2 dia[4] = {{pt.x, pt.y - d}, {pt.x + d, pt.y}, {pt.x, pt.y + d}, {pt.x - d, pt.y}};
            dl->AddPolyline(dia, 4, col, 1.5f * k, ImDrawFlags_Closed);
        }
    } else {
        for (const auto& tr : ownRadarTracks_) {
            ++trackDisplayCount;
            double eM = 0.0, nM = 0.0;
            ecefDeltaToLocalEn(ownState_, tr.positionEcef, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const bool falseTgt = (tr.flags & ipc::kTactTrackFalseTarget) != 0u;
            if (falseTgt) {
                const float d = 4.2f * k;
                const ImVec2 dia[4] = {{pt.x, pt.y - d}, {pt.x + d, pt.y}, {pt.x, pt.y + d}, {pt.x - d, pt.y}};
                dl->AddPolyline(dia, 4, colour(255, 112, 232, 240), 1.5f * k, ImDrawFlags_Closed);
            } else {
                const ImU32 col = (tr.flags & ipc::kTactTrackDesignated) ? colour(255, 208, 66, 250) : colour(112, 224, 255, 230);
                dl->AddRect(ImVec2(pt.x - 3.8f * k, pt.y - 3.8f * k), ImVec2(pt.x + 3.8f * k, pt.y + 3.8f * k), col, 0.0f, 1.4f * k, ImDrawFlags_None);
            }
        }
    }

    const float ow = 5.5f * k;
    const ImVec2 ownTri[3] = {{ctr.x, ctr.y - ow * 1.45f}, {ctr.x - ow, ctr.y + ow}, {ctr.x + ow, ctr.y + ow}};
    dl->AddPolyline(ownTri, 3, colour(224, 248, 255, 255), 1.6f * k, ImDrawFlags_Closed);

    char hsdLbl[72];
    std::snprintf(hsdLbl, sizeof hsdLbl, "HDG %03.0f° · 友链 %zu · 航迹 %u%s",
                  std::fmod(hdg / kDeg + 360.0, 360.0), ownPeers_.size(),
                  static_cast<unsigned>(trackDisplayCount),
                  ownOptical_.empty() ? "" : " · IRST");
    dl->AddText(ImVec2(p0.x + 6.0f * k, p0.y + 4.0f * k), colour(168, 212, 238, 235), hsdLbl);

    dl->PopClipRect();
    dl->AddRect(p0, p1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);
}

void AvionicsMfdGui::drawInlineWeaponsSmsBody(float fontScale) const {
    const float k = uiScale() * std::clamp(fontScale, 0.75f, 1.35f);
    if (!activeSession_ || !hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }

    // 1. 5-D Fire-Control DLZ / Gun LCOS / Bomb CCIP
    const bool hasDlz = !ownWeapons_.empty() &&
                        ((ownWeapons_[0].flags & ipc::kTactWeaponHasDlz) != 0u && ownWeapons_[0].rMaxM > 100.0f);
    const bool hasGunOrBombCue = !ownWeapons_.empty() &&
                                 ((ownWeapons_[0].flags & (ipc::kTactWeaponHasLcos | ipc::kTactWeaponHasCcip)) != 0u);
    if (hasDlz || hasGunOrBombCue) {
        const auto& w = ownWeapons_[0];
        if (hasDlz) {
            const bool inNez = (w.flags & ipc::kTactWeaponInNez) != 0u;
            ImGui::Text("%s", w.storeName[0] ? w.storeName : "火控武器");
            ImGui::SameLine();
            ImGui::TextColored(inNez ? tint(0.32f, 0.94f, 0.56f) : cautionText(),
                               inNez ? "[不可逃逸区 · 可发射]" : "[射程包线解算中]");
            const float barW = std::max(60.0f, ImGui::GetContentRegionAvail().x);
            const float barH = 15.0f * k;
            const ImVec2 b0 = ImGui::GetCursorScreenPos();
            ImGui::InvisibleButton("##inline_dlz_bar", ImVec2(barW, barH));
            ImDrawList* bdl = ImGui::GetWindowDrawList();
            const double span = std::max({static_cast<double>(w.rAeroM), static_cast<double>(w.rMaxM), 1000.0});
            auto xOf = [&](double m) { return b0.x + static_cast<float>(std::clamp(m / span, 0.0, 1.0)) * barW; };
            bdl->AddRectFilled(b0, ImVec2(b0.x + barW, b0.y + barH), palette::p2Base(), 3.0f * k);
            bdl->AddRectFilled(b0, ImVec2(xOf(w.rMinM), b0.y + barH), colour(224, 58, 62, 195), 3.0f * k);
            bdl->AddRectFilled(ImVec2(xOf(w.rMinM), b0.y), ImVec2(xOf(w.rNeM), b0.y + barH), colour(36, 208, 118, 210));
            bdl->AddRectFilled(ImVec2(xOf(w.rNeM), b0.y), ImVec2(xOf(w.rMaxM), b0.y + barH), colour(232, 176, 46, 175));
            if (!ownRadars_.empty() && (ownRadars_[0].flags & ipc::kTactRadarHasTarget) != 0u) {
                const float tx = xOf(ownRadars_[0].targetRangeM);
                bdl->AddLine(ImVec2(tx, b0.y - 2.0f), ImVec2(tx, b0.y + barH + 2.0f), colour(255, 255, 255, 255), 2.0f * k);
            }
            bdl->AddRect(b0, ImVec2(b0.x + barW, b0.y + barH), palette::p2Divider(), 3.0f * k, 1.0f, ImDrawFlags_None);
            ImGui::TextDisabled("Rmin %.1f · NEZ %.1f · Rmax %.1f · Raero %.1f km",
                                static_cast<double>(w.rMinM) * 1e-3, static_cast<double>(w.rNeM) * 1e-3,
                                static_cast<double>(w.rMaxM) * 1e-3, static_cast<double>(w.rAeroM) * 1e-3);
        }
        if ((w.flags & ipc::kTactWeaponHasLcos) != 0u) {
            ImGui::TextDisabled("机炮 LCOS: 初速 %.0f m/s", static_cast<double>(w.gunMuzzleSpeedMs));
        }
        if ((w.flags & ipc::kTactWeaponHasCcip) != 0u) {
            ImGui::TextDisabled("炸弹 CCIP 落点预测已激活");
        }
        ImGui::Separator();
    } else {
        ImGui::TextDisabled("火控解算: 待机（未锁定有效交战目标）");
    }

    // 2. SMS Mounted Store Pills & Gun Magazine
    if (ownSmsCg_) {
        const auto& s = *ownSmsCg_;
        ImDrawList* sdl = ImGui::GetWindowDrawList();
        const float availW = std::max(80.0f, ImGui::GetContentRegionAvail().x);
        const ImVec2 startP = ImGui::GetCursorScreenPos();
        const float txtH = ImGui::GetTextLineHeight();
        const float tagH = std::round(txtH + 5.0f * k);
        const float tagGapX = std::round(5.0f * k);
        const float tagGapY = std::round(4.0f * k);
        float tx = startP.x;
        float ty = startP.y;

        struct StoreTag { const char* name; unsigned count; };
        const StoreTag tags[4] = {
            {"空空弹", static_cast<unsigned>(s.aamReadyCount)},
            {"空面弹", static_cast<unsigned>(s.agmReadyCount)},
            {"航弹", static_cast<unsigned>(s.bombReadyCount)},
            {"副油箱", static_cast<unsigned>(s.tankCount)},
        };
        for (const auto& tg : tags) {
            char numBuf[16];
            std::snprintf(numBuf, sizeof numBuf, "%u", tg.count);
            const ImVec2 lSz = ImGui::CalcTextSize(tg.name);
            const ImVec2 nSz = ImGui::CalcTextSize(numBuf);
            const float tw = std::round(lSz.x + 5.0f * k + nSz.x + 12.0f * k);
            if (tx > startP.x && tx + tw > startP.x + availW) {
                tx = startP.x;
                ty += tagH + tagGapY;
            }
            sdl->AddRectFilled(ImVec2(tx, ty), ImVec2(tx + tw, ty + tagH), palette::p2Card(), 4.0f * k);
            sdl->AddRect(ImVec2(tx, ty), ImVec2(tx + tw, ty + tagH), palette::p2Divider(), 4.0f * k, 1.0f, ImDrawFlags_None);
            sdl->AddText(ImVec2(tx + 6.0f * k, ty + (tagH - txtH) * 0.5f), colour(148, 163, 184, 255), tg.name);
            sdl->AddText(ImVec2(tx + 6.0f * k + lSz.x + 5.0f * k, ty + (tagH - txtH) * 0.5f),
                         tg.count > 0u ? colour(125, 211, 252, 255) : colour(203, 213, 225, 255), numBuf);
            tx += tw + tagGapX;
        }
        if (s.bayOpenMask != 0u) {
            const char* bayLbl = "弹舱开";
            const ImVec2 bSz = ImGui::CalcTextSize(bayLbl);
            const float tw = std::round(bSz.x + 12.0f * k);
            if (tx > startP.x && tx + tw > startP.x + availW) {
                tx = startP.x;
                ty += tagH + tagGapY;
            }
            sdl->AddRectFilled(ImVec2(tx, ty), ImVec2(tx + tw, ty + tagH), colour(43, 33, 14, 255), 4.0f * k);
            sdl->AddRect(ImVec2(tx, ty), ImVec2(tx + tw, ty + tagH), colour(110, 82, 27, 255), 4.0f * k, 1.0f, ImDrawFlags_None);
            sdl->AddText(ImVec2(tx + 6.0f * k, ty + (tagH - txtH) * 0.5f), colour(253, 230, 138, 255), bayLbl);
        }
        ImGui::Dummy(ImVec2(availW, (ty - startP.y) + tagH + 3.0f * k));

        if ((s.flags & ipc::kAvSmsHasGun) != 0u && s.gunRoundsCapacity > 0u) {
            const float frac = std::clamp(static_cast<float>(s.gunRoundsRemaining) / static_cast<float>(s.gunRoundsCapacity), 0.0f, 1.0f);
            const float barW = std::max(60.0f, ImGui::GetContentRegionAvail().x);
            const float barH = std::max(std::round(18.0f * k), std::round(txtH + 5.0f * k));
            const ImVec2 g0 = ImGui::GetCursorScreenPos();
            const ImVec2 g1(g0.x + barW, g0.y + barH);
            ImGui::InvisibleButton("##inline_gun_bar", ImVec2(barW, barH));
            ImDrawList* gdl = ImGui::GetWindowDrawList();
            const float rad = 4.0f * k;
            gdl->AddRectFilled(g0, g1, palette::p2Base(), rad);
            if (frac > 0.005f) {
                const float fillW = std::max(4.0f * k, barW * frac);
                const ImVec2 f1(std::min(g1.x, g0.x + fillW), g1.y);
                gdl->AddRectFilled(g0, f1, colour(84, 64, 22, 255), rad);
                gdl->AddRectFilled(ImVec2(g0.x + 1.0f, g0.y + 1.0f),
                                   ImVec2(std::max(g0.x + 2.0f, f1.x - 1.0f), g0.y + 3.0f),
                                   colour(234, 179, 8, 255), 1.0f);
            }
            gdl->AddRect(g0, g1, palette::p2Divider(), rad, 1.0f, ImDrawFlags_None);
            const float textY = g0.y + (barH - txtH) * 0.5f;
            gdl->AddText(ImVec2(g0.x + 8.0f * k, textY), colour(203, 213, 225, 255), "航炮余弹");
            char roundsBuf[36];
            std::snprintf(roundsBuf, sizeof roundsBuf, "%u / %u 发",
                          static_cast<unsigned>(s.gunRoundsRemaining), static_cast<unsigned>(s.gunRoundsCapacity));
            const ImVec2 rSz = ImGui::CalcTextSize(roundsBuf);
            gdl->AddText(ImVec2(g1.x - 8.0f * k - rSz.x, textY), colour(241, 245, 249, 255), roundsBuf);
        }
    }

    // 3. Detailed Pylon Station Table from Live MissionRecord
    if (missionValid_ && ownMission_ && ownMission_->storeCount > 0u) {
        ImGui::Separator();
        if (ImGui::BeginTable("##inline_sms_pylons", 3,
                              ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("挂点", ImGuiTableColumnFlags_WidthFixed, 40.0f * k);
            ImGui::TableSetupColumn("挂载名称", ImGuiTableColumnFlags_WidthStretch, 1.0f);
            ImGui::TableSetupColumn("状态", ImGuiTableColumnFlags_WidthFixed, 56.0f * k);
            ImGui::TableHeadersRow();
            for (std::uint32_t i = 0; i < ownMission_->storeCount && i < ipc::kMissionStores; ++i) {
                const auto& st = ownMission_->stores[i];
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::TextDisabled("#%u", static_cast<unsigned>(st.station));
                ImGui::TableSetColumnIndex(1);
                const bool gone = (st.status == 4 || st.status == 5 || st.status == 7);
                if (gone) ImGui::TextDisabled("%s", st.mnemonic[0] ? st.mnemonic : "--");
                else ImGui::Text("%s", st.mnemonic[0] ? st.mnemonic : "--");
                ImGui::TableSetColumnIndex(2);
                const char* stLbl = (st.status == 2) ? "待发" : (st.status == 1) ? "在架" : (gone ? "已离架" : "锁定");
                ImGui::TextColored(st.status == 2 ? tint(0.32f, 0.94f, 0.56f)
                                   : gone         ? tint(0.45f, 0.52f, 0.62f)
                                                  : tint(0.84f, 0.90f, 0.96f),
                                   "%s", stLbl);
            }
            ImGui::EndTable();
        }
    } else if (!ownSmsCg_) {
        ImGui::TextDisabled("本平台当前无挂点武器数据");
    }
}

void AvionicsMfdGui::drawInlineDatalinkC2Body(float fontScale) const {
    const float k = uiScale() * std::clamp(fontScale, 0.75f, 1.35f);
    if (!activeSession_ || !hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }

    int link16Count = 0, c2Count = 0, iffCount = 0;
    bool hasPnt = false, pntJammed = false, pntLocked = false;
    double pntErrM = 0.0;
    for (const auto& l : ownLinks_) {
        const auto kind = static_cast<ipc::TacticalLinkKindV1>(l.kind);
        if (kind == ipc::TacticalLinkKindV1::Link16Dms) ++link16Count;
        else if (kind == ipc::TacticalLinkKindV1::C2Consent) ++c2Count;
        else if (kind == ipc::TacticalLinkKindV1::Mode5IffInterrogate || kind == ipc::TacticalLinkKindV1::Mode5IffReply) ++iffCount;
        else if (kind == ipc::TacticalLinkKindV1::PntGnssDrift) {
            hasPnt = true;
            pntJammed = (l.flags & ipc::kTactLinkJammed) != 0u;
            pntLocked = (l.flags & ipc::kTactLinkGnssLocked) != 0u;
            pntErrM = static_cast<double>(l.param);
        }
    }

    ImGui::Text("Link 16: %d 帧 · C2: %d · Mode 5 IFF: %d", link16Count, c2Count, iffCount);
    if (hasPnt) {
        ImGui::TextColored(pntJammed ? warningText() : tint(0.36f, 0.94f, 0.58f),
                           pntJammed ? "PNT/GNSS 受干扰 · 漂移 %.0f m" : (pntLocked ? "PNT/GNSS 锁星正常 (%.1f m)" : "惯导推算 · 漂移 %.0f m"),
                           pntErrM);
    } else {
        ImGui::TextDisabled("PNT/GNSS: 本机惯导/卫导标称正常");
    }

    if (ownSmsCg_ && (ownSmsCg_->flags & ipc::kAvSmsC2Pending) != 0u && ownSmsCg_->c2PendingCount > 0u) {
        ImGui::PushStyleColor(ImGuiCol_Text, tint(1.0f, 0.88f, 0.34f));
        ImGui::TextWrapped("C2 待授权 (%u): %s", static_cast<unsigned>(ownSmsCg_->c2PendingCount),
                           ownSmsCg_->c2Banner[0] ? ownSmsCg_->c2Banner : "ROLE_QB 武器释放许可请求");
        ImGui::PopStyleColor();
    }

    ImGui::Separator();
    ImGui::TextDisabled("友链节点 (%zu) · 融合/雷达航迹 (%u)",
                        ownPeers_.size(),
                        (fusionValid_ && ownFusion_) ? static_cast<unsigned>(ownFusion_->count)
                                                     : static_cast<unsigned>(ownRadarTracks_.size()));

    if (fusionValid_ && ownFusion_ && ownFusion_->count > 0u) {
        if (ImGui::BeginTable("##inline_dl_fusion", 4,
                              ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("航迹", ImGuiTableColumnFlags_WidthFixed, 44.0f * k);
            ImGui::TableSetupColumn("属性", ImGuiTableColumnFlags_WidthFixed, 44.0f * k);
            ImGui::TableSetupColumn("距离", ImGuiTableColumnFlags_WidthStretch, 1.0f);
            ImGui::TableSetupColumn("1σ 精度", ImGuiTableColumnFlags_WidthFixed, 64.0f * k);
            ImGui::TableHeadersRow();
            for (std::uint32_t i = 0; i < ownFusion_->count && i < 6u; ++i) {
                const auto& fe = ownFusion_->entities[i];
                if (fe.state >= 2u) continue;
                double eM = 0.0, nM = 0.0;
                ecefDeltaToLocalEn(ownState_, fe.stateEcef, eM, nM);
                const double rngKm = std::hypot(eM, nM) * 1e-3;
                const double sigM = std::sqrt(std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[7] + fe.covarianceEcef[14]));
                const char* idLbl = (fe.identityKnown == 1u && fe.standardIdentity == 2u) ? "友方"
                                  : (fe.identityKnown == 1u && fe.standardIdentity == 3u) ? "敌方"
                                                                                          : "未知";
                const ImVec4 idCol = (fe.identityKnown == 1u && fe.standardIdentity == 2u) ? tint(0.32f, 0.92f, 0.66f)
                                   : (fe.identityKnown == 1u && fe.standardIdentity == 3u) ? tint(1.0f, 0.44f, 0.44f)
                                                                                           : tint(0.98f, 0.80f, 0.34f);
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::Text("T%llu", static_cast<unsigned long long>(fe.id));
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(idCol, "%s", idLbl);
                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%.1f km", rngKm);
                ImGui::TableSetColumnIndex(3);
                ImGui::TextDisabled("±%.0f m", sigM);
            }
            ImGui::EndTable();
        }
    } else if (!ownPeers_.empty()) {
        if (ImGui::BeginTable("##inline_dl_peers", 3,
                              ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("友机呼号", ImGuiTableColumnFlags_WidthStretch, 1.0f);
            ImGui::TableSetupColumn("角色", ImGuiTableColumnFlags_WidthFixed, 44.0f * k);
            ImGui::TableSetupColumn("间距", ImGuiTableColumnFlags_WidthFixed, 64.0f * k);
            ImGui::TableHeadersRow();
            for (std::size_t i = 0; i < std::min<std::size_t>(ownPeers_.size(), 6u); ++i) {
                const auto& p = ownPeers_[i];
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                ImGui::Text("%s", p.name.empty() ? "友机" : p.name.c_str());
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(p.isC2 ? tint(1.0f, 0.82f, 0.32f) : tint(0.36f, 0.84f, 0.98f),
                                   p.isC2 ? "C2" : "L16");
                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%.1f km", std::hypot(p.relEastM, p.relNorthM) * 1e-3);
            }
            ImGui::EndTable();
        }
    } else {
        ImGui::TextDisabled("当前未建立协同数据链或融合航迹");
    }
}

} // namespace fsim::ui
