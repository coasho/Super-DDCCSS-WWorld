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
    historySlot_ = -1;
    historyName_.clear();
    lastSampleSimTimeS_ = -1.0;
    runningMinCpaM_ = -1.0f;
    telemetryHistory_.clear();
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

    // Record real-telemetry curve sample (5 Hz rolling ring buffer, strictly reset on entity switch or replay backward seek).
    if (historySlot_ != slot || historyName_ != name ||
        (lastSampleSimTimeS_ >= 0.0 && simTime + 0.5 < lastSampleSimTimeS_)) {
        historySlot_ = slot;
        historyName_ = name;
        lastSampleSimTimeS_ = -1.0;
        runningMinCpaM_ = -1.0f;
        telemetryHistory_.clear();
    }
    if (std::isfinite(simTime) && (lastSampleSimTimeS_ < 0.0 || (simTime - lastSampleSimTimeS_) >= 0.18)) {
        lastSampleSimTimeS_ = simTime;
        TelemetryCurveSample smp{};
        smp.simTimeS = simTime;
        smp.mach = static_cast<float>(std::isfinite(ownState_.mach) ? std::max(0.0, ownState_.mach) : 0.0);
        smp.altKm = static_cast<float>(std::isfinite(ownState_.altitudeMslM) ? (ownState_.altitudeMslM * 0.001) : 0.0);
        smp.loadG = static_cast<float>(std::isfinite(ownState_.loadFactor) ? ownState_.loadFactor : 1.0);

        // Best own-radar track slant range, closing speed, and peak SNR (strictly own sensor wire telemetry!)
        float bestRangeM = -1.0f;
        float bestCloseMs = 0.0f;
        float peakSnrDb = 0.0f;
        for (const auto& tr : ownRadarTracks_) {
            if ((tr.flags & ipc::kTactTrackFalseTarget) != 0u) continue;
            if (tr.snrDb > peakSnrDb) peakSnrDb = tr.snrDb;
            if (tr.rangeM > 1.0f && (bestRangeM < 0.0f || tr.rangeM < bestRangeM)) {
                bestRangeM = tr.rangeM;
                bestCloseMs = -tr.rangeRateMs; // positive = closing
            }
        }
        // In Referee Truth view, also allow live closest hostile/weapon CPA distance readout (NEVER leaked in Agent Fog-of-War!).
        const bool fogOfWar = controls_ && controls_->fogOfWarMode.load(std::memory_order_relaxed) ==
                                               static_cast<int>(FogOfWarMode::AgentFogOfWar);
        if (!fogOfWar && allStates && alive && meta) {
            const auto ownSide = world::TacticalVolumes::inferSide(name);
            double minHostileM = 1e9;
            double minHostileCloseMs = 0.0;
            const double* Ro = ownState_.rotationBodyToEcef;
            const double ownVel[3] = {
                Ro[0] * ownState_.velocityBodyMs[0] + Ro[1] * ownState_.velocityBodyMs[1] + Ro[2] * ownState_.velocityBodyMs[2],
                Ro[3] * ownState_.velocityBodyMs[0] + Ro[4] * ownState_.velocityBodyMs[1] + Ro[5] * ownState_.velocityBodyMs[2],
                Ro[6] * ownState_.velocityBodyMs[0] + Ro[7] * ownState_.velocityBodyMs[1] + Ro[8] * ownState_.velocityBodyMs[2],
            };
            const std::size_t n = std::min(allStates->size(), alive->size());
            for (std::size_t i = 0; i < n; ++i) {
                if (static_cast<int>(i) == slot || !(*alive)[i]) continue;
                const std::string otherName = (i < meta->size()) ? (*meta)[i].name : std::string();
                const auto oSide = world::TacticalVolumes::inferSide(otherName);
                if (ownSide != world::TacticalVolumes::Side::Neutral && oSide == ownSide) continue;
                const auto& os = (*allStates)[i];
                const double dx = os.positionEcef[0] - ownState_.positionEcef[0];
                const double dy = os.positionEcef[1] - ownState_.positionEcef[1];
                const double dz = os.positionEcef[2] - ownState_.positionEcef[2];
                const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (d > 1.0 && d < minHostileM) {
                    minHostileM = d;
                    const double* R2 = os.rotationBodyToEcef;
                    const double oVel[3] = {
                        R2[0] * os.velocityBodyMs[0] + R2[1] * os.velocityBodyMs[1] + R2[2] * os.velocityBodyMs[2],
                        R2[3] * os.velocityBodyMs[0] + R2[4] * os.velocityBodyMs[1] + R2[5] * os.velocityBodyMs[2],
                        R2[6] * os.velocityBodyMs[0] + R2[7] * os.velocityBodyMs[1] + R2[8] * os.velocityBodyMs[2],
                    };
                    minHostileCloseMs = -((oVel[0] - ownVel[0]) * dx + (oVel[1] - ownVel[1]) * dy + (oVel[2] - ownVel[2]) * dz) / d;
                }
            }
            if (minHostileM < 250000.0) {
                if (bestRangeM < 0.0f) {
                    bestRangeM = static_cast<float>(minHostileM);
                    bestCloseMs = static_cast<float>(minHostileCloseMs);
                }
                if (runningMinCpaM_ < 0.0f || static_cast<float>(minHostileM) < runningMinCpaM_) {
                    runningMinCpaM_ = static_cast<float>(minHostileM);
                }
                smp.cpaMinM = runningMinCpaM_;
            }
        }
        smp.targetRangeKm = (bestRangeM >= 0.0f) ? (bestRangeM * 0.001f) : -1.0f;
        smp.closingMs = bestCloseMs;
        smp.radarSnrDb = peakSnrDb;
        if (ownSmsCg_ && ownSmsCg_->fuelCapacityKg > 1.0f) {
            smp.fuelPct = std::clamp(100.0f * ownSmsCg_->fuelKg / ownSmsCg_->fuelCapacityKg, 0.0f, 100.0f);
        } else if (ownState_.fuelKg > 0.0) {
            smp.fuelPct = static_cast<float>(std::clamp(ownState_.fuelKg * 0.01, 0.0, 100.0));
        }
        if (telemetryHistory_.size() >= kMaxCurveSamples) {
            telemetryHistory_.pop_front();
        }
        telemetryHistory_.push_back(smp);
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
            const double fePos[3] = {fe.stateEcef[0], fe.stateEcef[2], fe.stateEcef[4]};
            ecefDeltaToLocalEn(ownState_, fePos, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const double varPos = std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[14] + fe.covarianceEcef[28]);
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
            const double fePos[3] = {fe.stateEcef[0], fe.stateEcef[2], fe.stateEcef[4]};
            ecefDeltaToLocalEn(ownState_, fePos, eM, nM);
            const ImVec2 pt = projectRel(eM, nM);
            const double varPos = std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[14] + fe.covarianceEcef[28]);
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

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float totalW = std::max(140.0f, avail.x);
    const float totalH = std::max(130.0f * k, avail.y - 2.0f * k);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + totalW, p0.y + totalH);
    ImGui::InvisibleButton("##inline_sms_glass", ImVec2(totalW, totalH));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    constexpr float kPiF = 3.14159265f;
    const float txtH = ImGui::GetTextLineHeight();
    const float pad = 6.0f * k;

    const float botH = std::clamp(totalH * 0.40f, 48.0f * k, 72.0f * k);
    const float topH = std::max(68.0f * k, totalH - botH - 5.0f * k);

    // 1. Top Panel: Vector Fighter Wing/Fuselage SMS Stores Pylon Schematic
    const ImVec2 s0 = p0;
    const ImVec2 s1(p1.x, p0.y + topH);
    dl->AddRectFilled(s0, s1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(s0, s1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    // Header badges inside top card
    if (ownSmsCg_) {
        const auto& sms = *ownSmsCg_;
        char hdr[80];
        std::snprintf(hdr, sizeof hdr, "空空 %u · 空面 %u · 航弹 %u · 副油箱 %u",
                      static_cast<unsigned>(sms.aamReadyCount),
                      static_cast<unsigned>(sms.agmReadyCount),
                      static_cast<unsigned>(sms.bombReadyCount),
                      static_cast<unsigned>(sms.tankCount));
        dl->AddText(ImVec2(s0.x + pad, s0.y + 3.0f * k), colour(186, 214, 236, 245), hdr);
        if (sms.bayOpenMask != 0u) {
            const char* bayTxt = "弹舱开启";
            const ImVec2 bsz = ImGui::CalcTextSize(bayTxt);
            const ImVec2 b0(s1.x - pad - bsz.x - 8.0f * k, s0.y + 2.0f * k);
            const ImVec2 b1(s1.x - pad, s0.y + txtH + 4.0f * k);
            dl->AddRectFilled(b0, b1, colour(78, 52, 14, 240), 3.0f * k);
            dl->AddRect(b0, b1, colour(245, 178, 42, 235), 3.0f * k, 1.0f, ImDrawFlags_None);
            dl->AddText(ImVec2(b0.x + 4.0f * k, b0.y + 1.0f * k), colour(254, 230, 138, 255), bayTxt);
        }
    } else {
        dl->AddText(ImVec2(s0.x + pad, s0.y + 3.0f * k), colour(148, 163, 184, 220), "外挂管理系统 SMS");
    }

    // Sleek wing-planform silhouette with live pylon store icons
    const float diagTop = s0.y + txtH + 6.0f * k;
    const float diagH = std::max(36.0f * k, s1.y - diagTop - 4.0f * k);
    const ImVec2 sc((s0.x + s1.x) * 0.5f, diagTop + diagH * 0.44f);
    const float halfSpan = std::min((s1.x - s0.x) * 0.43f, diagH * 1.85f);
    const float noseY = diagTop + 3.0f * k;
    const float wingY = sc.y + diagH * 0.04f;
    const float tailY = s1.y - 6.0f * k;
    const ImVec2 wingOutline[9] = {
        {sc.x,                    noseY},
        {sc.x + halfSpan * 0.14f, wingY - diagH * 0.18f},
        {sc.x + halfSpan,         wingY + diagH * 0.04f},
        {sc.x + halfSpan,         wingY + diagH * 0.16f},
        {sc.x + halfSpan * 0.16f, tailY},
        {sc.x - halfSpan * 0.16f, tailY},
        {sc.x - halfSpan,         wingY + diagH * 0.16f},
        {sc.x - halfSpan,         wingY + diagH * 0.04f},
        {sc.x - halfSpan * 0.14f, wingY - diagH * 0.18f},
    };
    dl->AddConvexPolyFilled(wingOutline, 9, colour(18, 28, 42, 160));
    dl->AddPolyline(wingOutline, 9, colour(94, 136, 174, 200), 1.3f * k, ImDrawFlags_Closed);

    const std::uint32_t storeN = (missionValid_ && ownMission_)
                                     ? std::min<std::uint32_t>(ownMission_->storeCount, std::min<std::uint32_t>(ipc::kMissionStores, 11u))
                                     : 0u;
    if (storeN > 0u) {
        const float spanStart = sc.x - halfSpan * 0.92f;
        const float spanWidth = halfSpan * 1.84f;
        for (std::uint32_t i = 0; i < storeN; ++i) {
            const auto& st = ownMission_->stores[i];
            const float u = (storeN == 1u) ? 0.5f : (static_cast<float>(i) / static_cast<float>(storeN - 1u));
            const float px = spanStart + u * spanWidth;
            const float distC = std::abs(u - 0.5f) * 2.0f; // 0 center .. 1 wingtip
            const float py = wingY + distC * (diagH * 0.10f);
            const bool gone = (st.status == 4 || st.status == 5 || st.status == 7);
            const bool ready = (st.status == 2);
            const ImU32 mCol = ready ? colour(52, 236, 134, 255)
                             : gone  ? colour(71, 85, 105, 145)
                                     : colour(56, 189, 248, 240);

            // Pylon tick + mini missile/store silhouette
            dl->AddLine(ImVec2(px, py - 4.0f * k), ImVec2(px, py + 2.0f * k), colour(120, 148, 176, 180), 1.2f * k);
            const float mLen = 13.0f * k;
            const float mHalfW = 2.1f * k;
            if (gone) {
                dl->AddRect(ImVec2(px - mHalfW, py + 2.0f * k), ImVec2(px + mHalfW, py + 2.0f * k + mLen), mCol, 1.0f * k, 1.0f, ImDrawFlags_None);
            } else {
                // Nose cone + cylindrical missile body + tail fins
                dl->AddTriangleFilled(ImVec2(px, py - 1.5f * k), ImVec2(px - mHalfW, py + 2.5f * k), ImVec2(px + mHalfW, py + 2.5f * k), mCol);
                dl->AddRectFilled(ImVec2(px - mHalfW, py + 2.5f * k), ImVec2(px + mHalfW, py + 2.5f * k + mLen * 0.78f), mCol, 0.5f);
                dl->AddLine(ImVec2(px - mHalfW * 1.9f, py + 2.5f * k + mLen * 0.72f),
                            ImVec2(px + mHalfW * 1.9f, py + 2.5f * k + mLen * 0.72f), mCol, 1.4f * k);
                if (ready) {
                    dl->AddRect(ImVec2(px - mHalfW - 2.5f * k, py - 3.0f * k),
                                ImVec2(px + mHalfW + 2.5f * k, py + 3.5f * k + mLen * 0.85f),
                                colour(52, 236, 134, 210), 2.0f * k, 1.2f, ImDrawFlags_None);
                }
            }
            // Compact pylon label (auto-abbreviate when spacing is tight so labels never collide)
            const float pylonSpacing = (storeN > 1u) ? (spanWidth / static_cast<float>(storeN - 1u)) : spanWidth;
            if (pylonSpacing >= 18.0f * k || (i % 2u == 0u) || ready) {
                char shortTag[8];
                if (pylonSpacing >= 34.0f * k && st.mnemonic[0]) {
                    std::snprintf(shortTag, sizeof shortTag, "%.5s", st.mnemonic);
                } else {
                    std::snprintf(shortTag, sizeof shortTag, "#%u", static_cast<unsigned>(st.station));
                }
                const ImVec2 lsz = ImGui::CalcTextSize(shortTag);
                dl->AddText(ImVec2(px - lsz.x * 0.5f, std::min(s1.y - txtH - 1.0f * k, py + mLen + 3.0f * k)),
                            gone ? colour(94, 108, 126, 165) : (ready ? colour(110, 248, 178, 250) : colour(186, 210, 232, 225)),
                            shortTag);
            }
        }
    } else {
        const char* cleanTxt = "洁净构型 / 无外挂武器";
        const ImVec2 csz = ImGui::CalcTextSize(cleanTxt);
        dl->AddText(ImVec2(sc.x - csz.x * 0.5f, s1.y - txtH - 4.0f * k), colour(120, 144, 170, 210), cleanTxt);
    }

    // 2. Bottom Split: Left = DLZ Fire-Control Shoot-Cue Gauge, Right = Rotary Gun Ammo Drum Ring
    const float gunBoxW = std::clamp(totalW * 0.34f, 68.0f * k, 106.0f * k);
    const ImVec2 d0(p0.x, s1.y + 5.0f * k);
    const ImVec2 d1(p1.x - gunBoxW - 5.0f * k, p1.y);
    dl->AddRectFilled(d0, d1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(d0, d1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    const bool hasDlz = !ownWeapons_.empty() &&
                        ((ownWeapons_[0].flags & ipc::kTactWeaponHasDlz) != 0u && ownWeapons_[0].rMaxM > 100.0f);
    if (hasDlz) {
        const auto& w = ownWeapons_[0];
        const bool inNez = (w.flags & ipc::kTactWeaponInNez) != 0u;
        char wHdr[48];
        std::snprintf(wHdr, sizeof wHdr, "%s %s", w.storeName[0] ? w.storeName : "火控", inNez ? "SHOOT" : "DLZ");
        dl->AddText(ImVec2(d0.x + pad, d0.y + 3.0f * k),
                    inNez ? colour(52, 236, 134, 255) : colour(250, 204, 21, 245), wHdr);
        const float bx0 = d0.x + pad;
        const float bx1 = d1.x - pad;
        const float bw = std::max(30.0f, bx1 - bx0);
        const float by0 = d0.y + txtH + 6.0f * k;
        const float by1 = std::min(d1.y - txtH - 4.0f * k, by0 + 14.0f * k);
        const double span = std::max({static_cast<double>(w.rAeroM), static_cast<double>(w.rMaxM), 1000.0});
        auto xOf = [&](double m) { return bx0 + static_cast<float>(std::clamp(m / span, 0.0, 1.0)) * bw; };
        dl->AddRectFilled(ImVec2(bx0, by0), ImVec2(bx1, by1), colour(22, 32, 46, 245), 3.0f * k);
        dl->AddRectFilled(ImVec2(bx0, by0), ImVec2(xOf(w.rMinM), by1), colour(224, 62, 68, 210), 3.0f * k);
        dl->AddRectFilled(ImVec2(xOf(w.rMinM), by0), ImVec2(xOf(w.rNeM), by1), colour(36, 218, 126, 230));
        dl->AddRectFilled(ImVec2(xOf(w.rNeM), by0), ImVec2(xOf(w.rMaxM), by1), colour(242, 184, 42, 195));
        if (!ownRadars_.empty() && (ownRadars_[0].flags & ipc::kTactRadarHasTarget) != 0u) {
            const float tx = xOf(ownRadars_[0].targetRangeM);
            const float cy = (by0 + by1) * 0.5f;
            dl->AddQuadFilled(ImVec2(tx, by0 - 2.5f * k), ImVec2(tx + 4.5f * k, cy),
                              ImVec2(tx, by1 + 2.5f * k), ImVec2(tx - 4.5f * k, cy), colour(255, 255, 255, 255));
        }
        dl->AddRect(ImVec2(bx0, by0), ImVec2(bx1, by1), palette::p2Divider(), 3.0f * k, 1.0f, ImDrawFlags_None);
        char rngLbl[56];
        std::snprintf(rngLbl, sizeof rngLbl, "NEZ %.0f · Rmax %.0f km",
                      static_cast<double>(w.rNeM) * 1e-3, static_cast<double>(w.rMaxM) * 1e-3);
        dl->AddText(ImVec2(bx0, d1.y - txtH - 2.0f * k), colour(148, 176, 204, 235), rngLbl);
    } else {
        dl->AddText(ImVec2(d0.x + pad, d0.y + 4.0f * k), colour(148, 163, 184, 235), "DLZ 射程包线");
        const float bx0 = d0.x + pad, bx1 = d1.x - pad;
        const float by0 = d0.y + txtH + 8.0f * k;
        dl->AddRectFilled(ImVec2(bx0, by0), ImVec2(bx1, by0 + 10.0f * k), colour(20, 30, 44, 230), 3.0f * k);
        dl->AddText(ImVec2(bx0, d1.y - txtH - 3.0f * k), colour(110, 130, 152, 220), "未锁定目标 · 待机");
    }

    // Circular Rotary Gun Drum Ring
    const ImVec2 g0(d1.x + 5.0f * k, d0.y);
    const ImVec2 g1 = p1;
    dl->AddRectFilled(g0, g1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(g0, g1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    const bool hasGun = ownSmsCg_ && (ownSmsCg_->flags & ipc::kAvSmsHasGun) != 0u && ownSmsCg_->gunRoundsCapacity > 0u;
    const float gRad = std::clamp(std::min((g1.x - g0.x) * 0.30f, (g1.y - g0.y - txtH - 6.0f * k) * 0.44f), 11.0f * k, 22.0f * k);
    const ImVec2 gc((g0.x + g1.x) * 0.5f, g0.y + gRad + 4.0f * k);
    const float gFrac = hasGun ? std::clamp(static_cast<float>(ownSmsCg_->gunRoundsRemaining) / static_cast<float>(ownSmsCg_->gunRoundsCapacity), 0.0f, 1.0f) : 0.0f;
    dl->AddCircle(gc, gRad, colour(28, 40, 56, 235), 24, 4.0f * k);
    if (gFrac > 0.01f) {
        dl->PathClear();
        dl->PathArcTo(gc, gRad, -kPiF * 0.5f, -kPiF * 0.5f + 2.0f * kPiF * gFrac, 28);
        dl->PathStroke(gFrac > 0.25f ? colour(245, 192, 42, 250) : colour(248, 86, 86, 250), ImDrawFlags_None, 4.2f * k);
    }
    char gTxt[16];
    if (hasGun) std::snprintf(gTxt, sizeof gTxt, "%u", static_cast<unsigned>(ownSmsCg_->gunRoundsRemaining));
    else std::snprintf(gTxt, sizeof gTxt, "无炮");
    const ImVec2 gsz = ImGui::CalcTextSize(gTxt);
    dl->AddText(ImVec2(gc.x - gsz.x * 0.5f, gc.y - gsz.y * 0.5f), hasGun ? colour(254, 240, 180, 255) : colour(110, 128, 148, 210), gTxt);
    const char* gSub = "航炮";
    const ImVec2 gssz = ImGui::CalcTextSize(gSub);
    dl->AddText(ImVec2(gc.x - gssz.x * 0.5f, g1.y - txtH - 1.0f * k), colour(148, 163, 184, 220), gSub);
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

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float totalW = std::max(140.0f, avail.x);
    const float totalH = std::max(126.0f * k, avail.y - 2.0f * k);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + totalW, p0.y + totalH);
    ImGui::InvisibleButton("##inline_dl_mesh", ImVec2(totalW, totalH));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float txtH = ImGui::GetTextLineHeight();
    const float pad = 6.0f * k;

    const bool hasC2Banner = ownSmsCg_ && (ownSmsCg_->flags & ipc::kAvSmsC2Pending) != 0u && ownSmsCg_->c2PendingCount > 0u;
    const float stripH = (hasC2Banner ? 40.0f : 26.0f) * k;
    const float mapH = std::max(74.0f * k, totalH - stripH - 5.0f * k);

    // 1. Live Link-16 & Fused Picture Network Topology Canvas
    const ImVec2 m0 = p0;
    const ImVec2 m1(p1.x, p0.y + mapH);
    dl->AddRectFilled(m0, m1, colour(7, 12, 20, 255), 5.0f * k);
    dl->PushClipRect(m0, m1, true);

    const ImVec2 mc((m0.x + m1.x) * 0.5f, (m0.y + m1.y) * 0.52f);
    const float mapRad = std::max(24.0f * k, std::min((m1.x - m0.x) * 0.44f, (m1.y - m0.y) * 0.42f));

    // Auto-scale scope radius to encompass peers & fused tracks cleanly (20..160 km)
    double maxDistM = 20000.0;
    for (const auto& peer : ownPeers_) {
        maxDistM = std::max(maxDistM, std::hypot(peer.relEastM, peer.relNorthM) * 1.18);
    }
    if (fusionValid_ && ownFusion_) {
        for (std::uint32_t i = 0; i < ownFusion_->count && i < 12u; ++i) {
            const auto& fe = ownFusion_->entities[i];
            if (fe.state >= 2u) continue;
            double eM = 0.0, nM = 0.0;
            const double fePos[3] = {fe.stateEcef[0], fe.stateEcef[2], fe.stateEcef[4]};
            ecefDeltaToLocalEn(ownState_, fePos, eM, nM);
            maxDistM = std::max(maxDistM, std::hypot(eM, nM) * 1.15);
        }
    }
    const double scaleM = std::clamp(maxDistM, 20000.0, 160000.0);
    auto toScreen = [&](double eM, double nM) -> ImVec2 {
        return ImVec2(mc.x + static_cast<float>((eM / scaleM) * mapRad),
                      mc.y - static_cast<float>((nM / scaleM) * mapRad));
    };

    // Subtle concentric range rings + crosshairs
    dl->AddCircle(mc, mapRad * 0.50f, colour(28, 46, 66, 155), 32, 1.0f);
    dl->AddCircle(mc, mapRad, colour(34, 58, 84, 185), 40, 1.0f);
    dl->AddLine(ImVec2(mc.x - mapRad, mc.y), ImVec2(mc.x + mapRad, mc.y), colour(24, 42, 62, 130), 1.0f);
    dl->AddLine(ImVec2(mc.x, mc.y - mapRad), ImVec2(mc.x, mc.y + mapRad), colour(24, 42, 62, 130), 1.0f);

    // Draw Peer Link-16 nodes & active RF mesh links to ownship
    for (std::size_t i = 0; i < std::min<std::size_t>(ownPeers_.size(), 10u); ++i) {
        const auto& peer = ownPeers_[i];
        const ImVec2 pt = toScreen(peer.relEastM, peer.relNorthM);
        const ImU32 linkCol = peer.isC2 ? colour(250, 204, 21, 165) : colour(56, 189, 248, 150);
        dl->AddLine(mc, pt, linkCol, peer.isC2 ? 1.6f * k : 1.1f * k);
        if (peer.isC2) {
            // AWACS / C2 gold diamond + surveillance ring
            const float rC2 = 4.8f * k;
            dl->AddQuadFilled(ImVec2(pt.x, pt.y - rC2), ImVec2(pt.x + rC2, pt.y),
                              ImVec2(pt.x, pt.y + rC2), ImVec2(pt.x - rC2, pt.y), colour(250, 204, 21, 250));
            dl->AddCircle(pt, rC2 + 3.0f * k, colour(250, 204, 21, 140), 16, 1.0f);
        } else {
            dl->AddCircleFilled(pt, 3.6f * k, colour(56, 189, 248, 245), 12);
        }
        if (!peer.name.empty()) {
            const char* lbl = peer.name.c_str();
            const char* tail = std::strrchr(lbl, '-');
            dl->AddText(ImVec2(pt.x + 5.0f * k, pt.y - txtH * 0.5f),
                        peer.isC2 ? colour(254, 230, 138, 245) : colour(165, 224, 252, 230),
                        tail ? (tail + 1) : lbl);
        }
    }

    // Draw Fused Tracks with 1-sigma uncertainty ellipses (hostile red diamonds / unknown amber squares)
    unsigned trackVisCount = 0u;
    if (fusionValid_ && ownFusion_) {
        for (std::uint32_t i = 0; i < ownFusion_->count && i < 12u; ++i) {
            const auto& fe = ownFusion_->entities[i];
            if (fe.state >= 2u) continue;
            double eM = 0.0, nM = 0.0;
            const double fePos[3] = {fe.stateEcef[0], fe.stateEcef[2], fe.stateEcef[4]};
            ecefDeltaToLocalEn(ownState_, fePos, eM, nM);
            const ImVec2 pt = toScreen(eM, nM);
            const double sigM = std::sqrt(std::max(0.0, fe.covarianceEcef[0] + fe.covarianceEcef[14] + fe.covarianceEcef[28]));
            const float sigPx = std::clamp(static_cast<float>((sigM / scaleM) * mapRad), 3.0f * k, 14.0f * k);
            const bool isHostile = (fe.identityKnown == 1u && fe.standardIdentity == 3u);
            const bool isFriendly = (fe.identityKnown == 1u && fe.standardIdentity == 2u);
            const ImU32 tCol = isHostile ? colour(255, 86, 86, 250)
                             : isFriendly ? colour(52, 232, 164, 240)
                                          : colour(250, 198, 46, 245);
            dl->AddCircle(pt, sigPx, (tCol & 0x00FFFFFFu) | 0x55000000u, 14, 1.0f);
            const float rT = 4.0f * k;
            if (isHostile) {
                dl->AddQuadFilled(ImVec2(pt.x, pt.y - rT), ImVec2(pt.x + rT, pt.y),
                                  ImVec2(pt.x, pt.y + rT), ImVec2(pt.x - rT, pt.y), tCol);
            } else if (isFriendly) {
                dl->AddCircleFilled(pt, rT * 0.85f, tCol, 12);
            } else {
                dl->AddRectFilled(ImVec2(pt.x - rT * 0.75f, pt.y - rT * 0.75f),
                                  ImVec2(pt.x + rT * 0.75f, pt.y + rT * 0.75f), tCol, 1.0f);
            }
            ++trackVisCount;
        }
    }

    // Ownship heading chevron at topology center
    const float hdg = static_cast<float>(ownState_.eulerRad[2]);
    const float sH = std::sin(hdg), cH = std::cos(hdg);
    auto rotOwn = [&](float x, float y) -> ImVec2 {
        return ImVec2(mc.x + x * cH + y * sH, mc.y - (-x * sH + y * cH));
    };
    dl->AddTriangleFilled(rotOwn(0.0f, 6.0f * k), rotOwn(-4.2f * k, -4.5f * k), rotOwn(4.2f * k, -4.5f * k),
                          colour(241, 248, 255, 255));

    // Corner range scale & node count overlays
    char scaleLbl[32];
    std::snprintf(scaleLbl, sizeof scaleLbl, "R %.0f km", scaleM * 1e-3);
    dl->AddText(ImVec2(m0.x + pad, m0.y + 3.0f * k), colour(125, 168, 204, 225), scaleLbl);
    char cntLbl[40];
    std::snprintf(cntLbl, sizeof cntLbl, "友链 %zu · 航迹 %u", ownPeers_.size(),
                  trackVisCount > 0u ? trackVisCount : static_cast<unsigned>(ownRadarTracks_.size()));
    const ImVec2 csz = ImGui::CalcTextSize(cntLbl);
    dl->AddText(ImVec2(m1.x - pad - csz.x, m0.y + 3.0f * k), colour(148, 186, 218, 230), cntLbl);

    dl->PopClipRect();
    dl->AddRect(m0, m1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    // 2. Bottom Status Strip: Link-16/C2/IFF LEDs + PNT Signal Bars + Pending C2 Consent Alert
    const ImVec2 b0(p0.x, m1.y + 5.0f * k);
    const ImVec2 b1 = p1;
    dl->AddRectFilled(b0, b1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(b0, b1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    auto drawLedPill = [&](float x, float y, const char* tag, bool active, ImU32 actCol) -> float {
        const ImVec2 tsz = ImGui::CalcTextSize(tag);
        const float w = tsz.x + 15.0f * k;
        const float h = txtH + 3.0f * k;
        dl->AddRectFilled(ImVec2(x, y), ImVec2(x + w, y + h), colour(18, 28, 42, 240), 3.0f * k);
        dl->AddCircleFilled(ImVec2(x + 6.0f * k, y + h * 0.5f), 2.6f * k, active ? actCol : colour(71, 85, 105, 180), 10);
        dl->AddText(ImVec2(x + 11.5f * k, y + 1.5f * k), active ? colour(232, 242, 252, 250) : colour(120, 136, 156, 210), tag);
        return x + w + 4.0f * k;
    };

    float lx = b0.x + pad;
    const float ly = b0.y + 4.0f * k;
    lx = drawLedPill(lx, ly, "L16", link16Count > 0 || !ownPeers_.empty(), colour(56, 189, 248, 255));
    lx = drawLedPill(lx, ly, "C2", c2Count > 0 || hasC2Banner, colour(250, 204, 21, 255));
    lx = drawLedPill(lx, ly, "IFF", iffCount > 0, colour(52, 232, 164, 255));

    // PNT / GNSS 4-bar signal meter on right side of bottom strip
    const int pntBars = pntJammed ? 1 : ((!hasPnt || pntLocked) ? 4 : 2);
    const ImU32 pntCol = pntJammed ? colour(255, 86, 82, 255)
                       : (!hasPnt || pntLocked) ? colour(52, 232, 164, 245)
                                                : colour(250, 198, 46, 245);
    char pntTxt[24];
    if (pntJammed) std::snprintf(pntTxt, sizeof pntTxt, "GNSS扰 %.0fm", pntErrM);
    else if (hasPnt) std::snprintf(pntTxt, sizeof pntTxt, "PNT %.0fm", pntErrM);
    else std::snprintf(pntTxt, sizeof pntTxt, "PNT正常");
    const ImVec2 psz = ImGui::CalcTextSize(pntTxt);
    const float barsW = 18.0f * k;
    const float px0 = b1.x - pad - psz.x - barsW - 4.0f * k;
    if (px0 > lx) {
        for (int bi = 0; bi < 4; ++bi) {
            const float bh = (4.0f + 2.5f * static_cast<float>(bi)) * k;
            const float bx = px0 + static_cast<float>(bi) * 4.2f * k;
            dl->AddRectFilled(ImVec2(bx, ly + txtH - bh + 2.0f * k), ImVec2(bx + 2.8f * k, ly + txtH + 2.0f * k),
                              bi < pntBars ? pntCol : colour(38, 52, 68, 200), 1.0f);
        }
        dl->AddText(ImVec2(px0 + barsW + 2.0f * k, ly + 1.5f * k), pntCol, pntTxt);
    }

    if (hasC2Banner) {
        char c2Buf[96];
        std::snprintf(c2Buf, sizeof c2Buf, "C2待授权(%u): %s", static_cast<unsigned>(ownSmsCg_->c2PendingCount),
                      ownSmsCg_->c2Banner[0] ? ownSmsCg_->c2Banner : "ROLE_QB 武器释放许可");
        dl->AddText(ImVec2(b0.x + pad, b1.y - txtH - 2.0f * k), colour(254, 224, 96, 255), c2Buf);
    }
}

void AvionicsMfdGui::drawInlineTelemetryCurvesBody(float fontScale) const {
    const float k = uiScale() * std::clamp(fontScale, 0.72f, 1.35f);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float w = std::max(160.0f * k, avail.x);
    const float h = std::max(170.0f * k, avail.y);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + w, p0.y + h);
    ImGui::Dummy(ImVec2(w, h));

    if (!activeSession_ || telemetryHistory_.size() < 2u) {
        dl->AddRectFilled(p0, p1, colour(10, 14, 22, 255), 5.0f * k);
        dl->AddText(ImVec2(p0.x + 10.0f * k, p0.y + 10.0f * k), colour(148, 168, 192, 230),
                    activeSession_ ? "正在采集真实仿真遥测样本..." : "请选择载具查看实时/回放多通道曲线");
        return;
    }

    const float pad = 5.0f * k;
    const float gap = 5.0f * k;
    const float txtH = ImGui::GetTextLineHeight();
    const float plotH = std::max(44.0f * k, (h - gap * 2.0f) / 3.0f);
    const std::size_t n = telemetryHistory_.size();
    const double t0 = telemetryHistory_.front().simTimeS;
    const double t1 = std::max(t0 + 1.0, telemetryHistory_.back().simTimeS);
    const ImVec2 mouse = ImGui::GetIO().MousePos;

    // Shared hover crosshair index across all 3 synchronized plots
    int hoverIdx = -1;
    if (mouse.x >= p0.x + pad && mouse.x <= p1.x - pad && mouse.y >= p0.y && mouse.y <= p1.y) {
        const float u = std::clamp((mouse.x - (p0.x + pad)) / std::max(10.0f, w - pad * 2.0f), 0.0f, 1.0f);
        hoverIdx = std::clamp(static_cast<int>(std::lround(u * static_cast<float>(n - 1u))), 0, static_cast<int>(n - 1u));
    }
    const TelemetryCurveSample& disp = (hoverIdx >= 0) ? telemetryHistory_[static_cast<std::size_t>(hoverIdx)]
                                                       : telemetryHistory_.back();

    struct SeriesSpec {
        const char* label;
        ImU32 color;
        float minV;
        float maxV;
        float (*extract)(const TelemetryCurveSample&);
    };

    auto drawMultiPlot = [&](float yTop, const char* title, const char* readout,
                             const SeriesSpec* series, int count) {
        const ImVec2 b0(p0.x, yTop);
        const ImVec2 b1(p1.x, yTop + plotH);
        dl->AddRectFilled(b0, b1, colour(9, 13, 21, 255), 4.0f * k);
        dl->AddRect(b0, b1, palette::p2Divider(), 4.0f * k, 1.0f, ImDrawFlags_None);

        const float headerH = txtH + 3.0f * k;
        dl->AddText(ImVec2(b0.x + pad, b0.y + 2.0f * k), colour(198, 218, 240, 245), title);
        const ImVec2 rsz = ImGui::CalcTextSize(readout);
        if (b1.x - pad - rsz.x > b0.x + pad + 60.0f * k) {
            dl->AddText(ImVec2(b1.x - pad - rsz.x, b0.y + 2.0f * k), colour(146, 206, 246, 245), readout);
        }

        const float xL = b0.x + pad;
        const float xR = b1.x - pad;
        const float yT = b0.y + headerH;
        const float yB = b1.y - 3.0f * k;
        const float pw = std::max(10.0f, xR - xL);
        const float ph = std::max(10.0f, yB - yT);

        // Subtle horizontal reference gridlines
        for (int g = 1; g <= 3; ++g) {
            const float gy = yT + ph * (static_cast<float>(g) / 4.0f);
            dl->AddLine(ImVec2(xL, gy), ImVec2(xR, gy), colour(34, 48, 66, 110), 1.0f);
        }

        dl->PushClipRect(ImVec2(xL, yT), ImVec2(xR, yB), true);
        for (int sIdx = 0; sIdx < count; ++sIdx) {
            const SeriesSpec& sp = series[sIdx];
            float lo = sp.minV;
            float hi = sp.maxV;
            for (const auto& smp : telemetryHistory_) {
                const float v = sp.extract(smp);
                if (std::isfinite(v) && v > -900.0f) {
                    if (v < lo) lo = v;
                    if (v > hi) hi = v;
                }
            }
            const float span = std::max(1e-3f, hi - lo);
            bool havePrev = false;
            ImVec2 prevPt{};
            for (std::size_t i = 0; i < n; ++i) {
                const float v = sp.extract(telemetryHistory_[i]);
                if (!std::isfinite(v) || v <= -900.0f) {
                    havePrev = false;
                    continue;
                }
                const float ux = static_cast<float>((telemetryHistory_[i].simTimeS - t0) / (t1 - t0));
                const float uy = std::clamp((v - lo) / span, 0.0f, 1.0f);
                const ImVec2 pt(xL + ux * pw, yB - uy * ph);
                if (havePrev) {
                    dl->AddLine(prevPt, pt, sp.color, 1.65f * k);
                }
                prevPt = pt;
                havePrev = true;
            }
        }
        if (hoverIdx >= 0) {
            const float hx = xL + static_cast<float>((disp.simTimeS - t0) / (t1 - t0)) * pw;
            dl->AddLine(ImVec2(hx, yT), ImVec2(hx, yB), colour(248, 224, 128, 170), 1.0f);
        }
        dl->PopClipRect();

        // Compact bottom-left color legend chips
        float legX = xL + 2.0f * k;
        const float legY = yT + 1.0f * k;
        for (int sIdx = 0; sIdx < count; ++sIdx) {
            dl->AddRectFilled(ImVec2(legX, legY + txtH * 0.35f), ImVec2(legX + 7.0f * k, legY + txtH * 0.65f),
                              series[sIdx].color, 1.0f);
            legX += 9.0f * k;
            dl->AddText(ImVec2(legX, legY), series[sIdx].color, series[sIdx].label);
            legX += ImGui::CalcTextSize(series[sIdx].label).x + 7.0f * k;
        }
    };

    // Plot 1: Flight Envelope (Mach, Altitude km, Normal Load G)
    const SeriesSpec kFlightSeries[] = {
        {"M", colour(56, 214, 248, 255), 0.0f, 2.2f, [](const TelemetryCurveSample& s) { return s.mach; }},
        {"高km", colour(74, 232, 152, 255), 0.0f, 15.0f, [](const TelemetryCurveSample& s) { return s.altKm; }},
        {"G", colour(252, 198, 64, 255), -1.0f, 9.0f, [](const TelemetryCurveSample& s) { return s.loadG; }},
    };
    char r1[96];
    std::snprintf(r1, sizeof r1, "M%.2f · %.1fkm · %.1fG",
                  static_cast<double>(disp.mach), static_cast<double>(disp.altKm), static_cast<double>(disp.loadG));
    drawMultiPlot(p0.y, "飞行包线", r1, kFlightSeries, 3);

    // Plot 2: Engagement Geometry (Slant Range km, Closing m/s, CPA m)
    const SeriesSpec kEngageSeries[] = {
        {"距km", colour(255, 158, 66, 255), 0.0f, 80.0f,
         [](const TelemetryCurveSample& s) { return s.targetRangeKm >= 0.0f ? s.targetRangeKm : -1000.0f; }},
        {"接近", colour(228, 114, 248, 255), -300.0f, 800.0f,
         [](const TelemetryCurveSample& s) { return s.targetRangeKm >= 0.0f ? s.closingMs : -1000.0f; }},
    };
    char r2[96];
    if (disp.targetRangeKm >= 0.0f && disp.cpaMinM >= 0.0f) {
        std::snprintf(r2, sizeof r2, "%.1fkm · %+.0fm/s · CPA %.0fm",
                      static_cast<double>(disp.targetRangeKm), static_cast<double>(disp.closingMs),
                      static_cast<double>(disp.cpaMinM));
    } else if (disp.targetRangeKm >= 0.0f) {
        std::snprintf(r2, sizeof r2, "%.1fkm · %+.0fm/s",
                      static_cast<double>(disp.targetRangeKm), static_cast<double>(disp.closingMs));
    } else {
        std::snprintf(r2, sizeof r2, "无锁控/近距目标");
    }
    drawMultiPlot(p0.y + plotH + gap, "交战几何", r2, kEngageSeries, 2);

    // Plot 3: Radar Peak SNR (dB) & Remaining Fuel (%)
    const SeriesSpec kSigSeries[] = {
        {"SNR", colour(84, 224, 252, 255), 0.0f, 45.0f, [](const TelemetryCurveSample& s) { return s.radarSnrDb; }},
        {"燃油%", colour(246, 212, 78, 255), 0.0f, 100.0f,
         [](const TelemetryCurveSample& s) { return s.fuelPct >= 0.0f ? s.fuelPct : -1000.0f; }},
    };
    char r3[96];
    if (disp.fuelPct >= 0.0f) {
        std::snprintf(r3, sizeof r3, "T+%.1fs · SNR %.1fdB · 油%.0f%%",
                      disp.simTimeS, static_cast<double>(disp.radarSnrDb), static_cast<double>(disp.fuelPct));
    } else {
        std::snprintf(r3, sizeof r3, "T+%.1fs · SNR %.1fdB", disp.simTimeS, static_cast<double>(disp.radarSnrDb));
    }
    drawMultiPlot(p0.y + (plotH + gap) * 2.0f, "信号能源", r3, kSigSeries, 2);
}

} // namespace fsim::ui
