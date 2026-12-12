#include "visualization/ui/MissionGui.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/MandatoryPanel.h"

#include "foundation/core/Units.h"
#include "foundation/transport/WorldMirror.h"

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace fsim::ui {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

const char* stateName(std::uint8_t s) {
    static const char* names[] = {"关闭", "启动中", "待机", "工作", "自检", "故障"};
    return s < 6 ? names[s] : "?";
}

ImVec4 stateColour(std::uint8_t s) {
    switch (s) {
    case 1: return tint(1.0f, 0.85f, 0.30f);
    case 2: return tint(0.45f, 0.80f, 1.00f);
    case 3: return tint(0.35f, 0.94f, 0.54f);
    case 4: return tint(1.0f, 0.62f, 0.22f);
    case 5: return tint(1.0f, 0.34f, 0.30f);
    default: return tint(0.58f, 0.64f, 0.72f);
    }
}

const char* modeName(std::uint8_t m) {
    static const char* names[] = {"RWS", "VS", "TWS", "SURV", "STT"};
    return m < 5 ? names[m] : "?";
}

const char* modeLong(std::uint8_t m) {
    static const char* names[] = {"边搜索边测距", "速度搜索", "边扫描边跟踪", "全向警戒", "单目标锁定"};
    return m < 5 ? names[m] : "?";
}

const char* emitterModeName(std::uint8_t m) {
    static const char* names[] = {"搜索雷达", "跟踪雷达", "照射雷达", "干扰机", "数据链", "导引头"};
    return m < 6 ? names[m] : "辐射源";
}

void bodyAzEl(const sim::VehicleState& own, const double targetEcef[3], double& azRad, double& elRad, double& distM) noexcept {
    const double dx = targetEcef[0] - own.positionEcef[0];
    const double dy = targetEcef[1] - own.positionEcef[1];
    const double dz = targetEcef[2] - own.positionEcef[2];
    distM = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double* R = own.rotationBodyToEcef;
    const double fwd = R[0] * dx + R[3] * dy + R[6] * dz;
    const double right = R[1] * dx + R[4] * dy + R[7] * dz;
    const double down = R[2] * dx + R[5] * dy + R[8] * dz;
    azRad = std::atan2(right, fwd);
    elRad = std::atan2(-down, std::hypot(fwd, right));
}

double bodyRayAzimuthDeg(const sim::VehicleState& own, const float rayDirEcef[3]) noexcept {
    const double* R = own.rotationBodyToEcef;
    const double dx = static_cast<double>(rayDirEcef[0]);
    const double dy = static_cast<double>(rayDirEcef[1]);
    const double dz = static_cast<double>(rayDirEcef[2]);
    const double fwd = R[0] * dx + R[3] * dy + R[6] * dz;
    const double right = R[1] * dx + R[4] * dy + R[7] * dz;
    return std::atan2(right, fwd) / kDeg;
}

/// Authentic original green-phosphor Range-Doppler heatmap ramp (pure black floor -> green -> yellow -> hot white).
ImU32 phosphorGreenHeat(int q) {
    const float t = std::clamp(static_cast<float>(q) / 160.0f, 0.0f, 1.0f);
    const float r = std::clamp(2.0f * t - 0.8f, 0.0f, 1.0f);
    const float g = std::clamp(1.6f * t, 0.0f, 1.0f);
    const float b = std::clamp(3.0f * t - 2.0f, 0.0f, 1.0f);
    return colour(static_cast<int>(255.0f * r), static_cast<int>(255.0f * g), static_cast<int>(255.0f * b), 255);
}

ImU32 seekerGreyHeat(float v01) noexcept {
    const int g = static_cast<int>(std::clamp(v01, 0.0f, 1.0f) * 255.0f);
    return colour(g, g, g, 255);
}

ImU32 seekerIronbowHeat(float v01) noexcept {
    const float t = std::clamp(v01, 0.0f, 1.0f);
    const float r = std::clamp(2.2f * t - 0.15f, 0.0f, 1.0f);
    const float g = std::clamp(2.4f * t - 0.95f, 0.0f, 1.0f);
    const float b = std::clamp(t < 0.45f ? (t * 1.9f) : (1.5f - t * 1.8f), 0.0f, 1.0f);
    return colour(static_cast<int>(r * 255.0f), static_cast<int>(g * 255.0f), static_cast<int>(b * 255.0f), 255);
}

} // namespace

bool MissionGui::supportsAirborneRadar(const std::string& aircraftType) noexcept {
    if (aircraftType.empty()) return false;
    std::string lo;
    lo.reserve(aircraftType.size());
    for (char ch : aircraftType) {
        if (ch == '-' || ch == '_' || ch == ' ') continue;
        lo.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    if (lo.rfind("jsbsim:", 0) == 0) lo = lo.substr(7);

    for (const char* deny : {"aim", "pl1", "pl2", "r73", "r77", "r27", "mk8", "gbu", "agm", "jd", "sdb",
                             "missile", "bomb", "rocket", "torpedo", "chaff", "flare",
                             "uh60", "uh1", "ah64", "ch47", "mi8", "mi24", "ka52", "ec135", "heli",
                             "c172", "cessna", "pa28", "a10", "mq9", "quad", "uav", "drone"}) {
        if (lo.find(deny) != std::string::npos) return false;
    }
    for (const char* allow : {"f14", "f15", "f16", "f18", "fa18", "ea18", "f22", "f35", "f4", "f5",
                              "su27", "su30", "su33", "su34", "su35", "su57", "mig29", "mig31", "mig35",
                              "j10", "j11", "j15", "j16", "j20", "j35", "jf17",
                              "mirage", "rafale", "typhoon", "ef2000", "gripen", "jas39", "tornado",
                              "e2", "e3", "e7", "kj500", "kj2000", "awacs", "a50",
                              "b1", "b2", "b52", "h6", "tu95", "tu160", "p8", "c130"}) {
        if (lo.find(allow) != std::string::npos) return true;
    }
    return false;
}

MissionGui::MissionGui(std::shared_ptr<ViewerControls> controls)
    : controls_(std::move(controls)), record_(std::make_unique<ipc::MissionRecord>()) {}

void MissionGui::reset() {
    valid_ = false;
    mirrored_ = false;
    replayMode_ = false;
    supportsRadar_ = false;
    hasOwnState_ = false;
    ownState_ = sim::VehicleState{};
    slot_ = -1;
    name_.clear();
    type_.clear();
    simTime_ = 0.0;
    if (record_) record_ = std::make_unique<ipc::MissionRecord>();
    weaponDiag_.reset();
    cacheFocusedTactical(nullptr, -1);
    cacheFocusedAvionics(nullptr, -1);
}

void MissionGui::cacheFocusedAvionics(const ipc::AvionicsShowcaseFrameV1* avionics, int slot) {
    focusedRadarCtx_.reset();
    focusedRdMap_.reset();
    focusedCrew_.reset();
    if (!avionics || slot < 0) return;
    for (const auto& ctx : avionics->radarContexts) {
        if (static_cast<int>(ctx.slot) == slot) {
            focusedRadarCtx_ = ctx;
            break;
        }
    }
    for (const auto& rd : avionics->rdMaps) {
        if (static_cast<int>(rd.slot) == slot && rd.rows > 0 && rd.columns > 0) {
            focusedRdMap_ = rd;
            break;
        }
    }
    for (const auto& c : avionics->components) {
        if (static_cast<int>(c.slot) == slot && (c.flags & ipc::kAvCompCrew) != 0u) {
            focusedCrew_ = c;
            break;
        }
    }
}

void MissionGui::cacheFocusedTactical(const ipc::TacticalOverlayFrameV1* tactical, int slot) {
    focusedRadars_.clear();
    ownRadarTracks_.clear();
    ownJammers_.clear();
    ownDircmBeams_.clear();
    focusedEsm_.clear();
    focusedProp_.clear();
    if (!tactical || slot < 0) return;

    for (const auto& r : tactical->radars) {
        if (static_cast<int>(r.slot) == slot) focusedRadars_.push_back(r);
    }
    for (const auto& tr : tactical->radarTracks) {
        if (static_cast<int>(tr.slot) == slot) ownRadarTracks_.push_back(tr);
    }
    // STRICTLY own-platform RF EA transmitter & optical DIRCM turrets only (never peek enemy truth!)
    for (const auto& j : tactical->jammers) {
        if (static_cast<int>(j.slot) == slot) ownJammers_.push_back(j);
    }
    for (const auto& b : tactical->dircmBeams) {
        if (static_cast<int>(b.slot) == slot) ownDircmBeams_.push_back(b);
    }
    // STRICTLY own-platform RWR/ESM receiver intercepts only
    for (const auto& e : tactical->esmRays) {
        if (static_cast<int>(e.observerSlot) == slot) focusedEsm_.push_back(e);
    }
    for (const auto& p : tactical->propulsion) {
        if (static_cast<int>(p.slot) == slot) focusedProp_.push_back(p);
    }
}

void MissionGui::update(const ipc::WorldMirror* mirror,
                        int slot,
                        const std::string& name,
                        double simTime,
                        const ipc::TacticalOverlayFrameV1* tactical,
                        const sim::VehicleState* ownState,
                        const std::string& type,
                        const ipc::AvionicsShowcaseFrameV1* avionics) {
    replayMode_ = false;
    mirrored_ = mirror && mirror->valid();
    simTime_ = simTime;
    name_ = name;
    type_ = type;
    hasOwnState_ = (ownState != nullptr);
    if (ownState) ownState_ = *ownState;

    if (!mirrored_ || slot < 0) {
        valid_ = false;
        slot_ = -1;
        supportsRadar_ = false;
        cacheFocusedTactical(nullptr, -1);
        cacheFocusedAvionics(nullptr, -1);
        return;
    }
    if (slot != slot_) {
        valid_ = false;
        slot_ = slot;
    }
    if (mirror->mission(static_cast<std::uint32_t>(slot), *record_, valid_ ? record_->revision : ~0ull)) valid_ = true;
    cacheFocusedTactical(tactical, slot);
    cacheFocusedAvionics(avionics, slot);
    supportsRadar_ = (valid_ && record_->radarCount > 0) || !focusedRadars_.empty() || focusedRdMap_.has_value();
}

void MissionGui::updateReplay(const ipc::TacticalOverlayFrameV1* tactical,
                              const sim::VehicleState* ownState,
                              int slot,
                              const std::string& name,
                              const std::string& type,
                              double simTime,
                              const ipc::AvionicsShowcaseFrameV1* avionics) {
    mirrored_ = false;
    valid_ = false;
    slot_ = slot;
    name_ = name;
    type_ = type;
    simTime_ = simTime;
    hasOwnState_ = (ownState != nullptr);
    if (ownState) ownState_ = *ownState;

    replayMode_ = (slot >= 0);
    if (!replayMode_) {
        supportsRadar_ = false;
        cacheFocusedTactical(nullptr, -1);
        cacheFocusedAvionics(nullptr, -1);
        return;
    }
    cacheFocusedTactical(tactical, slot);
    cacheFocusedAvionics(avionics, slot);
    supportsRadar_ = !focusedRadars_.empty() || focusedRdMap_.has_value() || supportsAirborneRadar(type_);
}

void MissionGui::drawDismissButton(std::uint32_t panelBit, std::uint32_t activePanels) const {
    if (!controls_) return;
    const float btnW = ImGui::CalcTextSize("隐藏").x + ImGui::GetStyle().FramePadding.x * 2.0f;
    const float availX = ImGui::GetContentRegionAvail().x;
    if (panelBit == kPanelRadar || panelBit == kPanelSignal) {
        if (availX > btnW + 8.0f) ImGui::SameLine(ImGui::GetCursorPosX() + availX - btnW);
    } else {
        if (availX > btnW + 8.0f) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + availX - btnW);
    }
    ImGui::PushStyleColor(ImGuiCol_Button, tint(0.14f, 0.19f, 0.27f, 0.70f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.42f, 0.16f, 0.18f, 0.90f));
    if (ImGui::SmallButton("隐藏")) {
        controls_->customPanelMask.store(normalizePanelMask(activePanels & ~panelBit), std::memory_order_relaxed);
        controls_->workspacePreset.store(static_cast<int>(WorkspacePreset::Custom), std::memory_order_relaxed);
    }
    ImGui::PopStyleColor(2);
}

void MissionGui::record(vsg::CommandBuffer&) const {
    const bool plan2 = controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed);
    if (plan2) {
        // Hosted directly inside ScenarioHubGui's modular customizable Right Dock.
        return;
    }

    if (!mirrored_ && !replayMode_) {
        if (controls_) controls_->rightDockLeftPx.store(0.0f, std::memory_order_relaxed);
        return;
    }

    const float k = uiScale();
    const float pScale = controls_ ? std::clamp(controls_->panelScale.load(std::memory_order_relaxed), 0.75f, 1.35f) : 1.0f;
    const float dockBaseW = controls_ ? std::clamp(controls_->rightDockWidthPx.load(std::memory_order_relaxed), 280.0f, 520.0f) : 370.0f;
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    const float margin = 10.0f * k;
    const auto preset = static_cast<WorkspacePreset>(
        controls_ ? std::clamp(controls_->workspacePreset.load(std::memory_order_relaxed), 0, kWorkspacePresetCount - 1)
                  : static_cast<int>(WorkspacePreset::AirRadar));
    const std::uint32_t customMask = controls_ ? controls_->customPanelMask.load(std::memory_order_relaxed) : 0u;
    const std::uint32_t activePanels = panelsForWorkspace(preset, customMask);

    const bool hasLiveRd = mirrored_ && valid_ && record_->rangeDoppler.radar < record_->radarCount &&
                           record_->radars[record_->rangeDoppler.radar].signalLevel &&
                           record_->rangeDoppler.rows > 0 && record_->rangeDoppler.columns > 0;
    const bool hasStreamRd = focusedRdMap_.has_value() && focusedRdMap_->rows > 0 && focusedRdMap_->columns > 0;
    const bool hasNativeRd = hasLiveRd || hasStreamRd;
    const bool hasSeekerDiag = weaponDiag_ &&
                               ((weaponDiag_->thermal.stamp.status == ipc::WeaponDiagnosticStatusV1::Available &&
                                 weaponDiag_->thermal.width > 0 && weaponDiag_->thermal.height > 0) ||
                                (weaponDiag_->rf.stamp.status == ipc::WeaponDiagnosticStatusV1::Available &&
                                 weaponDiag_->rf.rows > 0 && weaponDiag_->rf.columns > 0));

    struct DockSlot {
        std::uint32_t bit = 0u;
        float weight = 1.0f;
    };
    std::vector<DockSlot> docked;
    docked.reserve(4);

    // 1. Airborne Radar / Focused Missile Seeker: capability-gated to radar aircraft or active seeker missiles
    if ((activePanels & kPanelRadar) != 0u && (supportsRadar_ || hasSeekerDiag)) {
        docked.push_back({kPanelRadar, 1.20f});
    }
    // 2. Authentic Native Signal-Level Range-Doppler: strictly real MissionRangeDoppler / .m15 ONLY!
    if ((activePanels & kPanelSignal) != 0u && supportsRadar_ &&
        (hasNativeRd || preset == WorkspacePreset::Custom)) {
        docked.push_back({kPanelSignal, hasNativeRd ? 1.15f : 0.45f});
    }
    // 3. Own-Platform EA Transmitter / DIRCM & 360° Polar RWR/ESM Threat Ring (zero enemy truth peeking!)
    if ((activePanels & kPanelEw) != 0u &&
        (!ownJammers_.empty() || !ownDircmBeams_.empty() || !focusedEsm_.empty() || !focusedRadars_.empty() ||
         preset == WorkspacePreset::Avionics || preset == WorkspacePreset::Emso || preset == WorkspacePreset::Custom)) {
        docked.push_back({kPanelEw, 1.05f});
    }
    // 4. Cockpit Primary Flight Display (PFD) + 2-D FCS Surface Schematic + Multi-Engine / Rotor MFD
    if ((activePanels & kPanelAero) != 0u && hasOwnState_) {
        docked.push_back({kPanelAero, 1.35f});
    }

    if (docked.empty()) {
        if (controls_) controls_->rightDockLeftPx.store(0.0f, std::memory_order_relaxed);
        return;
    }

    const float colW = std::min(dockBaseW * k * (0.60f + 0.40f * pScale), display.x * 0.42f);
    const float gap = 8.0f * k;
    const float topBarY = controls_ ? controls_->topBarBottomPx.load(std::memory_order_relaxed) : 0.0f;
    const float startY = std::max({display.y * 0.095f, topBarY + gap, margin});
    const float availH = std::max(180.0f * k, display.y - margin - startY);

    const std::size_t col1Count = std::min<std::size_t>(docked.size(), 3u);
    const std::size_t col2Count = docked.size() > 3u ? (docked.size() - 3u) : 0u;
    const float col1X = display.x - margin - colW;
    const float col2X = col1X - gap - colW;
    if (controls_) {
        controls_->rightDockLeftPx.store(col2Count > 0u ? col2X : col1X, std::memory_order_relaxed);
    }

    auto dispatchColumn = [&](std::size_t beginIdx, std::size_t count, float colX) {
        if (count == 0u) return;
        float totalW = 0.0f;
        for (std::size_t i = 0; i < count; ++i) totalW += docked[beginIdx + i].weight;
        const float usableH = std::max(120.0f * k, availH - gap * static_cast<float>(count - 1u));
        const bool isTallSingle = (count == 1u) &&
                                  (docked[beginIdx].bit == kPanelRadar ||
                                   docked[beginIdx].bit == kPanelSignal ||
                                   docked[beginIdx].bit == kPanelAero);
        const float maxSingleH = (count == 1u) ? std::min(usableH, (isTallSingle ? 470.0f : 320.0f) * k * pScale) : usableH;
        float curY = startY;
        for (std::size_t i = 0; i < count; ++i) {
            const float share = (count == 1u) ? maxSingleH : (usableH * (docked[beginIdx + i].weight / totalW));
            const DockRect r{colX, curY, colW, share, pScale};
            curY += share + gap;
            switch (docked[beginIdx + i].bit) {
            case kPanelRadar:  drawRadarPanel(r, activePanels); break;
            case kPanelSignal: drawRangeDopplerPanel(r, activePanels); break;
            case kPanelEw:     drawEwPanel(r, activePanels); break;
            case kPanelAero:   drawAeroPanel(r, activePanels); break;
            default: break;
            }
        }
    };

    dispatchColumn(0u, col1Count, col1X);
    if (col2Count > 0u) dispatchColumn(col1Count, col2Count, col2X);
}

// ============================================================================
// Plugin 1: Airborne Radar B-Scope / PPI or Focused Missile Seeker Head
// ============================================================================
void MissionGui::drawRadarPanel(const DockRect& rect, std::uint32_t activePanels) const {
    const float k = uiScale() * rect.fontScale;
    ImGui::SetNextWindowPos(ImVec2(rect.x, rect.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(rect.w, rect.h), ImGuiCond_Always);
    const bool hasLiveRadar = mirrored_ && valid_ && record_->radarCount > 0;
    const bool isSeekerScope = !hasLiveRadar &&
                               ((!focusedRadars_.empty() && (focusedRadars_[0].flags & ipc::kTactRadarSeeker) != 0u) ||
                                (weaponDiag_ && !supportsAirborneRadar(type_)));
    char title[128];
    std::snprintf(title, sizeof title, "%s - %s###radar0",
                  isSeekerScope ? "导弹导引头" : "机载雷达",
                  name_.empty() ? "?" : name_.c_str());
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
    if (!beginMandatoryPanel(title, winFlags)) {
        ImGui::End();
        if (rect.dockedBorderless) {
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
        }
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    if (rect.dockedBorderless && !mirrored_ && !replayMode_ && !hasOwnState_) {
        const ImVec2 av = ImGui::GetContentRegionAvail();
        const char* msg = "当前无聚焦载具";
        const ImVec2 tsz = ImGui::CalcTextSize(msg);
        ImGui::SetCursorPos(ImVec2(std::max(8.0f, (av.x - tsz.x) * 0.5f), std::max(12.0f, (av.y - tsz.y) * 0.45f)));
        ImGui::TextDisabled("%s", msg);
    } else if (hasLiveRadar) {
        drawLiveRadarBody(record_->radars[0]);
    } else if (isSeekerScope) {
        drawMissileSeekerBody(focusedRadars_.empty() ? nullptr : &focusedRadars_[0]);
    } else if (!focusedRadars_.empty()) {
        drawReplayRadarBody(focusedRadars_[0]);
    } else {
        drawStandbyRadarBody();
    }
    if (!rect.dockedBorderless) {
        drawDismissButton(kPanelRadar, activePanels);
    }
    ImGui::End();
    if (rect.dockedBorderless) {
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(3);
    }
}

void MissionGui::drawLiveRadarBody(const ipc::MissionRadar& r) const {
    const float k = uiScale();
    const ipc::MissionPayload* p = r.payload < record_->payloadCount ? &record_->payloads[r.payload] : nullptr;
    const bool operating = p && p->state == 3;
    const ipc::TacticalRadarVolumeWireV1* matchedTact = focusedRadars_.empty() ? nullptr : &focusedRadars_[0];
    const bool jammed = matchedTact && (matchedTact->flags & ipc::kTactRadarJammed) != 0u;

    if (r.searching) {
        ImGui::TextColored(tint(0.35f, 0.94f, 0.54f), "%s", modeName(r.mode));
        ImGui::SameLine();
        ImGui::Text("%s · %.0f km", modeLong(r.mode), static_cast<double>(r.rangeScaleM) * 1e-3);
        if (r.illuminating) { ImGui::SameLine(); ImGui::TextColored(warningText(), "照射"); }
        ImGui::TextDisabled("%.2f GHz · %s%s", r.frequencyHz * 1e-9,
                            r.rotodome ? "旋转雷达罩" : r.electronic ? "AESA 相控阵" : "机械扫描",
                            r.signalLevel ? " · 信号级" : "");
    } else {
        ImGui::TextColored(stateColour(p ? p->state : 0), "%s", operating ? "待机（未搜索）" : p ? stateName(p->state) : "?");
    }
    if (jammed) {
        ImGui::TextColored(cautionText(), "本机接收底噪抬升 +%.0f dB（烧穿 %.1f km）",
                           static_cast<double>(matchedTact->jammerRatioDb),
                           static_cast<double>(matchedTact->burnThroughRangeM) * 1e-3);
    }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float footerH = 1.6f * ImGui::GetTextLineHeightWithSpacing();
    const float h = std::max(85.0f * k, avail.y - footerH);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 size(avail.x, h);
    ImGui::InvisibleButton("radar_scope", size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    dl->AddRectFilled(p0, p1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(p0, p1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    const double scale = r.rangeScaleM > 0.0f ? static_cast<double>(r.rangeScaleM)
                                              : (r.instrumentedRangeM > 0.0f ? static_cast<double>(r.instrumentedRangeM) : 50000.0);
    const ImU32 grid = colour(30, 62, 62, 185);
    const ImU32 labelCol = colour(128, 174, 174, 240);
    const ImU32 beamCol = r.illuminating ? colour(255, 194, 52, 245) : colour(102, 240, 186, 225);
    const ImU32 trackCol = colour(112, 224, 255, 255);
    const ImU32 hitCol = colour(104, 242, 136, 255);
    char text[48];

    if (!r.rotodome) {
        const double limit = r.azimuthLimitRad > 0.0f ? static_cast<double>(r.azimuthLimitRad) : 60.0 * kDeg;
        auto xOf = [&](double az) { return p0.x + static_cast<float>((az + limit) / (2.0 * limit)) * size.x; };
        auto yOf = [&](double rng) { return p1.y - static_cast<float>(std::clamp(rng / scale, 0.0, 1.0)) * size.y; };

        if (r.searching && r.azimuthHalfWidthRad > 0.0f) {
            const float x0 = std::clamp(xOf(r.azimuthCentreRad - r.azimuthHalfWidthRad), p0.x, p1.x);
            const float x1 = std::clamp(xOf(r.azimuthCentreRad + r.azimuthHalfWidthRad), p0.x, p1.x);
            dl->AddRectFilled(ImVec2(x0, p0.y), ImVec2(x1, p1.y), colour(16, 48, 52, 115));
            if (jammed && matchedTact->burnThroughRangeM > 100.0f && matchedTact->burnThroughRangeM < scale) {
                const float yBt = yOf(matchedTact->burnThroughRangeM);
                dl->AddRectFilled(ImVec2(x0, p0.y), ImVec2(x1, yBt), colour(145, 36, 115, 58));
                dl->AddLine(ImVec2(p0.x, yBt), ImVec2(p1.x, yBt), colour(255, 206, 52, 245), 1.8f * k);
            }
        }
        for (int q = 1; q < 4; ++q) {
            const float y = yOf(scale * static_cast<double>(q) / 4.0);
            dl->AddLine(ImVec2(p0.x, y), ImVec2(p1.x, y), grid);
            std::snprintf(text, sizeof text, "%.0f km", scale * static_cast<double>(q) / 4000.0);
            dl->AddText(ImVec2(p0.x + 4.0f * k, y - ImGui::GetTextLineHeight()), labelCol, text);
        }
        for (int deg : {-60, -30, 0, 30, 60}) {
            const double rad = deg * kDeg;
            if (std::abs(rad) >= limit) continue;
            const float x = xOf(rad);
            dl->AddLine(ImVec2(x, p0.y), ImVec2(x, p1.y), grid);
        }
        if (r.searching) {
            const double dispBeamAz = (matchedTact && (matchedTact->flags & ipc::kTactRadarSearching) != 0u)
                                          ? static_cast<double>(matchedTact->beamAzimuthRad)
                                          : static_cast<double>(r.beamAzimuthRad);
            const float bx = std::clamp(xOf(dispBeamAz), p0.x, p1.x);
            dl->AddLine(ImVec2(bx, p0.y), ImVec2(bx, p1.y), beamCol, 2.0f * k);
        }
        // VIS-M15: Vertical EA Jammer Azimuth Strobes strictly from own receiver context
        if (focusedRadarCtx_ && focusedRadarCtx_->jamStrobeCount > 0u) {
            const std::uint32_t nStr = std::min(focusedRadarCtx_->jamStrobeCount, ipc::kAvionicsMaxJamStrobesV1);
            for (std::uint32_t si = 0; si < nStr; ++si) {
                const double az = static_cast<double>(focusedRadarCtx_->jamStrobeAzRad[si]);
                if (std::abs(az) > limit) continue;
                const double hw = std::max(0.025, static_cast<double>(focusedRadarCtx_->jamStrobeWidthRad[si]));
                const float sx0 = std::clamp(xOf(az - hw), p0.x, p1.x);
                const float sx1 = std::clamp(xOf(az + hw), p0.x, p1.x);
                const float scx = std::clamp(xOf(az), p0.x + 2.0f, p1.x - 2.0f);
                const float alpha01 = std::clamp(focusedRadarCtx_->jamStrobeStrengthDb[si] / 35.0f, 0.30f, 0.85f);
                dl->AddRectFilled(ImVec2(sx0, p0.y), ImVec2(sx1, p1.y),
                                  colour(216, 62, 232, static_cast<int>(alpha01 * 92.0f)));
                // Dashed jammer strobe centerline + top chevron ("JAM")
                constexpr int kSegs = 12;
                for (int d = 0; d < kSegs; ++d) {
                    const float y0 = p0.y + size.y * (static_cast<float>(d) / static_cast<float>(kSegs));
                    const float y1 = p0.y + size.y * ((static_cast<float>(d) + 0.55f) / static_cast<float>(kSegs));
                    dl->AddLine(ImVec2(scx, y0), ImVec2(scx, y1), colour(255, 118, 255, 235), 1.6f * k);
                }
                dl->AddText(ImVec2(std::clamp(scx - 10.0f * k, p0.x + 2.0f, p1.x - 24.0f * k), p0.y + 3.0f * k),
                            colour(255, 140, 255, 255), "JAM");
            }
        }
        for (std::uint32_t i = 0; i < r.recentCount && i < ipc::kMissionDetections; ++i) {
            const auto& d = r.recent[i];
            if (d.rangeM > scale) continue;
            const double age = std::max(0.0, simTime_ - d.timeS);
            const float fade = static_cast<float>(std::clamp(1.0 - age / std::max(6.0, static_cast<double>(r.framePeriodS) * 2.0), 0.15, 1.0));
            const float x = std::clamp(xOf(d.azimuthRad), p0.x, p1.x);
            const float y = yOf(d.rangeM);
            const float rad = (d.snrDb > 20.0f ? 3.8f : 2.6f) * k;
            dl->AddCircleFilled(ImVec2(x, y), rad, colour(104, 242, 136, static_cast<int>(fade * 235.0f)));
        }
        for (std::uint32_t i = 0; i < r.trackCount && i < ipc::kMissionTracks; ++i) {
            const auto& tr = r.tracks[i];
            if (tr.rangeM > scale) continue;
            const float x = std::clamp(xOf(tr.azimuthRad), p0.x, p1.x);
            const float y = yOf(tr.rangeM);
            const float hbox = 5.0f * k;
            dl->AddRect(ImVec2(x - hbox, y - hbox), ImVec2(x + hbox, y + hbox), trackCol, 0.0f, 1.7f * k, ImDrawFlags_None);
            if ((tr.flags & ipc::kMissionTrackDesignated) != 0u) {
                const float d = 1.8f * hbox;
                const ImVec2 dia[4] = {{x, y - d}, {x + d, y}, {x, y + d}, {x - d, y}};
                dl->AddPolyline(dia, 4, colour(255, 212, 74, 255), ImDrawFlags_Closed, 1.6f * k);
            }
            std::snprintf(text, sizeof text, "%u", static_cast<unsigned>(tr.id));
            dl->AddText(ImVec2(x + hbox + 3.0f * k, y - ImGui::GetTextLineHeight() * 0.5f), trackCol, text);
        }
    } else {
        const ImVec2 c(p0.x + size.x * 0.5f, p0.y + size.y * 0.5f);
        const float radius = std::min(size.x, size.y) * 0.46f;
        auto at = [&](double az, double rng) {
            const float f = static_cast<float>(std::clamp(rng / scale, 0.0, 1.0)) * radius;
            return ImVec2(c.x + f * static_cast<float>(std::sin(az)), c.y - f * static_cast<float>(std::cos(az)));
        };
        for (int q = 1; q <= 4; ++q) dl->AddCircle(c, radius * static_cast<float>(q) / 4.0f, grid, 56);
        for (int deg = 0; deg < 360; deg += 30) dl->AddLine(c, at(deg * kDeg, scale), grid);
        if (r.searching) {
            const double dispBeamAz = (matchedTact && (matchedTact->flags & ipc::kTactRadarSearching) != 0u)
                                          ? static_cast<double>(matchedTact->beamAzimuthRad)
                                          : static_cast<double>(r.beamAzimuthRad);
            dl->AddLine(c, at(dispBeamAz, scale), beamCol, 2.0f * k);
        }
        for (std::uint32_t i = 0; i < r.recentCount && i < ipc::kMissionDetections; ++i) {
            const auto& d = r.recent[i];
            if (d.rangeM <= scale) dl->AddCircleFilled(at(d.azimuthRad, d.rangeM), 2.8f * k, hitCol);
        }
        for (std::uint32_t i = 0; i < r.trackCount && i < ipc::kMissionTracks; ++i) {
            const auto& tr = r.tracks[i];
            if (tr.rangeM > scale) continue;
            const ImVec2 q = at(tr.azimuthRad, tr.rangeM);
            dl->AddRect(ImVec2(q.x - 4.5f * k, q.y - 4.5f * k), ImVec2(q.x + 4.5f * k, q.y + 4.5f * k), trackCol, 0.0f, 1.6f * k, ImDrawFlags_None);
        }
    }

    if (focusedRadarCtx_ && (focusedRadarCtx_->flags & ipc::kAvRadarHasNotch) != 0u) {
        ImGui::TextDisabled("航迹 %u(暂定 %u) · 凹口 ±%.0f m/s · 干扰条 %u",
                            static_cast<unsigned>(r.trackCount), static_cast<unsigned>(r.tentativeTracks),
                            static_cast<double>(focusedRadarCtx_->notchHalfWidthMs),
                            static_cast<unsigned>(focusedRadarCtx_->jamStrobeCount));
    } else {
        ImGui::TextDisabled("航迹 %u（暂定 %u）· 探测 %llu",
                            static_cast<unsigned>(r.trackCount), static_cast<unsigned>(r.tentativeTracks),
                            static_cast<unsigned long long>(r.detections));
    }
}

void MissionGui::drawReplayRadarBody(const ipc::TacticalRadarVolumeWireV1& r) const {
    const float k = uiScale();
    const bool searching = (r.flags & ipc::kTactRadarSearching) != 0u;
    const bool isSeeker = (r.flags & ipc::kTactRadarSeeker) != 0u;
    const bool roto = !isSeeker && (r.flags & ipc::kTactRadarRotodome) != 0u;
    const bool elec = (r.flags & ipc::kTactRadarElectronic) != 0u;
    const bool stt = (r.flags & ipc::kTactRadarSttLock) != 0u;
    const bool illum = (r.flags & ipc::kTactRadarIlluminating) != 0u;
    const bool jammed = (r.flags & ipc::kTactRadarJammed) != 0u;
    const bool hasTgt = (r.flags & ipc::kTactRadarHasTarget) != 0u;

    if (isSeeker) {
        const bool isIr = (r.mode == 3u || r.mode == 4u);
        const char* code = (r.mode == 1u) ? "ARH" : (r.mode == 2u) ? "SARH" : (r.mode == 4u) ? "IIR" : "IR";
        const char* kind = (r.mode == 1u) ? "主动雷达导引头"
                         : (r.mode == 2u) ? "半主动雷达导引头"
                         : (r.mode == 4u) ? "红外成像导引头"
                                          : "红外导引头";
        const char* phase = (r.payloadIndex == 1u) ? "中段制导"
                          : (r.payloadIndex == 2u) ? "搜索截获"
                          : (r.payloadIndex == 3u) ? "末段锁定"
                          : (r.payloadIndex == 4u) ? "目标丢失"
                                                   : (stt ? "锁定" : "导引");
        ImGui::TextColored(isIr ? tint(1.0f, 0.70f, 0.24f) : tint(0.35f, 0.94f, 0.54f), "%s", code);
        ImGui::SameLine();
        ImGui::Text("%s · 截获 %.0f km", kind, static_cast<double>(r.rangeScaleM) * 1e-3);
        ImGui::SameLine();
        ImGui::TextColored(stt ? warningText() : cautionText(), "%s", phase);
        ImGui::TextDisabled("框架角 ±%.0f° · 视场 ±%.1f°%s",
                            static_cast<double>(r.azimuthHalfWidthRad) / kDeg,
                            static_cast<double>(r.elevationHalfWidthRad) / kDeg,
                            (isIr && r.targetRangeM <= 1.0f) ? " · 被动测角" : "");
    } else if (searching) {
        ImGui::TextColored(tint(0.35f, 0.94f, 0.54f), "%s", modeName(r.mode));
        ImGui::SameLine();
        ImGui::Text("%s · 量程 %.0f km", modeLong(r.mode), static_cast<double>(r.rangeScaleM) * 1e-3);
        if (stt || illum) { ImGui::SameLine(); ImGui::TextColored(warningText(), illum ? "照射" : "锁定"); }
        ImGui::TextDisabled("%s · 方位 %+.0f°±%.0f°",
                            roto ? "旋转雷达罩" : elec ? "AESA 相控阵" : "机械扫描",
                            static_cast<double>(r.azimuthCentreRad) / kDeg,
                            static_cast<double>(r.azimuthHalfWidthRad) / kDeg);
    } else {
        ImGui::TextColored(stateColour(2), "待机（未搜索）");
    }
    if (jammed && r.burnThroughRangeM > 100.0f) {
        ImGui::TextColored(cautionText(), "本机接收底噪抬升 +%.0f dB（烧穿 %.1f km）",
                           static_cast<double>(r.jammerRatioDb),
                           static_cast<double>(r.burnThroughRangeM) * 1e-3);
    }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float footerH = 1.6f * ImGui::GetTextLineHeightWithSpacing();
    const float h = std::max(85.0f * k, avail.y - footerH);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 size(avail.x, h);
    ImGui::InvisibleButton("replay_radar_scope", size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    dl->AddRectFilled(p0, p1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(p0, p1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    const double scale = std::max(5000.0, static_cast<double>(r.rangeScaleM > 100.0f ? r.rangeScaleM : r.detectionRangeM));
    const ImU32 grid = colour(30, 62, 62, 185);
    const ImU32 labelCol = colour(128, 174, 174, 240);
    char text[48];

    const bool passiveAngleOnly = isSeeker && (r.targetRangeM <= 1.0f);
    const bool isIrSeeker = isSeeker && (r.mode == 3u || r.mode == 4u);
    double tgtAz = 0.0, tgtEl = 0.0, tgtRange = static_cast<double>(r.targetRangeM);
    bool tgtValid = false;
    if (hasTgt && hasOwnState_) {
        double distM = 0.0;
        bodyAzEl(ownState_, r.targetEcef, tgtAz, tgtEl, distM);
        if (!passiveAngleOnly && tgtRange < 1.0) tgtRange = distM;
        tgtValid = std::isfinite(tgtAz) && (passiveAngleOnly || tgtRange > 1.0);
    }

    if (!roto) {
        const double limit = std::clamp(std::max(static_cast<double>(r.azimuthHalfWidthRad) * 1.4, 60.0 * kDeg), 30.0 * kDeg, 90.0 * kDeg);
        auto xOf = [&](double az) { return p0.x + static_cast<float>((az + limit) / (2.0 * limit)) * size.x; };
        auto yOf = [&](double rng) { return p1.y - static_cast<float>(std::clamp(rng / scale, 0.0, 1.0)) * size.y; };

        if (searching && r.azimuthHalfWidthRad > 0.01f) {
            const float x0 = std::clamp(xOf(static_cast<double>(r.azimuthCentreRad - r.azimuthHalfWidthRad)), p0.x, p1.x);
            const float x1 = std::clamp(xOf(static_cast<double>(r.azimuthCentreRad + r.azimuthHalfWidthRad)), p0.x, p1.x);
            dl->AddRectFilled(ImVec2(x0, p0.y), ImVec2(x1, p1.y),
                              isIrSeeker ? colour(54, 34, 12, 118) : colour(16, 48, 52, 118));
            if (jammed && r.burnThroughRangeM > 100.0f && r.burnThroughRangeM < scale) {
                const float yBt = yOf(static_cast<double>(r.burnThroughRangeM));
                dl->AddRectFilled(ImVec2(x0, p0.y), ImVec2(x1, yBt), colour(145, 36, 115, 62));
                dl->AddLine(ImVec2(p0.x, yBt), ImVec2(p1.x, yBt), colour(255, 206, 52, 245), 1.8f * k);
                std::snprintf(text, sizeof text, "烧穿 %.1f km", static_cast<double>(r.burnThroughRangeM) * 1e-3);
                const ImVec2 tsz = ImGui::CalcTextSize(text);
                dl->AddText(ImVec2(p1.x - tsz.x - 5.0f * k, std::max(p0.y + 3.0f, yBt - tsz.y - 2.0f)),
                            colour(255, 218, 92, 255), text);
            }
        }
        for (int q = 1; q < 4; ++q) {
            const float y = yOf(scale * static_cast<double>(q) / 4.0);
            dl->AddLine(ImVec2(p0.x, y), ImVec2(p1.x, y), grid);
            std::snprintf(text, sizeof text, "%.0f km", scale * static_cast<double>(q) / 4000.0);
            dl->AddText(ImVec2(p0.x + 4.0f * k, y - ImGui::GetTextLineHeight()), labelCol, text);
        }
        for (int deg : {-60, -30, 0, 30, 60}) {
            const double rad = deg * kDeg;
            if (std::abs(rad) >= limit) continue;
            const float x = xOf(rad);
            dl->AddLine(ImVec2(x, p0.y), ImVec2(x, p1.y), grid);
        }
        if (searching) {
            const float bx = std::clamp(xOf(static_cast<double>(r.beamAzimuthRad)), p0.x, p1.x);
            dl->AddLine(ImVec2(bx, p0.y), ImVec2(bx, p1.y),
                        isIrSeeker ? colour(255, 178, 56, 230)
                                   : (illum ? colour(255, 194, 52, 255) : colour(102, 240, 186, 225)),
                        2.0f * k);
        }
        // VIS-M15: Replay-parity vertical EA jammer azimuth strobes strictly from own receiver context
        if (!isSeeker && focusedRadarCtx_ && focusedRadarCtx_->jamStrobeCount > 0u) {
            const std::uint32_t nStr = std::min(focusedRadarCtx_->jamStrobeCount, ipc::kAvionicsMaxJamStrobesV1);
            for (std::uint32_t si = 0; si < nStr; ++si) {
                const double az = static_cast<double>(focusedRadarCtx_->jamStrobeAzRad[si]);
                if (std::abs(az) > limit) continue;
                const double hw = std::max(0.025, static_cast<double>(focusedRadarCtx_->jamStrobeWidthRad[si]));
                const float sx0 = std::clamp(xOf(az - hw), p0.x, p1.x);
                const float sx1 = std::clamp(xOf(az + hw), p0.x, p1.x);
                const float scx = std::clamp(xOf(az), p0.x + 2.0f, p1.x - 2.0f);
                const float alpha01 = std::clamp(focusedRadarCtx_->jamStrobeStrengthDb[si] / 35.0f, 0.30f, 0.85f);
                dl->AddRectFilled(ImVec2(sx0, p0.y), ImVec2(sx1, p1.y),
                                  colour(216, 62, 232, static_cast<int>(alpha01 * 92.0f)));
                constexpr int kSegs = 12;
                for (int d = 0; d < kSegs; ++d) {
                    const float y0 = p0.y + size.y * (static_cast<float>(d) / static_cast<float>(kSegs));
                    const float y1 = p0.y + size.y * ((static_cast<float>(d) + 0.55f) / static_cast<float>(kSegs));
                    dl->AddLine(ImVec2(scx, y0), ImVec2(scx, y1), colour(255, 118, 255, 235), 1.6f * k);
                }
                dl->AddText(ImVec2(std::clamp(scx - 10.0f * k, p0.x + 2.0f, p1.x - 24.0f * k), p0.y + 3.0f * k),
                            colour(255, 140, 255, 255), "JAM");
            }
        }
        if (tgtValid && std::abs(tgtAz) <= limit) {
            const float tx = std::clamp(xOf(tgtAz), p0.x + 5.0f, p1.x - 5.0f);
            if (passiveAngleOnly) {
                // Passive IR/IIR seeker: bearing-only strobe (never fabricate slant range!)
                const ImU32 irCol = colour(255, 196, 68, 250);
                constexpr int kDashes = 11;
                const float spanY = std::max(10.0f, size.y - 10.0f);
                for (int di = 0; di < kDashes; ++di) {
                    const float y0 = p0.y + 5.0f + spanY * (static_cast<float>(di) / static_cast<float>(kDashes));
                    const float y1 = p0.y + 5.0f + spanY * ((static_cast<float>(di) + 0.56f) / static_cast<float>(kDashes));
                    dl->AddLine(ImVec2(tx, y0), ImVec2(tx, y1), irCol, 1.8f * k);
                }
                const float ty = p0.y + size.y * 0.42f;
                const float d = 7.5f * k;
                const ImVec2 dia[4] = {{tx, ty - d}, {tx + d, ty}, {tx, ty + d}, {tx - d, ty}};
                dl->AddPolyline(dia, 4, irCol, ImDrawFlags_Closed, 1.8f * k);
                const char* tag = "被动测角";
                const ImVec2 tsz = ImGui::CalcTextSize(tag);
                const float lx = (tx + d + 4.0f * k + tsz.x < p1.x - 3.0f) ? (tx + d + 4.0f * k) : (tx - d - 4.0f * k - tsz.x);
                dl->AddText(ImVec2(std::max(p0.x + 3.0f, lx), ty - tsz.y * 0.5f), irCol, tag);
            } else if (tgtRange <= scale) {
                const float ty = yOf(tgtRange);
                const float hb = 5.0f * k;
                const ImU32 tCol = colour(112, 224, 255, 255);
                dl->AddRect(ImVec2(tx - hb, ty - hb), ImVec2(tx + hb, ty + hb), tCol, 0.0f, 1.8f * k, ImDrawFlags_None);
                if (stt || illum) {
                    const float d = 1.9f * hb;
                    const ImVec2 dia[4] = {{tx, ty - d}, {tx + d, ty}, {tx, ty + d}, {tx - d, ty}};
                    dl->AddPolyline(dia, 4, colour(255, 212, 74, 255), ImDrawFlags_Closed, 1.7f * k);
                }
                std::snprintf(text, sizeof text, "%.1f km", tgtRange * 1e-3);
                dl->AddText(ImVec2(tx + hb + 4.0f * k, ty - ImGui::GetTextLineHeight() * 0.5f), tCol, text);
            }
        }
        // Plot own-radar tracks & DRFM/chaff false targets on B-Scope.
        // Referee/Split diagnostic views highlight false-target plots (kTactTrackFalseTarget, truth == 0);
        // Agent Fog-of-War hides that ground-truth classification and renders them identically to real tracks.
        if (!isSeeker && hasOwnState_ && !ownRadarTracks_.empty()) {
            const bool revealFalseTargets =
                !controls_ ||
                controls_->fogOfWarMode.load(std::memory_order_relaxed) != static_cast<int>(FogOfWarMode::AgentFogOfWar);
            std::uint32_t falseCount = 0u;
            for (const auto& tr : ownRadarTracks_) {
                double trAz = 0.0, trEl = 0.0, trDist = 0.0;
                bodyAzEl(ownState_, tr.positionEcef, trAz, trEl, trDist);
                const double trRng = (tr.rangeM > 1.0f) ? static_cast<double>(tr.rangeM) : trDist;
                if (!std::isfinite(trAz) || std::abs(trAz) > limit || trRng > scale) continue;
                const float px = std::clamp(xOf(trAz), p0.x + 4.0f, p1.x - 4.0f);
                const float py = yOf(trRng);
                const bool isFalse = (tr.flags & ipc::kTactTrackFalseTarget) != 0u;
                if (isFalse && revealFalseTargets) {
                    ++falseCount;
                    const float d = 5.2f * k;
                    const ImVec2 dia[4] = {{px, py - d}, {px + d, py}, {px, py + d}, {px - d, py}};
                    dl->AddPolyline(dia, 4, colour(255, 114, 238, 245), ImDrawFlags_Closed, 1.6f * k);
                } else if (isFalse || (tr.flags & ipc::kTactTrackConfirmed) != 0u) {
                    const float hb = 3.8f * k;
                    const ImU32 c = (tr.flags & ipc::kTactTrackDesignated) ? colour(255, 212, 74, 250) : colour(104, 232, 198, 235);
                    dl->AddRect(ImVec2(px - hb, py - hb), ImVec2(px + hb, py + hb), c, 0.0f, 1.4f * k, ImDrawFlags_None);
                }
            }
            if (revealFalseTargets && falseCount > 0u) {
                char ftBuf[48];
                std::snprintf(ftBuf, sizeof ftBuf, "DRFM 假目标 ×%u", static_cast<unsigned>(falseCount));
                const ImVec2 fsz = ImGui::CalcTextSize(ftBuf);
                dl->AddText(ImVec2(p1.x - fsz.x - 5.0f * k, p1.y - fsz.y - 3.0f * k), colour(255, 134, 245, 255), ftBuf);
            }
        }
    } else {
        const ImVec2 c(p0.x + size.x * 0.5f, p0.y + size.y * 0.5f);
        const float radius = std::min(size.x, size.y) * 0.46f;
        auto at = [&](double az, double rng) {
            const float f = static_cast<float>(std::clamp(rng / scale, 0.0, 1.0)) * radius;
            return ImVec2(c.x + f * static_cast<float>(std::sin(az)), c.y - f * static_cast<float>(std::cos(az)));
        };
        for (int q = 1; q <= 4; ++q) dl->AddCircle(c, radius * static_cast<float>(q) / 4.0f, grid, 56);
        for (int deg = 0; deg < 360; deg += 30) dl->AddLine(c, at(deg * kDeg, scale), grid);
        if (jammed && r.burnThroughRangeM > 100.0f && r.burnThroughRangeM < scale) {
            dl->AddCircle(c, static_cast<float>(r.burnThroughRangeM / scale) * radius, colour(255, 206, 52, 255), 56, 2.0f * k);
        }
        if (searching) dl->AddLine(c, at(static_cast<double>(r.beamAzimuthRad), scale), colour(102, 240, 186, 220), 2.0f * k);
        if (tgtValid && tgtRange <= scale) {
            const ImVec2 q = at(tgtAz, tgtRange);
            dl->AddRect(ImVec2(q.x - 5.0f * k, q.y - 5.0f * k), ImVec2(q.x + 5.0f * k, q.y + 5.0f * k),
                        colour(112, 224, 255, 255), 0.0f, 1.7f * k, ImDrawFlags_None);
        }
        if (!isSeeker && hasOwnState_ && !ownRadarTracks_.empty()) {
            for (const auto& tr : ownRadarTracks_) {
                double trAz = 0.0, trEl = 0.0, trDist = 0.0;
                bodyAzEl(ownState_, tr.positionEcef, trAz, trEl, trDist);
                const double trRng = (tr.rangeM > 1.0f) ? static_cast<double>(tr.rangeM) : trDist;
                if (!std::isfinite(trAz) || trRng > scale) continue;
                const ImVec2 q = at(trAz, trRng);
                if ((tr.flags & ipc::kTactTrackFalseTarget) != 0u) {
                    const float d = 4.8f * k;
                    const ImVec2 dia[4] = {{q.x, q.y - d}, {q.x + d, q.y}, {q.x, q.y + d}, {q.x - d, q.y}};
                    dl->AddPolyline(dia, 4, colour(255, 114, 238, 245), ImDrawFlags_Closed, 1.5f * k);
                } else if ((tr.flags & ipc::kTactTrackConfirmed) != 0u) {
                    dl->AddRect(ImVec2(q.x - 3.6f * k, q.y - 3.6f * k), ImVec2(q.x + 3.6f * k, q.y + 3.6f * k),
                                colour(104, 232, 198, 230), 0.0f, 1.4f * k, ImDrawFlags_None);
                }
            }
        }
    }

    if (!isSeeker && focusedRadarCtx_) {
        ImGui::TextDisabled("波束 %+.1f°/%+.1f° · 航迹 %u(暂定 %u) · 凹口 ±%.0f m/s",
                            static_cast<double>(r.beamAzimuthRad) / kDeg,
                            static_cast<double>(r.beamElevationRad) / kDeg,
                            static_cast<unsigned>(focusedRadarCtx_->confirmedTrackCount),
                            static_cast<unsigned>(focusedRadarCtx_->tentativeTrackCount),
                            static_cast<double>(focusedRadarCtx_->notchHalfWidthMs));
    } else {
        ImGui::TextDisabled("波束 %+.1f°/%+.1f°",
                            static_cast<double>(r.beamAzimuthRad) / kDeg,
                            static_cast<double>(r.beamElevationRad) / kDeg);
    }
}

void MissionGui::drawStandbyRadarBody() const {
    const float k = uiScale();
    ImGui::TextColored(stateColour(2), "待机 / 雷达静默");
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float h = std::max(70.0f * k, avail.y - 1.5f * ImGui::GetTextLineHeightWithSpacing());
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 size(avail.x, h);
    ImGui::InvisibleButton("standby_scope", size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    dl->AddRectFilled(p0, p1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(p0, p1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);
    const char* msg = "雷达静默 / 待机";
    const ImVec2 msz = ImGui::CalcTextSize(msg);
    dl->AddText(ImVec2(p0.x + (size.x - msz.x) * 0.5f, p0.y + (size.y - msz.y) * 0.5f), colour(124, 154, 168, 220), msg);
}

void MissionGui::drawMissileSeekerBody(const ipc::TacticalRadarVolumeWireV1* sk) const {
    const float k = uiScale();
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
        const float footerH = 1.6f * ImGui::GetTextLineHeightWithSpacing();
        const float side = std::max(84.0f * k, std::min(avail.x, avail.y - footerH));
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton("seeker_thermal_fpa", ImVec2(avail.x, side));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 sq0(p0.x + (avail.x - side) * 0.5f, p0.y);
        const ImVec2 sq1(sq0.x + side, sq0.y + side);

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
                                  seekerIronbow_ ? seekerIronbowHeat(v) : seekerGreyHeat(v));
            }
        }
        if ((t.flags & ipc::WeaponDiagnosticCentroidV1) != 0u) {
            const float x = sq0.x + static_cast<float>((t.centroidColumn + 0.5) / static_cast<double>(t.width)) * side;
            const float y = sq0.y + static_cast<float>((t.centroidRow + 0.5) / static_cast<double>(t.height)) * side;
            const float g = 8.0f * k;
            dl->AddRect(ImVec2(x - g, y - g), ImVec2(x + g, y + g), colour(52, 255, 212, 255), 0.0f, 1.8f * k, ImDrawFlags_None);
            dl->AddLine(ImVec2(x - g * 1.5f, y), ImVec2(x + g * 1.5f, y), colour(52, 255, 212, 220), 1.2f * k);
            dl->AddLine(ImVec2(x, y - g * 1.5f), ImVec2(x, y + g * 1.5f), colour(52, 255, 212, 220), 1.2f * k);
        }
        dl->AddRect(sq0, sq1, colour(92, 168, 146, 220), 3.0f * k, 1.4f, ImDrawFlags_None);
        ImGui::TextDisabled("质心 SNR %.1f · 选中团块 #%u", t.centroidSnrAmplitude, static_cast<unsigned>(t.selectedBlob));
        return;
    }

    if (hasRfDiag) {
        const auto& rf = weaponDiag_->rf;
        ImGui::TextColored(tint(0.35f, 0.94f, 0.56f), "RF 导引头 %.2f GHz · CFAR 峰值 %u",
                           rf.frequencyHz * 1e-9, static_cast<unsigned>(rf.peakCount));
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float h = std::max(84.0f * k, avail.y - 1.6f * ImGui::GetTextLineHeightWithSpacing());
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, h);
        ImGui::InvisibleButton("seeker_rf_rd", sz);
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
                dl->AddRectFilled(ImVec2(x, y), ImVec2(x + cw, y + ch), seekerIronbowHeat(lvl));
            }
        }
        dl->AddRect(p0, p1, colour(74, 118, 128, 200), 3.0f * k);
        ImGui::TextDisabled("PRF %.1f kHz · CFAR 截获 %u", rf.prfHz * 1e-3, static_cast<unsigned>(rf.peakCount));
        return;
    }

    if (!sk) {
        drawStandbyRadarBody();
        return;
    }

    // Native gimbal Az/El seeker boresight display directly from TacticalRadarVolumeWireV1 (kTactRadarSeeker)
    const bool isIr = (sk->mode == 3u || sk->mode == 4u);
    const bool stt = (sk->flags & ipc::kTactRadarSttLock) != 0u;
    const bool hasTgt = (sk->flags & ipc::kTactRadarHasTarget) != 0u;
    const char* code = (sk->mode == 1u) ? "ARH" : (sk->mode == 2u) ? "SARH" : (sk->mode == 4u) ? "IIR" : "IR";
    const char* kind = (sk->mode == 1u) ? "主动雷达导引头"
                     : (sk->mode == 2u) ? "半主动雷达导引头"
                     : (sk->mode == 4u) ? "红外成像导引头"
                                        : "红外导引头";
    const char* phase = (sk->payloadIndex == 1u) ? "中段制导"
                      : (sk->payloadIndex == 2u) ? "搜索截获"
                      : (sk->payloadIndex == 3u) ? "末段锁定"
                      : (sk->payloadIndex == 4u) ? "目标丢失"
                                                 : (stt ? "末段锁定" : "导引中");
    ImGui::TextColored(isIr ? tint(1.0f, 0.72f, 0.28f) : tint(0.36f, 0.94f, 0.62f), "%s", code);
    ImGui::SameLine();
    ImGui::Text("%s", kind);
    ImGui::SameLine();
    ImGui::TextColored(stt ? warningText() : cautionText(), "[%s]", phase);
    ImGui::TextDisabled("框架极限 ±%.0f° · 瞬时视场 ±%.1f° · Ma %.2f",
                        static_cast<double>(sk->azimuthHalfWidthRad) / kDeg,
                        static_cast<double>(sk->elevationHalfWidthRad) / kDeg,
                        hasOwnState_ ? ownState_.mach : 0.0);

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float h = std::max(90.0f * k, avail.y - 1.6f * ImGui::GetTextLineHeightWithSpacing());
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 sz(avail.x, h);
    ImGui::InvisibleButton("seeker_gimbal_scope", sz);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);
    const ImVec2 ctr(p0.x + sz.x * 0.5f, p0.y + sz.y * 0.5f);
    const float rad = std::min(sz.x, sz.y) * 0.44f;

    dl->AddRectFilled(p0, p1, isIr ? colour(15, 11, 8, 252) : colour(5, 14, 19, 252), 4.0f * k);
    const ImU32 ringCol = isIr ? colour(255, 178, 66, 210) : colour(72, 232, 166, 210);
    const ImU32 gridCol = (ringCol & 0x00FFFFFFu) | 0x55000000u;
    dl->AddCircle(ctr, rad, ringCol, 56, 1.5f * k);
    dl->AddCircle(ctr, rad * 0.55f, gridCol, 40, 1.0f);
    dl->AddCircle(ctr, rad * 0.22f, gridCol, 32, 1.0f);
    dl->AddLine(ImVec2(ctr.x - rad, ctr.y), ImVec2(ctr.x + rad, ctr.y), gridCol, 1.0f);
    dl->AddLine(ImVec2(ctr.x, ctr.y - rad), ImVec2(ctr.x, ctr.y + rad), gridCol, 1.0f);
    // Missile body boresight cross
    const float bc = 5.0f * k;
    dl->AddLine(ImVec2(ctr.x - bc, ctr.y), ImVec2(ctr.x + bc, ctr.y), colour(220, 236, 246, 210), 1.3f * k);
    dl->AddLine(ImVec2(ctr.x, ctr.y - bc), ImVec2(ctr.x, ctr.y + bc), colour(220, 236, 246, 210), 1.3f * k);

    const double maxGim = std::max(0.20, static_cast<double>(sk->azimuthHalfWidthRad));
    const float gx = ctr.x + static_cast<float>(std::clamp(static_cast<double>(sk->beamAzimuthRad) / maxGim, -0.92, 0.92)) * rad;
    const float gy = ctr.y - static_cast<float>(std::clamp(static_cast<double>(sk->beamElevationRad) / maxGim, -0.92, 0.92)) * rad;

    // Seeker instantaneous FOV circle + lock gate
    const float fovR = std::clamp(static_cast<float>(static_cast<double>(sk->elevationHalfWidthRad) / maxGim) * rad, 8.0f * k, rad * 0.42f);
    dl->AddCircle(ImVec2(gx, gy), fovR, stt ? colour(255, 88, 74, 240) : ringCol, 32, 1.6f * k);
    const float box = 7.5f * k;
    dl->AddRect(ImVec2(gx - box, gy - box), ImVec2(gx + box, gy + box),
                stt ? colour(255, 88, 74, 255) : ringCol, 0.0f, 1.8f * k, ImDrawFlags_None);
    dl->AddLine(ctr, ImVec2(gx, gy), (ringCol & 0x00FFFFFFu) | 0x80000000u, 1.1f * k);

    if (hasTgt && hasOwnState_) {
        double tAz = 0.0, tEl = 0.0, distM = 0.0;
        bodyAzEl(ownState_, sk->targetEcef, tAz, tEl, distM);
        if (std::isfinite(tAz) && std::isfinite(tEl)) {
            const float tx = ctr.x + static_cast<float>(std::clamp(tAz / maxGim, -0.92, 0.92)) * rad;
            const float ty = ctr.y - static_cast<float>(std::clamp(tEl / maxGim, -0.92, 0.92)) * rad;
            const float d = 5.5f * k;
            const ImVec2 dia[4] = {{tx, ty - d}, {tx + d, ty}, {tx, ty + d}, {tx - d, ty}};
            dl->AddPolyline(dia, 4, colour(255, 224, 86, 255), ImDrawFlags_Closed, 1.8f * k);
        }
    }
    dl->AddRect(p0, p1, colour(72, 112, 126, 175), 4.0f * k);

    if (sk->targetRangeM > 1.0f) {
        ImGui::TextDisabled("框架角 %+.1f°/%+.1f° · 斜距 %.1f km · 过载 %.1fG",
                            static_cast<double>(sk->beamAzimuthRad) / kDeg,
                            static_cast<double>(sk->beamElevationRad) / kDeg,
                            static_cast<double>(sk->targetRangeM) * 1e-3,
                            hasOwnState_ ? ownState_.loadFactor : 0.0);
    } else {
        ImGui::TextDisabled("框架角 %+.1f°/%+.1f° · 被动测角 · 过载 %.1fG",
                            static_cast<double>(sk->beamAzimuthRad) / kDeg,
                            static_cast<double>(sk->beamElevationRad) / kDeg,
                            hasOwnState_ ? ownState_.loadFactor : 0.0);
    }
}

// ============================================================================
// Plugin 2: Authentic Native Signal-Level Green-Phosphor Range-Doppler ONLY
//           (Zero fabricated data; original MissionGui 1944c190 phosphor ramp)
// ============================================================================
void MissionGui::drawRangeDopplerPanel(const DockRect& rect, std::uint32_t activePanels) const {
    const float k = uiScale() * rect.fontScale;
    ImGui::SetNextWindowPos(ImVec2(rect.x, rect.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(rect.w, rect.h), ImGuiCond_Always);
    const bool hasLiveRd = mirrored_ && valid_ && record_->rangeDoppler.radar < record_->radarCount &&
                           record_->radars[record_->rangeDoppler.radar].signalLevel &&
                           record_->rangeDoppler.rows > 0 && record_->rangeDoppler.columns > 0;
    const bool hasStreamRd = focusedRdMap_.has_value() && focusedRdMap_->rows > 0 && focusedRdMap_->columns > 0;
    const char* desig = "";
    if (hasLiveRd) {
        const auto& rad = record_->radars[record_->rangeDoppler.radar];
        if (rad.payload < record_->payloadCount) desig = record_->payloads[rad.payload].designation;
    } else if (hasStreamRd) {
        desig = focusedRdMap_->designation;
    }
    char title[128];
    std::snprintf(title, sizeof title, "原生距离-多普勒 %s###rd_panel", desig);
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
    if (!beginMandatoryPanel(title, winFlags)) {
        ImGui::End();
        if (rect.dockedBorderless) {
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
        }
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    if (rect.dockedBorderless && !mirrored_ && !replayMode_ && !hasOwnState_) {
        const ImVec2 av = ImGui::GetContentRegionAvail();
        const char* msg = "当前无聚焦载具";
        const ImVec2 tsz = ImGui::CalcTextSize(msg);
        ImGui::SetCursorPos(ImVec2(std::max(8.0f, (av.x - tsz.x) * 0.5f), std::max(12.0f, (av.y - tsz.y) * 0.45f)));
        ImGui::TextDisabled("%s", msg);
    } else if (hasLiveRd) {
        drawNativeRangeDoppler(record_->rangeDoppler);
    } else if (hasStreamRd) {
        drawNativeRangeDopplerWire(*focusedRdMap_);
    } else {
        ImGui::TextColored(cautionText(), "当前无原生信号级 R-D 矩阵数据");
        ImGui::TextWrapped("仅显示信号级雷达处理器实时或回放流输出的 128×64 距离-多普勒矩阵。");
    }
    if (!rect.dockedBorderless) {
        drawDismissButton(kPanelSignal, activePanels);
    }
    ImGui::End();
    if (rect.dockedBorderless) {
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(3);
    }
}

void MissionGui::drawNativeRangeDopplerWire(const ipc::AvionicsRangeDopplerWireV1& rd) const {
    const float k = uiScale();
    const int rows = static_cast<int>(std::min(rd.rows, ipc::kAvionicsRdMaxRowsV1));
    const int cols = static_cast<int>(std::min(rd.columns, ipc::kAvionicsRdMaxColsV1));
    ImGui::TextDisabled("PRF %.1f kHz · 模糊距离 %.1f km × %.0f m/s",
                        static_cast<double>(rd.prfHz) * 1e-3,
                        static_cast<double>(rd.ambiguousRangeM) * 1e-3,
                        static_cast<double>(rd.ambiguousRateMs));

    const float axisW = ImGui::CalcTextSize("00.0").x + 4.0f * k;
    const float axisH = ImGui::GetTextLineHeightWithSpacing();
    const float footerH = 1.6f * ImGui::GetTextLineHeightWithSpacing();
    ImVec2 avail = ImGui::GetContentRegionAvail();
    avail.y -= footerH;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size(std::max(60.0f * k, avail.x - axisW), std::max(60.0f * k, avail.y - axisH));
    ImGui::InvisibleButton("rd_native_wire", ImVec2(size.x + axisW, size.y + axisH));
    const bool hovered = ImGui::IsItemHovered();
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0(origin.x + axisW, origin.y), p1(p0.x + size.x, p0.y + size.y);

    dl->AddRectFilled(p0, p1, colour(0, 0, 0, 255));
    const float cw = size.x / static_cast<float>(cols);
    const float ch = size.y / static_cast<float>(rows);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int q = rd.db[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
            if (q < 12) continue;
            const float x = p0.x + static_cast<float>(c) * cw;
            const float y = p1.y - static_cast<float>(r + 1) * ch;
            dl->AddRectFilled(ImVec2(x, y), ImVec2(x + cw, y + ch), phosphorGreenHeat(q));
        }
    }

    const int colBin = std::max<int>(1, static_cast<int>(rd.columnBin));
    const int rowBin = std::max<int>(1, static_cast<int>(rd.rowBin));
    const int filters = cols * colBin;
    const double va = static_cast<double>(rd.ambiguousRateMs);
    auto xAt = [&](double closing) {
        double f = closing / va;
        f -= std::floor(f + 0.5);
        return p0.x + static_cast<float>((f + 0.5) * static_cast<double>(filters) / static_cast<double>(colBin)) * cw;
    };
    auto yAt = [&](double rangeM) { return p1.y - static_cast<float>((rangeM - rd.firstRangeM) / rd.rowM) * ch; };
    const ImU32 grid = colour(60, 70, 80, 255);
    const ImU32 labelCol = colour(150, 160, 170, 255);
    const ImU32 notch = colour(90, 140, 255, 220);

    if (std::isfinite(rd.mainBeamRateMs) && rd.notchMs > 0.0f) {
        const double centre = -static_cast<double>(rd.mainBeamRateMs);
        for (double edge : {centre - rd.notchMs, centre + rd.notchMs}) {
            const float x = xAt(edge);
            dl->AddLine(ImVec2(x, p0.y), ImVec2(x, p1.y), notch, 1.0f * k);
        }
    }
    if (std::isfinite(rd.altitudeM) && rd.notchMs > 0.0f && rd.ambiguousRangeM > 0.0f) {
        const double folded = std::fmod(static_cast<double>(rd.altitudeM), static_cast<double>(rd.ambiguousRangeM));
        const float y = yAt(folded);
        dl->AddRect(ImVec2(xAt(-rd.notchMs), y - 2.5f * static_cast<float>(rowBin) * ch),
                    ImVec2(xAt(rd.notchMs), y + 2.5f * static_cast<float>(rowBin) * ch),
                    notch, 0.0f, 1.0f * k, ImDrawFlags_None);
    }
    for (std::uint16_t i = 0; i < rd.peakCount && i < ipc::kAvionicsRdMaxPeaksV1; ++i) {
        const ImVec2 c(p0.x + (static_cast<float>(rd.peakCol[i]) + 0.5f) * cw,
                       p1.y - (static_cast<float>(rd.peakRow[i]) + 0.5f) * ch);
        dl->AddCircle(c, std::max(4.0f * k, 0.8f * std::max(cw, ch)), colour(255, 80, 200, 255), 16, 1.5f * k);
    }

    char text[32];
    const double top = rd.firstRangeM + static_cast<double>(rows) * static_cast<double>(rd.rowM);
    const double step = top > 20e3 ? 5e3 : top > 8e3 ? 2e3 : 1e3;
    for (double rr = step; rr < top; rr += step) {
        const float y = yAt(rr);
        if (y < p0.y || y > p1.y) continue;
        dl->AddLine(ImVec2(p0.x - 3.0f * k, y), ImVec2(p0.x, y), grid);
        std::snprintf(text, sizeof text, "%.0f", rr * 1e-3);
        dl->AddText(ImVec2(origin.x, y - ImGui::GetTextLineHeight() * 0.5f), labelCol, text);
    }
    const double vStep = va > 300.0 ? 100.0 : va > 120.0 ? 50.0 : 25.0;
    const double halfVa = 0.5 * va;
    for (double v = -std::floor(halfVa / vStep) * vStep; v <= halfVa; v += vStep) {
        const float x = p0.x + static_cast<float>((v / va + 0.5)) * size.x;
        dl->AddLine(ImVec2(x, p1.y), ImVec2(x, p1.y + 3.0f * k), grid);
        std::snprintf(text, sizeof text, "%+.0f", v);
        dl->AddText(ImVec2(x - ImGui::CalcTextSize(text).x * 0.5f, p1.y + 3.0f * k), labelCol, text);
    }
    dl->AddRect(p0, p1, grid);

    if (hovered && mouse.x >= p0.x && mouse.x < p1.x && mouse.y >= p0.y && mouse.y < p1.y) {
        const int c = std::clamp(static_cast<int>((mouse.x - p0.x) / cw), 0, cols - 1);
        const int r = std::clamp(static_cast<int>((p1.y - mouse.y) / ch), 0, rows - 1);
        const int q = rd.db[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
        const double rngKm = (rd.firstRangeM + (static_cast<double>(r) + 0.5) * static_cast<double>(rd.rowM)) * 1e-3;
        const double vel = ((static_cast<double>(c) + 0.5) / static_cast<double>(cols) - 0.5) * va;
        ImGui::TextDisabled("%.1f km · %+.0f m/s · +%.1f dB", rngKm, vel, static_cast<double>(q) * 0.25);
    } else {
        ImGui::TextDisabled("CFAR 峰值 %u · 蓝线=主瓣/高度杂波凹口", static_cast<unsigned>(rd.peakCount));
    }
}

void MissionGui::drawNativeRangeDoppler(const ipc::MissionRangeDoppler& rd) const {
    const float k = uiScale();
    const int rows = rd.rows, cols = rd.columns;
    ImGui::TextDisabled("PRF %.1f kHz · 模糊距离 %.1f km × %.0f m/s",
                        static_cast<double>(rd.prfHz) * 1e-3,
                        static_cast<double>(rd.ambiguousRangeM) * 1e-3,
                        static_cast<double>(rd.ambiguousRateMs));

    const float axisW = ImGui::CalcTextSize("00.0").x + 4.0f * k;
    const float axisH = ImGui::GetTextLineHeightWithSpacing();
    const float footerH = 1.6f * ImGui::GetTextLineHeightWithSpacing();
    ImVec2 avail = ImGui::GetContentRegionAvail();
    avail.y -= footerH;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 size(std::max(60.0f * k, avail.x - axisW), std::max(60.0f * k, avail.y - axisH));
    ImGui::InvisibleButton("rd_native", ImVec2(size.x + axisW, size.y + axisH));
    const bool hovered = ImGui::IsItemHovered();
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0(origin.x + axisW, origin.y), p1(p0.x + size.x, p0.y + size.y);

    // Pure black CRT phosphor canvas (exact original MissionGui appearance)
    dl->AddRectFilled(p0, p1, colour(0, 0, 0, 255));
    const float cw = size.x / static_cast<float>(cols);
    const float ch = size.y / static_cast<float>(rows);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int q = rd.db[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
            if (q < 12) continue;
            const float x = p0.x + static_cast<float>(c) * cw;
            const float y = p1.y - static_cast<float>(r + 1) * ch;
            dl->AddRectFilled(ImVec2(x, y), ImVec2(x + cw, y + ch), phosphorGreenHeat(q));
        }
    }

    const int filters = cols * rd.columnBin;
    const double va = rd.ambiguousRateMs;
    auto xAt = [&](double closing) {
        double f = closing / va;
        f -= std::floor(f + 0.5);
        return p0.x + static_cast<float>((f + 0.5) * static_cast<double>(filters) / static_cast<double>(rd.columnBin)) * cw;
    };
    auto yAt = [&](double rangeM) { return p1.y - static_cast<float>((rangeM - rd.firstRangeM) / rd.rowM) * ch; };
    const ImU32 grid = colour(60, 70, 80, 255);
    const ImU32 labelCol = colour(150, 160, 170, 255);
    const ImU32 notch = colour(90, 140, 255, 220);

    if (std::isfinite(rd.mainBeamRateMs) && rd.notchMs > 0.0f) {
        const double centre = -static_cast<double>(rd.mainBeamRateMs);
        for (double edge : {centre - rd.notchMs, centre + rd.notchMs}) {
            const float x = xAt(edge);
            dl->AddLine(ImVec2(x, p0.y), ImVec2(x, p1.y), notch, 1.0f * k);
        }
    }
    if (std::isfinite(rd.altitudeM) && rd.notchMs > 0.0f && rd.ambiguousRangeM > 0.0f) {
        const double folded = std::fmod(static_cast<double>(rd.altitudeM), static_cast<double>(rd.ambiguousRangeM));
        const float y = yAt(folded);
        dl->AddRect(ImVec2(xAt(-rd.notchMs), y - 2.5f * static_cast<float>(rd.rowBin) * ch),
                    ImVec2(xAt(rd.notchMs), y + 2.5f * static_cast<float>(rd.rowBin) * ch),
                    notch, 0.0f, 1.0f * k, ImDrawFlags_None);
    }
    for (std::uint32_t i = 0; i < rd.peakCount && i < ipc::kRangeDopplerPeaks; ++i) {
        const ImVec2 c(p0.x + (static_cast<float>(rd.peakColumn[i]) + 0.5f) * cw,
                       p1.y - (static_cast<float>(rd.peakRow[i]) + 0.5f) * ch);
        dl->AddCircle(c, std::max(4.0f * k, 0.8f * std::max(cw, ch)), colour(255, 80, 200, 255), 16, 1.5f * k);
    }

    char text[32];
    const double top = rd.firstRangeM + static_cast<double>(rows) * static_cast<double>(rd.rowM);
    const double step = top > 20e3 ? 5e3 : top > 8e3 ? 2e3 : 1e3;
    for (double rr = step; rr < top; rr += step) {
        const float y = yAt(rr);
        if (y < p0.y || y > p1.y) continue;
        dl->AddLine(ImVec2(p0.x - 3.0f * k, y), ImVec2(p0.x, y), grid);
        std::snprintf(text, sizeof text, "%.0f", rr * 1e-3);
        dl->AddText(ImVec2(origin.x, y - ImGui::GetTextLineHeight() * 0.5f), labelCol, text);
    }
    const double vStep = va > 300.0 ? 100.0 : va > 120.0 ? 50.0 : 25.0;
    const double halfVa = 0.5 * va;
    for (double v = -std::floor(halfVa / vStep) * vStep; v <= halfVa; v += vStep) {
        const float x = p0.x + static_cast<float>((v / va + 0.5)) * size.x;
        dl->AddLine(ImVec2(x, p1.y), ImVec2(x, p1.y + 3.0f * k), grid);
        std::snprintf(text, sizeof text, "%+.0f", v);
        dl->AddText(ImVec2(x - ImGui::CalcTextSize(text).x * 0.5f, p1.y + 3.0f * k), labelCol, text);
    }
    dl->AddRect(p0, p1, grid);

    if (hovered && mouse.x >= p0.x && mouse.x < p1.x && mouse.y >= p0.y && mouse.y < p1.y) {
        const int c = std::clamp(static_cast<int>((mouse.x - p0.x) / cw), 0, cols - 1);
        const int r = std::clamp(static_cast<int>((p1.y - mouse.y) / ch), 0, rows - 1);
        const int q = rd.db[static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(c)];
        const double rngKm = (rd.firstRangeM + (static_cast<double>(r) + 0.5) * static_cast<double>(rd.rowM)) * 1e-3;
        const double vel = ((static_cast<double>(c) + 0.5) / static_cast<double>(cols) - 0.5) * va;
        ImGui::TextDisabled("%.1f km · %+.0f m/s · +%.1f dB", rngKm, vel, static_cast<double>(q) * 0.25);
    } else {
        ImGui::TextDisabled("CFAR 峰值 %u · 蓝线=主瓣/高度杂波凹口", static_cast<unsigned>(rd.peakCount));
    }
}

// ============================================================================
// Plugin 3: Strictly Own-Platform EA Transmitter & 360° Polar RWR Threat Ring
//           (NEVER peeks enemy jammer ERP, frequency, or true range!)
// ============================================================================
void MissionGui::drawEwPanel(const DockRect& rect, std::uint32_t activePanels) const {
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
    if (!beginMandatoryPanel("360° RWR 威胁环与电子战###ew_panel", winFlags)) {
        ImGui::End();
        if (rect.dockedBorderless) {
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
        }
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    if (rect.dockedBorderless && !mirrored_ && !replayMode_ && !hasOwnState_) {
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

    // 1. Own platform's OWN active optical DIRCM turrets & RF EA transmitters
    for (const auto& b : ownDircmBeams_) {
        ImGui::TextColored(tint(0.30f, 1.0f, 0.78f), "本机 DIRCM 激光 · %.1f µm · %.1f W · %.1f km",
                           static_cast<double>(b.wavelengthUm), static_cast<double>(b.powerW),
                           static_cast<double>(b.rangeM) * 1e-3);
    }
    for (const auto& j : ownJammers_) {
        if ((j.flags & ipc::kTactJamDrfmDeceptive) != 0u) {
            ImGui::TextColored(tint(0.98f, 0.48f, 1.0f), "本机 DRFM 欺骗 · %.1f GHz · %.0f dBW · %.0f MHz",
                               static_cast<double>(j.frequencyGhz), static_cast<double>(j.erpDbw),
                               static_cast<double>(j.bandwidthMhz));
        } else {
            ImGui::TextColored(tint(0.84f, 0.56f, 1.0f), "本机干扰 · %.1f GHz · %.0f dBW · %.0f MHz",
                               static_cast<double>(j.frequencyGhz), static_cast<double>(j.erpDbw),
                               static_cast<double>(j.bandwidthMhz));
        }
    }
    if (!focusedRadars_.empty() && (focusedRadars_[0].flags & ipc::kTactRadarJammed) != 0u) {
        ImGui::TextColored(cautionText(), "接收机底噪抬升 +%.1f dB",
                           static_cast<double>(focusedRadars_[0].jammerRatioDb));
    }

    // 2. Authentic 360° Polar RWR Threat Scope (strictly bearing-only / threat-ring priority, ZERO truth range!)
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float tableReserve = focusedEsm_.empty() ? (1.8f * ImGui::GetTextLineHeightWithSpacing())
                                                   : std::min(88.0f * k, avail.y * 0.34f);
    const float scopeSide = std::clamp(std::min(avail.x, avail.y - tableReserve - 1.5f * ImGui::GetTextLineHeightWithSpacing()),
                                       92.0f * k, 210.0f * k);
    const float offsetX = std::max(0.0f, (avail.x - scopeSide) * 0.5f);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + offsetX);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("rwr_polar_scope", ImVec2(scopeSide, scopeSide));
    ImDrawList* dl = ImGui::GetWindowDrawList();

    const ImVec2 center(p0.x + scopeSide * 0.5f, p0.y + scopeSide * 0.5f);
    const float R = scopeSide * 0.46f;
    // Deep cockpit CRT green-phosphor circular RWR face
    dl->AddCircleFilled(center, R + 3.0f * k, colour(4, 15, 11, 250), 64);
    dl->AddCircle(center, R + 3.0f * k, colour(58, 168, 112, 210), 64, 1.5f * k);
    // 3 concentric lethality rings (inner = lethal/lock, middle = track, outer = search/EW)
    dl->AddCircle(center, R * 0.34f, colour(42, 112, 74, 130), 48, 1.0f);
    dl->AddCircle(center, R * 0.67f, colour(42, 112, 74, 150), 48, 1.0f);
    dl->AddCircle(center, R,         colour(56, 156, 102, 195), 64, 1.1f);
    // 30° bezel tick marks
    for (int deg = 0; deg < 360; deg += 30) {
        const double rad = deg * kDeg;
        const float sn = static_cast<float>(std::sin(rad));
        const float cs = static_cast<float>(std::cos(rad));
        const float rIn = (deg % 90 == 0) ? (R * 0.86f) : (R * 0.92f);
        dl->AddLine(ImVec2(center.x + sn * rIn, center.y - cs * rIn),
                    ImVec2(center.x + sn * R,   center.y - cs * R),
                    colour(64, 178, 118, 210), (deg % 90 == 0) ? 1.4f * k : 1.0f);
    }
    // Own-ship nose-up center cross silhouette
    const float ac = 5.5f * k;
    dl->AddLine(ImVec2(center.x, center.y - ac * 1.3f), ImVec2(center.x, center.y + ac), colour(96, 245, 162, 245), 1.5f * k);
    dl->AddLine(ImVec2(center.x - ac, center.y), ImVec2(center.x + ac, center.y), colour(96, 245, 162, 245), 1.5f * k);
    dl->AddLine(ImVec2(center.x - ac * 0.45f, center.y + ac * 0.75f), ImVec2(center.x + ac * 0.45f, center.y + ac * 0.75f),
                colour(96, 245, 162, 245), 1.3f * k);

    // Plot strictly own RWR/ESM bearing-only intercepts (ring radius determined by lethality/mode + received dBm ONLY!)
    const float pulse = 0.55f + 0.45f * static_cast<float>(std::sin(simTime_ * 9.0));
    for (std::size_t i = 0; i < std::min<std::size_t>(focusedEsm_.size(), 12u); ++i) {
        const auto& e = focusedEsm_[i];
        const double azDeg = hasOwnState_ ? bodyRayAzimuthDeg(ownState_, e.rayDirEcef) : 0.0;
        const double azRad = azDeg * kDeg;
        const float sn = static_cast<float>(std::sin(azRad));
        const float cs = static_cast<float>(std::cos(azRad));

        // Threat ring radius strictly by emitter mode & received power (never truth range!)
        const float pwrNorm = std::clamp((static_cast<float>(e.receivedDbm) + 95.0f) / 65.0f, 0.0f, 1.0f);
        float ringFrac = 0.84f - 0.14f * pwrNorm;
        ImU32 symCol = colour(88, 242, 134, 250);
        const char* glyph = "S";
        bool critical = (e.flags & ipc::kTactEsmWarning) != 0u;
        switch (e.emitterMode) {
        case 5: // Seeker (missile active)
            ringFrac = 0.30f;
            symCol = colour(255, 68, 72, 255);
            glyph = "M";
            critical = true;
            break;
        case 2: // Illuminator / Lock
            ringFrac = 0.38f;
            symCol = colour(255, 86, 68, 255);
            glyph = "L";
            critical = true;
            break;
        case 1: // Tracking radar
            ringFrac = 0.56f;
            symCol = colour(255, 208, 66, 255);
            glyph = "T";
            break;
        case 3: // Jammer strobe
            ringFrac = 0.78f;
            symCol = colour(232, 108, 255, 255);
            glyph = "J";
            break;
        case 4: // Datalink
            ringFrac = 0.86f;
            symCol = colour(88, 212, 248, 230);
            glyph = "D";
            break;
        default: // Search radar
            ringFrac = 0.80f - 0.12f * pwrNorm;
            symCol = colour(88, 242, 134, 245);
            glyph = "S";
            break;
        }
        const ImVec2 rimPt(center.x + sn * R, center.y - cs * R);
        const ImVec2 symPt(center.x + sn * R * ringFrac, center.y - cs * R * ringFrac);
        // Bearing-only radial strobe line (never terminates at truth range!)
        dl->AddLine(center, rimPt, (symCol & 0x00FFFFFFu) | 0x48000000u, critical ? 1.5f * k : 1.0f * k);
        if (critical) {
            const float d = (7.2f + 2.2f * pulse) * k;
            const ImVec2 dia[4] = {{symPt.x, symPt.y - d}, {symPt.x + d, symPt.y}, {symPt.x, symPt.y + d}, {symPt.x - d, symPt.y}};
            dl->AddPolyline(dia, 4, symCol, 1.8f * k, ImDrawFlags_Closed);
        } else {
            dl->AddCircle(symPt, 6.2f * k, symCol, 16, 1.3f * k);
        }
        const ImVec2 tsz = ImGui::CalcTextSize(glyph);
        dl->AddText(ImVec2(symPt.x - tsz.x * 0.5f, symPt.y - tsz.y * 0.5f), symCol, glyph);
    }

    // 3. Compact own intercept readout table
    if (focusedEsm_.empty()) {
        ImGui::TextDisabled("空域静默 · 当前未截获外部辐射源（纯本机接收）");
    } else if (ImGui::BeginTable("own_esm", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("类型");
        ImGui::TableSetupColumn("方位");
        ImGui::TableSetupColumn("电平");
        ImGui::TableSetupColumn("状态");
        ImGui::TableHeadersRow();
        for (std::size_t i = 0; i < std::min<std::size_t>(focusedEsm_.size(), 4u); ++i) {
            const auto& e = focusedEsm_[i];
            const bool warn = (e.flags & ipc::kTactEsmWarning) != 0u;
            const bool hasGeo = (e.flags & ipc::kTactEsmHasGeo) != 0u && e.crlbCep50M > 1.0f;
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            if (warn) ImGui::TextColored(warningText(), "%s", emitterModeName(e.emitterMode));
            else ImGui::TextUnformatted(emitterModeName(e.emitterMode));
            ImGui::TableSetColumnIndex(1);
            if (hasOwnState_) ImGui::Text("%+.0f°", bodyRayAzimuthDeg(ownState_, e.rayDirEcef));
            else ImGui::TextUnformatted("--");
            ImGui::TableSetColumnIndex(2);
            ImGui::Text("%.0f dBm", static_cast<double>(e.receivedDbm));
            ImGui::TableSetColumnIndex(3);
            if (hasGeo) ImGui::Text("CEP %.0fm", static_cast<double>(e.crlbCep50M));
            else ImGui::TextDisabled("仅测向");
        }
        ImGui::EndTable();
    }
    if (!rect.dockedBorderless) {
        drawDismissButton(kPanelEw, activePanels);
    }
    ImGui::End();
    if (rect.dockedBorderless) {
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(3);
    }
}

// ============================================================================
// Plugin 4: Cockpit Primary Flight Display (PFD) + Live 2-D FCS Schematic
//           + Multi-Engine (1..8) / Rotor Propulsion Instrument MFD
// ============================================================================
void MissionGui::drawAeroPanel(const DockRect& rect, std::uint32_t activePanels) const {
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
    if (!beginMandatoryPanel("飞行仪表与飞控推进###aero_panel", winFlags)) {
        ImGui::End();
        if (rect.dockedBorderless) {
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
        }
        return;
    }
    ImGui::SetWindowFontScale(rect.fontScale);

    if (!hasOwnState_) {
        if (rect.dockedBorderless) {
            const ImVec2 av = ImGui::GetContentRegionAvail();
            const char* msg = "当前无聚焦载具";
            const ImVec2 tsz = ImGui::CalcTextSize(msg);
            ImGui::SetCursorPos(ImVec2(std::max(8.0f, (av.x - tsz.x) * 0.5f), std::max(12.0f, (av.y - tsz.y) * 0.45f)));
            ImGui::TextDisabled("%s", msg);
        } else {
            ImGui::TextDisabled("暂无状态数据");
            drawDismissButton(kPanelAero, activePanels);
        }
        ImGui::End();
        if (rect.dockedBorderless) {
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(3);
        }
        return;
    }
    const auto& s = ownState_;
    const double rollRad = s.eulerRad[0];
    const double pitchRad = s.eulerRad[1];
    const double hdgDeg = std::fmod(units::radiansToDegrees(s.eulerRad[2]) + 360.0, 360.0);
    const double alphaDeg = units::radiansToDegrees(s.alphaRad);
    const double betaDeg = units::radiansToDegrees(s.betaRad);
    const double vsiMs = -s.velocityNedMs[2];

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float footerH = 1.6f * ImGui::GetTextLineHeightWithSpacing();
    const float bodyH = std::max(150.0f * k, avail.y - footerH);
    const float pfdH = std::max(92.0f * k, bodyH * 0.53f);
    const float lowerH = std::max(54.0f * k, bodyH - pfdH - 6.0f * k);

    // ------------------------------------------------------------------------
    // 1. Primary Flight Display (Artificial Horizon + Pitch Ladder + Bank Arc + Airdata)
    // ------------------------------------------------------------------------
    {
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, pfdH);
        ImGui::InvisibleButton("pfd_horizon", sz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);

        const float tapeW = std::clamp(sz.x * 0.19f, 52.0f * k, 72.0f * k);
        const ImVec2 h0(p0.x + tapeW, p0.y);
        const ImVec2 h1(p1.x - tapeW, p1.y);
        const ImVec2 ctr((h0.x + h1.x) * 0.5f, (h0.y + h1.y) * 0.54f);
        const float adiW = std::max(40.0f * k, h1.x - h0.x);
        const float adiH = std::max(40.0f * k, h1.y - h0.y);

        // Background frame
        dl->AddRectFilled(p0, p1, colour(9, 13, 20, 255), 5.0f * k);

        // Clipped rotating attitude horizon
        dl->PushClipRect(h0, h1, true);
        const float cr = static_cast<float>(std::cos(rollRad));
        const float sr = static_cast<float>(std::sin(rollRad));
        // Screen horizon right vector (+cos, -sin) and sky-up vector (-sin, -cos)
        const ImVec2 hVec(cr, -sr);
        const ImVec2 uVec(-sr, -cr);
        const float pxPerDeg = adiH / 54.0f;
        const float pitchDeg = static_cast<float>(std::clamp(units::radiansToDegrees(pitchRad), -85.0, 85.0));
        const ImVec2 hc(ctr.x - uVec.x * pitchDeg * pxPerDeg, ctr.y - uVec.y * pitchDeg * pxPerDeg);
        const float span = std::hypot(adiW, adiH) * 1.5f;

        const ImVec2 skyQ[4] = {
            {hc.x - hVec.x * span + uVec.x * span, hc.y - hVec.y * span + uVec.y * span},
            {hc.x + hVec.x * span + uVec.x * span, hc.y + hVec.y * span + uVec.y * span},
            {hc.x + hVec.x * span,                 hc.y + hVec.y * span},
            {hc.x - hVec.x * span,                 hc.y - hVec.y * span},
        };
        const ImVec2 gndQ[4] = {
            {hc.x - hVec.x * span,                 hc.y - hVec.y * span},
            {hc.x + hVec.x * span,                 hc.y + hVec.y * span},
            {hc.x + hVec.x * span - uVec.x * span, hc.y + hVec.y * span - uVec.y * span},
            {hc.x - hVec.x * span - uVec.x * span, hc.y - hVec.y * span - uVec.y * span},
        };
        dl->AddConvexPolyFilled(skyQ, 4, colour(28, 78, 128, 235));
        dl->AddConvexPolyFilled(gndQ, 4, colour(86, 56, 34, 235));
        dl->AddLine(ImVec2(hc.x - hVec.x * span, hc.y - hVec.y * span),
                    ImVec2(hc.x + hVec.x * span, hc.y + hVec.y * span),
                    colour(236, 246, 255, 240), 1.5f * k);

        // Pitch ladder (-30..+30 deg in 10 deg steps)
        const ImU32 ladCol = colour(224, 244, 255, 215);
        for (int deg = -30; deg <= 30; deg += 10) {
            if (deg == 0) continue;
            const float off = static_cast<float>(deg) * pxPerDeg;
            const ImVec2 pc(hc.x + uVec.x * off, hc.y + uVec.y * off);
            const float halfL = (std::abs(deg) % 20 == 0 ? 22.0f : 14.0f) * k;
            const float gapL = 5.5f * k;
            const float tickDir = (deg > 0) ? -3.5f * k : 3.5f * k;
            const ImVec2 lOut(pc.x - hVec.x * halfL, pc.y - hVec.y * halfL);
            const ImVec2 lIn(pc.x - hVec.x * gapL, pc.y - hVec.y * gapL);
            const ImVec2 rIn(pc.x + hVec.x * gapL, pc.y + hVec.y * gapL);
            const ImVec2 rOut(pc.x + hVec.x * halfL, pc.y + hVec.y * halfL);
            dl->AddLine(lOut, lIn, ladCol, 1.2f * k);
            dl->AddLine(rIn, rOut, ladCol, 1.2f * k);
            dl->AddLine(lOut, ImVec2(lOut.x + uVec.x * tickDir, lOut.y + uVec.y * tickDir), ladCol, 1.2f * k);
            dl->AddLine(rOut, ImVec2(rOut.x + uVec.x * tickDir, rOut.y + uVec.y * tickDir), ladCol, 1.2f * k);
        }

        // Top bank scale arc & roll triangle pointer
        const float bankR = std::min(adiW * 0.44f, adiH * 0.44f);
        const ImU32 bankCol = colour(216, 236, 248, 200);
        for (int bdeg : {-60, -45, -30, -15, 0, 15, 30, 45, 60}) {
            const float br = static_cast<float>(bdeg * kDeg);
            const float sn = std::sin(br), cs = std::cos(br);
            const float rIn = (bdeg == 0 || std::abs(bdeg) == 30 || std::abs(bdeg) == 60) ? (bankR - 5.5f * k) : (bankR - 3.5f * k);
            dl->AddLine(ImVec2(ctr.x + sn * rIn, ctr.y - cs * rIn),
                        ImVec2(ctr.x + sn * bankR, ctr.y - cs * bankR), bankCol, 1.1f * k);
        }
        const float clampRoll = static_cast<float>(std::clamp(rollRad, -65.0 * kDeg, 65.0 * kDeg));
        const float rSn = std::sin(-clampRoll), rCs = std::cos(-clampRoll);
        const ImVec2 tip(ctr.x + rSn * (bankR - 5.0f * k), ctr.y - rCs * (bankR - 5.0f * k));
        const ImVec2 bL(tip.x - rSn * 6.0f * k - rCs * 4.0f * k, tip.y + rCs * 6.0f * k - rSn * 4.0f * k);
        const ImVec2 bR(tip.x - rSn * 6.0f * k + rCs * 4.0f * k, tip.y + rCs * 6.0f * k + rSn * 4.0f * k);
        dl->AddTriangleFilled(tip, bL, bR, colour(255, 214, 68, 250));

        // Fixed center aircraft waterline (-v-) & slip/skid indicator
        const ImU32 wlCol = colour(255, 224, 72, 255);
        dl->AddLine(ImVec2(ctr.x - 20.0f * k, ctr.y), ImVec2(ctr.x - 6.0f * k, ctr.y), wlCol, 2.0f * k);
        dl->AddLine(ImVec2(ctr.x - 6.0f * k, ctr.y), ImVec2(ctr.x - 6.0f * k, ctr.y + 4.5f * k), wlCol, 2.0f * k);
        dl->AddLine(ImVec2(ctr.x + 20.0f * k, ctr.y), ImVec2(ctr.x + 6.0f * k, ctr.y), wlCol, 2.0f * k);
        dl->AddLine(ImVec2(ctr.x + 6.0f * k, ctr.y), ImVec2(ctr.x + 6.0f * k, ctr.y + 4.5f * k), wlCol, 2.0f * k);
        dl->AddCircleFilled(ctr, 2.2f * k, wlCol);

        // Bottom slip/skid ball
        const float slipW = 24.0f * k;
        const float slipY = h1.y - 8.0f * k;
        dl->AddLine(ImVec2(ctr.x - slipW, slipY), ImVec2(ctr.x + slipW, slipY), colour(190, 212, 228, 160), 1.0f);
        const float slipOff = static_cast<float>(std::clamp(betaDeg / 15.0, -1.0, 1.0)) * (slipW - 3.0f * k);
        dl->AddCircleFilled(ImVec2(ctr.x + slipOff, slipY), 3.0f * k, colour(242, 248, 255, 240));

        // Heading pill top-center
        char hdgTxt[24];
        std::snprintf(hdgTxt, sizeof hdgTxt, "HDG %03.0f°", hdgDeg);
        const ImVec2 hsz = ImGui::CalcTextSize(hdgTxt);
        dl->AddRectFilled(ImVec2(ctr.x - hsz.x * 0.5f - 4.0f * k, h0.y + 2.0f * k),
                          ImVec2(ctr.x + hsz.x * 0.5f + 4.0f * k, h0.y + hsz.y + 4.0f * k),
                          colour(6, 12, 18, 215), 2.0f * k);
        dl->AddText(ImVec2(ctr.x - hsz.x * 0.5f, h0.y + 3.0f * k), colour(136, 236, 198, 255), hdgTxt);
        dl->PopClipRect();

        // Left Airspeed / Mach / AoA / G tape column
        dl->AddLine(ImVec2(h0.x, p0.y), ImVec2(h0.x, p1.y), colour(52, 86, 114, 165), 1.0f);
        char buf[32];
        const float lineH = ImGui::GetTextLineHeight();
        dl->AddText(ImVec2(p0.x + 4.0f * k, p0.y + 4.0f * k), colour(136, 174, 204, 220), "CAS");
        std::snprintf(buf, sizeof buf, "%.0f", s.airspeedCalibratedMs);
        dl->AddText(ImVec2(p0.x + 4.0f * k, p0.y + 4.0f * k + lineH), colour(235, 246, 255, 255), buf);
        std::snprintf(buf, sizeof buf, "M%.2f", s.mach);
        dl->AddText(ImVec2(p0.x + 4.0f * k, ctr.y - lineH * 0.4f), colour(104, 232, 186, 250), buf);
        std::snprintf(buf, sizeof buf, "α%+.1f°", alphaDeg);
        dl->AddText(ImVec2(p0.x + 4.0f * k, p1.y - 2.15f * lineH),
                    std::abs(alphaDeg) > 18.0 ? colour(255, 194, 62, 255) : colour(188, 214, 236, 235), buf);
        std::snprintf(buf, sizeof buf, "%.1fG", s.loadFactor);
        dl->AddText(ImVec2(p0.x + 4.0f * k, p1.y - 1.15f * lineH),
                    std::abs(s.loadFactor) > 6.5 ? colour(255, 92, 82, 255) : colour(232, 242, 252, 245), buf);

        // Right Altitude / AGL / VSI tape column
        dl->AddLine(ImVec2(h1.x, p0.y), ImVec2(h1.x, p1.y), colour(52, 86, 114, 165), 1.0f);
        const float rx = h1.x + 4.0f * k;
        dl->AddText(ImVec2(rx, p0.y + 4.0f * k), colour(136, 174, 204, 220), "MSL");
        std::snprintf(buf, sizeof buf, "%.0fm", s.altitudeMslM);
        dl->AddText(ImVec2(rx, p0.y + 4.0f * k + lineH), colour(235, 246, 255, 255), buf);
        std::snprintf(buf, sizeof buf, "%+.0f", vsiMs);
        dl->AddText(ImVec2(rx, ctr.y - lineH * 0.4f),
                    vsiMs < -25.0 ? colour(255, 112, 88, 250) : colour(114, 220, 255, 245), buf);
        dl->AddText(ImVec2(rx, p1.y - 2.15f * lineH), colour(136, 174, 204, 210), "AGL");
        std::snprintf(buf, sizeof buf, "%.0fm", std::max(0.0, s.altitudeAglM));
        dl->AddText(ImVec2(rx, p1.y - 1.15f * lineH),
                    s.altitudeAglM < 150.0 ? colour(255, 198, 66, 255) : colour(198, 220, 238, 235), buf);

        dl->AddRect(p0, p1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);
    }

    ImGui::Dummy(ImVec2(0.0f, 3.0f * k));

    // ------------------------------------------------------------------------
    // 2. Lower Split: Live 2-D Airframe FCS Schematic (left) + Per-Engine / Rotor Gauges (right)
    // ------------------------------------------------------------------------
    {
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 sz(avail.x, lowerH);
        ImGui::InvisibleButton("fcs_eng_deck", sz);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float splitGap = 6.0f * k;
        const float fcsW = sz.x * 0.48f;
        const ImVec2 f0 = p0;
        const ImVec2 f1(p0.x + fcsW, p0.y + sz.y);
        const ImVec2 e0(f1.x + splitGap, p0.y);
        const ImVec2 e1(p0.x + sz.x, p0.y + sz.y);

        // --- 2A. Live 2-D Airframe Control Surface Schematic ---
        dl->AddRectFilled(f0, f1, colour(9, 13, 20, 255), 5.0f * k);
        dl->AddRect(f0, f1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);
        const ImVec2 fc((f0.x + f1.x) * 0.5f, (f0.y + f1.y) * 0.52f);
        const float sc = std::min((f1.x - f0.x) * 0.42f, (f1.y - f0.y) * 0.40f);
        const ImU32 frameCol = colour(104, 152, 188, 210);
        // Symmetric fighter planform outline
        const ImVec2 plan[13] = {
            {fc.x,              fc.y - sc * 1.02f}, // nose
            {fc.x + sc * 0.16f, fc.y - sc * 0.34f}, // fuselage right fwd
            {fc.x + sc * 0.96f, fc.y + sc * 0.14f}, // wingtip right
            {fc.x + sc * 0.96f, fc.y + sc * 0.30f}, // wingtip TE right
            {fc.x + sc * 0.22f, fc.y + sc * 0.34f}, // wing root right
            {fc.x + sc * 0.54f, fc.y + sc * 0.72f}, // htail right
            {fc.x + sc * 0.18f, fc.y + sc * 0.86f}, // nozzle right
            {fc.x - sc * 0.18f, fc.y + sc * 0.86f}, // nozzle left
            {fc.x - sc * 0.54f, fc.y + sc * 0.72f}, // htail left
            {fc.x - sc * 0.22f, fc.y + sc * 0.34f}, // wing root left
            {fc.x - sc * 0.96f, fc.y + sc * 0.30f}, // wingtip TE left
            {fc.x - sc * 0.96f, fc.y + sc * 0.14f}, // wingtip left
            {fc.x - sc * 0.16f, fc.y - sc * 0.34f}, // fuselage left fwd
        };
        dl->AddPolyline(plan, 13, frameCol, 1.3f * k, ImDrawFlags_Closed);

        auto drawDeflectBar = [&](ImVec2 anchor, float width, float norm, ImU32 posCol, ImU32 negCol) {
            const float hBar = std::clamp(norm, -1.0f, 1.0f) * (sc * 0.32f);
            const ImU32 col = (norm >= 0.0f) ? posCol : negCol;
            const float yA = anchor.y;
            const float yB = anchor.y + hBar;
            dl->AddRectFilled(ImVec2(anchor.x - width * 0.5f, std::min(yA, yB)),
                              ImVec2(anchor.x + width * 0.5f, std::max(yA, yB) + (std::abs(hBar) < 1.5f ? 1.5f : 0.0f)),
                              col, 1.5f * k);
        };
        const float ailNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.aileronRad) / 25.0, -1.0, 1.0));
        const float elvNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.elevatorRad) / 25.0, -1.0, 1.0));
        const float rudNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.rudderRad) / 30.0, -1.0, 1.0));
        const float flpNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.flapsRad) / 35.0, 0.0, 1.0));

        // Left & Right Ailerons (antisymmetric)
        drawDeflectBar(ImVec2(fc.x - sc * 0.68f, fc.y + sc * 0.28f), sc * 0.34f, -ailNorm, colour(64, 218, 255, 240), colour(255, 178, 56, 240));
        drawDeflectBar(ImVec2(fc.x + sc * 0.68f, fc.y + sc * 0.28f), sc * 0.34f, +ailNorm, colour(64, 218, 255, 240), colour(255, 178, 56, 240));
        // Flaps (inboard wing trailing edge)
        if (flpNorm > 0.02f) {
            drawDeflectBar(ImVec2(fc.x - sc * 0.36f, fc.y + sc * 0.32f), sc * 0.22f, flpNorm, colour(86, 232, 146, 230), colour(86, 232, 146, 230));
            drawDeflectBar(ImVec2(fc.x + sc * 0.36f, fc.y + sc * 0.32f), sc * 0.22f, flpNorm, colour(86, 232, 146, 230), colour(86, 232, 146, 230));
        }
        // Stabilators / Elevator
        drawDeflectBar(ImVec2(fc.x - sc * 0.36f, fc.y + sc * 0.72f), sc * 0.26f, elvNorm, colour(178, 134, 255, 240), colour(255, 128, 176, 240));
        drawDeflectBar(ImVec2(fc.x + sc * 0.36f, fc.y + sc * 0.72f), sc * 0.26f, elvNorm, colour(178, 134, 255, 240), colour(255, 128, 176, 240));
        // Rudder horizontal deflection bar at tail center
        dl->AddLine(ImVec2(fc.x, fc.y + sc * 0.56f), ImVec2(fc.x + rudNorm * sc * 0.34f, fc.y + sc * 0.88f),
                    colour(72, 242, 178, 250), 2.2f * k);
        // Dorsal speedbrake indicator
        if (s.speedbrakePosition > 0.05f) {
            const float sbW = sc * 0.26f * std::clamp(s.speedbrakePosition, 0.0f, 1.0f);
            dl->AddRectFilled(ImVec2(fc.x - sbW, fc.y - sc * 0.08f), ImVec2(fc.x + sbW, fc.y + sc * 0.14f),
                              colour(255, 168, 48, 235), 2.0f * k);
        }
        // Landing gear status lamps (top-left of FCS box)
        const ImU32 gearCol = (s.gearPosition > 0.95) ? colour(62, 236, 128, 250)
                            : (s.gearPosition > 0.05) ? colour(255, 198, 56, 250)
                                                      : colour(88, 110, 130, 180);
        dl->AddText(ImVec2(f0.x + 5.0f * k, f0.y + 3.0f * k), gearCol,
                    s.gearPosition > 0.95 ? "起落架 下" : (s.gearPosition > 0.05 ? "起落架 收放" : "起落架 收"));
        if (s.speedbrakePosition > 0.05f) {
            dl->AddText(ImVec2(f0.x + 5.0f * k, f1.y - ImGui::GetTextLineHeight() - 2.0f * k),
                        colour(255, 184, 68, 245), "减速板开");
        }

        // --- 2B. Multi-Engine (1..8) / Rotor Propulsion Vertical Gauges ---
        dl->AddRectFilled(e0, e1, colour(9, 13, 20, 255), 5.0f * k);
        dl->AddRect(e0, e1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

        int engCount = 0;
        double n2Arr[8] = {}, abArr[8] = {}, nozArr[8] = {}, thrustTotalKn = 0.0;
        double rotorRpm = 0.0;
        if (!focusedProp_.empty() && focusedProp_[0].engineCount > 0) {
            const auto& pr = focusedProp_[0];
            engCount = std::min<int>(pr.engineCount, ipc::kTacticalMaxEnginesV1);
            rotorRpm = static_cast<double>(pr.rotorRpm);
            for (int i = 0; i < engCount; ++i) {
                n2Arr[i] = static_cast<double>(pr.engineN2[i]);
                abArr[i] = static_cast<double>(pr.afterburner[i]);
                nozArr[i] = (i < sim::VehicleState::kMaxEngines) ? s.nozzlePosition[i] : 0.0;
                thrustTotalKn += static_cast<double>(pr.thrustN[i]) * 1e-3;
            }
        } else {
            engCount = std::clamp(s.engineCount, 0, sim::VehicleState::kMaxEngines);
            for (int i = 0; i < engCount; ++i) {
                n2Arr[i] = s.engineN2[i];
                abArr[i] = s.afterburner[i];
                nozArr[i] = s.nozzlePosition[i];
                thrustTotalKn += s.thrustN[i] * 1e-3;
                rotorRpm = std::max(rotorRpm, s.engineRpm[i]);
            }
        }

        const float pad = 6.0f * k;
        const float txtH = ImGui::GetTextLineHeight();
        const float boxInnerW = std::max(24.0f, (e1.x - e0.x) - 2.0f * pad);
        const bool hasFuel = std::isfinite(s.fuelKg) && s.fuelKg > 0.0;
        char ftxt[32] = {};
        ImVec2 fsz(0.0f, 0.0f);
        if (hasFuel) {
            std::snprintf(ftxt, sizeof ftxt, "油 %.0f kg", s.fuelKg);
            fsz = ImGui::CalcTextSize(ftxt);
        }

        const bool isRotorMode = (rotorRpm > 10.0 && (engCount == 0 || n2Arr[0] < 1.0));
        char hdr[48];
        ImU32 hdrCol = colour(168, 196, 220, 220);
        if (isRotorMode) {
            std::snprintf(hdr, sizeof hdr, "旋翼 %.0f RPM", rotorRpm);
            hdrCol = colour(84, 232, 162, 250);
        } else if (engCount > 0) {
            std::snprintf(hdr, sizeof hdr, "推力 %.1f kN", thrustTotalKn);
            hdrCol = colour(248, 184, 68, 250);
        } else {
            std::snprintf(hdr, sizeof hdr, "无动力 / 滑翔");
        }
        const ImVec2 hdrSz = ImGui::CalcTextSize(hdr);
        const bool stackFuelBelow = hasFuel && (hdrSz.x + fsz.x + 10.0f * k > boxInnerW);
        const float headerLinesH = stackFuelBelow ? (txtH * 2.0f + 2.0f * k) : txtH;

        dl->AddText(ImVec2(e0.x + pad, e0.y + 3.0f * k), hdrCol, hdr);
        if (hasFuel) {
            if (stackFuelBelow) {
                dl->AddText(ImVec2(e0.x + pad, e0.y + 3.0f * k + txtH + 1.0f * k), colour(82, 224, 194, 240), ftxt);
            } else {
                dl->AddText(ImVec2(e1.x - pad - fsz.x, e0.y + 3.0f * k), colour(82, 224, 194, 240), ftxt);
            }
        }

        if (isRotorMode) {
            const float gY0 = e0.y + headerLinesH + 6.0f * k;
            const float gY1 = std::max(gY0 + 10.0f * k, e1.y - txtH - 6.0f * k);
            const float frac = static_cast<float>(std::clamp(rotorRpm / 420.0, 0.0, 1.0));
            dl->AddRectFilled(ImVec2(e0.x + pad, gY0), ImVec2(e1.x - pad, gY1), colour(18, 28, 40, 235), 3.0f * k);
            dl->AddRectFilled(ImVec2(e0.x + pad, gY0),
                              ImVec2(e0.x + pad + (e1.x - e0.x - 2.0f * pad) * frac, gY1),
                              colour(66, 224, 152, 235), 3.0f * k);
        } else if (engCount > 0) {
            const float topY = e0.y + headerLinesH + 5.0f * k;
            const float botY = std::max(topY + 14.0f * k, e1.y - txtH - 4.0f * k);
            const float barAreaH = std::max(14.0f * k, botY - topY);
            const float totalBarW = boxInnerW;
            const float colGap = std::max(3.0f * k, 5.0f * k / static_cast<float>(std::max(1, engCount - 1)));
            const float colW = std::max(6.0f * k, (totalBarW - colGap * static_cast<float>(engCount - 1)) / static_cast<float>(engCount));

            for (int i = 0; i < engCount; ++i) {
                const float x0 = e0.x + pad + static_cast<float>(i) * (colW + colGap);
                const float x1 = x0 + colW;
                dl->AddRectFilled(ImVec2(x0, topY), ImVec2(x1, botY), palette::p2Base(), 2.0f * k);

                const float n2Frac = static_cast<float>(std::clamp(n2Arr[i] / 105.0, 0.0, 1.0));
                const float abFrac = static_cast<float>(std::clamp(abArr[i], 0.0, 1.0));
                // Core N2 occupies bottom 72% of bar, AB occupies top 28%
                const float n2H = barAreaH * 0.72f * n2Frac;
                dl->AddRectFilled(ImVec2(x0 + 1.0f, botY - n2H), ImVec2(x1 - 1.0f, botY),
                                  colour(60, 184, 252, 240), 1.5f * k);
                if (abFrac > 0.01f) {
                    const float abBase = botY - barAreaH * 0.72f;
                    const float abH = barAreaH * 0.28f * abFrac;
                    dl->AddRectFilled(ImVec2(x0 + 1.0f, abBase - abH), ImVec2(x1 - 1.0f, abBase),
                                      colour(255, 128, 42, 250), 1.5f * k);
                }
                if (nozArr[i] > 0.01) {
                    const float ny = botY - barAreaH * static_cast<float>(std::clamp(nozArr[i], 0.0, 1.0));
                    dl->AddLine(ImVec2(x0, ny), ImVec2(x1, ny), colour(242, 248, 255, 220), 1.3f * k);
                }
                dl->AddRect(ImVec2(x0, topY), ImVec2(x1, botY), palette::p2Divider(), 2.0f * k, 1.0f, ImDrawFlags_None);
                char elbl[8];
                std::snprintf(elbl, sizeof elbl, "E%d", i + 1);
                const ImVec2 lsz = ImGui::CalcTextSize(elbl);
                dl->AddText(ImVec2((x0 + x1 - lsz.x) * 0.5f, botY + 1.0f * k), colour(168, 196, 220, 230), elbl);
            }
        }
    }

    ImGui::TextDisabled("副翼 %+.1f° · 升降 %+.1f° · 方向 %+.1f° · 角速 %+.0f/%+.0f/%+.0f",
                        units::radiansToDegrees(s.aileronRad),
                        units::radiansToDegrees(s.elevatorRad),
                        units::radiansToDegrees(s.rudderRad),
                        units::radiansToDegrees(s.angularRateBodyRadS[0]),
                        units::radiansToDegrees(s.angularRateBodyRadS[1]),
                        units::radiansToDegrees(s.angularRateBodyRadS[2]));
    if (!rect.dockedBorderless) {
        drawDismissButton(kPanelAero, activePanels);
    }
    ImGui::End();
    if (rect.dockedBorderless) {
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(3);
    }
}

void MissionGui::drawInlineRadarBody(float /*fontScale*/) const {
    if (!mirrored_ && !replayMode_ && !hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }
    const bool hasLiveRadar = mirrored_ && valid_ && record_->radarCount > 0;
    const bool isSeekerScope = !hasLiveRadar &&
                               ((!focusedRadars_.empty() && (focusedRadars_[0].flags & ipc::kTactRadarSeeker) != 0u) ||
                                (weaponDiag_ && !supportsAirborneRadar(type_)));
    if (hasLiveRadar) {
        drawLiveRadarBody(record_->radars[0]);
    } else if (isSeekerScope) {
        drawMissileSeekerBody(focusedRadars_.empty() ? nullptr : &focusedRadars_[0]);
    } else if (!focusedRadars_.empty()) {
        drawReplayRadarBody(focusedRadars_[0]);
    } else {
        drawStandbyRadarBody();
    }
}

void MissionGui::drawInlineRangeDopplerBody(float /*fontScale*/) const {
    if (!mirrored_ && !replayMode_ && !hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }
    const bool hasLiveRd = mirrored_ && valid_ && record_->rangeDoppler.radar < record_->radarCount &&
                           record_->radars[record_->rangeDoppler.radar].signalLevel &&
                           record_->rangeDoppler.rows > 0 && record_->rangeDoppler.columns > 0;
    const bool hasStreamRd = focusedRdMap_.has_value() && focusedRdMap_->rows > 0 && focusedRdMap_->columns > 0;
    if (hasLiveRd) {
        drawNativeRangeDoppler(record_->rangeDoppler);
    } else if (hasStreamRd) {
        drawNativeRangeDopplerWire(*focusedRdMap_);
    } else {
        ImGui::TextColored(cautionText(), "当前无原生信号级 R-D 矩阵数据");
        ImGui::TextWrapped("仅显示信号级雷达处理器实时或回放流输出的 128×64 距离-多普勒矩阵。");
    }
}

void MissionGui::drawInlineRwrEwBody(float fontScale) const {
    const float k = uiScale() * std::clamp(fontScale, 0.75f, 1.35f);
    if (!mirrored_ && !replayMode_ && !hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }
    for (const auto& b : ownDircmBeams_) {
        ImGui::TextColored(tint(0.30f, 1.0f, 0.78f), "本机 DIRCM · %.1f µm · %.1f W · %.1f km",
                           static_cast<double>(b.wavelengthUm), static_cast<double>(b.powerW),
                           static_cast<double>(b.rangeM) * 1e-3);
    }
    for (const auto& j : ownJammers_) {
        ImGui::TextColored((j.flags & ipc::kTactJamDrfmDeceptive) ? tint(0.98f, 0.48f, 1.0f) : tint(0.84f, 0.56f, 1.0f),
                           "%s · %.1f GHz · %.0f dBW · %.0f MHz",
                           (j.flags & ipc::kTactJamDrfmDeceptive) ? "本机 DRFM 欺骗" : "本机电子干扰",
                           static_cast<double>(j.frequencyGhz), static_cast<double>(j.erpDbw),
                           static_cast<double>(j.bandwidthMhz));
    }
    if (!focusedRadars_.empty() && (focusedRadars_[0].flags & ipc::kTactRadarJammed) != 0u) {
        ImGui::TextColored(cautionText(), "接收机底噪抬升 +%.1f dB",
                           static_cast<double>(focusedRadars_[0].jammerRatioDb));
    }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float tableReserve = focusedEsm_.empty() ? (1.6f * ImGui::GetTextLineHeightWithSpacing())
                                                   : std::min(78.0f * k, avail.y * 0.36f);
    const float scopeSide = std::clamp(std::min(avail.x, avail.y - tableReserve), 92.0f * k, 200.0f * k);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.0f, (avail.x - scopeSide) * 0.5f));
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##inline_rwr_scope", ImVec2(scopeSide, scopeSide));
    ImDrawList* dl = ImGui::GetWindowDrawList();

    const ImVec2 center(p0.x + scopeSide * 0.5f, p0.y + scopeSide * 0.5f);
    const float R = scopeSide * 0.46f;
    dl->AddCircleFilled(center, R + 3.0f * k, colour(4, 15, 11, 250), 64);
    dl->AddCircle(center, R + 3.0f * k, colour(58, 168, 112, 210), 64, 1.5f * k);
    dl->AddCircle(center, R * 0.34f, colour(42, 112, 74, 130), 48, 1.0f);
    dl->AddCircle(center, R * 0.67f, colour(42, 112, 74, 150), 48, 1.0f);
    dl->AddCircle(center, R,         colour(56, 156, 102, 195), 64, 1.1f);
    for (int deg = 0; deg < 360; deg += 30) {
        const double rad = deg * kDeg;
        const float sn = static_cast<float>(std::sin(rad));
        const float cs = static_cast<float>(std::cos(rad));
        const float rIn = (deg % 90 == 0) ? (R * 0.86f) : (R * 0.92f);
        dl->AddLine(ImVec2(center.x + sn * rIn, center.y - cs * rIn),
                    ImVec2(center.x + sn * R,   center.y - cs * R),
                    colour(64, 178, 118, 210), (deg % 90 == 0) ? 1.4f * k : 1.0f);
    }
    const float ac = 5.5f * k;
    dl->AddLine(ImVec2(center.x, center.y - ac * 1.3f), ImVec2(center.x, center.y + ac), colour(96, 245, 162, 245), 1.5f * k);
    dl->AddLine(ImVec2(center.x - ac, center.y), ImVec2(center.x + ac, center.y), colour(96, 245, 162, 245), 1.5f * k);

    const float pulse = 0.55f + 0.45f * static_cast<float>(std::sin(simTime_ * 9.0));
    for (std::size_t i = 0; i < std::min<std::size_t>(focusedEsm_.size(), 12u); ++i) {
        const auto& e = focusedEsm_[i];
        const double azDeg = hasOwnState_ ? bodyRayAzimuthDeg(ownState_, e.rayDirEcef) : 0.0;
        const double azRad = azDeg * kDeg;
        const float sn = static_cast<float>(std::sin(azRad));
        const float cs = static_cast<float>(std::cos(azRad));
        const float pwrNorm = std::clamp((static_cast<float>(e.receivedDbm) + 95.0f) / 65.0f, 0.0f, 1.0f);
        float ringFrac = 0.84f - 0.14f * pwrNorm;
        ImU32 symCol = colour(88, 242, 134, 250);
        const char* glyph = "S";
        bool critical = (e.flags & ipc::kTactEsmWarning) != 0u;
        switch (e.emitterMode) {
        case 5: ringFrac = 0.30f; symCol = colour(255, 68, 72, 255); glyph = "M"; critical = true; break;
        case 2: ringFrac = 0.38f; symCol = colour(255, 86, 68, 255); glyph = "L"; critical = true; break;
        case 1: ringFrac = 0.56f; symCol = colour(255, 208, 66, 255); glyph = "T"; break;
        case 3: ringFrac = 0.78f; symCol = colour(232, 108, 255, 255); glyph = "J"; break;
        case 4: ringFrac = 0.86f; symCol = colour(88, 212, 248, 230); glyph = "D"; break;
        default: break;
        }
        const ImVec2 rimPt(center.x + sn * R, center.y - cs * R);
        const ImVec2 symPt(center.x + sn * R * ringFrac, center.y - cs * R * ringFrac);
        dl->AddLine(center, rimPt, (symCol & 0x00FFFFFFu) | 0x48000000u, critical ? 1.5f * k : 1.0f * k);
        if (critical) {
            const float d = (7.0f + 2.0f * pulse) * k;
            const ImVec2 dia[4] = {{symPt.x, symPt.y - d}, {symPt.x + d, symPt.y}, {symPt.x, symPt.y + d}, {symPt.x - d, symPt.y}};
            dl->AddPolyline(dia, 4, symCol, 1.7f * k, ImDrawFlags_Closed);
        } else {
            dl->AddCircle(symPt, 6.0f * k, symCol, 16, 1.3f * k);
        }
        const ImVec2 tsz = ImGui::CalcTextSize(glyph);
        dl->AddText(ImVec2(symPt.x - tsz.x * 0.5f, symPt.y - tsz.y * 0.5f), symCol, glyph);
    }

    if (focusedEsm_.empty()) {
        ImGui::TextDisabled("空域静默 · 未截获外部辐射源（纯本机接收）");
    } else if (ImGui::BeginTable("##inline_own_esm", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("类型");
        ImGui::TableSetupColumn("方位");
        ImGui::TableSetupColumn("电平");
        ImGui::TableSetupColumn("状态");
        ImGui::TableHeadersRow();
        for (std::size_t i = 0; i < std::min<std::size_t>(focusedEsm_.size(), 4u); ++i) {
            const auto& e = focusedEsm_[i];
            const bool warn = (e.flags & ipc::kTactEsmWarning) != 0u;
            const bool hasGeo = (e.flags & ipc::kTactEsmHasGeo) != 0u && e.crlbCep50M > 1.0f;
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            if (warn) ImGui::TextColored(warningText(), "%s", emitterModeName(e.emitterMode));
            else ImGui::TextUnformatted(emitterModeName(e.emitterMode));
            ImGui::TableSetColumnIndex(1);
            if (hasOwnState_) ImGui::Text("%+.0f°", bodyRayAzimuthDeg(ownState_, e.rayDirEcef));
            else ImGui::TextUnformatted("--");
            ImGui::TableSetColumnIndex(2);
            ImGui::Text("%.0f dBm", static_cast<double>(e.receivedDbm));
            ImGui::TableSetColumnIndex(3);
            if (hasGeo) ImGui::Text("CEP %.0fm", static_cast<double>(e.crlbCep50M));
            else ImGui::TextDisabled("仅测向");
        }
        ImGui::EndTable();
    }
}

void MissionGui::drawInlinePfdBody(float fontScale) const {
    const float k = uiScale() * std::clamp(fontScale, 0.75f, 1.35f);
    if (!hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }
    const auto& s = ownState_;
    const double rollRad = s.eulerRad[0];
    const double pitchRad = s.eulerRad[1];
    const double hdgDeg = std::fmod(units::radiansToDegrees(s.eulerRad[2]) + 360.0, 360.0);
    const double alphaDeg = units::radiansToDegrees(s.alphaRad);
    const double betaDeg = units::radiansToDegrees(s.betaRad);
    const double vsiMs = -s.velocityNedMs[2];
    const double gsMs = std::hypot(s.velocityNedMs[0], s.velocityNedMs[1]);

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float footerH = 1.45f * ImGui::GetTextLineHeightWithSpacing();
    const float pfdH = std::max(104.0f * k, avail.y - footerH);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 sz(std::max(120.0f, avail.x), pfdH);
    ImGui::InvisibleButton("##inline_pfd_horizon", sz);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + sz.x, p0.y + sz.y);

    const float tapeW = std::clamp(sz.x * 0.20f, 52.0f * k, 74.0f * k);
    const ImVec2 h0(p0.x + tapeW, p0.y);
    const ImVec2 h1(p1.x - tapeW, p1.y);
    const ImVec2 ctr((h0.x + h1.x) * 0.5f, (h0.y + h1.y) * 0.54f);
    const float adiW = std::max(40.0f * k, h1.x - h0.x);
    const float adiH = std::max(40.0f * k, h1.y - h0.y);

    dl->AddRectFilled(p0, p1, colour(9, 13, 20, 255), 5.0f * k);
    dl->PushClipRect(h0, h1, true);
    const float cr = static_cast<float>(std::cos(rollRad));
    const float sr = static_cast<float>(std::sin(rollRad));
    const ImVec2 hVec(cr, -sr);
    const ImVec2 uVec(-sr, -cr);
    const float pxPerDeg = adiH / 54.0f;
    const float pitchDeg = static_cast<float>(std::clamp(units::radiansToDegrees(pitchRad), -85.0, 85.0));
    const ImVec2 hc(ctr.x - uVec.x * pitchDeg * pxPerDeg, ctr.y - uVec.y * pitchDeg * pxPerDeg);
    const float span = std::hypot(adiW, adiH) * 1.5f;

    const ImVec2 skyQ[4] = {
        {hc.x - hVec.x * span + uVec.x * span, hc.y - hVec.y * span + uVec.y * span},
        {hc.x + hVec.x * span + uVec.x * span, hc.y + hVec.y * span + uVec.y * span},
        {hc.x + hVec.x * span,                 hc.y + hVec.y * span},
        {hc.x - hVec.x * span,                 hc.y - hVec.y * span},
    };
    const ImVec2 gndQ[4] = {
        {hc.x - hVec.x * span,                 hc.y - hVec.y * span},
        {hc.x + hVec.x * span,                 hc.y + hVec.y * span},
        {hc.x + hVec.x * span - uVec.x * span, hc.y + hVec.y * span - uVec.y * span},
        {hc.x - hVec.x * span - uVec.x * span, hc.y - hVec.y * span - uVec.y * span},
    };
    dl->AddConvexPolyFilled(skyQ, 4, colour(28, 78, 128, 235));
    dl->AddConvexPolyFilled(gndQ, 4, colour(86, 56, 34, 235));
    dl->AddLine(ImVec2(hc.x - hVec.x * span, hc.y - hVec.y * span),
                ImVec2(hc.x + hVec.x * span, hc.y + hVec.y * span),
                colour(236, 246, 255, 240), 1.5f * k);

    const ImU32 ladCol = colour(224, 244, 255, 215);
    for (int deg = -30; deg <= 30; deg += 10) {
        if (deg == 0) continue;
        const float off = static_cast<float>(deg) * pxPerDeg;
        const ImVec2 pc(hc.x + uVec.x * off, hc.y + uVec.y * off);
        const float halfL = (std::abs(deg) % 20 == 0 ? 22.0f : 14.0f) * k;
        const float gapL = 5.5f * k;
        const float tickDir = (deg > 0) ? -3.5f * k : 3.5f * k;
        const ImVec2 lOut(pc.x - hVec.x * halfL, pc.y - hVec.y * halfL);
        const ImVec2 lIn(pc.x - hVec.x * gapL, pc.y - hVec.y * gapL);
        const ImVec2 rIn(pc.x + hVec.x * gapL, pc.y + hVec.y * gapL);
        const ImVec2 rOut(pc.x + hVec.x * halfL, pc.y + hVec.y * halfL);
        dl->AddLine(lOut, lIn, ladCol, 1.2f * k);
        dl->AddLine(rIn, rOut, ladCol, 1.2f * k);
        dl->AddLine(lOut, ImVec2(lOut.x + uVec.x * tickDir, lOut.y + uVec.y * tickDir), ladCol, 1.2f * k);
        dl->AddLine(rOut, ImVec2(rOut.x + uVec.x * tickDir, rOut.y + uVec.y * tickDir), ladCol, 1.2f * k);
    }

    const float bankR = std::min(adiW * 0.44f, adiH * 0.44f);
    for (int bdeg : {-60, -45, -30, -15, 0, 15, 30, 45, 60}) {
        const float br = static_cast<float>(bdeg * kDeg);
        const float sn = std::sin(br), cs = std::cos(br);
        const float rIn = (bdeg == 0 || std::abs(bdeg) == 30 || std::abs(bdeg) == 60) ? (bankR - 5.5f * k) : (bankR - 3.5f * k);
        dl->AddLine(ImVec2(ctr.x + sn * rIn, ctr.y - cs * rIn),
                    ImVec2(ctr.x + sn * bankR, ctr.y - cs * bankR), colour(216, 236, 248, 200), 1.1f * k);
    }
    const float clampRoll = static_cast<float>(std::clamp(rollRad, -65.0 * kDeg, 65.0 * kDeg));
    const float rSn = std::sin(-clampRoll), rCs = std::cos(-clampRoll);
    const ImVec2 tip(ctr.x + rSn * (bankR - 5.0f * k), ctr.y - rCs * (bankR - 5.0f * k));
    const ImVec2 bL(tip.x - rSn * 6.0f * k - rCs * 4.0f * k, tip.y + rCs * 6.0f * k - rSn * 4.0f * k);
    const ImVec2 bR(tip.x - rSn * 6.0f * k + rCs * 4.0f * k, tip.y + rCs * 6.0f * k + rSn * 4.0f * k);
    dl->AddTriangleFilled(tip, bL, bR, colour(255, 214, 68, 250));

    const ImU32 wlCol = colour(255, 224, 72, 255);
    dl->AddLine(ImVec2(ctr.x - 20.0f * k, ctr.y), ImVec2(ctr.x - 6.0f * k, ctr.y), wlCol, 2.0f * k);
    dl->AddLine(ImVec2(ctr.x - 6.0f * k, ctr.y), ImVec2(ctr.x - 6.0f * k, ctr.y + 4.5f * k), wlCol, 2.0f * k);
    dl->AddLine(ImVec2(ctr.x + 20.0f * k, ctr.y), ImVec2(ctr.x + 6.0f * k, ctr.y), wlCol, 2.0f * k);
    dl->AddLine(ImVec2(ctr.x + 6.0f * k, ctr.y), ImVec2(ctr.x + 6.0f * k, ctr.y + 4.5f * k), wlCol, 2.0f * k);
    dl->AddCircleFilled(ctr, 2.2f * k, wlCol);

    const float slipW = 24.0f * k;
    const float slipY = h1.y - 8.0f * k;
    dl->AddLine(ImVec2(ctr.x - slipW, slipY), ImVec2(ctr.x + slipW, slipY), colour(190, 212, 228, 160), 1.0f);
    const float slipOff = static_cast<float>(std::clamp(betaDeg / 15.0, -1.0, 1.0)) * (slipW - 3.0f * k);
    dl->AddCircleFilled(ImVec2(ctr.x + slipOff, slipY), 3.0f * k, colour(242, 248, 255, 240));

    char hdgTxt[24];
    std::snprintf(hdgTxt, sizeof hdgTxt, "HDG %03.0f°", hdgDeg);
    const ImVec2 hsz = ImGui::CalcTextSize(hdgTxt);
    dl->AddRectFilled(ImVec2(ctr.x - hsz.x * 0.5f - 4.0f * k, h0.y + 2.0f * k),
                      ImVec2(ctr.x + hsz.x * 0.5f + 4.0f * k, h0.y + hsz.y + 4.0f * k),
                      colour(6, 12, 18, 215), 2.0f * k);
    dl->AddText(ImVec2(ctr.x - hsz.x * 0.5f, h0.y + 3.0f * k), colour(136, 236, 198, 255), hdgTxt);
    dl->PopClipRect();

    dl->AddLine(ImVec2(h0.x, p0.y), ImVec2(h0.x, p1.y), colour(52, 86, 114, 165), 1.0f);
    char buf[32];
    const float lineH = ImGui::GetTextLineHeight();
    dl->AddText(ImVec2(p0.x + 4.0f * k, p0.y + 4.0f * k), colour(136, 174, 204, 220), "CAS");
    std::snprintf(buf, sizeof buf, "%.0f", s.airspeedCalibratedMs);
    dl->AddText(ImVec2(p0.x + 4.0f * k, p0.y + 4.0f * k + lineH), colour(235, 246, 255, 255), buf);
    std::snprintf(buf, sizeof buf, "M%.2f", s.mach);
    dl->AddText(ImVec2(p0.x + 4.0f * k, ctr.y - lineH * 0.4f), colour(104, 232, 186, 250), buf);
    std::snprintf(buf, sizeof buf, "α%+.1f°", alphaDeg);
    dl->AddText(ImVec2(p0.x + 4.0f * k, p1.y - 2.15f * lineH),
                std::abs(alphaDeg) > 18.0 ? colour(255, 194, 62, 255) : colour(188, 214, 236, 235), buf);
    std::snprintf(buf, sizeof buf, "%.1fG", s.loadFactor);
    dl->AddText(ImVec2(p0.x + 4.0f * k, p1.y - 1.15f * lineH),
                std::abs(s.loadFactor) > 6.5 ? colour(255, 92, 82, 255) : colour(232, 242, 252, 245), buf);

    dl->AddLine(ImVec2(h1.x, p0.y), ImVec2(h1.x, p1.y), colour(52, 86, 114, 165), 1.0f);
    const float rx = h1.x + 4.0f * k;
    dl->AddText(ImVec2(rx, p0.y + 4.0f * k), colour(136, 174, 204, 220), "MSL");
    std::snprintf(buf, sizeof buf, "%.0fm", s.altitudeMslM);
    dl->AddText(ImVec2(rx, p0.y + 4.0f * k + lineH), colour(235, 246, 255, 255), buf);
    std::snprintf(buf, sizeof buf, "%+.0f", vsiMs);
    dl->AddText(ImVec2(rx, ctr.y - lineH * 0.4f),
                vsiMs < -25.0 ? colour(255, 112, 88, 250) : colour(114, 220, 255, 245), buf);
    dl->AddText(ImVec2(rx, p1.y - 2.15f * lineH), colour(136, 174, 204, 210), "AGL");
    std::snprintf(buf, sizeof buf, "%.0fm", std::max(0.0, s.altitudeAglM));
    dl->AddText(ImVec2(rx, p1.y - 1.15f * lineH),
                s.altitudeAglM < 150.0 ? colour(255, 198, 66, 255) : colour(198, 220, 238, 235), buf);
    dl->AddRect(p0, p1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    ImGui::TextDisabled("TAS %.0f m/s (%.0f kt) · 地速 %.0f m/s · 俯仰 %+.1f° · 滚转 %+.1f°",
                        s.airspeedTrueMs, s.airspeedTrueMs * 1.943844, gsMs,
                        units::radiansToDegrees(pitchRad), units::radiansToDegrees(rollRad));
}

void MissionGui::drawInlinePropulsionBody(float fontScale, const ipc::AvionicsSmsCgWireV1* smsCg) const {
    const float k = uiScale() * std::clamp(fontScale, 0.75f, 1.35f);
    if (!hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }
    const auto& s = ownState_;
    int engCount = 0;
    double n2Arr[8] = {}, abArr[8] = {}, nozArr[8] = {}, thrustArr[8] = {}, thrustTotalKn = 0.0;
    double rotorRpm = 0.0;
    if (!focusedProp_.empty() && focusedProp_[0].engineCount > 0) {
        const auto& pr = focusedProp_[0];
        engCount = std::min<int>(pr.engineCount, ipc::kTacticalMaxEnginesV1);
        rotorRpm = static_cast<double>(pr.rotorRpm);
        for (int i = 0; i < engCount; ++i) {
            n2Arr[i] = static_cast<double>(pr.engineN2[i]);
            abArr[i] = static_cast<double>(pr.afterburner[i]);
            nozArr[i] = (i < sim::VehicleState::kMaxEngines) ? s.nozzlePosition[i] : 0.0;
            thrustArr[i] = static_cast<double>(pr.thrustN[i]) * 1e-3;
            thrustTotalKn += thrustArr[i];
        }
    } else {
        engCount = std::clamp(s.engineCount, 0, sim::VehicleState::kMaxEngines);
        for (int i = 0; i < engCount; ++i) {
            n2Arr[i] = s.engineN2[i];
            abArr[i] = s.afterburner[i];
            nozArr[i] = s.nozzlePosition[i];
            thrustArr[i] = s.thrustN[i] * 1e-3;
            thrustTotalKn += thrustArr[i];
            rotorRpm = std::max(rotorRpm, s.engineRpm[i]);
        }
    }

    const bool isRotorMode = (rotorRpm > 10.0 && (engCount == 0 || n2Arr[0] < 1.0));
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float totalW = std::max(140.0f, avail.x);
    const float totalH = std::max(118.0f * k, avail.y - 2.0f * k);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + totalW, p0.y + totalH);
    ImGui::InvisibleButton("##inline_prop_glass", ImVec2(totalW, totalH));
    ImDrawList* dl = ImGui::GetWindowDrawList();

    constexpr float kPiF = 3.14159265f;
    const float pad = 6.0f * k;
    const float txtH = ImGui::GetTextLineHeight();
    const float fuelStripH = std::clamp(totalH * 0.34f, 38.0f * k, 58.0f * k);
    const float engAreaH = std::max(64.0f * k, totalH - fuelStripH - 5.0f * k);

    // 1. Engine Glass-Cockpit Arc Dials + Variable Nozzle Aperture + AB Flame Glow
    const ImVec2 e0 = p0;
    const ImVec2 e1(p1.x, p0.y + engAreaH);
    dl->AddRectFilled(e0, e1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(e0, e1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    char hdr[64];
    if (isRotorMode) std::snprintf(hdr, sizeof hdr, "主旋翼 %.0f RPM", rotorRpm);
    else if (engCount > 0) std::snprintf(hdr, sizeof hdr, "总推力 %.1f kN · Ma %.2f", thrustTotalKn, s.mach);
    else std::snprintf(hdr, sizeof hdr, "无动力滑翔 · Ma %.2f", s.mach);
    dl->AddText(ImVec2(e0.x + pad, e0.y + 3.0f * k),
                isRotorMode ? colour(84, 232, 162, 250) : colour(248, 196, 86, 250), hdr);

    auto drawArcBand = [&](ImVec2 c, float r, float a0, float a1, ImU32 col, float thick) {
        if (a1 <= a0 + 1e-4f) return;
        dl->PathClear();
        dl->PathArcTo(c, r, a0, a1, 24);
        dl->PathStroke(col, ImDrawFlags_None, thick);
    };

    const float dialTop = e0.y + txtH + 5.0f * k;
    const float dialBot = e1.y - 4.0f * k;
    const float dialH = std::max(36.0f * k, dialBot - dialTop);

    if (isRotorMode) {
        const float r = std::min(dialH * 0.46f, totalW * 0.20f);
        const ImVec2 c((e0.x + e1.x) * 0.5f, dialTop + dialH * 0.54f);
        const float aStart = kPiF * 0.75f;
        const float aSpan = kPiF * 1.50f;
        const float frac = static_cast<float>(std::clamp(rotorRpm / 420.0, 0.0, 1.0));
        drawArcBand(c, r, aStart, aStart + aSpan, colour(28, 42, 58, 220), 4.5f * k);
        drawArcBand(c, r, aStart, aStart + aSpan * frac, colour(56, 224, 152, 250), 4.5f * k);
        char rb[24];
        std::snprintf(rb, sizeof rb, "%.0f", rotorRpm);
        const ImVec2 rsz = ImGui::CalcTextSize(rb);
        dl->AddText(ImVec2(c.x - rsz.x * 0.5f, c.y - rsz.y * 0.5f), colour(236, 246, 255, 255), rb);
    } else if (engCount > 0) {
        const int visEng = std::min(engCount, 4);
        const float slotW = (e1.x - e0.x - 2.0f * pad) / static_cast<float>(visEng);
        for (int i = 0; i < visEng; ++i) {
            const float sx0 = e0.x + pad + static_cast<float>(i) * slotW;
            const float cx = sx0 + slotW * 0.5f;
            const float r = std::clamp(std::min(slotW * 0.38f, dialH * 0.43f), 14.0f * k, 36.0f * k);
            const ImVec2 c(cx, dialTop + dialH * 0.48f);
            const float aStart = kPiF * 0.78f;
            const float aSpan = kPiF * 1.44f;
            const float n2Frac = static_cast<float>(std::clamp(n2Arr[i] / 108.0, 0.0, 1.0));
            const float abFrac = static_cast<float>(std::clamp(abArr[i], 0.0, 1.0));
            const float nozFrac = static_cast<float>(std::clamp(nozArr[i], 0.0, 1.0));

            // Background dial track + redline tick
            drawArcBand(c, r, aStart, aStart + aSpan, colour(26, 38, 54, 235), 4.0f * k);
            drawArcBand(c, r, aStart + aSpan * 0.88f, aStart + aSpan, colour(224, 68, 68, 170), 4.0f * k);

            // Live N2 arc (sky -> emerald -> amber/orange in AB)
            const ImU32 n2Col = (abFrac > 0.05f) ? colour(255, 138, 42, 255)
                              : (n2Arr[i] > 94.0) ? colour(250, 204, 21, 250)
                                                  : colour(56, 189, 248, 250);
            drawArcBand(c, r, aStart, aStart + aSpan * n2Frac, n2Col, 4.2f * k);

            // Inner variable nozzle iris ring + glowing AB core
            const float nozR = r * (0.28f + 0.24f * nozFrac);
            if (abFrac > 0.02f) {
                dl->AddCircleFilled(c, nozR * (0.85f + 0.25f * abFrac),
                                    colour(255, 124, 34, static_cast<int>(70.0f + 130.0f * abFrac)), 18);
                dl->AddCircleFilled(c, nozR * 0.48f,
                                    colour(255, 224, 148, static_cast<int>(90.0f + 140.0f * abFrac)), 14);
            }
            dl->AddCircle(c, nozR, abFrac > 0.05f ? colour(255, 178, 72, 240) : colour(120, 148, 176, 185), 16, 1.4f * k);

            // Crisp needle pointer on N2 dial
            const float ang = aStart + aSpan * n2Frac;
            dl->AddLine(ImVec2(c.x + std::cos(ang) * (r * 0.56f), c.y + std::sin(ang) * (r * 0.56f)),
                        ImVec2(c.x + std::cos(ang) * (r + 1.5f * k), c.y + std::sin(ang) * (r + 1.5f * k)),
                        colour(244, 248, 255, 255), 1.8f * k);

            // Center N2 % + bottom E# & thrust kN pill
            char nb[16];
            std::snprintf(nb, sizeof nb, "%.0f%%", n2Arr[i]);
            const ImVec2 nsz = ImGui::CalcTextSize(nb);
            dl->AddText(ImVec2(c.x - nsz.x * 0.5f, c.y - nsz.y * 0.5f), colour(241, 245, 249, 255), nb);

            char tb[28];
            if (abFrac > 0.05f) std::snprintf(tb, sizeof tb, "E%d AB %.0fkN", i + 1, thrustArr[i]);
            else std::snprintf(tb, sizeof tb, "E%d %.0fkN", i + 1, thrustArr[i]);
            const ImVec2 tsz = ImGui::CalcTextSize(tb);
            dl->AddText(ImVec2(c.x - tsz.x * 0.5f, std::min(e1.y - txtH - 1.0f * k, c.y + r * 0.62f)),
                        abFrac > 0.05f ? colour(255, 172, 74, 255) : colour(148, 176, 204, 240), tb);
        }
    }

    // 2. Fuel Tank Schematic + Endurance Bar + CG Envelope Indicator
    const ImVec2 f0(p0.x, e1.y + 5.0f * k);
    const ImVec2 f1 = p1;
    dl->AddRectFilled(f0, f1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(f0, f1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    const double fuelKg = (smsCg && smsCg->fuelKg > 0.0f) ? static_cast<double>(smsCg->fuelKg) : s.fuelKg;
    const double massKg = (smsCg && smsCg->massKg > 0.0f) ? static_cast<double>(smsCg->massKg) : 0.0;
    const float fuelRefMax = (massKg > 1000.0) ? static_cast<float>(std::max(fuelKg, massKg * 0.34)) : static_cast<float>(std::max(fuelKg, 5000.0));
    const float fuelFrac = std::clamp(static_cast<float>(fuelKg) / std::max(fuelRefMax, 1.0f), 0.0f, 1.0f);
    const ImU32 fuelCol = (fuelFrac < 0.16f) ? colour(248, 86, 86, 245)
                        : (fuelFrac < 0.30f) ? colour(250, 192, 42, 245)
                                             : colour(45, 212, 166, 240);

    // Mini wing+fuselage tank silhouette on left of bottom strip
    const float tankBoxW = std::clamp((f1.x - f0.x) * 0.22f, 34.0f * k, 58.0f * k);
    const ImVec2 tc(f0.x + pad + tankBoxW * 0.5f, (f0.y + f1.y) * 0.5f);
    const float ts = std::min(tankBoxW * 0.44f, (f1.y - f0.y) * 0.42f);
    const ImVec2 fus0(tc.x - ts * 0.24f, tc.y - ts * 0.92f);
    const ImVec2 fus1(tc.x + ts * 0.24f, tc.y + ts * 0.92f);
    const ImVec2 wng0(tc.x - ts * 0.98f, tc.y - ts * 0.12f);
    const ImVec2 wng1(tc.x + ts * 0.98f, tc.y + ts * 0.32f);
    dl->AddRectFilled(wng0, wng1, colour(22, 34, 48, 240), 2.0f * k);
    dl->AddRectFilled(fus0, fus1, colour(22, 34, 48, 240), 2.5f * k);
    // Fill tank level proportionally from bottom
    const float fillY = fus1.y - (fus1.y - fus0.y) * fuelFrac;
    dl->AddRectFilled(ImVec2(fus0.x + 1.0f, fillY), ImVec2(fus1.x - 1.0f, fus1.y - 1.0f), fuelCol, 1.5f * k);
    if (fillY < wng1.y) {
        dl->AddRectFilled(ImVec2(wng0.x + 1.0f, std::max(wng0.y + 1.0f, fillY)), ImVec2(wng1.x - 1.0f, wng1.y - 1.0f), fuelCol, 1.5f * k);
    }
    dl->AddRect(wng0, wng1, colour(110, 148, 180, 195), 2.0f * k, 1.0f, ImDrawFlags_None);
    dl->AddRect(fus0, fus1, colour(138, 178, 212, 225), 2.5f * k, 1.0f, ImDrawFlags_None);

    // Right side of bottom strip: Fuel Bar + CG Balance Marker
    const float rx0 = f0.x + pad + tankBoxW + 8.0f * k;
    const float rx1 = f1.x - pad;
    const float rw = std::max(40.0f, rx1 - rx0);
    const float row1Y = f0.y + 4.0f * k;
    char fHdr[64];
    if (smsCg && smsCg->playtimeMinutes > 0.5f) {
        std::snprintf(fHdr, sizeof fHdr, "油量 %.0f kg · 留空 %.0f min", fuelKg, static_cast<double>(smsCg->playtimeMinutes));
    } else {
        std::snprintf(fHdr, sizeof fHdr, "燃油 %.0f kg · 质量 %.0f t", fuelKg, massKg * 1e-3);
    }
    dl->AddText(ImVec2(rx0, row1Y), colour(226, 236, 246, 250), fHdr);

    const float barY0 = row1Y + txtH + 3.0f * k;
    const float barH = 7.0f * k;
    dl->AddRectFilled(ImVec2(rx0, barY0), ImVec2(rx1, barY0 + barH), colour(20, 30, 44, 245), 3.0f * k);
    dl->AddRectFilled(ImVec2(rx0, barY0), ImVec2(rx0 + rw * fuelFrac, barY0 + barH), fuelCol, 3.0f * k);
    // Bingo fuel marker tick at 20%
    const float bingoX = rx0 + rw * 0.20f;
    dl->AddLine(ImVec2(bingoX, barY0 - 1.0f), ImVec2(bingoX, barY0 + barH + 1.0f), colour(250, 204, 21, 220), 1.5f * k);

    // Longitudinal CG envelope bar below fuel bar (when available)
    const float cgY0 = barY0 + barH + 5.0f * k;
    if (smsCg && (smsCg->flags & ipc::kAvSmsHasCg) != 0u && cgY0 + 8.0f * k <= f1.y - 2.0f * k) {
        const float cgH = std::min(8.0f * k, f1.y - cgY0 - 3.0f * k);
        const float dx = smsCg->cgBodyM[0] - smsCg->emptyCgBodyM[0];
        dl->AddRectFilled(ImVec2(rx0, cgY0), ImVec2(rx1, cgY0 + cgH), colour(18, 26, 38, 240), 2.5f * k);
        // Safe MAC center band
        dl->AddRectFilled(ImVec2(rx0 + rw * 0.30f, cgY0 + 1.0f), ImVec2(rx0 + rw * 0.70f, cgY0 + cgH - 1.0f),
                          colour(24, 72, 58, 165), 1.5f * k);
        const float midX = rx0 + rw * 0.5f;
        dl->AddLine(ImVec2(midX, cgY0), ImVec2(midX, cgY0 + cgH), colour(94, 114, 138, 220), 1.0f);
        const float cgX = midX + std::clamp(dx / 0.80f, -0.92f, 0.92f) * (rw * 0.46f);
        dl->AddCircleFilled(ImVec2(cgX, cgY0 + cgH * 0.5f), std::max(3.0f * k, cgH * 0.48f), colour(52, 232, 164, 255), 12);
    }
}

void MissionGui::drawInlineAirframeGearBody(float fontScale) const {
    const float k = uiScale() * std::clamp(fontScale, 0.75f, 1.35f);
    if (!hasOwnState_) {
        ImGui::TextDisabled("当前无聚焦载具");
        return;
    }
    const auto& s = ownState_;
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float totalW = std::max(140.0f, avail.x);
    const float totalH = std::max(122.0f * k, avail.y - 2.0f * k);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 p1(p0.x + totalW, p0.y + totalH);
    ImGui::InvisibleButton("##inline_fcs_glass", ImVec2(totalW, totalH));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    constexpr float kPiF = 3.14159265f;
    const float txtH = ImGui::GetTextLineHeight();

    // 1. Left Box: High-Detail FCS Planform + Live Control Surfaces + 3-Gear Oleo Compression Indicators
    const float leftW = std::clamp(totalW * 0.48f, 108.0f * k, 186.0f * k);
    const ImVec2 f0 = p0;
    const ImVec2 f1(p0.x + leftW, p1.y);
    dl->AddRectFilled(f0, f1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(f0, f1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    const ImVec2 fc((f0.x + f1.x) * 0.5f, (f0.y + f1.y) * 0.50f);
    const float sc = std::min((f1.x - f0.x) * 0.42f, (f1.y - f0.y) * 0.40f);
    const ImVec2 plan[13] = {
        {fc.x,              fc.y - sc * 1.02f}, {fc.x + sc * 0.16f, fc.y - sc * 0.34f},
        {fc.x + sc * 0.96f, fc.y + sc * 0.14f}, {fc.x + sc * 0.96f, fc.y + sc * 0.30f},
        {fc.x + sc * 0.22f, fc.y + sc * 0.34f}, {fc.x + sc * 0.54f, fc.y + sc * 0.72f},
        {fc.x + sc * 0.18f, fc.y + sc * 0.86f}, {fc.x - sc * 0.18f, fc.y + sc * 0.86f},
        {fc.x - sc * 0.54f, fc.y + sc * 0.72f}, {fc.x - sc * 0.22f, fc.y + sc * 0.34f},
        {fc.x - sc * 0.96f, fc.y + sc * 0.30f}, {fc.x - sc * 0.96f, fc.y + sc * 0.14f},
        {fc.x - sc * 0.16f, fc.y - sc * 0.34f},
    };
    dl->AddPolyline(plan, 13, colour(114, 162, 198, 220), 1.4f * k, ImDrawFlags_Closed);

    auto drawDeflectBar = [&](ImVec2 anchor, float width, float norm, ImU32 posCol, ImU32 negCol) {
        const float hBar = std::clamp(norm, -1.0f, 1.0f) * (sc * 0.28f);
        const ImU32 col = (norm >= 0.0f) ? posCol : negCol;
        const float yA = anchor.y;
        const float yB = anchor.y + hBar;
        dl->AddRectFilled(ImVec2(anchor.x - width * 0.5f, std::min(yA, yB)),
                          ImVec2(anchor.x + width * 0.5f, std::max(yA, yB) + (std::abs(hBar) < 1.5f ? 1.5f : 0.0f)),
                          col, 1.5f * k);
    };
    const float ailNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.aileronRad) / 25.0, -1.0, 1.0));
    const float elvNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.elevatorRad) / 25.0, -1.0, 1.0));
    const float rudNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.rudderRad) / 30.0, -1.0, 1.0));
    const float flpNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.flapsRad) / 35.0, 0.0, 1.0));
    const float lefNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.leadingEdgeFlapRad) / 30.0, 0.0, 1.0));

    // Leading-edge flaps (LEF) highlighted along swept wing leading edge
    if (lefNorm > 0.03f) {
        const ImU32 lefCol = colour(56, 224, 212, static_cast<int>(100.0f + 150.0f * lefNorm));
        dl->AddLine(ImVec2(fc.x - sc * 0.22f, fc.y - sc * 0.28f), ImVec2(fc.x - sc * 0.90f, fc.y + sc * 0.10f), lefCol, 2.4f * k);
        dl->AddLine(ImVec2(fc.x + sc * 0.22f, fc.y - sc * 0.28f), ImVec2(fc.x + sc * 0.90f, fc.y + sc * 0.10f), lefCol, 2.4f * k);
    }
    drawDeflectBar(ImVec2(fc.x - sc * 0.68f, fc.y + sc * 0.28f), sc * 0.32f, -ailNorm, colour(64, 218, 255, 240), colour(255, 178, 56, 240));
    drawDeflectBar(ImVec2(fc.x + sc * 0.68f, fc.y + sc * 0.28f), sc * 0.32f, +ailNorm, colour(64, 218, 255, 240), colour(255, 178, 56, 240));
    if (flpNorm > 0.02f) {
        drawDeflectBar(ImVec2(fc.x - sc * 0.36f, fc.y + sc * 0.32f), sc * 0.22f, flpNorm, colour(86, 232, 146, 235), colour(86, 232, 146, 235));
        drawDeflectBar(ImVec2(fc.x + sc * 0.36f, fc.y + sc * 0.32f), sc * 0.22f, flpNorm, colour(86, 232, 146, 235), colour(86, 232, 146, 235));
    }
    drawDeflectBar(ImVec2(fc.x - sc * 0.36f, fc.y + sc * 0.72f), sc * 0.26f, elvNorm, colour(178, 134, 255, 240), colour(255, 128, 176, 240));
    drawDeflectBar(ImVec2(fc.x + sc * 0.36f, fc.y + sc * 0.72f), sc * 0.26f, elvNorm, colour(178, 134, 255, 240), colour(255, 128, 176, 240));
    dl->AddLine(ImVec2(fc.x, fc.y + sc * 0.56f), ImVec2(fc.x + rudNorm * sc * 0.34f, fc.y + sc * 0.88f),
                colour(72, 242, 178, 255), 2.4f * k);
    if (s.speedbrakePosition > 0.05f) {
        const float sbW = sc * 0.26f * std::clamp(s.speedbrakePosition, 0.0f, 1.0f);
        dl->AddRectFilled(ImVec2(fc.x - sbW, fc.y - sc * 0.08f), ImVec2(fc.x + sbW, fc.y + sc * 0.14f),
                          colour(255, 168, 48, 235), 2.0f * k);
    }

    // 3-Gear Landing Lights + Live Oleo Strut Compression Micro-Bars directly on planform
    const ImU32 gearLightCol = (s.gearPosition > 0.95) ? colour(52, 236, 134, 255)
                             : (s.gearPosition > 0.05) ? colour(250, 198, 46, 255)
                                                       : colour(71, 85, 105, 165);
    const ImVec2 gearPts[3] = {
        {fc.x,              fc.y - sc * 0.56f},
        {fc.x - sc * 0.30f, fc.y + sc * 0.12f},
        {fc.x + sc * 0.30f, fc.y + sc * 0.12f},
    };
    for (int wi = 0; wi < 3; ++wi) {
        const float comp = (wi < s.wheelCount) ? static_cast<float>(std::clamp(s.wheelCompressionM[wi] / 0.35, 0.0, 1.0)) : 0.0f;
        const float rL = 3.2f * k;
        dl->AddCircleFilled(gearPts[wi], rL, gearLightCol, 12);
        if (comp > 0.02f) {
            // Glowing emerald oleo load ring around compressed gear tire
            dl->AddCircle(gearPts[wi], rL + 2.5f * k * comp, colour(110, 248, 192, 240), 12, 1.5f * k);
        }
    }
    const char* statusTag = s.crashed ? "触地毁伤" : (s.onGround ? "甲板/跑道接地" : "空中正常");
    const ImU32 statusCol = s.crashed ? colour(255, 86, 82, 255) : (s.onGround ? colour(250, 204, 21, 245) : colour(52, 211, 153, 240));
    const ImVec2 stSz = ImGui::CalcTextSize(statusTag);
    dl->AddText(ImVec2((f0.x + f1.x - stSz.x) * 0.5f, f1.y - txtH - 3.0f * k), statusCol, statusTag);

    // 2. Right Box: Dual Curved Arc Gauges (AoA α + Load Factor G) + Slip Ball + P/Q/R Rate Bars
    const ImVec2 t0(f1.x + 5.0f * k, p0.y);
    const ImVec2 t1 = p1;
    dl->AddRectFilled(t0, t1, colour(9, 13, 20, 255), 5.0f * k);
    dl->AddRect(t0, t1, palette::p2Divider(), 5.0f * k, 1.0f, ImDrawFlags_None);

    const float rw = t1.x - t0.x;
    const float rh = t1.y - t0.y;

    // Live simulation-driven Pilot Physiology status badge (G-LOC / Blackout / Redout / Greyout + cerebral perfusion %)
    // Computed BEFORE positioning the AoA & G-load dials so the badge reserves its own header strip with zero overlap.
    bool showPhysBadge = false;
    char physBuf[48] = {};
    ImU32 physBg = 0;
    ImU32 physFg = 0;
    if (focusedCrew_ && (focusedCrew_->flags & ipc::kAvCompDestroyed) == 0u) {
        const std::uint32_t cf = focusedCrew_->flags;
        const bool isGloc = (cf & ipc::kAvCompPilotGloc) != 0u;
        const bool isBlackout = (cf & ipc::kAvCompPilotBlackout) != 0u;
        const bool isRedout = (cf & ipc::kAvCompPilotRedout) != 0u;
        const bool isGreyout = (cf & ipc::kAvCompPilotGreyout) != 0u;
        const float bloodPct = std::clamp(focusedCrew_->fuelFraction01 * 100.0f, 0.0f, 100.0f);
        if (isGloc || isBlackout || isRedout || isGreyout || bloodPct < 96.0f) {
            showPhysBadge = true;
            const char* stateLbl = isGloc ? "G-LOC 失能"
                                 : isBlackout ? "黑视"
                                 : isRedout ? "红视"
                                 : isGreyout ? "灰视"
                                             : "抗荷";
            physBg = isGloc ? colour(185, 28, 28, 235)
                   : (isBlackout || isRedout) ? colour(153, 27, 27, 215)
                   : isGreyout ? colour(161, 98, 7, 210)
                               : colour(30, 58, 95, 190);
            physFg = (isGloc || isBlackout || isRedout) ? colour(255, 240, 240, 255)
                                                        : colour(254, 240, 138, 255);
            std::snprintf(physBuf, sizeof physBuf, "%s · 脑供血 %.0f%%", stateLbl, static_cast<double>(bloodPct));
        }
    }

    float dialTopY = t0.y + 4.0f * k;
    if (showPhysBadge) {
        const ImVec2 psz = ImGui::CalcTextSize(physBuf);
        const float bx0 = t0.x + 6.0f * k;
        const float bx1 = t1.x - 6.0f * k;
        const float by0 = t0.y + 3.0f * k;
        const float by1 = by0 + psz.y + 4.0f * k;
        dl->AddRectFilled(ImVec2(bx0, by0), ImVec2(bx1, by1), physBg, 4.0f * k);
        dl->AddText(ImVec2(0.5f * (bx0 + bx1) - psz.x * 0.5f, by0 + 2.0f * k), physFg, physBuf);
        dialTopY = by1 + 4.0f * k;
    }

    const float gaugeAreaH = std::max(36.0f * k, std::min(rh * 0.56f, (t1.y - 38.0f * k) - dialTopY));
    const float gRad = std::clamp(std::min(rw * 0.21f, gaugeAreaH * 0.44f), 12.0f * k, 32.0f * k);

    auto drawMiniArc = [&](ImVec2 c, float r, float frac, float greenLo, float greenHi, float warnHi,
                           const char* label, const char* valTxt, ImU32 valCol) {
        const float a0 = kPiF * 0.80f;
        const float aSp = kPiF * 1.40f;
        dl->PathClear(); dl->PathArcTo(c, r, a0, a0 + aSp, 20); dl->PathStroke(colour(28, 40, 56, 230), ImDrawFlags_None, 3.6f * k);
        dl->PathClear(); dl->PathArcTo(c, r, a0 + aSp * greenLo, a0 + aSp * greenHi, 12); dl->PathStroke(colour(45, 212, 136, 175), ImDrawFlags_None, 3.6f * k);
        dl->PathClear(); dl->PathArcTo(c, r, a0 + aSp * warnHi, a0 + aSp, 10); dl->PathStroke(colour(244, 68, 68, 195), ImDrawFlags_None, 3.6f * k);
        const float fCl = std::clamp(frac, 0.0f, 1.0f);
        dl->PathClear(); dl->PathArcTo(c, r, a0, a0 + aSp * fCl, 20); dl->PathStroke(valCol, ImDrawFlags_None, 3.8f * k);
        const float ang = a0 + aSp * fCl;
        dl->AddLine(ImVec2(c.x + std::cos(ang) * (r * 0.48f), c.y + std::sin(ang) * (r * 0.48f)),
                    ImVec2(c.x + std::cos(ang) * (r + 1.5f * k), c.y + std::sin(ang) * (r + 1.5f * k)),
                    colour(248, 250, 252, 255), 1.6f * k);
        const ImVec2 vsz = ImGui::CalcTextSize(valTxt);
        dl->AddText(ImVec2(c.x - vsz.x * 0.5f, c.y - vsz.y * 0.5f), valCol, valTxt);
        const ImVec2 lsz = ImGui::CalcTextSize(label);
        dl->AddText(ImVec2(c.x - lsz.x * 0.5f, c.y + r * 0.58f), colour(148, 163, 184, 235), label);
    };

    const double aoaDeg = units::radiansToDegrees(s.alphaRad);
    const double gVal = s.loadFactor;
    char aoaBuf[16], gBuf[16];
    std::snprintf(aoaBuf, sizeof aoaBuf, "%.1f°", aoaDeg);
    std::snprintf(gBuf, sizeof gBuf, "%.1fG", gVal);
    const ImU32 aoaCol = (aoaDeg > 20.0) ? colour(255, 86, 82, 255)
                       : (aoaDeg >= 6.5 && aoaDeg <= 10.5) ? colour(52, 236, 134, 255)
                                                           : colour(56, 189, 248, 255);
    const ImU32 gCol = (gVal > 7.5 || gVal < -1.5) ? colour(255, 86, 82, 255)
                     : (gVal > 5.0) ? colour(250, 198, 46, 255)
                                    : colour(125, 211, 252, 255);

    const float dialCy = dialTopY + 2.0f * k + gRad;
    drawMiniArc(ImVec2(t0.x + rw * 0.27f, dialCy), gRad, static_cast<float>((aoaDeg + 5.0) / 35.0),
                11.5f / 35.0f, 15.5f / 35.0f, 25.0f / 35.0f, "迎角", aoaBuf, aoaCol);
    drawMiniArc(ImVec2(t0.x + rw * 0.73f, dialCy), gRad, static_cast<float>((gVal + 3.0) / 12.0),
                3.5f / 12.0f, 6.0f / 12.0f, 10.5f / 12.0f, "过载", gBuf, gCol);

    // Turn-and-Slip Ball Inclinometer (betaRad)
    const float slipY = std::min(t1.y - 34.0f * k, dialCy + gRad + txtH + 4.0f * k);
    const float slipX0 = t0.x + 8.0f * k;
    const float slipX1 = t1.x - 8.0f * k;
    const float slipH = 10.0f * k;
    if (slipY + slipH < t1.y - 16.0f * k) {
        dl->AddRectFilled(ImVec2(slipX0, slipY), ImVec2(slipX1, slipY + slipH), colour(18, 26, 38, 240), slipH * 0.5f);
        const float midX = (slipX0 + slipX1) * 0.5f;
        const float betaNorm = static_cast<float>(std::clamp(units::radiansToDegrees(s.betaRad) / 12.0, -0.92, 0.92));
        const float ballX = midX - betaNorm * ((slipX1 - slipX0) * 0.44f);
        dl->AddCircleFilled(ImVec2(ballX, slipY + slipH * 0.5f), slipH * 0.40f, colour(236, 244, 252, 250), 12);
        // Center cage marks
        dl->AddLine(ImVec2(midX - slipH * 0.55f, slipY), ImVec2(midX - slipH * 0.55f, slipY + slipH), colour(148, 163, 184, 210), 1.3f * k);
        dl->AddLine(ImVec2(midX + slipH * 0.55f, slipY), ImVec2(midX + slipH * 0.55f, slipY + slipH), colour(148, 163, 184, 210), 1.3f * k);
    }

    // Bipolar P / Q / R Angular-Rate Micro-Bars along bottom of right box
    const float rateY0 = slipY + slipH + 5.0f * k;
    const float rateAreaH = t1.y - rateY0 - 4.0f * k;
    if (rateAreaH >= 12.0f * k) {
        const char* rLbls[3] = {"P", "Q", "R"};
        const double rDeg[3] = {
            units::radiansToDegrees(s.angularRateBodyRadS[0]),
            units::radiansToDegrees(s.angularRateBodyRadS[1]),
            units::radiansToDegrees(s.angularRateBodyRadS[2]),
        };
        const ImU32 rCols[3] = {colour(56, 189, 248, 235), colour(192, 132, 252, 235), colour(52, 211, 153, 235)};
        const float barStep = std::min(10.0f * k, rateAreaH / 3.0f);
        const float barX0 = t0.x + 20.0f * k;
        const float barX1 = t1.x - 8.0f * k;
        const float barMid = (barX0 + barX1) * 0.5f;
        const float halfBw = std::max(10.0f, (barX1 - barX0) * 0.5f);
        for (int ri = 0; ri < 3; ++ri) {
            const float ry = rateY0 + static_cast<float>(ri) * barStep;
            const float bh = std::max(3.5f * k, barStep - 3.0f * k);
            dl->AddText(ImVec2(t0.x + 7.0f * k, ry - 2.0f * k), colour(148, 163, 184, 235), rLbls[ri]);
            dl->AddRectFilled(ImVec2(barX0, ry), ImVec2(barX1, ry + bh), colour(20, 30, 44, 230), 2.0f * k);
            dl->AddLine(ImVec2(barMid, ry), ImVec2(barMid, ry + bh), colour(94, 114, 138, 200), 1.0f);
            const float norm = static_cast<float>(std::clamp(rDeg[ri] / (ri == 0 ? 120.0 : 45.0), -1.0, 1.0));
            const float xE = barMid + norm * halfBw;
            dl->AddRectFilled(ImVec2(std::min(barMid, xE), ry + 0.5f), ImVec2(std::max(barMid, xE), ry + bh - 0.5f), rCols[ri], 1.5f * k);
        }
    }
}

} // namespace fsim::ui
