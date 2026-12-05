#include "visualization/ui/ScenarioHubGui.h"

#include "foundation/core/Json.h"
#include "visualization/ui/Colour.h"

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <set>

namespace fsim::ui {

namespace {

std::string stripJsbsimPrefix(std::string type) {
    if (type.rfind("jsbsim:", 0) == 0) return type.substr(7);
    return type;
}

const char* weatherCodeForIndex(int idx) noexcept {
    switch (idx) {
    case 1: return "clear";
    case 2: return "few";
    case 3: return "scattered";
    case 4: return "broken";
    case 5: return "overcast";
    case 6: return "rain";
    default: return "";
    }
}

const char* loadoutCodeForIndex(int idx) noexcept {
    switch (idx) {
    case 1: return "air_superiority";
    case 2: return "clean";
    case 3: return "external_tanks";
    default: return "";
    }
}

} // namespace

ScenarioHubGui::ScenarioHubGui(std::shared_ptr<ViewerControls> controls)
    : controls_(std::move(controls)) {}

bool ScenarioHubGui::parseScenarioCard(const std::filesystem::path& path, ScenarioCard& out, std::string* error) {
    try {
        std::ifstream in(path, std::ios::binary);
        if (!in) {
            if (error) *error = "cannot open file: " + path.string();
            return false;
        }
        const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        const core::Json doc = core::Json::parse(text, path.string());
        if (!doc.isObject()) {
            if (error) *error = "scenario root must be a JSON object";
            return false;
        }
        const std::string schema = doc.string("schema", "");
        if (schema != "fsim.scenario.v1") {
            if (error) *error = "unsupported schema: " + schema;
            return false;
        }
        const std::string id = doc.string("id", "");
        if (id.empty()) {
            if (error) *error = "missing scenario id";
            return false;
        }

        ScenarioCard card;
        card.id = id;
        card.titleZh = doc.string("title_zh", id);
        card.titleEn = doc.string("title_en", id);
        card.summaryZh = doc.string("summary_zh", "");
        card.categoryZh = doc.string("category_zh", "综合想定");
        card.difficulty = doc.string("difficulty", "standard");
        card.recommendedViewMode = doc.string("recommended_view_mode", "realistic");
        if (card.recommendedViewMode != "tacview" && card.recommendedViewMode != "realistic") {
            card.recommendedViewMode = "realistic";
        }
        card.durationS = std::max(10.0, doc.number("duration_s", 180.0));
        card.filePath = path;

        if (doc.has("environment")) {
            const auto& env = doc.child("environment");
            card.weatherPreset = env.string("weather_preset", "scattered");
        }
        if (doc.has("theatre")) {
            const auto& th = doc.child("theatre");
            card.centerLatDeg = th.number("center_lat_deg", card.centerLatDeg);
            card.centerLonDeg = th.number("center_lon_deg", card.centerLonDeg);
        }
        if (doc.has("carriers") && doc.child("carriers").isArray()) {
            card.hasCarriers = !doc.child("carriers").asArray().empty();
        }
        if (doc.has("datalinks") && doc.child("datalinks").isArray()) {
            card.hasDatalinks = !doc.child("datalinks").asArray().empty();
        }

        if (!doc.has("aircraft") || !doc.child("aircraft").isArray()) {
            if (error) *error = "missing aircraft array";
            return false;
        }
        const auto& aircraft = doc.child("aircraft").asArray();
        if (aircraft.empty()) {
            if (error) *error = "aircraft array must not be empty";
            return false;
        }

        std::vector<std::string> uniqueTypes;
        for (std::size_t i = 0; i < aircraft.size(); ++i) {
            const auto& ac = aircraft[i];
            if (!ac.isObject()) continue;
            ++card.aircraftCount;
            const std::string side = ac.string("side", "neutral");
            if (side == "blue") ++card.blueCount;
            else if (side == "red") ++card.redCount;

            const std::string shortType = stripJsbsimPrefix(ac.string("type", "f16c"));
            if (i == 0) {
                card.primaryAircraft = shortType;
                card.primaryAltitudeM = ac.number("altitude_msl_m", card.primaryAltitudeM);
                card.primaryAirspeedMs = ac.number("airspeed_ms", card.primaryAirspeedMs);
                if (!doc.has("theatre")) {
                    card.centerLatDeg = ac.number("latitude_deg", card.centerLatDeg);
                    card.centerLonDeg = ac.number("longitude_deg", card.centerLonDeg);
                }
            }
            if (!shortType.empty() &&
                std::find(uniqueTypes.begin(), uniqueTypes.end(), shortType) == uniqueTypes.end()) {
                uniqueTypes.push_back(shortType);
            }
        }
        for (std::size_t i = 0; i < uniqueTypes.size(); ++i) {
            if (i > 0) card.rosterPreview += " · ";
            card.rosterPreview += uniqueTypes[i];
        }

        out = std::move(card);
        return true;
    } catch (const std::exception& e) {
        if (error) *error = e.what();
        return false;
    } catch (...) {
        if (error) *error = "unknown parse error";
        return false;
    }
}

std::vector<ScenarioCard> ScenarioHubGui::scanScenarios(const std::filesystem::path& dir) {
    std::vector<ScenarioCard> out;
    std::error_code ec;
    if (dir.empty() || !std::filesystem::is_directory(dir, ec)) return out;

    std::vector<std::filesystem::path> files;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file(ec)) continue;
        if (entry.path().extension() == ".json") files.push_back(entry.path());
    }
    std::sort(files.begin(), files.end());

    for (const auto& f : files) {
        ScenarioCard card;
        if (parseScenarioCard(f, card)) out.push_back(std::move(card));
    }
    return out;
}

void ScenarioHubGui::setScenarios(std::vector<ScenarioCard> cards) {
    cards_ = std::move(cards);
    if (cards_.empty()) {
        selectedIndex_ = 0;
        return;
    }
    if (selectedIndex_ < 0 || static_cast<std::size_t>(selectedIndex_) >= cards_.size()) {
        selectedIndex_ = 0;
    }
    launchViewMode_ = (cards_[static_cast<std::size_t>(selectedIndex_)].recommendedViewMode == "tacview")
        ? static_cast<int>(ViewMode::Tacview)
        : static_cast<int>(ViewMode::Realistic);
}

void ScenarioHubGui::setActiveScenario(std::string scenarioId, std::string statusMessage) {
    activeScenarioId_ = std::move(scenarioId);
    if (!statusMessage.empty()) {
        statusMessage_ = std::move(statusMessage);
        statusIsError_ = false;
    }
    selectScenarioById(activeScenarioId_);
}

void ScenarioHubGui::setStatusMessage(std::string message, bool isError) {
    statusMessage_ = std::move(message);
    statusIsError_ = isError;
}

bool ScenarioHubGui::selectScenarioById(const std::string& id) {
    for (std::size_t i = 0; i < cards_.size(); ++i) {
        if (cards_[i].id == id) {
            selectedIndex_ = static_cast<int>(i);
            launchViewMode_ = (cards_[i].recommendedViewMode == "tacview")
                ? static_cast<int>(ViewMode::Tacview)
                : static_cast<int>(ViewMode::Realistic);
            return true;
        }
    }
    return false;
}

bool ScenarioHubGui::takeLaunchRequest(ScenarioLaunchRequest& out) {
    if (!hasPendingLaunch_) return false;
    out = pendingLaunch_;
    hasPendingLaunch_ = false;
    return true;
}

bool ScenarioHubGui::takeRefreshRequest() {
    if (!hasPendingRefresh_) return false;
    hasPendingRefresh_ = false;
    return true;
}

void ScenarioHubGui::record(vsg::CommandBuffer&) const {
    if (!controls_ || !controls_->scenarioHubOpen.load(std::memory_order_relaxed)) return;

    const float s = uiScale();
    const ImVec2 disp = ImGui::GetIO().DisplaySize;
    const float topBarY = std::max(34.0f * s, controls_->topBarBottomPx.load(std::memory_order_relaxed));
    const float margin = 10.0f * s;
    const float drawerW = std::min(510.0f * s, std::max(340.0f * s, disp.x * 0.34f));
    const float maxDrawerH = std::max(260.0f * s, disp.y - topBarY - margin * 2.0f - 54.0f * s);
    const float drawerH = std::min(720.0f * s, maxDrawerH);

    ImGui::SetNextWindowPos(ImVec2(margin, topBarY + 6.0f * s), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(drawerW, drawerH), ImGuiCond_Always);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(14.0f * s, 11.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(7.0f * s, 6.0f * s));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(0.048f, 0.068f, 0.102f, 0.94f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.28f, 0.56f, 0.80f, 0.52f));

    bool open = true;
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar;
    if (!ImGui::Begin("想定库###scenario_hub_drawer", &open, flags)) {
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(3);
        return;
    }

    // Header row
    ImGui::TextColored(tint(0.46f, 0.84f, 1.0f), "交互式想定库 · Scenario Hub");
    ImGui::SameLine();
    const float rightBtnsW = 92.0f * s;
    const float availX = ImGui::GetContentRegionAvail().x;
    if (availX > rightBtnsW) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + availX - rightBtnsW);
    if (ImGui::SmallButton("刷新")) hasPendingRefresh_ = true;
    ImGui::SameLine(0.0f, 4.0f * s);
    if (ImGui::SmallButton("关闭")) {
        controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
    }

    if (!statusMessage_.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, statusIsError_ ? warningText() : tint(0.42f, 0.90f, 0.68f));
        ImGui::TextWrapped("%s", statusMessage_.c_str());
        ImGui::PopStyleColor();
    } else {
        ImGui::PushStyleColor(ImGuiCol_Text, tint(0.58f, 0.70f, 0.84f, 0.92f));
        ImGui::TextWrapped("选择预设想定或自定义 JSON（scenarios/*.json），一键调整气象与观测模式并启动实时仿真");
        ImGui::PopStyleColor();
    }

    // Category filter bar
    std::vector<std::string> categories{"全部"};
    for (const auto& c : cards_) {
        if (!c.categoryZh.empty() &&
            std::find(categories.begin(), categories.end(), c.categoryZh) == categories.end()) {
            categories.push_back(c.categoryZh);
        }
    }
    if (categoryFilter_ >= static_cast<int>(categories.size())) categoryFilter_ = 0;
    for (int ci = 0; ci < static_cast<int>(categories.size()); ++ci) {
        if (ci > 0) ImGui::SameLine(0.0f, 4.0f * s);
        const bool active = (categoryFilter_ == ci);
        if (active) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.16f, 0.46f, 0.72f, 0.95f));
        if (ImGui::SmallButton(categories[static_cast<std::size_t>(ci)].c_str())) categoryFilter_ = ci;
        if (active) ImGui::PopStyleColor();
    }
    ImGui::Separator();

    // Scrollable card list
    const float footerH = 184.0f * s;
    const float listH = std::max(110.0f * s, ImGui::GetContentRegionAvail().y - footerH);
    if (ImGui::BeginChild("##scenario_cards_scroll", ImVec2(0.0f, listH), true)) {
        if (cards_.empty()) {
            ImGui::TextDisabled("未在 scenarios/ 目录发现有效想定文件（schema: fsim.scenario.v1）");
        }
        const std::string& activeCat = categories[static_cast<std::size_t>(categoryFilter_)];
        for (std::size_t i = 0; i < cards_.size(); ++i) {
            const auto& card = cards_[i];
            if (categoryFilter_ > 0 && card.categoryZh != activeCat) continue;

            const bool isSel = (static_cast<int>(i) == selectedIndex_);
            const bool isRunning = (!activeScenarioId_.empty() && activeScenarioId_ == card.id);
            ImGui::PushID(static_cast<int>(i));

            const ImVec2 cardMin = ImGui::GetCursorScreenPos();
            const float cardW = std::max(120.0f, ImGui::GetContentRegionAvail().x);
            const float cardH = 68.0f * s;
            if (ImGui::InvisibleButton("##card_hit", ImVec2(cardW, cardH))) {
                selectedIndex_ = static_cast<int>(i);
                launchViewMode_ = (card.recommendedViewMode == "tacview")
                    ? static_cast<int>(ViewMode::Tacview)
                    : static_cast<int>(ViewMode::Realistic);
            }
            const bool hov = ImGui::IsItemHovered();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const ImVec2 cardMax(cardMin.x + cardW, cardMin.y + cardH);

            const ImU32 fillCol = isSel ? colour(22, 54, 86, 224)
                                : hov   ? colour(24, 38, 58, 210)
                                        : colour(16, 24, 36, 192);
            const ImU32 borderCol = isRunning ? colour(72, 232, 168, 235)
                                  : isSel     ? colour(86, 198, 255, 225)
                                              : colour(66, 92, 124, 110);
            dl->AddRectFilled(cardMin, cardMax, fillCol, 6.0f * s);
            dl->AddRect(cardMin, cardMax, borderCol, 6.0f * s, 0, (isSel || isRunning ? 1.5f : 1.0f) * s);

            // Title + view-mode badge
            const float pad = 9.0f * s;
            dl->AddText(ImVec2(cardMin.x + pad, cardMin.y + 7.0f * s),
                        colour(242, 248, 255, 255), card.titleZh.c_str());

            const bool recTac = (card.recommendedViewMode == "tacview");
            const char* badgeTxt = recTac ? "推荐 Tacview" : "推荐写实";
            const ImVec2 bSz = ImGui::CalcTextSize(badgeTxt);
            const float bPadX = 6.0f * s;
            const float bx1 = cardMax.x - pad;
            const float bx0 = bx1 - bSz.x - bPadX * 2.0f;
            const float by0 = cardMin.y + 6.0f * s;
            const float by1 = by0 + bSz.y + 3.0f * s;
            dl->AddRectFilled(ImVec2(bx0, by0), ImVec2(bx1, by1),
                              recTac ? colour(16, 94, 98, 220) : colour(26, 72, 116, 210), 4.0f * s);
            dl->AddText(ImVec2(bx0 + bPadX, by0 + 1.5f * s),
                        recTac ? colour(132, 246, 236, 255) : colour(156, 222, 255, 255), badgeTxt);

            // Meta line: category | aircraft counts | roster
            char metaLine[192];
            std::snprintf(metaLine, sizeof metaLine, "[%s]  共 %zu 架 (蓝 %zu / 红 %zu)%s%s  ·  %s",
                          card.categoryZh.c_str(), card.aircraftCount, card.blueCount, card.redCount,
                          card.hasCarriers ? " · 航母" : "",
                          card.hasDatalinks ? " · Link16" : "",
                          card.rosterPreview.c_str());
            dl->AddText(ImVec2(cardMin.x + pad, cardMin.y + 26.5f * s),
                        colour(136, 186, 222, 238), metaLine);

            // Truncated summary (UTF-8 codepoint-safe: pop continuation bytes first, then lead byte)
            std::string sum = card.summaryZh;
            const float maxSumW = std::max(80.0f, cardW - pad * 2.0f);
            if (ImGui::CalcTextSize(sum.c_str()).x > maxSumW && sum.size() > 6u) {
                while (sum.size() > 6u && ImGui::CalcTextSize((sum + "...").c_str()).x > maxSumW) {
                    while (!sum.empty() && (static_cast<unsigned char>(sum.back()) & 0xC0u) == 0x80u) {
                        sum.pop_back();
                    }
                    if (!sum.empty()) sum.pop_back();
                }
                sum += "...";
            }
            dl->AddText(ImVec2(cardMin.x + pad, cardMin.y + 46.0f * s),
                        colour(172, 190, 212, 220), sum.c_str());

            ImGui::PopID();
        }
    }
    ImGui::EndChild();

    // Launch parameter customization & action bar
    ImGui::Separator();
    const bool hasSelection = !cards_.empty() && selectedIndex_ >= 0 &&
                              static_cast<std::size_t>(selectedIndex_) < cards_.size();
    if (hasSelection) {
        const auto& selCard = cards_[static_cast<std::size_t>(selectedIndex_)];
        ImGui::TextColored(tint(0.92f, 0.96f, 1.0f), "已选想定：%s", selCard.titleZh.c_str());

        const char* weatherItems[] = {"跟随想定", "晴空 (clear)", "少云 (few)", "多云 (scattered)",
                                      "多云阴 (broken)", "阴天 (overcast)", "雨天 (rain)"};
        const char* loadoutItems[] = {"跟随想定默认", "空优挂载 (AAM)", "洁净构型 (无外挂)", "副油箱构型"};
        const float halfW = std::max(100.0f, (ImGui::GetContentRegionAvail().x - 10.0f * s) * 0.5f);

        ImGui::SetNextItemWidth(halfW);
        ImGui::Combo("##hub_weather", &weatherIdx_, weatherItems, 7);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(halfW);
        ImGui::Combo("##hub_loadout", &loadoutIdx_, loadoutItems, 4);

        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("启动视角：");
        ImGui::SameLine();
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_Border, tint(0.42f, 0.68f, 0.92f, 0.78f));
        ImGui::PushStyleColor(ImGuiCol_FrameBg, tint(0.10f, 0.16f, 0.25f, 0.94f));
        ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, tint(0.16f, 0.28f, 0.42f, 0.96f));
        ImGui::RadioButton("完整写实##hub_vm0", &launchViewMode_, static_cast<int>(ViewMode::Realistic));
        ImGui::SameLine();
        ImGui::RadioButton("Tacview 战术##hub_vm1", &launchViewMode_, static_cast<int>(ViewMode::Tacview));
        ImGui::SameLine();
        ImGui::Checkbox("录制 .fsrec", &recordFsrec_);
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar();

        ImGui::PushStyleColor(ImGuiCol_Button, tint(0.14f, 0.50f, 0.80f, 0.96f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.20f, 0.60f, 0.92f, 1.00f));
        if (ImGui::Button("启动此想定", ImVec2(148.0f * s, 30.0f * s))) {
            pendingLaunch_ = ScenarioLaunchRequest{};
            pendingLaunch_.scenarioId = selCard.id;
            pendingLaunch_.filePath = selCard.filePath;
            pendingLaunch_.weatherOverride = weatherCodeForIndex(weatherIdx_);
            pendingLaunch_.loadoutOverride = loadoutCodeForIndex(loadoutIdx_);
            pendingLaunch_.viewMode = launchViewMode_;
            pendingLaunch_.recordFsrec = recordFsrec_;
            pendingLaunch_.restartCurrent = false;
            hasPendingLaunch_ = true;
        }
        ImGui::PopStyleColor(2);

        ImGui::SameLine();
        if (ImGui::Button("重新开始当前", ImVec2(128.0f * s, 30.0f * s))) {
            pendingLaunch_ = ScenarioLaunchRequest{};
            pendingLaunch_.scenarioId = activeScenarioId_.empty() ? selCard.id : activeScenarioId_;
            pendingLaunch_.filePath = selCard.filePath;
            for (const auto& c : cards_) {
                if (c.id == pendingLaunch_.scenarioId) {
                    pendingLaunch_.filePath = c.filePath;
                    break;
                }
            }
            pendingLaunch_.weatherOverride = weatherCodeForIndex(weatherIdx_);
            pendingLaunch_.loadoutOverride = loadoutCodeForIndex(loadoutIdx_);
            pendingLaunch_.viewMode = launchViewMode_;
            pendingLaunch_.recordFsrec = recordFsrec_;
            pendingLaunch_.restartCurrent = true;
            hasPendingLaunch_ = true;
        }

        ImGui::SameLine();
        ImGui::TextDisabled("时长 %.0fs · %s", selCard.durationS, selCard.weatherPreset.c_str());
    }

    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(3);
}

} // namespace fsim::ui
