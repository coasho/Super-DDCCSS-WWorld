#include "visualization/ui/ScenarioHubGui.h"

#include "foundation/core/Json.h"
#include "visualization/ui/Colour.h"

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <set>

namespace fsim::ui {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDeg2Rad = kPi / 180.0f;

// Process-wide product font registry (validated against active ImGui::GetIO().Fonts on every draw).
ProductFonts gProductFonts{};

enum class FontTier : int {
    Title = 0,     ///< 28 px * dpi (bold)
    Header = 1,    ///< 20 px * dpi (bold)
    CardTitle = 2, ///< 17 px * dpi (bold)
    Body = 3,      ///< 14.5 px * dpi (regular)
    Micro = 4,     ///< 12 px * dpi (regular)
};

bool isFontValidForActiveAtlas(const ImFont* f) noexcept {
    if (!f) return false;
    const ImGuiIO& io = ImGui::GetIO();
    return f->OwnerAtlas == io.Fonts && f->IsLoaded() && f->LegacySize > 1.0f;
}

float activeLayoutScale() noexcept {
    if (gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.body)) {
        return std::max(0.85f, gProductFonts.body->LegacySize / 14.5f);
    }
    return std::max(0.85f, uiScale());
}

void resolveTierFont(FontTier tier, float u, ImFont*& outFont, float& outPx) noexcept {
    ImFont* cand = nullptr;
    float fallbackPx = 14.5f * u;
    switch (tier) {
    case FontTier::Title:
        cand = gProductFonts.title;
        fallbackPx = 27.0f * u;
        break;
    case FontTier::Header:
        cand = gProductFonts.header;
        fallbackPx = 20.0f * u;
        break;
    case FontTier::CardTitle:
        cand = gProductFonts.cardTitle;
        fallbackPx = 16.5f * u;
        break;
    case FontTier::Body:
        cand = gProductFonts.body;
        fallbackPx = 14.2f * u;
        break;
    case FontTier::Micro:
        cand = gProductFonts.micro;
        fallbackPx = 12.0f * u;
        break;
    }
    if (isFontValidForActiveAtlas(cand)) {
        outFont = cand;
        outPx = cand->LegacySize;
    } else {
        outFont = ImGui::GetFont();
        outPx = std::max(10.0f, fallbackPx);
    }
}

ImVec2 calcTierText(FontTier tier, float u, const char* text, float wrapW = 0.0f) {
    if (!text || !text[0]) return ImVec2(0.0f, 0.0f);
    ImFont* font = nullptr;
    float px = 14.0f;
    resolveTierFont(tier, u, font, px);
    if (!font) return ImGui::CalcTextSize(text);
    return font->CalcTextSizeA(px, FLT_MAX, wrapW, text);
}

void drawTierText(ImDrawList* dl, FontTier tier, float u, ImVec2 pos, ImU32 col,
                  const char* text, float wrapW = 0.0f) {
    if (!dl || !text || !text[0]) return;
    ImFont* font = nullptr;
    float px = 14.0f;
    resolveTierFont(tier, u, font, px);
    dl->AddText(font, px, pos, col, text, nullptr, wrapW);
}

std::string truncateUtf8(FontTier tier, float u, const std::string& raw, float maxW) {
    if (raw.empty() || maxW <= 24.0f) return raw;
    if (calcTierText(tier, u, raw.c_str()).x <= maxW) return raw;
    std::string s = raw;
    while (s.size() > 3u && calcTierText(tier, u, (s + "...").c_str()).x > maxW) {
        while (!s.empty() && (static_cast<unsigned char>(s.back()) & 0xC0u) == 0x80u) {
            s.pop_back();
        }
        if (!s.empty()) s.pop_back();
    }
    return s + "...";
}

std::string toLowerAscii(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string stripJsbsimPrefix(std::string type) {
    if (type.rfind("jsbsim:", 0) == 0) return type.substr(7);
    return type;
}

bool containsIgnoreCase(const std::string& hay, const std::string& needleLower) {
    if (needleLower.empty()) return true;
    return toLowerAscii(hay).find(needleLower) != std::string::npos;
}

std::string inferEntityRole(const std::string& shortType, const std::string& behavior) {
    const std::string t = toLowerAscii(shortType);
    const std::string b = toLowerAscii(behavior);
    if (t.rfind("kc", 0) == 0 || b.find("tanker") != std::string::npos) {
        if (t.rfind("kc", 0) == 0) return "tanker";
    }
    if (t == "e3g" || t == "e7a" || t == "e2d" || b.find("awacs") != std::string::npos) return "awacs";
    if (t == "ea18g" || t == "ec130h") return "ew";
    if (t == "b52h" || t == "h6k" || t == "b1b" || t == "b2a") return "bomber";
    return "fighter";
}

std::string formatSolarClock(float hours) {
    float h = std::fmod(hours, 24.0f);
    if (h < 0.0f) h += 24.0f;
    int hr = static_cast<int>(h) % 24;
    int mn = static_cast<int>(std::floor((h - std::floor(h)) * 60.0f + 0.5f));
    if (mn >= 60) {
        mn = 0;
        hr = (hr + 1) % 24;
    }
    char buf[16];
    std::snprintf(buf, sizeof buf, "%02d:%02d", hr, mn);
    return buf;
}

std::string formatFileSize(std::uint64_t bytes) {
    char buf[32];
    if (bytes >= 1024ull * 1024ull * 1024ull) {
        std::snprintf(buf, sizeof buf, "%.2f GB", static_cast<double>(bytes) / (1024.0 * 1024.0 * 1024.0));
    } else if (bytes >= 1024ull * 1024ull) {
        std::snprintf(buf, sizeof buf, "%.1f MB", static_cast<double>(bytes) / (1024.0 * 1024.0));
    } else if (bytes >= 1024ull) {
        std::snprintf(buf, sizeof buf, "%.0f KB", static_cast<double>(bytes) / 1024.0);
    } else {
        std::snprintf(buf, sizeof buf, "%llu B", static_cast<unsigned long long>(bytes));
    }
    return buf;
}

// =============================================================================
// Quick Sortie Builder Catalogs (All 6 US/PLAN Carriers + Airbase + Arena; 14 Aircraft; 6 Actions)
// =============================================================================

struct TheaterSpec {
    const char* id;
    const char* titleZh;
    const char* hullTag;
    const char* specsZh;
    bool isCarrier;
    bool isStobar;
    bool isEmals;
    bool isPlan;
    bool isAirbase;
    int catapultCount;
    int wireCount;
    float skiJumpDeg;
};

static constexpr TheaterSpec kTheaters[] = {
    {"CV-16",    "001型 辽宁舰 (CV-16)", "16", "304.5m · 14°滑跃 · 4阻拦索", true, true, false, true, false, 0, 4, 14.0f},
    {"CV-17",    "002型 山东舰 (CV-17)", "17", "308.0m · 12°滑跃 · 双层舰桥", true, true, false, true, false, 0, 4, 12.0f},
    {"CV-18",    "003型 福建舰 (CV-18)", "18", "316.0m · 3电磁弹射 · 隐身舰岛", true, false, true, true, false, 3, 4, 0.0f},
    {"CVN-78",   "福特级 福特号 (CVN-78)", "78", "337.0m · 4电磁弹射 · 3道AAG", true, false, true, false, false, 4, 3, 0.0f},
    {"CVN-76",   "尼米兹级 里根号 (CVN-76)", "76", "332.8m · 4蒸汽弹射 · 现代化舰岛", true, false, false, false, false, 4, 3, 0.0f},
    {"CVN-68",   "尼米兹级 尼米兹号 (CVN-68)", "68", "332.8m · 4蒸汽弹射 · 4道Mk7", true, false, false, false, false, 4, 4, 0.0f},
    {"KSFO",     "旧金山国际机场 (KSFO 28R)", "28R", "陆基混凝土跑道起降", false, false, false, false, true, 0, 0, 0.0f},
    {"OPEN_SKY", "高空自由与空战训练区", "BVR", "万米净空战术机动", false, false, false, false, false, 0, 0, 0.0f},
};
static constexpr int kTheaterCount = static_cast<int>(sizeof(kTheaters) / sizeof(kTheaters[0]));

enum class RefuelCapability : int {
    None = 0,
    BoomReceiver = 1,
    DrogueReceiver = 2,
    BoomTanker = 3,
    DrogueTanker = 4,
};

struct AircraftSpec {
    const char* id;
    const char* nameZh;
    const char* badgeZh;
    bool carrierCapable;
    bool heavyAirframe;
    bool isTanker;
    bool isAwacs;
    RefuelCapability refuel;
};

static constexpr AircraftSpec kAircraftCatalog[] = {
    {"j20a",   "歼-20A",           "隐身空优 · 软管受油", false, false, false, false, RefuelCapability::DrogueReceiver},
    {"j10a",   "歼-10A",           "敏捷战机 · 软管受油", false, false, false, false, RefuelCapability::DrogueReceiver},
    {"su27s",  "苏-27S / 重型舰载", "舰载起降 · 软管受油", true,  false, false, false, RefuelCapability::DrogueReceiver},
    {"fa18c",  "F/A-18C 大黄蜂",   "舰载起降 · 软管受油", true,  false, false, false, RefuelCapability::DrogueReceiver},
    {"ea18g",  "EA-18G 咆哮者",    "舰载起降 · 软管受油", true,  false, false, false, RefuelCapability::DrogueReceiver},
    {"rafale", "阵风 Rafale",      "舰载起降 · 软管受油", true,  false, false, false, RefuelCapability::DrogueReceiver},
    {"f35a",   "F-35A 闪电II",     "五代隐身 · 硬管受油", false, false, false, false, RefuelCapability::BoomReceiver},
    {"f22a",   "F-22A 猛禽",       "五代空优 · 硬管受油", false, false, false, false, RefuelCapability::BoomReceiver},
    {"f15c",   "F-15C 鹰",         "重型空优 · 硬管受油", false, false, false, false, RefuelCapability::BoomReceiver},
    {"f16c",   "F-16C 战隼",       "多用途 · 硬管受油",   false, false, false, false, RefuelCapability::BoomReceiver},
    {"kc135r", "KC-135R 硬管加油", "硬管加油机",          false, true,  true,  false, RefuelCapability::BoomTanker},
    {"kc46a",  "KC-46A 软管加油",  "软管加油机",          false, true,  true,  false, RefuelCapability::DrogueTanker},
    {"e7a",    "E-7A 预警机",      "预警指挥 · 硬管受油", false, true,  false, true,  RefuelCapability::BoomReceiver},
    {"b52h",   "B-52H 战略轰炸",   "八发重轰 · 硬管受油", false, true,  false, false, RefuelCapability::BoomReceiver},
};
static constexpr int kAircraftCount = static_cast<int>(sizeof(kAircraftCatalog) / sizeof(kAircraftCatalog[0]));

struct ActionSpec {
    const char* id;
    const char* defaultLabelZh;
};

static constexpr ActionSpec kActions[] = {
    {"carrier_launch", "滑跃/弹射起飞"},
    {"carrier_trap",   "Case I 阻拦着舰"},
    {"deck_inspect",   "甲板停机近景检视"},
    {"air_refuel",     "硬管/软管空中受油实训"},
    {"dogfight_1v1",   "1v1 视距/超视距空战"},
    {"free_flight",    "自由巡航"},
};
static constexpr int kActionCount = static_cast<int>(sizeof(kActions) / sizeof(kActions[0]));

bool isActionCompatible(const TheaterSpec& th, const AircraftSpec& ac, int actionIdx, std::string* reason = nullptr) {
    switch (actionIdx) {
    case 0: // carrier_launch / runway takeoff
        if (th.isCarrier) {
            if (!ac.carrierCapable) {
                if (reason) *reason = "该机型无舰载弹射/滑跃起飞构型";
                return false;
            }
            return true;
        }
        if (th.isAirbase) return true;
        if (reason) *reason = "高空训练区不支持甲板/跑道起飞";
        return false;
    case 1: // carrier_trap / runway landing
        if (th.isCarrier) {
            if (!ac.carrierCapable) {
                if (reason) *reason = "该机型未配备着舰尾钩，无法执行阻拦着舰";
                return false;
            }
            return true;
        }
        if (th.isAirbase) return true;
        if (reason) *reason = "高空训练区无着舰甲板或跑道";
        return false;
    case 2: // deck_inspect
        if (th.isCarrier && ac.heavyAirframe) {
            if (reason) *reason = "大型特种机/重型轰炸机翼展超限，无法停放航母甲板";
            return false;
        }
        if (!th.isCarrier && !th.isAirbase) {
            if (reason) *reason = "高空空域无停机甲板";
            return false;
        }
        return true;
    case 3: // aerial_refuel
        return ac.refuel != RefuelCapability::None;
    case 4: // combat_1v1
        if (ac.isTanker || ac.isAwacs) {
            if (reason) *reason = "加油机 / 预警机为支援特种平台，不参与 1v1 格斗";
            return false;
        }
        return true;
    case 5: // free_cruise
    default:
        return true;
    }
}

const char* dynamicActionLabel(const TheaterSpec& th, const AircraftSpec& ac, int actionIdx) noexcept {
    if (actionIdx == 0) {
        if (th.isCarrier) {
            if (th.isStobar) return "滑跃起飞";
            if (th.isEmals)  return "电磁弹射起飞";
            return "蒸汽弹射起飞";
        }
        if (th.isAirbase) return "跑道起飞";
    } else if (actionIdx == 1) {
        if (th.isAirbase) return "跑道接地着陆";
    } else if (actionIdx == 2) {
        if (th.isAirbase) return "停机坪近景检视";
    } else if (actionIdx == 3) {
        if (ac.refuel == RefuelCapability::BoomReceiver)   return "KC-135R 硬管受油";
        if (ac.refuel == RefuelCapability::DrogueReceiver) return "KC-46A 软管受油";
        if (ac.refuel == RefuelCapability::BoomTanker)     return "硬管加油编队实训";
        if (ac.refuel == RefuelCapability::DrogueTanker)   return "软管加油编队实训";
    }
    return kActions[std::clamp(actionIdx, 0, kActionCount - 1)].defaultLabelZh;
}

const char* featuredWeatherCode(int idx) noexcept {
    switch (idx) {
    case 1: return "clear";
    case 2: return "few";
    case 3: return "scattered";
    case 4: return "rain";
    default: return "";
    }
}

const char* builderWeatherCode(int idx) noexcept {
    switch (idx) {
    case 0: return "clear";
    case 1: return "few";
    case 2: return "scattered";
    case 3: return "rain";
    default: return "few";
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

const char* seaStateDescriptorZh(int sea) noexcept {
    switch (std::clamp(sea, 0, 6)) {
    case 0: return "0级 平静镜面";
    case 1: return "1级 微波轻澜";
    case 2: return "2级 轻浪";
    case 3: return "3级 轻中浪 · 航母标准";
    case 4: return "4级 中浪";
    case 5: return "5级 大浪";
    case 6: return "6级 巨浪";
    default: return "3级 轻中浪";
    }
}

int classifyScenarioBucket(const ScenarioCard& c) {
    // 1 = 中美航母舰载, 2 = 超视距空战, 3 = 空中加油与特种机
    const std::string catLow = toLowerAscii(c.category);
    if (catLow == "carrier") return 1;
    if (catLow == "refuel" || catLow == "special") return 3;
    if (catLow == "combat") return 2;
    if (c.hasCarriers || c.categoryZh.find("舰载") != std::string::npos ||
        c.categoryZh.find("航母") != std::string::npos) {
        return 1;
    }
    const std::string idLow = toLowerAscii(c.id);
    if (idLow.find("tanker") != std::string::npos || idLow.find("refuel") != std::string::npos ||
        idLow.find("rcs") != std::string::npos || c.categoryZh.find("特情") != std::string::npos ||
        c.categoryZh.find("工程") != std::string::npos || c.categoryZh.find("加油") != std::string::npos) {
        return 3;
    }
    return 2;
}

std::string scenarioBannerStyle(const ScenarioCard& c) {
    const std::string idLow = toLowerAscii(c.id);
    if (idLow.find("plan") != std::string::npos || idLow.find("cv16") != std::string::npos) {
        return "plan_carriers";
    }
    if (c.hasCarriers) {
        for (const auto& cn : c.carrierNames) {
            const std::string cl = toLowerAscii(cn);
            if (cl.find("16") != std::string::npos || cl.find("17") != std::string::npos ||
                cl.find("liaoning") != std::string::npos || cl.find("shandong") != std::string::npos) {
                return "plan_carriers";
            }
        }
        return "usn_carriers";
    }
    if (idLow.find("tanker") != std::string::npos || idLow.find("refuel") != std::string::npos) {
        return "aerial_refuel";
    }
    if (idLow.find("rcs") != std::string::npos || idLow.find("proving") != std::string::npos) {
        return "rcs_proving";
    }
    if (idLow.find("dogfight") != std::string::npos || idLow.find("wvr") != std::string::npos) {
        return "wvr_dogfight";
    }
    return "bvr_combat";
}

// =============================================================================
// Custom ImDrawList Vector Primitives & Aerospace Artwork
// =============================================================================

void drawPlayTriangle(ImDrawList* dl, float x, float cy, float w, float h, ImU32 col) {
    dl->AddTriangleFilled(ImVec2(x, cy - h * 0.5f), ImVec2(x + w, cy), ImVec2(x, cy + h * 0.5f), col);
}

void drawAerospaceEmblem(ImDrawList* dl, float cx, float cy, float r, float u) {
    const float lw = std::max(1.2f, 1.4f * u);
    dl->AddCircleFilled(ImVec2(cx, cy), r, colour(14, 34, 58, 225), 24);
    dl->AddCircle(ImVec2(cx, cy), r, palette::accentCyan(185), 24, lw);
    dl->PathClear();
    dl->PathArcTo(ImVec2(cx, cy), r * 0.72f, -2.2f, 0.9f, 18);
    dl->PathStroke(palette::accentGold(190), 0, lw * 0.85f);
    // Delta wing jet emblem pointing up-right
    const ImVec2 nose(cx + r * 0.44f, cy - r * 0.44f);
    const ImVec2 lwTip(cx - r * 0.50f, cy - r * 0.08f);
    const ImVec2 tail(cx - r * 0.14f, cy + r * 0.14f);
    const ImVec2 rwTip(cx + r * 0.08f, cy + r * 0.50f);
    dl->AddTriangleFilled(nose, lwTip, tail, palette::textPrimary(245));
    dl->AddTriangleFilled(nose, tail, rwTip, palette::accentCyan(240));
}

void drawTimeVectorIcon(ImDrawList* dl, float cx, float cy, float r, int kind, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.25f * u);
    if (kind == 0) { // Dawn
        dl->AddLine(ImVec2(cx - r * 0.95f, cy + r * 0.35f), ImVec2(cx + r * 0.95f, cy + r * 0.35f), col, lw);
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy + r * 0.35f), r * 0.48f, kPi, 2.0f * kPi, 12);
        dl->PathFillConvex(col);
        for (int i = 0; i < 3; ++i) {
            const float a = -kPi * (0.25f + 0.25f * static_cast<float>(i));
            dl->AddLine(ImVec2(cx + std::cos(a) * r * 0.68f, cy + r * 0.35f + std::sin(a) * r * 0.68f),
                        ImVec2(cx + std::cos(a) * r * 0.98f, cy + r * 0.35f + std::sin(a) * r * 0.98f), col, lw);
        }
    } else if (kind == 1) { // Midday
        dl->AddCircleFilled(ImVec2(cx, cy), r * 0.42f, col, 14);
        for (int i = 0; i < 8; ++i) {
            const float a = static_cast<float>(i) * (kPi * 0.25f);
            dl->AddLine(ImVec2(cx + std::cos(a) * r * 0.62f, cy + std::sin(a) * r * 0.62f),
                        ImVec2(cx + std::cos(a) * r * 0.94f, cy + std::sin(a) * r * 0.94f), col, lw);
        }
    } else if (kind == 2) { // Sunset
        dl->AddLine(ImVec2(cx - r * 0.95f, cy + r * 0.20f), ImVec2(cx + r * 0.95f, cy + r * 0.20f), col, lw);
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy + r * 0.20f), r * 0.50f, kPi, 2.0f * kPi, 12);
        dl->PathFillConvex(col);
        dl->AddLine(ImVec2(cx - r * 0.55f, cy + r * 0.52f), ImVec2(cx + r * 0.55f, cy + r * 0.52f), col, lw * 0.9f);
        dl->AddLine(ImVec2(cx - r * 0.32f, cy + r * 0.80f), ImVec2(cx + r * 0.32f, cy + r * 0.80f), col, lw * 0.8f);
    } else { // Night
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy), r * 0.72f, 0.55f, 5.15f, 16);
        dl->PathStroke(col, 0, lw * 1.15f);
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx + r * 0.30f, cy - r * 0.22f), r * 0.58f, 1.30f, 4.40f, 12);
        dl->PathStroke(col, 0, lw);
        // Tiny star
        const float sx = cx + r * 0.56f, sy = cy - r * 0.50f, sr = r * 0.24f;
        dl->AddLine(ImVec2(sx - sr, sy), ImVec2(sx + sr, sy), col, lw * 0.8f);
        dl->AddLine(ImVec2(sx, sy - sr), ImVec2(sx, sy + sr), col, lw * 0.8f);
    }
}

void drawMiniFighterSilhouette(ImDrawList* dl, float cx, float cy, float r, float headingDeg,
                               ImU32 fillCol, ImU32 rimCol = 0u) {
    const float rad = (headingDeg - 90.0f) * kDeg2Rad;
    const float ca = std::cos(rad), sa = std::sin(rad);
    auto pt = [&](float fx, float fy) {
        return ImVec2(cx + (fx * ca - fy * sa) * r, cy + (fx * sa + fy * ca) * r);
    };
    // Slept fighter dart
    const ImVec2 p0 = pt(1.05f, 0.0f);
    const ImVec2 p1 = pt(-0.35f, -0.88f);
    const ImVec2 p2 = pt(-0.18f, 0.0f);
    const ImVec2 p3 = pt(-0.35f, 0.88f);
    dl->AddTriangleFilled(p0, p1, p2, fillCol);
    dl->AddTriangleFilled(p0, p2, p3, fillCol);
    // Tail stabilizers
    dl->AddTriangleFilled(pt(-0.32f, 0.0f), pt(-0.88f, -0.46f), pt(-0.75f, 0.0f), fillCol);
    dl->AddTriangleFilled(pt(-0.32f, 0.0f), pt(-0.75f, 0.0f), pt(-0.88f, 0.46f), fillCol);
    if (rimCol != 0u) {
        const ImVec2 outline[4] = {p0, p1, p2, p3};
        dl->AddPolyline(outline, 4, rimCol, ImDrawFlags_Closed, 1.0f);
    }
}

void drawAircraftCategoryIcon(ImDrawList* dl, float cx, float cy, float r, const AircraftSpec& ac,
                              ImU32 fg, ImU32 accent, float u) {
    const float lw = std::max(1.1f, 1.25f * u);
    if (ac.isTanker) {
        // Swept wide-wing tanker + aft refueling boom
        const ImVec2 body[4] = {
            ImVec2(cx - r * 0.85f, cy - r * 0.14f), ImVec2(cx + r * 0.85f, cy - r * 0.10f),
            ImVec2(cx + r * 0.85f, cy + r * 0.10f), ImVec2(cx - r * 0.85f, cy + r * 0.14f)
        };
        dl->AddConvexPolyFilled(body, 4, fg);
        dl->AddTriangleFilled(ImVec2(cx + r * 0.25f, cy), ImVec2(cx - r * 0.35f, cy - r * 0.90f),
                              ImVec2(cx - r * 0.55f, cy - r * 0.85f), fg);
        dl->AddTriangleFilled(ImVec2(cx + r * 0.25f, cy), ImVec2(cx - r * 0.55f, cy + r * 0.85f),
                              ImVec2(cx - r * 0.35f, cy + r * 0.90f), fg);
        dl->AddLine(ImVec2(cx - r * 0.72f, cy), ImVec2(cx - r * 1.15f, cy + r * 0.38f), accent, lw * 1.2f);
    } else if (ac.isAwacs) {
        // Jet + rotodome / balance-beam radar
        dl->AddLine(ImVec2(cx - r * 0.85f, cy), ImVec2(cx + r * 0.88f, cy), fg, lw * 1.8f);
        dl->AddLine(ImVec2(cx + r * 0.18f, cy), ImVec2(cx - r * 0.42f, cy - r * 0.82f), fg, lw * 1.6f);
        dl->AddLine(ImVec2(cx + r * 0.18f, cy), ImVec2(cx - r * 0.42f, cy + r * 0.82f), fg, lw * 1.6f);
        dl->AddCircleFilled(ImVec2(cx - r * 0.12f, cy), r * 0.34f, accent, 14);
        dl->AddCircle(ImVec2(cx - r * 0.12f, cy), r * 0.58f, accent, 16, lw * 0.75f);
    } else if (ac.heavyAirframe) {
        // Swept long-wing B-52H strategic bomber
        dl->AddLine(ImVec2(cx - r * 0.92f, cy), ImVec2(cx + r * 0.92f, cy), fg, lw * 1.8f);
        dl->AddLine(ImVec2(cx + r * 0.36f, cy), ImVec2(cx - r * 0.36f, cy - r * 0.95f), fg, lw * 1.8f);
        dl->AddLine(ImVec2(cx + r * 0.36f, cy), ImVec2(cx - r * 0.36f, cy + r * 0.95f), fg, lw * 1.8f);
        dl->AddLine(ImVec2(cx - r * 0.68f, cy), ImVec2(cx - r * 0.92f, cy - r * 0.42f), accent, lw * 1.2f);
        dl->AddLine(ImVec2(cx - r * 0.68f, cy), ImVec2(cx - r * 0.92f, cy + r * 0.42f), accent, lw * 1.2f);
    } else {
        drawMiniFighterSilhouette(dl, cx, cy, r * 0.92f, 90.0f, fg);
        if (ac.carrierCapable) {
            // Tiny subtle tailhook tick in gold
            dl->AddLine(ImVec2(cx - r * 0.68f, cy), ImVec2(cx - r * 1.02f, cy + r * 0.24f), accent, lw);
        }
    }
}

void drawScenarioBannerArt(ImDrawList* dl, ImVec2 lo, ImVec2 hi, const std::string& style, float u) {
    const float w = hi.x - lo.x;
    const float h = hi.y - lo.y;
    const float lw = std::max(1.0f, 1.25f * u);
    dl->PushClipRect(lo, hi, true);

    if (style == "plan_carriers") {
        // Deep South China Sea maritime dusk gradient + PLAN ski-jump carrier + climbing fighter
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(14, 34, 62, 255), colour(22, 54, 88, 255),
                                    colour(8, 18, 34, 255), colour(12, 28, 52, 255));
        const float seaY = lo.y + h * 0.72f;
        dl->AddRectFilledMultiColor(ImVec2(lo.x, seaY), hi,
                                    colour(10, 32, 58, 240), colour(14, 42, 72, 240),
                                    colour(7, 16, 30, 255), colour(9, 22, 38, 255));
        // Horizon glow & subtle sea shimmer lines
        dl->AddLine(ImVec2(lo.x, seaY), ImVec2(hi.x, seaY), colour(86, 178, 232, 95), lw);
        for (int i = 0; i < 4; ++i) {
            const float wy = seaY + (0.07f + 0.06f * static_cast<float>(i)) * h;
            dl->AddLine(ImVec2(lo.x + w * (0.08f + 0.14f * static_cast<float>(i)), wy),
                        ImVec2(lo.x + w * (0.36f + 0.14f * static_cast<float>(i)), wy),
                        colour(96, 194, 248, 45), 1.0f);
        }
        // Carrier hull side profile with upturned 14-deg ski-jump ramp on the right
        const float xStern = lo.x + w * 0.12f;
        const float xRamp0 = lo.x + w * 0.56f;
        const float xBow   = lo.x + w * 0.76f;
        const float deckY  = seaY - h * 0.16f;
        const float rampY  = deckY - h * 0.12f;
        const ImVec2 hull[6] = {
            ImVec2(xStern + w * 0.03f, seaY + 2.0f),
            ImVec2(xStern, deckY),
            ImVec2(xRamp0, deckY),
            ImVec2(xBow, rampY),
            ImVec2(xBow - w * 0.04f, seaY + 2.0f),
            ImVec2(xStern + w * 0.03f, seaY + 2.0f),
        };
        dl->AddConvexPolyFilled(hull, 5, colour(34, 52, 76, 245));
        dl->AddPolyline(hull, 5, colour(118, 176, 222, 165), ImDrawFlags_Closed, lw);
        // Island superstructure + Type 346A radar mast
        const float ix0 = lo.x + w * 0.34f;
        const float ix1 = lo.x + w * 0.44f;
        dl->AddRectFilled(ImVec2(ix0, deckY - h * 0.24f), ImVec2(ix1, deckY), colour(46, 68, 96, 250), 1.5f);
        dl->AddLine(ImVec2(ix0 + (ix1 - ix0) * 0.55f, deckY - h * 0.24f),
                    ImVec2(ix0 + (ix1 - ix0) * 0.55f, deckY - h * 0.40f), colour(138, 198, 242, 210), lw);
        // Climbing ski-jump launch arc + jet silhouette
        const ImVec2 p0(xRamp0, deckY - 1.5f * u);
        const ImVec2 p1(xBow, rampY - 2.0f * u);
        const ImVec2 p2(lo.x + w * 0.87f, lo.y + h * 0.22f);
        dl->AddLine(p0, p1, palette::accentGold(215), lw * 1.15f);
        dl->AddBezierQuadratic(p1, ImVec2(xBow + w * 0.06f, rampY - h * 0.15f), p2,
                               palette::accentGold(165), lw * 1.1f, 12);
        drawMiniFighterSilhouette(dl, p2.x, p2.y, 7.2f * u, 60.0f, palette::textPrimary(250), palette::accentGold(220));
        // Subtle hull numbers badge
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 10.0f * u, lo.y + 8.0f * u),
                     palette::accentGold(215), "CV-16 · CV-17 · CV-18");
    } else if (style == "usn_carriers") {
        // Pacific steel-blue sky + flat-deck EMALS/CATOBAR Ford carrier + 3.5 deg glideslope
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(12, 32, 66, 255), colour(20, 50, 92, 255),
                                    colour(8, 18, 36, 255), colour(12, 26, 48, 255));
        const float seaY = lo.y + h * 0.72f;
        dl->AddRectFilled(ImVec2(lo.x, seaY), hi, colour(9, 26, 48, 245));
        dl->AddLine(ImVec2(lo.x, seaY), ImVec2(hi.x, seaY), palette::accentCyan(110), lw);
        // Flat deck carrier profile
        const float x0 = lo.x + w * 0.22f, x1 = lo.x + w * 0.86f;
        const float deckY = seaY - h * 0.17f;
        const ImVec2 hull[4] = {
            ImVec2(x0 + w * 0.03f, seaY + 2.0f), ImVec2(x0, deckY),
            ImVec2(x1, deckY), ImVec2(x1 - w * 0.04f, seaY + 2.0f)
        };
        dl->AddConvexPolyFilled(hull, 4, colour(34, 54, 80, 245));
        dl->AddPolyline(hull, 4, colour(112, 186, 242, 165), ImDrawFlags_Closed, lw);
        // Compact far-aft stealth island
        dl->AddRectFilled(ImVec2(lo.x + w * 0.34f, deckY - h * 0.25f),
                          ImVec2(lo.x + w * 0.42f, deckY), colour(48, 72, 102, 250), 1.5f);
        // Luminous cyan EMALS bow catapult rail
        dl->AddLine(ImVec2(lo.x + w * 0.54f, deckY - 1.5f), ImVec2(x1 - 4.0f, deckY - 1.5f),
                    palette::accentCyan(230), lw * 1.4f);
        // Approaching jet along 3.5 deg glideslope
        const ImVec2 approachP0(lo.x + w * 0.09f, lo.y + h * 0.26f);
        const ImVec2 touchP(x0 + w * 0.06f, deckY - 2.0f);
        for (int s = 0; s < 5; ++s) {
            const float t0 = static_cast<float>(s) / 5.0f;
            const float t1 = t0 + 0.12f;
            dl->AddLine(ImVec2(approachP0.x + (touchP.x - approachP0.x) * t0, approachP0.y + (touchP.y - approachP0.y) * t0),
                        ImVec2(approachP0.x + (touchP.x - approachP0.x) * t1, approachP0.y + (touchP.y - approachP0.y) * t1),
                        palette::accentCyan(185), lw);
        }
        drawMiniFighterSilhouette(dl, approachP0.x + w * 0.05f, approachP0.y + h * 0.07f, 6.8f * u, 106.0f,
                                  palette::forceBlue(255), palette::textPrimary(220));
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 10.0f * u, lo.y + 8.0f * u),
                     palette::accentCyan(215), "CVN-78 · CASE I");
    } else if (style == "aerial_refuel") {
        // High-altitude clear-sky refueling rendezvous: Tanker + Boom + Drogue + Receiver
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(12, 38, 72, 255), colour(18, 56, 98, 255),
                                    colour(10, 22, 42, 255), colour(12, 30, 56, 255));
        // Subtle altitude flight-level grid
        for (int i = 1; i <= 2; ++i) {
            const float gy = lo.y + h * (0.32f * static_cast<float>(i));
            dl->AddLine(ImVec2(lo.x, gy), ImVec2(hi.x, gy), colour(96, 174, 232, 30), 1.0f);
        }
        // Tanker silhouette at upper-right
        const ImVec2 tk(lo.x + w * 0.64f, lo.y + h * 0.36f);
        dl->AddLine(ImVec2(tk.x - 18.0f * u, tk.y), ImVec2(tk.x + 22.0f * u, tk.y), colour(224, 238, 252, 240), 2.8f * u);
        dl->AddTriangleFilled(ImVec2(tk.x + 8.0f * u, tk.y), ImVec2(tk.x - 10.0f * u, tk.y - 16.0f * u),
                              ImVec2(tk.x - 15.0f * u, tk.y - 14.0f * u), colour(198, 222, 246, 235));
        dl->AddTriangleFilled(ImVec2(tk.x + 8.0f * u, tk.y), ImVec2(tk.x - 15.0f * u, tk.y + 14.0f * u),
                              ImVec2(tk.x - 10.0f * u, tk.y + 16.0f * u), colour(198, 222, 246, 235));
        // Extended boom + glowing contact ring
        const ImVec2 boomEnd(tk.x - 36.0f * u, tk.y + 14.0f * u);
        dl->AddLine(ImVec2(tk.x - 14.0f * u, tk.y + 1.0f * u), boomEnd, palette::accentGold(245), lw * 1.4f);
        // Trailing hose & drogue basket curve
        const ImVec2 hoseEnd(tk.x - 44.0f * u, tk.y + 26.0f * u);
        dl->AddBezierQuadratic(ImVec2(tk.x - 6.0f * u, tk.y + 10.0f * u),
                               ImVec2(tk.x - 24.0f * u, tk.y + 28.0f * u),
                               hoseEnd, palette::accentEmerald(225), lw, 10);
        dl->AddTriangle(ImVec2(hoseEnd.x + 4.0f * u, hoseEnd.y),
                        ImVec2(hoseEnd.x - 4.0f * u, hoseEnd.y - 4.0f * u),
                        ImVec2(hoseEnd.x - 4.0f * u, hoseEnd.y + 4.0f * u), palette::accentGold(245), lw);
        // Closing receiver fighter
        drawMiniFighterSilhouette(dl, boomEnd.x - 12.0f * u, boomEnd.y + 4.0f * u, 7.0f * u, 88.0f,
                                  palette::forceBlue(255), palette::textPrimary(220));
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 10.0f * u, lo.y + 8.0f * u),
                     palette::accentEmerald(225), "BOOM · PROBE-DROGUE");
    } else if (style == "rcs_proving") {
        // Aerospace precision laboratory grid + polar RCS butterfly lobe comparison
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(10, 22, 38, 255), colour(14, 30, 52, 255),
                                    colour(7, 14, 26, 255), colour(10, 20, 34, 255));
        const ImVec2 c(lo.x + w * 0.62f, lo.y + h * 0.52f);
        const float maxR = std::min(w * 0.34f, h * 0.44f);
        dl->AddCircle(c, maxR * 0.5f, colour(56, 118, 168, 60), 24, 1.0f);
        dl->AddCircle(c, maxR, colour(56, 118, 168, 85), 32, 1.0f);
        // Loaded RCS lobe (amber) vs Stealth clean lobe (electric cyan)
        auto drawLobe = [&](float scale, ImU32 col) {
            ImVec2 pts[36];
            for (int i = 0; i < 36; ++i) {
                const float a = static_cast<float>(i) * (2.0f * kPi / 36.0f);
                const float r = maxR * scale * (0.38f + 0.46f * std::pow(std::abs(std::sin(a)), 2.0f) +
                                                0.16f * std::abs(std::cos(2.0f * a)));
                pts[i] = ImVec2(c.x + std::cos(a) * r, c.y + std::sin(a) * r);
            }
            dl->AddPolyline(pts, 36, col, ImDrawFlags_Closed, lw * 1.1f);
        };
        drawLobe(0.95f, palette::accentGold(205));
        drawLobe(0.55f, palette::accentCyan(235));
        drawMiniFighterSilhouette(dl, c.x, c.y, 7.2f * u, 90.0f, palette::textPrimary(240));
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 10.0f * u, lo.y + 8.0f * u),
                     palette::accentCyan(215), "RCS 10GHz · X-RAY");
    } else if (style == "wvr_dogfight") {
        // High-G intertwining 3-D Tacview ribbons
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(12, 24, 48, 255), colour(26, 20, 44, 255),
                                    colour(8, 14, 28, 255), colour(16, 12, 28, 255));
        dl->AddBezierCubic(ImVec2(lo.x + w * 0.08f, lo.y + h * 0.78f),
                           ImVec2(lo.x + w * 0.36f, lo.y + h * 0.14f),
                           ImVec2(lo.x + w * 0.56f, lo.y + h * 0.86f),
                           ImVec2(lo.x + w * 0.80f, lo.y + h * 0.28f),
                           palette::forceBlue(220), 2.4f * u, 20);
        dl->AddBezierCubic(ImVec2(lo.x + w * 0.92f, lo.y + h * 0.76f),
                           ImVec2(lo.x + w * 0.62f, lo.y + h * 0.16f),
                           ImVec2(lo.x + w * 0.44f, lo.y + h * 0.82f),
                           ImVec2(lo.x + w * 0.22f, lo.y + h * 0.26f),
                           palette::forceRed(220), 2.4f * u, 20);
        drawMiniFighterSilhouette(dl, lo.x + w * 0.80f, lo.y + h * 0.28f, 6.8f * u, 52.0f, palette::forceBlue(255));
        drawMiniFighterSilhouette(dl, lo.x + w * 0.22f, lo.y + h * 0.26f, 6.8f * u, 308.0f, palette::forceRed(255));
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 10.0f * u, lo.y + 8.0f * u),
                     palette::accentCyan(215), "WVR ACM · 9G RIBBON");
    } else if (style == "runway_collision") {
        // KSFO runway perspective + tire smoke + mid-air impact reticle
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(18, 26, 40, 255), colour(32, 34, 48, 255),
                                    colour(10, 14, 24, 255), colour(16, 18, 28, 255));
        const float rwyY = lo.y + h * 0.76f;
        const ImVec2 rwy[4] = {
            ImVec2(lo.x + w * 0.08f, hi.y), ImVec2(lo.x + w * 0.34f, rwyY),
            ImVec2(lo.x + w * 0.66f, rwyY), ImVec2(lo.x + w * 0.92f, hi.y)
        };
        dl->AddConvexPolyFilled(rwy, 4, colour(42, 50, 64, 220));
        dl->AddLine(ImVec2(lo.x + w * 0.50f, rwyY + 2.0f), ImVec2(lo.x + w * 0.50f, hi.y), colour(220, 228, 238, 120), lw);
        // Tire smoke puffs
        dl->AddCircleFilled(ImVec2(lo.x + w * 0.44f, rwyY), 6.0f * u, colour(220, 232, 245, 90), 12);
        dl->AddCircleFilled(ImVec2(lo.x + w * 0.39f, rwyY - 2.0f * u), 8.0f * u, colour(220, 232, 245, 55), 12);
        // Converging mid-air burst
        const ImVec2 imp(lo.x + w * 0.68f, lo.y + h * 0.34f);
        dl->AddLine(ImVec2(lo.x + w * 0.38f, lo.y + h * 0.44f), imp, palette::forceBlue(200), lw * 1.2f);
        dl->AddLine(ImVec2(lo.x + w * 0.92f, lo.y + h * 0.24f), imp, palette::forceRed(200), lw * 1.2f);
        dl->AddCircleFilled(imp, 5.5f * u, colour(255, 168, 56, 210), 14);
        dl->AddCircle(imp, 10.5f * u, colour(255, 112, 72, 165), 16, lw);
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 10.0f * u, lo.y + 8.0f * u),
                     palette::accentGold(220), "KSFO 28R · COLLISION");
    } else {
        // BVR / AWACS / EW Networked Combat
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(10, 24, 46, 255), colour(22, 20, 40, 255),
                                    colour(7, 14, 28, 255), colour(14, 12, 26, 255));
        // AWACS radar wedge from left
        const ImVec2 aw(lo.x + w * 0.16f, lo.y + h * 0.54f);
        dl->AddTriangleFilled(aw, ImVec2(lo.x + w * 0.62f, lo.y + h * 0.12f),
                              ImVec2(lo.x + w * 0.62f, lo.y + h * 0.92f), colour(56, 189, 248, 28));
        dl->AddCircleFilled(aw, 4.2f * u, palette::accentCyan(230), 12);
        dl->AddCircle(aw, 8.0f * u, palette::accentCyan(145), 16, 1.0f);
        // Blue & Red fighters + curved Fox-3 missile arc
        const ImVec2 bf(lo.x + w * 0.34f, lo.y + h * 0.42f);
        const ImVec2 rf(lo.x + w * 0.80f, lo.y + h * 0.46f);
        dl->AddBezierQuadratic(bf, ImVec2(lo.x + w * 0.58f, lo.y + h * 0.14f), rf,
                               palette::accentGold(195), lw * 1.15f, 14);
        drawMiniFighterSilhouette(dl, bf.x, bf.y, 7.0f * u, 90.0f, palette::forceBlue(255));
        drawMiniFighterSilhouette(dl, rf.x, rf.y, 7.0f * u, 270.0f, palette::forceRed(255));
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 10.0f * u, lo.y + 8.0f * u),
                     palette::accentCyan(215), "BVR · AWACS · LINK 16");
    }

    // Subtle bottom fade into card surface
    dl->AddRectFilledMultiColor(ImVec2(lo.x, hi.y - h * 0.30f), hi,
                                colour(17, 27, 46, 0), colour(17, 27, 46, 0),
                                colour(17, 27, 46, 225), colour(17, 27, 46, 225));
    dl->PopClipRect();
}

void drawTheaterPlanform(ImDrawList* dl, ImVec2 lo, ImVec2 hi, const TheaterSpec& th, bool selected, float u) {
    const float w = hi.x - lo.x;
    const float h = hi.y - lo.y;
    const float cx = (lo.x + hi.x) * 0.5f;
    const float cy = (lo.y + hi.y) * 0.5f;
    const float lw = std::max(1.0f, 1.2f * u);
    dl->PushClipRect(lo, hi, true);

    if (th.isCarrier) {
        // Deep ocean water tile
        dl->AddRectFilledMultiColor(lo, hi,
                                    colour(10, 30, 54, 240), colour(14, 40, 68, 240),
                                    colour(8, 22, 42, 240), colour(10, 28, 50, 240));
        // Subtle Kelvin wake trailing to left (ship points right)
        dl->AddLine(ImVec2(lo.x + w * 0.16f, cy - h * 0.16f), ImVec2(lo.x + 2.0f, cy - h * 0.38f), colour(140, 206, 245, 55), lw);
        dl->AddLine(ImVec2(lo.x + w * 0.16f, cy + h * 0.16f), ImVec2(lo.x + 2.0f, cy + h * 0.38f), colour(140, 206, 245, 55), lw);

        // Top-down angled flight deck planform (stern left -> bow right)
        const float xL = lo.x + w * 0.12f;
        const float xR = lo.x + w * 0.88f;
        const float halfBeam = h * 0.31f;
        const float bowHalf = th.isStobar ? (h * 0.15f) : (h * 0.21f);
        const ImVec2 deck[7] = {
            ImVec2(xL, cy - halfBeam * 0.72f),
            ImVec2(lo.x + w * 0.44f, cy - halfBeam * 1.12f), // angled landing sponson port
            ImVec2(lo.x + w * 0.68f, cy - bowHalf),
            ImVec2(xR, cy - bowHalf * (th.isStobar ? 0.78f : 0.94f)),
            ImVec2(xR, cy + bowHalf * (th.isStobar ? 0.78f : 0.94f)),
            ImVec2(lo.x + w * 0.56f, cy + halfBeam * 0.90f),
            ImVec2(xL, cy + halfBeam * 0.72f),
        };
        const ImU32 deckFill = selected ? colour(42, 64, 94, 255) : colour(32, 48, 70, 245);
        const ImU32 deckRim  = selected ? palette::accentCyan(235) : colour(104, 146, 188, 175);
        dl->AddConvexPolyFilled(deck, 7, deckFill);
        dl->AddPolyline(deck, 7, deckRim, ImDrawFlags_Closed, lw);

        // Angled landing deck centerline
        dl->AddLine(ImVec2(xL + w * 0.04f, cy + halfBeam * 0.14f),
                    ImVec2(lo.x + w * 0.62f, cy - halfBeam * 0.72f),
                    colour(238, 244, 252, 130), lw * 0.85f);

        // Arresting wires
        for (int wi = 0; wi < th.wireCount; ++wi) {
            const float wx = xL + w * (0.10f + 0.036f * static_cast<float>(wi));
            dl->AddLine(ImVec2(wx, cy - halfBeam * 0.35f), ImVec2(wx, cy + halfBeam * 0.35f),
                        palette::accentGold(165), 1.0f);
        }

        // Bow launch markings: Ski-jump tramlines vs EMALS/Steam catapult tracks
        if (th.isStobar) {
            // Upturned curved bow shading + twin ski-jump tramlines
            dl->AddRectFilledMultiColor(ImVec2(lo.x + w * 0.70f, cy - bowHalf * 0.78f),
                                        ImVec2(xR - 1.0f, cy + bowHalf * 0.78f),
                                        colour(245, 185, 66, 10), colour(245, 185, 66, 85),
                                        colour(245, 185, 66, 85), colour(245, 185, 66, 10));
            dl->AddLine(ImVec2(lo.x + w * 0.56f, cy - bowHalf * 0.35f), ImVec2(xR - 2.0f, cy - bowHalf * 0.28f),
                        palette::accentGold(235), lw);
            dl->AddLine(ImVec2(lo.x + w * 0.52f, cy + bowHalf * 0.22f), ImVec2(xR - 2.0f, cy + bowHalf * 0.22f),
                        palette::accentGold(235), lw);
        } else {
            const ImU32 catCol = th.isEmals ? palette::accentCyan(235) : colour(232, 212, 152, 225);
            // 2 Bow catapults
            dl->AddLine(ImVec2(lo.x + w * 0.58f, cy - bowHalf * 0.32f), ImVec2(xR - 3.0f, cy - bowHalf * 0.25f), catCol, lw);
            dl->AddLine(ImVec2(lo.x + w * 0.58f, cy + bowHalf * 0.28f), ImVec2(xR - 3.0f, cy + bowHalf * 0.25f), catCol, lw);
            // 1 or 2 waist catapults
            dl->AddLine(ImVec2(lo.x + w * 0.36f, cy - halfBeam * 0.54f), ImVec2(lo.x + w * 0.60f, cy - halfBeam * 0.66f), catCol, lw);
            if (th.catapultCount >= 4) {
                dl->AddLine(ImVec2(lo.x + w * 0.38f, cy - halfBeam * 0.28f), ImVec2(lo.x + w * 0.62f, cy - halfBeam * 0.40f), catCol, lw);
            }
        }

        // Starboard Island placement (aft on CV-18/CVN-78, mid-aft on Nimitz/Liaoning)
        const float islandX = th.isEmals ? (lo.x + w * 0.36f) : (lo.x + w * 0.46f);
        const float islandW = (std::strcmp(th.id, "CV-16") == 0) ? (w * 0.14f) : (w * 0.09f);
        dl->AddRectFilled(ImVec2(islandX, cy + halfBeam * 0.44f),
                          ImVec2(islandX + islandW, cy + halfBeam * 0.86f),
                          colour(210, 228, 246, 225), 1.5f);

        // Bold crisp hull stencil number on bow
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + w * 0.05f, lo.y + 3.0f * u),
                     selected ? palette::accentCyan(250) : palette::accentGold(220), th.hullTag);
    } else if (th.isAirbase) {
        // KSFO dual crossing runways
        dl->AddRectFilled(lo, hi, colour(14, 24, 38, 240));
        const ImU32 conc = selected ? colour(74, 96, 126, 240) : colour(52, 68, 92, 235);
        dl->AddLine(ImVec2(lo.x + w * 0.10f, cy + h * 0.24f), ImVec2(lo.x + w * 0.90f, cy - h * 0.18f), conc, 7.5f * u);
        dl->AddLine(ImVec2(lo.x + w * 0.14f, cy + h * 0.36f), ImVec2(lo.x + w * 0.92f, cy - h * 0.06f), conc, 5.5f * u);
        dl->AddLine(ImVec2(lo.x + w * 0.36f, lo.y + h * 0.12f), ImVec2(lo.x + w * 0.64f, lo.y + h * 0.88f), conc, 5.5f * u);
        dl->AddLine(ImVec2(lo.x + w * 0.14f, cy + h * 0.22f), ImVec2(lo.x + w * 0.86f, cy - h * 0.16f),
                    selected ? palette::accentCyan(220) : colour(230, 238, 248, 160), 1.0f);
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + w * 0.05f, lo.y + 3.0f * u),
                     palette::accentCyan(220), "28R");
    } else {
        // High-altitude BVR airspace
        dl->AddRectFilled(lo, hi, colour(10, 20, 38, 240));
        dl->AddCircle(ImVec2(cx, cy), h * 0.38f, colour(56, 189, 248, 70), 20, 1.0f);
        dl->AddLine(ImVec2(lo.x + w * 0.16f, cy), ImVec2(lo.x + w * 0.84f, cy), colour(56, 189, 248, 55), 1.0f);
        drawMiniFighterSilhouette(dl, lo.x + w * 0.30f, cy, 5.2f * u, 90.0f, palette::forceBlue(245));
        drawMiniFighterSilhouette(dl, lo.x + w * 0.70f, cy, 5.2f * u, 270.0f, palette::forceRed(245));
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + w * 0.05f, lo.y + 3.0f * u),
                     palette::accentCyan(220), "FL330");
    }
    dl->PopClipRect();
}

void drawTacticalMapPreview(ImDrawList* dl, ImVec2 lo, ImVec2 hi, const ScenarioCard& card, float u) {
    const float w = std::max(60.0f, hi.x - lo.x);
    const float h = std::max(60.0f, hi.y - lo.y);
    const float rad = 8.0f * u;
    const float lw = std::max(1.0f, 1.15f * u);

    dl->AddRectFilled(lo, hi, palette::surfaceInset(250), rad);
    dl->AddRect(lo, hi, palette::hairline(255), rad, 0, 1.0f);
    dl->PushClipRect(ImVec2(lo.x + 1.0f, lo.y + 1.0f), ImVec2(hi.x - 1.0f, hi.y - 1.0f), true);

    // Compute geo bounding box from real mapEntities (aspect-corrected by cos(centerLat))
    double minLat = card.centerLatDeg, maxLat = card.centerLatDeg;
    double minLon = card.centerLonDeg, maxLon = card.centerLonDeg;
    bool hasPts = false;
    for (const auto& e : card.mapEntities) {
        if (!std::isfinite(e.latDeg) || !std::isfinite(e.lonDeg)) continue;
        if (!hasPts) {
            minLat = maxLat = e.latDeg;
            minLon = maxLon = e.lonDeg;
            hasPts = true;
        } else {
            minLat = std::min(minLat, e.latDeg);
            maxLat = std::max(maxLat, e.latDeg);
            minLon = std::min(minLon, e.lonDeg);
            maxLon = std::max(maxLon, e.lonDeg);
        }
    }
    const double midLat = 0.5 * (minLat + maxLat);
    const double midLon = 0.5 * (minLon + maxLon);
    const double cosLat = std::max(0.2, std::cos(midLat * static_cast<double>(kDeg2Rad)));
    double spanKmY = std::max(2.2, (maxLat - minLat) * 111.132 * 1.48);
    double spanKmX = std::max(2.2, (maxLon - minLon) * 111.320 * cosLat * 1.48);

    // Preserve uniform 1:1 km/px aspect ratio inside map viewport
    const double pad = static_cast<double>(18.0f * u);
    const double innerW = std::max(40.0, static_cast<double>(w) - pad * 2.0);
    const double innerH = std::max(40.0, static_cast<double>(h) - pad * 2.0);
    const double pxPerKm = std::min(innerW / spanKmX, innerH / spanKmY);
    const float cx = (lo.x + hi.x) * 0.5f;
    const float cy = (lo.y + hi.y) * 0.5f;

    auto toScreen = [&](double latDeg, double lonDeg) -> ImVec2 {
        const double dxKm = (lonDeg - midLon) * 111.320 * cosLat;
        const double dyKm = (latDeg - midLat) * 111.132;
        return ImVec2(cx + static_cast<float>(dxKm * pxPerKm),
                      cy - static_cast<float>(dyKm * pxPerKm));
    };

    // Subtle lat/lon tactical chart grid
    const ImU32 gridCol = colour(36, 58, 88, 72);
    for (int i = 1; i <= 4; ++i) {
        const float gx = lo.x + w * (static_cast<float>(i) / 5.0f);
        dl->AddLine(ImVec2(gx, lo.y), ImVec2(gx, hi.y), gridCol, 1.0f);
    }
    for (int i = 1; i <= 3; ++i) {
        const float gy = lo.y + h * (static_cast<float>(i) / 4.0f);
        dl->AddLine(ImVec2(lo.x, gy), ImVec2(hi.x, gy), gridCol, 1.0f);
    }
    // Concentric range ring centered on theatre
    const float ringR = std::min(w, h) * 0.34f;
    dl->AddCircle(ImVec2(cx, cy), ringR, colour(56, 189, 248, 38), 48, 1.0f);
    dl->AddCircle(ImVec2(cx, cy), ringR * 0.5f, colour(56, 189, 248, 24), 36, 1.0f);

    // Subtle Link-16 network chords between same-side aircraft
    if (card.hasDatalinks && card.mapEntities.size() >= 2u) {
        for (std::size_t i = 0; i < card.mapEntities.size(); ++i) {
            const auto& a = card.mapEntities[i];
            if (a.isCarrier) continue;
            for (std::size_t j = i + 1; j < card.mapEntities.size(); ++j) {
                const auto& b = card.mapEntities[j];
                if (b.isCarrier || a.side != b.side) continue;
                const ImU32 lkCol = (a.side == "red") ? colour(255, 94, 98, 42) : colour(56, 189, 248, 46);
                dl->AddLine(toScreen(a.latDeg, a.lonDeg), toScreen(b.latDeg, b.lonDeg), lkCol, 1.0f);
            }
        }
    }

    // Orbit rings for tankers & AWACS
    for (const auto& e : card.mapEntities) {
        if (e.orbitRadiusM > 500.0) {
            const ImVec2 p = toScreen(e.latDeg, e.lonDeg);
            const float orbR = std::clamp(static_cast<float>((e.orbitRadiusM / 1000.0) * pxPerKm), 12.0f * u, h * 0.36f);
            const ImU32 orbCol = (e.role == "tanker") ? colour(52, 211, 153, 95) : colour(56, 189, 248, 85);
            dl->AddCircle(p, orbR, orbCol, 36, lw);
        }
    }

    // Plot Carriers first, then Aircraft
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const ScenarioMapEntity* hoveredEnt = nullptr;
    float bestHoverDist = 14.0f * u;

    for (const auto& e : card.mapEntities) {
        if (!e.isCarrier) continue;
        const ImVec2 p = toScreen(e.latDeg, e.lonDeg);
        const float hdgRad = static_cast<float>(e.headingDeg) * kDeg2Rad;
        const float fx = std::sin(hdgRad), fy = -std::cos(hdgRad);
        const float rx = -fy, ry = fx;
        const float len = 11.0f * u;
        const float wid = 3.4f * u;
        const ImVec2 ship[4] = {
            ImVec2(p.x + fx * len - rx * wid * 0.65f, p.y + fy * len - ry * wid * 0.65f),
            ImVec2(p.x + fx * len + rx * wid * 0.65f, p.y + fy * len + ry * wid * 0.65f),
            ImVec2(p.x - fx * len + rx * wid,         p.y - fy * len + ry * wid),
            ImVec2(p.x - fx * len - rx * wid,         p.y - fy * len - ry * wid),
        };
        const ImU32 shipCol = (e.side == "red") ? palette::accentGold(235) : palette::accentCyan(235);
        // Heading vector + wake
        dl->AddLine(p, ImVec2(p.x + fx * (len + 12.0f * u), p.y + fy * (len + 12.0f * u)), shipCol, lw);
        dl->AddLine(ImVec2(p.x - fx * len, p.y - fy * len),
                    ImVec2(p.x - fx * (len + 14.0f * u) + rx * 4.0f * u, p.y - fy * (len + 14.0f * u) + ry * 4.0f * u),
                    colour(150, 210, 245, 75), 1.0f);
        dl->AddLine(ImVec2(p.x - fx * len, p.y - fy * len),
                    ImVec2(p.x - fx * (len + 14.0f * u) - rx * 4.0f * u, p.y - fy * (len + 14.0f * u) - ry * 4.0f * u),
                    colour(150, 210, 245, 75), 1.0f);
        dl->AddConvexPolyFilled(ship, 4, shipCol);
        drawTierText(dl, FontTier::Micro, u, ImVec2(p.x + 8.0f * u, p.y - 6.0f * u),
                     palette::accentGold(240), e.callsign.c_str());

        const float d = std::hypot(mouse.x - p.x, mouse.y - p.y);
        if (d < bestHoverDist) { bestHoverDist = d; hoveredEnt = &e; }
    }

    for (std::size_t idx = 0; idx < card.mapEntities.size(); ++idx) {
        const auto& e = card.mapEntities[idx];
        if (e.isCarrier) continue;
        const ImVec2 p = toScreen(e.latDeg, e.lonDeg);
        const float hdgRad = static_cast<float>(e.headingDeg) * kDeg2Rad;
        const float fx = std::sin(hdgRad), fy = -std::cos(hdgRad);

        const ImU32 fillCol = (e.role == "tanker") ? palette::accentEmerald(250)
                            : (e.role == "awacs")  ? palette::accentCyan(250)
                            : (e.side == "red")    ? palette::forceRed(250)
                                                   : palette::forceBlue(250);
        // Heading vector tick
        dl->AddLine(p, ImVec2(p.x + fx * 15.0f * u, p.y + fy * 15.0f * u), fillCol, lw);
        drawMiniFighterSilhouette(dl, p.x, p.y, 5.6f * u, static_cast<float>(e.headingDeg), fillCol);

        // Clean compact label (limit clutter if > 6 entities by showing callsigns cleanly staggered)
        if (card.mapEntities.size() <= 8u || idx < 6u) {
            const float labelY = p.y + ((idx % 2u == 0u) ? (7.0f * u) : (-16.0f * u));
            drawTierText(dl, FontTier::Micro, u, ImVec2(p.x - 14.0f * u, labelY),
                         colour(216, 232, 248, 210), e.type.c_str());
        }

        const float d = std::hypot(mouse.x - p.x, mouse.y - p.y);
        if (d < bestHoverDist) { bestHoverDist = d; hoveredEnt = &e; }
    }

    // Top-right Compass Rose ("N")
    {
        const float r = 13.0f * u;
        const ImVec2 c(hi.x - r - 10.0f * u, lo.y + r + 10.0f * u);
        dl->AddCircle(c, r, colour(92, 136, 178, 120), 20, 1.0f);
        dl->AddTriangleFilled(ImVec2(c.x, c.y - r * 0.78f),
                              ImVec2(c.x - 3.0f * u, c.y + 1.0f * u),
                              ImVec2(c.x + 3.0f * u, c.y + 1.0f * u), palette::accentCyan(230));
        dl->AddTriangleFilled(ImVec2(c.x, c.y + r * 0.70f),
                              ImVec2(c.x - 2.5f * u, c.y + 1.0f * u),
                              ImVec2(c.x + 2.5f * u, c.y + 1.0f * u), colour(120, 146, 178, 140));
        const ImVec2 nSz = calcTierText(FontTier::Micro, u, "N");
        drawTierText(dl, FontTier::Micro, u, ImVec2(c.x - nSz.x * 0.5f, c.y - r - nSz.y + 2.0f * u),
                     palette::accentCyan(235), "N");
    }

    // Bottom-left coordinate readout + bottom-right metric scale bar
    {
        char coordBuf[48];
        std::snprintf(coordBuf, sizeof coordBuf, "%.2f°%c  %.2f°%c",
                      std::abs(midLat), midLat >= 0.0 ? 'N' : 'S',
                      std::abs(midLon), midLon >= 0.0 ? 'E' : 'W');
        drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 8.0f * u, hi.y - 16.0f * u),
                     palette::textMuted(230), coordBuf);

        // Pick nice scale bar km length
        const double targetKm = static_cast<double>(62.0f * u) / std::max(1e-3, pxPerKm);
        const double niceKm[] = {0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0};
        double barKm = 10.0;
        for (double k : niceKm) {
            barKm = k;
            if (k >= targetKm * 0.7) break;
        }
        const float barPx = std::clamp(static_cast<float>(barKm * pxPerKm), 28.0f * u, 96.0f * u);
        const float bx1 = hi.x - 10.0f * u;
        const float bx0 = bx1 - barPx;
        const float by = hi.y - 9.0f * u;
        dl->AddLine(ImVec2(bx0, by), ImVec2(bx1, by), palette::textSecondary(210), lw);
        dl->AddLine(ImVec2(bx0, by - 3.5f * u), ImVec2(bx0, by), palette::textSecondary(210), lw);
        dl->AddLine(ImVec2(bx1, by - 3.5f * u), ImVec2(bx1, by), palette::textSecondary(210), lw);
        char scBuf[24];
        if (barKm < 1.0) std::snprintf(scBuf, sizeof scBuf, "%.0f m", barKm * 1000.0);
        else std::snprintf(scBuf, sizeof scBuf, "%.0f km", barKm);
        const ImVec2 scSz = calcTierText(FontTier::Micro, u, scBuf);
        drawTierText(dl, FontTier::Micro, u, ImVec2(bx0 + (barPx - scSz.x) * 0.5f, by - scSz.y - 2.0f * u),
                     palette::textSecondary(220), scBuf);
    }

    dl->PopClipRect();

    // Entity tooltip on map hover
    if (hoveredEnt && ImGui::IsMouseHoveringRect(lo, hi)) {
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(9.0f * u, 6.0f * u));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 5.0f * u);
        ImGui::PushStyleColor(ImGuiCol_PopupBg, tint(0.048f, 0.072f, 0.118f, 0.96f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(0.24f, 0.54f, 0.78f, 0.62f));
        ImGui::BeginTooltip();
        ImGui::TextColored(hoveredEnt->side == "red" ? tint(1.0f, 0.45f, 0.45f) : tint(0.38f, 0.80f, 1.0f),
                           "%s [%s]", hoveredEnt->callsign.c_str(), hoveredEnt->type.c_str());
        if (hoveredEnt->isCarrier) {
            ImGui::TextDisabled("航向 %03.0f° · 海面航母平台", hoveredEnt->headingDeg);
        } else {
            ImGui::TextDisabled("高度 %.0f m · 航向 %03.0f°", hoveredEnt->altitudeM, hoveredEnt->headingDeg);
        }
        ImGui::EndTooltip();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(2);
    }
}

void drawCustomSortiePreview(ImDrawList* dl, ImVec2 lo, ImVec2 hi,
                             const TheaterSpec& th, const AircraftSpec& ac,
                             int actionIdx, float solarHour, int seaState, float u) {
    const float w = hi.x - lo.x;
    const float h = hi.y - lo.y;
    const float lw = std::max(1.0f, 1.25f * u);
    const float rad = 8.0f * u;

    dl->PushClipRect(lo, hi, true);

    // Sky palette smoothly driven by solarHour
    ImU32 skyTop, skyBot, orbCol;
    if (solarHour >= 5.2f && solarHour < 8.2f) { // Dawn
        skyTop = colour(22, 32, 62, 255);
        skyBot = colour(118, 74, 88, 255);
        orbCol = colour(255, 194, 118, 255);
    } else if (solarHour >= 8.2f && solarHour < 16.5f) { // Daylight
        skyTop = colour(16, 46, 86, 255);
        skyBot = colour(42, 94, 146, 255);
        orbCol = colour(255, 236, 168, 255);
    } else if (solarHour >= 16.5f && solarHour < 19.6f) { // Golden Sunset
        skyTop = colour(24, 28, 56, 255);
        skyBot = colour(148, 82, 52, 255);
        orbCol = colour(255, 168, 72, 255);
    } else { // Night
        skyTop = colour(6, 11, 24, 255);
        skyBot = colour(12, 22, 42, 255);
        orbCol = colour(198, 222, 255, 235);
    }
    const float horizonY = lo.y + h * 0.66f;
    dl->AddRectFilledMultiColor(lo, ImVec2(hi.x, horizonY), skyTop, skyTop, skyBot, skyBot);

    // Sun / Moon arc position
    const float dayFrac = std::clamp((solarHour - 6.0f) / 12.0f, 0.0f, 1.0f);
    const bool isDay = (solarHour >= 5.5f && solarHour <= 19.2f);
    const float orbX = lo.x + w * (isDay ? (0.14f + 0.72f * dayFrac) : 0.78f);
    const float orbY = isDay
        ? (horizonY - h * (0.10f + 0.44f * std::sin(dayFrac * kPi)))
        : (lo.y + h * 0.24f);
    dl->AddCircleFilled(ImVec2(orbX, orbY), 10.0f * u, (orbCol & 0x00FFFFFFu) | (52u << 24), 20);
    dl->AddCircleFilled(ImVec2(orbX, orbY), 4.8f * u, orbCol, 16);

    // Lower surface: Ocean with sea-state amplitude OR Concrete runway ground
    if (th.isAirbase) {
        dl->AddRectFilledMultiColor(ImVec2(lo.x, horizonY), hi,
                                    colour(22, 30, 42, 255), colour(22, 30, 42, 255),
                                    colour(14, 19, 28, 255), colour(14, 19, 28, 255));
        const ImVec2 rwy[4] = {
            ImVec2(lo.x + w * 0.12f, hi.y), ImVec2(lo.x + w * 0.38f, horizonY),
            ImVec2(lo.x + w * 0.62f, horizonY), ImVec2(lo.x + w * 0.88f, hi.y)
        };
        dl->AddConvexPolyFilled(rwy, 4, colour(44, 52, 66, 240));
        dl->AddLine(ImVec2(lo.x + w * 0.50f, horizonY + 2.0f), ImVec2(lo.x + w * 0.50f, hi.y),
                    colour(232, 238, 248, 160), lw);
    } else {
        dl->AddRectFilledMultiColor(ImVec2(lo.x, horizonY), hi,
                                    colour(10, 32, 56, 255), colour(10, 32, 56, 255),
                                    colour(6, 16, 30, 255), colour(6, 16, 30, 255));
        // Sea-state wave ridges
        const float amp = (0.4f + static_cast<float>(std::clamp(seaState, 0, 6)) * 0.65f) * u;
        for (int row = 0; row < 3; ++row) {
            const float wy = horizonY + h * (0.08f + 0.09f * static_cast<float>(row));
            ImVec2 pts[14];
            for (int k = 0; k < 14; ++k) {
                const float fx = static_cast<float>(k) / 13.0f;
                pts[k] = ImVec2(lo.x + fx * w, wy + std::sin(fx * 18.0f + static_cast<float>(row) * 1.7f) * amp);
            }
            dl->AddPolyline(pts, 14, colour(132, 206, 248, 46 + seaState * 12), 0, 1.0f);
        }
    }

    // Carrier profile when a carrier theater is chosen
    if (th.isCarrier) {
        const float x0 = lo.x + w * 0.16f;
        const float x1 = lo.x + w * 0.82f;
        const float deckY = horizonY - h * 0.10f;
        const float bowY = th.isStobar ? (deckY - h * 0.08f) : deckY;
        const ImVec2 hull[5] = {
            ImVec2(x0 + w * 0.03f, horizonY + 2.0f), ImVec2(x0, deckY),
            ImVec2(x1 - w * 0.16f, deckY), ImVec2(x1, bowY),
            ImVec2(x1 - w * 0.04f, horizonY + 2.0f)
        };
        dl->AddConvexPolyFilled(hull, 5, colour(32, 48, 70, 250));
        dl->AddPolyline(hull, 5, palette::accentCyan(185), ImDrawFlags_Closed, lw);
        const float ix = th.isEmals ? (lo.x + w * 0.32f) : (lo.x + w * 0.42f);
        dl->AddRectFilled(ImVec2(ix, deckY - h * 0.18f), ImVec2(ix + w * 0.09f, deckY), colour(52, 74, 102, 255), 1.5f);
        drawTierText(dl, FontTier::Micro, u, ImVec2(x0 + 6.0f * u, horizonY - 12.0f * u),
                     palette::accentGold(235), th.hullTag);
    }

    // Aircraft position depicting chosen action
    if (actionIdx == 3) { // Aerial refuel
        const ImVec2 tk(lo.x + w * 0.68f, lo.y + h * 0.34f);
        dl->AddLine(ImVec2(tk.x - 14.0f * u, tk.y), ImVec2(tk.x + 16.0f * u, tk.y), palette::textPrimary(230), 2.4f * u);
        dl->AddLine(ImVec2(tk.x - 10.0f * u, tk.y + 1.0f), ImVec2(tk.x - 28.0f * u, tk.y + 12.0f * u), palette::accentGold(240), lw);
        drawMiniFighterSilhouette(dl, tk.x - 36.0f * u, tk.y + 15.0f * u, 6.4f * u, 90.0f, palette::forceBlue(255));
    } else if (actionIdx == 4) { // 1v1 Combat
        drawMiniFighterSilhouette(dl, lo.x + w * 0.28f, lo.y + h * 0.38f, 6.8f * u, 88.0f, palette::forceBlue(255));
        drawMiniFighterSilhouette(dl, lo.x + w * 0.72f, lo.y + h * 0.34f, 6.8f * u, 272.0f, palette::forceRed(255));
        dl->AddLine(ImVec2(lo.x + w * 0.35f, lo.y + h * 0.38f), ImVec2(lo.x + w * 0.65f, lo.y + h * 0.34f),
                    palette::accentGold(175), lw);
    } else if (actionIdx == 0 && th.isCarrier) { // Ski-jump / catapult launch
        const ImVec2 jet(lo.x + w * 0.85f, lo.y + h * 0.28f);
        dl->AddBezierQuadratic(ImVec2(lo.x + w * 0.66f, horizonY - h * 0.11f),
                               ImVec2(lo.x + w * 0.78f, horizonY - h * 0.22f),
                               jet, palette::accentGold(200), lw, 10);
        drawMiniFighterSilhouette(dl, jet.x, jet.y, 6.8f * u, 62.0f, palette::textPrimary(250), palette::accentCyan(220));
    } else if (actionIdx == 1 && th.isCarrier) { // Case I approach
        const ImVec2 jet(lo.x + w * 0.14f, lo.y + h * 0.34f);
        dl->AddLine(jet, ImVec2(lo.x + w * 0.28f, horizonY - h * 0.10f), palette::accentCyan(175), lw);
        drawMiniFighterSilhouette(dl, jet.x, jet.y, 6.6f * u, 108.0f, palette::forceBlue(255));
    } else if (actionIdx == 2) { // Deck / apron inspect
        drawMiniFighterSilhouette(dl, lo.x + w * 0.56f, horizonY - h * 0.12f, 6.6f * u, 90.0f, palette::accentCyan(245));
    } else { // Cruise / runway takeoff
        drawMiniFighterSilhouette(dl, lo.x + w * 0.50f, lo.y + h * 0.34f, 7.2f * u, 82.0f, palette::accentCyan(245));
    }

    // Crisp bottom overlay caption inside preview
    char cap[96];
    std::snprintf(cap, sizeof cap, "%s · %s · %s", ac.nameZh, formatSolarClock(solarHour).c_str(),
                  seaStateDescriptorZh(seaState));
    dl->AddRectFilledMultiColor(ImVec2(lo.x, hi.y - 24.0f * u), hi,
                                colour(8, 14, 25, 0), colour(8, 14, 25, 0),
                                colour(8, 14, 25, 225), colour(8, 14, 25, 225));
    drawTierText(dl, FontTier::Micro, u, ImVec2(lo.x + 8.0f * u, hi.y - 16.0f * u),
                 palette::textPrimary(235), truncateUtf8(FontTier::Micro, u, cap, w - 16.0f * u).c_str());

    dl->PopClipRect();
    dl->AddRect(lo, hi, palette::hairline(255), rad, 0, 1.0f);
}

// Connected segmented control painted with custom ImDrawList (replaces boxy button clusters)
bool drawSegmentedControl(const char* idPrefix, const char* const* labels, int count,
                          int& selectedIdx, float totalW, float height, float u,
                          FontTier tier = FontTier::Body) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float segW = totalW / static_cast<float>(std::max(1, count));
    const float rad = 6.0f * u;

    dl->AddRectFilled(origin, ImVec2(origin.x + totalW, origin.y + height), palette::surfaceInset(245), rad);
    dl->AddRect(origin, ImVec2(origin.x + totalW, origin.y + height), palette::hairline(255), rad, 0, 1.0f);

    bool changed = false;
    for (int i = 0; i < count; ++i) {
        const float x0 = origin.x + segW * static_cast<float>(i);
        const float x1 = (i == count - 1) ? (origin.x + totalW) : (x0 + segW);
        ImGui::SetCursorScreenPos(ImVec2(x0, origin.y));
        char btnId[64];
        std::snprintf(btnId, sizeof btnId, "##%s_%d", idPrefix, i);
        if (ImGui::InvisibleButton(btnId, ImVec2(x1 - x0, height))) {
            if (selectedIdx != i) {
                selectedIdx = i;
                changed = true;
            }
        }
        const bool hov = ImGui::IsItemHovered();
        const bool act = (selectedIdx == i);

        if (i > 0 && !act && selectedIdx != i - 1) {
            dl->AddLine(ImVec2(x0, origin.y + 5.0f * u), ImVec2(x0, origin.y + height - 5.0f * u),
                        palette::hairline(160), 1.0f);
        }
        if (act) {
            const float ins = 2.0f;
            dl->AddRectFilled(ImVec2(x0 + ins, origin.y + ins), ImVec2(x1 - ins, origin.y + height - ins),
                              colour(20, 74, 114, 240), rad - 1.5f);
            dl->AddRect(ImVec2(x0 + ins, origin.y + ins), ImVec2(x1 - ins, origin.y + height - ins),
                        palette::accentCyan(195), rad - 1.5f, 0, 1.0f);
        } else if (hov) {
            dl->AddRectFilled(ImVec2(x0 + 1.5f, origin.y + 1.5f), ImVec2(x1 - 1.5f, origin.y + height - 1.5f),
                              colour(255, 255, 255, 18), rad - 1.5f);
        }

        const ImVec2 tSz = calcTierText(tier, u, labels[i]);
        const ImU32 tCol = act ? palette::textPrimary(255)
                         : hov ? colour(224, 236, 250, 248)
                               : palette::textSecondary(235);
        drawTierText(dl, tier, u, ImVec2(x0 + (x1 - x0 - tSz.x) * 0.5f, origin.y + (height - tSz.y) * 0.5f),
                     tCol, labels[i]);
    }
    ImGui::SetCursorScreenPos(ImVec2(origin.x, origin.y + height + 6.0f * u));
    return changed;
}

// Primary luminous aerospace CTA button ("立即进入仿真  ▶")
bool drawPrimaryCtaButton(const char* id, const char* label, float width, float height, float u,
                          bool enabled = true) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 lo = ImGui::GetCursorScreenPos();
    const ImVec2 hi(lo.x + width, lo.y + height);
    const float rad = 8.0f * u;

    const bool clicked = ImGui::InvisibleButton(id, ImVec2(width, height)) && enabled;
    const bool hov = enabled && ImGui::IsItemHovered();
    const bool held = enabled && ImGui::IsItemActive();

    if (!enabled) {
        dl->AddRectFilled(lo, hi, colour(28, 38, 54, 210), rad);
        dl->AddRect(lo, hi, palette::hairline(180), rad, 0, 1.0f);
    } else {
        const ImU32 cL = held ? colour(14, 108, 152, 255)
                       : hov  ? colour(28, 156, 218, 255)
                              : colour(16, 128, 184, 255);
        const ImU32 cR = held ? colour(24, 92, 168, 255)
                       : hov  ? colour(46, 134, 236, 255)
                              : colour(28, 106, 206, 255);
        // Subtle outer glow on hover
        if (hov) {
            dl->AddRect(ImVec2(lo.x - 1.5f, lo.y - 1.5f), ImVec2(hi.x + 1.5f, hi.y + 1.5f),
                        palette::accentCyan(115), rad + 1.5f, 0, 2.0f * u);
        }
        dl->AddRectFilledMultiColor(lo, hi, cL, cR, cL, cR);
        dl->AddRect(lo, hi, palette::accentCyan(hov ? 255 : 190), rad, 0, 1.2f);
        // Luminous top specular highlight
        dl->AddLine(ImVec2(lo.x + rad, lo.y + 1.0f), ImVec2(hi.x - rad, lo.y + 1.0f),
                    colour(188, 238, 255, 115), 1.0f);
    }

    const ImVec2 tSz = calcTierText(FontTier::CardTitle, u, label);
    const float triW = 8.0f * u;
    const float gap = 9.0f * u;
    const float contentW = tSz.x + gap + triW;
    const float tx = lo.x + (width - contentW) * 0.5f;
    const float ty = lo.y + (height - tSz.y) * 0.5f;
    const ImU32 fg = enabled ? palette::textPrimary(255) : palette::textMuted(210);
    drawTierText(dl, FontTier::CardTitle, u, ImVec2(tx, ty), fg, label);
    drawPlayTriangle(dl, tx + tSz.x + gap, lo.y + height * 0.5f, triW, 9.5f * u, fg);

    return clicked;
}

std::vector<ReplayEntry> buildCuratedReplays(const std::filesystem::path& dir) {
    struct CuratedSeed {
        const char* fileName;
        const char* id;
        const char* titleZh;
        const char* subtitleZh;
        const char* categoryZh;
        const char* artStyle;
        double defaultDurationS;
    };
    static constexpr CuratedSeed kSeeds[] = {
        {
            "plan_carriers_cv16_cv17_cv18.fsrec",
            "plan_carriers_showcase",
            "中国海军 辽宁 / 山东 / 福建三航母起降实录",
            "001型14°滑跃、002型12°双层舰桥与003型隐身舰岛电磁弹射全编队实录",
            "航母实录",
            "plan_carriers",
            32.0,
        },
        {
            "carrier_case1_trap.fsrec",
            "usn_carrier_trap_showcase",
            "美国海军 福特 / 尼米兹双航母弹射阻拦",
            "CVN-78 电磁弹射、Case I 下滑道进近与尾钩挂索甲板擦烟全流程",
            "航母实录",
            "usn_carriers",
            28.0,
        },
        {
            "tanker_awacs_bvr.fsrec",
            "aerial_refuel_dual_showcase",
            "KC-135R 硬管 + KC-46A 软管真实会合空中加油",
            "双加油机千米外链路会合、F-15C 翼根硬管对接与 F/A-18C 探头锥套咬合",
            "空中加油",
            "aerial_refuel",
            105.0,
        },
        {
            "touchdown_and_midair_collision.fsrec",
            "touchdown_collision_showcase",
            "KSFO 跑道擦烟着陆与空中碰撞解体",
            "旧金山 28R 混凝土跑道轮胎摩擦烟雾、近距交叉与真实物理碰撞解体",
            "物理碰撞",
            "runway_collision",
            22.0,
        },
    };

    std::vector<ReplayEntry> out;
    std::set<std::string> seenLower;
    std::error_code ec;

    auto probeSidecars = [&](ReplayEntry& e) {
        const std::filesystem::path p = e.filePath;
        e.available = !p.empty() && std::filesystem::is_regular_file(p, ec);
        if (e.available) {
            e.fileSizeBytes = std::filesystem::file_size(p, ec);
        }
        const auto carSidecar = p.parent_path() / (p.stem().string() + ".carriers.json");
        const auto carSidecar2 = std::filesystem::path(p.string() + ".carriers.json");
        e.hasCarriersSidecar = std::filesystem::is_regular_file(carSidecar, ec) ||
                               std::filesystem::is_regular_file(carSidecar2, ec);
        e.hasAvionicsSidecar = std::filesystem::is_regular_file(std::filesystem::path(p.string() + ".m15"), ec);
    };

    for (const auto& seed : kSeeds) {
        ReplayEntry e;
        e.id = seed.id;
        e.titleZh = seed.titleZh;
        e.subtitleZh = seed.subtitleZh;
        e.categoryZh = seed.categoryZh;
        e.artStyle = seed.artStyle;
        e.durationS = seed.defaultDurationS;
        e.filePath = dir.empty() ? std::filesystem::path("recordings") / seed.fileName : (dir / seed.fileName);
        e.chapters = DebriefTimeline::defaultChaptersForReplay(e.filePath);
        probeSidecars(e);
        seenLower.insert(toLowerAscii(seed.fileName));
        out.push_back(std::move(e));
    }

    // Discover any additional user `.fsrec` recordings in `dir`
    if (!dir.empty() && std::filesystem::is_directory(dir, ec)) {
        std::vector<std::filesystem::path> extras;
        for (const auto& de : std::filesystem::directory_iterator(dir, ec)) {
            if (!de.is_regular_file(ec)) continue;
            if (toLowerAscii(de.path().extension().string()) != ".fsrec") continue;
            const std::string fn = toLowerAscii(de.path().filename().string());
            if (seenLower.count(fn) == 0u) extras.push_back(de.path());
        }
        std::sort(extras.begin(), extras.end());
        for (const auto& p : extras) {
            ReplayEntry e;
            e.id = p.stem().string();
            e.titleZh = p.stem().string();
            e.subtitleZh = "用户录制 .fsrec 仿真回放文件（支持慢放复盘与视角自由切换）";
            e.categoryZh = "自定义录像";
            e.artStyle = "bvr_combat";
            e.filePath = p;
            e.chapters = DebriefTimeline::defaultChaptersForReplay(p);
            probeSidecars(e);
            out.push_back(std::move(e));
        }
    }
    return out;
}

} // namespace

// =============================================================================
// ScenarioHubGui Public Static Helpers & Lifecycle
// =============================================================================

const char* ScenarioHubGui::productGlyphSeedText() noexcept {
    return "°±·×≤≥—…→←▲▼▶■□◆◇●○★☆【】（）《》：；，。！？、"
           "指挥大厅任务中心多域航空仿真精选想定自由出击生成器录像回放馆实时接入训练场"
           "全部中美航母舰载超视距空战空中加油特种机搜索机型"
           "辽宁舰山东舰福建舰福特级号尼米兹里根旧金山国际机场高空训练区"
           "型滑跃电磁弹射蒸汽阻拦索双层舰桥隐身舰岛道现代化陆基混凝土跑道起降万米净空战术机动"
           "歼苏重型大黄蜂咆哮者阵风闪电猛禽鹰战隼硬管软管加油机预警指挥战略轰炸八发"
           "五代隐身空优敏捷多用途电子战受油锥套咬合探头翼根插入脱离"
           "步骤选择战区主驾训练科目停机坪甲板近景检视实训视距自由巡航"
           "光照时间气象海况破晓晴朗午后黄金黄昏夜间晴空少云多云阴雨场景默认跟随"
           "平静镜面微波轻澜轻中浪大巨风浪等级"
           "立即进入仿真生成并出击重新开始当前写实视觉态势录制"
           "中国海军美国海军三编队双实录擦烟着陆物理碰撞解体近距交叉逼近"
           "从头播放未检测到录像文件章节跳转聚焦目标机位"
           "运行中外部强化学习进程刷新扫描前往已连接待接入无尾钩自动切换"
           "实时生效太阳高度角当地时钟恢复";
}

ProductFonts ScenarioHubGui::installProductFonts(ImGuiIO& io,
                                                 const std::filesystem::path& cjkFontPath,
                                                 float dpiScale) {
    ProductFonts out{};
    const float dpi = std::clamp(dpiScale, 1.0f, 2.0f);
    out.dpiScale = dpi;

    std::error_code ec;
    std::filesystem::path regularPath = cjkFontPath;
    if (regularPath.empty() || !std::filesystem::is_regular_file(regularPath, ec)) {
        const char* fallbacks[] = {
            "C:/Windows/Fonts/msyh.ttc",
            "C:/Windows/Fonts/simhei.ttf",
        };
        for (const char* p : fallbacks) {
            if (std::filesystem::is_regular_file(p, ec)) {
                regularPath = p;
                break;
            }
        }
    }
    if (regularPath.empty() || !std::filesystem::is_regular_file(regularPath, ec)) {
        gProductFonts = out;
        return out;
    }

    std::filesystem::path boldPath = regularPath.parent_path() / "msyhbd.ttc";
    if (!std::filesystem::is_regular_file(boldPath, ec)) {
        if (std::filesystem::is_regular_file("C:/Windows/Fonts/msyhbd.ttc", ec)) {
            boldPath = "C:/Windows/Fonts/msyhbd.ttc";
        } else {
            boldPath = regularPath;
        }
    }

    static ImVector<ImWchar> sGlyphRanges;
    sGlyphRanges.clear();
    ImFontGlyphRangesBuilder builder;
    builder.AddRanges(io.Fonts->GetGlyphRangesDefault());
    builder.AddRanges(io.Fonts->GetGlyphRangesChineseSimplifiedCommon());
    builder.AddText(productGlyphSeedText());
    builder.BuildRanges(&sGlyphRanges);

    auto addTier = [&](const std::filesystem::path& path, float logicalPx, int oversampleH) -> ImFont* {
        ImFontConfig cfg;
        cfg.OversampleH = static_cast<ImS8>(oversampleH);
        cfg.OversampleV = 1;
        cfg.PixelSnapH = true;
        return io.Fonts->AddFontFromFileTTF(path.string().c_str(), std::round(logicalPx * dpi),
                                            &cfg, sGlyphRanges.Data);
    };

    out.title     = addTier(boldPath,    28.0f, 1);
    out.header    = addTier(boldPath,    20.0f, 1);
    out.cardTitle = addTier(boldPath,    17.0f, 1);
    out.body      = addTier(regularPath, 14.5f, 2);
    out.micro     = addTier(regularPath, 12.0f, 2);
    out.loaded    = (out.title && out.header && out.cardTitle && out.body && out.micro);

    gProductFonts = out;
    return out;
}

const ProductFonts& ScenarioHubGui::productFonts() noexcept {
    return gProductFonts;
}

ScenarioHubGui::ScenarioHubGui(std::shared_ptr<ViewerControls> controls)
    : controls_(std::move(controls)),
      replays_(buildCuratedReplays(std::filesystem::path("recordings"))) {
    syncBuilderCompatibility();
}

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
        card.subtitle = doc.string("subtitle_zh", doc.string("subtitle", ""));
        card.summaryZh = doc.string("summary_zh", card.subtitle);
        card.category = toLowerAscii(doc.string("category", ""));
        card.categoryZh = doc.string("category_zh", "综合想定");
        card.difficulty = doc.string("difficulty", "standard");
        card.recommendedViewMode = doc.string("recommended_view_mode", "realistic");
        if (card.recommendedViewMode != "tacview" && card.recommendedViewMode != "realistic") {
            card.recommendedViewMode = "realistic";
        }
        card.durationS = std::max(10.0, doc.number("duration_s", 180.0));
        card.filePath = path;

        if (doc.has("weather")) card.weatherPreset = doc.string("weather", card.weatherPreset);
        if (doc.has("local_solar_hour")) {
            card.solarLocalHours = std::clamp(doc.number("local_solar_hour", card.solarLocalHours), 0.0, 23.95);
        }
        if (doc.has("location_label")) {
            card.locationLabel = doc.string("location_label", "");
            card.theatreName = card.locationLabel;
        }

        if (doc.has("environment")) {
            const auto& env = doc.child("environment");
            card.weatherPreset = env.string("weather_preset", card.weatherPreset);
            card.solarLocalHours = std::clamp(env.number("solar_local_hours", card.solarLocalHours), 0.0, 23.95);
            card.seaState = std::clamp(static_cast<int>(std::llround(env.number("sea_state", 2.0))), 0, 6);
        }
        if (doc.has("theatre")) {
            const auto& th = doc.child("theatre");
            if (card.locationLabel.empty() && th.has("location_label")) {
                card.locationLabel = th.string("location_label", "");
            }
            if (card.theatreName.empty()) card.theatreName = !card.locationLabel.empty() ? card.locationLabel : th.string("name", "");
            if (card.locationLabel.empty()) card.locationLabel = card.theatreName;
            card.centerLatDeg = th.number("center_lat_deg", card.centerLatDeg);
            card.centerLonDeg = th.number("center_lon_deg", card.centerLonDeg);
        }
        if (doc.has("carriers") && doc.child("carriers").isArray()) {
            const auto& carriers = doc.child("carriers").asArray();
            card.hasCarriers = !carriers.empty();
            for (const auto& c : carriers) {
                if (!c.isObject()) continue;
                const std::string cname = c.string("name", c.string("id", "CV"));
                card.carrierNames.push_back(cname);
                ScenarioMapEntity ent;
                ent.callsign = cname;
                ent.type = c.string("id", "carrier");
                ent.side = c.string("side", "blue");
                ent.role = "carrier";
                ent.latDeg = c.number("latitude_deg", card.centerLatDeg);
                ent.lonDeg = c.number("longitude_deg", card.centerLonDeg);
                ent.headingDeg = c.number("heading_deg", 0.0);
                ent.isCarrier = true;
                const std::string lo = toLowerAscii(cname);
                ent.isStobar = (lo.find("16") != std::string::npos || lo.find("17") != std::string::npos ||
                                lo.find("liaoning") != std::string::npos || lo.find("shandong") != std::string::npos);
                card.mapEntities.push_back(std::move(ent));
            }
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
            const std::string behavior = ac.string("behavior", "");
            const double lat = ac.number("latitude_deg", card.centerLatDeg);
            const double lon = ac.number("longitude_deg", card.centerLonDeg);
            const double alt = ac.number("altitude_msl_m", card.primaryAltitudeM);
            const double hdg = ac.number("heading_deg", 0.0);

            if (i == 0) {
                card.primaryAircraft = shortType;
                card.primaryAltitudeM = alt;
                card.primaryAirspeedMs = ac.number("airspeed_ms", card.primaryAirspeedMs);
                if (!doc.has("theatre")) {
                    card.centerLatDeg = lat;
                    card.centerLonDeg = lon;
                }
            }
            if (!shortType.empty() &&
                std::find(uniqueTypes.begin(), uniqueTypes.end(), shortType) == uniqueTypes.end()) {
                uniqueTypes.push_back(shortType);
            }

            ScenarioMapEntity ent;
            ent.callsign = ac.string("callsign", shortType);
            ent.type = shortType;
            ent.side = side;
            ent.role = inferEntityRole(shortType, behavior);
            ent.latDeg = lat;
            ent.lonDeg = lon;
            ent.altitudeM = alt;
            ent.headingDeg = hdg;
            if (ac.has("behavior_params") && ac.child("behavior_params").isObject()) {
                const auto& bp = ac.child("behavior_params");
                ent.orbitRadiusM = bp.number("orbit_radius_m", 0.0);
            }
            card.mapEntities.push_back(std::move(ent));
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

std::vector<ReplayEntry> ScenarioHubGui::scanReplays(const std::filesystem::path& recordingsDir) {
    return buildCuratedReplays(recordingsDir);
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
    const auto& c = cards_[static_cast<std::size_t>(selectedIndex_)];
    launchViewMode_ = (c.recommendedViewMode == "tacview")
        ? static_cast<int>(ViewMode::Tacview)
        : static_cast<int>(ViewMode::Realistic);
    featuredSolarHour_ = static_cast<float>(std::clamp(c.solarLocalHours, 0.0, 23.95));
}

void ScenarioHubGui::setReplays(std::vector<ReplayEntry> replays) {
    replays_ = std::move(replays);
}

void ScenarioHubGui::setLiveSessions(std::vector<LiveSessionInfo> sessions) {
    liveSessions_ = std::move(sessions);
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
            featuredSolarHour_ = static_cast<float>(std::clamp(cards_[i].solarLocalHours, 0.0, 23.95));
            return true;
        }
    }
    return false;
}

bool ScenarioHubGui::takeLaunchRequest(HubLaunchRequest& out) {
    if (!hasPendingHubLaunch_) return false;
    out = pendingHubLaunch_;
    hasPendingHubLaunch_ = false;
    return true;
}

bool ScenarioHubGui::takeLaunchRequest(ScenarioLaunchRequest& out) {
    if (!hasPendingHubLaunch_ || pendingHubLaunch_.kind != HubLaunchRequest::Kind::ScenarioFile) {
        return false;
    }
    out = ScenarioLaunchRequest{};
    out.scenarioId = pendingHubLaunch_.scenarioId;
    out.filePath = std::filesystem::path(pendingHubLaunch_.target);
    out.weatherOverride = pendingHubLaunch_.weatherPreset;
    out.loadoutOverride = pendingHubLaunch_.loadoutOverride;
    out.viewMode = pendingHubLaunch_.startInTacview
        ? static_cast<int>(ViewMode::Tacview)
        : static_cast<int>(ViewMode::Realistic);
    out.recordFsrec = pendingHubLaunch_.recordFsrec;
    out.restartCurrent = pendingHubLaunch_.restartCurrent;
    hasPendingHubLaunch_ = false;
    return true;
}

std::filesystem::path ScenarioHubGui::takeSelectedScenarioPath() {
    if (!hasPendingHubLaunch_ || pendingHubLaunch_.kind != HubLaunchRequest::Kind::ScenarioFile) {
        return {};
    }
    std::filesystem::path p(pendingHubLaunch_.target);
    hasPendingHubLaunch_ = false;
    return p;
}

bool ScenarioHubGui::takeRefreshRequest() {
    if (!hasPendingRefresh_) return false;
    hasPendingRefresh_ = false;
    return true;
}

void ScenarioHubGui::syncBuilderCompatibility() const {
    builderTheaterIdx_ = std::clamp(builderTheaterIdx_, 0, kTheaterCount - 1);
    builderAircraftIdx_ = std::clamp(builderAircraftIdx_, 0, kAircraftCount - 1);
    builderActionIdx_ = std::clamp(builderActionIdx_, 0, kActionCount - 1);

    const auto& th = kTheaters[builderTheaterIdx_];
    const auto& ac = kAircraftCatalog[builderAircraftIdx_];
    std::string why;
    if (isActionCompatible(th, ac, builderActionIdx_, &why)) {
        builderGuardNotice_.clear();
        return;
    }

    // Auto-select the cleanest compatible fallback action & inform user clearly
    int fallback = 5; // free_cruise always compatible
    if (th.isCarrier && !ac.carrierCapable) {
        fallback = ac.heavyAirframe ? 5 : 2; // deck_inspect for non-tailhook jets, free_cruise for heavies
        builderGuardNotice_ = std::string(ac.nameZh) + " 无舰载尾钩/弹射构型，已自动切换为「" +
                              dynamicActionLabel(th, ac, fallback) + "」";
    } else if (!th.isCarrier && !th.isAirbase) {
        fallback = (ac.isTanker) ? 3 : (ac.isAwacs ? 5 : 4);
        builderGuardNotice_ = std::string("高空训练区已自动切换为「") + dynamicActionLabel(th, ac, fallback) + "」";
    } else if (ac.isTanker) {
        fallback = 3;
        builderGuardNotice_ = std::string(ac.nameZh) + " 已自动匹配「" + dynamicActionLabel(th, ac, fallback) + "」";
    } else {
        builderGuardNotice_ = why + "，已自动切换为「自由巡航」";
    }
    builderActionIdx_ = fallback;
}

// =============================================================================
// Modal Frame & 4-Tab Aerospace Command Center Render
// =============================================================================

void ScenarioHubGui::record(vsg::CommandBuffer&) const {
    if (!controls_ || !controls_->scenarioHubOpen.load(std::memory_order_relaxed)) {
        wasOpenPrevFrame_ = false;
        return;
    }

    const float u = activeLayoutScale();
    const ImVec2 disp = ImGui::GetIO().DisplaySize;
    const float topBarY = std::max(0.0f, controls_->topBarBottomPx.load(std::memory_order_relaxed));

    // 1. Subtle radial-vignetted dim backdrop floating over the live 3-D viewport
    {
        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        const ImVec2 p0(0.0f, topBarY);
        const ImVec2 p1(disp.x, disp.y);
        bg->AddRectFilled(p0, p1, palette::backdropScrim(194));
        // Subtle 4-edge darker vignette framing
        const float vEdge = std::min(disp.x, disp.y) * 0.14f;
        bg->AddRectFilledMultiColor(p0, ImVec2(disp.x, topBarY + vEdge),
                                    colour(2, 5, 10, 110), colour(2, 5, 10, 110),
                                    colour(2, 5, 10, 0), colour(2, 5, 10, 0));
        bg->AddRectFilledMultiColor(ImVec2(0.0f, disp.y - vEdge), p1,
                                    colour(2, 5, 10, 0), colour(2, 5, 10, 0),
                                    colour(2, 5, 10, 120), colour(2, 5, 10, 120));
    }

    // 2. Centered Aerospace Command Center modal geometry (~86% x ~84%, max 1680x980 scaled cleanly by DPI)
    const float effDpi = std::max(u, disp.y / 1180.0f);
    const float maxW = std::min(1680.0f * effDpi, disp.x * 0.86f);
    const float maxH = std::min(980.0f * effDpi, (disp.y - topBarY) * 0.88f);
    const float modalW = std::clamp(maxW, std::min(680.0f, disp.x - 20.0f), std::max(320.0f, disp.x - 24.0f));
    const float modalH = std::clamp(maxH, std::min(460.0f, disp.y - topBarY - 20.0f),
                                    std::max(260.0f, disp.y - topBarY - 24.0f));
    const float modalX = std::round((disp.x - modalW) * 0.5f);
    const float modalY = std::round(topBarY + ((disp.y - topBarY) - modalH) * 0.5f);

    // Soft multi-pass outer shadow behind modal
    {
        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        const float rad = 12.0f * u;
        for (int sPass = 3; sPass >= 1; --sPass) {
            const float exp = static_cast<float>(sPass) * 6.0f * u;
            bg->AddRectFilled(ImVec2(modalX - exp, modalY - exp * 0.6f),
                              ImVec2(modalX + modalW + exp, modalY + modalH + exp * 1.15f),
                              colour(0, 3, 8, 42 - sPass * 8), rad + exp * 0.5f);
        }
    }

    ImGui::SetNextWindowPos(ImVec2(modalX, modalY), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(modalW, modalH), ImGuiCond_Always);

    const bool pushedBodyFont = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.body);
    if (pushedBodyFont) ImGui::PushFont(gProductFonts.body);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 12.0f * u);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8.0f * u, 6.0f * u));
    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, 8.0f * u);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(0.043f, 0.067f, 0.118f, 0.96f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.133f, 0.196f, 0.298f, 1.00f));
    ImGui::PushStyleColor(ImGuiCol_ChildBg, tint(0.0f, 0.0f, 0.0f, 0.0f));

    bool open = true;
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar |
                                   ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;
    if (!ImGui::Begin("指挥大厅###scenario_hub_drawer", &open, flags)) {
        ImGui::End();
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(5);
        if (pushedBodyFont) ImGui::PopFont();
        return;
    }

    // Escape closes the Command Center when ImGui captured the keyboard (not typing in an input box)
    // and the modal was already open on the previous frame (avoids closing on the exact frame Esc opened it).
    if (wasOpenPrevFrame_ && ImGui::GetIO().WantCaptureKeyboard && !ImGui::GetIO().WantTextInput &&
        ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
        controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
    }
    wasOpenPrevFrame_ = true;

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 winLo = ImGui::GetWindowPos();
    const ImVec2 winHi(winLo.x + modalW, winLo.y + modalH);

    // Subtle vertical obsidian-slate depth gradient + luminous electric-cyan top accent line
    dl->AddRectFilledMultiColor(winLo, ImVec2(winHi.x, winLo.y + 92.0f * u),
                                colour(15, 24, 42, 230), colour(15, 24, 42, 230),
                                colour(11, 17, 30, 0), colour(11, 17, 30, 0));
    dl->AddRectFilledMultiColor(ImVec2(winLo.x + 28.0f * u, winLo.y),
                                ImVec2(winLo.x + modalW * 0.5f, winLo.y + 2.0f * u),
                                colour(56, 189, 248, 20), palette::accentCyan(235),
                                palette::accentCyan(235), colour(56, 189, 248, 20));
    dl->AddRectFilledMultiColor(ImVec2(winLo.x + modalW * 0.5f, winLo.y),
                                ImVec2(winHi.x - 28.0f * u, winLo.y + 2.0f * u),
                                palette::accentCyan(235), colour(245, 185, 66, 20),
                                colour(245, 185, 66, 20), palette::accentCyan(235));

    // =========================================================================
    // TOP COMMAND HEADER & 4-MODE SINGLE-LINE NAVIGATION RAIL
    // =========================================================================
    const float headerH = std::round(64.0f * u);
    const float padX = std::round(22.0f * u);

    // Left brand masthead
    const float emblemR = 14.5f * u;
    drawAerospaceEmblem(dl, winLo.x + padX + emblemR, winLo.y + headerH * 0.5f, emblemR, u);
    const float brandX = winLo.x + padX + emblemR * 2.0f + 12.0f * u;
    const ImVec2 titleSz = calcTierText(FontTier::Title, u, "指挥大厅");
    drawTierText(dl, FontTier::Title, u, ImVec2(brandX, winLo.y + (headerH - titleSz.y) * 0.5f - 1.0f * u),
                 palette::textPrimary(255), "指挥大厅");

    float brandRightX = brandX + titleSz.x + 14.0f * u;
    if (modalW > 1120.0f * u) {
        dl->AddLine(ImVec2(brandRightX, winLo.y + 18.0f * u), ImVec2(brandRightX, winLo.y + headerH - 18.0f * u),
                    palette::hairline(220), 1.0f);
        brandRightX += 12.0f * u;
        const ImVec2 subSz = calcTierText(FontTier::Micro, u, "任务中心");
        drawTierText(dl, FontTier::Micro, u, ImVec2(brandRightX, winLo.y + (headerH - subSz.y) * 0.5f),
                     palette::textMuted(235), "任务中心");
        brandRightX += subSz.x + 16.0f * u;
    }

    // Right actions: Refresh & Close
    const float closeSz = 32.0f * u;
    const float closeX = winHi.x - padX - closeSz;
    const float closeY = winLo.y + (headerH - closeSz) * 0.5f;
    const float refreshW = 68.0f * u;
    const float refreshX = closeX - 8.0f * u - refreshW;

    ImGui::SetCursorScreenPos(ImVec2(refreshX, closeY));
    if (ImGui::InvisibleButton("##hub_refresh", ImVec2(refreshW, closeSz))) {
        hasPendingRefresh_ = true;
    }
    {
        const bool hov = ImGui::IsItemHovered();
        dl->AddRectFilled(ImVec2(refreshX, closeY), ImVec2(refreshX + refreshW, closeY + closeSz),
                          hov ? colour(255, 255, 255, 22) : colour(255, 255, 255, 8), 6.0f * u);
        dl->AddRect(ImVec2(refreshX, closeY), ImVec2(refreshX + refreshW, closeY + closeSz),
                    hov ? palette::hairlineBright(220) : palette::hairline(190), 6.0f * u);
        const ImVec2 rSz = calcTierText(FontTier::Body, u, "刷新");
        drawTierText(dl, FontTier::Body, u,
                     ImVec2(refreshX + (refreshW - rSz.x) * 0.5f, closeY + (closeSz - rSz.y) * 0.5f),
                     hov ? palette::textPrimary(255) : palette::textSecondary(240), "刷新");
    }

    ImGui::SetCursorScreenPos(ImVec2(closeX, closeY));
    if (ImGui::InvisibleButton("##hub_close", ImVec2(closeSz, closeSz))) {
        controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
    }
    {
        const bool hov = ImGui::IsItemHovered();
        dl->AddRectFilled(ImVec2(closeX, closeY), ImVec2(closeX + closeSz, closeY + closeSz),
                          hov ? colour(216, 48, 56, 210) : colour(255, 255, 255, 8), 6.0f * u);
        const float cx = closeX + closeSz * 0.5f, cy = closeY + closeSz * 0.5f, cr = 5.2f * u;
        const ImU32 xc = hov ? palette::textPrimary(255) : palette::textSecondary(235);
        dl->AddLine(ImVec2(cx - cr, cy - cr), ImVec2(cx + cr, cy + cr), xc, 1.5f * u);
        dl->AddLine(ImVec2(cx + cr, cy - cr), ImVec2(cx - cr, cy + cr), xc, 1.5f * u);
    }

    // Center 4-Mode Underline Navigation Tabs
    const char* tabLabels[4] = {"精选想定", "自由出击生成器", "精选录像回放馆", "AI 训练实时接入"};
    float tabW[4] = {};
    float totalTabsW = 0.0f;
    const float tabPad = 16.0f * u;
    const float tabGap = 6.0f * u;
    for (int ti = 0; ti < 4; ++ti) {
        tabW[ti] = calcTierText(FontTier::CardTitle, u, tabLabels[ti]).x + tabPad * 2.0f;
        if (ti == 3 && !liveSessions_.empty()) tabW[ti] += 22.0f * u;
        totalTabsW += tabW[ti] + (ti > 0 ? tabGap : 0.0f);
    }
    const float idealNavX = winLo.x + (modalW - totalTabsW) * 0.5f;
    float navX = std::clamp(idealNavX, brandRightX, std::max(brandRightX, refreshX - totalTabsW - 12.0f * u));
    for (int ti = 0; ti < 4; ++ti) {
        const bool isAct = (activeTab_ == ti);
        ImGui::SetCursorScreenPos(ImVec2(navX, winLo.y + 4.0f * u));
        char tid[32];
        std::snprintf(tid, sizeof tid, "##nav_tab_%d", ti);
        if (ImGui::InvisibleButton(tid, ImVec2(tabW[ti], headerH - 4.0f * u))) {
            activeTab_ = ti;
        }
        const bool hov = ImGui::IsItemHovered();
        if (isAct) {
            dl->AddRectFilledMultiColor(ImVec2(navX, winLo.y + 8.0f * u), ImVec2(navX + tabW[ti], winLo.y + headerH),
                                        colour(56, 189, 248, 0), colour(56, 189, 248, 0),
                                        colour(56, 189, 248, 34), colour(56, 189, 248, 34));
            dl->AddRectFilled(ImVec2(navX + 8.0f * u, winLo.y + headerH - 2.6f * u),
                              ImVec2(navX + tabW[ti] - 8.0f * u, winLo.y + headerH),
                              palette::accentCyan(255), 1.3f * u);
        } else if (hov) {
            dl->AddRectFilled(ImVec2(navX + 2.0f * u, winLo.y + 12.0f * u),
                              ImVec2(navX + tabW[ti] - 2.0f * u, winLo.y + headerH - 12.0f * u),
                              colour(255, 255, 255, 14), 6.0f * u);
        }
        const ImVec2 lSz = calcTierText(FontTier::CardTitle, u, tabLabels[ti]);
        const ImU32 lCol = isAct ? palette::textPrimary(255)
                         : hov   ? colour(226, 238, 252, 248)
                                 : palette::textSecondary(225);
        drawTierText(dl, FontTier::CardTitle, u,
                     ImVec2(navX + tabPad, winLo.y + (headerH - lSz.y) * 0.5f), lCol, tabLabels[ti]);
        if (ti == 3 && !liveSessions_.empty()) {
            char cnt[16];
            std::snprintf(cnt, sizeof cnt, "%zu", liveSessions_.size());
            const float bx = navX + tabPad + lSz.x + 6.0f * u;
            const float by = winLo.y + headerH * 0.5f;
            dl->AddCircleFilled(ImVec2(bx + 7.0f * u, by), 7.5f * u, palette::accentEmerald(225), 14);
            const ImVec2 cSz = calcTierText(FontTier::Micro, u, cnt);
            drawTierText(dl, FontTier::Micro, u, ImVec2(bx + 7.0f * u - cSz.x * 0.5f, by - cSz.y * 0.5f),
                         colour(6, 18, 16, 255), cnt);
        }
        navX += tabW[ti] + tabGap;
    }

    // Crisp 1px header bottom divider
    dl->AddLine(ImVec2(winLo.x, winLo.y + headerH), ImVec2(winHi.x, winLo.y + headerH),
                palette::hairline(255), 1.0f);

    // Optional compact status strip (only takes space when a status/error message is set)
    float bodyTopY = winLo.y + headerH + 14.0f * u;
    if (!statusMessage_.empty()) {
        const float toastH = 28.0f * u;
        const ImVec2 tLo(winLo.x + padX, winLo.y + headerH + 8.0f * u);
        const ImVec2 tHi(winHi.x - padX, tLo.y + toastH);
        dl->AddRectFilled(tLo, tHi, statusIsError_ ? colour(78, 22, 26, 210) : colour(14, 52, 46, 200), 6.0f * u);
        dl->AddRect(tLo, tHi, statusIsError_ ? palette::forceRed(190) : palette::accentEmerald(170), 6.0f * u);
        const ImVec2 mSz = calcTierText(FontTier::Body, u, statusMessage_.c_str());
        drawTierText(dl, FontTier::Body, u, ImVec2(tLo.x + 12.0f * u, tLo.y + (toastH - mSz.y) * 0.5f),
                     statusIsError_ ? colour(255, 194, 190, 255) : colour(168, 246, 214, 255),
                     truncateUtf8(FontTier::Body, u, statusMessage_, tHi.x - tLo.x - 24.0f * u).c_str());
        bodyTopY = tHi.y + 10.0f * u;
    }

    // Body content canvas
    const float availW = std::max(280.0f, modalW - padX * 2.0f);
    const float availH = std::max(180.0f, (winHi.y - 16.0f * u) - bodyTopY);
    ImGui::SetCursorScreenPos(ImVec2(winLo.x + padX, bodyTopY));

    switch (static_cast<HubTab>(std::clamp(activeTab_, 0, 3))) {
    case HubTab::FeaturedScenarios:
        drawFeaturedScenariosTab(u, availW, availH);
        break;
    case HubTab::QuickSortieBuilder:
        drawQuickSortieBuilderTab(u, availW, availH);
        break;
    case HubTab::ReplayTheater:
        drawReplayTheaterTab(u, availW, availH);
        break;
    case HubTab::LiveAiSessions:
        drawLiveAiSessionsTab(u, availW, availH);
        break;
    }

    ImGui::End();
    ImGui::PopStyleColor(3);
    ImGui::PopStyleVar(5);
    if (pushedBodyFont) ImGui::PopFont();
}

// =============================================================================
// TAB 1: Featured Scenarios (58% 2-Column Rich Cards | 42% Briefing & 2-D Map)
// =============================================================================

void ScenarioHubGui::drawFeaturedScenariosTab(float u, float availW, float availH) const {
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float colGap = 18.0f * u;
    const float leftW = std::round((availW - colGap) * 0.58f);
    const float rightW = std::max(220.0f, availW - colGap - leftW);

    // --- LEFT 58%: Category Filter Bar + Search + 2-Column Visual Scenario Cards ---
    {
        ImGui::SetCursorScreenPos(origin);
        const float barH = 34.0f * u;
        const float searchW = std::clamp(leftW * 0.30f, 150.0f * u, 260.0f * u);
        const float segW = std::max(220.0f * u, leftW - searchW - 10.0f * u);

        const char* catLabels[4] = {"全部", "中美航母舰载", "超视距空战", "空中加油与特种机"};
        drawSegmentedControl("feat_cat", catLabels, 4, categoryFilter_, segW, barH, u, FontTier::Body);

        // Search box flush right of category bar
        ImGui::SetCursorScreenPos(ImVec2(origin.x + segW + 10.0f * u, origin.y + 2.0f * u));
        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * u);
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * u, 6.0f * u));
        ImGui::PushStyleColor(ImGuiCol_FrameBg, tint(0.032f, 0.055f, 0.098f, 0.96f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(0.133f, 0.196f, 0.298f, 1.0f));
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
        ImGui::SetNextItemWidth(searchW);
        ImGui::InputTextWithHint("##scenario_search", "搜索想定、机型或航母...", searchBuf_, sizeof(searchBuf_));
        ImGui::PopStyleVar(3);
        ImGui::PopStyleColor(2);

        // Filtered indices
        const std::string needle = toLowerAscii(searchBuf_);
        std::vector<int> visibleIdx;
        visibleIdx.reserve(cards_.size());
        for (int i = 0; i < static_cast<int>(cards_.size()); ++i) {
            const auto& c = cards_[static_cast<std::size_t>(i)];
            if (categoryFilter_ > 0 && classifyScenarioBucket(c) != categoryFilter_) continue;
            if (!needle.empty()) {
                bool match = containsIgnoreCase(c.titleZh, needle) ||
                             containsIgnoreCase(c.titleEn, needle) ||
                             containsIgnoreCase(c.subtitle, needle) ||
                             containsIgnoreCase(c.summaryZh, needle) ||
                             containsIgnoreCase(c.locationLabel, needle) ||
                             containsIgnoreCase(c.rosterPreview, needle) ||
                             containsIgnoreCase(c.categoryZh, needle);
                for (const auto& cn : c.carrierNames) {
                    if (containsIgnoreCase(cn, needle)) match = true;
                }
                if (!match) continue;
            }
            visibleIdx.push_back(i);
        }

        const float listTopY = origin.y + barH + 12.0f * u;
        const float listH = std::max(140.0f, availH - (barH + 12.0f * u));
        ImGui::SetCursorScreenPos(ImVec2(origin.x, listTopY));

        if (ImGui::BeginChild("##feat_cards_scroll", ImVec2(leftW, listH), false)) {
            if (visibleIdx.empty()) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                const ImVec2 p = ImGui::GetCursorScreenPos();
                drawTierText(dl, FontTier::Body, u, ImVec2(p.x + 8.0f * u, p.y + 20.0f * u),
                             palette::textMuted(235),
                             cards_.empty() ? "未在 scenarios/ 目录发现有效想定文件（schema: fsim.scenario.v1）"
                                            : "未找到匹配当前筛选条件的想定，请清空搜索或切换分类。");
            } else {
                const float scrollAvailW = ImGui::GetContentRegionAvail().x - 4.0f * u;
                const int cols = (scrollAvailW >= 460.0f * u) ? 2 : 1;
                const float cardGap = 12.0f * u;
                const float cardW = (scrollAvailW - cardGap * static_cast<float>(cols - 1)) / static_cast<float>(cols);
                const float cardH = std::round(170.0f * u);
                const float bannerH = std::round(cardH * 0.44f);
                ImDrawList* dl = ImGui::GetWindowDrawList();

                for (std::size_t vi = 0; vi < visibleIdx.size(); ++vi) {
                    const int idx = visibleIdx[vi];
                    const auto& card = cards_[static_cast<std::size_t>(idx)];
                    const int colIdx = static_cast<int>(vi) % cols;
                    if (colIdx > 0) ImGui::SameLine(0.0f, cardGap);

                    ImGui::PushID(idx);
                    const ImVec2 lo = ImGui::GetCursorScreenPos();
                    const ImVec2 hi(lo.x + cardW, lo.y + cardH);
                    const bool clicked = ImGui::InvisibleButton("##scen_card", ImVec2(cardW, cardH));
                    const bool hov = ImGui::IsItemHovered();
                    const bool dbl = hov && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left);
                    const bool isSel = (idx == selectedIndex_);
                    const bool isRun = (!activeScenarioId_.empty() && activeScenarioId_ == card.id);

                    if (clicked) {
                        selectedIndex_ = idx;
                        launchViewMode_ = (card.recommendedViewMode == "tacview")
                            ? static_cast<int>(ViewMode::Tacview)
                            : static_cast<int>(ViewMode::Realistic);
                        featuredSolarHour_ = static_cast<float>(std::clamp(card.solarLocalHours, 0.0, 23.95));
                    }
                    if (dbl) {
                        pendingHubLaunch_ = HubLaunchRequest{};
                        pendingHubLaunch_.kind = HubLaunchRequest::Kind::ScenarioFile;
                        pendingHubLaunch_.target = card.filePath.string();
                        pendingHubLaunch_.scenarioId = card.id;
                        pendingHubLaunch_.weatherPreset = featuredWeatherCode(weatherIdx_);
                        pendingHubLaunch_.loadoutOverride = loadoutCodeForIndex(loadoutIdx_);
                        pendingHubLaunch_.localSolarHour = static_cast<double>(featuredSolarHour_);
                        pendingHubLaunch_.seaState = card.seaState;
                        pendingHubLaunch_.startInTacview = (launchViewMode_ == static_cast<int>(ViewMode::Tacview));
                        pendingHubLaunch_.recordFsrec = recordFsrec_;
                        hasPendingHubLaunch_ = true;
                        controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
                    }

                    const float rad = 10.0f * u;
                    const ImU32 bgTop = isSel ? colour(22, 38, 64, 248)
                                      : hov   ? colour(20, 32, 54, 246)
                                              : colour(16, 25, 42, 242);
                    const ImU32 bgBot = isSel ? colour(15, 25, 44, 252)
                                      : hov   ? colour(14, 22, 38, 250)
                                              : colour(12, 18, 32, 248);
                    dl->AddRectFilledMultiColor(lo, hi, bgTop, bgTop, bgBot, bgBot);

                    // Vector tactical artwork banner in top 44%
                    drawScenarioBannerArt(dl, ImVec2(lo.x + 1.0f, lo.y + 1.0f),
                                          ImVec2(hi.x - 1.0f, lo.y + bannerH),
                                          scenarioBannerStyle(card), u);

                    // Card border & selected luminous left accent bar
                    const ImU32 bdrCol = isRun ? palette::accentEmerald(235)
                                       : isSel ? palette::accentCyan(230)
                                       : hov   ? palette::hairlineBright(235)
                                               : palette::hairline(225);
                    dl->AddRect(lo, hi, bdrCol, rad, 0, (isSel || isRun ? 1.5f : 1.0f));
                    if (isSel || isRun) {
                        dl->AddRectFilled(ImVec2(lo.x, lo.y + 10.0f * u),
                                          ImVec2(lo.x + 3.5f * u, hi.y - 10.0f * u),
                                          isRun ? palette::accentEmerald(255) : palette::accentCyan(255), 2.0f * u);
                    }

                    // Card Body typography
                    const float tx = lo.x + 13.0f * u;
                    const float bodyMaxW = std::max(60.0f, cardW - 26.0f * u);
                    const float yTitle = lo.y + bannerH + 8.0f * u;
                    const std::string titleTrim = truncateUtf8(FontTier::CardTitle, u, card.titleZh, bodyMaxW);
                    drawTierText(dl, FontTier::CardTitle, u, ImVec2(tx, yTitle),
                                 palette::textPrimary(255), titleTrim.c_str());

                    const float ySum = yTitle + calcTierText(FontTier::CardTitle, u, "A").y + 5.0f * u;
                    const std::string& cardHook = !card.subtitle.empty() ? card.subtitle : card.summaryZh;
                    const std::string sumTrim = truncateUtf8(FontTier::Body, u, cardHook, bodyMaxW);
                    drawTierText(dl, FontTier::Body, u, ImVec2(tx, ySum),
                                 palette::textSecondary(232), sumTrim.c_str());

                    // Bottom force composition & mode footer line (clean typographic metadata, zero bloated badges)
                    const float yMeta = hi.y - 22.0f * u;
                    float mx = tx;
                    auto putMeta = [&](const char* txt, ImU32 col) {
                        drawTierText(dl, FontTier::Micro, u, ImVec2(mx, yMeta), col, txt);
                        mx += calcTierText(FontTier::Micro, u, txt).x + 8.0f * u;
                    };
                    if (card.blueCount > 0u) {
                        char bBuf[24];
                        std::snprintf(bBuf, sizeof bBuf, "蓝方 %zu", card.blueCount);
                        putMeta(bBuf, palette::forceBlue(245));
                    }
                    if (card.redCount > 0u) {
                        char rBuf[24];
                        std::snprintf(rBuf, sizeof rBuf, "红方 %zu", card.redCount);
                        putMeta(rBuf, palette::forceRed(245));
                    }
                    if (card.hasCarriers) {
                        putMeta("航母编队", palette::accentGold(245));
                    }
                    const char* modeHint = (card.recommendedViewMode == "tacview") ? "Tacview" : "写实";
                    const ImVec2 mSz = calcTierText(FontTier::Micro, u, modeHint);
                    drawTierText(dl, FontTier::Micro, u, ImVec2(hi.x - 13.0f * u - mSz.x, yMeta),
                                 card.recommendedViewMode == "tacview" ? palette::accentCyan(220) : palette::textMuted(235),
                                 modeHint);

                    ImGui::PopID();
                    if (colIdx == cols - 1 || vi + 1 == visibleIdx.size()) {
                        ImGui::Dummy(ImVec2(0.0f, cardGap - 6.0f * u));
                    }
                }
            }
        }
        ImGui::EndChild();
    }

    // --- RIGHT 42%: Mission Briefing, Anti-Aliased 2-D Tactical Map & Pre-Launch Bar ---
    {
        const ImVec2 rLo(origin.x + leftW + colGap, origin.y);
        const ImVec2 rHi(rLo.x + rightW, rLo.y + availH);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float rad = 10.0f * u;
        dl->AddRectFilled(rLo, rHi, palette::surfaceElevated(240), rad);
        dl->AddRect(rLo, rHi, palette::hairline(255), rad, 0, 1.0f);

        const bool hasSel = !cards_.empty() && selectedIndex_ >= 0 &&
                            static_cast<std::size_t>(selectedIndex_) < cards_.size();
        if (!hasSel) {
            drawTierText(dl, FontTier::Body, u, ImVec2(rLo.x + 18.0f * u, rLo.y + 24.0f * u),
                         palette::textMuted(235), "请在左侧选择一个想定查看态势简报");
            return;
        }

        const auto& sel = cards_[static_cast<std::size_t>(selectedIndex_)];
        const float pad = 16.0f * u;
        const float innerW = std::max(180.0f, rightW - pad * 2.0f);
        float y = rLo.y + pad;

        // Briefing Title + Location & Duration
        const std::string headTitle = truncateUtf8(FontTier::Header, u, sel.titleZh, innerW);
        drawTierText(dl, FontTier::Header, u, ImVec2(rLo.x + pad, y), palette::textPrimary(255), headTitle.c_str());
        y += calcTierText(FontTier::Header, u, "A").y + 4.0f * u;

        char locBuf[192];
        const std::string& locTag = !sel.locationLabel.empty() ? sel.locationLabel : sel.categoryZh;
        std::snprintf(locBuf, sizeof locBuf, "%s · 时长 %.0fs · %zu 架参演 · %s",
                      locTag.c_str(), sel.durationS, sel.aircraftCount, sel.rosterPreview.c_str());
        drawTierText(dl, FontTier::Micro, u, ImVec2(rLo.x + pad, y), palette::accentCyan(220),
                     truncateUtf8(FontTier::Micro, u, locBuf, innerW).c_str());
        y += calcTierText(FontTier::Micro, u, "A").y + 10.0f * u;

        // Reserve exact bottom budget for summary + controls + CTA so zero overlap occurs at any resolution
        const float ctaH = 44.0f * u;
        const float controlsH = 150.0f * u;
        const float summaryH = 40.0f * u;
        const float bottomReserved = ctaH + controlsH + summaryH + 14.0f * u;
        const float mapH = std::clamp((rHi.y - pad - bottomReserved) - y, 96.0f * u, 285.0f * u);
        drawTacticalMapPreview(dl, ImVec2(rLo.x + pad, y), ImVec2(rLo.x + pad + innerW, y + mapH), sel, u);
        y += mapH + 10.0f * u;

        // Compact mission summary (2 lines max, clean wrapped copy)
        const std::string sumShort = truncateUtf8(FontTier::Body, u, sel.summaryZh, innerW * 1.92f);
        drawTierText(dl, FontTier::Body, u, ImVec2(rLo.x + pad, y), palette::textSecondary(236),
                     sumShort.c_str(), innerW);

        // Anchor pre-launch controls cleanly above CTA with guaranteed breathing room
        const float ctaY = rHi.y - pad - ctaH;
        y = std::max(y + summaryH, ctaY - controlsH - 6.0f * u);

        // Divider above pre-launch tuning controls
        dl->AddLine(ImVec2(rLo.x + pad, y), ImVec2(rLo.x + pad + innerW, y), palette::hairline(200), 1.0f);
        y += 9.0f * u;

        // Lighting preset row
        char sunHdr[64];
        std::snprintf(sunHdr, sizeof sunHdr, "光照时间 (%s) 与气象", formatSolarClock(featuredSolarHour_).c_str());
        drawTierText(dl, FontTier::Micro, u, ImVec2(rLo.x + pad, y), palette::textMuted(240), sunHdr);
        y += calcTierText(FontTier::Micro, u, "A").y + 4.0f * u;

        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad, y));
        int sunPresetIdx = (featuredSolarHour_ < 9.5f) ? 0
                         : (featuredSolarHour_ < 16.0f) ? 1
                         : (featuredSolarHour_ < 19.8f) ? 2 : 3;
        const char* sunLabels[4] = {"06:30 破晓", "14:00 午后", "17:45 黄昏", "21:30 夜间"};
        static constexpr float kSunHours[4] = {6.5f, 14.0f, 17.75f, 21.5f};
        if (drawSegmentedControl("feat_sun", sunLabels, 4, sunPresetIdx, innerW, 27.0f * u, u, FontTier::Micro)) {
            featuredSolarHour_ = kSunHours[sunPresetIdx];
        }

        // Weather preset segmented bar
        const char* wxLabels[5] = {"跟随想定", "晴空", "少云", "多云", "阴雨"};
        drawSegmentedControl("feat_wx", wxLabels, 5, weatherIdx_, innerW, 27.0f * u, u, FontTier::Micro);

        // View mode toggle + Record .fsrec toggle on one clean row
        const float rowY = ImGui::GetCursorScreenPos().y;
        const float vmW = innerW * 0.68f;
        const char* vmLabels[2] = {"写实视觉", "Tacview 3D 态势"};
        drawSegmentedControl("feat_vm", vmLabels, 2, launchViewMode_, vmW, 29.0f * u, u, FontTier::Body);

        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad + vmW + 10.0f * u, rowY + 3.0f * u));
        ImGui::Checkbox("录制 .fsrec##feat_rec", &recordFsrec_);

        // Primary CTA pinned at bottom of Right Pane
        const bool hasActive = !activeScenarioId_.empty();
        const float restartW = hasActive ? 116.0f * u : 0.0f;
        const float mainCtaW = hasActive ? (innerW - restartW - 8.0f * u) : innerW;

        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad, ctaY));
        if (drawPrimaryCtaButton("##feat_launch_cta", "立即进入仿真", mainCtaW, ctaH, u, true)) {
            pendingHubLaunch_ = HubLaunchRequest{};
            pendingHubLaunch_.kind = HubLaunchRequest::Kind::ScenarioFile;
            pendingHubLaunch_.target = sel.filePath.string();
            pendingHubLaunch_.scenarioId = sel.id;
            pendingHubLaunch_.weatherPreset = featuredWeatherCode(weatherIdx_);
            pendingHubLaunch_.loadoutOverride = loadoutCodeForIndex(loadoutIdx_);
            pendingHubLaunch_.localSolarHour = static_cast<double>(featuredSolarHour_);
            pendingHubLaunch_.seaState = sel.seaState;
            pendingHubLaunch_.startInTacview = (launchViewMode_ == static_cast<int>(ViewMode::Tacview));
            pendingHubLaunch_.recordFsrec = recordFsrec_;
            pendingHubLaunch_.restartCurrent = false;
            hasPendingHubLaunch_ = true;
            controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
        }

        if (hasActive) {
            const float rx = rLo.x + pad + mainCtaW + 8.0f * u;
            ImGui::SetCursorScreenPos(ImVec2(rx, ctaY));
            if (ImGui::InvisibleButton("##feat_restart_btn", ImVec2(restartW, ctaH))) {
                pendingHubLaunch_ = HubLaunchRequest{};
                pendingHubLaunch_.kind = HubLaunchRequest::Kind::ScenarioFile;
                pendingHubLaunch_.scenarioId = activeScenarioId_;
                pendingHubLaunch_.target = sel.filePath.string();
                for (const auto& c : cards_) {
                    if (c.id == activeScenarioId_) {
                        pendingHubLaunch_.target = c.filePath.string();
                        break;
                    }
                }
                pendingHubLaunch_.weatherPreset = featuredWeatherCode(weatherIdx_);
                pendingHubLaunch_.loadoutOverride = loadoutCodeForIndex(loadoutIdx_);
                pendingHubLaunch_.localSolarHour = static_cast<double>(featuredSolarHour_);
                pendingHubLaunch_.seaState = sel.seaState;
                pendingHubLaunch_.startInTacview = (launchViewMode_ == static_cast<int>(ViewMode::Tacview));
                pendingHubLaunch_.recordFsrec = recordFsrec_;
                pendingHubLaunch_.restartCurrent = true;
                hasPendingHubLaunch_ = true;
                controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
            }
            const bool hov = ImGui::IsItemHovered();
            dl->AddRectFilled(ImVec2(rx, ctaY), ImVec2(rx + restartW, ctaY + ctaH),
                              hov ? colour(255, 255, 255, 22) : colour(255, 255, 255, 10), 8.0f * u);
            dl->AddRect(ImVec2(rx, ctaY), ImVec2(rx + restartW, ctaY + ctaH),
                        hov ? palette::hairlineBright(220) : palette::hairline(200), 8.0f * u);
            const ImVec2 tSz = calcTierText(FontTier::Body, u, "重新开始");
            drawTierText(dl, FontTier::Body, u, ImVec2(rx + (restartW - tSz.x) * 0.5f, ctaY + (ctaH - tSz.y) * 0.5f),
                         hov ? palette::textPrimary(255) : palette::textSecondary(245), "重新开始");
        }
    }
}

// =============================================================================
// TAB 2: Quick Sortie & Carrier Builder (Zero CLI / Zero JSON — 3 Visual Steps)
// =============================================================================

void ScenarioHubGui::drawQuickSortieBuilderTab(float u, float availW, float availH) const {
    syncBuilderCompatibility();

    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float colGap = 18.0f * u;
    const float leftW = std::round((availW - colGap) * 0.69f);
    const float rightW = std::max(240.0f, availW - colGap - leftW);
    const auto& curTheater = kTheaters[builderTheaterIdx_];
    const auto& curAircraft = kAircraftCatalog[builderAircraftIdx_];

    // --- LEFT 69%: Step 1 (Carriers & Theaters) + Step 2 (Aircraft Fleet & Training Action) ---
    ImGui::SetCursorScreenPos(origin);
    if (ImGui::BeginChild("##builder_steps_scroll", ImVec2(leftW, availH), false)) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float cw = ImGui::GetContentRegionAvail().x - 6.0f * u;

        // STEP 1 HEADER
        {
            const ImVec2 hp = ImGui::GetCursorScreenPos();
            drawTierText(dl, FontTier::Header, u, hp, palette::textPrimary(255), "步骤 1 · 选择战区与中美全型号航母");
            const float hH = calcTierText(FontTier::Header, u, "A").y;
            ImGui::Dummy(ImVec2(cw, hH + 6.0f * u));
        }

        // 4x2 Carrier & Theater Planform Cards
        {
            const int cols = (cw >= 640.0f * u) ? 4 : 2;
            const float gap = 10.0f * u;
            const float cardW = (cw - gap * static_cast<float>(cols - 1)) / static_cast<float>(cols);
            const float cardH = std::round(108.0f * u);
            const float artH = std::round(50.0f * u);

            for (int i = 0; i < kTheaterCount; ++i) {
                const auto& th = kTheaters[i];
                const int col = i % cols;
                if (col > 0) ImGui::SameLine(0.0f, gap);

                ImGui::PushID(100 + i);
                const ImVec2 lo = ImGui::GetCursorScreenPos();
                const ImVec2 hi(lo.x + cardW, lo.y + cardH);
                if (ImGui::InvisibleButton("##th_card", ImVec2(cardW, cardH))) {
                    builderTheaterIdx_ = i;
                    syncBuilderCompatibility();
                }
                const bool hov = ImGui::IsItemHovered();
                const bool sel = (builderTheaterIdx_ == i);
                const float rad = 8.0f * u;

                dl->AddRectFilled(lo, hi, sel ? colour(20, 42, 72, 248) : hov ? palette::surfaceHover(244) : palette::surfaceElevated(240), rad);
                drawTheaterPlanform(dl, ImVec2(lo.x + 1.0f, lo.y + 1.0f), ImVec2(hi.x - 1.0f, lo.y + artH), th, sel, u);
                dl->AddRect(lo, hi, sel ? palette::accentCyan(240) : hov ? palette::hairlineBright(220) : palette::hairline(225),
                            rad, 0, sel ? 1.6f : 1.0f);

                const float tx = lo.x + 9.0f * u;
                const float maxTw = cardW - 18.0f * u;
                const float yT = lo.y + artH + 7.0f * u;
                drawTierText(dl, FontTier::Body, u, ImVec2(tx, yT),
                             sel ? palette::textPrimary(255) : colour(224, 236, 250, 248),
                             truncateUtf8(FontTier::Body, u, th.titleZh, maxTw).c_str());
                const float yS = yT + calcTierText(FontTier::Body, u, "A").y + 4.0f * u;
                drawTierText(dl, FontTier::Micro, u, ImVec2(tx, yS),
                             sel ? palette::accentCyan(230) : palette::textMuted(235),
                             truncateUtf8(FontTier::Micro, u, th.specsZh, maxTw).c_str());

                ImGui::PopID();
                if (col == cols - 1 || i + 1 == kTheaterCount) {
                    ImGui::Dummy(ImVec2(0.0f, gap - 6.0f * u));
                }
            }
        }

        ImGui::Dummy(ImVec2(0.0f, 8.0f * u));

        // STEP 2 HEADER
        {
            const ImVec2 hp = ImGui::GetCursorScreenPos();
            drawTierText(dl, FontTier::Header, u, hp, palette::textPrimary(255), "步骤 2 · 选择主驾机型与训练科目");
            const float hH = calcTierText(FontTier::Header, u, "A").y;
            ImGui::Dummy(ImVec2(cw, hH + 6.0f * u));
        }

        // 14 Fleet Aircraft Grid (compact crisp cards with silhouette icon + hardware capability line)
        {
            const int cols = (cw >= 780.0f * u) ? 5 : (cw >= 520.0f * u) ? 4 : 3;
            const float gap = 8.0f * u;
            const float cardW = (cw - gap * static_cast<float>(cols - 1)) / static_cast<float>(cols);
            const float cardH = std::round(56.0f * u);

            for (int i = 0; i < kAircraftCount; ++i) {
                const auto& ac = kAircraftCatalog[i];
                const int col = i % cols;
                if (col > 0) ImGui::SameLine(0.0f, gap);

                ImGui::PushID(200 + i);
                const ImVec2 lo = ImGui::GetCursorScreenPos();
                const ImVec2 hi(lo.x + cardW, lo.y + cardH);
                if (ImGui::InvisibleButton("##ac_card", ImVec2(cardW, cardH))) {
                    builderAircraftIdx_ = i;
                    syncBuilderCompatibility();
                }
                const bool hov = ImGui::IsItemHovered();
                const bool sel = (builderAircraftIdx_ == i);
                const float rad = 7.0f * u;

                dl->AddRectFilled(lo, hi,
                                  sel ? colour(20, 48, 80, 248) : hov ? palette::surfaceHover(242) : palette::surfaceElevated(236),
                                  rad);
                dl->AddRect(lo, hi,
                            sel ? palette::accentCyan(240) : hov ? palette::hairlineBright(210) : palette::hairline(215),
                            rad, 0, sel ? 1.5f : 1.0f);

                const ImU32 icFg = sel ? palette::textPrimary(255) : colour(200, 218, 240, 240);
                const ImU32 icAcc = ac.carrierCapable ? palette::accentGold(245)
                                  : ac.isTanker       ? palette::accentEmerald(245)
                                                      : palette::accentCyan(235);
                drawAircraftCategoryIcon(dl, lo.x + 18.0f * u, lo.y + cardH * 0.5f, 8.5f * u, ac, icFg, icAcc, u);

                const float tx = lo.x + 33.0f * u;
                const float maxTw = std::max(40.0f, cardW - 40.0f * u);
                const float yN = lo.y + 9.0f * u;
                drawTierText(dl, FontTier::Body, u, ImVec2(tx, yN),
                             sel ? palette::textPrimary(255) : colour(226, 236, 248, 245),
                             truncateUtf8(FontTier::Body, u, ac.nameZh, maxTw).c_str());
                const float yB = yN + calcTierText(FontTier::Body, u, "A").y + 3.0f * u;
                const ImU32 badgeCol = ac.carrierCapable ? palette::accentGold(225)
                                     : ac.isTanker       ? palette::accentEmerald(225)
                                                         : palette::textMuted(235);
                drawTierText(dl, FontTier::Micro, u, ImVec2(tx, yB), badgeCol,
                             truncateUtf8(FontTier::Micro, u, ac.badgeZh, maxTw).c_str());

                ImGui::PopID();
                if (col == cols - 1 || i + 1 == kAircraftCount) {
                    ImGui::Dummy(ImVec2(0.0f, gap - 6.0f * u));
                }
            }
        }

        ImGui::Dummy(ImVec2(0.0f, 6.0f * u));

        // Training Action Pills (6 actions with auto-guard visual feedback)
        {
            const ImVec2 lp = ImGui::GetCursorScreenPos();
            drawTierText(dl, FontTier::Micro, u, lp, palette::textMuted(240), "选择训练科目");
            ImGui::Dummy(ImVec2(cw, calcTierText(FontTier::Micro, u, "A").y + 4.0f * u));

            const int cols = 3;
            const float gap = 8.0f * u;
            const float pillW = (cw - gap * 2.0f) / 3.0f;
            const float pillH = std::round(34.0f * u);

            for (int ai = 0; ai < kActionCount; ++ai) {
                const int col = ai % cols;
                if (col > 0) ImGui::SameLine(0.0f, gap);

                std::string why;
                const bool compat = isActionCompatible(curTheater, curAircraft, ai, &why);
                const bool sel = (builderActionIdx_ == ai);
                const char* lbl = dynamicActionLabel(curTheater, curAircraft, ai);

                ImGui::PushID(300 + ai);
                const ImVec2 lo = ImGui::GetCursorScreenPos();
                const ImVec2 hi(lo.x + pillW, lo.y + pillH);
                if (ImGui::InvisibleButton("##act_pill", ImVec2(pillW, pillH)) && compat) {
                    builderActionIdx_ = ai;
                    builderGuardNotice_.clear();
                }
                const bool hov = ImGui::IsItemHovered();
                const float rad = 7.0f * u;

                const ImU32 bg = !compat ? colour(14, 20, 32, 165)
                               : sel     ? colour(20, 74, 114, 245)
                               : hov     ? colour(26, 44, 72, 240)
                                         : palette::surfaceInset(240);
                const ImU32 bdr = !compat ? colour(36, 48, 66, 130)
                                : sel     ? palette::accentCyan(245)
                                : hov     ? palette::hairlineBright(220)
                                          : palette::hairline(225);
                dl->AddRectFilled(lo, hi, bg, rad);
                dl->AddRect(lo, hi, bdr, rad, 0, sel ? 1.4f : 1.0f);

                const ImU32 fg = !compat ? colour(96, 112, 136, 175)
                               : sel     ? palette::textPrimary(255)
                                         : colour(210, 224, 242, 240);
                const ImVec2 tSz = calcTierText(FontTier::Body, u, lbl);
                drawTierText(dl, FontTier::Body, u,
                             ImVec2(lo.x + (pillW - tSz.x) * 0.5f, lo.y + (pillH - tSz.y) * 0.5f), fg, lbl);

                if (hov && !compat && !why.empty()) {
                    ImGui::SetTooltip("%s", why.c_str());
                }
                ImGui::PopID();
                if (col == cols - 1 || ai + 1 == kActionCount) {
                    ImGui::Dummy(ImVec2(0.0f, gap - 6.0f * u));
                }
            }

            if (!builderGuardNotice_.empty()) {
                const ImVec2 gp = ImGui::GetCursorScreenPos();
                const float gh = 26.0f * u;
                dl->AddRectFilled(gp, ImVec2(gp.x + cw, gp.y + gh), colour(62, 46, 16, 190), 6.0f * u);
                dl->AddRect(gp, ImVec2(gp.x + cw, gp.y + gh), palette::accentGold(165), 6.0f * u);
                const ImVec2 gSz = calcTierText(FontTier::Micro, u, builderGuardNotice_.c_str());
                drawTierText(dl, FontTier::Micro, u, ImVec2(gp.x + 10.0f * u, gp.y + (gh - gSz.y) * 0.5f),
                             palette::accentGold(250), builderGuardNotice_.c_str());
                ImGui::Dummy(ImVec2(cw, gh + 4.0f * u));
            }
        }
    }
    ImGui::EndChild();

    // --- RIGHT 31%: Step 3 (Live Preview, Lighting, Weather, Sea State & Primary Launch CTA) ---
    {
        const ImVec2 rLo(origin.x + leftW + colGap, origin.y);
        const ImVec2 rHi(rLo.x + rightW, rLo.y + availH);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float rad = 10.0f * u;
        dl->AddRectFilled(rLo, rHi, palette::surfaceElevated(240), rad);
        dl->AddRect(rLo, rHi, palette::hairline(255), rad, 0, 1.0f);

        const float pad = 16.0f * u;
        const float innerW = std::max(180.0f, rightW - pad * 2.0f);
        float y = rLo.y + pad;

        drawTierText(dl, FontTier::Header, u, ImVec2(rLo.x + pad, y), palette::textPrimary(255), "步骤 3 · 环境光照与出击");
        y += calcTierText(FontTier::Header, u, "A").y + 10.0f * u;

        // Live Sortie Schematic Preview (scales gracefully up on 4K displays)
        const float prevH = std::clamp(availH * 0.27f, 102.0f * u, 215.0f * u);
        drawCustomSortiePreview(dl, ImVec2(rLo.x + pad, y), ImVec2(rLo.x + pad + innerW, y + prevH),
                                curTheater, curAircraft, builderActionIdx_, builderSolarHour_, builderSeaState_, u);
        y += prevH + 12.0f * u;

        // 4 Vector-Icon Lighting Presets (2x2 clean grid)
        drawTierText(dl, FontTier::Micro, u, ImVec2(rLo.x + pad, y), palette::textMuted(240), "光照时段预设");
        y += calcTierText(FontTier::Micro, u, "A").y + 5.0f * u;

        struct LightPreset { const char* timeStr; const char* nameZh; float hours; ImU32 tintCol; };
        const LightPreset lPresets[4] = {
            {"06:30", "破晓",     6.5f,  colour(255, 178, 120, 255)},
            {"14:00", "晴朗午后", 14.0f, colour(255, 224, 118, 255)},
            {"17:45", "黄金黄昏", 17.75f, colour(255, 148, 72, 255)},
            {"21:30", "夜间航母", 21.5f, colour(156, 198, 255, 255)},
        };
        const float lpGap = 7.0f * u;
        const float lpW = (innerW - lpGap) * 0.5f;
        const float lpH = 38.0f * u;
        for (int li = 0; li < 4; ++li) {
            const float lx = rLo.x + pad + static_cast<float>(li % 2) * (lpW + lpGap);
            const float ly = y + static_cast<float>(li / 2) * (lpH + lpGap);
            ImGui::SetCursorScreenPos(ImVec2(lx, ly));
            char lid[32];
            std::snprintf(lid, sizeof lid, "##bld_light_%d", li);
            if (ImGui::InvisibleButton(lid, ImVec2(lpW, lpH))) {
                builderSolarHour_ = lPresets[li].hours;
            }
            const bool hov = ImGui::IsItemHovered();
            const bool act = std::abs(builderSolarHour_ - lPresets[li].hours) < 0.4f;
            dl->AddRectFilled(ImVec2(lx, ly), ImVec2(lx + lpW, ly + lpH),
                              act ? colour(22, 64, 102, 245) : hov ? palette::surfaceHover(240) : palette::surfaceInset(240),
                              7.0f * u);
            dl->AddRect(ImVec2(lx, ly), ImVec2(lx + lpW, ly + lpH),
                        act ? palette::accentCyan(235) : palette::hairline(225), 7.0f * u, 0, act ? 1.4f : 1.0f);
            drawTimeVectorIcon(dl, lx + 17.0f * u, ly + lpH * 0.5f, 7.2f * u, li, lPresets[li].tintCol, u);
            drawTierText(dl, FontTier::Body, u, ImVec2(lx + 31.0f * u, ly + 4.0f * u),
                         act ? palette::textPrimary(255) : colour(216, 228, 244, 245), lPresets[li].nameZh);
            drawTierText(dl, FontTier::Micro, u, ImVec2(lx + 31.0f * u, ly + 21.0f * u),
                         palette::textMuted(235), lPresets[li].timeStr);
        }
        y += lpH * 2.0f + lpGap + 10.0f * u;

        // Fine 00:00 - 24:00 Solar Slider (bespoke obsidian-cyan styling)
        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5.0f * u);
        ImGui::PushStyleVar(ImGuiStyleVar_GrabRounding, 4.0f * u);
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_FrameBg, tint(0.032f, 0.055f, 0.098f, 0.96f));
        ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, tint(0.055f, 0.092f, 0.155f, 0.98f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(0.133f, 0.196f, 0.298f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_SliderGrab, tint(0.22f, 0.74f, 0.97f, 0.96f));
        ImGui::PushStyleColor(ImGuiCol_SliderGrabActive, tint(0.45f, 0.85f, 1.00f, 1.0f));

        char solLabel[48];
        std::snprintf(solLabel, sizeof solLabel, "当地太阳时  %s", formatSolarClock(builderSolarHour_).c_str());
        drawTierText(dl, FontTier::Micro, u, ImVec2(rLo.x + pad, y), palette::textSecondary(235), solLabel);
        y += calcTierText(FontTier::Micro, u, "A").y + 4.0f * u;
        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad, y));
        ImGui::SetNextItemWidth(innerW);
        ImGui::SliderFloat("##bld_solar_slider", &builderSolarHour_, 0.0f, 23.95f, "");
        y = ImGui::GetCursorScreenPos().y + 6.0f * u;

        // Weather Pills
        drawTierText(dl, FontTier::Micro, u, ImVec2(rLo.x + pad, y), palette::textMuted(240), "云量与天气");
        y += calcTierText(FontTier::Micro, u, "A").y + 4.0f * u;
        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad, y));
        const char* wxLabels[4] = {"晴空", "少云", "多云", "阴雨"};
        drawSegmentedControl("bld_wx", wxLabels, 4, builderWeatherIdx_, innerW, 28.0f * u, u, FontTier::Body);
        y = ImGui::GetCursorScreenPos().y + 4.0f * u;

        // Sea State 0-6 Slider
        char seaHdr[64];
        std::snprintf(seaHdr, sizeof seaHdr, "海况风浪  ·  %s", seaStateDescriptorZh(builderSeaState_));
        drawTierText(dl, FontTier::Micro, u, ImVec2(rLo.x + pad, y), palette::textSecondary(235), seaHdr);
        y += calcTierText(FontTier::Micro, u, "A").y + 4.0f * u;
        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad, y));
        ImGui::SetNextItemWidth(innerW);
        ImGui::SliderInt("##bld_sea_slider", &builderSeaState_, 0, 6, "");
        y = ImGui::GetCursorScreenPos().y + 6.0f * u;

        ImGui::PopStyleColor(5);
        ImGui::PopStyleVar(3);

        // View mode + record toggle
        int bVm = builderTacview_ ? 1 : 0;
        const char* vmLbl[2] = {"写实视觉", "Tacview 3D"};
        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad, y));
        if (drawSegmentedControl("bld_vm", vmLbl, 2, bVm, innerW, 28.0f * u, u, FontTier::Micro)) {
            builderTacview_ = (bVm == 1);
        }
        y = ImGui::GetCursorScreenPos().y + 6.0f * u;

        // Big Glowing Primary Launch CTA pinned to bottom
        const float ctaH = 46.0f * u;
        const float ctaY = rHi.y - pad - ctaH;

        // Clean Sortie Confirmation Receipt when vertical headroom permits
        if (ctaY - y >= 62.0f * u) {
            const float boxH = std::min(74.0f * u, ctaY - y - 10.0f * u);
            const ImVec2 bLo(rLo.x + pad, ctaY - boxH - 10.0f * u);
            const ImVec2 bHi(rLo.x + pad + innerW, ctaY - 10.0f * u);
            dl->AddRectFilled(bLo, bHi, palette::surfaceInset(230), 7.0f * u);
            dl->AddRect(bLo, bHi, palette::hairline(225), 7.0f * u);
            char line1[128], line2[128];
            std::snprintf(line1, sizeof line1, "%s  ·  %s", curTheater.titleZh, curAircraft.nameZh);
            std::snprintf(line2, sizeof line2, "科目：%s · %s · %s",
                          dynamicActionLabel(curTheater, curAircraft, builderActionIdx_),
                          formatSolarClock(builderSolarHour_).c_str(),
                          wxLabels[std::clamp(builderWeatherIdx_, 0, 3)]);
            drawTierText(dl, FontTier::Body, u, ImVec2(bLo.x + 11.0f * u, bLo.y + 10.0f * u),
                         palette::textPrimary(245), truncateUtf8(FontTier::Body, u, line1, innerW - 22.0f * u).c_str());
            drawTierText(dl, FontTier::Micro, u, ImVec2(bLo.x + 11.0f * u, bLo.y + 34.0f * u),
                         palette::accentCyan(225), truncateUtf8(FontTier::Micro, u, line2, innerW - 22.0f * u).c_str());
        }
        ImGui::SetCursorScreenPos(ImVec2(rLo.x + pad, ctaY));
        if (drawPrimaryCtaButton("##bld_launch_cta", "立即生成并出击", innerW, ctaH, u, true)) {
            std::string resolvedAction = kActions[builderActionIdx_].id;
            if (curTheater.isAirbase) {
                if (builderActionIdx_ == 0) resolvedAction = "runway_takeoff";
                else if (builderActionIdx_ == 1) resolvedAction = "runway_approach";
            }
            pendingHubLaunch_ = HubLaunchRequest{};
            pendingHubLaunch_.kind = HubLaunchRequest::Kind::CustomSortie;
            pendingHubLaunch_.theaterId = curTheater.id;
            pendingHubLaunch_.aircraftType = std::string("jsbsim:") + curAircraft.id;
            pendingHubLaunch_.actionId = resolvedAction;
            pendingHubLaunch_.target = std::string(curTheater.id) + ":" + curAircraft.id + ":" + resolvedAction;
            pendingHubLaunch_.localSolarHour = static_cast<double>(builderSolarHour_);
            pendingHubLaunch_.weatherPreset = builderWeatherCode(builderWeatherIdx_);
            pendingHubLaunch_.seaState = builderSeaState_;
            pendingHubLaunch_.startInTacview = builderTacview_;
            pendingHubLaunch_.recordFsrec = builderRecordFsrec_;
            hasPendingHubLaunch_ = true;
            controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
        }
    }
}

// =============================================================================
// TAB 3: Replay Theater (Built-In .fsrec Player & 1-Click Chapter Jump Chips)
// =============================================================================

void ScenarioHubGui::drawReplayTheaterTab(float u, float availW, float availH) const {
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();

    // Compact top playback preference strip
    const float topStripH = 34.0f * u;
    drawTierText(dl, FontTier::Body, u, ImVec2(origin.x, origin.y + 6.0f * u),
                 palette::textSecondary(240),
                 "点击任意录像的章节标签，立即加载 .fsrec、精准跳转至高光时刻并切换最佳机位视角");

    const float vmW = 210.0f * u;
    int rVm = replayStartTacview_ ? 1 : 0;
    const char* vmLabels[2] = {"写实回放", "Tacview 回放"};
    ImGui::SetCursorScreenPos(ImVec2(origin.x + availW - vmW, origin.y + 2.0f * u));
    if (drawSegmentedControl("rep_vm", vmLabels, 2, rVm, vmW, 28.0f * u, u, FontTier::Micro)) {
        replayStartTacview_ = (rVm == 1);
    }

    const float listTopY = origin.y + topStripH + 10.0f * u;
    const float listH = std::max(140.0f, availH - topStripH - 10.0f * u);
    ImGui::SetCursorScreenPos(ImVec2(origin.x, listTopY));

    if (ImGui::BeginChild("##replay_theater_scroll", ImVec2(availW, listH), false)) {
        ImDrawList* rdl = ImGui::GetWindowDrawList();
        const float cw = ImGui::GetContentRegionAvail().x - 4.0f * u;
        const int cols = (cw >= 780.0f * u) ? 2 : 1;
        const float gap = 14.0f * u;
        const float cardW = (cw - gap * static_cast<float>(cols - 1)) / static_cast<float>(cols);
        const float cardH = std::round(248.0f * u);
        const float bannerH = std::round(82.0f * u);

        for (std::size_t ri = 0; ri < replays_.size(); ++ri) {
            const auto& entry = replays_[ri];
            const int col = static_cast<int>(ri) % cols;
            if (col > 0) ImGui::SameLine(0.0f, gap);

            ImGui::PushID(400 + static_cast<int>(ri));
            const ImVec2 lo = ImGui::GetCursorScreenPos();
            const ImVec2 hi(lo.x + cardW, lo.y + cardH);
            const float rad = 10.0f * u;

            // Card container surface
            rdl->AddRectFilledMultiColor(lo, hi,
                                         colour(17, 27, 46, 246), colour(17, 27, 46, 246),
                                         colour(12, 19, 34, 250), colour(12, 19, 34, 250));
            drawScenarioBannerArt(rdl, ImVec2(lo.x + 1.0f, lo.y + 1.0f),
                                  ImVec2(hi.x - 1.0f, lo.y + bannerH), entry.artStyle, u);
            rdl->AddRect(lo, hi, entry.available ? palette::hairlineBright(200) : palette::hairline(190), rad, 0, 1.0f);

            // Top-right file status & size inside banner
            {
                char statBuf[64];
                if (entry.available) {
                    std::snprintf(statBuf, sizeof statBuf, "%s%s",
                                  formatFileSize(entry.fileSizeBytes).c_str(),
                                  entry.hasCarriersSidecar ? " · 航母轨迹" : "");
                } else {
                    std::snprintf(statBuf, sizeof statBuf, "未检测到本地录像");
                }
                const ImVec2 sSz = calcTierText(FontTier::Micro, u, statBuf);
                const float sx = hi.x - 12.0f * u - sSz.x;
                const float sy = lo.y + 8.0f * u;
                rdl->AddRectFilled(ImVec2(sx - 6.0f * u, sy - 2.0f * u),
                                   ImVec2(sx + sSz.x + 6.0f * u, sy + sSz.y + 2.0f * u),
                                   colour(8, 14, 26, 200), 4.0f * u);
                drawTierText(rdl, FontTier::Micro, u, ImVec2(sx, sy),
                             entry.available ? palette::accentEmerald(240) : palette::accentGold(225), statBuf);
            }

            // Title & Subtitle + "从头播放" compact CTA on top-right of card body
            const float pad = 14.0f * u;
            const float playBtnW = 94.0f * u;
            const float playBtnH = 30.0f * u;
            const float titleMaxW = std::max(100.0f, cardW - pad * 2.0f - playBtnW - 10.0f * u);
            const float yTitle = lo.y + bannerH + 9.0f * u;

            drawTierText(rdl, FontTier::CardTitle, u, ImVec2(lo.x + pad, yTitle),
                         palette::textPrimary(255),
                         truncateUtf8(FontTier::CardTitle, u, entry.titleZh, titleMaxW).c_str());

            const float ySub = yTitle + calcTierText(FontTier::CardTitle, u, "A").y + 4.0f * u;
            drawTierText(rdl, FontTier::Body, u, ImVec2(lo.x + pad, ySub),
                         palette::textSecondary(232),
                         truncateUtf8(FontTier::Body, u, entry.subtitleZh, cardW - pad * 2.0f).c_str());

            // "从头播放" button
            const float pbx = hi.x - pad - playBtnW;
            const float pby = yTitle - 2.0f * u;
            ImGui::SetCursorScreenPos(ImVec2(pbx, pby));
            if (ImGui::InvisibleButton("##rep_play_start", ImVec2(playBtnW, playBtnH))) {
                pendingHubLaunch_ = HubLaunchRequest{};
                pendingHubLaunch_.kind = HubLaunchRequest::Kind::ReplayFile;
                pendingHubLaunch_.target = entry.filePath.string();
                pendingHubLaunch_.seekTimeS = -1.0;
                pendingHubLaunch_.followSlot = -1;
                pendingHubLaunch_.localSolarHour = static_cast<double>(replaySolarHour_);
                pendingHubLaunch_.startInTacview = replayStartTacview_;
                hasPendingHubLaunch_ = true;
                controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
            }
            {
                const bool hov = ImGui::IsItemHovered();
                rdl->AddRectFilled(ImVec2(pbx, pby), ImVec2(pbx + playBtnW, pby + playBtnH),
                                   hov ? colour(22, 134, 192, 248) : colour(18, 92, 138, 232), 6.0f * u);
                rdl->AddRect(ImVec2(pbx, pby), ImVec2(pbx + playBtnW, pby + playBtnH),
                             palette::accentCyan(hov ? 255 : 195), 6.0f * u);
                drawPlayTriangle(rdl, pbx + 11.0f * u, pby + playBtnH * 0.5f, 6.5f * u, 7.5f * u, palette::textPrimary(255));
                const ImVec2 psSz = calcTierText(FontTier::Micro, u, "从头播放");
                drawTierText(rdl, FontTier::Micro, u,
                             ImVec2(pbx + 22.0f * u, pby + (playBtnH - psSz.y) * 0.5f),
                             palette::textPrimary(255), "从头播放");
            }

            // Clickable Chapter Jump Chips (wrapping cleanly across 2 rows inside bottom half of card)
            const float chipStartY = ySub + calcTierText(FontTier::Body, u, "A").y + 10.0f * u;
            rdl->AddLine(ImVec2(lo.x + pad, chipStartY - 4.0f * u), ImVec2(hi.x - pad, chipStartY - 4.0f * u),
                         palette::hairline(165), 1.0f);

            if (entry.chapters.empty()) {
                drawTierText(rdl, FontTier::Micro, u, ImVec2(lo.x + pad, chipStartY + 6.0f * u),
                             palette::textMuted(230), "点击上方「从头播放」进入交互式复盘时间轴");
            } else {
                float cx = lo.x + pad;
                float cy = chipStartY + 4.0f * u;
                const float chipH = 27.0f * u;
                const float chipGap = 6.0f * u;
                const float maxRowX = hi.x - pad;

                for (std::size_t ci = 0; ci < entry.chapters.size(); ++ci) {
                    const auto& ch = entry.chapters[ci];
                    char chipTxt[96];
                    std::snprintf(chipTxt, sizeof chipTxt, "%04.1fs %s", ch.simTimeS, ch.label.c_str());
                    const ImVec2 tSz = calcTierText(FontTier::Micro, u, chipTxt);
                    const float chipW = std::min(maxRowX - (lo.x + pad), tSz.x + 26.0f * u);

                    if (cx > lo.x + pad + 1.0f && cx + chipW > maxRowX) {
                        cx = lo.x + pad;
                        cy += chipH + chipGap;
                    }
                    if (cy + chipH > hi.y - 6.0f * u) break;

                    ImGui::SetCursorScreenPos(ImVec2(cx, cy));
                    char cid[32];
                    std::snprintf(cid, sizeof cid, "##rep_ch_%zu", ci);
                    if (ImGui::InvisibleButton(cid, ImVec2(chipW, chipH))) {
                        pendingHubLaunch_ = HubLaunchRequest{};
                        pendingHubLaunch_.kind = HubLaunchRequest::Kind::ReplayFile;
                        pendingHubLaunch_.target = entry.filePath.string();
                        pendingHubLaunch_.seekTimeS = ch.simTimeS;
                        pendingHubLaunch_.followSlot = ch.followSlot;
                        pendingHubLaunch_.cameraDistM = ch.cameraDistM;
                        pendingHubLaunch_.cameraAzDeg = ch.cameraAzDeg;
                        pendingHubLaunch_.cameraElDeg = ch.cameraElDeg;
                        pendingHubLaunch_.localSolarHour = static_cast<double>(replaySolarHour_);
                        pendingHubLaunch_.startInTacview = replayStartTacview_;
                        hasPendingHubLaunch_ = true;
                        controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
                    }
                    const bool hov = ImGui::IsItemHovered();
                    rdl->AddRectFilled(ImVec2(cx, cy), ImVec2(cx + chipW, cy + chipH),
                                       hov ? colour(22, 68, 108, 244) : palette::surfaceInset(242), chipH * 0.5f);
                    rdl->AddRect(ImVec2(cx, cy), ImVec2(cx + chipW, cy + chipH),
                                 hov ? palette::accentCyan(245) : palette::hairlineBright(175), chipH * 0.5f);
                    drawPlayTriangle(rdl, cx + 9.0f * u, cy + chipH * 0.5f, 5.5f * u, 6.8f * u,
                                     hov ? palette::accentGold(255) : palette::accentCyan(230));
                    drawTierText(rdl, FontTier::Micro, u, ImVec2(cx + 18.0f * u, cy + (chipH - tSz.y) * 0.5f),
                                 hov ? palette::textPrimary(255) : colour(208, 224, 242, 245),
                                 truncateUtf8(FontTier::Micro, u, chipTxt, chipW - 24.0f * u).c_str());

                    if (hov && !ch.detail.empty()) {
                        ImGui::SetTooltip("%s", ch.detail.c_str());
                    }
                    cx += chipW + chipGap;
                }
            }

            // Advance ImGui layout cursor cleanly below the custom-painted card
            ImGui::SetCursorScreenPos(ImVec2(lo.x, lo.y));
            ImGui::Dummy(ImVec2(cardW, cardH));
            ImGui::PopID();

            if (col == cols - 1 || ri + 1 == replays_.size()) {
                ImGui::Dummy(ImVec2(0.0f, gap - 6.0f * u));
            }
        }
    }
    ImGui::EndChild();
}

// =============================================================================
// TAB 4: Live AI / RL Sessions (Active IPC Training Pipes)
// =============================================================================

void ScenarioHubGui::drawLiveAiSessionsTab(float u, float availW, float availH) const {
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();

    if (liveSessions_.empty()) {
        // Architectural empty-state panel
        const ImVec2 lo(origin.x, origin.y);
        const ImVec2 hi(origin.x + availW, origin.y + availH);
        dl->AddRectFilled(lo, hi, palette::surfaceElevated(185), 10.0f * u);
        dl->AddRect(lo, hi, palette::hairline(225), 10.0f * u);

        const float cx = (lo.x + hi.x) * 0.5f;
        const float cy = lo.y + availH * 0.36f;

        // Clean telemetry dish / radar rings graphic
        dl->AddCircle(ImVec2(cx, cy), 44.0f * u, colour(56, 189, 248, 42), 36, 1.0f);
        dl->AddCircle(ImVec2(cx, cy), 28.0f * u, colour(56, 189, 248, 86), 28, 1.2f);
        dl->AddCircleFilled(ImVec2(cx, cy), 6.0f * u, palette::accentCyan(225), 16);
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy), 36.0f * u, -1.1f, -0.2f, 12);
        dl->PathStroke(palette::accentCyan(210), 0, 2.0f * u);

        const char* h1 = "当前未检测到运行中的 AI / 强化学习训练进程";
        const ImVec2 h1Sz = calcTierText(FontTier::Header, u, h1);
        drawTierText(dl, FontTier::Header, u, ImVec2(cx - h1Sz.x * 0.5f, cy + 62.0f * u),
                     palette::textPrimary(250), h1);

        const char* desc = "在 Python SDK 或多智能体训练代码中开启 WorldOptions::publish 后点击刷新，即可一键接入实时三维观战。";
        const ImVec2 dSz = calcTierText(FontTier::Body, u, desc);
        drawTierText(dl, FontTier::Body, u, ImVec2(cx - dSz.x * 0.5f, cy + 94.0f * u),
                     palette::textSecondary(230), desc);

        const float btnW = 168.0f * u;
        const float btnH = 40.0f * u;
        const float gap = 12.0f * u;
        const float bx0 = cx - btnW - gap * 0.5f;
        const float by = cy + 132.0f * u;

        ImGui::SetCursorScreenPos(ImVec2(bx0, by));
        if (drawPrimaryCtaButton("##live_rescan", "重新扫描进程", btnW, btnH, u, true)) {
            hasPendingRefresh_ = true;
        }

        const float bx1 = cx + gap * 0.5f;
        ImGui::SetCursorScreenPos(ImVec2(bx1, by));
        if (ImGui::InvisibleButton("##live_goto_feat", ImVec2(btnW, btnH))) {
            activeTab_ = static_cast<int>(HubTab::FeaturedScenarios);
        }
        const bool hov = ImGui::IsItemHovered();
        dl->AddRectFilled(ImVec2(bx1, by), ImVec2(bx1 + btnW, by + btnH),
                          hov ? palette::surfaceHover(245) : palette::surfaceInset(240), 8.0f * u);
        dl->AddRect(ImVec2(bx1, by), ImVec2(bx1 + btnW, by + btnH),
                    hov ? palette::accentCyan(210) : palette::hairlineBright(200), 8.0f * u);
        const ImVec2 gSz = calcTierText(FontTier::Body, u, "前往精选想定");
        drawTierText(dl, FontTier::Body, u, ImVec2(bx1 + (btnW - gSz.x) * 0.5f, by + (btnH - gSz.y) * 0.5f),
                     palette::textPrimary(245), "前往精选想定");
        return;
    }

    // Active Live Training Sessions List
    drawTierText(dl, FontTier::Body, u, origin, palette::textSecondary(240),
                 "发现以下正在发布的实时训练/多智能体世界，点击右侧按钮立即切入三维同步镜像：");
    const float listTopY = origin.y + 30.0f * u;
    ImGui::SetCursorScreenPos(ImVec2(origin.x, listTopY));

    if (ImGui::BeginChild("##live_sessions_scroll", ImVec2(availW, std::max(120.0f, availH - 30.0f * u)), false)) {
        ImDrawList* ldl = ImGui::GetWindowDrawList();
        const float cw = ImGui::GetContentRegionAvail().x - 4.0f * u;
        const float rowH = std::round(78.0f * u);
        const float rowGap = 10.0f * u;

        for (std::size_t i = 0; i < liveSessions_.size(); ++i) {
            const auto& sess = liveSessions_[i];
            ImGui::PushID(500 + static_cast<int>(i));
            const ImVec2 lo = ImGui::GetCursorScreenPos();
            const ImVec2 hi(lo.x + cw, lo.y + rowH);
            const float rad = 9.0f * u;

            ldl->AddRectFilled(lo, hi, sess.attached ? colour(16, 44, 58, 245) : palette::surfaceElevated(242), rad);
            ldl->AddRect(lo, hi, sess.attached ? palette::accentEmerald(235) : palette::hairline(240),
                         rad, 0, sess.attached ? 1.5f : 1.0f);

            // Status indicator dot
            const float dotX = lo.x + 22.0f * u;
            const float dotY = lo.y + rowH * 0.5f;
            ldl->AddCircleFilled(ImVec2(dotX, dotY), 5.0f * u,
                                 sess.attached ? palette::accentEmerald(255) : palette::accentCyan(240), 14);

            const float tx = lo.x + 42.0f * u;
            drawTierText(ldl, FontTier::CardTitle, u, ImVec2(tx, lo.y + 15.0f * u),
                         palette::textPrimary(255), sess.pipeName.c_str());

            char meta[192];
            std::snprintf(meta, sizeof meta, "PID %llu · %zu 实体%s%s",
                          static_cast<unsigned long long>(sess.pid), sess.vehicleCount,
                          sess.description.empty() ? "" : " · ",
                          sess.description.c_str());
            drawTierText(ldl, FontTier::Body, u, ImVec2(tx, lo.y + 42.0f * u), palette::textSecondary(235), meta);

            const float ctaW = 176.0f * u;
            const float ctaH = 38.0f * u;
            ImGui::SetCursorScreenPos(ImVec2(hi.x - 16.0f * u - ctaW, lo.y + (rowH - ctaH) * 0.5f));
            if (drawPrimaryCtaButton("##live_attach", sess.attached ? "当前已接入" : "接入实时训练场",
                                     ctaW, ctaH, u, !sess.attached)) {
                pendingHubLaunch_ = HubLaunchRequest{};
                pendingHubLaunch_.kind = HubLaunchRequest::Kind::LivePipe;
                pendingHubLaunch_.target = sess.pipeName;
                pendingHubLaunch_.localSolarHour = static_cast<double>(featuredSolarHour_);
                pendingHubLaunch_.startInTacview = (launchViewMode_ == static_cast<int>(ViewMode::Tacview));
                hasPendingHubLaunch_ = true;
                controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
            }

            ImGui::SetCursorScreenPos(ImVec2(lo.x, lo.y));
            ImGui::Dummy(ImVec2(cw, rowH + rowGap - 6.0f * u));
            ImGui::PopID();
        }
    }
    ImGui::EndChild();
}

} // namespace fsim::ui
