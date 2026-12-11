#include "visualization/ui/ScenarioHubGui.h"

#include "foundation/core/Json.h"
#include "visualization/ui/AvionicsMfdGui.h"
#include "visualization/ui/Colour.h"
#include "visualization/ui/MissionGui.h"

#include <vsgImGui/imgui.h>
#include <vsgImGui/imgui_internal.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <map>
#include <set>
#include <vector>

namespace fsim::ui {

namespace {

// Process-wide product font registry (validated against active ImGui::GetIO().Fonts on every draw).
ProductFonts gProductFonts{};

enum class FontTier : int {
    Title = 0,     ///< 26 px * dpi (bold)
    Header = 1,    ///< 20 px * dpi (bold)
    CardTitle = 2, ///< 16.5 px * dpi (bold)
    Body = 3,      ///< 15 px * dpi (regular)
    Micro = 4,     ///< 13.2 px * dpi (regular)
    Code = 5,      ///< 14.5 px * dpi monospace (Consolas + merged CJK)
};

bool isFontValidForActiveAtlas(const ImFont* f) noexcept {
    if (!f) return false;
    const ImGuiIO& io = ImGui::GetIO();
    if (!io.Fonts) return false;
    // Never dereference `f` before confirming it belongs to the active ImGui context's live font atlas!
    for (int i = 0; i < io.Fonts->Fonts.Size; ++i) {
        if (io.Fonts->Fonts[i] == f) {
            return f->IsLoaded() && f->LegacySize > 1.0f;
        }
    }
    return false;
}

float activeLayoutScale() noexcept {
    if (gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.body)) {
        return std::max(0.85f, gProductFonts.dpiScale);
    }
    return std::max(0.85f, uiScale());
}

void resolveTierFont(FontTier tier, float u, ImFont*& outFont, float& outPx) noexcept {
    ImFont* cand = nullptr;
    const float fallbackPx = 21.0f * u;
    switch (tier) {
    case FontTier::Title:
        cand = gProductFonts.title;
        break;
    case FontTier::Header:
        cand = gProductFonts.header;
        break;
    case FontTier::CardTitle:
        cand = gProductFonts.cardTitle;
        break;
    case FontTier::Body:
        cand = gProductFonts.body;
        break;
    case FontTier::Micro:
        cand = gProductFonts.micro;
        break;
    case FontTier::Code:
        cand = gProductFonts.code ? gProductFonts.code : gProductFonts.body;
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

// Scenario-List-only restrained typographic sizing helpers (keeps 3-D HUD & Code Editor fonts strictly unchanged).
ImVec2 calcSizedText(FontTier tier, float u, float pxSize, const char* text, float wrapW = 0.0f) {
    if (!text || !text[0]) return ImVec2(0.0f, 0.0f);
    ImFont* font = nullptr;
    float basePx = 14.0f;
    resolveTierFont(tier, u, font, basePx);
    if (!font) return ImGui::CalcTextSize(text);
    const float sz = std::max(12.0f, pxSize);
    return font->CalcTextSizeA(sz, FLT_MAX, wrapW, text);
}

void drawSizedText(ImDrawList* dl, FontTier tier, float u, float pxSize, ImVec2 pos, ImU32 col,
                   const char* text, float wrapW = 0.0f) {
    if (!dl || !text || !text[0]) return;
    ImFont* font = nullptr;
    float basePx = 14.0f;
    resolveTierFont(tier, u, font, basePx);
    dl->AddText(font, std::max(12.0f, pxSize), pos, col, text, nullptr, wrapW);
}

std::string truncateSizedUtf8(FontTier tier, float u, float pxSize, const std::string& raw, float maxW) {
    if (raw.empty() || maxW <= 24.0f) return raw;
    if (calcSizedText(tier, u, pxSize, raw.c_str()).x <= maxW) return raw;
    std::string s = raw;
    while (s.size() > 3u && calcSizedText(tier, u, pxSize, (s + "...").c_str()).x > maxW) {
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

std::string formatSolarClock(double hours) {
    double h = std::fmod(hours, 24.0);
    if (h < 0.0) h += 24.0;
    int hr = static_cast<int>(h) % 24;
    int mn = static_cast<int>(std::floor((h - std::floor(h)) * 60.0 + 0.5));
    if (mn >= 60) {
        mn = 0;
        hr = (hr + 1) % 24;
    }
    char buf[16];
    std::snprintf(buf, sizeof buf, "%02d:%02d", hr, mn);
    return buf;
}

int parsePortFromUrl(const std::string& url, int fallbackPort = 19540) noexcept {
    const std::size_t schemePos = url.find("://");
    const std::size_t hostStart = (schemePos == std::string::npos) ? 0u : (schemePos + 3u);
    const std::size_t colonPos = url.find(':', hostStart);
    if (colonPos == std::string::npos) return fallbackPort;
    int port = 0;
    for (std::size_t i = colonPos + 1u; i < url.size() && std::isdigit(static_cast<unsigned char>(url[i])); ++i) {
        port = port * 10 + (url[i] - '0');
        if (port > 65535) return fallbackPort;
    }
    return (port > 0 && port <= 65535) ? port : fallbackPort;
}

std::int64_t parseOptionalSeed(const char* raw) noexcept {
    if (!raw) return -1;
    while (*raw && std::isspace(static_cast<unsigned char>(*raw))) ++raw;
    if (*raw == '\0') return -1;
    char* end = nullptr;
    errno = 0;
    const long long val = std::strtoll(raw, &end, 10);
    if (errno != 0 || end == raw || val < 0) return -1;
    return static_cast<std::int64_t>(val);
}

int countLines(const std::string& s) noexcept {
    int lines = 1;
    for (char c : s) {
        if (c == '\n') ++lines;
    }
    return lines;
}

// =============================================================================
// Crisp ImDrawList Vector Icons (Zero Tofu Boxes at 1080p / 4K DPI)
// =============================================================================

void drawAerospaceEmblem(ImDrawList* dl, float cx, float cy, float r, float u) {
    const float lw = std::max(1.2f, 1.4f * u);
    dl->AddCircleFilled(ImVec2(cx, cy), r, colour(14, 34, 58, 235), 24);
    dl->AddCircle(ImVec2(cx, cy), r, palette::accentCyan(200), 24, lw);
    dl->PathClear();
    dl->PathArcTo(ImVec2(cx, cy), r * 0.72f, -2.2f, 0.9f, 18);
    dl->PathStroke(palette::accentEmerald(210), lw * 0.9f, ImDrawFlags_None);
    const ImVec2 nose(cx + r * 0.44f, cy - r * 0.44f);
    const ImVec2 lwTip(cx - r * 0.50f, cy - r * 0.08f);
    const ImVec2 tail(cx - r * 0.14f, cy + r * 0.14f);
    const ImVec2 rwTip(cx + r * 0.08f, cy + r * 0.50f);
    dl->AddTriangleFilled(nose, lwTip, tail, palette::textPrimary(245));
    dl->AddTriangleFilled(nose, tail, rwTip, palette::accentCyan(240));
}

void drawPlayTriangle(ImDrawList* dl, float x, float cy, float w, float h, ImU32 col) {
    dl->AddTriangleFilled(ImVec2(x, cy - h * 0.5f), ImVec2(x + w, cy), ImVec2(x, cy + h * 0.5f), col);
}

void drawExternalArrowIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.2f, 1.25f * u);
    // Open square frame (bottom-left) + diagonal arrow pointing up-right
    const ImVec2 boxPts[4] = {
        ImVec2(cx - r * 0.15f, cy - r * 0.75f),
        ImVec2(cx - r * 0.80f, cy - r * 0.75f),
        ImVec2(cx - r * 0.80f, cy + r * 0.80f),
        ImVec2(cx + r * 0.75f, cy + r * 0.80f),
    };
    dl->AddPolyline(boxPts, 4, col, lw, ImDrawFlags_None);
    dl->AddLine(ImVec2(cx + r * 0.75f, cy + r * 0.80f), ImVec2(cx + r * 0.75f, cy + r * 0.15f), col, lw);
    const ImVec2 tip(cx + r * 0.85f, cy - r * 0.85f);
    dl->AddLine(ImVec2(cx - r * 0.10f, cy + r * 0.10f), tip, col, lw);
    dl->AddLine(tip, ImVec2(tip.x - r * 0.58f, tip.y), col, lw);
    dl->AddLine(tip, ImVec2(tip.x, tip.y + r * 0.58f), col, lw);
}

void drawTreeBranchIcon(ImDrawList* dl, float x, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.2f, 1.25f * u);
    const ImVec2 stem[3] = {
        ImVec2(x, cy - r * 0.85f),
        ImVec2(x, cy + r * 0.15f),
        ImVec2(x + r * 1.15f, cy + r * 0.15f),
    };
    dl->AddPolyline(stem, 3, col, lw, ImDrawFlags_None);
    const ImVec2 tip(x + r * 1.25f, cy + r * 0.15f);
    dl->AddTriangleFilled(tip, ImVec2(tip.x - r * 0.45f, tip.y - r * 0.36f),
                          ImVec2(tip.x - r * 0.45f, tip.y + r * 0.36f), col);
}

void drawCheckIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.4f, 1.5f * u);
    const ImVec2 pts[3] = {
        ImVec2(cx - r * 0.75f, cy + r * 0.05f),
        ImVec2(cx - r * 0.18f, cy + r * 0.62f),
        ImVec2(cx + r * 0.82f, cy - r * 0.58f),
    };
    dl->AddPolyline(pts, 3, col, lw, ImDrawFlags_None);
}

void drawCrossIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.4f, 1.5f * u);
    const float d = r * 0.62f;
    dl->AddLine(ImVec2(cx - d, cy - d), ImVec2(cx + d, cy + d), col, lw);
    dl->AddLine(ImVec2(cx + d, cy - d), ImVec2(cx - d, cy + d), col, lw);
}

void drawHomeGridIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const float g = r * 0.16f;
    const float rd = 1.0f * u;
    dl->AddRect(ImVec2(cx - r, cy - r), ImVec2(cx - g, cy - g), col, rd, lw, ImDrawFlags_None);
    dl->AddRect(ImVec2(cx + g, cy - r), ImVec2(cx + r, cy - g), col, rd, lw, ImDrawFlags_None);
    dl->AddRect(ImVec2(cx - r, cy + g), ImVec2(cx - g, cy + r), col, rd, lw, ImDrawFlags_None);
    dl->AddRect(ImVec2(cx + g, cy + g), ImVec2(cx + r, cy + r), col, rd, lw, ImDrawFlags_None);
}

void drawCodeBracketsIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.2f, 1.35f * u);
    const ImVec2 leftChev[3] = {
        ImVec2(cx - r * 0.36f, cy - r * 0.52f),
        ImVec2(cx - r * 0.88f, cy),
        ImVec2(cx - r * 0.36f, cy + r * 0.52f),
    };
    const ImVec2 rightChev[3] = {
        ImVec2(cx + r * 0.36f, cy - r * 0.52f),
        ImVec2(cx + r * 0.88f, cy),
        ImVec2(cx + r * 0.36f, cy + r * 0.52f),
    };
    dl->AddPolyline(leftChev, 3, col, lw, ImDrawFlags_None);
    dl->AddPolyline(rightChev, 3, col, lw, ImDrawFlags_None);
    dl->AddLine(ImVec2(cx + r * 0.16f, cy - r * 0.68f), ImVec2(cx - r * 0.16f, cy + r * 0.68f), col, lw);
}

void drawLayersStackIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const ImVec2 top[4] = {
        ImVec2(cx, cy - r * 0.88f),
        ImVec2(cx + r * 0.92f, cy - r * 0.34f),
        ImVec2(cx, cy + r * 0.20f),
        ImVec2(cx - r * 0.92f, cy - r * 0.34f),
    };
    dl->AddPolyline(top, 4, col, lw, ImDrawFlags_Closed);
    const ImVec2 mid[3] = {
        ImVec2(cx - r * 0.82f, cy + r * 0.16f),
        ImVec2(cx, cy + r * 0.60f),
        ImVec2(cx + r * 0.82f, cy + r * 0.16f),
    };
    dl->AddPolyline(mid, 3, col, lw, ImDrawFlags_None);
    const ImVec2 bot[3] = {
        ImVec2(cx - r * 0.82f, cy + r * 0.54f),
        ImVec2(cx, cy + r * 0.96f),
        ImVec2(cx + r * 0.82f, cy + r * 0.54f),
    };
    dl->AddPolyline(bot, 3, col, lw, ImDrawFlags_None);
}

void drawPauseBarsIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col) {
    const float barW = std::max(1.8f, r * 0.42f);
    const float halfH = r * 0.88f;
    const float gap = std::max(1.4f, r * 0.28f);
    dl->AddRectFilled(ImVec2(cx - gap - barW, cy - halfH), ImVec2(cx - gap, cy + halfH), col, 0.8f);
    dl->AddRectFilled(ImVec2(cx + gap, cy - halfH), ImVec2(cx + gap + barW, cy + halfH), col, 0.8f);
}

void drawStepForwardIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col) {
    const float halfH = r * 0.82f;
    const float barW = std::max(1.6f, r * 0.34f);
    dl->AddTriangleFilled(ImVec2(cx - r * 0.78f, cy - halfH),
                          ImVec2(cx + r * 0.26f, cy),
                          ImVec2(cx - r * 0.78f, cy + halfH), col);
    dl->AddRectFilled(ImVec2(cx + r * 0.38f, cy - halfH),
                      ImVec2(cx + r * 0.38f + barW, cy + halfH), col, 0.6f);
}

void drawChevronDownIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const ImVec2 pts[3] = {
        ImVec2(cx - r, cy - r * 0.32f),
        ImVec2(cx, cy + r * 0.48f),
        ImVec2(cx + r, cy - r * 0.32f),
    };
    dl->AddPolyline(pts, 3, col, lw, ImDrawFlags_None);
}

void drawTacviewRibbonIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    auto P = [&](float dx, float dy) { return ImVec2(cx + dx * r, cy + dy * r); };
    const ImVec2 wave[4] = {P(-0.92f, 0.40f), P(-0.26f, -0.52f), P(0.30f, 0.08f), P(0.92f, -0.66f)};
    dl->AddPolyline(wave, 4, col, lw * 1.1f, ImDrawFlags_None);
    dl->AddLine(P(-0.26f, -0.52f), P(-0.26f, 0.82f), col, lw * 0.85f);
    dl->AddLine(P(0.92f, -0.66f), P(0.92f, 0.82f), col, lw * 0.85f);
    dl->AddLine(P(-0.92f, 0.82f), P(0.94f, 0.82f), col, lw * 0.85f);
}

void drawCameraGlyphIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    auto P = [&](float dx, float dy) { return ImVec2(cx + dx * r, cy + dy * r); };
    dl->AddRect(P(-0.92f, -0.56f), P(0.32f, 0.56f), col, 1.6f * u, lw, ImDrawFlags_None);
    const ImVec2 cone[4] = {P(0.34f, -0.22f), P(0.94f, -0.50f), P(0.94f, 0.50f), P(0.34f, 0.22f)};
    dl->AddPolyline(cone, 4, col, lw, ImDrawFlags_Closed);
}

void drawResetArcIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    auto P = [&](float dx, float dy) { return ImVec2(cx + dx * r, cy + dy * r); };
    dl->PathClear();
    dl->PathArcTo(ImVec2(cx, cy), r * 0.78f, -2.50f, 2.20f, 14);
    dl->PathStroke(col, lw, ImDrawFlags_None);
    const ImVec2 tip = P(-0.64f, -0.44f);
    dl->AddLine(tip, P(-0.74f, -0.92f), col, lw);
    dl->AddLine(tip, P(-0.18f, -0.44f), col, lw);
}

void drawEyeFowIcon(ImDrawList* dl, float cx, float cy, float r, int fowMode, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    auto P = [&](float dx, float dy) { return ImVec2(cx + dx * r, cy + dy * r); };
    const ImVec2 upper[5] = {P(-0.94f, 0.0f), P(-0.46f, -0.52f), P(0.0f, -0.62f), P(0.46f, -0.52f), P(0.94f, 0.0f)};
    const ImVec2 lower[5] = {P(-0.94f, 0.0f), P(-0.46f, 0.52f), P(0.0f, 0.62f), P(0.46f, 0.52f), P(0.94f, 0.0f)};
    dl->AddPolyline(upper, 5, col, lw, ImDrawFlags_None);
    dl->AddPolyline(lower, 5, col, lw, ImDrawFlags_None);
    dl->AddCircle(ImVec2(cx, cy), r * 0.28f, col, 12, lw);
    if (fowMode == 1) {
        dl->AddLine(P(-0.78f, 0.72f), P(0.78f, -0.72f), col, lw * 1.1f);
    } else if (fowMode == 2) {
        dl->AddLine(P(0.0f, -0.84f), P(0.0f, 0.84f), col, lw);
    }
}

void drawSunMoonIcon(ImDrawList* dl, float cx, float cy, float r, bool isSun, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    auto P = [&](float dx, float dy) { return ImVec2(cx + dx * r, cy + dy * r); };
    if (isSun) {
        dl->AddCircle(ImVec2(cx, cy), r * 0.42f, col, 14, lw);
        constexpr float kPi4 = 0.785398163f;
        for (int i = 0; i < 8; ++i) {
            const float a = static_cast<float>(i) * kPi4;
            const float ca = std::cos(a), sa = std::sin(a);
            dl->AddLine(P(ca * 0.66f, sa * 0.66f), P(ca * 0.96f, sa * 0.96f), col, lw);
        }
    } else {
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy), r * 0.74f, 0.52f, 5.18f, 16);
        dl->PathStroke(col, lw, ImDrawFlags_None);
        dl->PathClear();
        dl->PathArcTo(P(0.32f, -0.22f), r * 0.60f, 1.35f, 4.35f, 12);
        dl->PathStroke(col, lw, ImDrawFlags_None);
    }
}

void drawGearGlyphIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.25f, 1.35f * u);
    auto P = [&](float dx, float dy) { return ImVec2(cx + dx * r, cy + dy * r); };
    // Crisp mechanical gear silhouette: bold outer ring, hollow axle center, 8 protruding teeth.
    dl->AddCircle(ImVec2(cx, cy), r * 0.62f, col, 16, lw * 1.15f);
    dl->AddCircle(ImVec2(cx, cy), r * 0.26f, col, 12, lw * 0.85f);
    constexpr float kPi4 = 0.785398163f;
    for (int i = 0; i < 8; ++i) {
        const float a = static_cast<float>(i) * kPi4;
        const float ca = std::cos(a), sa = std::sin(a);
        dl->AddLine(P(ca * 0.64f, sa * 0.64f), P(ca * 1.14f, sa * 1.14f), col, lw * 1.30f);
    }
}

void drawJetSilhouetteIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col) {
    auto P = [&](float dx, float dy) { return ImVec2(cx + dx * r, cy + dy * r); };
    // Crisp top-down swept fighter silhouette pointing right-up
    dl->AddTriangleFilled(P(0.95f, 0.0f), P(-0.55f, -0.22f), P(-0.55f, 0.22f), col);
    const ImVec2 wing[4] = {P(0.20f, -0.10f), P(-0.32f, -0.92f), P(-0.52f, -0.82f), P(-0.22f, -0.10f)};
    const ImVec2 wingR[4] = {P(0.20f, 0.10f), P(-0.22f, 0.10f), P(-0.52f, 0.82f), P(-0.32f, 0.92f)};
    dl->AddConvexPolyFilled(wing, 4, col);
    dl->AddConvexPolyFilled(wingR, 4, col);
    dl->AddTriangleFilled(P(-0.46f, 0.0f), P(-0.88f, -0.44f), P(-0.88f, 0.44f), col);
}

void drawReplayHalfCircle(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    dl->AddCircle(ImVec2(cx, cy), r, col, 16, lw);
    dl->PathClear();
    dl->PathArcTo(ImVec2(cx, cy), r * 0.96f, 1.5707963f, 4.7123890f, 10);
    dl->PathFillConvex(col);
}

void drawWinCaptionIcon(ImDrawList* dl, float cx, float cy, float r, int kind, bool isFullscreen, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    if (kind == 0) {
        const float y = std::round(cy + 0.5f);
        dl->AddLine(ImVec2(std::round(cx - r * 0.86f), y), ImVec2(std::round(cx + r * 0.86f), y), col, lw);
    } else if (kind == 1) {
        if (isFullscreen) {
            const float d = r * 0.68f;
            const float off = r * 0.28f;
            dl->AddRect(ImVec2(std::round(cx - d), std::round(cy - d + off)),
                        ImVec2(std::round(cx + d - off), std::round(cy + d)), col, 0.0f, lw, ImDrawFlags_None);
            const ImVec2 back[4] = {
                ImVec2(std::round(cx - d + off), std::round(cy - d + off)),
                ImVec2(std::round(cx - d + off), std::round(cy - d)),
                ImVec2(std::round(cx + d), std::round(cy - d)),
                ImVec2(std::round(cx + d), std::round(cy + d - off)),
            };
            dl->AddPolyline(back, 4, col, lw, ImDrawFlags_None);
            dl->AddLine(back[3], ImVec2(std::round(cx + d - off), std::round(cy + d - off)), col, lw);
        } else {
            const float d = r * 0.72f;
            dl->AddRect(ImVec2(std::round(cx - d), std::round(cy - d)),
                        ImVec2(std::round(cx + d), std::round(cy + d)), col, 0.0f, lw, ImDrawFlags_None);
        }
    } else {
        const float d = r * 0.70f;
        dl->AddLine(ImVec2(cx - d, cy - d), ImVec2(cx + d, cy + d), col, lw);
        dl->AddLine(ImVec2(cx + d, cy - d), ImVec2(cx - d, cy + d), col, lw);
    }
}

void drawPlusGlyph(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.25f, 1.35f * u);
    dl->AddLine(ImVec2(cx - r, cy), ImVec2(cx + r, cy), col, lw);
    dl->AddLine(ImVec2(cx, cy - r), ImVec2(cx, cy + r), col, lw);
}

void drawFolderChevronDown(ImDrawList* dl, float cx, float cy, float r, ImU32 col) {
    dl->AddTriangleFilled(ImVec2(cx - r, cy - r * 0.52f),
                          ImVec2(cx + r, cy - r * 0.52f),
                          ImVec2(cx, cy + r * 0.68f), col);
}

void drawSearchIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.2f, 1.35f * u);
    const ImVec2 c(cx - r * 0.16f, cy - r * 0.16f);
    const float cr = r * 0.62f;
    dl->AddCircle(c, cr, col, 16, lw);
    dl->AddLine(ImVec2(c.x + cr * 0.72f, c.y + cr * 0.72f),
                ImVec2(cx + r * 0.92f, cy + r * 0.92f), col, lw * 1.15f);
}

void drawCloneIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const float off = r * 0.28f;
    dl->AddRect(ImVec2(cx - r * 0.78f, cy - r * 0.44f), ImVec2(cx + r * 0.36f, cy + r * 0.80f), col, 1.5f * u, lw, ImDrawFlags_None);
    const ImVec2 back[4] = {
        ImVec2(cx - r * 0.36f, cy - r * 0.44f),
        ImVec2(cx - r * 0.36f, cy - r * 0.80f),
        ImVec2(cx + r * 0.78f, cy - r * 0.80f),
        ImVec2(cx + r * 0.78f, cy + r * 0.44f),
    };
    dl->AddPolyline(back, 4, col, lw, ImDrawFlags_None);
    dl->AddLine(back[3], ImVec2(cx + r * 0.36f + off * 0.0f, cy + r * 0.44f), col, lw);
}

void drawTrashIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    dl->AddLine(ImVec2(cx - r * 0.82f, cy - r * 0.54f), ImVec2(cx + r * 0.82f, cy - r * 0.54f), col, lw);
    dl->AddLine(ImVec2(cx - r * 0.32f, cy - r * 0.82f), ImVec2(cx + r * 0.32f, cy - r * 0.82f), col, lw);
    const ImVec2 body[4] = {
        ImVec2(cx - r * 0.62f, cy - r * 0.52f),
        ImVec2(cx - r * 0.50f, cy + r * 0.82f),
        ImVec2(cx + r * 0.50f, cy + r * 0.82f),
        ImVec2(cx + r * 0.62f, cy - r * 0.52f),
    };
    dl->AddPolyline(body, 4, col, lw, ImDrawFlags_None);
    dl->AddLine(ImVec2(cx - r * 0.20f, cy - r * 0.22f), ImVec2(cx - r * 0.16f, cy + r * 0.54f), col, lw * 0.9f);
    dl->AddLine(ImVec2(cx + r * 0.20f, cy - r * 0.22f), ImVec2(cx + r * 0.16f, cy + r * 0.54f), col, lw * 0.9f);
}

void drawImportIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.15f, 1.25f * u);
    // Open tray at bottom
    const ImVec2 tray[4] = {
        ImVec2(cx - r * 0.84f, cy + r * 0.18f),
        ImVec2(cx - r * 0.84f, cy + r * 0.78f),
        ImVec2(cx + r * 0.84f, cy + r * 0.78f),
        ImVec2(cx + r * 0.84f, cy + r * 0.18f),
    };
    dl->AddPolyline(tray, 4, col, lw, ImDrawFlags_None);
    // Downward arrow into tray
    dl->AddLine(ImVec2(cx, cy - r * 0.84f), ImVec2(cx, cy + r * 0.34f), col, lw);
    dl->AddLine(ImVec2(cx - r * 0.42f, cy - r * 0.06f), ImVec2(cx, cy + r * 0.36f), col, lw);
    dl->AddLine(ImVec2(cx + r * 0.42f, cy - r * 0.06f), ImVec2(cx, cy + r * 0.36f), col, lw);
}

void drawExportIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.15f, 1.25f * u);
    // Open tray at bottom
    const ImVec2 tray[4] = {
        ImVec2(cx - r * 0.84f, cy + r * 0.18f),
        ImVec2(cx - r * 0.84f, cy + r * 0.78f),
        ImVec2(cx + r * 0.84f, cy + r * 0.78f),
        ImVec2(cx + r * 0.84f, cy + r * 0.18f),
    };
    dl->AddPolyline(tray, 4, col, lw, ImDrawFlags_None);
    // Upward arrow out of tray
    dl->AddLine(ImVec2(cx, cy + r * 0.36f), ImVec2(cx, cy - r * 0.80f), col, lw);
    dl->AddLine(ImVec2(cx - r * 0.42f, cy - r * 0.38f), ImVec2(cx, cy - r * 0.82f), col, lw);
    dl->AddLine(ImVec2(cx + r * 0.42f, cy - r * 0.38f), ImVec2(cx, cy - r * 0.82f), col, lw);
}

void drawFolderIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const ImVec2 pts[6] = {
        ImVec2(cx - r * 0.88f, cy - r * 0.64f),
        ImVec2(cx - r * 0.22f, cy - r * 0.64f),
        ImVec2(cx - r * 0.04f, cy - r * 0.36f),
        ImVec2(cx + r * 0.88f, cy - r * 0.36f),
        ImVec2(cx + r * 0.88f, cy + r * 0.68f),
        ImVec2(cx - r * 0.88f, cy + r * 0.68f),
    };
    dl->AddPolyline(pts, 6, col, lw, ImDrawFlags_Closed);
}

void drawSaveFloppyIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const ImVec2 pts[5] = {
        ImVec2(cx - r * 0.78f, cy - r * 0.78f),
        ImVec2(cx + r * 0.44f, cy - r * 0.78f),
        ImVec2(cx + r * 0.78f, cy - r * 0.44f),
        ImVec2(cx + r * 0.78f, cy + r * 0.78f),
        ImVec2(cx - r * 0.78f, cy + r * 0.78f),
    };
    dl->AddPolyline(pts, 5, col, lw, ImDrawFlags_Closed);
    dl->AddRect(ImVec2(cx - r * 0.42f, cy - r * 0.78f), ImVec2(cx + r * 0.26f, cy - r * 0.26f), col, 0.0f, lw, ImDrawFlags_None);
    dl->AddRect(ImVec2(cx - r * 0.46f, cy + r * 0.14f), ImVec2(cx + r * 0.46f, cy + r * 0.78f), col, 0.0f, lw, ImDrawFlags_None);
}

/// Crisp "detach / pop-out to standalone window" icon (overlapping studio window + top-right frame).
void drawDetachWindowIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.15f, 1.3f * u);
    // Back/base window (bottom-left)
    dl->AddRect(ImVec2(cx - r * 0.86f, cy - r * 0.26f), ImVec2(cx + r * 0.30f, cy + r * 0.84f), col, 1.6f * u, lw, ImDrawFlags_None);
    // Floating detached window (top-right) with bold title bar
    dl->AddRectFilled(ImVec2(cx - r * 0.22f, cy - r * 0.84f), ImVec2(cx + r * 0.88f, cy - r * 0.42f), col, 1.2f * u, ImDrawFlags_RoundCornersTop);
    dl->AddRect(ImVec2(cx - r * 0.22f, cy - r * 0.84f), ImVec2(cx + r * 0.88f, cy + r * 0.28f), col, 1.6f * u, lw, ImDrawFlags_None);
}

/// Crisp "dock back into left split sidebar" icon.
void drawDockBackIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.15f, 1.3f * u);
    dl->AddRect(ImVec2(cx - r * 0.90f, cy - r * 0.74f), ImVec2(cx + r * 0.90f, cy + r * 0.74f), col, 1.6f * u, lw, ImDrawFlags_None);
    dl->AddRectFilled(ImVec2(cx - r * 0.90f, cy - r * 0.74f), ImVec2(cx - r * 0.16f, cy + r * 0.74f), col, 1.6f * u, ImDrawFlags_RoundCornersLeft);
    // Left-pointing arrow inside right pane
    dl->AddLine(ImVec2(cx + r * 0.60f, cy), ImVec2(cx + r * 0.08f, cy), col, lw);
    dl->AddLine(ImVec2(cx + r * 0.08f, cy), ImVec2(cx + r * 0.34f, cy - r * 0.26f), col, lw);
    dl->AddLine(ImVec2(cx + r * 0.08f, cy), ImVec2(cx + r * 0.34f, cy + r * 0.26f), col, lw);
}

/// Truly rounded gradient surface: the rounded rect's own vertices are shaded, so the corners stay round
/// (a clipped square gradient over a rounded base leaves visible square corners).
void drawRoundedGradient(ImDrawList* dl, ImVec2 lo, ImVec2 hi, ImU32 c0, ImU32 c1, float rounding, bool vertical) {
    const int a0 = static_cast<int>((c0 >> IM_COL32_A_SHIFT) & 0xFFu);
    const int a1 = static_cast<int>((c1 >> IM_COL32_A_SHIFT) & 0xFFu);
    const int vtx0 = dl->VtxBuffer.Size;
    dl->AddRectFilled(lo, hi, IM_COL32(255, 255, 255, (a0 + a1) / 2), rounding);
    const int vtx1 = dl->VtxBuffer.Size;
    ImGui::ShadeVertsLinearColorGradientKeepAlpha(dl, vtx0, vtx1, lo, vertical ? ImVec2(lo.x, hi.y) : ImVec2(hi.x, lo.y),
                                                  c0, c1);
}

/// Draw a sleek vertical gradient button/surface with genuinely rounded corners.
void drawRoundedGradientV(ImDrawList* dl, ImVec2 lo, ImVec2 hi, ImU32 topCol, ImU32 botCol, float rounding) {
    drawRoundedGradient(dl, lo, hi, topCol, botCol, rounding, true);
}

/// Soft layered drop shadow beneath an elevated rounded surface (opaque-safe: pure black at low alpha).
void drawSoftShadow(ImDrawList* dl, ImVec2 lo, ImVec2 hi, float rounding, float s, int baseAlpha) {
    for (int i = 4; i >= 1; --i) {
        const float e = static_cast<float>(i) * 2.2f * s;
        dl->AddRectFilled(ImVec2(lo.x - e * 0.5f, lo.y - e * 0.15f), ImVec2(hi.x + e * 0.5f, hi.y + e),
                          IM_COL32(0, 0, 0, baseAlpha / (i + 1)), rounding + e * 0.8f);
    }
}

/// Modern pill toggle switch (returns true when toggled).
bool drawModernToggleSwitch(ImDrawList* dl, const char* id, ImVec2 pos, float s, bool& value) {
    const float w = std::round(34.0f * s);
    const float h = std::round(19.0f * s);
    ImGui::SetCursorScreenPos(pos);
    const bool clicked = ImGui::InvisibleButton(id, ImVec2(w, h));
    const bool hov = ImGui::IsItemHovered();
    if (clicked) value = !value;
    const ImU32 trackBg = value ? (hov ? colour(14, 165, 233, 255) : colour(2, 132, 199, 255))
                                : (hov ? colour(36, 48, 68, 255) : colour(26, 35, 52, 255));
    const ImU32 trackBdr = value ? colour(56, 189, 248, 220) : colour(52, 68, 96, 210);
    dl->AddRectFilled(pos, ImVec2(pos.x + w, pos.y + h), trackBg, h * 0.5f);
    dl->AddRect(pos, ImVec2(pos.x + w, pos.y + h), trackBdr, h * 0.5f, 1.0f, ImDrawFlags_None);
    const float knobR = std::round((h - 5.0f * s) * 0.5f);
    const float knobX = value ? (pos.x + w - knobR - 2.6f * s) : (pos.x + knobR + 2.6f * s);
    const float knobY = pos.y + h * 0.5f;
    dl->AddCircleFilled(ImVec2(knobX, knobY), knobR, value ? colour(248, 250, 252, 255) : colour(186, 200, 220, 255), 16);
    return clicked;
}

struct ScenarioCategoryVisual {
    std::string labelZh;
    const char* code; ///< crisp 3-letter monospace tactical discipline code (BVR/INT/WVR/CVN/AAR/RWY/SIM)
    ImU32 accentBar;
    ImU32 pillBg;
    ImU32 pillBorder;
    ImU32 pillText;
    int glyph;      ///< 0 custom, 1 BVR, 2 WVR, 3 VLRAAM intercept, 4 carrier, 5 refuel, 6 runway
    int groupOrder; ///< stable section order in the grouped scenario library
    int ar, ag, ab; ///< sRGB accent triplet for perceptual srgbMix() surfaces
};

ScenarioCategoryVisual classifyScenarioCategory(const LiveScenarioItem& item) {
    std::string primary;
    if (!item.tags.empty() && !item.tags.front().empty()) {
        primary = toLowerAscii(item.tags.front());
    }
    const std::string idLow = toLowerAscii(item.id);
    if (primary == "vlraam" || idLow.find("vlraam") != std::string::npos || idLow.find("hvaa") != std::string::npos) {
        return {"超远程拦截", "INT", colour(158, 122, 232, 255), colour(28, 22, 46, 255), colour(96, 72, 152, 255), colour(202, 182, 246, 255), 3, 1, 158, 122, 232};
    }
    if (primary == "bvr" || idLow.find("bvr") != std::string::npos) {
        return {"超视距 BVR", "BVR", colour(78, 161, 243, 255), colour(16, 30, 48, 255), colour(46, 94, 146, 255), colour(142, 198, 250, 255), 1, 0, 78, 161, 243};
    }
    if (primary == "wvr" || idLow.find("wvr") != std::string::npos || idLow.find("furball") != std::string::npos) {
        return {"近距格斗 WVR", "WVR", colour(224, 91, 105, 255), colour(44, 18, 26, 255), colour(134, 48, 62, 255), colour(242, 148, 158, 255), 2, 2, 224, 91, 105};
    }
    if (primary == "carrier" || idLow.find("carrier") != std::string::npos) {
        return {"航母起降", "CVN", colour(94, 178, 198, 255), colour(16, 32, 40, 255), colour(54, 114, 132, 255), colour(146, 212, 226, 255), 4, 3, 94, 178, 198};
    }
    if (primary == "refuel" || idLow.find("refuel") != std::string::npos) {
        return {"空中加油", "AAR", colour(72, 194, 148, 255), colour(14, 36, 30, 255), colour(44, 120, 92, 255), colour(132, 224, 188, 255), 5, 4, 72, 194, 148};
    }
    if (primary == "runway" || idLow.find("runway") != std::string::npos) {
        return {"跑道验证", "RWY", colour(216, 158, 72, 255), colour(40, 30, 14, 255), colour(126, 92, 36, 255), colour(236, 194, 122, 255), 6, 5, 216, 158, 72};
    }
    const std::string fallbackLbl = !item.tags.empty() && !item.tags.front().empty() ? item.tags.front() : "自定义场景";
    return {fallbackLbl, "SIM", colour(112, 176, 186, 255), colour(18, 32, 38, 255), colour(58, 104, 114, 255), colour(164, 214, 222, 255), 0, 6, 112, 176, 186};
}

void drawDashedLine(ImDrawList* dl, ImVec2 a, ImVec2 b, ImU32 col, float thickness, float dashLen, float gapLen) {
    const float dx = b.x - a.x;
    const float dy = b.y - a.y;
    const float dist = std::hypot(dx, dy);
    if (dist < 1.0f) return;
    const float ux = dx / dist;
    const float uy = dy / dist;
    const float step = std::max(2.0f, dashLen + gapLen);
    for (float t = 0.0f; t < dist; t += step) {
        const float t1 = std::min(dist, t + dashLen);
        dl->AddLine(ImVec2(a.x + ux * t, a.y + uy * t), ImVec2(a.x + ux * t1, a.y + uy * t1), col, thickness);
    }
}

void drawDashedCircle(ImDrawList* dl, ImVec2 center, float radius, ImU32 col, float thickness, int dashCount) {
    if (radius < 4.0f || dashCount < 4) return;
    constexpr float kTwoPi = 6.28318530718f;
    const float arcStep = kTwoPi / static_cast<float>(dashCount);
    const float dashArc = arcStep * 0.52f;
    for (int i = 0; i < dashCount; ++i) {
        const float a0 = static_cast<float>(i) * arcStep;
        dl->PathClear();
        dl->PathArcTo(center, radius, a0, a0 + dashArc, 4);
        dl->PathStroke(col, thickness, ImDrawFlags_None);
    }
}

std::string prettyAircraftShortName(const std::string& rawIn) {
    std::string s = toLowerAscii(rawIn);
    const std::size_t colon = s.rfind(':');
    if (colon != std::string::npos) s = s.substr(colon + 1u);
    if (s == "f22a" || s == "f-22a") return "F-22A";
    if (s == "f35a" || s == "f-35a") return "F-35A";
    if (s == "f35c" || s == "f-35c") return "F-35C";
    if (s == "f15c" || s == "f-15c") return "F-15C";
    if (s == "f16c" || s == "f-16c") return "F-16C";
    if (s == "fa18c" || s == "f/a-18c") return "F/A-18C";
    if (s == "fa18e" || s == "f/a-18e") return "F/A-18E";
    if (s == "ea18g" || s == "ea-18g") return "EA-18G";
    if (s == "e3g" || s == "e-3g") return "E-3G";
    if (s == "e7a" || s == "e-7a") return "E-7A";
    if (s == "e2d" || s == "e-2d") return "E-2D";
    if (s == "rc135w" || s == "rc-135w") return "RC-135W";
    if (s == "kc135r" || s == "kc-135r") return "KC-135R";
    if (s == "kc46a" || s == "kc-46a") return "KC-46A";
    if (s == "c130j" || s == "c-130j") return "C-130J";
    if (s == "ec130h" || s == "ec-130h") return "EC-130H";
    if (s == "c17a" || s == "c-17a") return "C-17A";
    if (s == "c172") return "C172";
    if (s == "a10c" || s == "a-10c") return "A-10C";
    if (s == "b52h" || s == "b-52h") return "B-52H";
    if (s == "h6k" || s == "h-6k") return "H-6K";
    if (s == "rq4b" || s == "rq-4b") return "RQ-4B";
    if (s == "u2s" || s == "u-2s") return "U-2S";
    if (s == "uh1h" || s == "uh-1h") return "UH-1H";
    if (s == "uh60" || s == "uh-60") return "UH-60";
    if (s == "j20a" || s == "j-20a") return "J-20A";
    if (s == "j35" || s == "j-35") return "J-35";
    if (s == "j15" || s == "j-15") return "J-15";
    if (s == "j15t" || s == "j-15t") return "J-15T";
    if (s == "j10a" || s == "j-10a") return "J-10A";
    if (s == "j16" || s == "j-16") return "J-16";
    if (s == "kj500" || s == "kj-500") return "KJ-500";
    if (s == "su57" || s == "su-57") return "Su-57";
    if (s == "su27s" || s == "su-27s") return "Su-27S";
    if (s == "su25" || s == "su-25") return "Su-25";
    if (s == "su35" || s == "su-35") return "Su-35";
    if (s == "mig29a" || s == "mig-29a") return "MiG-29A";
    if (s == "typhoon") return "Typhoon";
    if (s == "rafale") return "Rafale";
    if (s == "gripen") return "Gripen";
    if (s == "mirage2000") return "M2000";
    if (s == "sam_s400" || s == "s400" || s == "s-400") return "S-400";
    if (s == "sam_patriot" || s == "patriot") return "Patriot";
    if (s == "sam_hq9" || s == "hq9" || s == "hq-9") return "HQ-9";
    if (s == "sam_buk" || s == "buk") return "Buk";
    if (s == "sam_sa10" || s == "s300") return "S-300";
    if (s == "sam_sa2" || s == "sa2") return "SA-2";
    if (s.rfind("sam_", 0) == 0 && s.size() > 4u) {
        std::string tail = s.substr(4u);
        for (char& ch : tail) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
        return tail;
    }
    if (s.empty()) return "AC";
    for (char& ch : s) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    return s;
}

int classifyAirPreviewKind(const std::string& rawIn) {
    const std::string s = toLowerAscii(rawIn);
    if (s.rfind("surface:", 0) == 0 || s.find("sam_") != std::string::npos ||
        s.find("s400") != std::string::npos || s.find("patriot") != std::string::npos ||
        s.find("hq9") != std::string::npos || s.find("radar_site") != std::string::npos) {
        return 6; // Surface SAM / Air-Defense Radar Site
    }
    if (s.find("e3g") != std::string::npos || s.find("e7a") != std::string::npos ||
        s.find("kj500") != std::string::npos || s.find("rc135") != std::string::npos ||
        s.find("e2d") != std::string::npos || s.find("a50") != std::string::npos ||
        s.find("awacs") != std::string::npos) {
        return 1; // AWACS / ISR
    }
    if (s.find("ea18") != std::string::npos || s.find("ec130") != std::string::npos ||
        s.find("growler") != std::string::npos) {
        return 2; // EW
    }
    if (s.find("kc135") != std::string::npos || s.find("kc46") != std::string::npos ||
        s.find("yy20") != std::string::npos || s.find("il78") != std::string::npos ||
        s.find("tanker") != std::string::npos) {
        return 3; // Tanker
    }
    return 0; // Fighter / Aircraft
}

bool parseLeadingNumber(const std::string& src, std::size_t pos, double& outVal) {
    while (pos < src.size() && (src[pos] == ' ' || src[pos] == '\t' || src[pos] == '(')) ++pos;
    if (pos >= src.size()) return false;
    const char c = src[pos];
    if (!(std::isdigit(static_cast<unsigned char>(c)) || c == '-' || c == '+' || c == '.')) return false;
    char* end = nullptr;
    const double v = std::strtod(src.c_str() + pos, &end);
    if (end == src.c_str() + pos || !std::isfinite(v)) return false;
    outVal = v;
    return true;
}

bool parsePythonQuotedAt(const std::string& src, std::size_t pos, std::string& outStr, std::size_t& nextPos) {
    while (pos < src.size() && (src[pos] == ' ' || src[pos] == '\t' || src[pos] == '\r' || src[pos] == '\n')) ++pos;
    if (pos < src.size() && (src[pos] == 'f' || src[pos] == 'r') && pos + 1u < src.size() &&
        (src[pos + 1u] == '"' || src[pos + 1u] == '\'')) {
        ++pos;
    }
    if (pos >= src.size() || (src[pos] != '"' && src[pos] != '\'')) return false;
    const char q = src[pos++];
    std::string res;
    while (pos < src.size() && src[pos] != q) {
        if (src[pos] == '\\' && pos + 1u < src.size()) {
            res.push_back(src[pos + 1u]);
            pos += 2u;
        } else {
            res.push_back(src[pos++]);
        }
    }
    if (pos >= src.size()) return false;
    nextPos = pos + 1u;
    outStr = std::move(res);
    return true;
}

void drawDocIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const ImVec2 pts[5] = {
        ImVec2(cx - r * 0.64f, cy - r * 0.92f), ImVec2(cx + r * 0.22f, cy - r * 0.92f),
        ImVec2(cx + r * 0.64f, cy - r * 0.50f), ImVec2(cx + r * 0.64f, cy + r * 0.92f),
        ImVec2(cx - r * 0.64f, cy + r * 0.92f)};
    dl->AddPolyline(pts, 5, col, lw, ImDrawFlags_Closed);
    dl->AddLine(ImVec2(cx - r * 0.34f, cy + r * 0.02f), ImVec2(cx + r * 0.34f, cy + r * 0.02f), col, lw * 0.9f);
    dl->AddLine(ImVec2(cx - r * 0.34f, cy + r * 0.42f), ImVec2(cx + r * 0.34f, cy + r * 0.42f), col, lw * 0.9f);
}

/// Language-aware file glyph: two-tone Python mark, amber JSON braces or a neutral document.
void drawFileTypeIcon(ImDrawList* dl, float cx, float cy, float r, const std::string& path, float u) {
    const bool isPy = path.size() >= 3u && path.compare(path.size() - 3u, 3u, ".py") == 0;
    const bool isJson = path.size() >= 5u && path.compare(path.size() - 5u, 5u, ".json") == 0;
    if (isPy) {
        const float h = r * 0.98f;
        const float rr = std::max(1.0f, r * 0.30f);
        dl->AddRectFilled(ImVec2(cx - h, cy - h), ImVec2(cx + h * 0.30f, cy + h * 0.16f), colour(75, 139, 190, 255), rr);
        dl->AddRectFilled(ImVec2(cx - h * 0.30f, cy - h * 0.16f), ImVec2(cx + h, cy + h), colour(232, 194, 72, 255), rr);
        dl->AddCircleFilled(ImVec2(cx - h * 0.56f, cy - h * 0.58f), std::max(1.0f, r * 0.13f), colour(13, 16, 22, 255), 8);
        dl->AddCircleFilled(ImVec2(cx + h * 0.56f, cy + h * 0.58f), std::max(1.0f, r * 0.13f), colour(13, 16, 22, 255), 8);
    } else if (isJson) {
        const float lw = std::max(1.2f, 1.35f * u);
        const ImU32 c = colour(216, 158, 72, 255);
        for (int side = -1; side <= 1; side += 2) {
            const float sx = static_cast<float>(side);
            const ImVec2 b[5] = {ImVec2(cx + sx * r * 0.30f, cy - r * 0.92f), ImVec2(cx + sx * r * 0.62f, cy - r * 0.62f),
                                 ImVec2(cx + sx * r * 0.62f, cy - r * 0.12f), ImVec2(cx + sx * r * 0.92f, cy),
                                 ImVec2(cx + sx * r * 0.62f, cy + r * 0.12f)};
            dl->AddPolyline(b, 5, c, lw, ImDrawFlags_None);
            dl->AddLine(b[4], ImVec2(cx + sx * r * 0.62f, cy + r * 0.62f), c, lw);
            dl->AddLine(ImVec2(cx + sx * r * 0.62f, cy + r * 0.62f), ImVec2(cx + sx * r * 0.30f, cy + r * 0.92f), c, lw);
        }
    } else {
        drawDocIcon(dl, cx, cy, r, colour(134, 148, 170, 255), u);
    }
}

/// Scenario run length read from SCENARIO_META["duration_s"] in its entry script (negative when absent).
double parseScenarioDurationS(const LiveScenarioItem& item) {
    const std::string& src = item.pythonCode;
    const std::size_t k = src.find("\"duration_s\"");
    if (k == std::string::npos) return -1.0;
    std::size_t p = src.find(':', k);
    if (p == std::string::npos || p > k + 24u) return -1.0;
    ++p;
    while (p < src.size() && (src[p] == ' ' || src[p] == '\t')) ++p;
    const char* begin = src.c_str() + p;
    char* end = nullptr;
    const double v = std::strtod(begin, &end);
    return (end != begin && std::isfinite(v) && v > 0.0) ? v : -1.0;
}

std::string formatDurationZh(double seconds) {
    if (!(seconds > 0.0)) return "不限时";
    char buf[48];
    const int total = static_cast<int>(std::lround(seconds));
    if (total >= 60 && total % 60 == 0) std::snprintf(buf, sizeof buf, "%d 分钟", total / 60);
    else if (total >= 60) std::snprintf(buf, sizeof buf, "%d 分 %d 秒", total / 60, total % 60);
    else std::snprintf(buf, sizeof buf, "%d 秒", total);
    return buf;
}

std::string formatLatLonZh(double latDeg, double lonDeg) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.2f°%s %.2f°%s", std::abs(latDeg), latDeg >= 0.0 ? "N" : "S",
                  std::abs(lonDeg), lonDeg >= 0.0 ? "E" : "W");
    return buf;
}

/// TACTICAL OS / aerospace hardware 45-degree chamfered rectangle fill & optional crisp 1px stroke.
void drawChamferRectFilled(ImDrawList* dl, ImVec2 lo, ImVec2 hi, float chamfer, ImU32 fillCol, ImU32 borderCol = 0u) {
    const float c = std::clamp(chamfer, 0.0f, std::min(hi.x - lo.x, hi.y - lo.y) * 0.45f);
    const ImVec2 pts[6] = {
        ImVec2(lo.x + c, lo.y),
        ImVec2(hi.x, lo.y),
        ImVec2(hi.x, hi.y - c),
        ImVec2(hi.x - c, hi.y),
        ImVec2(lo.x, hi.y),
        ImVec2(lo.x, lo.y + c),
    };
    dl->AddConvexPolyFilled(pts, 6, fillCol);
    if ((borderCol >> 24) != 0u) {
        dl->AddPolyline(pts, 6, borderCol, 1.0f, ImDrawFlags_Closed);
    }
}

/// Real regional vector coastlines (California / SF Bay & South China Sea / Guangdong) projected
/// through the live scenario tactical transform so the chart carries authentic CMO / Sea Power geography.
void drawTacticalCoastlines(ImDrawList* dl, ImVec2 pLo, ImVec2 pHi,
                            double originLat, double originLon,
                            float centerEastKm, float centerNorthKm, float pxPerKm,
                            ImVec2 plotCenter, ImU32 landFill, ImU32 seaFill, ImU32 coastStroke, float s) {
    constexpr double kDegToRad = 0.017453292519943295;
    const double cosLat = std::max(0.15, std::cos(originLat * kDegToRad));
    auto llToScreen = [&](double lat, double lon) -> ImVec2 {
        const float ek = static_cast<float>((lon - originLon) * 111.195 * cosLat);
        const float nk = static_cast<float>((lat - originLat) * 111.195);
        return ImVec2(plotCenter.x + (ek - centerEastKm) * pxPerKm,
                      plotCenter.y - (nk - centerNorthKm) * pxPerKm);
    };

    const float strokeW = std::max(1.1f, 1.2f * s);
    // 1. California Pacific coastline (monotonic North -> South; landmass extends East to pHi.x)
    if (originLat >= 32.0 && originLat <= 41.0 && originLon >= -127.0 && originLon <= -118.0) {
        static constexpr double kCaCoast[][2] = {
            {39.20, -123.78}, {38.60, -123.36}, {38.30, -123.07}, {38.00, -123.02},
            {37.88, -122.64}, {37.78, -122.51}, {37.64, -122.49}, {37.46, -122.44},
            {37.24, -122.41}, {36.96, -122.04}, {36.80, -121.79}, {36.60, -121.94},
            {36.30, -121.88}, {36.00, -121.52}, {35.65, -121.22}, {35.36, -120.86},
            {35.15, -120.72}, {34.85, -120.62}, {34.45, -120.47}, {34.41, -119.70},
            {34.02, -118.80}, {33.50, -117.75},
        };
        constexpr int kN = static_cast<int>(sizeof(kCaCoast) / sizeof(kCaCoast[0]));
        ImVec2 pts[kN];
        for (int i = 0; i < kN; ++i) pts[i] = llToScreen(kCaCoast[i][0], kCaCoast[i][1]);
        for (int i = 0; i + 1 < kN; ++i) {
            const ImVec2 a = pts[i];
            const ImVec2 b = pts[i + 1];
            if (std::max(a.y, b.y) < pLo.y - 40.0f || std::min(a.y, b.y) > pHi.y + 40.0f) continue;
            const float rightX = std::max({pHi.x + 24.0f, a.x + 24.0f, b.x + 24.0f});
            const ImVec2 quad[4] = {a, ImVec2(rightX, a.y), ImVec2(rightX, b.y), b};
            dl->AddConvexPolyFilled(quad, 4, landFill);
        }
        dl->AddPolyline(pts, kN, coastStroke, strokeW, ImDrawFlags_None);

        // San Francisco Bay interior water basin (east of SF Peninsula / KSFO 28R-28L)
        static constexpr double kSfBay[][2] = {
            {37.82, -122.47}, {37.93, -122.46}, {37.98, -122.36}, {37.84, -122.29},
            {37.68, -122.17}, {37.47, -122.07}, {37.44, -122.14}, {37.54, -122.25},
            {37.61, -122.36}, {37.67, -122.38}, {37.76, -122.38}, {37.80, -122.44},
        };
        constexpr int kBN = static_cast<int>(sizeof(kSfBay) / sizeof(kSfBay[0]));
        ImVec2 bPts[kBN];
        for (int i = 0; i < kBN; ++i) bPts[i] = llToScreen(kSfBay[i][0], kSfBay[i][1]);
        dl->AddConvexPolyFilled(bPts, kBN, seaFill);
        dl->AddPolyline(bPts, kBN, coastStroke, strokeW * 0.9f, ImDrawFlags_Closed);

        // Subtle inland topographic contour offset east of shoreline
        ImVec2 iso[kN];
        for (int i = 0; i < kN; ++i) iso[i] = ImVec2(pts[i].x + 26.0f * s, pts[i].y);
        dl->AddPolyline(iso, kN, colour(255, 255, 255, 11), 1.0f, ImDrawFlags_None);
    }
    // 2. South China Sea / Guangdong coastline (monotonic West -> East; landmass extends North to pLo.y)
    else if (originLat >= 18.0 && originLat <= 25.0 && originLon >= 110.0 && originLon <= 119.0) {
        static constexpr double kScsCoast[][2] = {
            {21.55, 111.80}, {21.82, 112.60}, {22.12, 113.35}, {22.32, 113.58},
            {22.46, 113.86}, {22.28, 114.18}, {22.48, 114.52}, {22.62, 114.88},
            {22.74, 115.36}, {22.86, 115.96}, {23.22, 116.65}, {23.62, 117.35},
        };
        constexpr int kN = static_cast<int>(sizeof(kScsCoast) / sizeof(kScsCoast[0]));
        ImVec2 pts[kN];
        for (int i = 0; i < kN; ++i) pts[i] = llToScreen(kScsCoast[i][0], kScsCoast[i][1]);
        for (int i = 0; i + 1 < kN; ++i) {
            const ImVec2 a = pts[i];
            const ImVec2 b = pts[i + 1];
            if (std::max(a.x, b.x) < pLo.x - 40.0f || std::min(a.x, b.x) > pHi.x + 40.0f) continue;
            const float topY = std::min({pLo.y - 24.0f, a.y - 24.0f, b.y - 24.0f});
            const ImVec2 quad[4] = {ImVec2(a.x, topY), ImVec2(b.x, topY), b, a};
            dl->AddConvexPolyFilled(quad, 4, landFill);
        }
        dl->AddPolyline(pts, kN, coastStroke, strokeW, ImDrawFlags_None);
    }
}

/// True MIL-STD-2525D / APP-6D air track symbology (Friendly open-bottom arch / Hostile pointed rooftop)
/// with center datum dot and role amplifier — authentic CMO / AFSIM / Sea Power visual language.
void drawMil2525AirUnit(ImDrawList* dl, ImVec2 p, float hdgDeg, float sz, int kind, int side, ImU32 col, float s) {
    (void)hdgDeg;
    const float lw = std::max(1.4f, 1.55f * s);
    const ImU32 fillTint = (col & 0x00FFFFFFu) | (34u << 24);
    const float hw = sz * 0.88f;
    const float hh = sz * 0.96f;

    if (side == 1) {
        // MIL-STD-2525D Hostile Air: open-bottom pointed diamond-top frame
        const ImVec2 poly[5] = {
            ImVec2(p.x - hw, p.y + hh * 0.55f),
            ImVec2(p.x - hw, p.y - hh * 0.12f),
            ImVec2(p.x, p.y - hh),
            ImVec2(p.x + hw, p.y - hh * 0.12f),
            ImVec2(p.x + hw, p.y + hh * 0.55f),
        };
        dl->AddConvexPolyFilled(poly, 5, fillTint);
        dl->AddPolyline(poly, 5, col, lw, ImDrawFlags_None);
    } else {
        // MIL-STD-2525D Friendly Air: open-bottom arched frame
        const float archR = hw;
        const float archCy = p.y - hh * 0.12f;
        const float botY = p.y + hh * 0.58f;
        dl->PathClear();
        dl->PathLineTo(ImVec2(p.x - hw, botY));
        dl->PathArcTo(ImVec2(p.x, archCy), archR, 3.14159265f, 6.2831853f, 14);
        dl->PathLineTo(ImVec2(p.x + hw, botY));
        dl->PathFillConvex(fillTint);

        dl->PathClear();
        dl->PathLineTo(ImVec2(p.x - hw, botY));
        dl->PathArcTo(ImVec2(p.x, archCy), archR, 3.14159265f, 6.2831853f, 14);
        dl->PathLineTo(ImVec2(p.x + hw, botY));
        dl->PathStroke(col, lw, ImDrawFlags_None);
    }

    // Center datum dot + role modifier glyph inside frame
    dl->AddCircleFilled(p, std::max(1.8f, 2.0f * s), col, 10);
    if (kind == 1) {
        // AWACS rotodome bar across upper arch
        dl->AddLine(ImVec2(p.x - hw * 0.55f, p.y - hh * 0.36f), ImVec2(p.x + hw * 0.55f, p.y - hh * 0.36f), col, lw);
    } else if (kind == 2) {
        // EW outer wave cue
        dl->AddCircle(p, hw * 0.48f, col, 14, std::max(1.0f, 1.1f * s));
    } else if (kind == 3) {
        // Tanker horizontal boom bar
        dl->AddLine(ImVec2(p.x - hw * 0.58f, p.y + hh * 0.28f), ImVec2(p.x + hw * 0.58f, p.y + hh * 0.28f), col, lw);
    }
}

/// MIL-STD-2525D surface air-defense / SAM radar site (diamond for hostile, box for friendly + internal AD dome/chevron).
void drawMil2525SamUnit(ImDrawList* dl, ImVec2 p, float sz, int side, ImU32 col, float s) {
    const float lw = std::max(1.4f, 1.55f * s);
    const ImU32 fillTint = (col & 0x00FFFFFFu) | (38u << 24);
    const float r = sz * 1.05f;
    if (side == 1) {
        const ImVec2 d[4] = {ImVec2(p.x, p.y - r), ImVec2(p.x + r, p.y), ImVec2(p.x, p.y + r), ImVec2(p.x - r, p.y)};
        dl->AddConvexPolyFilled(d, 4, fillTint);
        dl->AddPolyline(d, 4, col, lw, ImDrawFlags_Closed);
    } else {
        const ImVec2 b0(p.x - r * 0.92f, p.y - r * 0.72f);
        const ImVec2 b1(p.x + r * 0.92f, p.y + r * 0.72f);
        dl->AddRectFilled(b0, b1, fillTint);
        dl->AddRect(b0, b1, col, 0.0f, ImDrawFlags_None, lw);
    }
    // Internal SAM radar dome arc + vertical missile lance
    dl->PathClear();
    dl->PathArcTo(ImVec2(p.x, p.y + r * 0.26f), r * 0.46f, 3.14159265f, 6.2831853f, 12);
    dl->PathStroke(col, std::max(1.1f, 1.2f * s), ImDrawFlags_None);
    dl->AddLine(ImVec2(p.x, p.y + r * 0.24f), ImVec2(p.x, p.y - r * 0.46f), col, std::max(1.1f, 1.2f * s));
    dl->AddCircleFilled(p, std::max(1.6f, 1.8f * s), col, 8);
}

/// Crisp rotated top-down aircraft carrier flight-deck hull + animated sea-wake chevrons.
void drawTacticalCarrierUnit(ImDrawList* dl, ImVec2 p, float hdgDeg, float deckLenPx, ImU32 col, float timeS, float s) {
    constexpr float kDeg2Rad = 0.01745329252f;
    const float rad = hdgDeg * kDeg2Rad;
    const float fx = std::sin(rad);
    const float fy = -std::cos(rad);
    const float rx = std::cos(rad);
    const float ry = std::sin(rad);
    const float hl = std::max(14.0f * s, deckLenPx * 0.5f);
    const float hw = hl * 0.28f;
    auto L = [&](float fwd, float rgt) -> ImVec2 {
        return ImVec2(p.x + fx * fwd * hl + rx * rgt * hw, p.y + fy * fwd * hl + ry * rgt * hw);
    };

    // Animated trailing sea wake chevrons behind the stern
    const float wakePhase = std::fmod(timeS * 0.55f, 1.0f);
    for (int wi = 0; wi < 4; ++wi) {
        const float u = std::fmod(wakePhase + static_cast<float>(wi) * 0.25f, 1.0f);
        const float aft = -1.15f - u * 2.4f;
        const float spread = 0.65f + u * 1.45f;
        const int alpha = static_cast<int>(std::lround((1.0f - u) * 78.0f));
        const ImU32 wCol = colour(140, 185, 220, alpha);
        const ImVec2 wPts[3] = {L(aft - 0.35f, -spread), L(aft, 0.0f), L(aft - 0.35f, spread)};
        dl->AddPolyline(wPts, 3, wCol, std::max(1.0f, 1.05f * s), ImDrawFlags_None);
    }

    // Angled recovery glideslope axis behind port quarter (~9 deg left of ship heading)
    {
        const float angRad = (hdgDeg - 9.0f) * kDeg2Rad;
        const float afx = std::sin(angRad);
        const float afy = -std::cos(angRad);
        const ImVec2 sternPt = L(-0.92f, -0.18f);
        const ImVec2 grooveEnd(sternPt.x - afx * hl * 3.8f, sternPt.y - afy * hl * 3.8f);
        drawDashedLine(dl, sternPt, grooveEnd, (col & 0x00FFFFFFu) | (95u << 24), 1.0f, 5.0f * s, 4.0f * s);
    }

    // Carrier flight deck polygon (starboard waist + port angled sponson)
    const ImVec2 deck[7] = {
        L(1.00f, -0.45f), L(1.00f, 0.45f), L(0.45f, 0.88f), L(-0.85f, 0.82f),
        L(-1.00f, 0.46f), L(-1.00f, -0.52f), L(-0.10f, -1.12f),
    };
    const ImU32 fillCol = (col & 0x00FFFFFFu) | (52u << 24);
    dl->AddConvexPolyFilled(deck, 7, fillCol);
    dl->AddPolyline(deck, 7, col, std::max(1.3f, 1.4f * s), ImDrawFlags_Closed);

    // Centerline catapult track + starboard island dot
    dl->AddLine(L(-0.80f, 0.05f), L(0.92f, 0.05f), (col & 0x00FFFFFFu) | (135u << 24), 1.0f);
    dl->AddCircleFilled(L(-0.18f, 0.64f), std::max(2.0f, 2.2f * s), col, 10);

    // Bow course vector arrow
    const ImVec2 bowTip = L(1.85f, 0.0f);
    dl->AddLine(L(1.05f, 0.0f), bowTip, (col & 0x00FFFFFFu) | (150u << 24), std::max(1.0f, 1.1f * s));
}

/// Crisp top-down airfield runway strip with threshold markings, centerline dashes and approach funnel.
void drawTacticalRunwayStrip(ImDrawList* dl, ImVec2 threshPt, float hdgDeg, float lenPx, float widthPx, float s) {
    constexpr float kDeg2Rad = 0.01745329252f;
    const float rad = hdgDeg * kDeg2Rad;
    const float fx = std::sin(rad);
    const float fy = -std::cos(rad);
    const float rx = std::cos(rad);
    const float ry = std::sin(rad);
    const float hw = std::max(4.5f * s, widthPx * 0.5f);
    auto L = [&](float along, float right) -> ImVec2 {
        return ImVec2(threshPt.x + fx * along + rx * right, threshPt.y + fy * along + ry * right);
    };

    // Extended dashed approach centerline behind threshold
    drawDashedLine(dl, L(-lenPx * 0.65f, 0.0f), L(-3.0f * s, 0.0f), colour(216, 158, 72, 115), 1.0f, 5.0f * s, 4.0f * s);
    // Subtle glideslope funnel edges
    drawDashedLine(dl, L(-lenPx * 0.60f, -hw * 2.8f), L(0.0f, -hw * 0.9f), colour(216, 158, 72, 55), 1.0f, 4.0f * s, 5.0f * s);
    drawDashedLine(dl, L(-lenPx * 0.60f, hw * 2.8f), L(0.0f, hw * 0.9f), colour(216, 158, 72, 55), 1.0f, 4.0f * s, 5.0f * s);

    const ImVec2 poly[4] = {L(0.0f, -hw), L(lenPx, -hw), L(lenPx, hw), L(0.0f, hw)};
    dl->AddConvexPolyFilled(poly, 4, colour(28, 34, 46, 235));
    dl->AddPolyline(poly, 4, colour(156, 172, 194, 210), std::max(1.1f, 1.15f * s), ImDrawFlags_Closed);

    // Threshold piano keys + dashed runway centerline
    dl->AddLine(L(2.5f * s, -hw * 0.72f), L(2.5f * s, hw * 0.72f), colour(226, 234, 244, 210), std::max(1.5f, 1.8f * s));
    drawDashedLine(dl, L(8.0f * s, 0.0f), L(lenPx - 6.0f * s, 0.0f), colour(204, 216, 232, 145), 1.0f, 6.0f * s, 5.0f * s);
}

unsigned countBitsU32(std::uint32_t v) noexcept {
    unsigned n = 0u;
    while (v != 0u) {
        n += (v & 1u);
        v >>= 1u;
    }
    return n;
}

bool beginP2Popup(const char* id, float anchorX, float anchorY, float dispW, float estW, float s) {
    const float clampedX = std::clamp(anchorX, 8.0f, std::max(8.0f, dispW - estW - 8.0f));
    ImGui::SetNextWindowPos(ImVec2(clampedX, anchorY), ImGuiCond_Appearing);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f * s, 10.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7.0f * s, 4.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(7.0f * s, 5.5f * s));
    ImGui::PushStyleColor(ImGuiCol_PopupBg, tint(18.0f / 255.0f, 24.0f / 255.0f, 36.0f / 255.0f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(49.0f / 255.0f, 63.0f / 255.0f, 89.0f / 255.0f, 1.0f));
    if (ImGui::BeginPopup(id)) return true;
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(5);
    return false;
}

void endP2Popup() {
    ImGui::EndPopup();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(5);
}

// =============================================================================
// VS Code Dark+ Syntax Highlighting for Python & JSON Code Editor
// =============================================================================

enum class CodeSyntaxLang : int {
    Plain = 0,
    Python = 1,
    Json = 2,
};

struct CodeTokenSpan {
    std::size_t start = 0;
    std::size_t end = 0;
    ImU32 col = 0;
};

CodeSyntaxLang detectCodeSyntaxLang(const std::string& relPath) {
    if (relPath.size() >= 3u && relPath.compare(relPath.size() - 3u, 3u, ".py") == 0) {
        return CodeSyntaxLang::Python;
    }
    if (relPath.size() >= 5u && relPath.compare(relPath.size() - 5u, 5u, ".json") == 0) {
        return CodeSyntaxLang::Json;
    }
    return CodeSyntaxLang::Plain;
}

bool isPyIdentStart(unsigned char ch) noexcept {
    return (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') || ch == '_';
}

bool isPyIdentChar(unsigned char ch) noexcept {
    return isPyIdentStart(ch) || (ch >= '0' && ch <= '9');
}

bool isPythonKeywordToken(const char* ptr, std::size_t len) noexcept {
    static constexpr const char* kKeywords[] = {
        "import", "from", "def", "return", "if", "elif", "else", "for", "in",
        "while", "pass", "and", "or", "not", "True", "False", "None", "as",
        "with", "class", "try", "except", "finally", "lambda", "break",
        "continue", "yield", "raise", "global", "nonlocal", "assert", "del",
        "is", "async", "await",
    };
    for (const char* kw : kKeywords) {
        if (std::strlen(kw) == len && std::memcmp(ptr, kw, len) == 0) return true;
    }
    return false;
}

bool isPyStringPrefixChar(char c) noexcept {
    return c == 'f' || c == 'F' || c == 'r' || c == 'R' || c == 'b' || c == 'B' || c == 'u' || c == 'U';
}

char scanPythonTripleQuoteStateUpTo(const std::string& buf, std::size_t stopByte) noexcept {
    const std::size_t limit = std::min(stopByte, buf.size());
    char inTriple = 0;
    char inSingle = 0;
    bool inComment = false;
    for (std::size_t i = 0; i < limit; ++i) {
        const char c = buf[i];
        if (c == '\n') {
            inComment = false;
            inSingle = 0;
            continue;
        }
        if (inComment) continue;
        if (inTriple != 0) {
            if (c == '\\') {
                if (i + 1u < limit && buf[i + 1u] != '\n') ++i;
                continue;
            }
            if (c == inTriple && i + 2u < limit && buf[i + 1u] == inTriple && buf[i + 2u] == inTriple) {
                inTriple = 0;
                i += 2u;
            }
            continue;
        }
        if (inSingle != 0) {
            if (c == '\\') {
                if (i + 1u < limit && buf[i + 1u] != '\n') ++i;
                continue;
            }
            if (c == inSingle) inSingle = 0;
            continue;
        }
        if (c == '#') {
            inComment = true;
            continue;
        }
        if (c == '"' || c == '\'') {
            if (i + 2u < limit && buf[i + 1u] == c && buf[i + 2u] == c) {
                inTriple = c;
                i += 2u;
            } else {
                inSingle = c;
            }
        }
    }
    return inTriple;
}

bool isPythonBuiltinToken(const char* ptr, std::size_t len) noexcept {
    static constexpr const char* kBuiltins[] = {
        "self", "cls", "sim", "len", "range", "min", "max", "abs", "sum", "int", "float",
        "str", "bool", "list", "dict", "set", "tuple", "print", "enumerate", "zip", "sorted",
        "isinstance", "getattr", "hasattr", "round", "math", "random", "json", "os", "sys",
        "SCENARIO_META",
    };
    for (const char* b : kBuiltins) {
        if (std::strlen(b) == len && std::memcmp(ptr, b, len) == 0) return true;
    }
    return false;
}

void tokenizeCodeLine(const std::string& buf, std::size_t lineStart, std::size_t lineEnd,
                      CodeSyntaxLang lang, char& inTripleQuote,
                      std::vector<CodeTokenSpan>& outSpans) {
    outSpans.clear();
    if (lineStart >= lineEnd) return;

    // Refined One-Dark-Pro / Aerospace Dark syntax palette
    const ImU32 colKeyword   = colour(198, 120, 221, 255); // #c678dd vibrant lavender
    const ImU32 colFunc      = colour(97, 175, 239, 255);  // #61afef crisp sky-cobalt
    const ImU32 colBuiltin   = colour(229, 192, 123, 255); // #e5c07b warm champagne gold
    const ImU32 colDecorator = colour(86, 182, 194, 255);  // #56b6c2 aerospace teal
    const ImU32 colString    = colour(152, 195, 121, 255); // #98c379 fresh sage green
    const ImU32 colJsonKey   = colour(125, 211, 252, 255); // #7dd3fc sky blue
    const ImU32 colNumber    = colour(209, 154, 102, 255); // #d19a66 warm copper-amber
    const ImU32 colPunct     = colour(132, 152, 180, 255); // #8498b4 subtle operator/bracket
    const ImU32 colComment   = colour(92, 107, 128, 255);  // #5c6b80 muted slate
    const ImU32 colDefault   = colour(226, 232, 240, 255); // #e2e8f0 crisp ice-slate

    auto emit = [&](std::size_t a, std::size_t b, ImU32 c) {
        if (a >= b) return;
        if (!outSpans.empty() && outSpans.back().col == c && outSpans.back().end == a) {
            outSpans.back().end = b;
        } else {
            outSpans.push_back(CodeTokenSpan{a, b, c});
        }
    };

    if (lang == CodeSyntaxLang::Plain) {
        emit(lineStart, lineEnd, colDefault);
        return;
    }

    std::size_t i = lineStart;
    if (lang == CodeSyntaxLang::Json) {
        while (i < lineEnd) {
            const unsigned char ch = static_cast<unsigned char>(buf[i]);
            if (ch == '"') {
                const std::size_t strStart = i++;
                while (i < lineEnd) {
                    if (buf[i] == '\\' && i + 1u < lineEnd) {
                        i += 2u;
                        continue;
                    }
                    if (buf[i] == '"') {
                        ++i;
                        break;
                    }
                    ++i;
                }
                // JSON key if followed (after optional spaces/tabs) by ':'
                std::size_t look = i;
                while (look < lineEnd && (buf[look] == ' ' || buf[look] == '\t')) ++look;
                const bool isKey = (look < lineEnd && buf[look] == ':');
                emit(strStart, i, isKey ? colJsonKey : colString);
                continue;
            }
            if ((ch >= '0' && ch <= '9') ||
                (ch == '-' && i + 1u < lineEnd && buf[i + 1u] >= '0' && buf[i + 1u] <= '9')) {
                const std::size_t nStart = i++;
                while (i < lineEnd) {
                    const char nc = buf[i];
                    if ((nc >= '0' && nc <= '9') || nc == '.' || nc == 'e' || nc == 'E') {
                        ++i;
                        if ((nc == 'e' || nc == 'E') && i < lineEnd && (buf[i] == '+' || buf[i] == '-')) ++i;
                    } else {
                        break;
                    }
                }
                emit(nStart, i, colNumber);
                continue;
            }
            if (isPyIdentStart(ch)) {
                const std::size_t idStart = i++;
                while (i < lineEnd && isPyIdentChar(static_cast<unsigned char>(buf[i]))) ++i;
                const std::size_t idLen = i - idStart;
                const bool isJsonKw =
                    (idLen == 4u && std::memcmp(buf.data() + idStart, "true", 4u) == 0) ||
                    (idLen == 5u && std::memcmp(buf.data() + idStart, "false", 5u) == 0) ||
                    (idLen == 4u && std::memcmp(buf.data() + idStart, "null", 4u) == 0);
                emit(idStart, i, isJsonKw ? colKeyword : colDefault);
                continue;
            }
            emit(i, i + 1u, colDefault);
            ++i;
        }
        return;
    }

    // Python line tokenization
    bool prevWasDefOrClass = false;
    while (i < lineEnd) {
        if (inTripleQuote != 0) {
            const std::size_t strStart = i;
            while (i < lineEnd) {
                if (buf[i] == '\\' && i + 1u < lineEnd) {
                    i += 2u;
                    continue;
                }
                if (buf[i] == inTripleQuote && i + 2u < lineEnd &&
                    buf[i + 1u] == inTripleQuote && buf[i + 2u] == inTripleQuote) {
                    i += 3u;
                    inTripleQuote = 0;
                    break;
                }
                ++i;
            }
            emit(strStart, i, colString);
            prevWasDefOrClass = false;
            continue;
        }

        const unsigned char ch = static_cast<unsigned char>(buf[i]);
        if (ch == '#') {
            emit(i, lineEnd, colComment);
            break;
        }
        if (ch == '@') {
            const std::size_t dStart = i++;
            while (i < lineEnd && (isPyIdentChar(static_cast<unsigned char>(buf[i])) || buf[i] == '.')) ++i;
            emit(dStart, i, colDecorator);
            prevWasDefOrClass = false;
            continue;
        }

        // Check string literal (optionally prefixed with 1-2 string prefix chars like f"", r"", rf"", b"")
        std::size_t qPos = std::string::npos;
        if (ch == '"' || ch == '\'') {
            qPos = i;
        } else if (isPyStringPrefixChar(static_cast<char>(ch))) {
            if (i + 1u < lineEnd && (buf[i + 1u] == '"' || buf[i + 1u] == '\'')) {
                qPos = i + 1u;
            } else if (i + 2u < lineEnd && isPyStringPrefixChar(buf[i + 1u]) &&
                       (buf[i + 2u] == '"' || buf[i + 2u] == '\'')) {
                qPos = i + 2u;
            }
        }
        if (qPos != std::string::npos) {
            const std::size_t strStart = i;
            const char qChar = buf[qPos];
            if (qPos + 2u < lineEnd && buf[qPos + 1u] == qChar && buf[qPos + 2u] == qChar) {
                i = qPos + 3u;
                inTripleQuote = qChar;
                while (i < lineEnd) {
                    if (buf[i] == '\\' && i + 1u < lineEnd) {
                        i += 2u;
                        continue;
                    }
                    if (buf[i] == qChar && i + 2u < lineEnd && buf[i + 1u] == qChar && buf[i + 2u] == qChar) {
                        i += 3u;
                        inTripleQuote = 0;
                        break;
                    }
                    ++i;
                }
            } else {
                i = qPos + 1u;
                while (i < lineEnd) {
                    if (buf[i] == '\\' && i + 1u < lineEnd) {
                        i += 2u;
                        continue;
                    }
                    if (buf[i] == qChar) {
                        ++i;
                        break;
                    }
                    ++i;
                }
            }
            emit(strStart, i, colString);
            prevWasDefOrClass = false;
            continue;
        }

        if (ch >= '0' && ch <= '9') {
            const std::size_t nStart = i++;
            if (ch == '0' && i < lineEnd && (buf[i] == 'x' || buf[i] == 'X' || buf[i] == 'b' || buf[i] == 'B' || buf[i] == 'o' || buf[i] == 'O')) {
                ++i;
                while (i < lineEnd && (std::isxdigit(static_cast<unsigned char>(buf[i])) || buf[i] == '_')) ++i;
            } else {
                while (i < lineEnd) {
                    const char nc = buf[i];
                    if ((nc >= '0' && nc <= '9') || nc == '.' || nc == '_' || nc == 'e' || nc == 'E') {
                        ++i;
                        if ((nc == 'e' || nc == 'E') && i < lineEnd && (buf[i] == '+' || buf[i] == '-')) ++i;
                    } else {
                        break;
                    }
                }
            }
            emit(nStart, i, colNumber);
            prevWasDefOrClass = false;
            continue;
        }

        if (isPyIdentStart(ch)) {
            const std::size_t idStart = i++;
            while (i < lineEnd && isPyIdentChar(static_cast<unsigned char>(buf[i]))) ++i;
            const std::size_t idLen = i - idStart;
            if (isPythonKeywordToken(buf.data() + idStart, idLen)) {
                emit(idStart, i, colKeyword);
                prevWasDefOrClass = (idLen == 3u && std::memcmp(buf.data() + idStart, "def", 3u) == 0) ||
                                    (idLen == 5u && std::memcmp(buf.data() + idStart, "class", 5u) == 0);
            } else {
                std::size_t look = i;
                while (look < lineEnd && buf[look] == ' ') ++look;
                const bool isCallOrDef = prevWasDefOrClass || (look < lineEnd && buf[look] == '(');
                const ImU32 tokCol = isCallOrDef
                    ? colFunc
                    : (isPythonBuiltinToken(buf.data() + idStart, idLen) ? colBuiltin : colDefault);
                emit(idStart, i, tokCol);
                prevWasDefOrClass = false;
            }
            continue;
        }

        if (ch != ' ' && ch != '\t') {
            prevWasDefOrClass = false;
        }
        const bool isOp = (ch == '(' || ch == ')' || ch == '[' || ch == ']' || ch == '{' || ch == '}' ||
                           ch == ':' || ch == ',' || ch == '=' || ch == '+' || ch == '-' || ch == '*' ||
                           ch == '/' || ch == '%' || ch == '<' || ch == '>' || ch == '!' || ch == '.');
        emit(i, i + 1u, isOp ? colPunct : colDefault);
        ++i;
    }
}

std::string normalizeRelProjectPath(std::string raw) {
    for (char& ch : raw) {
        if (ch == '\\') ch = '/';
    }
    auto trimSpace = [](const std::string& s) {
        std::size_t a = 0;
        while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
        std::size_t b = s.size();
        while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
        return s.substr(a, b - a);
    };
    raw = trimSpace(raw);
    while (!raw.empty() && raw.front() == '/') raw.erase(raw.begin());
    while (!raw.empty() && raw.back() == '/') raw.pop_back();
    if (raw.empty() || raw.find(':') != std::string::npos) return {};

    std::vector<std::string> parts;
    std::size_t pos = 0;
    while (pos < raw.size()) {
        std::size_t slash = raw.find('/', pos);
        std::string seg = (slash == std::string::npos) ? raw.substr(pos) : raw.substr(pos, slash - pos);
        if (!seg.empty()) {
            if (seg == "." || seg == ".." || seg == ".codex" || seg == "__pycache__") return {};
            if (parts.empty() && seg == "runs") return {};
            parts.push_back(std::move(seg));
        }
        if (slash == std::string::npos) break;
        pos = slash + 1u;
    }
    if (parts.empty()) return {};
    std::string out;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (i > 0) out.push_back('/');
        out += parts[i];
    }
    return out;
}

std::string resolveEntryFileName(const LiveScenarioItem& item) {
    if (!item.entryFile.empty()) return item.entryFile;
    if (item.scriptPath.size() >= 11u &&
        item.scriptPath.compare(item.scriptPath.size() - 11u, 11u, "scenario.py") == 0) {
        return "scenario.py";
    }
    return "main.py";
}

std::vector<std::string> sortedProjectFileList(const LiveScenarioItem& item) {
    const std::string entry = resolveEntryFileName(item);
    std::vector<std::string> out;
    std::set<std::string> seen;
    out.push_back(entry);
    seen.insert(entry);
    std::vector<std::string> extras;
    for (const auto& f : item.projectFiles) {
        if (!f.empty() && seen.insert(f).second) extras.push_back(f);
    }
    for (const auto& kv : item.fileContents) {
        if (!kv.first.empty() && seen.insert(kv.first).second) extras.push_back(kv.first);
    }
    std::sort(extras.begin(), extras.end(), [](const std::string& a, const std::string& b) {
        const bool aDir = a.find('/') != std::string::npos;
        const bool bDir = b.find('/') != std::string::npos;
        if (aDir != bDir) return !aDir;
        return a < b;
    });
    out.insert(out.end(), extras.begin(), extras.end());
    return out;
}

std::string unsavedBufferKey(const std::string& scenarioId, const std::string& relPath) {
    return scenarioId + "::" + relPath;
}

std::string formatEarthCoordLine(double latDeg, double lonDeg, double altM) {
    const double lat = std::isfinite(latDeg) ? std::clamp(latDeg, -90.0, 90.0) : 22.0;
    const double lon = std::isfinite(lonDeg) ? std::clamp(lonDeg, -180.0, 180.0) : 112.0;
    const double alt = (std::isfinite(altM) && altM > 1.0) ? altM : 26500000.0;
    char altBuf[48];
    if (alt >= 1000000.0) {
        const long long km = static_cast<long long>(std::llround(alt * 1e-3));
        std::snprintf(altBuf, sizeof altBuf, "%lld,%03lld km", km / 1000ll, std::abs(km % 1000ll));
    } else if (alt >= 1000.0) {
        std::snprintf(altBuf, sizeof altBuf, "%.1f km", alt * 1e-3);
    } else {
        std::snprintf(altBuf, sizeof altBuf, "%.0f m", alt);
    }
    char out[128];
    std::snprintf(out, sizeof out, "%.1f°%c  %.1f°%c · %s · WGS-84",
                  std::abs(lat), lat >= 0.0 ? 'N' : 'S',
                  std::abs(lon), lon >= 0.0 ? 'E' : 'W',
                  altBuf);
    return out;
}

std::string escapePyString(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8u);
    for (char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') continue;
        else out.push_back(c);
    }
    return out;
}

enum class ButtonGlyph : int {
    None = 0,
    Play,
    External,
    Plus,
};

struct ButtonPalette {
    ImVec4 bg;
    ImVec4 hover;
    ImVec4 active;
    ImVec4 border;
    ImVec4 text;
    ImU32 iconCol;
};

bool drawStyledButton(const char* label, ImVec2 size, const ButtonPalette& pal,
                      float u, ButtonGlyph glyph = ButtonGlyph::None, bool enabled = true) {
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * u);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * u, 6.0f * u));
    ImGui::PushStyleColor(ImGuiCol_Button, enabled ? pal.bg : tint(0.08f, 0.11f, 0.17f, 0.72f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, enabled ? pal.hover : tint(0.08f, 0.11f, 0.17f, 0.72f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, enabled ? pal.active : tint(0.08f, 0.11f, 0.17f, 0.72f));
    ImGui::PushStyleColor(ImGuiCol_Border, enabled ? pal.border : tint(0.18f, 0.24f, 0.34f, 0.55f));
    ImGui::PushStyleColor(ImGuiCol_Text, enabled ? pal.text : tint(0.42f, 0.50f, 0.62f, 0.85f));

    std::string padded;
    const char* effectiveLabel = label;
    const float iconReserve = (glyph != ButtonGlyph::None) ? (14.0f * u) : 0.0f;
    if (glyph != ButtonGlyph::None) {
        padded = std::string("    ") + label;
        effectiveLabel = padded.c_str();
    }

    const bool clicked = ImGui::Button(effectiveLabel, size) && enabled;

    if (glyph != ButtonGlyph::None) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 rMin = ImGui::GetItemRectMin();
        const ImVec2 rMax = ImGui::GetItemRectMax();
        const float cy = (rMin.y + rMax.y) * 0.5f;
        const char* hashPos = std::strstr(effectiveLabel, "##");
        const ImVec2 paddedSz = hashPos ? ImGui::CalcTextSize(effectiveLabel, hashPos) : ImGui::CalcTextSize(effectiveLabel);
        const float btnW = rMax.x - rMin.x;
        const float textStartX = rMin.x + std::max(6.0f * u, (btnW - paddedSz.x) * 0.5f);
        const float ix = std::max(rMin.x + 8.0f * u, textStartX + iconReserve * 0.35f);
        const ImU32 ic = enabled ? pal.iconCol : colour(106, 126, 152, 195);
        if (glyph == ButtonGlyph::Play) {
            drawPlayTriangle(dl, ix - 2.0f * u, cy, 7.2f * u, 8.6f * u, ic);
        } else if (glyph == ButtonGlyph::External) {
            drawExternalArrowIcon(dl, ix + 1.0f * u, cy, 5.0f * u, ic, u);
        } else if (glyph == ButtonGlyph::Plus) {
            const float r = 4.4f * u;
            const float lw = std::max(1.4f, 1.5f * u);
            dl->AddLine(ImVec2(ix + 1.0f * u - r, cy), ImVec2(ix + 1.0f * u + r, cy), ic, lw);
            dl->AddLine(ImVec2(ix + 1.0f * u, cy - r), ImVec2(ix + 1.0f * u, cy + r), ic, lw);
        }
    }

    ImGui::PopStyleColor(5);
    ImGui::PopStyleVar(3);
    return clicked;
}

// =============================================================================
// Dynamic std::string Callback for ImGui::InputTextMultiline (Unlimited Script Size)
// =============================================================================

struct CodeEditorCallbackCtx {
    std::string* str = nullptr;
    int* cursorLine = nullptr;
    int* cursorCol = nullptr;
    int* cursorBytePos = nullptr;
    int* pendingJumpByte = nullptr;
    int* pendingJumpSelEnd = nullptr;
    bool convertTabToSpaces = true;
};

int codeEditorInputCallback(ImGuiInputTextCallbackData* data) {
    auto* ctx = static_cast<CodeEditorCallbackCtx*>(data->UserData);
    if (!ctx || !ctx->str) return 0;

    if (data->EventFlag == ImGuiInputTextFlags_CallbackResize) {
        ctx->str->resize(static_cast<std::size_t>(data->BufTextLen));
        data->Buf = ctx->str->data();
    } else if (data->EventFlag == ImGuiInputTextFlags_CallbackCharFilter) {
        // Intercept raw Tab so we insert 4 clean spaces in CallbackAlways/text handling
        if (ctx->convertTabToSpaces && data->EventChar == '\t') {
            return 1;
        }
    } else if (data->EventFlag == ImGuiInputTextFlags_CallbackAlways) {
        // Apply programmatic jump / find-match selection cleanly inside ImGui's own edit state
        if (ctx->pendingJumpByte && *ctx->pendingJumpByte >= 0) {
            const int jb = std::clamp(*ctx->pendingJumpByte, 0, data->BufTextLen);
            const int je = (ctx->pendingJumpSelEnd && *ctx->pendingJumpSelEnd >= jb)
                               ? std::clamp(*ctx->pendingJumpSelEnd, jb, data->BufTextLen)
                               : jb;
            data->CursorPos = je;
            data->SelectionStart = jb;
            data->SelectionEnd = je;
            *ctx->pendingJumpByte = -1;
            if (ctx->pendingJumpSelEnd) *ctx->pendingJumpSelEnd = -1;
        }
        // Smart 4-space Tab insertion when Tab pressed in focused code editor
        if (ctx->convertTabToSpaces && ImGui::IsKeyPressed(ImGuiKey_Tab, true) && !ImGui::GetIO().KeyCtrl && !ImGui::GetIO().KeyAlt) {
            if (ImGui::GetIO().KeyShift) {
                // Shift+Tab: unindent current line by up to 4 spaces
                int ls = std::clamp(data->CursorPos, 0, data->BufTextLen);
                while (ls > 0 && data->Buf[ls - 1] != '\n') --ls;
                int rm = 0;
                while (rm < 4 && ls + rm < data->BufTextLen && data->Buf[ls + rm] == ' ') ++rm;
                if (rm > 0) {
                    data->DeleteChars(ls, rm);
                }
            } else {
                if (data->HasSelection()) {
                    const int s0 = std::min(data->SelectionStart, data->SelectionEnd);
                    const int s1 = std::max(data->SelectionStart, data->SelectionEnd);
                    data->DeleteChars(s0, s1 - s0);
                }
                data->InsertChars(data->CursorPos, "    ");
            }
        }
        // Smart Python auto-indentation on Enter (preserves leading spaces + adds 4 spaces after ':')
        if (ImGui::IsKeyPressed(ImGuiKey_Enter, true) && !ImGui::GetIO().KeyCtrl && !ImGui::GetIO().KeyAlt) {
            const int posNow = std::clamp(data->CursorPos, 0, data->BufTextLen);
            if (posNow > 0 && data->Buf[posNow - 1] == '\n') {
                // Find previous line bounds
                int prevEnd = posNow - 1;
                int prevStart = prevEnd;
                while (prevStart > 0 && data->Buf[prevStart - 1] != '\n') --prevStart;
                int spaces = 0;
                while (prevStart + spaces < prevEnd && data->Buf[prevStart + spaces] == ' ') ++spaces;
                int trimmedEnd = prevEnd;
                while (trimmedEnd > prevStart && (data->Buf[trimmedEnd - 1] == ' ' || data->Buf[trimmedEnd - 1] == '\r')) {
                    --trimmedEnd;
                }
                const bool endsWithColon = (trimmedEnd > prevStart && data->Buf[trimmedEnd - 1] == ':');
                const int totalIndent = std::min(64, spaces + (endsWithColon ? 4 : 0));
                if (totalIndent > 0) {
                    std::string indentStr(static_cast<std::size_t>(totalIndent), ' ');
                    data->InsertChars(posNow, indentStr.c_str());
                }
            }
        }
        const int pos = std::clamp(data->CursorPos, 0, data->BufTextLen);
        if (ctx->cursorBytePos) {
            *ctx->cursorBytePos = pos;
        }
        if (ctx->cursorLine && ctx->cursorCol) {
            int line = 1;
            int col = 1;
            for (int i = 0; i < pos; ++i) {
                const unsigned char b = static_cast<unsigned char>(data->Buf[i]);
                if (b == '\n') {
                    ++line;
                    col = 1;
                } else if ((b & 0xC0u) != 0x80u) {
                    ++col;
                }
            }
            *ctx->cursorLine = line;
            *ctx->cursorCol = col;
        }
    }
    return 0;
}

} // namespace

// =============================================================================
// Public Static Helpers: Glyph Seed, Fonts, Python Quick Syntax Check
// =============================================================================

const char* ScenarioHubGui::productGlyphSeedText() noexcept {
    return "°±·×≤≥—…→←↗▲▼▾●○◐★☆【】（）《》：；，。！？、“”‘’"
           "实时场景工作台物理推演双向同步内置服务在线离线复制地址已复制关闭刷新"
           "实时场景列表搜索新建克隆删除确认取消暂无衍生回放勾选同步生成运行后"
           "计算中源自启动随机种子空每次保存脚本外部编辑器打开修改自动未保存"
           "行数第列共控制台语法校验通过错误未闭合括号字符串检测到缺失"
           "场景重启切回光照海况天气生效写实录制点击展开收起创建目录归档"
           "工程代码载具大纲航电栏底栏态势机载雷达谱飞控回放记录载具列表目录文件"
           "下属回放分屏编辑保存重载新建文件简介可选入口播放停止单步暂停继续图层"
           "雷达扫描波束与锁控电子干扰波瓣测向射线数据链火控包线气象条带"
           "名称机型海高空速航向状态当前场景无实体当前无聚焦载具场景载具路径无效"
           "中国海军美国三航母编队起降辽宁舰山东舰福建舰福特号尼米兹号滑跃电磁弹射"
           "蒸汽阻拦索硬管软管远距会合空中加油预警机指挥超视距体系空战视距近距格斗"
           "跑道侧风着陆擦烟极端防撞碰撞验证"
           "指挥大厅任务中心多域航空仿真精选想定自由出击生成器录像回放馆训练场"
           "全部中美舰载特种机搜索机型旧金山国际机场高空训练区"
           "晴朗午后破晓黄金黄昏夜间晴空少云多云阴雨场景默认跟随太阳高度角当地时钟恢复"
           "场景库视角追踪环绕正北总览自由机头视线一致导弹发射自动切弹跟随重置"
           "全开全关雷达走廊导引头烧穿电子干扰锥侦察误差椭球武器射程门导航"
           "工程透视挂载态洁净态极瓣对比机身内部油箱发动机质心舵面末段杀伤复盘破片射线超压球命中"
           "实体区域上方隐藏云层柔和边缘除云除烟体积尾迹火烟热浪姿态飞行轨迹带高度垂线幕帘地面投影网格标牌"
           "着色方案红蓝阵营马赫数过载保留时长战争迷雾双视界裁判真值纯智能体左右同步分屏对比"
           "当地太阳时系统实时阴天风浪等级渲染分辨率输出窗口面板布局小字号紧凑标准宽松宽度"
           "代码外部打开运行中空域就绪倍速极慢半速快进双击名称标签路径自动级录停高度速度待机去云雾飘带帘距识选预"
           "↑↓日志清空自动滚动标签页增删改编辑小面板库拖拽恢复默认航母水动力甲板风排水量轴功率舵角横倾波高"
           "弹射阻拦索清场禁飞加油机受油对接输油管长偏角松弛大气温压密湿度近地告警拉起地形余度实体列表上移下移移除添加"
           "实时运行事件流空空弹空面弹航弹副油箱挂点待发在架已离架离架全机质量留空质心主旋翼总推力起落架放下收起收放接地襟翼减速板"
           "机身正常坠毁发散角速率航炮余弹友链节点融合航迹属性友方敌方未知精度呼号角色间距干扰漂移锁星惯导标称"
           "态势与感知飞控与动力武器与链路舰载与环境主飞行仪表动力推力燃油质心舵面机体武器挂载数据链协同指控"
           "舰载机甲板作业空中加油遥测大气环境地形余度相机跟随已跟随取消跟随波浪纵摇横摇升沉风向顶风侧风拉起告警"
           "软件版本热更新检查新立即下载增量完整包校验性安全解压应用重启发布时间说明进度已是最原独立构建源码开发服务器保留本地在线地图缓存配置发现就绪失败诊断上报能卡顿监控帧峰值中位进程内存一键上传号打开目录崩溃异常严重选填描述现象掉次功无边框模式"
           "离线高清资源卫星影像全球海陆掩膜云层体积包含文件瓦片磁盘可用空间剩余约分秒装完成删临时压包优先补齐联网未覆区重试清单刷修护"
           "不个为于仍供匹坏备容并情或所持按损提支有析盖看缩至获设详读足需链接直"
           "超远程拦截自定义查找替换跳行全部上一个下一个区分大小写匹配无匹配外部编辑器配置浏览可执行程序启动参数模板光标行号"
           "推荐恢复检测记事本初始化引擎进程大气云海实体模型初始视角取消返回推演加载请稍候正在准备就绪缩进空格"
           "导出入拖拽放包压缩档支持享覆盖松开鼠标文件夹仅效归档批重名冲突编号跳过项总计字节限超拦截符号链接缺口也方式变更同步索引对象非法拒绝少"
           "野鼬鼠防空压制阵地咆哮者波段反辐射静默冷发射"
           "曲线分析书签脱靶掠过交会几何接近信号能源座舱警报多普勒传播延迟采集样本无锁控一键到同失能黑灰红视脑供血抗荷倍缩";
}

ProductFonts ScenarioHubGui::installProductFonts(ImGuiIO& io,
                                                 const std::filesystem::path& cjkFontPath,
                                                 float dpiScale) {
    ProductFonts out{};
    const float dpi = std::clamp(dpiScale, 1.0f, 2.2f);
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

    // Unified font size matching the classic Viewer base HUD font (21.0f * dpi).
    constexpr float kUnifiedFontLogicalPx = 21.0f;
    ImFont* boldUnified    = addTier(boldPath,    kUnifiedFontLogicalPx, 1);
    ImFont* regularUnified = addTier(regularPath, kUnifiedFontLogicalPx, 2);
    out.title     = boldUnified;
    out.header    = boldUnified;
    out.cardTitle = boldUnified;
    out.body      = regularUnified;
    out.micro     = regularUnified;

    // Monospace code font at the exact same unified 21.0f * dpi size: Cascadia Mono (crisp modern
    // programming face shipped with Windows 11 / Terminal) preferred, Consolas as fallback; CJK merged.
    std::filesystem::path consolaPath("C:/Windows/Fonts/consola.ttf");
    for (const char* monoCand : {"C:/Windows/Fonts/CascadiaMono.ttf", "C:/Windows/Fonts/CascadiaCode.ttf"}) {
        if (std::filesystem::is_regular_file(monoCand, ec)) {
            consolaPath = monoCand;
            break;
        }
    }
    if (std::filesystem::is_regular_file(consolaPath, ec)) {
        ImFontConfig monoCfg;
        monoCfg.OversampleH = 2;
        monoCfg.OversampleV = 1;
        monoCfg.PixelSnapH = true;
        out.code = io.Fonts->AddFontFromFileTTF(consolaPath.string().c_str(), std::round(kUnifiedFontLogicalPx * dpi),
                                                &monoCfg, io.Fonts->GetGlyphRangesDefault());
        if (out.code) {
            // Build non-ASCII CJK range (>= 0x0100) so ASCII remains strictly Consolas monospace!
            static ImVector<ImWchar> sCjkOnlyRanges;
            sCjkOnlyRanges.clear();
            for (int i = 0; i + 1 < sGlyphRanges.Size && sGlyphRanges[i] != 0; i += 2) {
                ImWchar r0 = sGlyphRanges[i];
                ImWchar r1 = sGlyphRanges[i + 1];
                if (r1 < 0x0100) continue;
                if (r0 < 0x0100) r0 = 0x0100;
                sCjkOnlyRanges.push_back(r0);
                sCjkOnlyRanges.push_back(r1);
            }
            sCjkOnlyRanges.push_back(0);
            if (sCjkOnlyRanges.Size > 1) {
                ImFontConfig mergeCfg;
                mergeCfg.MergeMode = true;
                mergeCfg.OversampleH = 1;
                mergeCfg.OversampleV = 1;
                mergeCfg.PixelSnapH = true;
                io.Fonts->AddFontFromFileTTF(regularPath.string().c_str(), std::round(kUnifiedFontLogicalPx * dpi),
                                             &mergeCfg, sCjkOnlyRanges.Data);
            }
        }
    }
    if (!out.code) {
        out.code = out.body;
    }

    out.loaded = (out.title && out.header && out.cardTitle && out.body && out.micro);
    gProductFonts = out;
    return out;
}

const ProductFonts& ScenarioHubGui::productFonts() noexcept {
    return gProductFonts;
}

bool ScenarioHubGui::quickCheckPythonSyntax(const std::string& code, std::string& outMessage) {
    bool hasNonSpace = false;
    for (char c : code) {
        if (!std::isspace(static_cast<unsigned char>(c))) {
            hasNonSpace = true;
            break;
        }
    }
    if (!hasNonSpace) {
        outMessage = "脚本内容为空，请编写 SCENARIO_META 与 setup(sim) 函数";
        return false;
    }

    struct OpenDelim {
        char ch;
        int line;
    };
    std::vector<OpenDelim> stack;
    int line = 1;
    bool inString = false;
    bool tripleQuote = false;
    char quoteChar = 0;
    int stringStartLine = 1;
    bool inComment = false;

    const std::size_t n = code.size();
    for (std::size_t i = 0; i < n; ++i) {
        const char c = code[i];
        if (c == '\n') {
            if (inString && !tripleQuote) {
                char buf[96];
                std::snprintf(buf, sizeof buf, "第 %d 行：字符串字面量未闭合", stringStartLine);
                outMessage = buf;
                return false;
            }
            inComment = false;
            ++line;
            continue;
        }
        if (inComment) continue;

        if (inString) {
            if (c == '\\') {
                if (i + 1 < n && code[i + 1] != '\n') ++i;
                continue;
            }
            if (tripleQuote) {
                if (c == quoteChar && i + 2 < n && code[i + 1] == quoteChar && code[i + 2] == quoteChar) {
                    inString = false;
                    tripleQuote = false;
                    i += 2;
                }
            } else if (c == quoteChar) {
                inString = false;
            }
            continue;
        }

        if (c == '#') {
            inComment = true;
            continue;
        }
        if (c == '\'' || c == '"') {
            inString = true;
            quoteChar = c;
            stringStartLine = line;
            if (i + 2 < n && code[i + 1] == c && code[i + 2] == c) {
                tripleQuote = true;
                i += 2;
            } else {
                tripleQuote = false;
            }
            continue;
        }
        if (c == '(' || c == '[' || c == '{') {
            stack.push_back({c, line});
        } else if (c == ')' || c == ']' || c == '}') {
            const char need = (c == ')') ? '(' : (c == ']') ? '[' : '{';
            if (stack.empty() || stack.back().ch != need) {
                char buf[96];
                std::snprintf(buf, sizeof buf, "第 %d 行：括号 '%c' 不匹配", line, c);
                outMessage = buf;
                return false;
            }
            stack.pop_back();
        }
    }

    if (inString) {
        char buf[96];
        std::snprintf(buf, sizeof buf, "第 %d 行：多行字符串未闭合", stringStartLine);
        outMessage = buf;
        return false;
    }
    if (!stack.empty()) {
        char buf[96];
        std::snprintf(buf, sizeof buf, "第 %d 行：括号 '%c' 未闭合", stack.back().line, stack.back().ch);
        outMessage = buf;
        return false;
    }

    const bool hasSetup = (code.find("def setup(") != std::string::npos);
    const bool hasMeta = (code.find("SCENARIO_META") != std::string::npos);
    if (!hasSetup) {
        outMessage = "Python 语法校验通过（提示：建议定义 def setup(sim): 入口函数）";
        return true;
    }
    if (!hasMeta) {
        outMessage = "Python 语法校验通过 · 已检测到 setup(sim)（可选添加 SCENARIO_META 字典）";
        return true;
    }
    outMessage = "Python 语法校验通过 · 已检测到 SCENARIO_META 与 setup(sim)";
    return true;
}

// =============================================================================
// Lifecycle, State Management & Action Queue
// =============================================================================

ScenarioHubGui::ScenarioHubGui(std::shared_ptr<ViewerControls> controls)
    : controls_(std::move(controls)) {
    if (controls_) {
        controls_->mcpOnline.store(mcpOnline_, std::memory_order_relaxed);
        controls_->mcpPort.store(parsePortFromUrl(mcpEndpointUrl_, 19540), std::memory_order_relaxed);
    }
}

LiveScenarioItem* ScenarioHubGui::findScenarioMutable(const std::string& id) const noexcept {
    for (auto& item : liveScenarios_) {
        if (item.id == id) return &item;
    }
    return nullptr;
}

const LiveScenarioItem* ScenarioHubGui::findScenarioById(const std::string& id) const noexcept {
    for (const auto& item : liveScenarios_) {
        if (item.id == id) return &item;
    }
    return nullptr;
}

const LiveScenarioItem* ScenarioHubGui::findSelectedScenario() const noexcept {
    if (liveScenarios_.empty()) return nullptr;
    for (const auto& item : liveScenarios_) {
        if (item.id == selectedScenarioId_) return &item;
    }
    return &liveScenarios_.front();
}

void ScenarioHubGui::loadSelectedCodeIntoEditor(const LiveScenarioItem* item) const {
    if (!item) {
        editorBuffer_.clear();
        loadedEditorCode_.clear();
        editorLoadedScenarioId_.clear();
        editorLoadedRelPath_.clear();
        editorDirty_ = false;
        editorCursorLine_ = 1;
        editorCursorCol_ = 1;
        editorCursorBytePos_ = 0;
        return;
    }
    const std::string entry = resolveEntryFileName(*item);
    std::string targetFile = entry;
    if (auto it = activeFileByScenario_.find(item->id); it != activeFileByScenario_.end() && !it->second.empty()) {
        targetFile = it->second;
    } else if (!item->activeFile.empty()) {
        targetFile = item->activeFile;
    }
    loadProjectFileIntoEditor(item, targetFile, false);
}

void ScenarioHubGui::loadProjectFileIntoEditor(const LiveScenarioItem* item,
                                               const std::string& relPath,
                                               bool emitSelectIfMissing) const {
    if (!item) {
        loadSelectedCodeIntoEditor(nullptr);
        return;
    }
    // Preserve any unsaved buffer for the previously loaded file before switching.
    if (!editorLoadedScenarioId_.empty() && !editorLoadedRelPath_.empty() &&
        (editorLoadedScenarioId_ != item->id || editorLoadedRelPath_ != relPath)) {
        const std::string prevKey = unsavedBufferKey(editorLoadedScenarioId_, editorLoadedRelPath_);
        if (editorDirty_) {
            unsavedFileBuffers_[prevKey] = editorBuffer_;
        } else {
            unsavedFileBuffers_.erase(prevKey);
        }
    }

    const std::string entry = resolveEntryFileName(*item);
    const std::string chosen = relPath.empty() ? entry : relPath;
    selectedScenarioId_ = item->id;
    activeFileByScenario_[item->id] = chosen;
    auto& tabs = openFileTabsByScenario_[item->id];
    if (std::find(tabs.begin(), tabs.end(), chosen) == tabs.end()) {
        tabs.push_back(chosen);
    }

    std::string baseContent;
    bool foundCached = false;
    if (auto it = item->fileContents.find(chosen); it != item->fileContents.end()) {
        baseContent = it->second;
        foundCached = true;
    } else if (chosen == entry) {
        baseContent = item->pythonCode;
        foundCached = true;
    }

    const std::string key = unsavedBufferKey(item->id, chosen);
    if (auto uIt = unsavedFileBuffers_.find(key); uIt != unsavedFileBuffers_.end()) {
        editorBuffer_ = uIt->second;
        loadedEditorCode_ = baseContent;
        editorDirty_ = (editorBuffer_ != loadedEditorCode_);
    } else {
        editorBuffer_ = baseContent;
        loadedEditorCode_ = baseContent;
        editorDirty_ = false;
    }
    editorLoadedScenarioId_ = item->id;
    editorLoadedRelPath_ = chosen;
    editorCursorLine_ = 1;
    editorCursorCol_ = 1;
    editorCursorBytePos_ = 0;

    if (!foundCached && emitSelectIfMissing) {
        WorkbenchAction act{};
        act.kind = WorkbenchAction::Kind::SelectProjectFile;
        act.scenarioId = item->id;
        act.relFilePath = chosen;
        queueAction(std::move(act));
    }
}

void ScenarioHubGui::queueAction(WorkbenchAction action) const {
    pendingWorkbenchActions_.push_back(std::move(action));
}

std::string ScenarioHubGui::makeUniqueScenarioId(const std::string& base) const {
    auto exists = [&](const std::string& candidate) {
        for (const auto& item : liveScenarios_) {
            if (item.id == candidate) return true;
        }
        return false;
    };

    std::string cleanBase;
    cleanBase.reserve(base.size());
    for (char ch : base) {
        const unsigned char uc = static_cast<unsigned char>(ch);
        if (std::isalnum(uc) || ch == '_') {
            cleanBase.push_back(static_cast<char>(std::tolower(uc)));
        } else if (ch == '-' || ch == ' ') {
            cleanBase.push_back('_');
        }
    }
    if (cleanBase.empty()) cleanBase = "scene";

    if (!exists(cleanBase)) return cleanBase;
    for (int idx = 1; idx < 1000; ++idx) {
        char buf[160];
        std::snprintf(buf, sizeof buf, "%s_%02d", cleanBase.c_str(), idx);
        if (!exists(buf)) return buf;
    }
    return cleanBase + "_new";
}

std::string ScenarioHubGui::makeStarterPythonScript(const std::string& id, const std::string& title) {
    std::string code;
    code.reserve(768);
    code += "SCENARIO_META = {\n";
    code += "    \"id\": \"" + escapePyString(id) + "\",\n";
    code += "    \"title\": \"" + escapePyString(title) + "\",\n";
    code += "    \"description\": \"实时物理推演场景\",\n";
    code += "    \"tags\": [\"实时计算\", \"自定义\"],\n";
    code += "    \"origin_lat\": 37.62,\n";
    code += "    \"origin_lon\": -122.38,\n";
    code += "    \"local_solar_hour\": 14.2,\n";
    code += "    \"weather\": \"few\",\n";
    code += "    \"sea_state\": 3,\n";
    code += "    \"default_view\": \"realistic\",\n";
    code += "}\n\n";
    code += "def setup(sim):\n";
    code += "    sim.add_aircraft(\n";
    code += "        callsign=\"blue-lead-1\",\n";
    code += "        aircraft_type=\"jsbsim:f16c\",\n";
    code += "        side=\"blue\",\n";
    code += "        lat=37.62,\n";
    code += "        lon=-122.45,\n";
    code += "        alt_m=3000.0,\n";
    code += "        heading_deg=90.0,\n";
    code += "        speed_ms=230.0,\n";
    code += "    )\n\n";
    code += "def on_step(sim, t, dt):\n";
    code += "    pass\n";
    return code;
}

std::string ScenarioHubGui::makeEmptyEarthPythonScript(const std::string& id,
                                                       const std::string& title,
                                                       const std::string& description) {
    std::string code;
    code.reserve(512);
    code += "SCENARIO_META = {\n";
    code += "    \"id\": \"" + escapePyString(id) + "\",\n";
    code += "    \"title\": \"" + escapePyString(title.empty() ? id : title) + "\",\n";
    if (!description.empty()) {
        code += "    \"description\": \"" + escapePyString(description) + "\",\n";
    }
    code += "    \"local_solar_hour\": 14.0,\n";
    code += "    \"weather\": \"few\",\n";
    code += "    \"sea_state\": 3,\n";
    code += "}\n\n";
    code += "def setup(sim):\n";
    code += "    pass\n\n";
    code += "def on_step(sim, t, dt):\n";
    code += "    pass\n";
    return code;
}

void ScenarioHubGui::setScenarios(const std::vector<LiveScenarioItem>& items) {
    // Preserve previously cached multi-file contents when a registry refresh omits non-entry file bodies.
    std::unordered_map<std::string, std::unordered_map<std::string, std::string>> prevContents;
    for (const auto& oldItem : liveScenarios_) {
        if (!oldItem.fileContents.empty()) {
            prevContents[oldItem.id] = oldItem.fileContents;
        }
    }

    liveScenarios_ = items;
    std::set<std::string> validIds;
    for (auto& item : liveScenarios_) {
        validIds.insert(item.id);
        item.entryFile = resolveEntryFileName(item);
        if (item.activeFile.empty()) item.activeFile = item.entryFile;
        if (auto pIt = prevContents.find(item.id); pIt != prevContents.end()) {
            for (const auto& kv : pIt->second) {
                if (kv.first != item.entryFile && item.fileContents.find(kv.first) == item.fileContents.end()) {
                    item.fileContents[kv.first] = kv.second;
                }
            }
        }
        if (!item.pythonCode.empty() && item.fileContents.find(item.entryFile) == item.fileContents.end()) {
            item.fileContents[item.entryFile] = item.pythonCode;
        } else if (item.pythonCode.empty()) {
            if (auto fIt = item.fileContents.find(item.entryFile); fIt != item.fileContents.end()) {
                item.pythonCode = fIt->second;
            }
        }
        item.projectFiles = sortedProjectFileList(item);
    }

    // Prune closed/deleted scenarios from open project tabs.
    openProjectTabs_.erase(
        std::remove_if(openProjectTabs_.begin(), openProjectTabs_.end(),
                       [&](const std::string& id) { return validIds.find(id) == validIds.end(); }),
        openProjectTabs_.end());

    if (liveScenarios_.empty()) {
        selectedScenarioId_.clear();
        loadSelectedCodeIntoEditor(nullptr);
        confirmDeleteId_.clear();
        if (controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed)) {
            controls_->activeWorkspaceTab.store(0, std::memory_order_relaxed);
        }
        return;
    }

    const LiveScenarioItem* found = findScenarioById(selectedScenarioId_);
    if (!found) {
        confirmDeleteId_.clear();
        loadSelectedCodeIntoEditor(&liveScenarios_.front());
        return;
    }

    // Preserve unsaved local edits; otherwise sync disk/MCP updates transparently.
    const std::string openFile = editorLoadedRelPath_.empty() ? found->entryFile : editorLoadedRelPath_;
    if (editorLoadedScenarioId_ == found->id && !editorDirty_) {
        std::string refreshedCode;
        bool hasRefreshed = false;
        if (auto fIt = found->fileContents.find(openFile); fIt != found->fileContents.end()) {
            refreshedCode = fIt->second;
            hasRefreshed = true;
        } else if (openFile == found->entryFile) {
            refreshedCode = found->pythonCode;
            hasRefreshed = true;
        }
        if (hasRefreshed && refreshedCode != loadedEditorCode_) {
            editorBuffer_ = refreshedCode;
            loadedEditorCode_ = refreshedCode;
            externalSyncFlag_ = true;
            externalSyncScenarioId_ = found->id;
        }
    }
}

void ScenarioHubGui::setProjectFileContent(const std::string& scenarioId,
                                           const std::string& relPath,
                                           const std::string& content) {
    if (scenarioId.empty() || relPath.empty()) return;
    if (auto* item = findScenarioMutable(scenarioId)) {
        const std::string entry = resolveEntryFileName(*item);
        item->fileContents[relPath] = content;
        if (relPath == entry) {
            item->pythonCode = content;
        }
        if (std::find(item->projectFiles.begin(), item->projectFiles.end(), relPath) == item->projectFiles.end()) {
            item->projectFiles.push_back(relPath);
            item->projectFiles = sortedProjectFileList(*item);
        }
    }
    if (editorLoadedScenarioId_ == scenarioId && editorLoadedRelPath_ == relPath) {
        if (!editorDirty_ || loadedEditorCode_.empty()) {
            editorBuffer_ = content;
            loadedEditorCode_ = content;
            editorDirty_ = false;
            externalSyncFlag_ = true;
            externalSyncScenarioId_ = scenarioId;
        }
    }
}

void ScenarioHubGui::setActiveVehicleRoster(std::vector<VehicleRosterRow> rows, int selectedIndex) {
    vehicleRoster_ = std::move(rows);
    selectedVehicleIdx_ = selectedIndex;
}

void ScenarioHubGui::setActiveCarriers(std::vector<CarrierRosterRow> carriers) {
    carrierRoster_ = std::move(carriers);
}

void ScenarioHubGui::setAerialRefuelTelemetry(std::vector<RefuelTelemetryRow> rows) {
    refuelTelemetry_ = std::move(rows);
}

void ScenarioHubGui::setEnvironmentTelemetry(EnvTerrainSnapshot env) {
    envTelemetry_ = std::move(env);
}

void ScenarioHubGui::setRightDockLayout(RightDockLayout layout) {
    rightDockLayout_ = sanitizeRightDockLayout(std::move(layout));
}

void ScenarioHubGui::appendLogLine(double simTimeS, std::string text, int level) {
    if (text.empty()) return;
    if (!runtimeLog_.empty() && runtimeLog_.back().text == text && runtimeLog_.back().level == level &&
        std::abs(runtimeLog_.back().simTimeS - simTimeS) < 0.05) {
        return;
    }
    runtimeLog_.push_back(RuntimeLogEntry{simTimeS, level, std::move(text)});
    constexpr std::size_t kMaxLogLines = 300u;
    while (runtimeLog_.size() > kMaxLogLines) {
        runtimeLog_.pop_front();
    }
}

void ScenarioHubGui::clearRuntimeLog() {
    runtimeLog_.clear();
}

void ScenarioHubGui::setUpdateUiState(UpdateUiState state) {
    updateUi_ = std::move(state);
}

void ScenarioHubGui::setDiagnosticUiState(DiagnosticUiState state) {
    diagUi_ = std::move(state);
}

void ScenarioHubGui::setOfflineMapsUiState(OfflineMapsUiState state) {
    mapsUi_ = std::move(state);
}

void ScenarioHubGui::setSceneLoadingState(SceneLoadingState state) {
    sceneLoading_ = std::move(state);
}

void ScenarioHubGui::setExternalEditorConfig(std::string path, std::string args,
                                             std::vector<ExternalEditorPreset> detectedPresets) {
    extEditorPath_ = std::move(path);
    extEditorArgs_ = std::move(args);
    if (!detectedPresets.empty() || detectedEditors_.empty()) {
        detectedEditors_ = std::move(detectedPresets);
    }
    if (!extEditorModalOpen_) {
        std::snprintf(extEditorPathBuf_, sizeof extEditorPathBuf_, "%s", extEditorPath_.c_str());
        std::snprintf(extEditorArgsBuf_, sizeof extEditorArgsBuf_, "%s", extEditorArgs_.c_str());
    }
}

void ScenarioHubGui::setExternalEditorDraftPath(const std::string& path) {
    std::snprintf(extEditorPathBuf_, sizeof extEditorPathBuf_, "%s", path.c_str());
    extEditorStatusMsg_.clear();
}

std::vector<std::string> ScenarioHubGui::recentRuntimeLogLines(std::size_t maxLines) const {
    std::vector<std::string> out;
    const std::size_t count = std::min(maxLines, runtimeLog_.size());
    out.reserve(count);
    const std::size_t start = runtimeLog_.size() - count;
    for (std::size_t i = start; i < runtimeLog_.size(); ++i) {
        const auto& e = runtimeLog_[i];
        char buf[64];
        std::snprintf(buf, sizeof buf, "[T+%.1fs][L%d] ", e.simTimeS, e.level);
        out.push_back(std::string(buf) + e.text);
    }
    return out;
}

std::vector<std::string> ScenarioHubGui::activeEntitySummaryLines() const {
    std::vector<std::string> out;
    out.reserve(vehicleRoster_.size() + carrierRoster_.size());
    for (const auto& v : vehicleRoster_) {
        char buf[192];
        std::snprintf(buf, sizeof buf, "%s (%s/%s): alt=%.0fm spd=%.1fm/s M=%.2f hdg=%.0f %s",
                      v.callsign.c_str(), v.aircraftType.c_str(), v.faction.c_str(),
                      v.altitudeMslM, v.airspeedMs, v.mach, v.headingDeg, v.statusText.c_str());
        out.emplace_back(buf);
    }
    for (const auto& c : carrierRoster_) {
        char buf[192];
        std::snprintf(buf, sizeof buf, "CARRIER %s (%s): spd=%.1fm/s hdg=%.0f roll=%.1f pitch=%.1f SS=%d",
                      c.name.c_str(), c.classLabelZh.c_str(), c.speedMs, c.headingDeg,
                      c.rollDeg, c.pitchDeg, c.seaState);
        out.emplace_back(buf);
    }
    return out;
}

void ScenarioHubGui::setLiveTelemetry(double simTimeS, double fps, const std::string& focusedName,
                                      bool isReplay, const std::string& activeRunId,
                                      std::uint64_t seed, bool recordingDerived) {
    liveSimTimeS_ = simTimeS;
    liveFps_ = fps;
    liveFocusedName_ = focusedName;
    liveIsReplay_ = isReplay;
    liveActiveRunId_ = activeRunId;
    liveSeed_ = seed;
    liveRecordingDerived_ = recordingDerived;
    recordDerivedReplay_ = recordingDerived;
}

std::string ScenarioHubGui::activeOpenFilePath() const {
    if (!editorLoadedRelPath_.empty()) return editorLoadedRelPath_;
    const std::string wsId = activeWorkspaceScenarioId();
    if (!wsId.empty()) {
        if (auto it = activeFileByScenario_.find(wsId); it != activeFileByScenario_.end() && !it->second.empty()) {
            return it->second;
        }
        if (const auto* item = findScenarioById(wsId)) {
            return resolveEntryFileName(*item);
        }
    }
    if (const auto* sel = findSelectedScenario()) {
        return resolveEntryFileName(*sel);
    }
    return "main.py";
}

void ScenarioHubGui::setScenarioThumbnails(std::unordered_map<std::string, std::uintptr_t> texturesByScenarioId,
                                           std::uintptr_t fallbackEarthTex) {
    scenarioThumbnails_ = std::move(texturesByScenarioId);
    fallbackEarthThumbnail_ = fallbackEarthTex;
}

std::uintptr_t ScenarioHubGui::resolveScenarioThumbnail(const std::string& scenarioId) const noexcept {
    if (!scenarioId.empty()) {
        if (const auto it = scenarioThumbnails_.find(scenarioId); it != scenarioThumbnails_.end() && it->second != 0u) {
            return it->second;
        }
    }
    return fallbackEarthThumbnail_;
}

namespace {

std::string trimAsciiCopy(std::string_view sv) {
    std::size_t a = 0u, b = sv.size();
    while (a < b && (sv[a] == ' ' || sv[a] == '\t' || sv[a] == '\r' || sv[a] == '\n')) ++a;
    while (b > a && (sv[b - 1u] == ' ' || sv[b - 1u] == '\t' || sv[b - 1u] == '\r' || sv[b - 1u] == '\n')) --b;
    return std::string(sv.substr(a, b - a));
}

bool isPyIdentChar(char c) {
    const unsigned char u = static_cast<unsigned char>(c);
    return std::isalnum(u) || c == '_';
}

bool isKnownAirModelSlug(const std::string& rawIn) {
    static const std::set<std::string> kSlugs = {
        "a10c", "b52h", "c130j", "c172", "c17a", "cf2", "e3g", "e7a", "e2d", "ea18g",
        "ec130h", "f15c", "f16c", "f22a", "f35a", "f35c", "fa18c", "fa18e", "gripen",
        "h6k", "iris", "j10a", "j15", "j15t", "j16", "j20a", "j35", "kc135r", "kc46a",
        "kj500", "mig29a", "mirage2000", "rafale", "rc135w", "rq4b", "skua", "su25",
        "su27s", "su35", "su57", "typhoon", "u2s", "uh1h", "uh60",
        "sam_s400", "sam_patriot", "sam_hq9", "sam_buk", "sam_sa10", "sam_sa2",
    };
    std::string s = toLowerAscii(rawIn);
    if (s.rfind("jsbsim:", 0) == 0 || s.rfind("surface:", 0) == 0) return true;
    return kSlugs.find(s) != kSlugs.end();
}

/// Strip Python `# ...` comments outside string literals (preserving line structure).
std::string stripPythonCommentsForPreview(const std::string& src) {
    std::string out;
    out.reserve(src.size());
    bool inStr = false;
    bool triple = false;
    char quote = '\0';
    for (std::size_t i = 0u; i < src.size(); ++i) {
        const char c = src[i];
        if (inStr) {
            out.push_back(c);
            if (!triple && c == '\\' && i + 1u < src.size()) {
                out.push_back(src[++i]);
                continue;
            }
            if (triple) {
                if (c == quote && i + 2u < src.size() && src[i + 1u] == quote && src[i + 2u] == quote) {
                    out.push_back(src[++i]);
                    out.push_back(src[++i]);
                    inStr = false;
                    triple = false;
                }
            } else if (c == quote || c == '\n') {
                inStr = false;
            }
            continue;
        }
        if (c == '"' || c == '\'') {
            quote = c;
            inStr = true;
            if (i + 2u < src.size() && src[i + 1u] == c && src[i + 2u] == c) {
                triple = true;
                out.push_back(c);
                out.push_back(src[++i]);
                out.push_back(src[++i]);
            } else {
                triple = false;
                out.push_back(c);
            }
            continue;
        }
        if (c == '#') {
            while (i < src.size() && src[i] != '\n') ++i;
            if (i < src.size()) out.push_back('\n');
            continue;
        }
        out.push_back(c);
    }
    return out;
}

/// Split top-level comma-separated Python call/tuple/list elements respecting quotes and nesting.
std::vector<std::string> splitPyTopLevelComma(const std::string& text) {
    std::vector<std::string> parts;
    std::size_t start = 0u;
    int depth = 0;
    bool inStr = false;
    char q = '\0';
    for (std::size_t i = 0u; i < text.size(); ++i) {
        const char c = text[i];
        if (inStr) {
            if (c == '\\' && i + 1u < text.size()) { ++i; continue; }
            if (c == q) inStr = false;
            continue;
        }
        if (c == '"' || c == '\'') {
            inStr = true;
            q = c;
            continue;
        }
        if (c == '(' || c == '[' || c == '{') {
            ++depth;
        } else if (c == ')' || c == ']' || c == '}') {
            if (depth > 0) --depth;
        } else if (c == ',' && depth == 0) {
            std::string seg = trimAsciiCopy(std::string_view(text).substr(start, i - start));
            if (!seg.empty()) parts.push_back(std::move(seg));
            start = i + 1u;
        }
    }
    if (start < text.size()) {
        std::string seg = trimAsciiCopy(std::string_view(text).substr(start));
        if (!seg.empty()) parts.push_back(std::move(seg));
    }
    return parts;
}

/// Safe recursive-descent evaluator for static Python numeric expressions in scenario setup scripts.
struct PyNumExprEval {
    const std::string& s;
    const std::unordered_map<std::string, double>& vars;
    bool* isRand = nullptr;
    std::size_t p = 0u;
    int depth = 0;

    void skipWs() {
        while (p < s.size() && (s[p] == ' ' || s[p] == '\t' || s[p] == '\r' || s[p] == '\n')) ++p;
    }

    bool parseExpr(double& out) {
        if (++depth > 32) { --depth; return false; }
        bool ok = parseAddSub(out);
        --depth;
        return ok && std::isfinite(out);
    }

    bool parseAddSub(double& out) {
        if (!parseMulDiv(out)) return false;
        while (true) {
            skipWs();
            if (p >= s.size()) break;
            const char op = s[p];
            if (op != '+' && op != '-') break;
            ++p;
            double rhs = 0.0;
            if (!parseMulDiv(rhs)) return false;
            out = (op == '+') ? (out + rhs) : (out - rhs);
        }
        return true;
    }

    bool parseMulDiv(double& out) {
        if (!parseUnary(out)) return false;
        while (true) {
            skipWs();
            if (p >= s.size()) break;
            const char op = s[p];
            if (op != '*' && op != '/') break;
            if (op == '*' && p + 1u < s.size() && s[p + 1u] == '*') {
                p += 2u;
                double rhs = 0.0;
                if (!parseUnary(rhs)) return false;
                out = std::pow(out, rhs);
                continue;
            }
            if (op == '/' && p + 1u < s.size() && s[p + 1u] == '/') {
                p += 2u;
                double rhs = 0.0;
                if (!parseUnary(rhs) || std::abs(rhs) < 1e-12) return false;
                out = std::floor(out / rhs);
                continue;
            }
            ++p;
            double rhs = 0.0;
            if (!parseUnary(rhs)) return false;
            if (op == '*') out *= rhs;
            else {
                if (std::abs(rhs) < 1e-12) return false;
                out /= rhs;
            }
        }
        return true;
    }

    bool parseUnary(double& out) {
        skipWs();
        if (p < s.size() && (s[p] == '+' || s[p] == '-')) {
            const char op = s[p++];
            if (!parseUnary(out)) return false;
            if (op == '-') out = -out;
            return true;
        }
        return parsePrimary(out);
    }

    bool parsePrimary(double& out) {
        skipWs();
        if (p >= s.size()) return false;
        if (s[p] == '(') {
            ++p;
            if (!parseExpr(out)) return false;
            skipWs();
            if (p >= s.size() || s[p] != ')') return false;
            ++p;
            return true;
        }
        const char c = s[p];
        if (std::isdigit(static_cast<unsigned char>(c)) || c == '.') {
            std::string numTok;
            while (p < s.size()) {
                const char ch = s[p];
                if (std::isdigit(static_cast<unsigned char>(ch)) || ch == '.' || ch == 'e' || ch == 'E') {
                    numTok.push_back(ch);
                    ++p;
                } else if (ch == '_') {
                    ++p; // Python numeric separator e.g. 10_000.0
                } else if ((ch == '+' || ch == '-') && !numTok.empty() && (numTok.back() == 'e' || numTok.back() == 'E')) {
                    numTok.push_back(ch);
                    ++p;
                } else {
                    break;
                }
            }
            char* end = nullptr;
            out = std::strtod(numTok.c_str(), &end);
            return end != numTok.c_str() && std::isfinite(out);
        }
        if (std::isalpha(static_cast<unsigned char>(c)) || c == '_') {
            std::size_t id0 = p;
            while (p < s.size() && (isPyIdentChar(s[p]) || s[p] == '.')) ++p;
            const std::string ident = s.substr(id0, p - id0);
            skipWs();
            if (p < s.size() && s[p] == '(') {
                ++p;
                std::vector<double> args;
                skipWs();
                if (p < s.size() && s[p] != ')') {
                    while (true) {
                        double av = 0.0;
                        if (!parseExpr(av)) return false;
                        args.push_back(av);
                        skipWs();
                        if (p < s.size() && s[p] == ',') { ++p; continue; }
                        break;
                    }
                }
                if (p >= s.size() || s[p] != ')') return false;
                ++p;
                std::string fn = ident;
                const std::size_t dot = fn.rfind('.');
                if (dot != std::string::npos) fn = fn.substr(dot + 1u);
                if (fn == "radians" && args.size() == 1u) { out = args[0] * 0.017453292519943295; return true; }
                if (fn == "degrees" && args.size() == 1u) { out = args[0] * 57.29577951308232; return true; }
                if (fn == "cos" && args.size() == 1u) { out = std::cos(args[0]); return true; }
                if (fn == "sin" && args.size() == 1u) { out = std::sin(args[0]); return true; }
                if (fn == "tan" && args.size() == 1u) { out = std::tan(args[0]); return true; }
                if (fn == "sqrt" && args.size() == 1u && args[0] >= 0.0) { out = std::sqrt(args[0]); return true; }
                if (fn == "abs" && args.size() == 1u) { out = std::abs(args[0]); return true; }
                if ((fn == "float" || fn == "int") && args.size() == 1u) { out = args[0]; return true; }
                if (fn == "max" && args.size() >= 2u) { out = *std::max_element(args.begin(), args.end()); return true; }
                if (fn == "min" && args.size() >= 2u) { out = *std::min_element(args.begin(), args.end()); return true; }
                if ((fn == "uniform" || fn == "randint") && args.size() == 2u) {
                    if (isRand) *isRand = true;
                    out = 0.5 * (args[0] + args[1]);
                    return true;
                }
                return false;
            }
            if (auto it = vars.find(ident); it != vars.end()) {
                out = it->second;
                return true;
            }
            const std::size_t dot = ident.rfind('.');
            if (dot != std::string::npos) {
                const std::string tail = ident.substr(dot + 1u);
                if (tail == "pi") { out = 3.14159265358979323846; return true; }
                if (auto it = vars.find(tail); it != vars.end()) {
                    out = it->second;
                    return true;
                }
            }
            return false;
        }
        return false;
    }
};

bool evalPyNumExpr(const std::string& expr, const std::unordered_map<std::string, double>& vars,
                   double& outVal, bool* isRandOut = nullptr) {
    const std::string trimmed = trimAsciiCopy(expr);
    if (trimmed.empty()) return false;
    PyNumExprEval ev{trimmed, vars, isRandOut, 0u, 0};
    double v = 0.0;
    if (!ev.parseExpr(v)) return false;
    ev.skipWs();
    if (ev.p != trimmed.size() || !std::isfinite(v)) return false;
    outVal = v;
    return true;
}

bool resolvePyStringExpr(const std::string& expr, const std::unordered_map<std::string, std::string>& strVars,
                         std::string& outStr) {
    const std::string trimmed = trimAsciiCopy(expr);
    if (trimmed.empty()) return false;
    std::size_t np = 0u;
    if (parsePythonQuotedAt(trimmed, 0u, outStr, np)) {
        // Ensure nothing trailing besides whitespace
        while (np < trimmed.size() && (trimmed[np] == ' ' || trimmed[np] == '\t')) ++np;
        if (np == trimmed.size()) return true;
    }
    if (auto it = strVars.find(trimmed); it != strVars.end()) {
        outStr = it->second;
        return true;
    }
    return false;
}

struct ParsedCallArgs {
    std::vector<std::string> pos;
    std::unordered_map<std::string, std::string> kw;
};

ParsedCallArgs parsePyCallArgs(const std::string& callBody) {
    ParsedCallArgs out;
    for (const std::string& item : splitPyTopLevelComma(callBody)) {
        if (item.empty() || item[0] == '*') continue;
        // Look for top-level `ident = value`
        std::size_t eq = std::string::npos;
        int depth = 0;
        bool inStr = false;
        char q = '\0';
        for (std::size_t i = 0u; i < item.size(); ++i) {
            const char c = item[i];
            if (inStr) {
                if (c == '\\' && i + 1u < item.size()) { ++i; continue; }
                if (c == q) inStr = false;
                continue;
            }
            if (c == '"' || c == '\'') { inStr = true; q = c; continue; }
            if (c == '(' || c == '[' || c == '{') ++depth;
            else if (c == ')' || c == ']' || c == '}') { if (depth > 0) --depth; }
            else if (c == '=' && depth == 0) {
                const bool prevOp = (i > 0u && (item[i - 1u] == '=' || item[i - 1u] == '!' || item[i - 1u] == '<' || item[i - 1u] == '>'));
                const bool nextEq = (i + 1u < item.size() && item[i + 1u] == '=');
                if (!prevOp && !nextEq) {
                    eq = i;
                    break;
                }
            }
        }
        if (eq != std::string::npos) {
            const std::string k = trimAsciiCopy(std::string_view(item).substr(0u, eq));
            const std::string v = trimAsciiCopy(std::string_view(item).substr(eq + 1u));
            bool validIdent = !k.empty();
            for (char ch : k) { if (!isPyIdentChar(ch)) { validIdent = false; break; } }
            if (validIdent) {
                out.kw[k] = v;
                continue;
            }
        }
        out.pos.push_back(item);
    }
    return out;
}

/// Build static numeric/string symbol tables and resolve `lat, lon = offset_deg(...)` statements.
void extractPySymbolTables(const std::string& cleanSrc, double originLat, double originLon,
                           std::unordered_map<std::string, double>& numVars,
                           std::unordered_map<std::string, std::string>& strVars,
                           bool& isRand) {
    numVars["pi"] = 3.14159265358979323846;
    for (const char* k : {"_ORIGIN_LAT", "ORIGIN_LAT", "origin_lat", "BASE_LAT", "LAT0", "lat0", "_LAT0"}) numVars[k] = originLat;
    for (const char* k : {"_ORIGIN_LON", "ORIGIN_LON", "origin_lon", "BASE_LON", "LON0", "lon0", "_LON0"}) numVars[k] = originLon;

    // Split into logical lines (joining lines inside unbalanced parentheses)
    std::vector<std::string> stmts;
    std::string cur;
    int depth = 0;
    bool inStr = false;
    char q = '\0';
    for (std::size_t i = 0u; i < cleanSrc.size(); ++i) {
        const char c = cleanSrc[i];
        if (inStr) {
            cur.push_back(c);
            if (c == '\\' && i + 1u < cleanSrc.size()) { cur.push_back(cleanSrc[++i]); continue; }
            if (c == q) inStr = false;
            continue;
        }
        if (c == '"' || c == '\'') { inStr = true; q = c; cur.push_back(c); continue; }
        if (c == '(' || c == '[' || c == '{') { ++depth; cur.push_back(c); continue; }
        if (c == ')' || c == ']' || c == '}') { if (depth > 0) --depth; cur.push_back(c); continue; }
        if (c == '\n' && depth == 0) {
            std::string t = trimAsciiCopy(cur);
            if (!t.empty()) stmts.push_back(std::move(t));
            cur.clear();
            continue;
        }
        cur.push_back(c);
    }
    if (!cur.empty()) {
        std::string t = trimAsciiCopy(cur);
        if (!t.empty()) stmts.push_back(std::move(t));
    }

    for (const std::string& st : stmts) {
        if (st.rfind("def ", 0) == 0 || st.rfind("class ", 0) == 0 || st.rfind("if ", 0) == 0 ||
            st.rfind("for ", 0) == 0 || st.rfind("while ", 0) == 0 || st.rfind("return ", 0) == 0 ||
            st.rfind("import ", 0) == 0 || st.rfind("from ", 0) == 0) {
            continue;
        }
        // Find top-level '='
        std::size_t eq = std::string::npos;
        int d = 0;
        bool sIn = false;
        char sq = '\0';
        for (std::size_t i = 0u; i < st.size(); ++i) {
            const char c = st[i];
            if (sIn) {
                if (c == '\\' && i + 1u < st.size()) { ++i; continue; }
                if (c == sq) sIn = false;
                continue;
            }
            if (c == '"' || c == '\'') { sIn = true; sq = c; continue; }
            if (c == '(' || c == '[' || c == '{') ++d;
            else if (c == ')' || c == ']' || c == '}') { if (d > 0) --d; }
            else if (c == '=' && d == 0) {
                const bool prevOp = (i > 0u && (st[i - 1u] == '=' || st[i - 1u] == '!' || st[i - 1u] == '<' || st[i - 1u] == '>' ||
                                                st[i - 1u] == '+' || st[i - 1u] == '-' || st[i - 1u] == '*' || st[i - 1u] == '/'));
                const bool nextEq = (i + 1u < st.size() && st[i + 1u] == '=');
                if (!prevOp && !nextEq) { eq = i; break; }
            }
        }
        if (eq == std::string::npos) continue;
        std::string lhs = trimAsciiCopy(std::string_view(st).substr(0u, eq));
        // Strip optional type annotation `x: float`
        if (const std::size_t col = lhs.find(':'); col != std::string::npos && lhs.find(',') == std::string::npos) {
            lhs = trimAsciiCopy(std::string_view(lhs).substr(0u, col));
        }
        const std::string rhs = trimAsciiCopy(std::string_view(st).substr(eq + 1u));
        if (lhs.empty() || rhs.empty()) continue;

        // Case 1: Tuple lat, lon = offset_deg(baseLat, baseLon, northM, eastM)
        if (const std::size_t comma = lhs.find(','); comma != std::string::npos) {
            const std::string v1 = trimAsciiCopy(std::string_view(lhs).substr(0u, comma));
            const std::string v2 = trimAsciiCopy(std::string_view(lhs).substr(comma + 1u));
            bool okIds = !v1.empty() && !v2.empty();
            for (char ch : v1) if (!isPyIdentChar(ch)) okIds = false;
            for (char ch : v2) if (!isPyIdentChar(ch)) okIds = false;
            if (!okIds) continue;
            const std::size_t lp = rhs.find('(');
            if (lp != std::string::npos && rhs.back() == ')') {
                const std::string fnLow = toLowerAscii(trimAsciiCopy(std::string_view(rhs).substr(0u, lp)));
                if (fnLow.find("offset") != std::string::npos || fnLow.find("displace") != std::string::npos ||
                    fnLow.find("move_lat") != std::string::npos) {
                    const ParsedCallArgs ca = parsePyCallArgs(rhs.substr(lp + 1u, rhs.size() - lp - 2u));
                    double bLat = originLat, bLon = originLon, northM = 0.0, eastM = 0.0;
                    bool gotN = false, gotE = false;
                    if (ca.pos.size() >= 4u) {
                        evalPyNumExpr(ca.pos[0], numVars, bLat, &isRand);
                        evalPyNumExpr(ca.pos[1], numVars, bLon, &isRand);
                        gotN = evalPyNumExpr(ca.pos[2], numVars, northM, &isRand);
                        gotE = evalPyNumExpr(ca.pos[3], numVars, eastM, &isRand);
                        if (fnLow.find("km") != std::string::npos) { northM *= 1000.0; eastM *= 1000.0; }
                    } else {
                        if (ca.pos.size() >= 2u) {
                            evalPyNumExpr(ca.pos[0], numVars, bLat, &isRand);
                            evalPyNumExpr(ca.pos[1], numVars, bLon, &isRand);
                        }
                        auto kwEval = [&](const char* k, double& dst, double scale) {
                            if (auto it = ca.kw.find(k); it != ca.kw.end()) {
                                double v = 0.0;
                                if (evalPyNumExpr(it->second, numVars, v, &isRand)) { dst = v * scale; return true; }
                            }
                            return false;
                        };
                        kwEval("lat", bLat, 1.0); kwEval("lat_deg", bLat, 1.0); kwEval("latitude_deg", bLat, 1.0);
                        kwEval("lon", bLon, 1.0); kwEval("lon_deg", bLon, 1.0); kwEval("longitude_deg", bLon, 1.0);
                        gotN = kwEval("north_m", northM, 1.0) || kwEval("dn_m", northM, 1.0) || kwEval("north_km", northM, 1000.0);
                        gotE = kwEval("east_m", eastM, 1.0) || kwEval("de_m", eastM, 1.0) || kwEval("east_km", eastM, 1000.0);
                    }
                    if (gotN && gotE) {
                        const double cosL = std::max(std::cos(bLat * 0.017453292519943295), 1e-4);
                        numVars[v1] = bLat + northM / 111320.0;
                        numVars[v2] = bLon + eastM / (111320.0 * cosL);
                    }
                }
            }
            continue;
        }

        // Case 2: Simple variable assignment
        bool okId = true;
        for (char ch : lhs) if (!isPyIdentChar(ch)) { okId = false; break; }
        if (!okId) continue;

        double numVal = 0.0;
        std::string strVal;
        if (evalPyNumExpr(rhs, numVars, numVal, &isRand)) {
            numVars[lhs] = numVal;
        } else if (resolvePyStringExpr(rhs, strVars, strVal)) {
            strVars[lhs] = strVal;
        }
    }
}

} // namespace

std::size_t ScenarioHubGui::previewEntityCount(const LiveScenarioItem& item) const {
    return getOrBuildTacticalPlot(item).entities.size();
}

std::string ScenarioHubGui::previewOobSummary(const LiveScenarioItem& item) const {
    return getOrBuildTacticalPlot(item).oobSummary;
}

const ScenarioHubGui::TacticalPreviewPlot& ScenarioHubGui::getOrBuildTacticalPlot(const LiveScenarioItem& item) const {
    std::string paramsText;
    if (auto pIt = item.fileContents.find("params.json"); pIt != item.fileContents.end()) {
        paramsText = pIt->second;
    }
    // Combine sibling .py project files (from memory or disk) so multi-file user scenarios resolve cleanly.
    std::string extraPyText;
    std::set<std::string> loadedRel;
    loadedRel.insert(item.entryFile);
    for (const auto& kv : item.fileContents) {
        if (kv.first == item.entryFile) continue;
        if (kv.first.size() >= 3u && kv.first.compare(kv.first.size() - 3u, 3u, ".py") == 0) {
            loadedRel.insert(kv.first);
            if (kv.second.size() <= 65536u) {
                extraPyText += "\n";
                extraPyText += kv.second;
            }
        }
    }
    std::size_t h = std::hash<std::string>{}(item.pythonCode);
    h ^= std::hash<std::string>{}(paramsText) + 0x9e3779b9u + (h << 6) + (h >> 2);
    h ^= std::hash<std::string>{}(extraPyText) + 0x9e3779b9u + (h << 6) + (h >> 2);
    h ^= std::hash<int>{}(static_cast<int>(std::lround(item.originLatDeg * 1000.0))) + 0x9e3779b9u;
    h ^= std::hash<int>{}(static_cast<int>(std::lround(item.originLonDeg * 1000.0))) + 0x517cc1b7u;

    auto& cached = tacticalPlotCache_[item.id];
    if (cached.sourceHash == h && cached.sourceHash != 0u) {
        return cached;
    }
    // Load sibling params.json and small sibling .py files once on cache miss.
    if (!item.scriptPath.empty()) {
        std::error_code ec;
        const auto projDir = std::filesystem::path(item.scriptPath).parent_path();
        if (paramsText.empty()) {
            const auto pPath = projDir / "params.json";
            if (std::filesystem::is_regular_file(pPath, ec)) {
                std::ifstream ifs(pPath, std::ios::binary);
                if (ifs) {
                    paramsText.assign(std::istreambuf_iterator<char>(ifs), std::istreambuf_iterator<char>());
                }
            }
        }
        int loadedSiblings = 0;
        for (const std::string& rel : item.projectFiles) {
            if (loadedSiblings >= 8) break;
            if (loadedRel.count(rel)) continue;
            if (rel.size() < 3u || rel.compare(rel.size() - 3u, 3u, ".py") != 0) continue;
            const auto fPath = projDir / rel;
            const auto fSz = std::filesystem::file_size(fPath, ec);
            if (!ec && fSz > 0u && fSz <= 65536u && std::filesystem::is_regular_file(fPath, ec)) {
                std::ifstream ifs(fPath, std::ios::binary);
                if (ifs) {
                    extraPyText += "\n";
                    extraPyText.append(std::istreambuf_iterator<char>(ifs), std::istreambuf_iterator<char>());
                    ++loadedSiblings;
                }
            }
        }
    }

    TacticalPreviewPlot plot{};
    plot.sourceHash = (h != 0u) ? h : 1u;
    plot.originLat = item.originLatDeg;
    plot.originLon = item.originLonDeg;

    constexpr double kDegToRad = 0.017453292519943295;
    const double cosLat = std::max(0.15, std::cos(plot.originLat * kDegToRad));
    auto toLocalKm = [&](double lat, double lon) -> std::pair<float, float> {
        const float east = static_cast<float>((lon - plot.originLon) * 111.195 * cosLat);
        const float north = static_cast<float>((lat - plot.originLat) * 111.195);
        return {east, north};
    };

    const std::string& src = item.pythonCode;
    const std::string cleanSrc = stripPythonCommentsForPreview(src);
    const std::string cleanAll = extraPyText.empty() ? cleanSrc : (cleanSrc + "\n" + stripPythonCommentsForPreview(extraPyText));

    for (const auto& tg : item.tags) {
        const std::string t = toLowerAscii(tg);
        if (t == "link16" || t == "awacs" || t == "c2" || t == "datalink") plot.hasDatalink = true;
        if (t == "randomized") plot.isRandomized = true;
        if (t == "wvr" || t == "dogfight") plot.isWvrMerge = true;
    }
    if (cleanAll.find("add_datalink(") != std::string::npos) {
        plot.hasDatalink = true;
    }

    std::unordered_map<std::string, double> numVars;
    std::unordered_map<std::string, std::string> strVars;
    extractPySymbolTables(cleanAll, plot.originLat, plot.originLon, numVars, strVars, plot.isRandomized);

    // Pass A: params.json carriers and aerial refueling tracks
    if (!paramsText.empty()) {
        try {
            const auto doc = fsim::core::Json::parse(paramsText, "params.json");
            if (const auto* carriers = doc.find("carriers"); carriers && carriers->isObject()) {
                plot.isCarrierOps = true;
                plot.hasDatalink = true;
                for (const auto& kv : carriers->asObject()) {
                    const auto& c = kv.second;
                    if (!c.isObject()) continue;
                    const double lat = c.number("latitude_deg", plot.originLat);
                    const double lon = c.number("longitude_deg", plot.originLon);
                    const double hdg = c.number("heading_deg", 0.0);
                    const double spd = c.number("speed_ms", 12.0);
                    const std::string sideStr = toLowerAscii(c.string("side", "blue"));
                    const std::string cid = c.string("carrier_id", kv.first);
                    std::string shortLbl = cid;
                    for (char& ch : shortLbl) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
                    const auto [ek, nk] = toLocalKm(lat, lon);

                    TacticalPreviewEntity car{};
                    car.kind = 4; // Carrier
                    car.side = (sideStr == "red") ? 1 : 0;
                    car.label = shortLbl;
                    car.typeShort = shortLbl;
                    car.eastKm = ek;
                    car.northKm = nk;
                    car.headingDeg = static_cast<float>(hdg);
                    car.altM = 20.0f;
                    car.speedMs = static_cast<float>(spd);
                    car.lengthKm = 0.33f;
                    plot.entities.push_back(car);

                    // Add embarked recovery aircraft on angled deck groove & bow launch jet
                    const double radH = hdg * kDegToRad;
                    const double radAng = (hdg - 9.0) * kDegToRad;
                    TacticalPreviewEntity app{};
                    app.kind = 0;
                    app.side = car.side;
                    app.typeShort = (car.side == 1) ? "J-15T" : "F/A-18E";
                    app.label = app.typeShort;
                    app.eastKm = ek - static_cast<float>(std::sin(radAng) * 0.42);
                    app.northKm = nk - static_cast<float>(std::cos(radAng) * 0.42);
                    app.headingDeg = static_cast<float>(hdg - 9.0);
                    app.altM = 140.0f;
                    app.speedMs = 74.0f;
                    plot.entities.push_back(app);

                    if (plot.entities.size() <= 4u) {
                        TacticalPreviewEntity lnch{};
                        lnch.kind = 0;
                        lnch.side = car.side;
                        lnch.typeShort = (car.side == 1) ? "J-35" : "F-35C";
                        lnch.label = lnch.typeShort;
                        lnch.eastKm = ek + static_cast<float>(std::sin(radH) * 0.28);
                        lnch.northKm = nk + static_cast<float>(std::cos(radH) * 0.28);
                        lnch.headingDeg = static_cast<float>(hdg);
                        lnch.altM = 95.0f;
                        lnch.speedMs = 95.0f;
                        plot.entities.push_back(lnch);
                    }
                }
            }
            if (doc.has("boom_track") || doc.has("drogue_track")) {
                plot.isRefuelOps = true;
                plot.hasDatalink = true;
                const double trackHdg = doc.number("track_heading_deg", 90.0);
                const double radH = trackHdg * kDegToRad;
                const float fx = static_cast<float>(std::sin(radH));
                const float fn = static_cast<float>(std::cos(radH));
                const float rx = fn;
                const float rn = -fx;

                auto addTrack = [&](const char* key, const char* r1Type, const char* r2Type) {
                    const auto* tr = doc.find(key);
                    if (!tr || !tr->isObject()) return;
                    const double lat = tr->number("latitude_deg", plot.originLat);
                    const double lon = tr->number("longitude_deg", plot.originLon);
                    const double alt = tr->number("altitude_m", 6500.0);
                    const double spd = tr->number("speed_ms", 205.0);
                    const std::string ac = tr->string("aircraft_type", "kc135r");
                    const auto [ek, nk] = toLocalKm(lat, lon);

                    TacticalPreviewEntity tk{};
                    tk.kind = 3; // Tanker
                    tk.side = 0;
                    tk.typeShort = prettyAircraftShortName(ac);
                    tk.label = tk.typeShort;
                    tk.eastKm = ek;
                    tk.northKm = nk;
                    tk.headingDeg = static_cast<float>(trackHdg);
                    tk.altM = static_cast<float>(alt);
                    tk.speedMs = static_cast<float>(spd);
                    tk.lengthKm = 1.6f;
                    plot.entities.push_back(tk);

                    TacticalPreviewEntity rc1{};
                    rc1.kind = 0;
                    rc1.side = 0;
                    rc1.typeShort = r1Type;
                    rc1.label = r1Type;
                    rc1.eastKm = ek - fx * 0.34f - rx * 0.08f;
                    rc1.northKm = nk - fn * 0.34f - rn * 0.08f;
                    rc1.headingDeg = static_cast<float>(trackHdg);
                    rc1.altM = static_cast<float>(alt - 20.0);
                    rc1.speedMs = static_cast<float>(spd);
                    plot.entities.push_back(rc1);

                    TacticalPreviewEntity rc2{};
                    rc2.kind = (std::string(r2Type) == "EA-18G") ? 2 : 0;
                    rc2.side = 0;
                    rc2.typeShort = r2Type;
                    rc2.label = r2Type;
                    rc2.eastKm = ek - fx * 0.56f + rx * 0.22f;
                    rc2.northKm = nk - fn * 0.56f + rn * 0.22f;
                    rc2.headingDeg = static_cast<float>(trackHdg);
                    rc2.altM = static_cast<float>(alt - 45.0);
                    rc2.speedMs = static_cast<float>(spd);
                    plot.entities.push_back(rc2);
                };
                addTrack("boom_track", "F-15C", "F-35A");
                addTrack("drogue_track", "F/A-18C", "EA-18G");
            }
        } catch (...) {
        }
    }

    // Pass B: Runway constants (e.g. KSFO 28R / 28L or generic threshold_lat_deg)
    auto findPyConst = [&](const char* name, double& outV) -> bool {
        const std::size_t p = src.find(name);
        if (p == std::string::npos) return false;
        const std::size_t eq = src.find('=', p + std::strlen(name));
        if (eq == std::string::npos || eq > p + std::strlen(name) + 12u) return false;
        return parseLeadingNumber(src, eq + 1u, outV);
    };
    {
        double latR = 0.0, lonR = 0.0, hdgR = 0.0;
        if (findPyConst("_KSFO_28R_LAT", latR) && findPyConst("_KSFO_28R_LON", lonR) && findPyConst("_KSFO_28R_HDG", hdgR)) {
            plot.isRunwayOps = true;
            const auto [ekR, nkR] = toLocalKm(latR, lonR);
            TacticalPreviewEntity rwR{};
            rwR.kind = 5;
            rwR.side = 2;
            rwR.label = "28R";
            rwR.typeShort = "KSFO 28R";
            rwR.eastKm = ekR;
            rwR.northKm = nkR;
            rwR.headingDeg = static_cast<float>(hdgR);
            rwR.lengthKm = 3.2f;
            plot.entities.push_back(rwR);

            // Short-final F-16C on 28R
            const double rad = hdgR * kDegToRad;
            TacticalPreviewEntity land{};
            land.kind = 0;
            land.side = 0;
            land.typeShort = "F-16C";
            land.label = "F-16C";
            land.eastKm = ekR - static_cast<float>(std::sin(rad) * 1.05);
            land.northKm = nkR - static_cast<float>(std::cos(rad) * 1.05);
            land.headingDeg = static_cast<float>(hdgR);
            land.altM = 78.0f;
            land.speedMs = 85.0f;
            plot.entities.push_back(land);

            double latL = 0.0, lonL = 0.0, hdgL = hdgR;
            if (findPyConst("_KSFO_28L_LAT", latL) && findPyConst("_KSFO_28L_LON", lonL)) {
                findPyConst("_KSFO_28L_HDG", hdgL);
                const auto [ekL, nkL] = toLocalKm(latL, lonL);
                TacticalPreviewEntity rwL{};
                rwL.kind = 5;
                rwL.side = 2;
                rwL.label = "28L";
                rwL.typeShort = "KSFO 28L";
                rwL.eastKm = ekL;
                rwL.northKm = nkL;
                rwL.headingDeg = static_cast<float>(hdgL);
                rwL.lengthKm = 3.2f;
                plot.entities.push_back(rwL);

                TacticalPreviewEntity toAc{};
                toAc.kind = 0;
                toAc.side = 0;
                toAc.typeShort = "F/A-18C";
                toAc.label = "F/A-18C";
                toAc.eastKm = ekL + static_cast<float>(std::sin(hdgL * kDegToRad) * 0.35);
                toAc.northKm = nkL + static_cast<float>(std::cos(hdgL * kDegToRad) * 0.35);
                toAc.headingDeg = static_cast<float>(hdgL);
                toAc.altM = 5.0f;
                toAc.speedMs = 68.0f;
                plot.entities.push_back(toAc);
            }
        }
    }

    // Pass C: Direct sim.add_carrier(...) and sim.add_aircraft(...) calls (supports all keyword aliases,
    // positional arguments, numeric expressions, _ORIGIN_LAT/_ORIGIN_LON and _offset_deg variables).
    auto extractCallBodyAt = [](const std::string& text, std::size_t openParen, std::size_t& endPos) -> std::string {
        int depth = 1;
        bool inStr = false;
        char q = '\0';
        std::size_t cur = openParen;
        while (cur < text.size() && depth > 0) {
            const char c = text[cur];
            if (inStr) {
                if (c == '\\' && cur + 1u < text.size()) { cur += 2u; continue; }
                if (c == q) inStr = false;
                ++cur;
                continue;
            }
            if (c == '"' || c == '\'') { inStr = true; q = c; ++cur; continue; }
            if (c == '(') ++depth;
            else if (c == ')') --depth;
            ++cur;
        }
        endPos = cur;
        return text.substr(openParen, cur > openParen ? (cur - openParen - 1u) : 0u);
    };

    if (plot.entities.empty()) {
        std::size_t cpos = 0u;
        while ((cpos = cleanAll.find("add_carrier(", cpos)) != std::string::npos) {
            // Skip `def add_carrier(` definitions
            if (cpos >= 4u && cleanAll.compare(cpos - 4u, 4u, "def ") == 0) { cpos += 12u; continue; }
            std::size_t nextP = 0u;
            const std::string call = extractCallBodyAt(cleanAll, cpos + std::strlen("add_carrier("), nextP);
            cpos = nextP;
            const ParsedCallArgs ca = parsePyCallArgs(call);

            std::string nameStr = "CVN-78";
            if (auto it = ca.kw.find("preset"); it != ca.kw.end()) resolvePyStringExpr(it->second, strVars, nameStr);
            else if (auto it2 = ca.kw.find("name"); it2 != ca.kw.end()) resolvePyStringExpr(it2->second, strVars, nameStr);
            else if (auto it3 = ca.kw.find("carrier_id"); it3 != ca.kw.end()) resolvePyStringExpr(it3->second, strVars, nameStr);
            else if (!ca.pos.empty()) resolvePyStringExpr(ca.pos[0], strVars, nameStr);

            double lat = plot.originLat, lon = plot.originLon, hdg = 0.0, spd = 12.0;
            bool latOk = true, lonOk = true;
            if (auto it = ca.kw.find("latitude_deg"); it != ca.kw.end()) latOk = evalPyNumExpr(it->second, numVars, lat, &plot.isRandomized);
            else if (auto it2 = ca.kw.find("lat"); it2 != ca.kw.end()) latOk = evalPyNumExpr(it2->second, numVars, lat, &plot.isRandomized);
            else if (ca.pos.size() >= 2u) latOk = evalPyNumExpr(ca.pos[1], numVars, lat, &plot.isRandomized);

            if (auto it = ca.kw.find("longitude_deg"); it != ca.kw.end()) lonOk = evalPyNumExpr(it->second, numVars, lon, &plot.isRandomized);
            else if (auto it2 = ca.kw.find("lon"); it2 != ca.kw.end()) lonOk = evalPyNumExpr(it2->second, numVars, lon, &plot.isRandomized);
            else if (ca.pos.size() >= 3u) lonOk = evalPyNumExpr(ca.pos[2], numVars, lon, &plot.isRandomized);

            if (!latOk || !lonOk) continue;
            if (auto it = ca.kw.find("heading_deg"); it != ca.kw.end()) evalPyNumExpr(it->second, numVars, hdg, &plot.isRandomized);
            else if (ca.pos.size() >= 4u) evalPyNumExpr(ca.pos[3], numVars, hdg, &plot.isRandomized);
            if (auto it = ca.kw.find("speed_ms"); it != ca.kw.end()) evalPyNumExpr(it->second, numVars, spd, &plot.isRandomized);
            else if (ca.pos.size() >= 5u) evalPyNumExpr(ca.pos[4], numVars, spd, &plot.isRandomized);

            std::string sideStr;
            if (auto it = ca.kw.find("side"); it != ca.kw.end()) resolvePyStringExpr(it->second, strVars, sideStr);
            const auto [ek, nk] = toLocalKm(lat, lon);
            std::string shortLbl = nameStr;
            for (char& ch : shortLbl) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));

            TacticalPreviewEntity car{};
            car.kind = 4;
            car.side = (toLowerAscii(sideStr) == "red") ? 1 : 0;
            car.label = shortLbl;
            car.typeShort = shortLbl;
            car.eastKm = ek;
            car.northKm = nk;
            car.headingDeg = static_cast<float>(hdg);
            car.altM = 20.0f;
            car.speedMs = static_cast<float>(spd);
            car.lengthKm = 0.33f;
            plot.entities.push_back(car);
            plot.isCarrierOps = true;
        }

        std::size_t pos = 0u;
        while ((pos = cleanAll.find("add_aircraft(", pos)) != std::string::npos) {
            if (pos >= 4u && cleanAll.compare(pos - 4u, 4u, "def ") == 0) { pos += 13u; continue; }
            std::size_t nextP = 0u;
            const std::string call = extractCallBodyAt(cleanAll, pos + std::strlen("add_aircraft("), nextP);
            pos = nextP;
            const ParsedCallArgs ca = parsePyCallArgs(call);

            std::string cs, model, sideStr;
            bool gotCs = false, gotModel = false;
            if (auto it = ca.kw.find("callsign"); it != ca.kw.end()) gotCs = resolvePyStringExpr(it->second, strVars, cs);
            else if (!ca.pos.empty()) gotCs = resolvePyStringExpr(ca.pos[0], strVars, cs);

            for (const char* mk : {"aircraft_type", "type", "model"}) {
                if (auto it = ca.kw.find(mk); it != ca.kw.end()) {
                    gotModel = resolvePyStringExpr(it->second, strVars, model);
                    break;
                }
            }
            if (!gotModel && ca.pos.size() >= 2u) gotModel = resolvePyStringExpr(ca.pos[1], strVars, model);

            // Skip loop-body calls like `sim.add_aircraft(sh_cs, sh_mod, ...)` where neither model nor callsign is concrete.
            if (!gotModel && !gotCs) continue;

            if (auto it = ca.kw.find("side"); it != ca.kw.end()) resolvePyStringExpr(it->second, strVars, sideStr);
            else if (ca.pos.size() >= 3u) resolvePyStringExpr(ca.pos[2], strVars, sideStr);

            double lat = plot.originLat, lon = plot.originLon;
            bool hasLatArg = false, hasLonArg = false;
            bool latOk = true, lonOk = true;
            if (auto it = ca.kw.find("latitude_deg"); it != ca.kw.end()) { hasLatArg = true; latOk = evalPyNumExpr(it->second, numVars, lat, &plot.isRandomized); }
            else if (auto it2 = ca.kw.find("lat"); it2 != ca.kw.end()) { hasLatArg = true; latOk = evalPyNumExpr(it2->second, numVars, lat, &plot.isRandomized); }
            else if (ca.pos.size() >= 4u) { hasLatArg = true; latOk = evalPyNumExpr(ca.pos[3], numVars, lat, &plot.isRandomized); }

            if (auto it = ca.kw.find("longitude_deg"); it != ca.kw.end()) { hasLonArg = true; lonOk = evalPyNumExpr(it->second, numVars, lon, &plot.isRandomized); }
            else if (auto it2 = ca.kw.find("lon"); it2 != ca.kw.end()) { hasLonArg = true; lonOk = evalPyNumExpr(it2->second, numVars, lon, &plot.isRandomized); }
            else if (ca.pos.size() >= 5u) { hasLonArg = true; lonOk = evalPyNumExpr(ca.pos[4], numVars, lon, &plot.isRandomized); }

            // If explicit lat/lon arguments were given as unresolved runtime variables (e.g. loop variables), defer to Pass D.
            if ((hasLatArg && !latOk) || (hasLonArg && !lonOk)) continue;
            if (std::abs(lat - plot.originLat) > 15.0 || std::abs(lon - plot.originLon) > 15.0) continue;

            const std::string sideLow = toLowerAscii(sideStr);
            int side = (sideLow == "red") ? 1 : 0;
            if (sideStr.empty() && toLowerAscii(cs).rfind("red", 0) == 0) side = 1;

            double hdg = (side == 0) ? 90.0 : 270.0;
            double alt = 9000.0;
            double spd = 300.0;
            if (auto it = ca.kw.find("heading_deg"); it != ca.kw.end()) evalPyNumExpr(it->second, numVars, hdg, &plot.isRandomized);
            else if (auto it2 = ca.kw.find("hdg_deg"); it2 != ca.kw.end()) evalPyNumExpr(it2->second, numVars, hdg, &plot.isRandomized);
            else if (ca.pos.size() >= 7u) evalPyNumExpr(ca.pos[6], numVars, hdg, &plot.isRandomized);

            if (auto it = ca.kw.find("altitude_msl_m"); it != ca.kw.end()) evalPyNumExpr(it->second, numVars, alt, &plot.isRandomized);
            else if (auto it2 = ca.kw.find("alt_m"); it2 != ca.kw.end()) evalPyNumExpr(it2->second, numVars, alt, &plot.isRandomized);
            else if (auto it3 = ca.kw.find("alt"); it3 != ca.kw.end()) evalPyNumExpr(it3->second, numVars, alt, &plot.isRandomized);
            else if (ca.pos.size() >= 6u) evalPyNumExpr(ca.pos[5], numVars, alt, &plot.isRandomized);

            if (auto it = ca.kw.find("airspeed_ms"); it != ca.kw.end()) evalPyNumExpr(it->second, numVars, spd, &plot.isRandomized);
            else if (auto it2 = ca.kw.find("speed_ms"); it2 != ca.kw.end()) evalPyNumExpr(it2->second, numVars, spd, &plot.isRandomized);
            else if (auto it3 = ca.kw.find("speed"); it3 != ca.kw.end()) evalPyNumExpr(it3->second, numVars, spd, &plot.isRandomized);
            else if (ca.pos.size() >= 8u) evalPyNumExpr(ca.pos[7], numVars, spd, &plot.isRandomized);

            const auto [ek, nk] = toLocalKm(lat, lon);
            TacticalPreviewEntity ent{};
            ent.kind = classifyAirPreviewKind(model.empty() ? cs : model);
            ent.side = side;
            ent.typeShort = prettyAircraftShortName(model.empty() ? cs : model);
            ent.label = ent.typeShort;
            ent.eastKm = ek;
            ent.northKm = nk;
            ent.headingDeg = static_cast<float>(hdg);
            ent.altM = (ent.kind == 6) ? 0.0f : static_cast<float>(alt);
            ent.speedMs = (ent.kind == 6) ? 0.0f : static_cast<float>(spd);
            plot.entities.push_back(ent);
            if (ent.kind == 1) plot.hasDatalink = true;
        }
    }

    // Pass D: Parameterized / loop-spawned lanes, dict entity specs, BVR/VLRAAM/WVR pools, and universal fallback
    if (plot.entities.empty()) {
        double sepMin = 0.0, sepMax = 0.0;
        auto parseRangePair = [&](const char* key) -> bool {
            const std::size_t p = cleanAll.find(key);
            if (p == std::string::npos) return false;
            const std::size_t u = cleanAll.find("uniform(", p);
            if (u == std::string::npos || u > p + 48u) return false;
            double a = 0.0, b = 0.0;
            if (!parseLeadingNumber(cleanAll, u + 8u, a)) return false;
            const std::size_t comma = cleanAll.find(',', u + 8u);
            if (comma == std::string::npos || comma > u + 40u) return false;
            if (!parseLeadingNumber(cleanAll, comma + 1u, b)) return false;
            sepMin = std::min(a, b);
            sepMax = std::max(a, b);
            return sepMax > 0.1;
        };
        const bool hasSepRange = parseRangePair("sep_km") || parseRangePair("range_km") || parseRangePair("hvaa_range_km");
        if (hasSepRange) {
            plot.isRandomized = true;
            plot.sepMinKm = static_cast<float>(sepMin);
            plot.sepMaxKm = static_cast<float>(sepMax);
        }

        // Pass D1: Paired test-lane tuples containing 2 `jsbsim:`/`surface:` models (e.g. missile_* ranges)
        {
            std::size_t scan = 0u;
            while (scan < cleanAll.size() && plot.entities.size() < 16u) {
                const std::size_t lp = cleanAll.find('(', scan);
                if (lp == std::string::npos) break;
                std::size_t endP = 0u;
                const std::string tup = extractCallBodyAt(cleanAll, lp + 1u, endP);
                scan = endP;
                // Only consider flat tuples (not function calls) containing >= 2 jsbsim:/surface: models
                if (lp > 0u && isPyIdentChar(cleanAll[lp - 1u])) continue;
                const std::vector<std::string> elems = splitPyTopLevelComma(tup);
                if (elems.size() < 5u || elems.size() > 24u) continue;
                std::vector<std::pair<std::size_t, std::string>> models;
                for (std::size_t ei = 0u; ei < elems.size(); ++ei) {
                    std::string sv;
                    if (resolvePyStringExpr(elems[ei], strVars, sv)) {
                        const std::string low = toLowerAscii(sv);
                        if (low.rfind("jsbsim:", 0) == 0 || low.rfind("surface:", 0) == 0) {
                            models.emplace_back(ei, sv);
                        }
                    }
                }
                if (models.size() == 2u) {
                    // Collect numeric fields after the second model string: typically (rng_km, north_km, [alt], ...)
                    std::vector<double> nums;
                    for (std::size_t ei = models[1].first + 1u; ei < elems.size(); ++ei) {
                        double nv = 0.0;
                        if (evalPyNumExpr(elems[ei], numVars, nv, &plot.isRandomized)) {
                            nums.push_back(nv);
                        }
                    }
                    double rngKm = plot.isWvrMerge ? 3.5 : 80.0;
                    double northKm = 0.0;
                    double altM = plot.isWvrMerge ? 5200.0 : 10500.0;
                    double shHdg = 90.0;
                    double tgHdg = plot.isWvrMerge ? 90.0 : 270.0;
                    if (!nums.empty() && nums[0] > 0.2 && nums[0] <= 350.0) rngKm = nums[0];
                    if (nums.size() >= 2u && std::abs(nums[1]) <= 200.0) northKm = nums[1];
                    for (std::size_t ni = 2u; ni < nums.size(); ++ni) {
                        if (nums[ni] >= 1500.0 && nums[ni] <= 25000.0) { altM = nums[ni]; break; }
                    }
                    if (plot.isWvrMerge && nums.size() >= 4u && nums[2] >= 0.0 && nums[2] <= 360.0 && nums[3] >= 0.0 && nums[3] <= 360.0) {
                        shHdg = nums[2];
                        tgHdg = nums[3];
                    }
                    const float half = static_cast<float>(rngKm * 0.5);
                    TacticalPreviewEntity sh{};
                    sh.kind = classifyAirPreviewKind(models[0].second);
                    sh.side = 0;
                    sh.typeShort = prettyAircraftShortName(models[0].second);
                    sh.label = sh.typeShort;
                    sh.eastKm = -half;
                    sh.northKm = static_cast<float>(northKm);
                    sh.headingDeg = static_cast<float>(shHdg);
                    sh.altM = static_cast<float>(altM);
                    sh.speedMs = plot.isWvrMerge ? 260.0f : 340.0f;
                    plot.entities.push_back(sh);

                    TacticalPreviewEntity tg{};
                    tg.kind = classifyAirPreviewKind(models[1].second);
                    tg.side = 1;
                    tg.typeShort = prettyAircraftShortName(models[1].second);
                    tg.label = tg.typeShort;
                    tg.eastKm = half;
                    tg.northKm = static_cast<float>(northKm);
                    tg.headingDeg = static_cast<float>(tgHdg);
                    tg.altM = static_cast<float>(altM);
                    tg.speedMs = plot.isWvrMerge ? 240.0f : 270.0f;
                    plot.entities.push_back(tg);
                }
            }
        }

        // Pass D2: Dict-based entity specs `{ "callsign": ..., "type"/"aircraft_type"/"model": "jsbsim:...", ... }`
        if (plot.entities.empty()) {
            std::size_t scan = 0u;
            while (scan < cleanAll.size() && plot.entities.size() < 16u) {
                const std::size_t lb = cleanAll.find('{', scan);
                if (lb == std::string::npos) break;
                int depth = 1;
                bool inStr = false;
                char q = '\0';
                std::size_t cur = lb + 1u;
                while (cur < cleanAll.size() && depth > 0) {
                    const char c = cleanAll[cur];
                    if (inStr) {
                        if (c == '\\' && cur + 1u < cleanAll.size()) { cur += 2u; continue; }
                        if (c == q) inStr = false;
                        ++cur;
                        continue;
                    }
                    if (c == '"' || c == '\'') { inStr = true; q = c; ++cur; continue; }
                    if (c == '{') ++depth;
                    else if (c == '}') --depth;
                    ++cur;
                }
                const std::string body = cleanAll.substr(lb + 1u, cur > lb + 1u ? (cur - lb - 2u) : 0u);
                scan = cur;
                if (body.find("jsbsim:") == std::string::npos && body.find("surface:") == std::string::npos) continue;
                std::unordered_map<std::string, std::string> kv;
                for (const std::string& entry : splitPyTopLevelComma(body)) {
                    const std::size_t colon = entry.find(':');
                    if (colon == std::string::npos) continue;
                    std::string k;
                    if (!resolvePyStringExpr(entry.substr(0u, colon), strVars, k)) continue;
                    kv[toLowerAscii(k)] = trimAsciiCopy(std::string_view(entry).substr(colon + 1u));
                }
                std::string model, cs, sideStr;
                for (const char* mk : {"aircraft_type", "type", "model"}) {
                    if (auto it = kv.find(mk); it != kv.end() && resolvePyStringExpr(it->second, strVars, model)) break;
                }
                if (model.empty()) continue;
                for (const char* ck : {"callsign", "name", "id"}) {
                    if (auto it = kv.find(ck); it != kv.end() && resolvePyStringExpr(it->second, strVars, cs)) break;
                }
                if (auto it = kv.find("side"); it != kv.end()) resolvePyStringExpr(it->second, strVars, sideStr);
                const std::string sideLow = toLowerAscii(sideStr);
                int side = (sideLow == "red") ? 1 : 0;
                if (sideStr.empty() && toLowerAscii(cs).rfind("red", 0) == 0) side = 1;

                double lat = plot.originLat, lon = plot.originLon, alt = 9000.0, hdg = (side == 0 ? 90.0 : 270.0), spd = 300.0;
                bool hasLL = false;
                if (auto it = kv.find("latitude_deg"); it != kv.end()) hasLL = evalPyNumExpr(it->second, numVars, lat, &plot.isRandomized);
                else if (auto it2 = kv.find("lat"); it2 != kv.end()) hasLL = evalPyNumExpr(it2->second, numVars, lat, &plot.isRandomized);
                bool hasLon = false;
                if (auto it = kv.find("longitude_deg"); it != kv.end()) hasLon = evalPyNumExpr(it->second, numVars, lon, &plot.isRandomized);
                else if (auto it2 = kv.find("lon"); it2 != kv.end()) hasLon = evalPyNumExpr(it2->second, numVars, lon, &plot.isRandomized);

                float ek = 0.0f, nk = 0.0f;
                if (hasLL && hasLon && std::abs(lat - plot.originLat) <= 15.0 && std::abs(lon - plot.originLon) <= 15.0) {
                    std::tie(ek, nk) = toLocalKm(lat, lon);
                } else {
                    double nVal = 0.0, eVal = 0.0;
                    bool gotNE = false;
                    if (auto it = kv.find("east_km"); it != kv.end() && evalPyNumExpr(it->second, numVars, eVal, &plot.isRandomized)) { ek = static_cast<float>(eVal); gotNE = true; }
                    else if (auto it2 = kv.find("east_m"); it2 != kv.end() && evalPyNumExpr(it2->second, numVars, eVal, &plot.isRandomized)) { ek = static_cast<float>(eVal * 0.001); gotNE = true; }
                    if (auto it = kv.find("north_km"); it != kv.end() && evalPyNumExpr(it->second, numVars, nVal, &plot.isRandomized)) { nk = static_cast<float>(nVal); gotNE = true; }
                    else if (auto it2 = kv.find("north_m"); it2 != kv.end() && evalPyNumExpr(it2->second, numVars, nVal, &plot.isRandomized)) { nk = static_cast<float>(nVal * 0.001); gotNE = true; }
                    if (!gotNE) {
                        ek = (side == 0) ? -35.0f : 35.0f;
                        nk = static_cast<float>(plot.entities.size()) * 4.0f - 4.0f;
                    }
                }
                if (auto it = kv.find("altitude_msl_m"); it != kv.end()) evalPyNumExpr(it->second, numVars, alt, &plot.isRandomized);
                else if (auto it2 = kv.find("alt_m"); it2 != kv.end()) evalPyNumExpr(it2->second, numVars, alt, &plot.isRandomized);
                if (auto it = kv.find("heading_deg"); it != kv.end()) evalPyNumExpr(it->second, numVars, hdg, &plot.isRandomized);
                if (auto it = kv.find("airspeed_ms"); it != kv.end()) evalPyNumExpr(it->second, numVars, spd, &plot.isRandomized);
                else if (auto it2 = kv.find("speed_ms"); it2 != kv.end()) evalPyNumExpr(it2->second, numVars, spd, &plot.isRandomized);

                TacticalPreviewEntity ent{};
                ent.kind = classifyAirPreviewKind(model);
                ent.side = side;
                ent.typeShort = prettyAircraftShortName(model);
                ent.label = ent.typeShort;
                ent.eastKm = ek;
                ent.northKm = nk;
                ent.headingDeg = static_cast<float>(hdg);
                ent.altM = (ent.kind == 6) ? 0.0f : static_cast<float>(alt);
                ent.speedMs = (ent.kind == 6) ? 0.0f : static_cast<float>(spd);
                plot.entities.push_back(ent);
            }
        }

        const std::string idLow = toLowerAscii(item.id);
        const bool isVlraam = (idLow.find("vlraam") != std::string::npos || idLow.find("hvaa") != std::string::npos);

        // Helper: scan quoted "jsbsim:<type>" tokens inside a named Python list section
        auto extractTypesInList = [&](const char* listName) -> std::vector<std::string> {
            std::vector<std::string> out;
            const std::size_t start = cleanAll.find(listName);
            if (start == std::string::npos) return out;
            const std::size_t openBr = cleanAll.find('[', start);
            if (openBr == std::string::npos || openBr > start + 80u) return out;
            int depth = 1;
            std::size_t cur = openBr + 1u;
            while (cur < cleanAll.size() && depth > 0) {
                if (cleanAll[cur] == '[') ++depth;
                else if (cleanAll[cur] == ']') --depth;
                ++cur;
            }
            const std::string body = cleanAll.substr(openBr, cur - openBr);
            std::size_t p = 0u;
            while ((p = body.find("jsbsim:", p)) != std::string::npos) {
                std::size_t e = p + 7u;
                while (e < body.size() && (std::isalnum(static_cast<unsigned char>(body[e])) || body[e] == '_' || body[e] == '-')) ++e;
                if (e > p + 7u) out.push_back(body.substr(p + 7u, e - (p + 7u)));
                p = e;
            }
            if (out.empty()) {
                // Tuple pools like _BLUE_POOL = [("typhoon", ...), ("gripen", ...)]
                std::size_t tp = 0u;
                while ((tp = body.find("(\"", tp)) != std::string::npos && out.size() < 2u) {
                    std::string tok;
                    std::size_t np = 0u;
                    if (parsePythonQuotedAt(body, tp + 1u, tok, np) && !tok.empty()) {
                        out.push_back(tok);
                    }
                    tp = (np > tp) ? np : (tp + 2u);
                }
            }
            return out;
        };

        if (plot.entities.empty() && isVlraam) {
            plot.hasDatalink = true;
            plot.isRandomized = true;
            const float sep = hasSepRange ? static_cast<float>(0.5 * (sepMin + sepMax)) : 155.0f;
            if (!hasSepRange) { plot.sepMinKm = 125.0f; plot.sepMaxKm = 185.0f; }
            const float half = sep * 0.5f;
            TacticalPreviewEntity hvaa{};
            hvaa.kind = 1; hvaa.side = 0; hvaa.typeShort = "E-3G"; hvaa.label = "E-3G";
            hvaa.eastKm = -half; hvaa.northKm = 0.0f; hvaa.headingDeg = 0.0f; hvaa.altM = 10200.0f; hvaa.speedMs = 215.0f;
            plot.entities.push_back(hvaa);

            for (int k = 0; k < 2; ++k) {
                TacticalPreviewEntity esc{};
                esc.kind = 0; esc.side = 0; esc.typeShort = "F-15C"; esc.label = "F-15C";
                esc.eastKm = -half + 32.0f - static_cast<float>(k) * 5.0f;
                esc.northKm = (k == 0 ? 11.0f : -11.0f);
                esc.headingDeg = 90.0f; esc.altM = 11500.0f; esc.speedMs = 355.0f;
                plot.entities.push_back(esc);

                TacticalPreviewEntity hunt{};
                hunt.kind = 0; hunt.side = 1; hunt.typeShort = "Su-57"; hunt.label = "Su-57";
                hunt.eastKm = half + static_cast<float>(k) * 6.0f;
                hunt.northKm = (k == 0 ? 9.0f : -9.0f);
                hunt.headingDeg = 270.0f; hunt.altM = 14500.0f; hunt.speedMs = 480.0f;
                plot.entities.push_back(hunt);
            }
        } else if (plot.entities.empty()) {
            auto bTypes = extractTypesInList("blue_defs");
            auto rTypes = extractTypesInList("red_defs");
            if (bTypes.empty()) bTypes = extractTypesInList("blue_specs");
            if (rTypes.empty()) rTypes = extractTypesInList("red_specs");
            if (bTypes.empty()) bTypes = extractTypesInList("_BLUE_POOL");
            if (rTypes.empty()) rTypes = extractTypesInList("_RED_POOL");

            // Pass D4: Universal fallback for arbitrary user-created Python scripts that dynamically compute
            // positions or wrap `sim.add_aircraft(...)` in helper functions/modules.
            if (bTypes.empty() && rTypes.empty()) {
                struct FoundModel { std::string model; int side; std::size_t pos; };
                std::vector<FoundModel> found;
                auto inferSideNear = [&](std::size_t at) -> int {
                    const std::size_t lo = (at > 140u) ? (at - 140u) : 0u;
                    const std::size_t hi = std::min(cleanAll.size(), at + 180u);
                    const std::string ctx = toLowerAscii(cleanAll.substr(lo, hi - lo));
                    if (ctx.find("side=\"red\"") != std::string::npos || ctx.find("side='red'") != std::string::npos ||
                        ctx.find("side = \"red\"") != std::string::npos || ctx.find("side = 'red'") != std::string::npos) return 1;
                    if (ctx.find("side=\"blue\"") != std::string::npos || ctx.find("side='blue'") != std::string::npos ||
                        ctx.find("side = \"blue\"") != std::string::npos || ctx.find("side = 'blue'") != std::string::npos) return 0;
                    if (ctx.find("\"red-") != std::string::npos || ctx.find("'red-") != std::string::npos ||
                        ctx.find("\"red_") != std::string::npos || ctx.find("'red_") != std::string::npos ||
                        ctx.find("red_side") != std::string::npos || ctx.find("hostile") != std::string::npos) return 1;
                    if (ctx.find("\"blue-") != std::string::npos || ctx.find("'blue-") != std::string::npos ||
                        ctx.find("\"blue_") != std::string::npos || ctx.find("'blue_") != std::string::npos ||
                        ctx.find("blue_side") != std::string::npos) return 0;
                    return -1;
                };
                for (const char* prefix : {"jsbsim:", "surface:"}) {
                    const std::size_t plen = std::strlen(prefix);
                    std::size_t p = 0u;
                    while ((p = cleanAll.find(prefix, p)) != std::string::npos && found.size() < 12u) {
                        std::size_t e = p + plen;
                        while (e < cleanAll.size() && (std::isalnum(static_cast<unsigned char>(cleanAll[e])) || cleanAll[e] == '_' || cleanAll[e] == '-')) ++e;
                        if (e > p + plen) {
                            const std::string tok = cleanAll.substr(p, e - p);
                            if (isKnownAirModelSlug(tok)) {
                                found.push_back({tok, inferSideNear(p), p});
                            }
                        }
                        p = e;
                    }
                }
                // Also inspect bare aircraft model literals inside `add_aircraft(...)` calls (e.g. `aircraft_type="j20a"`)
                if (found.empty()) {
                    std::size_t p = 0u;
                    while ((p = cleanAll.find("add_aircraft(", p)) != std::string::npos && found.size() < 12u) {
                        if (p >= 4u && cleanAll.compare(p - 4u, 4u, "def ") == 0) { p += 13u; continue; }
                        std::size_t nextP = 0u;
                        const std::string call = extractCallBodyAt(cleanAll, p + std::strlen("add_aircraft("), nextP);
                        const ParsedCallArgs ca = parsePyCallArgs(call);
                        std::string model, sideStr;
                        for (const char* mk : {"aircraft_type", "type", "model"}) {
                            if (auto it = ca.kw.find(mk); it != ca.kw.end() && resolvePyStringExpr(it->second, strVars, model)) break;
                        }
                        if (model.empty() && ca.pos.size() >= 2u) resolvePyStringExpr(ca.pos[1], strVars, model);
                        if (!model.empty() && isKnownAirModelSlug(model)) {
                            if (auto it = ca.kw.find("side"); it != ca.kw.end()) resolvePyStringExpr(it->second, strVars, sideStr);
                            int s = (toLowerAscii(sideStr) == "red") ? 1 : ((toLowerAscii(sideStr) == "blue") ? 0 : inferSideNear(p));
                            found.push_back({model, s, p});
                        }
                        p = nextP;
                    }
                }
                std::sort(found.begin(), found.end(), [](const FoundModel& a, const FoundModel& b) { return a.pos < b.pos; });
                for (std::size_t fi = 0u; fi < found.size(); ++fi) {
                    int s = found[fi].side;
                    if (s < 0) {
                        // Infer side for classic red-vs-blue opposition when not tagged explicitly
                        const std::string low = toLowerAscii(found[fi].model);
                        if (low.find("j20") != std::string::npos || low.find("j10") != std::string::npos ||
                            low.find("su57") != std::string::npos || low.find("su27") != std::string::npos ||
                            low.find("mig29") != std::string::npos || low.find("s400") != std::string::npos ||
                            low.find("h6k") != std::string::npos) {
                            s = 1;
                        } else if (found.size() == 2u && fi == 1u && bTypes.size() == 1u && rTypes.empty()) {
                            s = 1;
                        } else {
                            s = 0;
                        }
                    }
                    if (s == 1) rTypes.push_back(found[fi].model);
                    else bTypes.push_back(found[fi].model);
                }
            }

            if (!bTypes.empty() || !rTypes.empty()) {
                double sepFromVar = 0.0;
                for (const char* sk : {"SEP_KM", "sep_km", "RANGE_KM", "range_km", "INITIAL_RANGE_KM", "DIST_KM", "DISTANCE_KM"}) {
                    if (auto it = numVars.find(sk); it != numVars.end() && it->second > 0.5 && it->second < 400.0) {
                        sepFromVar = it->second;
                        break;
                    }
                }
                const float sep = hasSepRange
                    ? static_cast<float>(0.5 * (sepMin + sepMax))
                    : (sepFromVar > 0.5 ? static_cast<float>(sepFromVar)
                                        : (plot.isWvrMerge ? 4.4f : 72.0f));
                const float half = sep * 0.5f;
                const float latUnit = plot.isWvrMerge ? 0.65f : std::clamp(sep * 0.11f, 4.0f, 12.0f);
                const float stagUnit = plot.isWvrMerge ? 0.35f : std::clamp(sep * 0.05f, 1.5f, 5.5f);
                const float latPattern[4] = {0.75f, -0.75f, 1.45f, -1.45f};
                const float stagPattern[4] = {0.0f, -0.5f, -1.0f, -1.3f};

                for (std::size_t i = 0; i < bTypes.size() && i < 4u; ++i) {
                    TacticalPreviewEntity e{};
                    e.kind = classifyAirPreviewKind(bTypes[i]);
                    e.side = 0;
                    e.typeShort = prettyAircraftShortName(bTypes[i]);
                    e.label = e.typeShort;
                    e.eastKm = -half + stagPattern[i] * stagUnit;
                    e.northKm = (bTypes.size() == 1u) ? 0.0f : (latPattern[i] * latUnit);
                    e.headingDeg = 90.0f;
                    e.altM = (e.kind == 6) ? 0.0f : (plot.isWvrMerge ? 4800.0f : 10200.0f);
                    e.speedMs = (e.kind == 6) ? 0.0f : (plot.isWvrMerge ? 240.0f : 330.0f);
                    plot.entities.push_back(e);
                }
                for (std::size_t i = 0; i < rTypes.size() && i < 4u; ++i) {
                    TacticalPreviewEntity e{};
                    e.kind = classifyAirPreviewKind(rTypes[i]);
                    e.side = 1;
                    e.typeShort = prettyAircraftShortName(rTypes[i]);
                    e.label = e.typeShort;
                    e.eastKm = half - stagPattern[i] * stagUnit;
                    e.northKm = (rTypes.size() == 1u) ? 0.0f : (latPattern[i] * latUnit);
                    e.headingDeg = 270.0f;
                    e.altM = (e.kind == 6) ? 0.0f : (plot.isWvrMerge ? 4800.0f : 10200.0f);
                    e.speedMs = (e.kind == 6) ? 0.0f : (plot.isWvrMerge ? 240.0f : 330.0f);
                    plot.entities.push_back(e);
                }
            }
        }
    }

    // Finalize force counts, opposing separation and tight view framing
    float minE = 1e9f, maxE = -1e9f, minN = 1e9f, maxN = -1e9f;
    float blueSumE = 0.0f, blueSumN = 0.0f, redSumE = 0.0f, redSumN = 0.0f;
    int blueAir = 0, redAir = 0;
    for (const auto& e : plot.entities) {
        if (e.kind == 4) {
            ++plot.carrierCount;
        } else if (e.kind != 5) {
            if (e.side == 0) {
                ++plot.blueCount;
                blueSumE += e.eastKm;
                blueSumN += e.northKm;
                ++blueAir;
            } else if (e.side == 1) {
                ++plot.redCount;
                redSumE += e.eastKm;
                redSumN += e.northKm;
                ++redAir;
            }
        }
        minE = std::min(minE, e.eastKm);
        maxE = std::max(maxE, e.eastKm);
        minN = std::min(minN, e.northKm);
        maxN = std::max(maxN, e.northKm);
        if (e.kind == 5 && e.lengthKm > 0.01f) {
            const double rad = static_cast<double>(e.headingDeg) * kDegToRad;
            const float endE = e.eastKm + static_cast<float>(std::sin(rad) * e.lengthKm);
            const float endN = e.northKm + static_cast<float>(std::cos(rad) * e.lengthKm);
            minE = std::min(minE, endE); maxE = std::max(maxE, endE);
            minN = std::min(minN, endN); maxN = std::max(maxN, endN);
        }
    }
    if (blueAir > 0 && redAir > 0) {
        const float de = (redSumE / static_cast<float>(redAir)) - (blueSumE / static_cast<float>(blueAir));
        const float dn = (redSumN / static_cast<float>(redAir)) - (blueSumN / static_cast<float>(blueAir));
        plot.separationKm = std::hypot(de, dn);
        if (plot.separationKm > 0.1f && plot.separationKm < 12.0f) plot.isWvrMerge = true;
    }
    if (!plot.entities.empty() && maxE >= minE) {
        plot.centerEastKm = 0.5f * (minE + maxE);
        plot.centerNorthKm = 0.5f * (minN + maxN);
        const float spanE = std::max(0.6f, maxE - minE);
        const float spanN = std::max(0.4f, maxN - minN);
        plot.halfSpanKm = std::max(0.55f, std::max(spanE * 0.72f, spanN * 1.05f));
    } else {
        plot.centerEastKm = 0.0f;
        plot.centerNorthKm = 0.0f;
        plot.halfSpanKm = 30.0f;
    }

    // Synthesize concise Order-of-Battle (OOB) briefing line for the left mission list (zero chopped paragraphs!)
    {
        auto appendUnique = [](std::vector<std::string>& dst, const std::string& val) {
            if (val.empty()) return;
            if (std::find(dst.begin(), dst.end(), val) == dst.end()) dst.push_back(val);
        };
        auto joinDot = [](const std::vector<std::string>& v, const char* sep) {
            std::string out;
            for (std::size_t i = 0; i < v.size(); ++i) {
                if (i > 0) out += sep;
                out += v[i];
            }
            return out;
        };
        std::vector<std::string> blueTypes, redTypes, carriers, tankers, runways;
        for (const auto& e : plot.entities) {
            if (e.kind == 4) appendUnique(carriers, e.typeShort);
            else if (e.kind == 5) appendUnique(runways, e.label);
            else if (e.kind == 3) appendUnique(tankers, e.typeShort);
            else if (e.side == 0) appendUnique(blueTypes, e.typeShort);
            else if (e.side == 1) appendUnique(redTypes, e.typeShort);
        }
        std::string sepStr;
        if (plot.sepMaxKm > plot.sepMinKm + 0.5f) {
            char b[32];
            std::snprintf(b, sizeof b, "%.0f-%.0f km", plot.sepMinKm, plot.sepMaxKm);
            sepStr = b;
        } else if (plot.separationKm > 0.1f) {
            char b[32];
            if (plot.separationKm < 10.0f) std::snprintf(b, sizeof b, "%.1f km", plot.separationKm);
            else std::snprintf(b, sizeof b, "%.0f km", plot.separationKm);
            sepStr = b;
        }

        if (!carriers.empty()) {
            std::vector<std::string> air = !blueTypes.empty() ? blueTypes : redTypes;
            plot.oobSummary = joinDot(carriers, " · ");
            if (!air.empty()) plot.oobSummary += "   /   " + joinDot(air, " · ");
        } else if (!runways.empty()) {
            plot.oobSummary = "KSFO " + joinDot(runways, " / ");
            if (!blueTypes.empty()) plot.oobSummary += "   /   " + joinDot(blueTypes, " · ");
        } else if (!tankers.empty()) {
            plot.oobSummary = joinDot(tankers, " · ");
            if (!blueTypes.empty()) plot.oobSummary += "   /   " + joinDot(blueTypes, " · ");
        } else if (!blueTypes.empty() && !redTypes.empty()) {
            plot.oobSummary = joinDot(blueTypes, " · ") + "   vs   " + joinDot(redTypes, " · ");
            if (!sepStr.empty()) plot.oobSummary += "   ·   " + sepStr;
        }
    }

    cached = std::move(plot);
    return cached;
}

void ScenarioHubGui::openScenarioWorkspaceTab(const std::string& scenarioId, bool focusTab, bool showCodeDock) {
    if (scenarioId.empty()) return;
    auto it = std::find(openProjectTabs_.begin(), openProjectTabs_.end(), scenarioId);
    int tabIdx = 1;
    if (it == openProjectTabs_.end()) {
        openProjectTabs_.push_back(scenarioId);
        tabIdx = static_cast<int>(openProjectTabs_.size());
    } else {
        tabIdx = static_cast<int>(std::distance(openProjectTabs_.begin(), it)) + 1;
    }
    if (focusTab && controls_) {
        controls_->activeWorkspaceTab.store(tabIdx, std::memory_order_relaxed);
        controls_->leftActivityTab.store(showCodeDock ? 1 : 0, std::memory_order_relaxed);
    }
    if (const auto* item = findScenarioById(scenarioId)) {
        const std::string entry = resolveEntryFileName(*item);
        std::string targetFile = entry;
        if (auto fIt = activeFileByScenario_.find(scenarioId);
            fIt != activeFileByScenario_.end() && !fIt->second.empty()) {
            targetFile = fIt->second;
        }
        loadProjectFileIntoEditor(item, targetFile, false);
    }
}

std::string ScenarioHubGui::activeWorkspaceScenarioId() const {
    if (!controls_) return selectedScenarioId_;
    const int tab = controls_->activeWorkspaceTab.load(std::memory_order_relaxed);
    if (tab <= 0 || openProjectTabs_.empty()) return {};
    const std::size_t idx = std::min<std::size_t>(static_cast<std::size_t>(tab - 1), openProjectTabs_.size() - 1u);
    return openProjectTabs_[idx];
}

void ScenarioHubGui::updateScenarioCodeExternal(const std::string& id, const std::string& code) {
    std::string entry = "main.py";
    if (auto* item = findScenarioMutable(id)) {
        entry = resolveEntryFileName(*item);
        item->pythonCode = code;
        item->fileContents[entry] = code;
    }
    if ((editorLoadedScenarioId_ == id && (editorLoadedRelPath_.empty() || editorLoadedRelPath_ == entry)) ||
        (selectedScenarioId_ == id && editorLoadedScenarioId_.empty())) {
        editorBuffer_ = code;
        loadedEditorCode_ = code;
        editorDirty_ = false;
        externalSyncFlag_ = true;
        externalSyncScenarioId_ = id;
    }
}

void ScenarioHubGui::setConsoleOutput(const std::string& text, bool isError) {
    // Only append newly arrived lines when `text` extends the previously displayed console buffer.
    std::size_t startPos = 0u;
    if (!consoleOutput_.empty() && text.size() >= consoleOutput_.size() &&
        text.compare(0u, consoleOutput_.size(), consoleOutput_) == 0) {
        startPos = consoleOutput_.size();
    }
    consoleOutput_ = text;
    consoleIsError_ = isError;
    if (isError && !text.empty()) {
        consoleExpanded_ = true;
    }
    if (startPos < text.size()) {
        std::size_t pos = startPos;
        while (pos < text.size()) {
            const std::size_t nl = text.find('\n', pos);
            std::string line = (nl == std::string::npos) ? text.substr(pos) : text.substr(pos, nl - pos);
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
            if (!line.empty()) {
                const bool lineErr = isError && (line.find("Traceback") != std::string::npos ||
                                                 line.find("error") != std::string::npos ||
                                                 line.find("Error") != std::string::npos ||
                                                 line.find("exit=") != std::string::npos);
                const int lvl = lineErr ? 2 : (line.rfind("[warn]", 0) == 0 ? 1 : 0);
                appendLogLine(liveSimTimeS_, std::move(line), lvl);
            }
            if (nl == std::string::npos) break;
            pos = nl + 1u;
        }
    }
}

void ScenarioHubGui::setMcpEndpoint(const std::string& url, bool online) {
    if (!url.empty()) mcpEndpointUrl_ = url;
    mcpOnline_ = online;
    if (controls_) {
        controls_->mcpOnline.store(online, std::memory_order_relaxed);
        controls_->mcpPort.store(parsePortFromUrl(mcpEndpointUrl_, 19540), std::memory_order_relaxed);
    }
}

bool ScenarioHubGui::takeWorkbenchAction(WorkbenchAction& out) {
    if (pendingWorkbenchActions_.empty()) return false;
    out = std::move(pendingWorkbenchActions_.front());
    pendingWorkbenchActions_.pop_front();
    return true;
}

bool ScenarioHubGui::selectScenarioById(const std::string& id) {
    if (const auto* item = findScenarioById(id)) {
        confirmDeleteId_.clear();
        externalSyncFlag_ = false;
        loadSelectedCodeIntoEditor(item);
        return true;
    }
    return false;
}

void ScenarioHubGui::setActiveScenario(std::string scenarioId, std::string statusMessage) {
    activeScenarioId_ = std::move(scenarioId);
    if (!activeScenarioId_.empty()) {
        simulationRunning_ = true;
    }
    if (!statusMessage.empty()) {
        statusMessage_ = std::move(statusMessage);
        statusIsError_ = false;
        statusJustUpdated_ = true;
    }
    for (auto& item : liveScenarios_) {
        item.isRunningLive = (!activeScenarioId_.empty() && item.id == activeScenarioId_);
    }
    if (!activeScenarioId_.empty()) {
        selectScenarioById(activeScenarioId_);
        if (std::find(openProjectTabs_.begin(), openProjectTabs_.end(), activeScenarioId_) == openProjectTabs_.end()) {
            openProjectTabs_.push_back(activeScenarioId_);
        }
    }
}

void ScenarioHubGui::setStatusMessage(std::string message, bool isError) {
    statusMessage_ = std::move(message);
    statusIsError_ = isError;
    statusJustUpdated_ = !statusMessage_.empty();
    if (statusMessage_.empty()) {
        statusShownAtS_ = -1.0;
    }
}

bool ScenarioHubGui::takeRefreshRequest() {
    if (!hasPendingRefresh_) return false;
    hasPendingRefresh_ = false;
    return true;
}

// =============================================================================
// Legacy Compatibility Shims (Preserves Existing Unit Tests & Callers Cleanly)
// =============================================================================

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
            if (card.theatreName.empty()) {
                card.theatreName = !card.locationLabel.empty() ? card.locationLabel : th.string("name", "");
            }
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
                ent.orbitRadiusM = ac.child("behavior_params").number("orbit_radius_m", 0.0);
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
    // Replays are strictly child derivatives under `scenarios/<id>/runs/`; no hardcoded standalone catalog!
    std::vector<ReplayEntry> out;
    std::error_code ec;
    if (recordingsDir.empty() || !std::filesystem::is_directory(recordingsDir, ec)) return out;
    std::vector<std::filesystem::path> files;
    for (const auto& de : std::filesystem::directory_iterator(recordingsDir, ec)) {
        if (!de.is_regular_file(ec)) continue;
        if (toLowerAscii(de.path().extension().string()) == ".fsrec") files.push_back(de.path());
    }
    std::sort(files.begin(), files.end());
    for (const auto& p : files) {
        ReplayEntry e;
        e.id = p.stem().string();
        e.titleZh = p.stem().string();
        e.filePath = p;
        e.available = true;
        e.fileSizeBytes = std::filesystem::file_size(p, ec);
        e.chapters = DebriefTimeline::defaultChaptersForReplay(p);
        out.push_back(std::move(e));
    }
    return out;
}

void ScenarioHubGui::setScenarios(std::vector<ScenarioCard> cards) {
    legacyCards_ = std::move(cards);
    // Project legacy ScenarioCard inputs into LiveScenarioItem view so existing unit tests render cleanly.
    std::vector<LiveScenarioItem> projected;
    projected.reserve(legacyCards_.size());
    for (const auto& c : legacyCards_) {
        LiveScenarioItem item;
        item.id = c.id;
        item.title = c.titleZh.empty() ? c.id : c.titleZh;
        item.description = !c.subtitle.empty() ? c.subtitle : c.summaryZh;
        if (!c.categoryZh.empty()) item.tags.push_back(c.categoryZh);
        if (c.hasCarriers) item.tags.push_back("航母");
        item.scriptPath = "scenarios/" + c.id + "/scenario.py";
        item.pythonCode = makeStarterPythonScript(item.id, item.title);
        item.originLatDeg = c.centerLatDeg;
        item.originLonDeg = c.centerLonDeg;
        item.localSolarHour = c.solarLocalHours;
        item.weather = c.weatherPreset;
        item.seaState = c.seaState;
        item.startInTacview = (c.recommendedViewMode == "tacview");
        item.isRunningLive = (!activeScenarioId_.empty() && activeScenarioId_ == c.id);
        projected.push_back(std::move(item));
    }
    setScenarios(projected);
}

void ScenarioHubGui::setReplays(std::vector<ReplayEntry> replays) {
    legacyReplays_ = std::move(replays);
}

void ScenarioHubGui::setLiveSessions(std::vector<LiveSessionInfo> sessions) {
    legacyLiveSessions_ = std::move(sessions);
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

// =============================================================================
// Render Entry Point: Plan-2 Single-Window Desktop Shell vs Legacy Modal
// =============================================================================

void ScenarioHubGui::record(vsg::CommandBuffer&) const {
    if (!controls_) return;
    if (controls_->plan2DockMode.load(std::memory_order_relaxed)) {
        recordPlan2Shell();
        return;
    }
    // Zero Plan-2 viewport sub-rect atomics whenever legacy mode is active.
    controls_->viewportLeftPx.store(0.0f, std::memory_order_relaxed);
    controls_->viewportTopPx.store(0.0f, std::memory_order_relaxed);
    controls_->viewportRightPx.store(0.0f, std::memory_order_relaxed);
    controls_->viewportBottomPx.store(0.0f, std::memory_order_relaxed);
    controls_->rightDockTopSlotBottomPx.store(0.0f, std::memory_order_relaxed);
    controls_->rightDockTopContentTopPx.store(0.0f, std::memory_order_relaxed);
    controls_->rightDockBotContentTopPx.store(0.0f, std::memory_order_relaxed);
    recordLegacyWorkbench();
}

// =============================================================================
// Plan-2 Single-Window Aerospace Desktop Workbench Shell
// =============================================================================

void ScenarioHubGui::recordPlan2Shell() const {
    const float s = activeLayoutScale();
    const ImGuiIO& io = ImGui::GetIO();
    const ImVec2 disp(std::max(320.0f, io.DisplaySize.x), std::max(240.0f, io.DisplaySize.y));

    const float topBarH = std::round(50.0f * s);
    const float bodyH = std::max(1.0f, disp.y - topBarH);

    // Ensure openProjectTabs_ only holds live scenarios; auto-seed if activeWorkspaceTab >= 1 with empty tabs.
    int activeTab = controls_->activeWorkspaceTab.load(std::memory_order_relaxed);
    if (activeTab < 0) activeTab = 0;
    if (activeTab >= 1 && openProjectTabs_.empty() && !liveScenarios_.empty()) {
        std::string seedId = !activeScenarioId_.empty() ? activeScenarioId_
                           : !selectedScenarioId_.empty() ? selectedScenarioId_
                                                          : liveScenarios_.front().id;
        if (findScenarioById(seedId) == nullptr) seedId = liveScenarios_.front().id;
        openProjectTabs_.push_back(seedId);
    }
    if (activeTab > static_cast<int>(openProjectTabs_.size())) {
        activeTab = static_cast<int>(openProjectTabs_.size());
        controls_->activeWorkspaceTab.store(activeTab, std::memory_order_relaxed);
    }

    const bool isListView = (activeTab == 0);
    const std::string activeWsId = isListView ? std::string{} : openProjectTabs_[static_cast<std::size_t>(activeTab - 1)];
    const LiveScenarioItem* activeWsProj = isListView ? nullptr : findScenarioById(activeWsId);
    if (!isListView && !activeWsProj && !liveScenarios_.empty()) {
        activeWsProj = &liveScenarios_.front();
    }

    // Keep editor synchronized with active workspace scenario's active file.
    if (activeWsProj && editorLoadedScenarioId_ != activeWsProj->id) {
        const std::string entry = resolveEntryFileName(*activeWsProj);
        std::string targetFile = entry;
        if (auto it = activeFileByScenario_.find(activeWsProj->id);
            it != activeFileByScenario_.end() && !it->second.empty()) {
            targetFile = it->second;
        } else if (!activeWsProj->activeFile.empty()) {
            targetFile = activeWsProj->activeFile;
        }
        loadProjectFileIntoEditor(activeWsProj, targetFile, false);
    }

    // Compute exact Plan-2 dock geometry and export viewport sub-rect atomically.
    // DEFECT #2: Far-left activity bar (actW = 0) & redundant entity outline (leftActTab == 2) completely removed!
    constexpr float actW = 0.0f;
    int rawLeftTab = controls_->leftActivityTab.load(std::memory_order_relaxed);
    if (rawLeftTab != 0 && rawLeftTab != 1) {
        rawLeftTab = 0;
        controls_->leftActivityTab.store(0, std::memory_order_relaxed);
    }
    if (editorStandaloneOpen_ && !editorStandaloneScenarioId_.empty() &&
        findScenarioById(editorStandaloneScenarioId_) == nullptr) {
        editorStandaloneOpen_ = false;
        editorStandaloneScenarioId_.clear();
    }
    const bool codeDockOpen = (rawLeftTab == 1) && !editorStandaloneOpen_;
    const bool rightOpen = controls_->rightDockOpen.load(std::memory_order_relaxed);
    const bool bottomOpen = controls_->bottomTrayOpen.load(std::memory_order_relaxed);
    const float slotTabH = std::round(38.0f * s);
    const float bottomTabH = std::round(38.0f * s);
    const float curPanelScale = std::clamp(controls_->panelScale.load(std::memory_order_relaxed), 0.75f, 1.35f);
    const float rightDockPrefW = std::clamp(controls_->rightDockWidthPx.load(std::memory_order_relaxed), 280.0f, 640.0f);
    const float rightSplitterW = rightOpen ? std::max(5.0f, std::round(5.0f * s)) : 0.0f;

    float rightW = rightOpen
        ? std::round(std::clamp(rightDockPrefW * s,
                                std::min(280.0f * s, disp.x * 0.25f),
                                std::min(640.0f * s, disp.x * 0.44f)))
        : 0.0f;
    float splitterW = codeDockOpen ? std::max(5.0f, std::round(5.0f * s)) : 0.0f;
    float leftDockW = 0.0f;
    if (codeDockOpen) {
        const float frac = std::clamp(controls_->leftDockWidthFrac.load(std::memory_order_relaxed), 0.22f, 0.56f);
        const float maxLeftW = std::max(180.0f * s, disp.x - actW - rightW - rightSplitterW - splitterW - std::min(220.0f * s, disp.x * 0.28f));
        const float minLeftW = std::min(240.0f * s, maxLeftW);
        leftDockW = std::round(std::clamp(disp.x * frac, minLeftW, maxLeftW));
    }

    float vpLeft = actW + leftDockW + splitterW;
    float vpRight = disp.x - rightW - rightSplitterW;
    if (vpRight < vpLeft + 64.0f) {
        const float deficit = (vpLeft + 64.0f) - vpRight;
        const float trimLeft = std::min(leftDockW, deficit);
        leftDockW -= trimLeft;
        vpLeft = actW + leftDockW + splitterW;
        if (vpRight < vpLeft + 64.0f && rightW > 0.0f) {
            rightW = std::max(0.0f, rightW - ((vpLeft + 64.0f) - vpRight));
            vpRight = disp.x - rightW - rightSplitterW;
        }
    }
    const float rawBotH = std::clamp(controls_->bottomTrayHeightPx.load(std::memory_order_relaxed), 130.0f, 440.0f);
    const float bottomH = bottomOpen ? std::round(std::clamp(rawBotH * s, 120.0f * s, bodyH * 0.50f)) : 0.0f;
    const float vpTop = topBarH;
    const float vpBottom = std::max(vpTop + 64.0f, disp.y - bottomH);
    const float splitY = std::round(topBarH + bodyH * 0.5f);

    controls_->topBarBottomPx.store(topBarH, std::memory_order_relaxed);
    controls_->topBarRightPx.store(disp.x, std::memory_order_relaxed);
    if (isListView) {
        controls_->viewportLeftPx.store(0.0f, std::memory_order_relaxed);
        controls_->viewportTopPx.store(0.0f, std::memory_order_relaxed);
        controls_->viewportRightPx.store(0.0f, std::memory_order_relaxed);
        controls_->viewportBottomPx.store(0.0f, std::memory_order_relaxed);
        controls_->leftDockRightPx.store(0.0f, std::memory_order_relaxed);
        controls_->leftDockTopPx.store(0.0f, std::memory_order_relaxed);
        controls_->bottomBarTopPx.store(0.0f, std::memory_order_relaxed);
        controls_->rightDockLeftPx.store(0.0f, std::memory_order_relaxed);
        controls_->rightDockTopSlotBottomPx.store(0.0f, std::memory_order_relaxed);
        controls_->rightDockTopContentTopPx.store(0.0f, std::memory_order_relaxed);
        controls_->rightDockBotContentTopPx.store(0.0f, std::memory_order_relaxed);
    } else {
        controls_->viewportLeftPx.store(vpLeft, std::memory_order_relaxed);
        controls_->viewportTopPx.store(vpTop, std::memory_order_relaxed);
        controls_->viewportRightPx.store(vpRight, std::memory_order_relaxed);
        controls_->viewportBottomPx.store(vpBottom, std::memory_order_relaxed);
        controls_->leftDockRightPx.store(vpLeft, std::memory_order_relaxed);
        controls_->leftDockTopPx.store(topBarH, std::memory_order_relaxed);
        controls_->bottomBarTopPx.store(bottomOpen ? vpBottom : 0.0f, std::memory_order_relaxed);
        controls_->rightDockLeftPx.store(rightOpen ? vpRight : 0.0f, std::memory_order_relaxed);
        controls_->rightDockTopSlotBottomPx.store(rightOpen ? splitY : 0.0f, std::memory_order_relaxed);
        controls_->rightDockTopContentTopPx.store(rightOpen ? (topBarH + slotTabH) : 0.0f, std::memory_order_relaxed);
        controls_->rightDockBotContentTopPx.store(rightOpen ? (splitY + 1.0f + slotTabH) : 0.0f, std::memory_order_relaxed);
    }

    // Plan-2 opaque studio graphite sRGB tokens (alpha = 255 eliminates Vulkan sRGB blend wash-out).
    const ImU32 colTopBarBg    = palette::p2TopBar();             // #10151e
    const ImU32 colBaseBg      = palette::p2Base();               // #0b0e14
    const ImU32 colEditorBg    = palette::p2Base();               // #0b0e14
    const ImU32 colGutterBg    = colour(9, 12, 18, 255);          // #090c12
    const ImU32 colDockBg      = palette::p2Dock();               // #0d121a
    const ImU32 colSubHdrBg    = palette::p2SubHeader();          // #10151e
    const ImU32 colCardBg      = palette::p2Card();               // #141a24
    const ImU32 colCardElev    = palette::p2CardElevated();       // #151b26
    const ImU32 colCardHover   = palette::p2CardHover();          // #1a2230
    const ImU32 colCardSel     = palette::p2CardSelected();       // #162234
    const ImU32 colDivider     = palette::p2Divider();            // #232d40
    const ImU32 colDividerStr  = palette::p2DividerStrong();      // #313f59
    const ImU32 colChipBg      = palette::p2ChipBg();             // #171e2b
    const ImU32 colChipHover   = palette::p2ChipHover();          // #202a3c
    const ImU32 colChipBdr     = palette::p2ChipBorder();         // #263247
    const ImU32 colPillActBg   = palette::p2PillActiveBg();       // #142a42
    const ImU32 colPillActHov  = palette::p2PillActiveHover();    // #1a3857
    const ImU32 colPillActBdr  = palette::p2PillActiveBorder();   // #2e6ca0
    const ImU32 colPillActTxt  = palette::p2PillActiveText();     // #7dd3fc
    const ImU32 colCtaText     = colour(248, 250, 252, 255);      // #f8fafc
    const ImU32 colNeuBtnBg    = palette::p2NeutralBtn();         // #192231
    const ImU32 colNeuBtnHov   = palette::p2NeutralBtnHover();    // #233045
    const ImU32 colNeuBtnBdr   = palette::p2NeutralBtnBorder();   // #2f405c
    const ImU32 colAccentSky   = colour(56, 189, 248, 255);       // #38bdf8
    const ImU32 colAccentTeal  = colour(45, 212, 191, 255);       // #2dd4bf
    const ImU32 colEmerald     = colour(52, 211, 153, 255);       // #34d399
    const ImU32 colAmber       = colour(251, 191, 36, 255);       // #fbbf24
    const ImU32 colRose        = colour(251, 113, 133, 255);      // #fb7185
    const ImU32 colAmberPillBg = colour(43, 33, 14, 255);         // #2b210e
    const ImU32 colAmberPillHv = colour(59, 45, 18, 255);         // #3b2d12
    const ImU32 colAmberPillBd = colour(110, 82, 27, 255);        // #6e521b
    const ImU32 colAmberText   = colour(253, 230, 138, 255);      // #fde68a
    const ImU32 colTextPri     = colour(241, 245, 249, 255);      // #f1f5f9
    const ImU32 colTextChip    = colour(203, 213, 225, 255);      // #cbd5e1
    const ImU32 colTextSec     = colour(148, 163, 184, 255);      // #94a3b8
    const ImU32 colTextMut     = colour(100, 116, 139, 255);      // #64748b

    const ImVec4 bgTopBarV4 = palette::p2TopBarV4();
    const ImVec4 bgBaseV4   = palette::p2BaseV4();
    const ImVec4 bgDockV4   = palette::p2DockV4();
    const ImVec4 bgSubHdrV4 = palette::p2SubHeaderV4();

    const bool pushedBodyFont = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.body);
    if (pushedBodyFont) ImGui::PushFont(gProductFonts.body);

    const ImGuiWindowFlags dockWinFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                          ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                          ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                                          ImGuiWindowFlags_NoSavedSettings;

    auto openProjectAction = [&](const std::string& scenarioId, bool showCodeDock, bool runLiveNow,
                                 const std::string& openSpecificFile = {}, bool useInspectorRunOpts = false) {
        if (scenarioId.empty()) return;
        auto it = std::find(openProjectTabs_.begin(), openProjectTabs_.end(), scenarioId);
        int tabIdx = 1;
        if (it == openProjectTabs_.end()) {
            openProjectTabs_.push_back(scenarioId);
            tabIdx = static_cast<int>(openProjectTabs_.size());
        } else {
            tabIdx = static_cast<int>(std::distance(openProjectTabs_.begin(), it)) + 1;
        }
        controls_->activeWorkspaceTab.store(tabIdx, std::memory_order_relaxed);
        controls_->leftActivityTab.store(showCodeDock ? 1 : 0, std::memory_order_relaxed);
        if (const auto* item = findScenarioById(scenarioId)) {
            const std::string fileToOpen = !openSpecificFile.empty() ? openSpecificFile : resolveEntryFileName(*item);
            loadProjectFileIntoEditor(item, fileToOpen, !openSpecificFile.empty());
        }
        if (runLiveNow) {
            WorkbenchAction act{};
            act.kind = WorkbenchAction::Kind::RunLiveScenario;
            act.scenarioId = scenarioId;
            if (const auto* item = findScenarioById(scenarioId)) {
                act.pythonCode = item->pythonCode;
            }
            act.recordDerivedReplay = useInspectorRunOpts ? recordDerivedReplay_ : liveRecordingDerived_;
            act.seed = useInspectorRunOpts ? parseOptionalSeed(seedBuf_) : -1;
            queueAction(std::move(act));
        } else {
            WorkbenchAction act{};
            act.kind = WorkbenchAction::Kind::SwitchWorkspaceTab;
            act.scenarioId = scenarioId;
            queueAction(std::move(act));
        }
    };

    auto triggerSaveFile = [&](const LiveScenarioItem* proj, bool alsoReload) {
        if (!proj) return;
        const std::string relPath = activeOpenFilePath();
        const std::string entry = resolveEntryFileName(*proj);
        if (auto* mut = findScenarioMutable(proj->id)) {
            mut->fileContents[relPath] = editorBuffer_;
            if (relPath == entry) mut->pythonCode = editorBuffer_;
        }
        unsavedFileBuffers_.erase(unsavedBufferKey(proj->id, relPath));
        loadedEditorCode_ = editorBuffer_;
        editorDirty_ = false;
        externalSyncFlag_ = false;

        WorkbenchAction saveAct{};
        saveAct.kind = WorkbenchAction::Kind::SaveProjectFile;
        saveAct.scenarioId = proj->id;
        saveAct.relFilePath = relPath;
        saveAct.pythonCode = editorBuffer_;
        queueAction(std::move(saveAct));

        if (alsoReload) {
            WorkbenchAction runAct{};
            runAct.kind = WorkbenchAction::Kind::RunLiveScenario;
            runAct.scenarioId = proj->id;
            runAct.pythonCode = (relPath == entry) ? editorBuffer_ : proj->pythonCode;
            runAct.recordDerivedReplay = liveRecordingDerived_;
            runAct.seed = -1;
            queueAction(std::move(runAct));
        }
    };

    auto drawRosterTableBody = [&](const char* tableId) {
        if (vehicleRoster_.empty() && carrierRoster_.empty()) {
            const ImVec2 avail = ImGui::GetContentRegionAvail();
            const char* emptyTxt = "当前场景无实体";
            const ImVec2 tSz = calcTierText(FontTier::Body, s, emptyTxt);
            const ImVec2 cp = ImGui::GetCursorScreenPos();
            drawTierText(ImGui::GetWindowDrawList(), FontTier::Body, s,
                         ImVec2(cp.x + std::max(10.0f * s, (avail.x - tSz.x) * 0.5f),
                                cp.y + std::max(14.0f * s, (avail.y - tSz.y) * 0.42f)),
                         colTextMut, emptyTxt);
            return;
        }
        const ImGuiTableFlags tFlags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH |
                                       ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
        ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(9.0f * s, 5.0f * s));
        ImGui::PushStyleColor(ImGuiCol_TableHeaderBg, bgSubHdrV4);
        ImGui::PushStyleColor(ImGuiCol_TableRowBg, bgDockV4);
        ImGui::PushStyleColor(ImGuiCol_TableRowBgAlt, tint(18.0f / 255.0f, 24.0f / 255.0f, 34.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_TableBorderLight, tint(35.0f / 255.0f, 45.0f / 255.0f, 64.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Header, tint(20.0f / 255.0f, 34.0f / 255.0f, 54.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_HeaderHovered, tint(26.0f / 255.0f, 34.0f / 255.0f, 48.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_HeaderActive, tint(21.0f / 255.0f, 43.0f / 255.0f, 68.0f / 255.0f, 1.0f));

        if (ImGui::BeginTable(tableId, 6, tFlags)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            const float availW = std::max(340.0f * s, ImGui::GetContentRegionAvail().x);
            const float nameW = std::round(std::clamp(availW * 0.25f, 128.0f * s, 230.0f * s));
            const float typeW = std::round(std::clamp(availW * 0.16f, 88.0f * s, 146.0f * s));
            const float altW  = std::round(std::clamp(availW * 0.12f, 68.0f * s, 118.0f * s));
            const float spdW  = std::round(std::clamp(availW * 0.13f, 74.0f * s, 118.0f * s));
            const float hdgW  = std::round(std::clamp(availW * 0.10f, 56.0f * s, 96.0f * s));
            ImGui::TableSetupColumn("名称", ImGuiTableColumnFlags_WidthFixed, nameW);
            ImGui::TableSetupColumn("类型", ImGuiTableColumnFlags_WidthFixed, typeW);
            ImGui::TableSetupColumn("海高", ImGuiTableColumnFlags_WidthFixed, altW);
            ImGui::TableSetupColumn("速度", ImGuiTableColumnFlags_WidthFixed, spdW);
            ImGui::TableSetupColumn("航向", ImGuiTableColumnFlags_WidthFixed, hdgW);
            ImGui::TableSetupColumn("状态", ImGuiTableColumnFlags_WidthStretch, 1.0f);

            const bool hasMicro = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.micro);
            if (hasMicro) ImGui::PushFont(gProductFonts.micro);
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(colTextSec));
            ImGui::TableHeadersRow();
            ImGui::PopStyleColor();
            if (hasMicro) ImGui::PopFont();

            const std::uint32_t curSelCarrier = controls_->selectedCarrierId.load(std::memory_order_relaxed);
            const int curSelSlot = controls_->selectedVehicle.load(std::memory_order_relaxed);

            // 1. Clickable Aircraft Carriers (full camera follow support!)
            for (std::size_t ci = 0; ci < carrierRoster_.size(); ++ci) {
                const auto& car = carrierRoster_[ci];
                const bool isSelCar = (curSelCarrier != 0u && curSelCarrier == car.id);
                ImGui::PushID(static_cast<int>(10000u + ci));
                ImGui::TableNextRow();
                if (isSelCar) {
                    ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, colCardSel);
                }

                ImGui::TableSetColumnIndex(0);
                const ImVec2 cellPos = ImGui::GetCursorScreenPos();
                const float lineH = ImGui::GetTextLineHeight();
                const float dx = 4.2f * s;
                const ImVec2 ctr(cellPos.x + 5.5f * s, cellPos.y + lineH * 0.5f);
                const ImVec2 dia[4] = {{ctr.x, ctr.y - dx}, {ctr.x + dx, ctr.y}, {ctr.x, ctr.y + dx}, {ctr.x - dx, ctr.y}};
                ImGui::GetWindowDrawList()->AddConvexPolyFilled(dia, 4, colAccentTeal);
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 14.0f * s);
                char carLbl[128];
                std::snprintf(carLbl, sizeof carLbl, "%s##car_row_%u",
                              car.name.empty() ? "航母" : car.name.c_str(), static_cast<unsigned>(car.id));
                if (ImGui::Selectable(carLbl, isSelCar, ImGuiSelectableFlags_SpanAllColumns)) {
                    controls_->selectedCarrierId.store(car.id, std::memory_order_relaxed);
                    controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                }

                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colAccentTeal), "%s",
                                   car.classLabelZh.empty() ? "航空母舰" : car.classLabelZh.c_str());

                ImGui::TableSetColumnIndex(2);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "%.0f m", car.deckHeightM);

                ImGui::TableSetColumnIndex(3);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "%.0f kt", car.speedMs * 1.943844);

                ImGui::TableSetColumnIndex(4);
                const double hdgNorm = std::fmod(car.headingDeg + 360.0, 360.0);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextChip), "%03.0f°", hdgNorm);

                ImGui::TableSetColumnIndex(5);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(car.foulDeck ? colAmber : colEmerald),
                                   "%s · WOD %.0fkt",
                                   car.foulDeck ? "甲板占用" : "可起降",
                                   car.wodHeadMs * 1.943844);
                ImGui::PopID();
            }

            // 2. Active Aircraft / Weapon Vehicles
            for (std::size_t i = 0; i < vehicleRoster_.size(); ++i) {
                const auto& row = vehicleRoster_[i];
                if (!row.alive) continue;
                const bool isSel = (curSelCarrier == 0u && row.slot == curSelSlot);
                ImGui::PushID(static_cast<int>(i));
                ImGui::TableNextRow();
                if (isSel) {
                    ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, colCardSel);
                }

                ImGui::TableSetColumnIndex(0);
                const ImVec2 cellPos = ImGui::GetCursorScreenPos();
                const float lineH = ImGui::GetTextLineHeight();
                const ImU32 dotCol = (row.faction == "red")    ? colRose
                                   : (row.faction == "blue")   ? colAccentSky
                                   : (row.faction == "weapon") ? colAmber
                                                               : colTextSec;
                ImGui::GetWindowDrawList()->AddCircleFilled(
                    ImVec2(cellPos.x + 5.0f * s, cellPos.y + lineH * 0.5f), 3.2f * s, dotCol, 10);
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 14.0f * s);
                char selLbl[128];
                std::snprintf(selLbl, sizeof selLbl, "%s##veh_row_%d",
                              row.callsign.empty() ? "entity" : row.callsign.c_str(), row.slot);
                if (ImGui::Selectable(selLbl, isSel, ImGuiSelectableFlags_SpanAllColumns)) {
                    selectedVehicleIdx_ = row.slot;
                    controls_->selectedCarrierId.store(0u, std::memory_order_relaxed);
                    controls_->selectedVehicle.store(row.slot, std::memory_order_relaxed);
                    controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                }

                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextSec), "%s", row.aircraftType.c_str());

                ImGui::TableSetColumnIndex(2);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "%.0f m", row.altitudeMslM);

                ImGui::TableSetColumnIndex(3);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "%.0f m/s", row.airspeedMs);

                ImGui::TableSetColumnIndex(4);
                const double hdgNorm = std::fmod(row.headingDeg + 360.0, 360.0);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextChip), "%03.0f°", hdgNorm);

                ImGui::TableSetColumnIndex(5);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextSec), "%s",
                                   row.statusText.empty() ? "正常" : row.statusText.c_str());
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        ImGui::PopStyleColor(7);
        ImGui::PopStyleVar(1);
    };

    const bool isReplayNow = liveIsReplay_ ||
                             (controls_->replayEnd.load(std::memory_order_relaxed) >
                              controls_->replayStart.load(std::memory_order_relaxed));

    // =========================================================================
    // 1. SINGLE-ROW 44px*s STUDIO TOP TAB-BAR ("##plan2_topbar") — DEFECT #3
    // =========================================================================
    {
        ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(disp.x, topBarH), ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, bgTopBarV4);

        if (ImGui::Begin("##plan2_topbar", nullptr, dockWinFlags)) {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(ImVec2(0.0f, 0.0f), ImVec2(disp.x, topBarH), colTopBarBg);
            dl->AddLine(ImVec2(0.0f, topBarH - 0.5f), ImVec2(disp.x, topBarH - 0.5f), colDivider, 1.0f);

            const bool isFs = controls_->windowIsFullscreen.load(std::memory_order_relaxed);
            const float ctlH = std::round(34.0f * s);
            const float ctlY = std::round((topBarH - ctlH) * 0.5f);
            const float ctlCy = ctlY + ctlH * 0.5f;
            const float popupY = topBarH + 3.0f * s;

            const float winBtnW = std::round(36.0f * s);
            const float winGroupW = isFs ? (winBtnW * 3.0f) : 0.0f;
            const float osStartX = disp.x - winGroupW;
            float rightZoneStartX = osStartX;

            // Borderless fullscreen has no native OS titlebar: draw Minimize | Windowed | Close.
            // In windowed mode, Windows already draws native OS titlebar controls, and no top-right
            // fullscreen button is shown.
            const ImU32 winHoverBg = srgbMix(16, 21, 30, 255, 255, 255, 0.09f);
            const ImU32 winActBg   = srgbMix(16, 21, 30, 255, 255, 255, 0.16f);
            if (isFs) {
                for (int wi = 0; wi < 3; ++wi) {
                    const bool isClose = (wi == 2);
                    const float bx = osStartX + static_cast<float>(wi) * winBtnW;
                    ImGui::SetCursorScreenPos(ImVec2(bx, 0.0f));
                    char wid[24];
                    std::snprintf(wid, sizeof wid, "##p2_wcap_%d", wi);
                    const bool clicked = ImGui::InvisibleButton(wid, ImVec2(winBtnW, topBarH - 1.0f));
                    const bool hov = ImGui::IsItemHovered();
                    const bool act = ImGui::IsItemActive();
                    if (isClose) {
                        if (act) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), colour(185, 28, 38, 255));
                        else if (hov) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), colour(220, 38, 48, 255));
                    } else {
                        if (act) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), winActBg);
                        else if (hov) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), winHoverBg);
                    }
                    const ImU32 ic = (isClose && hov) ? colTextPri : (hov ? colTextPri : colTextSec);
                    drawWinCaptionIcon(dl, bx + winBtnW * 0.5f, topBarH * 0.5f, 5.2f * s, wi, isFs, ic, s);
                    if (clicked) {
                        if (wi == 0) controls_->windowMinimizeRequested.store(true, std::memory_order_relaxed);
                        else if (wi == 1) controls_->windowToggleModeRequested.store(true, std::memory_order_relaxed);
                        else controls_->quit.store(true, std::memory_order_relaxed);
                    }
                    if (hov) {
                        ImGui::SetTooltip("%s", wi == 0 ? "最小化" : wi == 1 ? "窗口化" : "关闭");
                    }
                }
            }

            // Helper for sleek studio pill buttons with optional active accent
            // accent: 0=neutral, 1=sky active, 2=teal/tacview active, 3=amber warning/FoW active, 4=emerald update ready
            auto drawPillChrome = [&](float x, float w, bool hov, int accent,
                                      float rad = 6.0f, ImDrawFlags rFlags = ImDrawFlags_None) {
                ImU32 bg = hov ? colChipHover : colChipBg;
                ImU32 bdr = hov ? colDividerStr : colChipBdr;
                if (accent == 1) {
                    bg = hov ? colPillActHov : colPillActBg;
                    bdr = colPillActBdr;
                } else if (accent == 2) {
                    bg = hov ? colour(18, 66, 72, 255) : colour(14, 52, 58, 255);
                    bdr = colour(38, 128, 134, 255);
                } else if (accent == 3) {
                    bg = hov ? colAmberPillHv : colAmberPillBg;
                    bdr = colAmberPillBd;
                } else if (accent == 4) {
                    bg = hov ? colour(16, 78, 56, 255) : colour(12, 62, 44, 255);
                    bdr = colour(46, 178, 126, 255);
                }
                dl->AddRectFilled(ImVec2(x, ctlY), ImVec2(x + w, ctlY + ctlH), bg, rad * s, rFlags);
                dl->AddRect(ImVec2(x, ctlY), ImVec2(x + w, ctlY + ctlH), bdr, rad * s, 1.0f, rFlags);
            };

            auto pillFg = [&](bool hov, int accent) -> ImU32 {
                if (accent == 1) return colPillActTxt;
                if (accent == 2) return colour(110, 240, 228, 255);
                if (accent == 3) return colAmberText;
                if (accent == 4) return colour(120, 245, 192, 255);
                return hov ? colTextPri : colTextChip;
            };

            // -----------------------------------------------------------------
            // ALWAYS-VISIBLE SYSTEM GROUP (left of OS window buttons): [离线地图] + [日志] + [v1.0.x / 更新]
            // -----------------------------------------------------------------
            float sysStartX = osStartX;
            {
                const int mState = mapsUi_.state;
                const bool mBusy = (mState == 1 || mState == 5 || mState == 6 || mState == 7);
                const bool mInstalled = (mState == 3);
                const bool mCanGet = (mState == 2 || mState == 4);

                char mapLbl[48];
                if (mState == 1) {
                    std::snprintf(mapLbl, sizeof mapLbl, "检查地图...");
                } else if (mState == 5) {
                    const int pct = (mapsUi_.totalBytes > 0)
                        ? static_cast<int>(std::clamp(100.0 * static_cast<double>(mapsUi_.downloadedBytes) /
                                                      static_cast<double>(mapsUi_.totalBytes), 0.0, 100.0))
                        : 0;
                    std::snprintf(mapLbl, sizeof mapLbl, "地图 %d%%", pct);
                } else if (mState == 6) {
                    const int pct = (mapsUi_.totalBytes > 0)
                        ? static_cast<int>(std::clamp(100.0 * static_cast<double>(mapsUi_.verifiedBytes) /
                                                      static_cast<double>(mapsUi_.totalBytes), 0.0, 100.0))
                        : 0;
                    std::snprintf(mapLbl, sizeof mapLbl, "校验 %d%%", pct);
                } else if (mState == 7) {
                    const int pct = (mapsUi_.totalFiles > 0)
                        ? static_cast<int>(std::clamp(100.0 * static_cast<double>(mapsUi_.extractedFiles) /
                                                      static_cast<double>(mapsUi_.totalFiles), 0.0, 100.0))
                        : 0;
                    std::snprintf(mapLbl, sizeof mapLbl, "解压 %d%%", pct);
                } else if (mState == 8) {
                    std::snprintf(mapLbl, sizeof mapLbl, "地图重试");
                } else if (mInstalled) {
                    std::snprintf(mapLbl, sizeof mapLbl, "离线地图");
                } else {
                    std::snprintf(mapLbl, sizeof mapLbl, "下载地图");
                }

                const int uState = updateUi_.state;
                const bool uAvail = (uState == 3);
                const bool uBusy = (uState == 1 || uState == 4 || uState == 5 || uState == 6 || uState == 8);
                const bool uReady = (uState == 7);

                char updLbl[64];
                if (uState == 1) {
                    std::snprintf(updLbl, sizeof updLbl, "检查中...");
                } else if (uAvail) {
                    std::snprintf(updLbl, sizeof updLbl, "更新 v%s",
                                  updateUi_.remoteVersion.empty() ? "新" : updateUi_.remoteVersion.c_str());
                } else if (uState == 4) {
                    const int pct = (updateUi_.totalBytes > 0)
                        ? static_cast<int>(std::clamp(100.0 * static_cast<double>(updateUi_.downloadedBytes) /
                                                      static_cast<double>(updateUi_.totalBytes), 0.0, 100.0))
                        : 0;
                    std::snprintf(updLbl, sizeof updLbl, "更新 %d%%", pct);
                } else if (uState == 5) {
                    std::snprintf(updLbl, sizeof updLbl, "校验中...");
                } else if (uState == 6) {
                    std::snprintf(updLbl, sizeof updLbl, "解压中...");
                } else if (uReady) {
                    std::snprintf(updLbl, sizeof updLbl, "重启更新");
                } else if (uState == 8) {
                    std::snprintf(updLbl, sizeof updLbl, "应用中...");
                } else {
                    std::snprintf(updLbl, sizeof updLbl, "v%s",
                                  updateUi_.localVersion.empty() ? "1.0.0" : updateUi_.localVersion.c_str());
                }

                const char* diagLbl = diagUi_.uploading ? "上传中..." : "日志";
                const float mapBtnW = std::round(calcTierText(FontTier::Micro, s, mapLbl).x + 24.0f * s);
                const float diagBtnW = std::round(calcTierText(FontTier::Micro, s, diagLbl).x + 22.0f * s);
                const float updBtnW = std::round(calcTierText(FontTier::Micro, s, updLbl).x + (uAvail || uReady ? 26.0f : 18.0f) * s);
                const float sysGap = std::round(5.0f * s);
                const float sysRightPad = std::round(8.0f * s);
                const float sysGroupW = mapBtnW + sysGap + diagBtnW + sysGap + updBtnW + sysRightPad;

                sysStartX = std::max(140.0f * s, osStartX - sysGroupW);
                rightZoneStartX = sysStartX;

                // [下载地图 / 离线地图] Offline HD Maps Resource Pack Pill
                {
                    const float mx = sysStartX;
                    const int mAccent = mBusy ? 1 : (mState == 8 ? 3 : (mCanGet ? 2 : 0));
                    ImGui::SetCursorScreenPos(ImVec2(mx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_maps_btn", ImVec2(mapBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(mx, mapBtnW, hov, mAccent);
                    const ImU32 mDotCol = mBusy ? colAccentSky
                        : (mState == 8 ? colAmber
                        : (mInstalled ? colEmerald : colAccentTeal));
                    dl->AddCircleFilled(ImVec2(mx + 9.0f * s, ctlCy), 2.8f * s, mDotCol, 10);
                    const ImVec2 mSz = calcTierText(FontTier::Micro, s, mapLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(mx + 16.0f * s, ctlCy - mSz.y * 0.5f),
                                 pillFg(hov, mAccent), mapLbl);
                    if (hov) {
                        ImGui::SetTooltip("%s", mInstalled
                            ? "离线高清卫星与 3D 地形地图已就绪，点击查看详情或重新校验"
                            : "下载并安装 2.27 GB 离线高清卫星影像与 3D 地形包（支持一键安装与自动清理）");
                    }
                    if (clicked) ImGui::OpenPopup("##p2_maps_popup");

                    if (beginP2Popup("##p2_maps_popup", mx, popupY, disp.x, 440.0f * s, s)) {
                        const char* stBadge = "在线模式";
                        ImVec4 stBadgeCol = tint(0.68f, 0.78f, 0.88f);
                        if (mState == 1) { stBadge = "检查中"; stBadgeCol = tint(0.45f, 0.78f, 0.98f); }
                        else if (mState == 2) { stBadge = "未安装"; stBadgeCol = tint(0.44f, 0.88f, 0.86f); }
                        else if (mState == 3) { stBadge = "已安装"; stBadgeCol = tint(0.32f, 0.92f, 0.65f); }
                        else if (mState == 4) { stBadge = "有更新"; stBadgeCol = tint(0.96f, 0.76f, 0.28f); }
                        else if (mState == 5) { stBadge = "下载中"; stBadgeCol = tint(0.45f, 0.78f, 0.98f); }
                        else if (mState == 6) { stBadge = "校验中"; stBadgeCol = tint(0.45f, 0.78f, 0.98f); }
                        else if (mState == 7) { stBadge = "解压中"; stBadgeCol = tint(0.45f, 0.78f, 0.98f); }
                        else if (mState == 8) { stBadge = "异常"; stBadgeCol = tint(0.96f, 0.44f, 0.44f); }

                        ImGui::Text("离线高清地图资源包");
                        ImGui::SameLine();
                        ImGui::TextColored(stBadgeCol, "· %s", stBadge);
                        ImGui::Separator();

                        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 385.0f * s);
                        ImGui::TextColored(tint(0.84f, 0.90f, 0.96f),
                                           "内容：ArcGIS 高清卫星影像 + AWS Terrarium 3D 高程地形 + 全球海陆掩膜与云层");
                        ImGui::PopTextWrapPos();

                        const double packGb = mapsUi_.remoteBytes > 0
                            ? static_cast<double>(mapsUi_.remoteBytes) / (1024.0 * 1024.0 * 1024.0)
                            : 2.27;
                        if (mapsUi_.hasRemotePack) {
                            if (mapsUi_.remoteFileCount > 0) {
                                ImGui::Text("资源大小: %.2f GB  ·  包含 %llu 个瓦片文件",
                                            packGb, static_cast<unsigned long long>(mapsUi_.remoteFileCount));
                            } else {
                                ImGui::Text("资源大小: %.2f GB", packGb);
                            }
                            if (!mapsUi_.remoteUpdatedAtUtc.empty()) {
                                ImGui::TextDisabled("发布时间: %s", mapsUi_.remoteUpdatedAtUtc.c_str());
                            }
                        } else {
                            ImGui::TextDisabled("资源大小: 约 2.27 GB（点击「刷新清单」获取最新地址）");
                        }

                        if (mapsUi_.freeDiskBytes > 0) {
                            const double freeGb = static_cast<double>(mapsUi_.freeDiskBytes) / (1024.0 * 1024.0 * 1024.0);
                            const bool lowDisk = freeGb < (packGb * 2.0 + 0.3);
                            ImGui::TextColored(lowDisk ? tint(0.96f, 0.62f, 0.32f) : tint(0.68f, 0.76f, 0.84f),
                                               "磁盘可用空间: %.1f GB（下载+解压临时需约 %.1f GB）",
                                               freeGb, packGb * 2.0 + 0.3);
                        }
                        if (!mapsUi_.mapsDir.empty()) {
                            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 385.0f * s);
                            ImGui::TextDisabled("缓存目录: %s", mapsUi_.mapsDir.c_str());
                            ImGui::PopTextWrapPos();
                        }
                        if (mapsUi_.installedLocally && !mapsUi_.installedAtUtc.empty()) {
                            ImGui::TextColored(tint(0.32f, 0.90f, 0.64f), "● 已于 %s 安装（%llu 个瓦片）",
                                               mapsUi_.installedAtUtc.c_str(),
                                               static_cast<unsigned long long>(mapsUi_.installedFileCount));
                        }

                        // Live progress bar for Downloading / Verifying / Extracting
                        if (mState == 5) {
                            const float frac = (mapsUi_.totalBytes > 0)
                                ? static_cast<float>(std::clamp(static_cast<double>(mapsUi_.downloadedBytes) /
                                                                static_cast<double>(mapsUi_.totalBytes), 0.0, 1.0))
                                : 0.0f;
                            const double dlMb = static_cast<double>(mapsUi_.downloadedBytes) / (1024.0 * 1024.0);
                            const double totMb = static_cast<double>(mapsUi_.totalBytes) / (1024.0 * 1024.0);
                            const double spdMb = mapsUi_.speedBytesPerSec / (1024.0 * 1024.0);
                            char progTxt[128];
                            if (mapsUi_.speedBytesPerSec > 1024.0 && mapsUi_.totalBytes > mapsUi_.downloadedBytes) {
                                const double etaS = static_cast<double>(mapsUi_.totalBytes - mapsUi_.downloadedBytes) /
                                                    mapsUi_.speedBytesPerSec;
                                const int etaMin = static_cast<int>(etaS) / 60;
                                const int etaSec = static_cast<int>(etaS) % 60;
                                if (etaMin > 0) {
                                    std::snprintf(progTxt, sizeof progTxt, "%.0f/%.0f MB · %.1f MB/s · 剩余 %d分%02d秒",
                                                  dlMb, totMb, spdMb, etaMin, etaSec);
                                } else {
                                    std::snprintf(progTxt, sizeof progTxt, "%.0f/%.0f MB · %.1f MB/s · 剩余 %d秒",
                                                  dlMb, totMb, spdMb, etaSec);
                                }
                            } else {
                                std::snprintf(progTxt, sizeof progTxt, "%.1f / %.1f MB · %.1f MB/s", dlMb, totMb, spdMb);
                            }
                            ImGui::ProgressBar(frac, ImVec2(385.0f * s, 0.0f), progTxt);
                        } else if (mState == 6) {
                            const float frac = (mapsUi_.totalBytes > 0)
                                ? static_cast<float>(std::clamp(static_cast<double>(mapsUi_.verifiedBytes) /
                                                                static_cast<double>(mapsUi_.totalBytes), 0.0, 1.0))
                                : 0.0f;
                            char progTxt[96];
                            std::snprintf(progTxt, sizeof progTxt, "SHA-256 校验 %.0f%%", frac * 100.0f);
                            ImGui::ProgressBar(frac, ImVec2(385.0f * s, 0.0f), progTxt);
                        } else if (mState == 7) {
                            const float frac = (mapsUi_.totalFiles > 0)
                                ? static_cast<float>(std::clamp(static_cast<double>(mapsUi_.extractedFiles) /
                                                                static_cast<double>(mapsUi_.totalFiles), 0.0, 1.0))
                                : 0.0f;
                            char progTxt[112];
                            std::snprintf(progTxt, sizeof progTxt, "解压瓦片 %llu / %llu (%.0f%%)",
                                          static_cast<unsigned long long>(mapsUi_.extractedFiles),
                                          static_cast<unsigned long long>(mapsUi_.totalFiles),
                                          frac * 100.0f);
                            ImGui::ProgressBar(frac, ImVec2(385.0f * s, 0.0f), progTxt);
                        }

                        if (!mapsUi_.statusMessage.empty()) {
                            const ImVec4 msgCol = (mState == 8) ? tint(0.96f, 0.44f, 0.44f)
                                : (mInstalled ? tint(0.32f, 0.92f, 0.65f) : tint(0.76f, 0.84f, 0.92f));
                            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 385.0f * s);
                            ImGui::TextColored(msgCol, "%s", mapsUi_.statusMessage.c_str());
                            if (!mapsUi_.errorMessage.empty()) {
                                ImGui::TextColored(tint(0.96f, 0.50f, 0.46f), "%s", mapsUi_.errorMessage.c_str());
                            }
                            ImGui::PopTextWrapPos();
                        }

                        ImGui::Separator();

                        if (mState == 5 || mState == 6 || mState == 7) {
                            ImGui::PushStyleColor(ImGuiCol_Button, tint(0.64f, 0.20f, 0.22f, 1.0f));
                            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.76f, 0.25f, 0.28f, 1.0f));
                            if (ImGui::Button(mState == 5 ? "取消下载" : "取消安装", ImVec2(120.0f * s, 0.0f))) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::CancelOfflineMapsDownload;
                                queueAction(std::move(act));
                            }
                            ImGui::PopStyleColor(2);
                        } else {
                            char ctaLbl[64];
                            if (mState == 4) {
                                std::snprintf(ctaLbl, sizeof ctaLbl, "更新离线地图包 (%.2f GB)", packGb);
                            } else if (mInstalled) {
                                std::snprintf(ctaLbl, sizeof ctaLbl, "重新下载并校验 (%.2f GB)", packGb);
                            } else {
                                std::snprintf(ctaLbl, sizeof ctaLbl, "一键下载并安装 (%.2f GB)", packGb);
                            }
                            ImGui::BeginDisabled(mState == 1);
                            if (!mInstalled) {
                                ImGui::PushStyleColor(ImGuiCol_Button, tint(0.08f, 0.54f, 0.58f, 1.0f));
                                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.11f, 0.64f, 0.68f, 1.0f));
                            }
                            if (ImGui::Button(ctaLbl)) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::StartOfflineMapsDownload;
                                queueAction(std::move(act));
                            }
                            if (!mInstalled) ImGui::PopStyleColor(2);
                            ImGui::EndDisabled();

                            ImGui::SameLine();
                            ImGui::BeginDisabled(mState == 1);
                            if (ImGui::Button("刷新清单")) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::CheckOfflineMapsPack;
                                queueAction(std::move(act));
                            }
                            ImGui::EndDisabled();
                        }

                        ImGui::SameLine();
                        if (ImGui::Button("打开 maps 目录")) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::OpenLocalMapsDir;
                            queueAction(std::move(act));
                        }
                        if (!mapsUi_.remoteUrl.empty()) {
                            const bool urlCopied = (ImGui::GetTime() < mapsUrlCopiedFeedbackUntilS_);
                            if (ImGui::SmallButton(urlCopied ? "已复制下载链接" : "复制直链 (供外部工具下载)")) {
                                ImGui::SetClipboardText(mapsUi_.remoteUrl.c_str());
                                mapsUrlCopiedFeedbackUntilS_ = ImGui::GetTime() + 2.0;
                            }
                        }

                        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 385.0f * s);
                        ImGui::TextDisabled("安装完成后自动删除临时压缩包；所有预设场景优先秒读本地缓存，未覆盖区域仍自动联网补齐。");
                        ImGui::PopTextWrapPos();
                        endP2Popup();
                    }
                }

                // [日志] Diagnostic Log Upload Pill
                {
                    const float dx = sysStartX + mapBtnW + sysGap;
                    const int dAccent = diagUi_.uploading ? 1 : (diagUi_.hitchCount250ms > 0u ? 3 : 0);
                    ImGui::SetCursorScreenPos(ImVec2(dx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_diag_btn", ImVec2(diagBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(dx, diagBtnW, hov, dAccent);
                    const ImU32 dDotCol = diagUi_.uploading ? colAccentSky
                        : (diagUi_.hitchCount250ms > 0u ? colAmber
                        : (diagUi_.lastUploadOk ? colEmerald : colTextSec));
                    dl->AddCircleFilled(ImVec2(dx + 9.0f * s, ctlCy), 2.8f * s, dDotCol, 10);
                    const ImVec2 dSz = calcTierText(FontTier::Micro, s, diagLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(dx + 16.0f * s, ctlCy - dSz.y * 0.5f),
                                 pillFg(hov, dAccent), diagLbl);
                    if (hov) ImGui::SetTooltip("完整诊断日志上传与性能/卡顿监控（支持一键上传与自动上报）");
                    if (clicked) ImGui::OpenPopup("##p2_diag_popup");

                    if (beginP2Popup("##p2_diag_popup", dx, popupY, disp.x, 380.0f * s, s)) {
                        ImGui::Text("诊断日志与性能上报");
                        ImGui::SameLine();
                        ImGui::TextDisabled("· v%s", updateUi_.localVersion.c_str());
                        ImGui::Separator();

                        // Live performance & stutter health summary
                        if (diagUi_.fpsP50 > 0.1 || diagUi_.fpsNow > 0.1) {
                            ImGui::Text("帧率: %.0f FPS  |  中位 P50: %.0f  |  1%% Low: %.0f",
                                        diagUi_.fpsNow, diagUi_.fpsP50, diagUi_.fpsP1);
                            ImGui::Text("P99 帧时: %.1f ms  |  峰值: %.1f ms  |  内存: %.0f MB",
                                        diagUi_.frameMsP99, diagUi_.frameMsMax, diagUi_.rssMb);
                            ImGui::TextColored(
                                diagUi_.hitchCount250ms > 0u ? tint(0.96f, 0.72f, 0.25f) : tint(0.58f, 0.74f, 0.68f),
                                "卡顿统计: >100ms %u 次 · >250ms %u 次",
                                static_cast<unsigned>(diagUi_.hitchCount100ms),
                                static_cast<unsigned>(diagUi_.hitchCount250ms));
                        } else {
                            ImGui::TextDisabled("内存: %.0f MB · 进入场景后实时采集帧时与卡顿分布", diagUi_.rssMb);
                        }

                        ImGui::Separator();
                        ImGui::TextDisabled("上传内容：性能帧时、卡顿事件、程序完整日志、脚本控制台、场景实体状态与配置");
                        ImGui::SetNextItemWidth(345.0f * s);
                        ImGui::InputTextWithHint("##p2_diag_note", "选填：描述问题（如：航母降落卡顿/F-16着陆异常）",
                                                 diagNoteBuf_, sizeof diagNoteBuf_);

                        ImGui::BeginDisabled(diagUi_.uploading);
                        ImGui::PushStyleColor(ImGuiCol_Button, tint(0.10f, 0.50f, 0.80f, 1.0f));
                        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.14f, 0.58f, 0.90f, 1.0f));
                        if (ImGui::Button(diagUi_.uploading ? "正在打包并上传..." : "一键上传完整日志",
                                          ImVec2(178.0f * s, 0.0f))) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::UploadDiagnosticLog;
                            act.note = diagNoteBuf_;
                            queueAction(std::move(act));
                        }
                        ImGui::PopStyleColor(2);
                        ImGui::EndDisabled();

                        ImGui::SameLine();
                        if (ImGui::Button("打开本地日志目录")) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::OpenLocalLogsDir;
                            queueAction(std::move(act));
                        }

                        bool autoUp = diagUi_.autoUploadEnabled;
                        if (ImGui::Checkbox("崩溃 / 脚本异常 / 严重卡顿时自动上传完整日志", &autoUp)) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::ToggleAutoUploadLogs;
                            act.flag = autoUp;
                            queueAction(std::move(act));
                        }

                        if (!diagUi_.lastStatusMessage.empty()) {
                            ImGui::Separator();
                            const ImVec4 stCol = diagUi_.uploading ? tint(0.45f, 0.78f, 0.98f)
                                : (diagUi_.lastUploadOk ? tint(0.32f, 0.90f, 0.64f) : tint(0.96f, 0.44f, 0.44f));
                            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 345.0f * s);
                            ImGui::TextColored(stCol, "%s", diagUi_.lastStatusMessage.c_str());
                            if (!diagUi_.lastErrorMessage.empty()) {
                                ImGui::TextColored(tint(0.95f, 0.52f, 0.48f), "%s", diagUi_.lastErrorMessage.c_str());
                            }
                            ImGui::PopTextWrapPos();
                        }
                        if (!diagUi_.lastBundleId.empty()) {
                            const bool copiedNow = (ImGui::GetTime() < diagCopiedFeedbackUntilS_);
                            if (ImGui::SmallButton(copiedNow ? "已复制编号" : "复制日志编号")) {
                                ImGui::SetClipboardText(diagUi_.lastBundleId.c_str());
                                diagCopiedFeedbackUntilS_ = ImGui::GetTime() + 2.0;
                            }
                            ImGui::SameLine();
                            ImGui::TextDisabled("%s", diagUi_.lastBundleId.c_str());
                        }
                        endP2Popup();
                    }
                }

                // [v1.0.x / ● 更新 v1.0.y] Hot-Update Pill
                {
                    const float ux = sysStartX + mapBtnW + sysGap + diagBtnW + sysGap;
                    const int uAccent = (uAvail || uReady) ? 4 : (uBusy ? 1 : (uState == 9 ? 3 : 0));
                    ImGui::SetCursorScreenPos(ImVec2(ux, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_update_btn", ImVec2(updBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(ux, updBtnW, hov, uAccent);
                    const ImVec2 uSz = calcTierText(FontTier::Micro, s, updLbl);
                    if (uAvail || uReady) {
                        dl->AddCircleFilled(ImVec2(ux + 9.0f * s, ctlCy), 3.0f * s, colEmerald, 10);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(ux + 16.5f * s, ctlCy - uSz.y * 0.5f),
                                     pillFg(hov, uAccent), updLbl);
                    } else {
                        drawTierText(dl, FontTier::Micro, s,
                                     ImVec2(ux + (updBtnW - uSz.x) * 0.5f, ctlCy - uSz.y * 0.5f),
                                     pillFg(hov, uAccent), updLbl);
                    }
                    if (hov) {
                        ImGui::SetTooltip("%s", uAvail ? "发现新版本，点击查看说明并手动热更新"
                                                       : (uReady ? "热更新包已校验就绪，点击重启并应用"
                                                                 : "查看当前软件版本与检查热更新"));
                    }
                    if (clicked) ImGui::OpenPopup("##p2_update_popup");

                    if (beginP2Popup("##p2_update_popup", ux, popupY, disp.x, 385.0f * s, s)) {
                        ImGui::Text("软件版本与热更新");
                        ImGui::SameLine();
                        ImGui::TextDisabled("(%s)", updateUi_.isStandaloneInstall ? "独立安装包" : "源码开发构建");
                        ImGui::Separator();

                        if (!updateUi_.justUpdatedBanner.empty()) {
                            ImGui::TextColored(tint(0.32f, 0.92f, 0.65f), "● %s", updateUi_.justUpdatedBanner.c_str());
                            ImGui::Separator();
                        }

                        ImGui::Text("当前版本: v%s", updateUi_.localVersion.c_str());
                        if (!updateUi_.localReleaseId.empty()) {
                            ImGui::TextDisabled("本地构建: %s", updateUi_.localReleaseId.c_str());
                        }
                        if (!updateUi_.remoteVersion.empty()) {
                            ImGui::Text("最新版本: v%s", updateUi_.remoteVersion.c_str());
                            if (!updateUi_.remotePublishedAtUtc.empty()) {
                                ImGui::SameLine();
                                ImGui::TextDisabled("· %s", updateUi_.remotePublishedAtUtc.c_str());
                            }
                            if (updateUi_.packageBytes > 0) {
                                const double mb = static_cast<double>(updateUi_.packageBytes) / (1024.0 * 1024.0);
                                if (updateUi_.usingFileSync && updateUi_.deltaFileCount > 0) {
                                    if (mb < 1.0) {
                                        ImGui::TextDisabled("更新方式: 按文件增量同步 (%zu 个变更文件, %.0f KB)",
                                                            updateUi_.deltaFileCount,
                                                            static_cast<double>(updateUi_.packageBytes) / 1024.0);
                                    } else {
                                        ImGui::TextDisabled("更新方式: 按文件增量同步 (%zu 个变更文件, %.1f MB)",
                                                            updateUi_.deltaFileCount, mb);
                                    }
                                } else {
                                    ImGui::TextDisabled("更新包类型: %s (%.1f MB)",
                                                        updateUi_.usingHotpatch ? "增量热更新包" : "完整更新包", mb);
                                }
                            }
                            if (!updateUi_.remoteNotes.empty()) {
                                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 350.0f * s);
                                ImGui::TextColored(tint(0.84f, 0.90f, 0.96f), "更新说明: %s", updateUi_.remoteNotes.c_str());
                                ImGui::PopTextWrapPos();
                            }
                        }

                        // Progress bar while downloading/verifying/extracting
                        if (uState == 4) {
                            const float frac = (updateUi_.totalBytes > 0)
                                ? static_cast<float>(std::clamp(static_cast<double>(updateUi_.downloadedBytes) /
                                                                static_cast<double>(updateUi_.totalBytes), 0.0, 1.0))
                                : 0.0f;
                            char progTxt[96];
                            std::snprintf(progTxt, sizeof progTxt, "%.1f / %.1f MB · %.1f MB/s",
                                          static_cast<double>(updateUi_.downloadedBytes) / (1024.0 * 1024.0),
                                          static_cast<double>(updateUi_.totalBytes) / (1024.0 * 1024.0),
                                          updateUi_.speedBytesPerSec / (1024.0 * 1024.0));
                            ImGui::ProgressBar(frac, ImVec2(350.0f * s, 0.0f), progTxt);
                        } else if (uState == 5 || uState == 6 || uState == 8) {
                            ImGui::ProgressBar(-1.0f * static_cast<float>(ImGui::GetTime()), ImVec2(350.0f * s, 0.0f),
                                               updateUi_.statusMessage.c_str());
                        }

                        if (!updateUi_.statusMessage.empty()) {
                            const ImVec4 msgCol = (uState == 9) ? tint(0.96f, 0.44f, 0.44f)
                                : ((uAvail || uReady) ? tint(0.32f, 0.92f, 0.65f) : tint(0.76f, 0.84f, 0.92f));
                            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 350.0f * s);
                            ImGui::TextColored(msgCol, "%s", updateUi_.statusMessage.c_str());
                            if (!updateUi_.errorMessage.empty()) {
                                ImGui::TextColored(tint(0.96f, 0.50f, 0.46f), "%s", updateUi_.errorMessage.c_str());
                            }
                            ImGui::PopTextWrapPos();
                        }

                        ImGui::Separator();

                        // Primary actions
                        ImGui::BeginDisabled(uBusy);
                        if (ImGui::Button("立即检查更新")) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::CheckForUpdates;
                            queueAction(std::move(act));
                        }
                        ImGui::EndDisabled();

                        if (uAvail || (uState == 9 && !updateUi_.remoteVersion.empty())) {
                            ImGui::SameLine();
                            ImGui::BeginDisabled(!updateUi_.isStandaloneInstall || uBusy);
                            ImGui::PushStyleColor(ImGuiCol_Button, tint(0.08f, 0.56f, 0.42f, 1.0f));
                            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.11f, 0.66f, 0.50f, 1.0f));
                            if (ImGui::Button("立即热更新")) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::StartHotUpdateDownload;
                                queueAction(std::move(act));
                            }
                            ImGui::PopStyleColor(2);
                            ImGui::EndDisabled();
                        } else if (uState == 4) {
                            ImGui::SameLine();
                            if (ImGui::Button("取消下载")) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::CancelHotUpdateDownload;
                                queueAction(std::move(act));
                            }
                        } else if (uReady) {
                            ImGui::SameLine();
                            ImGui::PushStyleColor(ImGuiCol_Button, tint(0.10f, 0.62f, 0.44f, 1.0f));
                            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.14f, 0.72f, 0.52f, 1.0f));
                            if (ImGui::Button("立即重启并应用更新")) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::ApplyHotUpdateAndRestart;
                                queueAction(std::move(act));
                            }
                            ImGui::PopStyleColor(2);
                        }

                        if (!updateUi_.isStandaloneInstall && uAvail) {
                            ImGui::TextDisabled("提示：当前为源码构建目录，请运行独立安装包执行一键热更新");
                        }
                        ImGui::TextDisabled("热更新自动保留本地在线地图缓存、录像与个人配置");
                        if (!updateUi_.manifestUrl.empty()) {
                            ImGui::TextDisabled("更新源: %s", updateUi_.manifestUrl.c_str());
                        }
                        endP2Popup();
                    }
                }
            }

            if (!isListView) {
                // Gather ALL MonitorGui control states once for deterministic width layout
                const bool compactBar = (disp.x / s) < 1920.0f;
                const bool paused = controls_->paused.load(std::memory_order_relaxed);
                const float rawSpd = controls_->replaySpeed.load(std::memory_order_relaxed);
                const float curSpeed = std::isfinite(rawSpd) ? std::clamp(rawSpd, 0.05f, 8.0f) : 1.0f;
                const double shownSimT = (liveSimTimeS_ > 0.0 || isReplayNow)
                    ? liveSimTimeS_
                    : controls_->simTime.load(std::memory_order_relaxed);

                const EffectiveViewState effView = resolveEffectiveViewState(*controls_);
                const bool isTac = effView.isTacview;
                std::uint32_t tacFlags = controls_->tacviewFlags.load(std::memory_order_relaxed) & kTacviewAllFlags;
                int ribColor = effView.ribbonColorMode;
                float ribLen = effView.ribbonLengthSeconds;

                const int camMode = std::clamp(controls_->cameraMode.load(std::memory_order_relaxed), 0, 3);
                bool alignNose = controls_->alignCameraWithNose.load(std::memory_order_relaxed);
                bool followWpn = controls_->followLaunchedWeapon.load(std::memory_order_relaxed);

                std::uint32_t ovMask = controls_->tacticalOverlayMask.load(std::memory_order_relaxed) & kOverlayAll;
                std::uint32_t engMask = controls_->engineeringOverlayMask.load(std::memory_order_relaxed) & kEngAll;
                bool clearClouds = controls_->clearCloudsAboveEntities.load(std::memory_order_relaxed);

                int fowMode = std::clamp(controls_->fogOfWarMode.load(std::memory_order_relaxed), 0, kFogOfWarModeCount - 1);

                const double reqSolar = controls_->solarLocalHours.load(std::memory_order_relaxed);
                const double shownSolar = controls_->activeSolarLocalHours.load(std::memory_order_relaxed);
                const double sunEl = controls_->activeSunElevationDeg.load(std::memory_order_relaxed);
                const double normH = std::fmod(std::max(0.0, shownSolar) + 24.0, 24.0);
                const int dispHr = static_cast<int>(normH) % 24;
                const int dispMin = static_cast<int>(std::floor((normH - std::floor(normH)) * 60.0 + 0.5)) % 60;
                const bool realClock = (reqSolar < -0.5 && reqSolar > -1.5);
                const int curWeather = controls_->weatherPreset.load(std::memory_order_relaxed);
                int curSea = std::clamp(controls_->seaState.load(std::memory_order_relaxed), 0, 6);

                const int curResPreset = std::clamp(controls_->renderResolution.load(std::memory_order_relaxed),
                                                    0, kRenderResolutionPresetCount - 1);

                // Format compact labels
                char spdStr[16];
                if (curSpeed < 0.45f) std::snprintf(spdStr, sizeof spdStr, "%.2f×", static_cast<double>(curSpeed));
                else if (curSpeed < 1.95f) std::snprintf(spdStr, sizeof spdStr, "%.1f×", static_cast<double>(curSpeed));
                else std::snprintf(spdStr, sizeof spdStr, "%.0f×", static_cast<double>(curSpeed));

                char tStr[24];
                std::snprintf(tStr, sizeof tStr, "T+%.1fs", std::max(0.0, shownSimT));

                const char* recLbl = liveRecordingDerived_ ? "停" : "录";
                const char* viewLbl = isTac ? "Tacview" : "写实";

                static constexpr const char* kCamShort[4] = {"追踪", "环绕", "总览", "自由"};
                char camLbl[40];
                if (alignNose && (camMode == 0 || camMode == 1)) {
                    std::snprintf(camLbl, sizeof camLbl, compactBar ? "%s·视" : "视角:%s·视", kCamShort[camMode]);
                } else {
                    std::snprintf(camLbl, sizeof camLbl, compactBar ? "%s" : "视角:%s", kCamShort[camMode]);
                }

                const unsigned activeLayerCnt = countBitsU32(ovMask) + countBitsU32(engMask) + (clearClouds ? 1u : 0u) +
                                                (effView.stripClouds ? 1u : 0u) + (effView.stripSmoke ? 1u : 0u) +
                                                (effView.showRibbons ? 1u : 0u);
                char lyrLbl[32];
                if (activeLayerCnt > 0u) std::snprintf(lyrLbl, sizeof lyrLbl, "图层(%u)", activeLayerCnt);
                else std::snprintf(lyrLbl, sizeof lyrLbl, "图层");

                static constexpr const char* kFowShort[3] = {"真值", "迷雾", "分屏"};
                char envLbl[16];
                std::snprintf(envLbl, sizeof envLbl, "%02d:%02d", dispHr, dispMin);

                static constexpr const char* kResShort[3] = {"1K", "2K", "4K"};
                const char* resLbl = kResShort[curResPreset];

                // Deterministic width measurements for every right-bar control group
                const float gGap = std::round((compactBar ? 4.0f : 5.0f) * s);
                const float sepW = std::round((compactBar ? 9.0f : 11.0f) * s);

                // Group 1: Transport & Speed pill
                const float trDotW = std::round(15.0f * s);
                const float trRelW = compactBar ? 0.0f : std::round(22.0f * s);
                const float trPauseW = std::round(24.0f * s);
                const float trStepW = std::round(24.0f * s);
                const float trSpdW = std::round(calcTierText(FontTier::Micro, s, spdStr).x + 18.0f * s);
                const float trRecW = std::round(calcTierText(FontTier::Micro, s, recLbl).x + 19.0f * s);
                const float trTimeW = compactBar ? 0.0f : std::round(calcTierText(FontTier::Micro, s, tStr).x + 10.0f * s);
                const float trPillW = trDotW + trRelW + trPauseW + trStepW + trSpdW + trRecW + trTimeW + std::round(6.0f * s);

                // Group 2: ViewMode + Tacview split pill
                const float vmMainW = std::round(calcTierText(FontTier::Micro, s, viewLbl).x + 26.0f * s);
                const float vmDropW = std::round(16.0f * s);
                const float vmGroupW = vmMainW + vmDropW;

                // Group 3: Camera + optional quick reset
                const float camBtnW = std::round(calcTierText(FontTier::Micro, s, camLbl).x + 34.0f * s);
                const float camResetW = compactBar ? 0.0f : std::round(24.0f * s);
                const float camGroupW = camBtnW + (camResetW > 0.0f ? (2.0f * s + camResetW) : 0.0f);

                // Group 4: 3-D Layers
                const float lyrBtnW = std::round(calcTierText(FontTier::Micro, s, lyrLbl).x + 34.0f * s);

                // Group 5: Fog of War
                const float fowBtnW = std::round(calcTierText(FontTier::Micro, s, kFowShort[fowMode]).x + 34.0f * s);

                // Group 6: Environment
                const float envBtnW = std::round(calcTierText(FontTier::Micro, s, envLbl).x + 34.0f * s);

                // Group 7: Settings + Dock Toggles [代码] [底栏] [航电]
                const float gearBtnW = std::round(calcTierText(FontTier::Micro, s, resLbl).x + 32.0f * s);
                const float codeBtnW = std::round(calcTierText(FontTier::Micro, s, "代码").x + 24.0f * s);
                const float botBtnW  = std::round(calcTierText(FontTier::Micro, s, "底栏").x + 14.0f * s);
                const float mfdBtnW  = std::round(calcTierText(FontTier::Micro, s, "航电").x + 14.0f * s);
                const float dockGrpW = codeBtnW + botBtnW + mfdBtnW + 4.0f * s;

                const float totalRightW =
                    trPillW + sepW +
                    vmGroupW + gGap + camGroupW + gGap + lyrBtnW + gGap + fowBtnW + gGap + envBtnW + sepW +
                    gearBtnW + gGap + dockGrpW + sepW;

                rightZoneStartX = std::max(140.0f * s, sysStartX - totalRightW);
                float cx = rightZoneStartX;

                auto drawBarDivider = [&](float x) {
                    const float sx = std::round(x + sepW * 0.5f) + 0.5f;
                    dl->AddLine(ImVec2(sx, topBarH * 0.25f), ImVec2(sx, topBarH * 0.75f), colDivider, 1.0f);
                };

                // -------------------------------------------------------------
                // GROUP 1: Transport & Speed Capsule Pill
                // -------------------------------------------------------------
                {
                    dl->AddRectFilled(ImVec2(cx, ctlY), ImVec2(cx + trPillW, ctlY + ctlH), colBaseBg, 6.0f * s);
                    dl->AddRect(ImVec2(cx, ctlY), ImVec2(cx + trPillW, ctlY + ctlH), colChipBdr, 6.0f * s, 1.0f, ImDrawFlags_None);
                    float px = cx + 8.0f * s;

                    if (isReplayNow) {
                        drawReplayHalfCircle(dl, px + 3.0f * s, ctlCy, 3.6f * s, colAmber, s);
                    } else {
                        dl->AddCircleFilled(ImVec2(px + 3.0f * s, ctlCy), 3.1f * s, colEmerald, 10);
                    }
                    px += trDotW - 5.0f * s;

                    // Optional Restart Live icon button
                    if (trRelW > 0.0f) {
                        ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                        if (ImGui::InvisibleButton("##p2_reload", ImVec2(trRelW, ctlH))) {
                            if (activeWsProj) {
                                if (editorDirty_) triggerSaveFile(activeWsProj, true);
                                else {
                                    controls_->restartLiveRequested.store(true, std::memory_order_relaxed);
                                    WorkbenchAction act{};
                                    act.kind = WorkbenchAction::Kind::RunLiveScenario;
                                    act.scenarioId = activeWsProj->id;
                                    act.pythonCode = activeWsProj->pythonCode;
                                    act.recordDerivedReplay = liveRecordingDerived_;
                                    queueAction(std::move(act));
                                }
                            }
                        }
                        const bool hov = ImGui::IsItemHovered();
                        if (hov) {
                            dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + trRelW, ctlY + ctlH - 2.0f), colChipHover, 4.0f * s);
                            ImGui::SetTooltip("重载实时推演");
                        }
                        drawResetArcIcon(dl, px + trRelW * 0.5f, ctlCy, 4.6f * s, hov ? colEmerald : colTextSec, s);
                        px += trRelW;
                    }

                    // [▶/⏸] Pause / Resume
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_pause", ImVec2(trPauseW, ctlH))) {
                        controls_->paused.store(!paused, std::memory_order_relaxed);
                    }
                    {
                        const bool hov = ImGui::IsItemHovered();
                        if (paused) {
                            dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + trPauseW, ctlY + ctlH - 2.0f),
                                              hov ? colPillActHov : colPillActBg, 4.0f * s);
                        } else if (hov) {
                            dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + trPauseW, ctlY + ctlH - 2.0f), colChipHover, 4.0f * s);
                        }
                        if (paused) {
                            drawPlayTriangle(dl, px + (trPauseW - 6.0f * s) * 0.5f + 0.5f * s, ctlCy, 6.2f * s, 7.6f * s, colPillActTxt);
                        } else {
                            drawPauseBarsIcon(dl, px + trPauseW * 0.5f, ctlCy, 4.8f * s, hov ? colTextPri : colTextChip);
                        }
                        if (hov) ImGui::SetTooltip(paused ? "继续仿真 [Space]" : "暂停仿真 [Space]");
                    }
                    px += trPauseW;

                    // [⏭] Single Step
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_step", ImVec2(trStepW, ctlH))) {
                        controls_->singleStep.store(true, std::memory_order_relaxed);
                    }
                    {
                        const bool hov = ImGui::IsItemHovered();
                        if (hov) {
                            dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + trStepW, ctlY + ctlH - 2.0f), colChipHover, 4.0f * s);
                            ImGui::SetTooltip("单步前进一帧 [.]");
                        }
                        drawStepForwardIcon(dl, px + trStepW * 0.5f, ctlCy, 4.8f * s, hov ? colTextPri : colTextChip);
                    }
                    px += trStepW;

                    // [1.0× ▾] Speed Selector Popup
                    const float spdAnchorX = px;
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_speed_btn", ImVec2(trSpdW, ctlH))) {
                        ImGui::OpenPopup("##p2_speed_popup");
                    }
                    {
                        const bool hov = ImGui::IsItemHovered();
                        const bool nonOne = std::abs(curSpeed - 1.0f) > 0.04f;
                        if (nonOne) {
                            dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + trSpdW, ctlY + ctlH - 2.0f),
                                              hov ? colAmberPillHv : colAmberPillBg, 4.0f * s);
                        } else if (hov) {
                            dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + trSpdW, ctlY + ctlH - 2.0f), colChipHover, 4.0f * s);
                        }
                        const ImVec2 sSz = calcTierText(FontTier::Micro, s, spdStr);
                        const ImU32 sFg = nonOne ? colAmberText : (hov ? colTextPri : colTextChip);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(px + 5.0f * s, ctlCy - sSz.y * 0.5f), sFg, spdStr);
                        drawChevronDownIcon(dl, px + trSpdW - 6.5f * s, ctlCy, 2.6f * s, sFg, s);
                        if (hov) ImGui::SetTooltip("回放与倍速控制 (0.25× ~ 8.0×)");
                    }
                    if (beginP2Popup("##p2_speed_popup", spdAnchorX, popupY, disp.x, 168.0f * s, s)) {
                        ImGui::TextDisabled("播放倍速");
                        ImGui::Separator();
                        struct SpeedOpt { float val; const char* label; };
                        static constexpr SpeedOpt kSpeeds[6] = {
                            {0.25f, "0.25×  四分之一慢放"},
                            {0.50f, "0.5×   半速分析"},
                            {1.00f, "1.0×   标准实时"},
                            {2.00f, "2.0×   二倍快进"},
                            {4.00f, "4.0×   四倍快进"},
                            {8.00f, "8.0×   八倍快进"},
                        };
                        for (const auto& opt : kSpeeds) {
                            if (ImGui::Selectable(opt.label, std::abs(curSpeed - opt.val) < 0.04f)) {
                                controls_->replaySpeed.store(opt.val, std::memory_order_relaxed);
                            }
                        }
                        endP2Popup();
                    }
                    px += trSpdW;

                    // [● 录] / [● 停] Record Derived Replay
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_rec", ImVec2(trRecW, ctlH))) {
                        controls_->toggleRecordDerivedRequested.store(true, std::memory_order_relaxed);
                        WorkbenchAction act{};
                        act.kind = WorkbenchAction::Kind::ToggleRecordDerived;
                        act.scenarioId = activeWsProj ? activeWsProj->id : activeScenarioId_;
                        act.recordDerivedReplay = !liveRecordingDerived_;
                        queueAction(std::move(act));
                    }
                    {
                        const bool hov = ImGui::IsItemHovered();
                        if (hov) {
                            dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + trRecW, ctlY + ctlH - 2.0f), colChipHover, 4.0f * s);
                            ImGui::SetTooltip(liveRecordingDerived_ ? "停止录制并归档衍生回放" : "开启同步录制衍生回放");
                        }
                        dl->AddCircleFilled(ImVec2(px + 6.5f * s, ctlCy), 3.0f * s,
                                            liveRecordingDerived_ ? colRose : (hov ? colRose : colTextSec), 10);
                        const ImVec2 rSz = calcTierText(FontTier::Micro, s, recLbl);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(px + 13.0f * s, ctlCy - rSz.y * 0.5f),
                                     liveRecordingDerived_ ? colRose : (hov ? colTextPri : colTextChip), recLbl);
                    }
                    px += trRecW;

                    // Compact T+...s badge
                    if (trTimeW > 0.0f) {
                        const ImVec2 tmSz = calcTierText(FontTier::Micro, s, tStr);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(px + 3.0f * s, ctlCy - tmSz.y * 0.5f), colTextMut, tStr);
                    }
                    cx += trPillW;
                }

                drawBarDivider(cx);
                cx += sepW;

                // -------------------------------------------------------------
                // GROUP 2: View Mode + Tacview Options Split Pill
                // -------------------------------------------------------------
                {
                    const float vmAnchorX = cx;
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool mainClicked = ImGui::InvisibleButton("##p2_vstyle", ImVec2(vmMainW, ctlH));
                    const bool mainHov = ImGui::IsItemHovered();
                    drawPillChrome(cx, vmMainW, mainHov, isTac ? 2 : 0, 6.0f, ImDrawFlags_RoundCornersLeft);
                    const ImU32 mFg = pillFg(mainHov, isTac ? 2 : 0);
                    drawTacviewRibbonIcon(dl, cx + 11.0f * s, ctlCy, 4.8f * s, isTac ? colAccentTeal : mFg, s);
                    const ImVec2 vSz = calcTierText(FontTier::Micro, s, viewLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(cx + 20.0f * s, ctlCy - vSz.y * 0.5f), mFg, viewLbl);
                    if (mainHov) {
                        ImGui::SetTooltip(isTac ? "当前：Tacview 战术观测模式（点击或按 [V] 切回写实）"
                                                : "当前：完整写实模式（点击或按 [V] 切换 Tacview）");
                    }
                    if (mainClicked) {
                        controls_->viewMode.store(isTac ? static_cast<int>(ViewMode::Realistic)
                                                        : static_cast<int>(ViewMode::Tacview),
                                                  std::memory_order_relaxed);
                    }

                    const float dropX = cx + vmMainW - 1.0f;
                    ImGui::SetCursorScreenPos(ImVec2(dropX, ctlY));
                    const bool dropClicked = ImGui::InvisibleButton("##p2_vstyle_menu", ImVec2(vmDropW + 1.0f, ctlH));
                    const bool dropHov = ImGui::IsItemHovered();
                    drawPillChrome(dropX, vmDropW + 1.0f, dropHov, isTac ? 2 : 0, 6.0f, ImDrawFlags_RoundCornersRight);
                    drawChevronDownIcon(dl, dropX + (vmDropW + 1.0f) * 0.5f, ctlCy, 2.7f * s, pillFg(dropHov, isTac ? 2 : 0), s);
                    if (dropHov) ImGui::SetTooltip("配置 Tacview 除云除烟、3-D 飞行轨迹与着色模式");
                    if (dropClicked) ImGui::OpenPopup("##p2_tacview_popup");

                    if (beginP2Popup("##p2_tacview_popup", vmAnchorX, popupY, disp.x, 320.0f * s, s)) {
                        ImGui::TextDisabled("观测模式 [V]");
                        if (ImGui::RadioButton("完整写实模式 (Realistic)", !isTac)) {
                            controls_->viewMode.store(static_cast<int>(ViewMode::Realistic), std::memory_order_relaxed);
                        }
                        ImGui::SameLine();
                        if (ImGui::RadioButton("Tacview 战术模式", isTac)) {
                            controls_->viewMode.store(static_cast<int>(ViewMode::Tacview), std::memory_order_relaxed);
                        }
                        ImGui::Separator();
                        ImGui::TextDisabled("除云除烟与战术轨迹选项");
                        auto tacCheck = [&](const char* label, std::uint32_t bit) {
                            bool on = (tacFlags & bit) != 0u;
                            if (ImGui::Checkbox(label, &on)) {
                                if (on) tacFlags |= bit;
                                else tacFlags &= ~bit;
                                controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                            }
                        };
                        if (isTac) {
                            tacCheck("除云：隐藏体积云与云影 (0 ms)", kTacviewStripClouds);
                            tacCheck("除烟：隐藏尾迹、火箭烟与火烟 (0 ms)", kTacviewStripSmoke);
                            tacCheck("3-D 姿态飞行轨迹带", kTacviewFlightRibbons);
                            tacCheck("高度垂线幕帘与地面投影", kTacviewAltCurtain);
                            tacCheck("高对比战术地面参考网格", kTacviewTacticalGrid);
                            tacCheck("BVR 实体自适应缩放与标牌", kTacviewBvrGlyphs);
                        } else {
                            bool mClouds = controls_->manualStripClouds.load(std::memory_order_relaxed);
                            bool mSmoke = controls_->manualStripSmoke.load(std::memory_order_relaxed);
                            bool mRib = controls_->manualFlightRibbons.load(std::memory_order_relaxed);
                            if (ImGui::Checkbox("写实模式下除云 (0 ms)", &mClouds)) {
                                controls_->manualStripClouds.store(mClouds, std::memory_order_relaxed);
                            }
                            if (ImGui::Checkbox("写实模式下除烟 (0 ms)", &mSmoke)) {
                                controls_->manualStripSmoke.store(mSmoke, std::memory_order_relaxed);
                            }
                            if (ImGui::Checkbox("写实模式下叠加 3-D 飞行轨迹带", &mRib)) {
                                controls_->manualFlightRibbons.store(mRib, std::memory_order_relaxed);
                            }
                            tacCheck("叠加高度垂线幕帘", kTacviewAltCurtain);
                        }
                        ImGui::Separator();
                        ImGui::TextDisabled("飞行轨迹着色方案");
                        static constexpr const char* kRibbonColorLabels[kRibbonColorModeCount] = {"红蓝阵营", "马赫数", "高度", "过载 G"};
                        for (int cm = 0; cm < kRibbonColorModeCount; ++cm) {
                            if (cm > 0) ImGui::SameLine(0.0f, 6.0f * s);
                            if (ImGui::RadioButton(kRibbonColorLabels[cm], ribColor == cm)) {
                                ribColor = cm;
                                controls_->ribbonColorMode.store(ribColor, std::memory_order_relaxed);
                            }
                        }
                        ImGui::SetNextItemWidth(240.0f * s);
                        if (ImGui::SliderFloat("轨迹保留时长", &ribLen, 5.0f, 240.0f, "%.0f s")) {
                            controls_->ribbonLengthSeconds.store(ribLen, std::memory_order_relaxed);
                        }
                        endP2Popup();
                    }
                    cx += vmGroupW + gGap;
                }

                // -------------------------------------------------------------
                // GROUP 3: Camera (视角 — FULL RESTORE)
                // -------------------------------------------------------------
                {
                    const float camAnchorX = cx;
                    const bool camAligned = (alignNose && (camMode == 0 || camMode == 1));
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_cam_btn", ImVec2(camBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(cx, camBtnW, hov, camAligned ? 1 : 0);
                    const ImU32 fg = pillFg(hov, camAligned ? 1 : 0);
                    drawCameraGlyphIcon(dl, cx + 11.5f * s, ctlCy, 4.8f * s, fg, s);
                    const ImVec2 cSz = calcTierText(FontTier::Micro, s, camLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(cx + 21.0f * s, ctlCy - cSz.y * 0.5f), fg, camLbl);
                    drawChevronDownIcon(dl, cx + camBtnW - 7.5f * s, ctlCy, 2.7f * s, fg, s);
                    if (hov) ImGui::SetTooltip("切换机位视角、视线对齐与导弹切弹跟随 [C]");
                    if (clicked) ImGui::OpenPopup("##p2_cam_popup");

                    if (beginP2Popup("##p2_cam_popup", camAnchorX, popupY, disp.x, 280.0f * s, s)) {
                        ImGui::TextDisabled("视角模式 [C]");
                        ImGui::Separator();
                        static constexpr const char* kCamLong[4] = {
                            "追踪视角 (Chase)",
                            "环绕视角 (Orbit)",
                            "正北总览 (Overview)",
                            "自由视角 (Free)",
                        };
                        for (int i = 0; i < 4; ++i) {
                            if (ImGui::Selectable(kCamLong[i], i == camMode)) {
                                controls_->cameraMode.store(i, std::memory_order_relaxed);
                            }
                        }
                        ImGui::Separator();
                        ImGui::TextDisabled("跟随与姿态选项");
                        if (ImGui::Checkbox("视角与机头视线一致", &alignNose)) {
                            controls_->alignCameraWithNose.store(alignNose, std::memory_order_relaxed);
                        }
                        if (ImGui::Checkbox("导弹发射自动切弹跟随", &followWpn)) {
                            controls_->followLaunchedWeapon.store(followWpn, std::memory_order_relaxed);
                        }
                        ImGui::Separator();
                        if (ImGui::SmallButton("重置视角 (R)")) {
                            controls_->cameraReset.store(true, std::memory_order_relaxed);
                            ImGui::CloseCurrentPopup();
                        }
                        endP2Popup();
                    }

                    cx += camBtnW;
                    if (camResetW > 0.0f) {
                        cx += 2.0f * s;
                        ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                        const bool rstClicked = ImGui::InvisibleButton("##p2_cam_reset", ImVec2(camResetW, ctlH));
                        const bool rstHov = ImGui::IsItemHovered();
                        drawPillChrome(cx, camResetW, rstHov, 0);
                        drawResetArcIcon(dl, cx + camResetW * 0.5f, ctlCy, 4.7f * s, rstHov ? colTextPri : colTextSec, s);
                        if (rstHov) ImGui::SetTooltip("重置相机视距与角度 [R]");
                        if (rstClicked) controls_->cameraReset.store(true, std::memory_order_relaxed);
                        cx += camResetW;
                    }
                    cx += gGap;
                }

                // -------------------------------------------------------------
                // GROUP 4: 3-D Layers (全量图层 — FULL RESTORE)
                // -------------------------------------------------------------
                {
                    const float lyrAnchorX = cx;
                    const bool anyLayer = (activeLayerCnt > 0u);
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_layers_btn", ImVec2(lyrBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(cx, lyrBtnW, hov, anyLayer ? 1 : 0);
                    const ImU32 fg = pillFg(hov, anyLayer ? 1 : 0);
                    drawLayersStackIcon(dl, cx + 11.5f * s, ctlCy, 4.8f * s, fg, s);
                    const ImVec2 lSz = calcTierText(FontTier::Micro, s, lyrLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(cx + 21.0f * s, ctlCy - lSz.y * 0.5f), fg, lyrLbl);
                    drawChevronDownIcon(dl, cx + lyrBtnW - 7.5f * s, ctlCy, 2.7f * s, fg, s);
                    if (hov) ImGui::SetTooltip("3-D 战术态势、VIS-M15 工程透视与避云图层（全关 0 ms 开销）");
                    if (clicked) ImGui::OpenPopup("##p2_layers_popup");

                    if (beginP2Popup("##p2_layers_popup", lyrAnchorX, popupY, disp.x, 340.0f * s, s)) {
                        ImGui::TextDisabled("3-D 全量态势与工程图层");
                        if (ImGui::SmallButton("全开")) {
                            ovMask = kOverlayAll;
                            controls_->tacticalOverlayMask.store(ovMask, std::memory_order_relaxed);
                        }
                        ImGui::SameLine();
                        if (ImGui::SmallButton("全关 (0 ms)")) {
                            ovMask = 0u;
                            engMask = 0u;
                            controls_->tacticalOverlayMask.store(0u, std::memory_order_relaxed);
                            controls_->engineeringOverlayMask.store(0u, std::memory_order_relaxed);
                        }
                        ImGui::Separator();
                        auto toggleSwatchBit = [&](const char* label, std::uint32_t& targetMask, std::uint32_t bit, ImU32 swatchCol) {
                            bool on = (targetMask & bit) != 0u;
                            const ImVec2 p = ImGui::GetCursorScreenPos();
                            const float dotR = 3.4f * s;
                            const float cy = p.y + ImGui::GetFrameHeight() * 0.5f;
                            ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + dotR, cy), dotR, swatchCol);
                            ImGui::Dummy(ImVec2(dotR * 2.4f, 0.0f));
                            ImGui::SameLine(0.0f, 4.0f * s);
                            if (ImGui::Checkbox(label, &on)) {
                                if (on) targetMask |= bit;
                                else targetMask &= ~bit;
                            }
                        };
                        toggleSwatchBit("雷达扫描 / 波束与烧穿", ovMask, kOverlayRadar, colour(56, 184, 255, 255));
                        toggleSwatchBit("电子干扰锥 (EA)", ovMask, kOverlayJammer, colour(198, 96, 252, 255));
                        toggleSwatchBit("ESM/RWR 测向与误差椭球", ovMask, kOverlayEsm, colour(252, 206, 56, 255));
                        toggleSwatchBit("DLZ/LCOS 武器包线", ovMask, kOverlayWeapons, colour(50, 224, 132, 255));
                        toggleSwatchBit("数据链 / IFF / 导航", ovMask, kOverlayLinks, colour(46, 228, 168, 255));
                        toggleSwatchBit("SAR / 气象条带", ovMask, kOverlaySwaths, colour(56, 208, 236, 255));
                        controls_->tacticalOverlayMask.store(ovMask, std::memory_order_relaxed);

                        ImGui::Separator();
                        ImGui::TextDisabled("VIS-M15 工程透视与杀伤复盘");
                        toggleSwatchBit("3-D RCS 挂载态极瓣", engMask, kEngRcsLoaded, colour(255, 168, 52, 255));
                        toggleSwatchBit("3-D RCS 洁净态对比", engMask, kEngRcsClean, colour(72, 236, 255, 255));
                        toggleSwatchBit("机身 X-Ray 透视", engMask, kEngXRay, colour(62, 232, 146, 255));
                        toggleSwatchBit("末段杀伤复盘", engMask, kEngKillCam, colour(255, 84, 68, 255));
                        controls_->engineeringOverlayMask.store(engMask, std::memory_order_relaxed);

                        ImGui::Separator();
                        ImGui::TextDisabled("云雾与轨迹覆盖");
                        if (ImGui::Checkbox("实体区域上方隐藏云层", &clearClouds)) {
                            controls_->clearCloudsAboveEntities.store(clearClouds, std::memory_order_relaxed);
                        }
                        {
                            bool sc = effView.stripClouds;
                            if (ImGui::Checkbox("除云（隐藏体积云 · 0 ms）##p2_lyr_sc", &sc)) {
                                if (isTac) {
                                    if (sc) tacFlags |= kTacviewStripClouds;
                                    else tacFlags &= ~kTacviewStripClouds;
                                    controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                                } else {
                                    controls_->manualStripClouds.store(sc, std::memory_order_relaxed);
                                }
                            }
                            bool ss = effView.stripSmoke;
                            if (ImGui::Checkbox("除烟（隐藏尾迹/火烟 · 0 ms）##p2_lyr_ss", &ss)) {
                                if (isTac) {
                                    if (ss) tacFlags |= kTacviewStripSmoke;
                                    else tacFlags &= ~kTacviewStripSmoke;
                                    controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                                } else {
                                    controls_->manualStripSmoke.store(ss, std::memory_order_relaxed);
                                }
                            }
                            bool sr = effView.showRibbons;
                            if (ImGui::Checkbox("3-D 姿态飞行轨迹带##p2_lyr_sr", &sr)) {
                                if (isTac) {
                                    if (sr) tacFlags |= kTacviewFlightRibbons;
                                    else tacFlags &= ~kTacviewFlightRibbons;
                                    controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                                } else {
                                    controls_->manualFlightRibbons.store(sr, std::memory_order_relaxed);
                                }
                            }
                        }
                        endP2Popup();
                    }
                    cx += lyrBtnW + gGap;
                }

                // -------------------------------------------------------------
                // GROUP 5: Fog of War (战争迷雾 — FULL RESTORE)
                // -------------------------------------------------------------
                {
                    const float fowAnchorX = cx;
                    const int fowAccent = (fowMode != 0) ? 2 : 0;
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_fow_btn", ImVec2(fowBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(cx, fowBtnW, hov, fowAccent);
                    const ImU32 fg = pillFg(hov, fowAccent);
                    drawEyeFowIcon(dl, cx + 11.5f * s, ctlCy, 4.9f * s, fowMode, fg, s);
                    const ImVec2 fSz = calcTierText(FontTier::Micro, s, kFowShort[fowMode]);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(cx + 21.0f * s, ctlCy - fSz.y * 0.5f), fg, kFowShort[fowMode]);
                    drawChevronDownIcon(dl, cx + fowBtnW - 7.5f * s, ctlCy, 2.7f * s, fg, s);
                    if (hov) ImGui::SetTooltip("切换裁判真值 / 纯智能体战争迷雾 / 左右分屏对比 [F]");
                    if (clicked) ImGui::OpenPopup("##p2_fow_popup");

                    if (beginP2Popup("##p2_fow_popup", fowAnchorX, popupY, disp.x, 290.0f * s, s)) {
                        ImGui::TextDisabled("战争迷雾双视界 [F]");
                        ImGui::Separator();
                        static constexpr const char* kFowItems[3] = {
                            "裁判真值 (Referee Truth)",
                            "纯智能体战争迷雾 (Agent truth=0)",
                            "左右同步分屏对比 [F]",
                        };
                        for (int m = 0; m < kFogOfWarModeCount; ++m) {
                            if (ImGui::Selectable(kFowItems[m], fowMode == m)) {
                                fowMode = m;
                                controls_->fogOfWarMode.store(fowMode, std::memory_order_relaxed);
                            }
                        }
                        endP2Popup();
                    }
                    cx += fowBtnW + gGap;
                }

                // -------------------------------------------------------------
                // GROUP 6: Environment (光照/天气/海况 — FULL RESTORE)
                // -------------------------------------------------------------
                {
                    const float envAnchorX = cx;
                    const bool isSun = (sunEl >= -2.0);
                    const ImU32 solTint = isSun ? colour(246, 198, 96, 255) : colour(146, 192, 248, 255);
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_env_btn", ImVec2(envBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(cx, envBtnW, hov, 0);
                    const ImU32 fg = pillFg(hov, 0);
                    drawSunMoonIcon(dl, cx + 11.5f * s, ctlCy, 4.9f * s, isSun, solTint, s);
                    const ImVec2 eSz = calcTierText(FontTier::Micro, s, envLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(cx + 21.0f * s, ctlCy - eSz.y * 0.5f), fg, envLbl);
                    drawChevronDownIcon(dl, cx + envBtnW - 7.5f * s, ctlCy, 2.7f * s, fg, s);
                    if (hov) {
                        ImGui::SetTooltip("光照 / 天气 / 海况实时调节（太阳高度角 %+.0f° · %s · %d 级海况）",
                                          sunEl, weatherPresetLabelZh(curWeather), curSea);
                    }
                    if (clicked) ImGui::OpenPopup("##p2_env_popup");

                    if (beginP2Popup("##p2_env_popup", envAnchorX, popupY, disp.x, 324.0f * s, s)) {
                        ImGui::TextColored(tint(0.94f, 0.96f, 1.0f), "光照 / 天气 / 海况（实时生效）");
                        ImGui::SameLine(0.0f, 10.0f * s);
                        ImGui::TextColored(sunEl > 5.0 ? tint(1.0f, 0.84f, 0.36f) : tint(0.56f, 0.74f, 0.96f),
                                           "太阳高度角 %+.0f°", sunEl);
                        ImGui::Separator();

                        ImGui::TextDisabled("当地太阳时 (00:00 - 24:00)");
                        float sliderH = static_cast<float>(normH);
                        char fmtBuf[16];
                        std::snprintf(fmtBuf, sizeof fmtBuf, "%02d:%02d", dispHr, dispMin);
                        ImGui::SetNextItemWidth(286.0f * s);
                        if (ImGui::SliderFloat("##p2_solar_slider", &sliderH, 0.0f, 23.98f, fmtBuf)) {
                            controls_->solarLocalHours.store(static_cast<double>(sliderH), std::memory_order_relaxed);
                        }
                        struct SolarPreset { const char* label; double hours; };
                        static constexpr SolarPreset kSolarPresets[5] = {
                            {"破晓 06:00", 6.0},
                            {"午后 14:00", 14.0},
                            {"黄昏 18:15", 18.25},
                            {"夜间 22:30", 22.5},
                            {"系统实时", -1.0},
                        };
                        for (int i = 0; i < 5; ++i) {
                            if (i > 0) ImGui::SameLine(0.0f, 4.0f * s);
                            const bool act = (kSolarPresets[i].hours < 0.0)
                                ? realClock
                                : (reqSolar >= 0.0 && std::abs(reqSolar - kSolarPresets[i].hours) < 0.35);
                            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.08f, 0.48f, 0.76f, 1.0f));
                            if (ImGui::SmallButton(kSolarPresets[i].label)) {
                                controls_->solarLocalHours.store(kSolarPresets[i].hours, std::memory_order_relaxed);
                            }
                            if (act) ImGui::PopStyleColor();
                        }

                        ImGui::Separator();
                        ImGui::TextDisabled("云量与天气预设");
                        struct WeatherOpt { const char* label; int preset; };
                        static constexpr WeatherOpt kWeatherOpts[7] = {
                            {"场景默认", -1},
                            {"晴空", static_cast<int>(WeatherPreset::Clear)},
                            {"少云", static_cast<int>(WeatherPreset::Few)},
                            {"多云", static_cast<int>(WeatherPreset::Scattered)},
                            {"多云阴", static_cast<int>(WeatherPreset::Broken)},
                            {"阴天", static_cast<int>(WeatherPreset::Overcast)},
                            {"阴雨", static_cast<int>(WeatherPreset::Rain)},
                        };
                        for (int i = 0; i < 7; ++i) {
                            if (i > 0 && i != 4) ImGui::SameLine(0.0f, 4.0f * s);
                            const bool act = (curWeather == kWeatherOpts[i].preset);
                            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.08f, 0.48f, 0.76f, 1.0f));
                            char wId[40];
                            std::snprintf(wId, sizeof wId, "%s##p2_wx_%d", kWeatherOpts[i].label, i);
                            if (ImGui::SmallButton(wId)) {
                                controls_->weatherPreset.store(kWeatherOpts[i].preset, std::memory_order_relaxed);
                                controls_->weatherChanged.store(true, std::memory_order_relaxed);
                            }
                            if (act) ImGui::PopStyleColor();
                        }

                        ImGui::Separator();
                        ImGui::TextDisabled("海况风浪等级");
                        ImGui::SetNextItemWidth(286.0f * s);
                        if (ImGui::SliderInt("##p2_sea_state", &curSea, 0, 6, "%d 级海况")) {
                            controls_->seaState.store(curSea, std::memory_order_relaxed);
                            controls_->seaStateChanged.store(true, std::memory_order_relaxed);
                        }
                        endP2Popup();
                    }
                    cx += envBtnW;
                }

                drawBarDivider(cx);
                cx += sepW;

                // -------------------------------------------------------------
                // GROUP 7: Settings [⚙ 4K ▾] + Compact Dock Toggles [代码] [底栏] [航电]
                // -------------------------------------------------------------
                {
                    const float gearAnchorX = cx;
                    const bool nonNativeRes = (curResPreset != static_cast<int>(RenderResolutionPreset::Res4K));
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_settings_btn", ImVec2(gearBtnW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    drawPillChrome(cx, gearBtnW, hov, nonNativeRes ? 1 : 0);
                    const ImU32 fg = pillFg(hov, nonNativeRes ? 1 : 0);
                    drawGearGlyphIcon(dl, cx + 11.0f * s, ctlCy, 4.8f * s, fg, s);
                    const ImVec2 gSz = calcTierText(FontTier::Micro, s, resLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(cx + 20.0f * s, ctlCy - gSz.y * 0.5f), fg, resLbl);
                    drawChevronDownIcon(dl, cx + gearBtnW - 7.0f * s, ctlCy, 2.7f * s, fg, s);
                    if (hov) ImGui::SetTooltip("渲染分辨率 (1K / 2K / 4K)、面板缩放与 MCP 服务");
                    if (clicked) ImGui::OpenPopup("##p2_settings_popup");

                    if (beginP2Popup("##p2_settings_popup", gearAnchorX, popupY, disp.x, 300.0f * s, s)) {
                        ImGui::Text("渲染分辨率（全屏原生 UI）");
                        struct ResOpt { const char* label; int preset; };
                        static constexpr ResOpt kResOpts[3] = {
                            {"1K (1080p)", static_cast<int>(RenderResolutionPreset::Res1K)},
                            {"2K (1440p)", static_cast<int>(RenderResolutionPreset::Res2K)},
                            {"4K (2160p)", static_cast<int>(RenderResolutionPreset::Res4K)},
                        };
                        for (int i = 0; i < 3; ++i) {
                            if (i > 0) ImGui::SameLine(0.0f, 5.0f * s);
                            const bool act = (curResPreset == kResOpts[i].preset);
                            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.08f, 0.48f, 0.76f, 1.0f));
                            if (ImGui::SmallButton(kResOpts[i].label)) {
                                controls_->renderResolution.store(kResOpts[i].preset, std::memory_order_relaxed);
                            }
                            if (act) ImGui::PopStyleColor();
                        }
                        const std::uint32_t actRW = controls_->activeRenderWidth.load(std::memory_order_relaxed);
                        const std::uint32_t actRH = controls_->activeRenderHeight.load(std::memory_order_relaxed);
                        const double curFpsVal = controls_->fps.load(std::memory_order_relaxed) > 0.1
                            ? controls_->fps.load(std::memory_order_relaxed)
                            : liveFps_;
                        if (actRW > 0u && actRH > 0u) {
                            ImGui::TextDisabled("3-D 渲染: %ux%u · %.0f FPS",
                                                static_cast<unsigned>(actRW), static_cast<unsigned>(actRH), curFpsVal);
                        } else {
                            ImGui::TextDisabled("当前帧率: %.0f FPS", curFpsVal);
                        }

                        ImGui::Separator();
                        ImGui::Text("面板缩放与右侧宽度");
                        float pScaleEdit = std::clamp(controls_->panelScale.load(std::memory_order_relaxed), 0.75f, 1.35f);
                        float dockWEdit = std::clamp(controls_->rightDockWidthPx.load(std::memory_order_relaxed), 280.0f, 640.0f);
                        struct SizePreset { const char* label; float sc; float w; };
                        static constexpr SizePreset kSz[3] = {
                            {"紧凑 85%", 0.85f, 320.0f},
                            {"标准 100%", 1.00f, 370.0f},
                            {"宽松 118%", 1.18f, 430.0f},
                        };
                        for (int i = 0; i < 3; ++i) {
                            if (i > 0) ImGui::SameLine(0.0f, 5.0f * s);
                            const bool act = std::abs(pScaleEdit - kSz[i].sc) < 0.03f;
                            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.08f, 0.48f, 0.76f, 1.0f));
                            if (ImGui::SmallButton(kSz[i].label)) {
                                pScaleEdit = kSz[i].sc;
                                dockWEdit = kSz[i].w;
                                controls_->panelScale.store(pScaleEdit, std::memory_order_relaxed);
                                controls_->rightDockWidthPx.store(dockWEdit, std::memory_order_relaxed);
                            }
                            if (act) ImGui::PopStyleColor();
                        }
                        ImGui::SetNextItemWidth(240.0f * s);
                        if (ImGui::SliderFloat("##p2_panel_scale", &pScaleEdit, 0.75f, 1.35f, "%.2fx")) {
                            controls_->panelScale.store(pScaleEdit, std::memory_order_relaxed);
                        }
                        ImGui::SetNextItemWidth(240.0f * s);
                        if (ImGui::SliderFloat("##p2_dock_width", &dockWEdit, 280.0f, 640.0f, "%.0f px")) {
                            controls_->rightDockWidthPx.store(dockWEdit, std::memory_order_relaxed);
                        }

                        ImGui::Separator();
                        const int port = controls_->mcpPort.load(std::memory_order_relaxed);
                        ImGui::TextColored(mcpOnline_ ? tint(0.28f, 0.88f, 0.62f) : tint(0.60f, 0.68f, 0.78f),
                                           mcpOnline_ ? "● MCP 服务在线 :%d" : "○ MCP 服务离线",
                                           port > 0 ? port : 19540);
                        ImGui::SameLine();
                        if (ImGui::SmallButton("复制地址")) {
                            ImGui::SetClipboardText(mcpEndpointUrl_.c_str());
                            mcpCopiedFeedbackUntilS_ = ImGui::GetTime() + 2.0;
                        }
                        endP2Popup();
                    }
                    cx += gearBtnW + gGap;

                    // Compact Dock Toggles: [代码] [底栏] [航电]
                    // [代码] toggle -> opens/closes left multi-file code dock or closes active standalone window
                    const bool codeAnyOpen = codeDockOpen || editorStandaloneOpen_;
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool codeClicked = ImGui::InvisibleButton("##p2_tog_code", ImVec2(codeBtnW, ctlH));
                    const bool codeHov = ImGui::IsItemHovered();
                    drawPillChrome(cx, codeBtnW, codeHov, codeAnyOpen ? 1 : 0, 6.0f, ImDrawFlags_RoundCornersLeft);
                    const ImU32 codeFg = pillFg(codeHov, codeAnyOpen ? 1 : 0);
                    drawCodeBracketsIcon(dl, cx + 10.5f * s, ctlCy, 4.4f * s, codeFg, s);
                    const ImVec2 cdSz = calcTierText(FontTier::Micro, s, "代码");
                    drawTierText(dl, FontTier::Micro, s, ImVec2(cx + 18.5f * s, ctlCy - cdSz.y * 0.5f), codeFg, "代码");
                    if (codeHov) {
                        ImGui::SetTooltip(editorStandaloneOpen_
                                              ? "关闭代码编辑器独立窗口"
                                              : (codeDockOpen ? "收起左侧代码编辑器" : "展开左侧多文件代码编辑器（可弹出独立窗口）"));
                    }
                    if (codeClicked) {
                        if (editorStandaloneOpen_) {
                            editorStandaloneOpen_ = false;
                        } else {
                            controls_->leftActivityTab.store(codeDockOpen ? 0 : 1, std::memory_order_relaxed);
                        }
                    }
                    cx += codeBtnW - 1.0f;

                    // [底栏] toggle
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool botClicked = ImGui::InvisibleButton("##p2_tog_bottom", ImVec2(botBtnW + 1.0f, ctlH));
                    const bool botHov = ImGui::IsItemHovered();
                    drawPillChrome(cx, botBtnW + 1.0f, botHov, bottomOpen ? 1 : 0, 0.0f, ImDrawFlags_None);
                    const ImVec2 btSz = calcTierText(FontTier::Micro, s, "底栏");
                    drawTierText(dl, FontTier::Micro, s,
                                 ImVec2(cx + (botBtnW + 1.0f - btSz.x) * 0.5f, ctlCy - btSz.y * 0.5f),
                                 pillFg(botHov, bottomOpen ? 1 : 0), "底栏");
                    if (botHov) ImGui::SetTooltip(bottomOpen ? "收起底部载具与回放托盘" : "展开底部载具与回放托盘");
                    if (botClicked) {
                        controls_->bottomTrayOpen.store(!bottomOpen, std::memory_order_relaxed);
                    }
                    cx += botBtnW;

                    // [航电] toggle
                    ImGui::SetCursorScreenPos(ImVec2(cx, ctlY));
                    const bool mfdClicked = ImGui::InvisibleButton("##p2_tog_right", ImVec2(mfdBtnW + 1.0f, ctlH));
                    const bool mfdHov = ImGui::IsItemHovered();
                    drawPillChrome(cx, mfdBtnW + 1.0f, mfdHov, rightOpen ? 1 : 0, 6.0f, ImDrawFlags_RoundCornersRight);
                    const ImVec2 mfSz = calcTierText(FontTier::Micro, s, "航电");
                    drawTierText(dl, FontTier::Micro, s,
                                 ImVec2(cx + (mfdBtnW + 1.0f - mfSz.x) * 0.5f, ctlCy - mfSz.y * 0.5f),
                                 pillFg(mfdHov, rightOpen ? 1 : 0), "航电");
                    if (mfdHov) ImGui::SetTooltip(rightOpen ? "收起右侧座舱航电栏" : "展开右侧座舱航电栏");
                    if (mfdClicked) {
                        controls_->rightDockOpen.store(!rightOpen, std::memory_order_relaxed);
                    }
                    cx += mfdBtnW + 2.0f * s;
                }

                drawBarDivider(cx);
            }

            // Left side of top bar: Emblem + Pinned [场景列表] tab + Open Project Tabs + [+]
            const float tabsMaxX = std::max(140.0f * s, rightZoneStartX - 10.0f * s);
            float tx = 12.0f * s;
            const float embR = 9.0f * s;
            drawAerospaceEmblem(dl, tx + embR, topBarH * 0.5f, embR, s);
            tx += embR * 2.0f + 10.0f * s;

            const float tabH = std::round(38.0f * s);
            const float tabY = topBarH - tabH;
            const float tabAccentH = std::max(2.0f, std::round(2.0f * s));
            const ImU32 tabHoverBg = srgbMix(16, 21, 30, 255, 255, 255, 0.06f);

            // Pinned [场景列表] tab (index 0)
            {
                const char* listLbl = "场景列表";
                const ImVec2 lSz = calcTierText(FontTier::Body, s, listLbl);
                const float tw = std::round(lSz.x + 34.0f * s);
                ImGui::SetCursorScreenPos(ImVec2(tx, tabY));
                const bool clicked = ImGui::InvisibleButton("##p2_tab_list", ImVec2(tw, tabH));
                const bool hov = ImGui::IsItemHovered();
                if (isListView) {
                    dl->AddRectFilled(ImVec2(tx, tabY), ImVec2(tx + tw, topBarH), colBaseBg, 6.0f * s, ImDrawFlags_RoundCornersTop);
                    dl->AddRect(ImVec2(tx, tabY), ImVec2(tx + tw, topBarH + 1.0f), colDividerStr, 6.0f * s, 1.0f, ImDrawFlags_RoundCornersTop);
                    dl->AddRectFilled(ImVec2(tx + 6.0f * s, tabY), ImVec2(tx + tw - 6.0f * s, tabY + tabAccentH), colAccentSky, 1.0f * s);
                    dl->AddLine(ImVec2(tx + 1.0f, topBarH - 0.5f), ImVec2(tx + tw - 1.0f, topBarH - 0.5f), colBaseBg, 2.0f);
                } else if (hov) {
                    dl->AddRectFilled(ImVec2(tx, tabY), ImVec2(tx + tw, topBarH - 1.0f), tabHoverBg, 6.0f * s, ImDrawFlags_RoundCornersTop);
                }
                const ImU32 fg = isListView ? colTextPri : (hov ? colTextChip : colTextSec);
                drawHomeGridIcon(dl, tx + 12.5f * s, tabY + tabH * 0.5f, 4.6f * s, isListView ? colAccentSky : fg, s);
                drawTierText(dl, FontTier::Body, s, ImVec2(tx + 23.0f * s, tabY + (tabH - lSz.y) * 0.5f), fg, listLbl);
                if (clicked && !isListView) {
                    controls_->activeWorkspaceTab.store(0, std::memory_order_relaxed);
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::SwitchWorkspaceTab;
                    act.scenarioId.clear();
                    queueAction(std::move(act));
                }
                tx += tw + 4.0f * s;
            }

            // Open Scenario Project Tabs (1..N)
            int closeTabIdx = -1;
            const float maxPerTabTextW = (tabsMaxX - tx < 260.0f * s) ? (96.0f * s) : (148.0f * s);
            for (std::size_t ti = 0; ti < openProjectTabs_.size(); ++ti) {
                const std::string& pid = openProjectTabs_[ti];
                const LiveScenarioItem* proj = findScenarioById(pid);
                const std::string rawTitle = (proj && !proj->title.empty()) ? proj->title : pid;
                const std::string trimmed = truncateUtf8(FontTier::Body, s, rawTitle, maxPerTabTextW);
                const ImVec2 tSz = calcTierText(FontTier::Body, s, trimmed.c_str());
                const float closeW = std::round(17.0f * s);
                const float tw = std::round(tSz.x + 26.0f * s + closeW);
                if (tx + tw + 30.0f * s > tabsMaxX) break;

                const bool isOn = (!isListView && static_cast<int>(ti + 1u) == activeTab);
                ImGui::PushID(static_cast<int>(ti));

                const float cx0 = tx + tw - closeW - 5.0f * s;
                const float cy0 = tabY + (tabH - closeW) * 0.5f;
                ImGui::SetCursorScreenPos(ImVec2(cx0, cy0));
                const bool closeClicked = ImGui::InvisibleButton("##p2_tab_x", ImVec2(closeW, closeW));
                const bool closeHov = ImGui::IsItemHovered();

                ImGui::SetCursorScreenPos(ImVec2(tx, tabY));
                const bool tabClicked = ImGui::InvisibleButton("##p2_tab_btn", ImVec2(tw - closeW - 6.0f * s, tabH));
                const bool tabHov = ImGui::IsItemHovered() || closeHov;

                if (isOn) {
                    dl->AddRectFilled(ImVec2(tx, tabY), ImVec2(tx + tw, topBarH), colBaseBg, 6.0f * s, ImDrawFlags_RoundCornersTop);
                    dl->AddRect(ImVec2(tx, tabY), ImVec2(tx + tw, topBarH + 1.0f), colDividerStr, 6.0f * s, 1.0f, ImDrawFlags_RoundCornersTop);
                    dl->AddRectFilled(ImVec2(tx + 6.0f * s, tabY), ImVec2(tx + tw - 6.0f * s, tabY + tabAccentH), colAccentSky, 1.0f * s);
                    dl->AddLine(ImVec2(tx + 1.0f, topBarH - 0.5f), ImVec2(tx + tw - 1.0f, topBarH - 0.5f), colBaseBg, 2.0f);
                } else if (tabHov) {
                    dl->AddRectFilled(ImVec2(tx, tabY), ImVec2(tx + tw, topBarH - 1.0f), tabHoverBg, 6.0f * s, ImDrawFlags_RoundCornersTop);
                }

                const ImU32 dotCol = (isOn && isReplayNow) ? colAmber : colEmerald;
                dl->AddCircleFilled(ImVec2(tx + 10.5f * s, tabY + tabH * 0.5f), 3.0f * s, dotCol, 10);
                const ImU32 fg = isOn ? colTextPri : (tabHov ? colTextChip : colTextSec);
                drawTierText(dl, FontTier::Body, s, ImVec2(tx + 19.0f * s, tabY + (tabH - tSz.y) * 0.5f), fg, trimmed.c_str());

                if (closeHov) {
                    dl->AddRectFilled(ImVec2(cx0, cy0), ImVec2(cx0 + closeW, cy0 + closeW), colChipHover, 4.0f * s);
                }
                drawCrossIcon(dl, cx0 + closeW * 0.5f, cy0 + closeW * 0.5f, 3.6f * s,
                              closeHov ? colTextPri : colTextMut, s * 0.85f);

                if (closeClicked) {
                    closeTabIdx = static_cast<int>(ti);
                } else if (tabClicked && !isOn) {
                    controls_->activeWorkspaceTab.store(static_cast<int>(ti + 1u), std::memory_order_relaxed);
                    if (proj) {
                        const std::string f = activeFileByScenario_.count(pid) ? activeFileByScenario_[pid] : resolveEntryFileName(*proj);
                        loadProjectFileIntoEditor(proj, f, false);
                    }
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::SwitchWorkspaceTab;
                    act.scenarioId = pid;
                    queueAction(std::move(act));
                }

                ImGui::PopID();
                tx += tw + 4.0f * s;
            }

            if (closeTabIdx >= 0 && static_cast<std::size_t>(closeTabIdx) < openProjectTabs_.size()) {
                openProjectTabs_.erase(openProjectTabs_.begin() + closeTabIdx);
                int nextTab = activeTab;
                if (activeTab == closeTabIdx + 1) {
                    nextTab = openProjectTabs_.empty()
                        ? 0
                        : std::clamp(closeTabIdx + 1, 1, static_cast<int>(openProjectTabs_.size()));
                } else if (activeTab > closeTabIdx + 1) {
                    nextTab = activeTab - 1;
                }
                controls_->activeWorkspaceTab.store(nextTab, std::memory_order_relaxed);
                WorkbenchAction act{};
                act.kind = WorkbenchAction::Kind::SwitchWorkspaceTab;
                act.scenarioId = (nextTab >= 1 && static_cast<std::size_t>(nextTab - 1) < openProjectTabs_.size())
                    ? openProjectTabs_[static_cast<std::size_t>(nextTab - 1)]
                    : std::string{};
                queueAction(std::move(act));
            }

            // [+] New Scenario button
            {
                const float plusSz = std::round(27.0f * s);
                const float plusY = ctlY;
                if (tx + plusSz <= tabsMaxX) {
                    ImGui::SetCursorScreenPos(ImVec2(tx + 2.0f * s, plusY));
                    const bool clicked = ImGui::InvisibleButton("##p2_top_new_proj", ImVec2(plusSz, plusSz));
                    const bool hov = ImGui::IsItemHovered();
                    if (hov) {
                        dl->AddRectFilled(ImVec2(tx + 2.0f * s, plusY), ImVec2(tx + 2.0f * s + plusSz, plusY + plusSz),
                                          colChipHover, 6.0f * s);
                        ImGui::SetTooltip("新建场景");
                    }
                    drawPlusGlyph(dl, tx + 2.0f * s + plusSz * 0.5f, plusY + plusSz * 0.5f, 4.6f * s,
                                  hov ? colTextPri : colTextSec, s);
                    if (clicked) {
                        newProjTitleBuf_[0] = '\0';
                        newProjDescBuf_[0] = '\0';
                        newProjModalOpen_ = true;
                        newProjFocusInput_ = true;
                    }
                }
            }
        }
        ImGui::End();
        ImGui::PopStyleColor(1);
        ImGui::PopStyleVar(4);
    }

    // =========================================================================
    // Reusable IDE Code Editor Workbench (renders identically in docked left split & standalone floating window)
    auto renderCodeEditorBody = [&](const LiveScenarioItem* edProj,
                                    ImDrawList* dl,
                                    float edAreaX,
                                    float edAreaY,
                                    float edAreaW,
                                    float edAreaH,
                                    bool standaloneMode) {
        if (!edProj || !dl || edAreaW <= 40.0f || edAreaH <= 40.0f) return;
        const float edAreaRight = edAreaX + edAreaW;
        const float edAreaBottom = edAreaY + edAreaH;
                const float treeW = editorExplorerCollapsed_ ? 0.0f : std::round(std::min(212.0f * s, edAreaW * 0.34f));
                const float edX = edAreaX + treeW;
                const float edW = std::max(80.0f, edAreaW - treeW);
                const float hdrH = std::round(32.0f * s);
                const float edAreaHLine = calcTierText(FontTier::Body, s, "A").y;
                const float microH = calcTierText(FontTier::Micro, s, "A").y;

                // Backgrounds + crisp studio graphite hairlines
                dl->AddRectFilled(ImVec2(edAreaX, edAreaY), ImVec2(edAreaX + treeW, edAreaBottom), colDockBg);
                dl->AddRectFilled(ImVec2(edX, edAreaY), ImVec2(edAreaRight, edAreaBottom), colEditorBg);
                dl->AddLine(ImVec2(edX, edAreaY), ImVec2(edX, edAreaBottom), colDivider, 1.0f);

                // -- Left Sub-Column: Explorer (collapsible) --
                if (treeW > 1.0f) {
                dl->AddRectFilled(ImVec2(edAreaX, edAreaY), ImVec2(edX, edAreaY + hdrH), colDockBg);
                dl->AddLine(ImVec2(edAreaX, edAreaY + hdrH), ImVec2(edX, edAreaY + hdrH), colDivider, 1.0f);
                {
                    // Explorer header: folder glyph + project id, icon-only [external] [settings] [new file]
                    const float pBtn = std::round(24.0f * s);
                    const float pX = edX - pBtn - 6.0f * s;
                    const float pY = edAreaY + (hdrH - pBtn) * 0.5f;

                    const float cfgBtn = pBtn;
                    const float cfgX = pX - cfgBtn - 2.0f * s;
                    const float cfgY = pY;

                    const float extBtnW = pBtn;
                    const float extBtnH = pBtn;
                    const float extBtnX = cfgX - extBtnW - 2.0f * s;
                    const float extBtnY = pY;

                    const std::string dirHdr = edProj->id;
                    const float dirMaxW = std::max(28.0f * s, extBtnX - (edAreaX + 30.0f * s) - 6.0f * s);
                    drawFolderIcon(dl, edAreaX + 17.0f * s, edAreaY + hdrH * 0.5f, 6.0f * s, colour(122, 162, 214, 255), s);
                    drawTierText(dl, FontTier::Micro, s,
                                 ImVec2(edAreaX + 30.0f * s, edAreaY + (hdrH - microH) * 0.5f),
                                 colour(196, 208, 226, 255),
                                 truncateUtf8(FontTier::Micro, s, dirHdr, dirMaxW).c_str());

                    ImGui::SetCursorScreenPos(ImVec2(extBtnX, extBtnY));
                    const bool extClicked = ImGui::InvisibleButton("##p2_tree_ext", ImVec2(extBtnW, extBtnH));
                    const bool extHov = ImGui::IsItemHovered();
                    if (extHov) dl->AddRectFilled(ImVec2(extBtnX, extBtnY), ImVec2(extBtnX + extBtnW, extBtnY + extBtnH), colChipHover, 5.0f * s);
                    drawExternalArrowIcon(dl, extBtnX + extBtnW * 0.5f, extBtnY + extBtnH * 0.5f, 4.6f * s,
                                          extHov ? colAccentSky : colTextSec, s);
                    if (extHov) {
                        ImGui::SetTooltip("在外部编辑器中打开项目与当前文件第 %d 行", editorCursorLine_);
                    }
                    if (extClicked) {
                        WorkbenchAction act{};
                        act.kind = WorkbenchAction::Kind::OpenProjectExternalDir;
                        act.scenarioId = edProj->id;
                        act.relFilePath = activeOpenFilePath();
                        act.editorLine = std::max(1, editorCursorLine_);
                        queueAction(std::move(act));
                    }

                    ImGui::SetCursorScreenPos(ImVec2(cfgX, cfgY));
                    const bool cfgClicked = ImGui::InvisibleButton("##p2_tree_ext_cfg", ImVec2(cfgBtn, cfgBtn));
                    const bool cfgHov = ImGui::IsItemHovered();
                    if (cfgHov) {
                        dl->AddRectFilled(ImVec2(cfgX, cfgY), ImVec2(cfgX + cfgBtn, cfgY + cfgBtn), colChipHover, 5.0f * s);
                        ImGui::SetTooltip("配置外部代码编辑器");
                    }
                    drawGearGlyphIcon(dl, cfgX + cfgBtn * 0.5f, cfgY + cfgBtn * 0.5f, 4.9f * s,
                                      cfgHov ? colAccentSky : colTextSec, s * 0.95f);
                    if (cfgClicked) {
                        std::snprintf(extEditorPathBuf_, sizeof extEditorPathBuf_, "%s", extEditorPath_.c_str());
                        std::snprintf(extEditorArgsBuf_, sizeof extEditorArgsBuf_, "%s", extEditorArgs_.c_str());
                        extEditorStatusMsg_.clear();
                        extEditorModalOpen_ = true;
                    }

                    ImGui::SetCursorScreenPos(ImVec2(pX, pY));
                    const bool clicked = ImGui::InvisibleButton("##p2_tree_new_file", ImVec2(pBtn, pBtn));
                    const bool hov = ImGui::IsItemHovered();
                    if (hov) {
                        dl->AddRectFilled(ImVec2(pX, pY), ImVec2(pX + pBtn, pY + pBtn), colChipHover, 5.0f * s);
                        ImGui::SetTooltip("新建文件");
                    }
                    drawPlusGlyph(dl, pX + pBtn * 0.5f, pY + pBtn * 0.5f, 4.0f * s, hov ? colTextPri : colTextSec, s);
                    if (clicked) {
                        newFilePathBuf_[0] = '\0';
                        newFileError_.clear();
                        newFileModalOpen_ = true;
                        newFileFocusInput_ = true;
                    }
                }

                const float treeScrollH = std::max(40.0f, edAreaH - hdrH);
                ImGui::SetCursorScreenPos(ImVec2(edAreaX, edAreaY + hdrH));
                ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
                if (ImGui::BeginChild("##p2_file_tree", ImVec2(treeW - 1.0f, treeScrollH), false)) {
                    ImDrawList* tdl = ImGui::GetWindowDrawList();
                    const float tcW = std::max(60.0f, ImGui::GetContentRegionAvail().x - 8.0f * s);
                    const std::string entryName = resolveEntryFileName(*edProj);
                    const std::string curFile = activeOpenFilePath();
                    const auto allFiles = sortedProjectFileList(*edProj);

                    std::vector<std::string> rootFiles;
                    std::map<std::string, std::vector<std::pair<std::string, std::string>>> folderFiles;
                    for (const auto& f : allFiles) {
                        const std::size_t sl = f.find('/');
                        if (sl == std::string::npos) {
                            rootFiles.push_back(f);
                        } else {
                            folderFiles[f.substr(0, sl)].emplace_back(f, f.substr(sl + 1u));
                        }
                    }

                    auto drawFileRow = [&](const std::string& fullPath, const std::string& displayName, float indentX) {
                        const bool isAct = (fullPath == curFile);
                        const bool canDelete = (fullPath != entryName);
                        const float rowH = std::round(26.0f * s);
                        ImGui::PushID(fullPath.c_str());
                        const ImVec2 pos = ImGui::GetCursorScreenPos();
                        const float rx0 = pos.x + 4.0f * s + indentX;
                        const float rw = std::max(36.0f, tcW - indentX);
                        const float delSz = std::round(18.0f * s);

                        bool delClicked = false;
                        bool delHov = false;
                        if (canDelete) {
                            ImGui::SetCursorScreenPos(ImVec2(rx0 + rw - delSz - 2.0f * s, pos.y + (rowH - delSz) * 0.5f));
                            delClicked = ImGui::InvisibleButton("##p2_fdel", ImVec2(delSz, delSz));
                            delHov = ImGui::IsItemHovered();
                        }

                        ImGui::SetCursorScreenPos(ImVec2(rx0, pos.y));
                        const bool rowClicked = ImGui::InvisibleButton("##p2_fbtn", ImVec2(canDelete ? (rw - delSz - 4.0f * s) : rw, rowH));
                        const bool rowHov = ImGui::IsItemHovered() || delHov;

                        if (isAct) {
                            tdl->AddRectFilled(ImVec2(rx0, pos.y), ImVec2(rx0 + rw, pos.y + rowH), colour(22, 36, 56, 255), 6.0f * s);
                            tdl->AddRect(ImVec2(rx0, pos.y), ImVec2(rx0 + rw, pos.y + rowH), colour(34, 72, 112, 255), 6.0f * s, 1.0f,
                                         ImDrawFlags_None);
                        } else if (rowHov) {
                            tdl->AddRectFilled(ImVec2(rx0, pos.y), ImVec2(rx0 + rw, pos.y + rowH), colCardHover, 5.0f * s);
                        }

                        const float badgeW = std::round(18.0f * s);
                        const float badgeX = rx0 + 6.0f * s;
                        drawFileTypeIcon(tdl, badgeX + badgeW * 0.5f, pos.y + rowH * 0.5f, 6.4f * s, fullPath, s);
                        const float nameX = badgeX + badgeW + 8.0f * s;
                        const float nameMaxW = std::max(24.0f, (rx0 + rw - (canDelete ? delSz + 6.0f * s : 6.0f * s)) - nameX);
                        drawTierText(tdl, FontTier::Body, s,
                                     ImVec2(nameX, pos.y + (rowH - edAreaHLine) * 0.5f),
                                     isAct ? colTextPri : (rowHov ? colTextChip : colTextSec),
                                     truncateUtf8(FontTier::Body, s, displayName, nameMaxW).c_str());

                        if (canDelete && rowHov) {
                            drawCrossIcon(tdl, rx0 + rw - delSz * 0.5f - 2.0f * s, pos.y + rowH * 0.5f, 3.4f * s,
                                          delHov ? colRose : colTextMut, s * 0.85f);
                        }

                        if (delClicked) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::DeleteProjectFile;
                            act.scenarioId = edProj->id;
                            act.relFilePath = fullPath;
                            queueAction(std::move(act));
                        } else if (rowClicked) {
                            loadProjectFileIntoEditor(edProj, fullPath, true);
                        }

                        ImGui::SetCursorScreenPos(ImVec2(pos.x, pos.y + rowH + 2.0f * s));
                        ImGui::Dummy(ImVec2(tcW, 0.0f));
                        ImGui::PopID();
                    };

                    ImGui::Dummy(ImVec2(0.0f, 4.0f * s));
                    for (const auto& rf : rootFiles) {
                        drawFileRow(rf, rf, 0.0f);
                    }
                    for (const auto& [dirName, children] : folderFiles) {
                        ImGui::Dummy(ImVec2(0.0f, 4.0f * s));
                        const ImVec2 dp = ImGui::GetCursorScreenPos();
                        drawFolderChevronDown(tdl, dp.x + 11.0f * s, dp.y + edAreaHLine * 0.5f, 3.2f * s, colTextMut);
                        drawFolderIcon(tdl, dp.x + 26.0f * s, dp.y + edAreaHLine * 0.5f, 6.0f * s, colour(122, 162, 214, 255), s);
                        drawTierText(tdl, FontTier::Body, s, ImVec2(dp.x + 38.0f * s, dp.y), colour(176, 190, 210, 255),
                                     truncateUtf8(FontTier::Body, s, dirName, std::max(24.0f, tcW - 40.0f * s)).c_str());
                        ImGui::Dummy(ImVec2(tcW, edAreaHLine + 3.0f * s));
                        for (const auto& [fullP, shortName] : children) {
                            drawFileRow(fullP, shortName, 12.0f * s);
                        }
                    }

                    // Nested runs/ section in tree
                    ImGui::Dummy(ImVec2(0.0f, 8.0f * s));
                    const ImVec2 sepP = ImGui::GetCursorScreenPos();
                    tdl->AddLine(ImVec2(sepP.x + 8.0f * s, sepP.y), ImVec2(sepP.x + tcW, sepP.y), colDivider, 1.0f);
                    ImGui::Dummy(ImVec2(0.0f, 6.0f * s));

                    char runTreeHdr[48];
                    std::snprintf(runTreeHdr, sizeof runTreeHdr, "回放记录  %zu", edProj->derivedRuns.size());
                    const ImVec2 rhp = ImGui::GetCursorScreenPos();
                    drawReplayHalfCircle(tdl, rhp.x + 15.0f * s, rhp.y + microH * 0.5f, 4.4f * s, colour(150, 118, 52, 255), s);
                    drawTierText(tdl, FontTier::Micro, s, ImVec2(rhp.x + 26.0f * s, rhp.y), colTextMut, runTreeHdr);
                    ImGui::Dummy(ImVec2(tcW, microH + 4.0f * s));

                    if (edProj->derivedRuns.empty()) {
                        const ImVec2 ep = ImGui::GetCursorScreenPos();
                        drawTierText(tdl, FontTier::Micro, s, ImVec2(ep.x + 26.0f * s, ep.y), colour(78, 92, 114, 255), "暂无回放");
                        ImGui::Dummy(ImVec2(tcW, microH + 2.0f * s));
                    } else {
                        for (const auto& run : edProj->derivedRuns) {
                            ImGui::PushID(run.runId.c_str());
                            const float rH = std::round(24.0f * s);
                            const ImVec2 rp = ImGui::GetCursorScreenPos();
                            const float rx0 = rp.x + 6.0f * s;
                            const float rw = std::max(36.0f, tcW - 6.0f * s);
                            ImGui::SetCursorScreenPos(ImVec2(rx0, rp.y));
                            const bool clicked = ImGui::InvisibleButton("##p2_trun", ImVec2(rw, rH));
                            const bool hov = ImGui::IsItemHovered();
                            const bool actRun = (isReplayNow && liveActiveRunId_ == run.runId);
                            if (actRun) {
                                tdl->AddRectFilled(ImVec2(rx0, rp.y), ImVec2(rx0 + rw, rp.y + rH), colAmberPillBg, 5.0f * s);
                                tdl->AddRect(ImVec2(rx0, rp.y), ImVec2(rx0 + rw, rp.y + rH), colAmberPillBd, 5.0f * s, 1.0f, ImDrawFlags_None);
                            } else if (hov) {
                                tdl->AddRectFilled(ImVec2(rx0, rp.y), ImVec2(rx0 + rw, rp.y + rH), colCardHover, 5.0f * s);
                            }
                            drawReplayHalfCircle(tdl, rx0 + 9.0f * s, rp.y + rH * 0.5f, 3.5f * s, colAmber, s);
                            drawTierText(tdl, FontTier::Micro, s,
                                         ImVec2(rx0 + 18.0f * s, rp.y + (rH - microH) * 0.5f),
                                         actRun ? colAmberText : (hov ? colTextPri : colTextSec),
                                         truncateUtf8(FontTier::Micro, s, run.runId, std::max(24.0f, rw - 22.0f * s)).c_str());
                            if (clicked) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::ReplayChildRun;
                                act.scenarioId = edProj->id;
                                act.childRunId = run.runId;
                                act.fsrecPath = run.fsrecPath;
                                act.seed = static_cast<std::int64_t>(run.seed);
                                queueAction(std::move(act));
                            }
                            ImGui::PopID();
                            ImGui::Dummy(ImVec2(0.0f, 2.0f * s));
                        }
                    }
                }
                ImGui::EndChild();
                ImGui::PopStyleVar(1);
                } // treeW > 1

                // -- Right Sub-Column: Upgraded Multi-Tab IDE Code Editor --
                dl->AddRectFilled(ImVec2(edX + 1.0f, edAreaY), ImVec2(edAreaRight, edAreaY + hdrH), colSubHdrBg);
                dl->AddLine(ImVec2(edX, edAreaY + hdrH), ImVec2(edAreaRight, edAreaY + hdrH), colDivider, 1.0f);

                const std::string curFile = activeOpenFilePath();
                auto& openFiles = openFileTabsByScenario_[edProj->id];
                if (openFiles.empty()) openFiles.push_back(curFile);
                if (std::find(openFiles.begin(), openFiles.end(), curFile) == openFiles.end()) {
                    openFiles.push_back(curFile);
                }

                // Right of tab bar: [保存] + [保存重载 / 保存运行]
                const bool canLiveReload = (!isListView && activeWsProj && activeWsProj->id == edProj->id);
                const char* saveRunLbl = canLiveReload ? "保存重载" : "保存运行";
                const ImVec2 srSz = calcTierText(FontTier::Micro, s, saveRunLbl);
                const float saveRelW = std::round(std::max(70.0f * s, srSz.x + 18.0f * s));
                const float saveBtnH = std::round(24.0f * s);
                const float saveRelX = edAreaRight - saveRelW - 6.0f * s;
                const float saveBtnY = edAreaY + (hdrH - saveBtnH) * 0.5f;

                const ImVec2 svSz = calcTierText(FontTier::Micro, s, "保存");
                const float svOnlyW = std::round(std::max(48.0f * s, svSz.x + 22.0f * s));
                const float svOnlyX = saveRelX - svOnlyW - 5.0f * s;

                ImGui::SetCursorScreenPos(ImVec2(svOnlyX, saveBtnY));
                const bool saveOnlyClicked = ImGui::InvisibleButton("##p2_save_only", ImVec2(svOnlyW, saveBtnH));
                const bool saveOnlyHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(svOnlyX, saveBtnY), ImVec2(svOnlyX + svOnlyW, saveBtnY + saveBtnH),
                                  editorDirty_ ? (saveOnlyHov ? colour(54, 42, 16, 255) : colour(40, 31, 13, 255))
                                               : (saveOnlyHov ? colChipHover : colChipBg), 5.0f * s);
                dl->AddRect(ImVec2(svOnlyX, saveBtnY), ImVec2(svOnlyX + svOnlyW, saveBtnY + saveBtnH),
                            editorDirty_ ? colAmberPillBd : (saveOnlyHov ? colDividerStr : colChipBdr), 5.0f * s, 1.0f, ImDrawFlags_None);
                drawSaveFloppyIcon(dl, svOnlyX + 10.0f * s, saveBtnY + saveBtnH * 0.5f, 3.8f * s,
                                   editorDirty_ ? colAmber : (saveOnlyHov ? colTextPri : colTextSec), s);
                drawTierText(dl, FontTier::Micro, s,
                             ImVec2(svOnlyX + 17.5f * s, saveBtnY + (saveBtnH - svSz.y) * 0.5f),
                             editorDirty_ ? colAmberText : (saveOnlyHov ? colTextPri : colTextChip), "保存");
                if (saveOnlyHov) ImGui::SetTooltip("保存当前文件 (Ctrl+S)");
                if (saveOnlyClicked) triggerSaveFile(edProj, false);

                ImGui::SetCursorScreenPos(ImVec2(saveRelX, saveBtnY));
                const bool saveRelClicked = ImGui::InvisibleButton("##p2_save_reload", ImVec2(saveRelW, saveBtnH));
                const bool saveRelHov = ImGui::IsItemHovered();
                drawRoundedGradientV(dl, ImVec2(saveRelX, saveBtnY), ImVec2(saveRelX + saveRelW, saveBtnY + saveBtnH),
                                     saveRelHov ? colour(22, 148, 214, 255) : colour(18, 56, 92, 255),
                                     saveRelHov ? colour(6, 114, 174, 255)  : colour(14, 42, 70, 255), 5.0f * s);
                dl->AddRect(ImVec2(saveRelX, saveBtnY), ImVec2(saveRelX + saveRelW, saveBtnY + saveBtnH),
                            saveRelHov ? colAccentSky : colPillActBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                drawTierText(dl, FontTier::Micro, s,
                             ImVec2(saveRelX + (saveRelW - srSz.x) * 0.5f, saveBtnY + (saveBtnH - srSz.y) * 0.5f),
                             saveRelHov ? colCtaText : colPillActTxt, saveRunLbl);
                if (saveRelHov) {
                    ImGui::SetTooltip(canLiveReload ? "保存修改并重启当前场景（保留视角与面板布局）"
                                                    : "保存修改并立即启动该场景实时推演");
                }
                if (saveRelClicked) {
                    if (canLiveReload) {
                        triggerSaveFile(edProj, true);
                    } else {
                        triggerSaveFile(edProj, false);
                        editorStandaloneOpen_ = false;
                        openProjectAction(edProj->id, false, true, {}, true);
                    }
                }

                // Keyboard shortcuts for code editor (Ctrl+S, Ctrl+F, Ctrl+H, Ctrl+G, Ctrl+=/Ctrl+-)
                if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false)) {
                    triggerSaveFile(edProj, false);
                }
                if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false)) {
                    editorFindOpen_ = true;
                    editorFindFocus_ = true;
                }
                if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_H, false)) {
                    editorFindOpen_ = true;
                    editorReplaceOpen_ = true;
                    editorFindFocus_ = true;
                }
                if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_G, false)) {
                    editorGotoOpen_ = !editorGotoOpen_;
                    editorGotoFocus_ = editorGotoOpen_;
                }
                if (io.KeyCtrl && (ImGui::IsKeyPressed(ImGuiKey_Equal, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadAdd, false))) {
                    editorFontScale_ = std::clamp(editorFontScale_ + 0.08f, 0.78f, 1.45f);
                }
                if (io.KeyCtrl && (ImGui::IsKeyPressed(ImGuiKey_Minus, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadSubtract, false))) {
                    editorFontScale_ = std::clamp(editorFontScale_ - 0.08f, 0.78f, 1.45f);
                }

                // Open file tabs (VS Code style top sky accent bar + amber unsaved dot)
                float ftx = edX + 6.0f * s;
                const float ftxLimit = svOnlyX - 8.0f * s;
                std::string closeFileTarget;
                for (std::size_t fi = 0; fi < openFiles.size(); ++fi) {
                    const std::string& fn = openFiles[fi];
                    const bool isCur = (fn == curFile);
                    const bool isDirtyTab = (isCur && editorDirty_) ||
                                            unsavedFileBuffers_.count(unsavedBufferKey(edProj->id, fn)) > 0u;
                    const ImVec2 fSz = calcTierText(FontTier::Micro, s, fn.c_str());
                    const float dotW = isDirtyTab ? std::round(10.0f * s) : 0.0f;
                    const bool showX = (openFiles.size() > 1u);
                    const float xBtnW = showX ? std::round(15.0f * s) : 0.0f;
                    const float tabIconW = std::round(20.0f * s);
                    const float tabW = std::round(fSz.x + 18.0f * s + tabIconW + dotW + xBtnW);
                    if (ftx + tabW > ftxLimit) break;

                    const float fty = edAreaY + std::round(3.0f * s);
                    const float fth = hdrH - std::round(3.0f * s);
                    ImGui::PushID(static_cast<int>(fi));

                    bool xClicked = false;
                    bool xHov = false;
                    if (showX) {
                        ImGui::SetCursorScreenPos(ImVec2(ftx + tabW - xBtnW - 3.0f * s, fty + (fth - xBtnW) * 0.5f));
                        xClicked = ImGui::InvisibleButton("##p2_ftab_x", ImVec2(xBtnW, xBtnW));
                        xHov = ImGui::IsItemHovered();
                    }

                    ImGui::SetCursorScreenPos(ImVec2(ftx, fty));
                    const bool tClicked = ImGui::InvisibleButton("##p2_ftab", ImVec2(tabW - xBtnW - 2.0f * s, fth));
                    const bool tHov = ImGui::IsItemHovered() || xHov;

                    if (isCur) {
                        dl->AddRectFilled(ImVec2(ftx, fty), ImVec2(ftx + tabW, fty + fth), colEditorBg, 5.0f * s, ImDrawFlags_RoundCornersTop);
                        dl->AddRectFilled(ImVec2(ftx + 2.0f * s, fty), ImVec2(ftx + tabW - 2.0f * s, fty + 2.2f * s), colAccentSky, 1.0f * s);
                        dl->AddLine(ImVec2(ftx, fty), ImVec2(ftx, fty + fth), colDivider, 1.0f);
                        dl->AddLine(ImVec2(ftx + tabW, fty), ImVec2(ftx + tabW, fty + fth), colDivider, 1.0f);
                    } else if (tHov) {
                        dl->AddRectFilled(ImVec2(ftx, fty), ImVec2(ftx + tabW, fty + fth), colChipBg, 5.0f * s, ImDrawFlags_RoundCornersTop);
                    }
                    float labelX = ftx + 9.0f * s;
                    {
                        drawFileTypeIcon(dl, labelX + 7.0f * s, fty + fth * 0.5f, 6.0f * s, fn, s);
                        labelX += tabIconW;
                    }
                    if (isDirtyTab) {
                        dl->AddCircleFilled(ImVec2(labelX + 3.0f * s, fty + fth * 0.5f), 2.8f * s, colAmber, 10);
                        labelX += dotW;
                    }
                    drawTierText(dl, FontTier::Micro, s, ImVec2(labelX, fty + (fth - fSz.y) * 0.5f),
                                 isCur ? colTextPri : (tHov ? colTextChip : colTextMut), fn.c_str());
                    if (showX) {
                        drawCrossIcon(dl, ftx + tabW - xBtnW * 0.5f - 3.0f * s, fty + fth * 0.5f, 3.2f * s,
                                      xHov ? colTextPri : colTextMut, s * 0.8f);
                    }

                    if (xClicked) {
                        closeFileTarget = fn;
                    } else if (tClicked && !isCur) {
                        loadProjectFileIntoEditor(edProj, fn, true);
                    }

                    ImGui::PopID();
                    ftx += tabW + 3.0f * s;
                }
                if (!closeFileTarget.empty() && openFiles.size() > 1u) {
                    openFiles.erase(std::remove(openFiles.begin(), openFiles.end(), closeFileTarget), openFiles.end());
                    if (curFile == closeFileTarget && !openFiles.empty()) {
                        loadProjectFileIntoEditor(edProj, openFiles.back(), false);
                    }
                }

                // Breadcrumb bar: [explorer] project > folder > file ............ [find] [go to] | [-] 100% [+] | [external] [settings]
                const float toolH = std::round(30.0f * s);
                const float toolY = edAreaY + hdrH + 1.0f;
                dl->AddRectFilled(ImVec2(edX + 1.0f, toolY), ImVec2(edAreaRight, toolY + toolH), colEditorBg);
                dl->AddLine(ImVec2(edX + 1.0f, toolY + toolH), ImVec2(edAreaRight, toolY + toolH), colour(22, 29, 41, 255), 1.0f);
                {
                    const float ib = std::round(24.0f * s);
                    const float ibY = toolY + (toolH - ib) * 0.5f;
                    const float midY = toolY + toolH * 0.5f;
                    const float ilw = std::max(1.15f, 1.3f * s);
                    auto iconBtn = [&](const char* id, float x, bool active, const char* tip) -> std::pair<bool, bool> {
                        ImGui::SetCursorScreenPos(ImVec2(x, ibY));
                        const bool btnClk = ImGui::InvisibleButton(id, ImVec2(ib, ib));
                        const bool btnHov = ImGui::IsItemHovered();
                        if (active) {
                            dl->AddRectFilled(ImVec2(x, ibY), ImVec2(x + ib, ibY + ib), colour(20, 40, 64, 255), 5.0f * s);
                        } else if (btnHov) {
                            dl->AddRectFilled(ImVec2(x, ibY), ImVec2(x + ib, ibY + ib), colChipHover, 5.0f * s);
                        }
                        if (btnHov && tip) ImGui::SetTooltip("%s", tip);
                        return {btnClk, btnHov};
                    };
                    auto iconTone = [&](bool hovered, bool active) {
                        return active ? colAccentSky : (hovered ? colTextPri : colour(130, 146, 170, 255));
                    };
                    auto drawSep = [&](float x) {
                        dl->AddLine(ImVec2(x, midY - 8.0f * s), ImVec2(x, midY + 8.0f * s), colour(34, 44, 62, 255), 1.0f);
                    };

                    // Explorer toggle (sidebar glyph)
                    const float tx = edX + 6.0f * s;
                    {
                        const auto [eClk, eHov] = iconBtn("##p2_ed_explorer", tx, !editorExplorerCollapsed_,
                                                          editorExplorerCollapsed_ ? "显示资源管理器" : "隐藏资源管理器");
                        const ImU32 c = iconTone(eHov, !editorExplorerCollapsed_);
                        const float cx = tx + ib * 0.5f;
                        const float r = 6.4f * s;
                        dl->AddRect(ImVec2(cx - r, midY - r * 0.78f), ImVec2(cx + r, midY + r * 0.78f), c, 1.6f * s, ilw,
                                    ImDrawFlags_None);
                        dl->AddRectFilled(ImVec2(cx - r, midY - r * 0.78f), ImVec2(cx - r * 0.22f, midY + r * 0.78f), c, 1.6f * s,
                                          ImDrawFlags_RoundCornersLeft);
                        if (eClk) editorExplorerCollapsed_ = !editorExplorerCollapsed_;
                    }

                    // Right-aligned icon actions: [find] [goto] | [zm-] 100% [zm+] | [ext] [cfg] [detach/dock]
                    float rx = edAreaRight - 6.0f * s;
                    rx -= ib;
                    {
                        const auto [popClk, popHov] = iconBtn(
                            "##p2_ed_popout", rx, standaloneMode,
                            standaloneMode ? "停靠回左侧分屏编辑" : "弹出到可自由拖拽/缩放/最大化的独立编辑窗口");
                        const ImU32 pc = iconTone(popHov, standaloneMode);
                        if (standaloneMode) {
                            drawDockBackIcon(dl, rx + ib * 0.5f, midY, 5.2f * s, pc, s);
                        } else {
                            drawDetachWindowIcon(dl, rx + ib * 0.5f, midY, 5.2f * s, pc, s);
                        }
                        if (popClk) {
                            if (standaloneMode) {
                                editorStandaloneOpen_ = false;
                                if (isListView || !activeWsProj || activeWsProj->id != edProj->id) {
                                    openProjectAction(edProj->id, true, false, curFile);
                                } else {
                                    controls_->leftActivityTab.store(1, std::memory_order_relaxed);
                                }
                            } else {
                                editorStandaloneScenarioId_ = edProj->id;
                                editorStandaloneOpen_ = true;
                                editorStandaloneBringToFront_ = true;
                                controls_->leftActivityTab.store(0, std::memory_order_relaxed);
                            }
                        }
                    }
                    rx -= ib + 2.0f * s;
                    {
                        const auto [gClk, gHov] = iconBtn("##p2_ed_cfg_btn", rx, false, "配置外部代码编辑器（路径与参数模板）");
                        drawGearGlyphIcon(dl, rx + ib * 0.5f, midY, 4.8f * s, iconTone(gHov, false), s * 0.95f);
                        if (gClk) {
                            std::snprintf(extEditorPathBuf_, sizeof extEditorPathBuf_, "%s", extEditorPath_.c_str());
                            std::snprintf(extEditorArgsBuf_, sizeof extEditorArgsBuf_, "%s", extEditorArgs_.c_str());
                            extEditorStatusMsg_.clear();
                            extEditorModalOpen_ = true;
                        }
                    }
                    rx -= ib + 2.0f * s;
                    {
                        const auto [xClk, xHov] = iconBtn("##p2_ed_ext_open", rx, false, nullptr);
                        drawExternalArrowIcon(dl, rx + ib * 0.5f, midY, 4.6f * s, iconTone(xHov, false), s);
                        if (xHov) ImGui::SetTooltip("在外部编辑器中打开 %s 第 %d 行", curFile.c_str(), editorCursorLine_);
                        if (xClk) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::OpenExternalEditor;
                            act.scenarioId = edProj->id;
                            act.relFilePath = curFile;
                            act.editorLine = std::max(1, editorCursorLine_);
                            queueAction(std::move(act));
                        }
                    }
                    rx -= 9.0f * s;
                    drawSep(rx + 4.0f * s);
                    rx -= ib;
                    {
                        const auto [zClk, zHov] = iconBtn("##p2_ed_zm_in", rx, false, "放大代码字号 (Ctrl+=)");
                        const ImU32 c = iconTone(zHov, false);
                        const float r = 6.2f * s;
                        drawSearchIcon(dl, rx + ib * 0.5f, midY, r, c, s);
                        drawPlusGlyph(dl, rx + ib * 0.5f - r * 0.16f, midY - r * 0.16f, 2.1f * s, c, s * 0.8f);
                        if (zClk) editorFontScale_ = std::clamp(editorFontScale_ + 0.08f, 0.78f, 1.45f);
                    }
                    {
                        char pctLbl[16];
                        std::snprintf(pctLbl, sizeof pctLbl, "%d%%", static_cast<int>(std::lround(editorFontScale_ * 100.0f)));
                        const ImVec2 pSz = calcTierText(FontTier::Micro, s, pctLbl);
                        rx -= pSz.x + 10.0f * s;
                        ImGui::SetCursorScreenPos(ImVec2(rx, ibY));
                        const bool pctClk = ImGui::InvisibleButton("##p2_ed_zm_reset", ImVec2(pSz.x + 10.0f * s, ib));
                        const bool pctHov = ImGui::IsItemHovered();
                        if (pctHov) ImGui::SetTooltip("恢复默认字号 (100%%)");
                        if (pctClk) editorFontScale_ = 1.0f;
                        drawTierText(dl, FontTier::Micro, s, ImVec2(rx + 5.0f * s, midY - pSz.y * 0.5f),
                                     pctHov ? colTextPri : colour(112, 128, 152, 255), pctLbl);
                    }
                    rx -= ib;
                    {
                        const auto [oClk, oHov] = iconBtn("##p2_ed_zm_out", rx, false, "缩小代码字号 (Ctrl+-)");
                        const ImU32 c = iconTone(oHov, false);
                        const float r = 6.2f * s;
                        drawSearchIcon(dl, rx + ib * 0.5f, midY, r, c, s);
                        const float lx = rx + ib * 0.5f - r * 0.16f;
                        const float ly = midY - r * 0.16f;
                        dl->AddLine(ImVec2(lx - 2.1f * s, ly), ImVec2(lx + 2.1f * s, ly), c, std::max(1.1f, 1.1f * s));
                        if (oClk) editorFontScale_ = std::clamp(editorFontScale_ - 0.08f, 0.78f, 1.45f);
                    }
                    rx -= 9.0f * s;
                    drawSep(rx + 4.0f * s);
                    rx -= ib;
                    {
                        const auto [jClk, jHov] = iconBtn("##p2_ed_goto_btn", rx, editorGotoOpen_, "跳转到行 (Ctrl+G)");
                        const ImU32 c = iconTone(jHov, editorGotoOpen_);
                        const float gx = rx + ib * 0.5f;
                        dl->AddLine(ImVec2(gx - 6.5f * s, midY - 5.0f * s), ImVec2(gx + 1.5f * s, midY - 5.0f * s), c, ilw);
                        dl->AddLine(ImVec2(gx - 6.5f * s, midY + 5.0f * s), ImVec2(gx + 1.5f * s, midY + 5.0f * s), c, ilw);
                        dl->AddLine(ImVec2(gx - 6.5f * s, midY), ImVec2(gx + 3.0f * s, midY), c, ilw);
                        dl->AddTriangleFilled(ImVec2(gx + 7.0f * s, midY), ImVec2(gx + 2.6f * s, midY - 3.4f * s),
                                              ImVec2(gx + 2.6f * s, midY + 3.4f * s), c);
                        if (jClk) {
                            editorGotoOpen_ = !editorGotoOpen_;
                            if (editorGotoOpen_) editorGotoFocus_ = true;
                        }
                    }
                    rx -= ib + 2.0f * s;
                    {
                        const auto [fClk, fHov] = iconBtn("##p2_ed_find_btn", rx, editorFindOpen_, "查找与替换 (Ctrl+F / Ctrl+H)");
                        drawSearchIcon(dl, rx + ib * 0.5f, midY, 6.0f * s, iconTone(fHov, editorFindOpen_), s);
                        if (fClk) {
                            editorFindOpen_ = !editorFindOpen_;
                            if (editorFindOpen_) editorFindFocus_ = true;
                        }
                    }

                    // Breadcrumb: project > folders > file
                    {
                        std::vector<std::string> crumbs;
                        crumbs.push_back(edProj->id);
                        std::size_t segStart = 0;
                        for (;;) {
                            const std::size_t sl = curFile.find('/', segStart);
                            if (sl == std::string::npos) {
                                crumbs.push_back(curFile.substr(segStart));
                                break;
                            }
                            crumbs.push_back(curFile.substr(segStart, sl - segStart));
                            segStart = sl + 1u;
                        }
                        float bx = tx + ib + 10.0f * s;
                        const float bMax = rx - 14.0f * s;
                        const ImU32 chevCol = colour(74, 88, 110, 255);
                        for (std::size_t ci = 0; ci < crumbs.size(); ++ci) {
                            const bool last = (ci + 1u == crumbs.size());
                            if (bMax - bx < 36.0f * s) break;
                            if (last) {
                                drawFileTypeIcon(dl, bx + 7.0f * s, midY, 6.0f * s, curFile, s);
                                bx += 19.0f * s;
                            }
                            const std::string seg = truncateUtf8(FontTier::Micro, s, crumbs[ci], std::max(24.0f, bMax - bx));
                            drawTierText(dl, FontTier::Micro, s, ImVec2(bx, midY - microH * 0.5f),
                                         last ? colour(214, 224, 238, 255) : colour(112, 128, 152, 255), seg.c_str());
                            bx += calcTierText(FontTier::Micro, s, seg.c_str()).x;
                            if (!last) {
                                const float chx = bx + 9.0f * s;
                                dl->AddLine(ImVec2(chx - 2.0f * s, midY - 4.0f * s), ImVec2(chx + 2.0f * s, midY), chevCol, ilw);
                                dl->AddLine(ImVec2(chx + 2.0f * s, midY), ImVec2(chx - 2.0f * s, midY + 4.0f * s), chevCol, ilw);
                                bx += 18.0f * s;
                            }
                        }
                    }
                }

                // Precompute line starts AND active find matches BEFORE drawing inline bars & editor
                std::vector<std::size_t> lineStarts;
                lineStarts.reserve(128u);
                lineStarts.push_back(0u);
                for (std::size_t bi = 0; bi < editorBuffer_.size(); ++bi) {
                    if (editorBuffer_[bi] == '\n') lineStarts.push_back(bi + 1u);
                }

                std::vector<std::pair<std::size_t, std::size_t>> findMatches;
                const std::string findNeedleRaw = editorFindBuf_;
                if (editorFindOpen_ && !findNeedleRaw.empty()) {
                    const std::string hayCmp = editorFindCaseSensitive_ ? editorBuffer_ : toLowerAscii(editorBuffer_);
                    const std::string ndlCmp = editorFindCaseSensitive_ ? findNeedleRaw : toLowerAscii(findNeedleRaw);
                    std::size_t pos = 0;
                    while ((pos = hayCmp.find(ndlCmp, pos)) != std::string::npos && findMatches.size() < 2000u) {
                        findMatches.emplace_back(pos, pos + ndlCmp.size());
                        pos += std::max<std::size_t>(1u, ndlCmp.size());
                    }
                    if (!findMatches.empty()) {
                        editorActiveMatchIdx_ = ((editorActiveMatchIdx_ % static_cast<int>(findMatches.size())) +
                                                 static_cast<int>(findMatches.size())) % static_cast<int>(findMatches.size());
                    } else {
                        editorActiveMatchIdx_ = 0;
                    }
                }

                int requestScrollToLine = -1;
                auto jumpToByteOffset = [&](std::size_t bytePos, std::size_t selEndByte) {
                    editorPendingJumpByte_ = static_cast<int>(bytePos);
                    editorPendingJumpSelEnd_ = static_cast<int>(selEndByte);
                    // Compute 0-based line index
                    auto it = std::upper_bound(lineStarts.begin(), lineStarts.end(), bytePos);
                    const int lnIdx = (it == lineStarts.begin()) ? 0 : static_cast<int>(std::distance(lineStarts.begin(), it) - 1);
                    requestScrollToLine = lnIdx;
                };

                // Optional Inline Find & Replace Bar + Optional Go-to-Line Bar
                float extraTopY = toolY + toolH + 1.0f;
                if (editorFindOpen_) {
                    const float rowH = std::round(30.0f * s);
                    const float barH = editorReplaceOpen_ ? (rowH * 2.0f + 4.0f * s) : rowH;
                    dl->AddRectFilled(ImVec2(edX + 1.0f, extraTopY), ImVec2(edAreaRight, extraTopY + barH), colEditorBg);
                    {
                        const ImVec2 cardLo(edX + 5.0f * s, extraTopY + 1.0f * s);
                        const ImVec2 cardHi(edAreaRight - 5.0f * s, extraTopY + barH - 1.0f * s);
                        drawSoftShadow(dl, cardLo, cardHi, 7.0f * s, s, 110);
                        dl->AddRectFilled(cardLo, cardHi, colour(19, 26, 39, 255), 7.0f * s);
                        dl->AddRect(cardLo, cardHi, colour(42, 56, 80, 255), 7.0f * s, 1.0f, ImDrawFlags_None);
                    }

                    const float iy = extraTopY + 3.0f * s;
                    const float ih = rowH - 6.0f * s;
                    float fx = edX + 8.0f * s;

                    // Toggle replace arrow (crisp vector triangle - avoids unmapped Unicode glyphs)
                    const float togW = std::round(20.0f * s);
                    ImGui::SetCursorScreenPos(ImVec2(fx, iy));
                    if (ImGui::InvisibleButton("##p2_find_repltog", ImVec2(togW, ih))) {
                        editorReplaceOpen_ = !editorReplaceOpen_;
                    }
                    const bool togHov = ImGui::IsItemHovered();
                    const ImU32 togCol = togHov ? colTextPri : colTextSec;
                    const float tCx = fx + togW * 0.5f;
                    const float tCy = iy + ih * 0.5f;
                    if (editorReplaceOpen_) {
                        const float tr = 3.6f * s;
                        dl->AddTriangleFilled(ImVec2(tCx - tr, tCy - tr * 0.55f),
                                              ImVec2(tCx + tr, tCy - tr * 0.55f),
                                              ImVec2(tCx,      tCy + tr * 0.75f), togCol);
                    } else {
                        drawPlayTriangle(dl, tCx - 2.6f * s, tCy, 5.8f * s, 7.2f * s, togCol);
                    }
                    fx += togW + 3.0f * s;

                    const float rightCtrlsW = std::round(166.0f * s);
                    const float inpW = std::max(70.0f * s, (edAreaRight - 8.0f * s - rightCtrlsW) - fx);
                    ImGui::SetCursorScreenPos(ImVec2(fx, iy));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.5f * s);
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7.0f * s, std::max(2.0f, (ih - microH) * 0.5f)));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
                    ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
                    ImGui::PushStyleColor(ImGuiCol_Border, tint(44.0f / 255.0f, 64.0f / 255.0f, 94.0f / 255.0f, 1.0f));
                    if (editorFindFocus_) {
                        ImGui::SetKeyboardFocusHere();
                        editorFindFocus_ = false;
                    }
                    ImGui::SetNextItemWidth(inpW);
                    const bool enterFind = ImGui::InputTextWithHint("##p2_find_in", "查找文本...",
                                                                    editorFindBuf_, sizeof(editorFindBuf_),
                                                                    ImGuiInputTextFlags_EnterReturnsTrue);
                    ImGui::PopStyleColor(2);
                    ImGui::PopStyleVar(3);
                    fx += inpW + 5.0f * s;

                    if (enterFind && !findMatches.empty()) {
                        editorActiveMatchIdx_ = io.KeyShift
                            ? ((editorActiveMatchIdx_ - 1 + static_cast<int>(findMatches.size())) % static_cast<int>(findMatches.size()))
                            : ((editorActiveMatchIdx_ + 1) % static_cast<int>(findMatches.size()));
                        const auto& m = findMatches[static_cast<std::size_t>(editorActiveMatchIdx_)];
                        jumpToByteOffset(m.first, m.second);
                    }

                    // Match counter
                    char mCntBuf[28];
                    if (findNeedleRaw.empty()) std::snprintf(mCntBuf, sizeof mCntBuf, "0/0");
                    else if (findMatches.empty()) std::snprintf(mCntBuf, sizeof mCntBuf, "无匹配");
                    else std::snprintf(mCntBuf, sizeof mCntBuf, "%d/%zu", editorActiveMatchIdx_ + 1, findMatches.size());
                    const float cntW = std::round(50.0f * s);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(fx + 2.0f * s, iy + (ih - microH) * 0.5f),
                                 findMatches.empty() && !findNeedleRaw.empty() ? colRose : colTextSec, mCntBuf);
                    fx += cntW + 2.0f * s;

                    // [Aa] case sensitivity
                    const float smallW = std::round(24.0f * s);
                    auto drawFindBtn = [&](const char* id, float bx, float bw, const char* lbl, bool on, const char* tip) -> bool {
                        ImGui::SetCursorScreenPos(ImVec2(bx, iy));
                        const bool c = ImGui::InvisibleButton(id, ImVec2(bw, ih));
                        const bool h = ImGui::IsItemHovered();
                        dl->AddRectFilled(ImVec2(bx, iy), ImVec2(bx + bw, iy + ih),
                                          on ? colPillActBg : (h ? colChipHover : colChipBg), 4.0f * s);
                        dl->AddRect(ImVec2(bx, iy), ImVec2(bx + bw, iy + ih),
                                    on ? colPillActBdr : colChipBdr, 4.0f * s, 1.0f, ImDrawFlags_None);
                        const ImVec2 ls = calcTierText(FontTier::Micro, s, lbl);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(bx + (bw - ls.x) * 0.5f, iy + (ih - ls.y) * 0.5f),
                                     on ? colPillActTxt : (h ? colTextPri : colTextChip), lbl);
                        if (h && tip) ImGui::SetTooltip("%s", tip);
                        return c;
                    };
                    if (drawFindBtn("##p2_find_aa", fx, smallW, "Aa", editorFindCaseSensitive_, "区分大小写")) {
                        editorFindCaseSensitive_ = !editorFindCaseSensitive_;
                    }
                    fx += smallW + 3.0f * s;
                    const ImU32 findIconCol = colour(170, 184, 206, 255);
                    const float findLw = std::max(1.2f, 1.3f * s);
                    if (drawFindBtn("##p2_find_prev", fx, smallW, "", false, "上一个匹配 (Shift+Enter)") && !findMatches.empty()) {
                        editorActiveMatchIdx_ = (editorActiveMatchIdx_ - 1 + static_cast<int>(findMatches.size())) % static_cast<int>(findMatches.size());
                        const auto& m = findMatches[static_cast<std::size_t>(editorActiveMatchIdx_)];
                        jumpToByteOffset(m.first, m.second);
                    }
                    {
                        const float ccx = fx + smallW * 0.5f;
                        const float ccy = iy + ih * 0.5f;
                        dl->AddLine(ImVec2(ccx - 4.0f * s, ccy + 2.0f * s), ImVec2(ccx, ccy - 2.5f * s), findIconCol, findLw);
                        dl->AddLine(ImVec2(ccx, ccy - 2.5f * s), ImVec2(ccx + 4.0f * s, ccy + 2.0f * s), findIconCol, findLw);
                    }
                    fx += smallW + 3.0f * s;
                    if (drawFindBtn("##p2_find_next", fx, smallW, "", false, "下一个匹配 (Enter)") && !findMatches.empty()) {
                        editorActiveMatchIdx_ = (editorActiveMatchIdx_ + 1) % static_cast<int>(findMatches.size());
                        const auto& m = findMatches[static_cast<std::size_t>(editorActiveMatchIdx_)];
                        jumpToByteOffset(m.first, m.second);
                    }
                    {
                        const float ccx = fx + smallW * 0.5f;
                        const float ccy = iy + ih * 0.5f;
                        dl->AddLine(ImVec2(ccx - 4.0f * s, ccy - 2.0f * s), ImVec2(ccx, ccy + 2.5f * s), findIconCol, findLw);
                        dl->AddLine(ImVec2(ccx, ccy + 2.5f * s), ImVec2(ccx + 4.0f * s, ccy - 2.0f * s), findIconCol, findLw);
                    }
                    fx += smallW + 3.0f * s;
                    if (drawFindBtn("##p2_find_cls", fx, smallW, "", false, "关闭查找 (Esc)") ||
                        ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
                        editorFindOpen_ = false;
                        editorReplaceOpen_ = false;
                    }
                    drawCrossIcon(dl, fx + smallW * 0.5f, iy + ih * 0.5f, 3.6f * s, findIconCol, s);

                    // Second row: Replace input + [替换] + [全部]
                    if (editorReplaceOpen_) {
                        const float ry = extraTopY + rowH + 2.0f * s;
                        const float rx0 = edX + 8.0f * s + togW + 3.0f * s;
                        ImGui::SetCursorScreenPos(ImVec2(rx0, ry));
                        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.5f * s);
                        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7.0f * s, std::max(2.0f, (ih - microH) * 0.5f)));
                        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
                        ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
                        ImGui::PushStyleColor(ImGuiCol_Border, tint(44.0f / 255.0f, 64.0f / 255.0f, 94.0f / 255.0f, 1.0f));
                        ImGui::SetNextItemWidth(inpW);
                        ImGui::InputTextWithHint("##p2_repl_in", "替换为...", editorReplaceBuf_, sizeof(editorReplaceBuf_));
                        ImGui::PopStyleColor(2);
                        ImGui::PopStyleVar(3);

                        float rbx = rx0 + inpW + 5.0f * s;
                        const float r1W = std::round(48.0f * s);
                        const float r2W = std::round(48.0f * s);
                        ImGui::SetCursorScreenPos(ImVec2(rbx, ry));
                        const bool replOne = ImGui::InvisibleButton("##p2_repl_one", ImVec2(r1W, ih));
                        const bool r1h = ImGui::IsItemHovered();
                        dl->AddRectFilled(ImVec2(rbx, ry), ImVec2(rbx + r1W, ry + ih), r1h ? colChipHover : colChipBg, 4.0f * s);
                        dl->AddRect(ImVec2(rbx, ry), ImVec2(rbx + r1W, ry + ih), colChipBdr, 4.0f * s, 1.0f, ImDrawFlags_None);
                        const ImVec2 r1s = calcTierText(FontTier::Micro, s, "替换");
                        drawTierText(dl, FontTier::Micro, s, ImVec2(rbx + (r1W - r1s.x) * 0.5f, ry + (ih - r1s.y) * 0.5f), colTextChip, "替换");
                        if (replOne && !findMatches.empty()) {
                            const auto& m = findMatches[static_cast<std::size_t>(editorActiveMatchIdx_)];
                            const std::string rep = editorReplaceBuf_;
                            editorBuffer_.replace(m.first, m.second - m.first, rep);
                            editorDirty_ = (editorBuffer_ != loadedEditorCode_);
                            jumpToByteOffset(m.first, m.first + rep.size());
                        }
                        rbx += r1W + 4.0f * s;
                        ImGui::SetCursorScreenPos(ImVec2(rbx, ry));
                        const bool replAll = ImGui::InvisibleButton("##p2_repl_all", ImVec2(r2W, ih));
                        const bool r2h = ImGui::IsItemHovered();
                        dl->AddRectFilled(ImVec2(rbx, ry), ImVec2(rbx + r2W, ry + ih), r2h ? colPillActHov : colPillActBg, 4.0f * s);
                        dl->AddRect(ImVec2(rbx, ry), ImVec2(rbx + r2W, ry + ih), colPillActBdr, 4.0f * s, 1.0f, ImDrawFlags_None);
                        const ImVec2 r2s = calcTierText(FontTier::Micro, s, "全部");
                        drawTierText(dl, FontTier::Micro, s, ImVec2(rbx + (r2W - r2s.x) * 0.5f, ry + (ih - r2s.y) * 0.5f), colPillActTxt, "全部");
                        if (replAll && !findMatches.empty()) {
                            const std::string rep = editorReplaceBuf_;
                            for (int mi = static_cast<int>(findMatches.size()) - 1; mi >= 0; --mi) {
                                const auto& m = findMatches[static_cast<std::size_t>(mi)];
                                editorBuffer_.replace(m.first, m.second - m.first, rep);
                            }
                            editorDirty_ = (editorBuffer_ != loadedEditorCode_);
                        }
                    }
                    extraTopY += barH + 1.0f;
                }
                if (editorGotoOpen_) {
                    const float gH = std::round(30.0f * s);
                    dl->AddRectFilled(ImVec2(edX + 1.0f, extraTopY), ImVec2(edAreaRight, extraTopY + gH), colEditorBg);
                    {
                        const ImVec2 cardLo(edX + 5.0f * s, extraTopY + 1.0f * s);
                        const ImVec2 cardHi(edX + std::min(edW - 10.0f * s, 260.0f * s), extraTopY + gH - 1.0f * s);
                        drawSoftShadow(dl, cardLo, cardHi, 7.0f * s, s, 110);
                        dl->AddRectFilled(cardLo, cardHi, colour(19, 26, 39, 255), 7.0f * s);
                        dl->AddRect(cardLo, cardHi, colour(42, 56, 80, 255), 7.0f * s, 1.0f, ImDrawFlags_None);
                    }
                    const float iy = extraTopY + 3.0f * s;
                    const float ih = gH - 6.0f * s;
                    drawTierText(dl, FontTier::Micro, s, ImVec2(edX + 10.0f * s, iy + (ih - microH) * 0.5f), colTextSec, "跳转行号:");
                    const float gx = edX + 74.0f * s;
                    ImGui::SetCursorScreenPos(ImVec2(gx, iy));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.5f * s);
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7.0f * s, std::max(2.0f, (ih - microH) * 0.5f)));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
                    ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
                    ImGui::PushStyleColor(ImGuiCol_Border, tint(44.0f / 255.0f, 64.0f / 255.0f, 94.0f / 255.0f, 1.0f));
                    if (editorGotoFocus_) {
                        ImGui::SetKeyboardFocusHere();
                        editorGotoFocus_ = false;
                    }
                    ImGui::SetNextItemWidth(std::round(96.0f * s));
                    const bool enterGoto = ImGui::InputTextWithHint("##p2_goto_in", "1..N",
                                                                    editorGotoBuf_, sizeof(editorGotoBuf_),
                                                                    ImGuiInputTextFlags_CharsDecimal | ImGuiInputTextFlags_EnterReturnsTrue);
                    ImGui::PopStyleColor(2);
                    ImGui::PopStyleVar(3);
                    if (enterGoto && editorGotoBuf_[0] != '\0') {
                        const int targetLn = std::clamp(std::atoi(editorGotoBuf_), 1, std::max(1, static_cast<int>(lineStarts.size())));
                        const std::size_t bOff = lineStarts[static_cast<std::size_t>(targetLn - 1)];
                        jumpToByteOffset(bOff, bOff);
                        editorGotoOpen_ = false;
                    }
                    extraTopY += gH + 1.0f;
                }

                // Code Editor Body: seamless gutter, slim scrollbar, syntax overlay, word-occurrence and bracket-match
                // highlights, find matches, caret, and a clickable token-colour minimap.
                const float statusH = std::round(26.0f * s);
                const float conH = (consoleExpanded_ && !consoleOutput_.empty()) ? std::round(96.0f * s) : 0.0f;
                const float codeTopY = extraTopY;
                const float codeH = std::max(80.0f * s, edAreaBottom - codeTopY - statusH - conH);
                int gutterDigits = 1;
                for (int v = std::max(1, static_cast<int>(lineStarts.size())); v >= 10; v /= 10) ++gutterDigits;
                gutterDigits = std::max(3, gutterDigits);
                const float digitW = calcTierText(FontTier::Code, s, "0").x * editorFontScale_;
                const float gutterW = std::round(static_cast<float>(gutterDigits) * digitW + 30.0f * s);
                const float miniW = (edW > 560.0f * s) ? std::round(84.0f * s) : 0.0f;
                const float inputW = std::max(60.0f, edW - gutterW - 1.0f - miniW);
                const ImU32 colCurLineBg = colour(18, 24, 36, 255);

                const ImVec2 edLo(edX + 1.0f, codeTopY);
                const ImVec2 edHi(edAreaRight, codeTopY + codeH);
                dl->AddRectFilled(edLo, edHi, colEditorBg);

                const bool pushedCode = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.code);
                if (pushedCode) ImGui::PushFont(gProductFonts.code);

                const float codePadX = std::round(12.0f * s);
                const float codePadY = std::round(8.0f * s);
                float edScrollY = 0.0f;
                float edScrollMaxY = 0.0f;
                float effectiveCodeLineH = ImGui::GetTextLineHeight() * editorFontScale_;
                const CodeSyntaxLang synLang = detectCodeSyntaxLang(curFile);

                ImGui::SetCursorScreenPos(ImVec2(edLo.x + gutterW + 1.0f, edLo.y));
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                if (ImGui::BeginChild("##p2_code_host", ImVec2(inputW, codeH), false,
                                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
                    ImGui::SetWindowFontScale(editorFontScale_);
                    effectiveCodeLineH = ImGui::GetTextLineHeight();
                    ImDrawList* hostDl = ImGui::GetWindowDrawList();
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(codePadX, codePadY));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
                    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, std::round(9.0f * s));
                    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarRounding, 4.0f * s);
                    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                    ImGui::PushStyleColor(ImGuiCol_TextSelectedBg, tint(38.0f / 255.0f, 79.0f / 255.0f, 120.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrab, tint(40.0f / 255.0f, 52.0f / 255.0f, 72.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrabHovered, tint(60.0f / 255.0f, 76.0f / 255.0f, 102.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrabActive, tint(84.0f / 255.0f, 104.0f / 255.0f, 136.0f / 255.0f, 1.0f));

                    if (editorBuffer_.capacity() < 512u) editorBuffer_.reserve(512u);
                    CodeEditorCallbackCtx cbCtx{
                        &editorBuffer_, &editorCursorLine_, &editorCursorCol_, &editorCursorBytePos_,
                        &editorPendingJumpByte_, &editorPendingJumpSelEnd_, true};
                    const ImGuiInputTextFlags edFlags = ImGuiInputTextFlags_AllowTabInput |
                                                        ImGuiInputTextFlags_CallbackResize |
                                                        ImGuiInputTextFlags_CallbackCharFilter |
                                                        ImGuiInputTextFlags_CallbackAlways;
                    if (ImGui::InputTextMultiline("##p2_code_multiline",
                                                  editorBuffer_.data(),
                                                  editorBuffer_.capacity() + 1u,
                                                  ImVec2(inputW, codeH),
                                                  edFlags,
                                                  &codeEditorInputCallback,
                                                  &cbCtx)) {
                        editorDirty_ = (editorBuffer_ != loadedEditorCode_);
                        externalSyncFlag_ = false;
                        lineStarts.clear();
                        lineStarts.push_back(0u);
                        for (std::size_t bi = 0; bi < editorBuffer_.size(); ++bi) {
                            if (editorBuffer_[bi] == '\n') lineStarts.push_back(bi + 1u);
                        }
                    }

                    const ImGuiID inputId = ImGui::GetItemID();
                    const bool codeFocused = ImGui::IsItemActive();
                    ImGuiInputTextState* inputState = ImGui::GetInputTextState(inputId);
                    ImGuiWindow* hostWin = ImGui::GetCurrentWindow();
                    ImGuiWindow* innerChild = (hostWin && !hostWin->DC.ChildWindows.empty())
                                                  ? hostWin->DC.ChildWindows.back()
                                                  : nullptr;
                    if (innerChild && requestScrollToLine >= 0) {
                        const float targetY = std::max(0.0f, static_cast<float>(requestScrollToLine) * effectiveCodeLineH - codeH * 0.35f);
                        innerChild->Scroll.y = targetY;
                    } else if (innerChild && editorPendingScrollY_ >= 0.0f) {
                        innerChild->Scroll.y = std::clamp(editorPendingScrollY_, 0.0f, std::max(0.0f, innerChild->ScrollMax.y));
                        editorPendingScrollY_ = -1.0f;
                    }
                    float edScrollX = 0.0f;
                    if (innerChild) {
                        edScrollY = innerChild->Scroll.y;
                        edScrollX = innerChild->Scroll.x;
                        edScrollMaxY = innerChild->ScrollMax.y;
                    }
                    if (inputState && inputState->Scroll.x > edScrollX) {
                        edScrollX = inputState->Scroll.x;
                    }

                    const ImVec2 codeViewLo(edLo.x + gutterW + 1.0f, edLo.y);
                    const float clipR = (innerChild && innerChild->InnerClipRect.Max.x > codeViewLo.x + 1.0f)
                                            ? innerChild->InnerClipRect.Max.x
                                            : edHi.x - miniW;
                    const float clipB = (innerChild && innerChild->InnerClipRect.Max.y > codeViewLo.y + 1.0f)
                                            ? innerChild->InnerClipRect.Max.y
                                            : edHi.y;
                    const ImVec2 codeViewHi(clipR, clipB);

                    // Active-line band drawn strictly BEHIND selection & text
                    const int curLineIdx = std::clamp(editorCursorLine_ - 1, 0, std::max(0, static_cast<int>(lineStarts.size()) - 1));
                    const float curLineY = edLo.y + codePadY + static_cast<float>(curLineIdx) * effectiveCodeLineH - edScrollY;
                    if (curLineY + effectiveCodeLineH >= codeViewLo.y && curLineY <= codeViewHi.y) {
                        hostDl->PushClipRect(codeViewLo, codeViewHi, true);
                        hostDl->AddRectFilled(ImVec2(codeViewLo.x, curLineY),
                                              ImVec2(codeViewHi.x, curLineY + effectiveCodeLineH), colCurLineBg);
                        hostDl->PopClipRect();
                    }

                    ImDrawList* synDl = (innerChild && innerChild->DrawList && innerChild->WasActive)
                                            ? innerChild->DrawList
                                            : hostDl;
                    ImFont* cFont = ImGui::GetFont();
                    const float cPx = ImGui::GetFontSize();
                    const float fourSpaceW = cFont->CalcTextSizeA(cPx, FLT_MAX, 0.0f, "    ").x;
                    const int numLinesNow = static_cast<int>(lineStarts.size());
                    const int firstVis = std::max(0, static_cast<int>(std::floor((edScrollY - codePadY) / std::max(1.0f, effectiveCodeLineH))));
                    const int lastVis = std::min(numLinesNow - 1,
                                                 static_cast<int>(std::ceil((edScrollY + codeH) / std::max(1.0f, effectiveCodeLineH))) + 1);
                    char inTriple = (synLang == CodeSyntaxLang::Python && firstVis > 0 && firstVis < numLinesNow)
                                        ? scanPythonTripleQuoteStateUpTo(editorBuffer_, lineStarts[static_cast<std::size_t>(firstVis)])
                                        : 0;

                    // Word under caret (all whole-word occurrences get a quiet highlight) and matching bracket pair
                    const std::size_t caretB = std::min<std::size_t>(static_cast<std::size_t>(std::max(0, editorCursorBytePos_)),
                                                                     editorBuffer_.size());
                    const bool hasSel = inputState && inputState->HasSelection();
                    std::string caretWord;
                    if (codeFocused && !hasSel && synLang != CodeSyntaxLang::Plain) {
                        std::size_t w0 = caretB;
                        std::size_t w1 = caretB;
                        while (w0 > 0u && isPyIdentChar(static_cast<unsigned char>(editorBuffer_[w0 - 1u]))) --w0;
                        while (w1 < editorBuffer_.size() && isPyIdentChar(static_cast<unsigned char>(editorBuffer_[w1]))) ++w1;
                        if (w1 > w0 + 1u && isPyIdentStart(static_cast<unsigned char>(editorBuffer_[w0])) &&
                            !isPythonKeywordToken(editorBuffer_.data() + w0, w1 - w0)) {
                            caretWord = editorBuffer_.substr(w0, w1 - w0);
                        }
                    }
                    std::size_t bracketA = std::string::npos;
                    std::size_t bracketB = std::string::npos;
                    if (codeFocused && !hasSel) {
                        auto isOpenBr = [](char c) { return c == '(' || c == '[' || c == '{'; };
                        auto isCloseBr = [](char c) { return c == ')' || c == ']' || c == '}'; };
                        auto partnerOf = [](char c) -> char {
                            switch (c) {
                            case '(': return ')';
                            case '[': return ']';
                            case '{': return '}';
                            case ')': return '(';
                            case ']': return '[';
                            default: return '{';
                            }
                        };
                        std::size_t at = std::string::npos;
                        if (caretB < editorBuffer_.size() && (isOpenBr(editorBuffer_[caretB]) || isCloseBr(editorBuffer_[caretB]))) {
                            at = caretB;
                        } else if (caretB > 0u && (isOpenBr(editorBuffer_[caretB - 1u]) || isCloseBr(editorBuffer_[caretB - 1u]))) {
                            at = caretB - 1u;
                        }
                        if (at != std::string::npos) {
                            const char bc = editorBuffer_[at];
                            const char bm = partnerOf(bc);
                            int depth = 0;
                            if (isOpenBr(bc)) {
                                for (std::size_t i = at; i < editorBuffer_.size() && i - at < 60000u; ++i) {
                                    if (editorBuffer_[i] == bc) ++depth;
                                    else if (editorBuffer_[i] == bm && --depth == 0) { bracketA = at; bracketB = i; break; }
                                }
                            } else {
                                for (std::size_t i = at + 1u; i-- > 0u;) {
                                    if (at - i > 60000u) break;
                                    if (editorBuffer_[i] == bc) ++depth;
                                    else if (editorBuffer_[i] == bm && --depth == 0) { bracketA = i; bracketB = at; break; }
                                }
                            }
                        }
                    }
                    const ImU32 colOccFill = srgbMix(11, 14, 20, 56, 189, 248, 0.13f);
                    const ImU32 colOccBdr = srgbMix(11, 14, 20, 56, 189, 248, 0.34f);
                    const ImU32 colBrFill = srgbMix(11, 14, 20, 148, 163, 184, 0.20f);
                    const ImU32 colBrBdr = colour(118, 136, 164, 255);

                    std::vector<CodeTokenSpan> spans;
                    spans.reserve(32u);
                    const char* bufPtr = editorBuffer_.data();

                    synDl->PushClipRect(codeViewLo, codeViewHi, false);
                    for (int ln = firstVis; ln <= lastVis; ++ln) {
                        const std::size_t lStart = lineStarts[static_cast<std::size_t>(ln)];
                        std::size_t lEnd = (ln + 1 < numLinesNow)
                                               ? (lineStarts[static_cast<std::size_t>(ln + 1)] - 1u)
                                               : editorBuffer_.size();
                        if (lEnd > lStart && editorBuffer_[lEnd - 1u] == '\r') --lEnd;
                        if (lEnd <= lStart) continue;

                        const float ly = edLo.y + codePadY + static_cast<float>(ln) * effectiveCodeLineH - edScrollY;
                        const float lineOriginX = codeViewLo.x + codePadX - edScrollX;
                        auto xAt = [&](std::size_t bpos) {
                            return lineOriginX + ((bpos > lStart) ? cFont->CalcTextSizeA(cPx, FLT_MAX, 0.0f, bufPtr + lStart, bufPtr + bpos).x : 0.0f);
                        };

                        // Quiet 4-space indent guides
                        if (fourSpaceW > 4.0f) {
                            int leadSpaces = 0;
                            while (lStart + static_cast<std::size_t>(leadSpaces) < lEnd &&
                                   editorBuffer_[lStart + static_cast<std::size_t>(leadSpaces)] == ' ') {
                                ++leadSpaces;
                            }
                            const int guideLevels = leadSpaces / 4;
                            for (int gl = 1; gl <= guideLevels && gl <= 12; ++gl) {
                                const float gx = std::round(lineOriginX + static_cast<float>(gl) * fourSpaceW);
                                if (gx >= codeViewLo.x && gx <= codeViewHi.x) {
                                    synDl->AddLine(ImVec2(gx, ly), ImVec2(gx, ly + effectiveCodeLineH), colour(30, 39, 54, 255), 1.0f);
                                }
                            }
                        }

                        // Whole-word occurrences of the identifier under the caret
                        if (!caretWord.empty() && (lEnd - lStart) <= 2048u) {
                            std::size_t sp0 = lStart;
                            while (sp0 < lEnd) {
                                const std::size_t hit = editorBuffer_.find(caretWord, sp0);
                                if (hit == std::string::npos || hit + caretWord.size() > lEnd) break;
                                const bool leftOk = (hit == lStart) || !isPyIdentChar(static_cast<unsigned char>(editorBuffer_[hit - 1u]));
                                const std::size_t he = hit + caretWord.size();
                                const bool rightOk = (he >= lEnd) || !isPyIdentChar(static_cast<unsigned char>(editorBuffer_[he]));
                                if (leftOk && rightOk) {
                                    const float ox0 = xAt(hit);
                                    const float ox1 = xAt(he);
                                    synDl->AddRectFilled(ImVec2(ox0 - 1.0f, ly + 1.0f), ImVec2(ox1 + 1.0f, ly + effectiveCodeLineH - 1.0f), colOccFill, 3.0f * s);
                                    synDl->AddRect(ImVec2(ox0 - 1.0f, ly + 1.0f), ImVec2(ox1 + 1.0f, ly + effectiveCodeLineH - 1.0f), colOccBdr, 3.0f * s, 1.0f,
                                                   ImDrawFlags_None);
                                }
                                sp0 = he;
                            }
                        }

                        // Matching bracket pair boxes
                        for (const std::size_t bp : {bracketA, bracketB}) {
                            if (bp == std::string::npos || bp < lStart || bp >= lEnd) continue;
                            const float bx0 = xAt(bp);
                            const float bx1 = xAt(bp + 1u);
                            synDl->AddRectFilled(ImVec2(bx0, ly + 1.0f), ImVec2(bx1, ly + effectiveCodeLineH - 1.0f), colBrFill, 2.0f * s);
                            synDl->AddRect(ImVec2(bx0, ly + 1.0f), ImVec2(bx1, ly + effectiveCodeLineH - 1.0f), colBrBdr, 2.0f * s, 1.0f, ImDrawFlags_None);
                        }

                        // Find matches intersecting this visible line
                        if (!findMatches.empty()) {
                            for (std::size_t mi = 0; mi < findMatches.size(); ++mi) {
                                const auto& m = findMatches[mi];
                                if (m.second <= lStart) continue;
                                if (m.first >= lEnd) break;
                                const std::size_t m0 = std::max(m.first, lStart);
                                const std::size_t m1 = std::min(m.second, lEnd);
                                const float mx0 = xAt(m0);
                                const float mx1 = xAt(m1);
                                const bool isActMatch = (static_cast<int>(mi) == editorActiveMatchIdx_);
                                synDl->AddRectFilled(ImVec2(mx0, ly + 1.0f), ImVec2(mx1, ly + effectiveCodeLineH - 1.0f),
                                                     isActMatch ? colour(217, 119, 6, 145) : colour(251, 191, 36, 58), 2.5f);
                                if (isActMatch) {
                                    synDl->AddRect(ImVec2(mx0, ly + 1.0f), ImVec2(mx1, ly + effectiveCodeLineH - 1.0f),
                                                   colour(251, 191, 36, 235), 2.5f, 1.0f, ImDrawFlags_None);
                                }
                            }
                        }

                        tokenizeCodeLine(editorBuffer_, lStart, lEnd, synLang, inTriple, spans);
                        const bool usePrefixMeasure = ((lEnd - lStart) <= 512u);
                        float runningX = lineOriginX;

                        for (const auto& sp : spans) {
                            float spanX = runningX;
                            if (usePrefixMeasure) spanX = xAt(sp.start);
                            if (spanX > codeViewHi.x + 16.0f) break;
                            if (usePrefixMeasure) {
                                synDl->AddText(cFont, cPx, ImVec2(spanX, ly), sp.col, bufPtr + sp.start, bufPtr + sp.end);
                            } else {
                                const float adv = cFont->CalcTextSizeA(cPx, FLT_MAX, 0.0f,
                                                                       bufPtr + sp.start, bufPtr + sp.end).x;
                                if (spanX + adv >= codeViewLo.x - 16.0f) {
                                    synDl->AddText(cFont, cPx, ImVec2(spanX, ly), sp.col, bufPtr + sp.start, bufPtr + sp.end);
                                }
                                runningX += adv;
                            }
                        }
                    }

                    // Crisp blinking caret at the exact UTF-8 byte offset when focused
                    if (codeFocused && !lineStarts.empty()) {
                        const bool blinkOn = (!inputState) || (inputState->CursorAnim <= 0.0f) ||
                                             (std::fmod(inputState->CursorAnim, 1.20f) < 0.65f);
                        if (blinkOn) {
                            const int cLn = std::clamp(editorCursorLine_ - 1, 0, numLinesNow - 1);
                            const std::size_t lStart = lineStarts[static_cast<std::size_t>(cLn)];
                            std::size_t lEnd = (cLn + 1 < numLinesNow)
                                                   ? (lineStarts[static_cast<std::size_t>(cLn + 1)] - 1u)
                                                   : editorBuffer_.size();
                            if (lEnd > lStart && editorBuffer_[lEnd - 1u] == '\r') --lEnd;
                            const std::size_t caretByte = std::clamp(caretB, lStart, lEnd);
                            const float caretOffX = (caretByte > lStart)
                                                        ? cFont->CalcTextSizeA(cPx, FLT_MAX, 0.0f,
                                                                               bufPtr + lStart, bufPtr + caretByte).x
                                                        : 0.0f;
                            const float caretX = std::round(codeViewLo.x + codePadX - edScrollX + caretOffX);
                            const float caretY = edLo.y + codePadY + static_cast<float>(cLn) * effectiveCodeLineH - edScrollY;
                            const float caretW = std::max(1.8f, 1.8f * std::min(s, 1.35f));
                            synDl->AddRectFilled(ImVec2(caretX, caretY + 1.0f),
                                                 ImVec2(caretX + caretW, caretY + effectiveCodeLineH - 1.0f),
                                                 colour(228, 238, 252, 255));
                        }
                    }
                    synDl->PopClipRect();

                    ImGui::PopStyleColor(7);
                    ImGui::PopStyleVar(5);
                }
                ImGui::EndChild();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(1);

                // Seamless line-number gutter (no hard divider; current line brightened)
                {
                    ImFont* gFont = ImGui::GetFont();
                    const float gPx = ImGui::GetFontSize() * editorFontScale_;
                    const int gutterLines = std::max(1, static_cast<int>(lineStarts.size()));
                    dl->PushClipRect(edLo, ImVec2(edLo.x + gutterW, edHi.y), true);
                    const int firstVis = std::max(0, static_cast<int>(std::floor((edScrollY - codePadY) / std::max(1.0f, effectiveCodeLineH))));
                    const int lastVis = std::min(gutterLines - 1,
                                                 static_cast<int>(std::ceil((edScrollY + codeH) / std::max(1.0f, effectiveCodeLineH))) + 1);
                    for (int ln = firstVis; ln <= lastVis; ++ln) {
                        const float ly = edLo.y + codePadY + static_cast<float>(ln) * effectiveCodeLineH - edScrollY;
                        char numBuf[16];
                        std::snprintf(numBuf, sizeof numBuf, "%d", ln + 1);
                        const ImVec2 nSz = gFont->CalcTextSizeA(gPx, FLT_MAX, 0.0f, numBuf);
                        const bool isCurLn = (ln + 1 == editorCursorLine_);
                        if (isCurLn) {
                            dl->AddRectFilled(ImVec2(edLo.x, ly), ImVec2(edLo.x + gutterW + 1.0f, ly + effectiveCodeLineH), colCurLineBg);
                        }
                        dl->AddText(gFont, gPx, ImVec2(edLo.x + gutterW - 14.0f * s - nSz.x, ly),
                                    isCurLn ? colour(200, 212, 230, 255) : colour(64, 78, 100, 255), numBuf);
                    }
                    dl->PopClipRect();
                }
                if (pushedCode) ImGui::PopFont();

                // Token-colour minimap with draggable viewport (real buffer content, cached per buffer hash)
                if (miniW > 0.0f) {
                    const ImVec2 mLo(edHi.x - miniW, edLo.y);
                    const ImVec2 mHi(edHi.x, edHi.y);
                    const ImU32 miniBg = colour(10, 13, 19, 255);
                    dl->AddRectFilled(mLo, mHi, miniBg);
                    dl->AddLine(mLo, ImVec2(mLo.x, mHi.y), colour(22, 29, 41, 255), 1.0f);

                    const std::size_t bufHash = std::hash<std::string>{}(editorBuffer_) ^
                                                (static_cast<std::size_t>(synLang) * static_cast<std::size_t>(0x9E3779B9u));
                    if (bufHash != minimapHash_) {
                        minimapHash_ = bufHash;
                        minimapRuns_.clear();
                        const ImVec4 bgV = ImGui::ColorConvertU32ToFloat4(miniBg);
                        char triple = 0;
                        std::vector<CodeTokenSpan> mspans;
                        const int nL = static_cast<int>(lineStarts.size());
                        for (int ln = 0; ln < nL; ++ln) {
                            const std::size_t a = lineStarts[static_cast<std::size_t>(ln)];
                            std::size_t b = (ln + 1 < nL) ? lineStarts[static_cast<std::size_t>(ln + 1)] - 1u : editorBuffer_.size();
                            if (b > a && editorBuffer_[b - 1u] == '\r') --b;
                            if (b <= a) continue;
                            tokenizeCodeLine(editorBuffer_, a, b, synLang, triple, mspans);
                            for (const auto& sp : mspans) {
                                const ImVec4 cv = ImGui::ColorConvertU32ToFloat4(sp.col);
                                const ImU32 runCol = ImGui::ColorConvertFloat4ToU32(
                                    ImVec4(bgV.x + (cv.x - bgV.x) * 0.62f, bgV.y + (cv.y - bgV.y) * 0.62f,
                                           bgV.z + (cv.z - bgV.z) * 0.62f, 1.0f));
                                std::size_t i = sp.start;
                                while (i < sp.end) {
                                    while (i < sp.end && (editorBuffer_[i] == ' ' || editorBuffer_[i] == '\t')) ++i;
                                    const std::size_t j0 = i;
                                    while (i < sp.end && editorBuffer_[i] != ' ' && editorBuffer_[i] != '\t') ++i;
                                    if (i > j0) {
                                        minimapRuns_.push_back(MinimapRun{ln, static_cast<int>(j0 - a), static_cast<int>(i - a), runCol});
                                    }
                                }
                            }
                        }
                        minimapLineCount_ = nL;
                    }

                    const float mPadY = 6.0f * s;
                    const float availMH = std::max(10.0f, (mHi.y - mLo.y) - mPadY * 2.0f);
                    const int mLines = std::max(1, minimapLineCount_);
                    const float pxPerLine = std::clamp(availMH / static_cast<float>(mLines), 1.0f, 3.0f * s);
                    const float contentMH = pxPerLine * static_cast<float>(mLines);
                    const float lineHcode = std::max(1.0f, effectiveCodeLineH);
                    const float miniScroll = (contentMH > availMH && edScrollMaxY > 0.0f)
                                                 ? (edScrollY / edScrollMaxY) * (contentMH - availMH)
                                                 : 0.0f;
                    const float charW = std::max(0.55f * s, (miniW - 16.0f * s) / 100.0f);
                    const float baseX = mLo.x + 8.0f * s;
                    const float baseY = mLo.y + mPadY - miniScroll;
                    const float firstLineF = std::max(0.0f, (edScrollY - codePadY) / lineHcode);
                    const float sy0 = std::clamp(baseY + firstLineF * pxPerLine, mLo.y, mHi.y);
                    const float sy1 = std::clamp(baseY + (firstLineF + codeH / lineHcode) * pxPerLine, mLo.y, mHi.y);

                    ImGui::SetCursorScreenPos(mLo);
                    ImGui::InvisibleButton("##p2_minimap", ImVec2(miniW, std::max(1.0f, mHi.y - mLo.y)));
                    const bool mHov = ImGui::IsItemHovered();
                    const bool mAct = ImGui::IsItemActive();
                    dl->AddRectFilled(ImVec2(mLo.x + 1.0f, sy0), ImVec2(mHi.x, std::max(sy0 + 2.0f, sy1)),
                                      mAct ? colour(32, 42, 58, 255) : (mHov ? colour(26, 34, 48, 255) : colour(19, 25, 36, 255)));
                    dl->PushClipRect(ImVec2(mLo.x + 1.0f, mLo.y), mHi, true);
                    const float runH = std::max(1.0f, pxPerLine * 0.72f);
                    for (const auto& run : minimapRuns_) {
                        const float y = baseY + static_cast<float>(run.line) * pxPerLine;
                        if (y < mLo.y - 4.0f || y > mHi.y) continue;
                        const float rx0 = baseX + static_cast<float>(run.col0) * charW;
                        if (rx0 > mHi.x - 4.0f * s) continue;
                        const float rx1 = std::min(mHi.x - 4.0f * s, baseX + static_cast<float>(run.col1) * charW);
                        dl->AddRectFilled(ImVec2(rx0, y), ImVec2(std::max(rx0 + 1.0f, rx1), y + runH), run.col);
                    }
                    // Find-match ticks on the minimap's right rail
                    for (const auto& m : findMatches) {
                        const auto it = std::upper_bound(lineStarts.begin(), lineStarts.end(), m.first);
                        const float mln = static_cast<float>(std::max<std::ptrdiff_t>(0, std::distance(lineStarts.begin(), it) - 1));
                        const float y = baseY + mln * pxPerLine;
                        dl->AddRectFilled(ImVec2(mHi.x - 4.0f * s, y), ImVec2(mHi.x - 1.0f, y + std::max(2.0f, pxPerLine)), colour(251, 191, 36, 255));
                    }
                    dl->PopClipRect();
                    if (mHov) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
                    if (mAct) {
                        const float targetLine = (io.MousePos.y - baseY) / pxPerLine;
                        editorPendingScrollY_ = std::clamp(targetLine * lineHcode - codeH * 0.5f + codePadY, 0.0f,
                                                           std::max(0.0f, edScrollMaxY));
                    }
                }

                // Studio status bar: syntax state + unsaved marker on the left; caret, indent, encoding, language right
                const float stY = edHi.y;
                dl->AddRectFilled(ImVec2(edX + 1.0f, stY), ImVec2(edAreaRight, stY + statusH), colour(13, 17, 25, 255));
                dl->AddLine(ImVec2(edX + 1.0f, stY), ImVec2(edAreaRight, stY), colour(26, 34, 48, 255), 1.0f);
                {
                    const float stMidY = stY + statusH * 0.5f;
                    const float stTextY = stY + (statusH - microH) * 0.5f;
                    const ImU32 stTxt = colour(118, 134, 158, 255);
                    float stLeftX = edX + 12.0f * s;
                    const bool isPyFile = (curFile.size() >= 3u && curFile.compare(curFile.size() - 3u, 3u, ".py") == 0);
                    if (isPyFile) {
                        std::string synMsg;
                        const bool synOk = quickCheckPythonSyntax(editorBuffer_, synMsg);
                        const char* synLbl = synOk ? "语法通过" : "语法错误";
                        const float synW = 18.0f * s + calcTierText(FontTier::Micro, s, synLbl).x;
                        ImGui::SetCursorScreenPos(ImVec2(stLeftX - 4.0f * s, stY + 1.0f));
                        ImGui::InvisibleButton("##p2_syn_pill", ImVec2(synW + 8.0f * s, std::max(1.0f, statusH - 2.0f)));
                        if (ImGui::IsItemHovered() && !synMsg.empty()) ImGui::SetTooltip("%s", synMsg.c_str());
                        const ImU32 sc = synOk ? colEmerald : colRose;
                        dl->AddCircle(ImVec2(stLeftX + 6.0f * s, stMidY), 6.0f * s, sc, 18, std::max(1.1f, 1.2f * s));
                        if (synOk) drawCheckIcon(dl, stLeftX + 6.0f * s, stMidY, 3.4f * s, sc, s);
                        else drawCrossIcon(dl, stLeftX + 6.0f * s, stMidY, 2.8f * s, sc, s);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(stLeftX + 17.0f * s, stTextY),
                                     synOk ? colour(150, 206, 178, 255) : colRose, synLbl);
                        stLeftX += synW + 20.0f * s;
                    }
                    if (editorDirty_) {
                        dl->AddCircleFilled(ImVec2(stLeftX + 4.0f * s, stMidY), 3.4f * s, colAmber, 10);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(stLeftX + 13.0f * s, stTextY), colAmberText, "未保存");
                        stLeftX += 13.0f * s + calcTierText(FontTier::Micro, s, "未保存").x + 20.0f * s;
                    }

                    float stRightX = edAreaRight - 12.0f * s;
                    if (!consoleOutput_.empty()) {
                        const char* conLbl = consoleExpanded_ ? "控制台 ▼" : "控制台 ▲";
                        const ImVec2 cSz = calcTierText(FontTier::Micro, s, conLbl);
                        const float cw = cSz.x + 14.0f * s;
                        stRightX -= cw;
                        ImGui::SetCursorScreenPos(ImVec2(stRightX, stY + 1.0f));
                        if (ImGui::InvisibleButton("##p2_con_tog", ImVec2(cw, std::max(1.0f, statusH - 2.0f)))) {
                            consoleExpanded_ = !consoleExpanded_;
                        }
                        const bool conHov = ImGui::IsItemHovered();
                        if (conHov) dl->AddRectFilled(ImVec2(stRightX, stY + 2.0f), ImVec2(stRightX + cw, stY + statusH - 2.0f), colChipHover, 4.0f * s);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(stRightX + 7.0f * s, stTextY),
                                     consoleIsError_ ? colRose : (conHov ? colTextPri : stTxt), conLbl);
                        stRightX -= 18.0f * s;
                    }
                    auto rightSeg = [&](const char* txt, ImU32 col) {
                        const float w = calcTierText(FontTier::Micro, s, txt).x;
                        if (stRightX - w < stLeftX + 10.0f * s) return;
                        stRightX -= w;
                        drawTierText(dl, FontTier::Micro, s, ImVec2(stRightX, stTextY), col, txt);
                        stRightX -= 22.0f * s;
                    };
                    rightSeg(synLang == CodeSyntaxLang::Python ? "Python" : (synLang == CodeSyntaxLang::Json ? "JSON" : "纯文本"), stTxt);
                    rightSeg("UTF-8", stTxt);
                    rightSeg("空格: 4", stTxt);
                    char lcBuf[48];
                    std::snprintf(lcBuf, sizeof lcBuf, "行 %d，列 %d", editorCursorLine_, editorCursorCol_);
                    rightSeg(lcBuf, colour(176, 190, 212, 255));
                }

                // Collapsible console drawer (only visible when expanded & non-empty)
                if (conH > 1.0f) {
                    const float conY = stY + statusH;
                    dl->AddRectFilled(ImVec2(edX + 1.0f, conY), ImVec2(edAreaRight, edAreaBottom), colGutterBg);
                    dl->AddLine(ImVec2(edX + 1.0f, conY), ImVec2(edAreaRight, conY), colDivider, 1.0f);
                    ImGui::SetCursorScreenPos(ImVec2(edX + 10.0f * s, conY + 6.0f * s));
                    if (ImGui::BeginChild("##p2_con_scroll", ImVec2(edW - 18.0f * s, conH - 12.0f * s), false)) {
                        const bool pcf = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.code);
                        if (pcf) ImGui::PushFont(gProductFonts.code);
                        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(consoleIsError_ ? colRose : colTextSec));
                        ImGui::TextWrapped("%s", consoleOutput_.c_str());
                        ImGui::PopStyleColor();
                        if (pcf) ImGui::PopFont();
                    }
                    ImGui::EndChild();
                }
    };


    // 2. [场景列表] CMO / SEA POWER / TACTICAL OS ACHROMATIC CARBON BRIEFING ROOM (activeTab == 0)
    // =========================================================================
    if (isListView) {
        ImGui::SetNextWindowPos(ImVec2(0.0f, topBarH), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(disp.x, bodyH), ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(18.0f / 255.0f, 20.0f / 255.0f, 23.0f / 255.0f, 1.0f));

        if (ImGui::Begin("##plan2_scenario_list", nullptr, dockWinFlags)) {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const float minMasterW = std::min(620.0f * s, disp.x * 0.48f);
            const float masterW = std::max(280.0f, std::max(minMasterW, std::round(disp.x * 0.382f)));
            const float inspectorW = std::max(280.0f, disp.x - masterW);

            // Scenario-List-only restrained typographic scale (24 / 19.5 / 17 / 15; zero tiny text; HUD/Editor untouched)
            const float pxHero = std::round(24.0f * s);
            const float pxRow  = std::round(19.5f * s);
            const float pxBody = std::round(17.0f * s);
            const float pxMeta = std::round(15.0f * s);
            const float hHero  = calcSizedText(FontTier::Title, s, pxHero, "A").y;
            const float hRow   = calcSizedText(FontTier::CardTitle, s, pxRow, "A").y;
            const float hBody  = calcSizedText(FontTier::Body, s, pxBody, "A").y;
            const float hMeta  = calcSizedText(FontTier::Micro, s, pxMeta, "A").y;
            const float hMono  = calcSizedText(FontTier::Code, s, pxMeta, "A").y;

            // Strictly achromatic Carbon-Charcoal hardware chassis with clear Left/Right tonal plane separation
            // Left recessed well (#0F1115, uniform no-zebra rows) vs Right elevated briefing chassis (#1B1E24)
            const ImU32 colChassis    = colour(27, 30, 36, 255);    // #1b1e24 elevated right briefing chassis
            const ImU32 colListWell   = colour(15, 17, 21, 255);    // #0f1115 deep matte left mission well
            const ImU32 colListHdrBg  = colour(18, 20, 25, 255);    // #121419 quiet left roster header
            const ImU32 colRowHov     = colour(24, 28, 34, 255);    // #181c22 clean neutral hover
            const ImU32 colRowSel     = colour(31, 41, 52, 255);    // #1f2934 CMO flat desaturated steel selection
            const ImU32 colRecessWell = colour(20, 23, 28, 255);    // #14171c recessed parameter well on right panel
            const ImU32 colArmorBtn   = colour(38, 42, 51, 255);    // #262a33 armor grey secondary button
            const ImU32 colArmorHov   = colour(50, 55, 67, 255);    // #323743
            const ImU32 colGhostHov   = colour(38, 42, 50, 255);
            const ImU32 colSeaBg      = colour(13, 18, 24, 255);    // #0d1218 maritime chart sea
            const ImU32 colLandFill   = colour(26, 31, 38, 255);    // #1a1f26 matte landmass
            const ImU32 colCoastLine  = colour(58, 73, 92, 255);    // #3a495c crisp 1px coastline
            const ImU32 colRuleMain   = colour(48, 53, 64, 255);    // #303540 continuous structural 1px divider
            const ImU32 colRuleRow    = colour(255, 255, 255, 16);  // continuous edge-to-edge row hairline
            const ImU32 colRuleBox    = colour(56, 62, 74, 255);    // sharp 0px hardware border
            const ImU32 colInkHero    = colour(242, 245, 248, 255); // crisp tactical off-white
            const ImU32 colInkTitle   = colour(222, 227, 234, 255);
            const ImU32 colInkBody    = colour(156, 164, 176, 255); // neutral cool silver
            const ImU32 colInkDim     = colour(112, 120, 132, 255); // quiet neutral graphite
            const ImU32 colTacOrange  = colour(216, 108, 32, 255);  // TACTICAL OS / cockpit safety amber-orange
            const ImU32 colTacOrgHov  = colour(234, 124, 44, 255);
            const ImU32 colTacOrgAct  = colour(188, 90, 22, 255);
            const ImU32 colFriendBlue = colour(56, 182, 255, 255);  // MIL-STD-2525 Friendly cyan-blue
            const ImU32 colHostileRed = colour(240, 78, 84, 255);   // MIL-STD-2525 Hostile crimson
            const ImU32 colReadyGreen = colour(47, 179, 121, 255);  // readiness emerald
            const ImU32 colWarnAmber  = colour(228, 172, 64, 255);  // caution / ECM / replay amber

            dl->AddRectFilled(ImVec2(0.0f, topBarH), ImVec2(masterW, disp.y), colListWell);
            dl->AddRectFilled(ImVec2(masterW, topBarH), ImVec2(disp.x, disp.y), colChassis);
            dl->AddLine(ImVec2(masterW, topBarH), ImVec2(masterW, disp.y), colRuleMain, 1.0f);

            const std::string needle = toLowerAscii(searchBuf_);
            std::vector<const LiveScenarioItem*> filtered;
            filtered.reserve(liveScenarios_.size());
            for (const auto& item : liveScenarios_) {
                bool matched = needle.empty() ||
                               containsIgnoreCase(item.id, needle) ||
                               containsIgnoreCase(item.title, needle) ||
                               containsIgnoreCase(item.description, needle);
                if (!matched) {
                    for (const auto& tg : item.tags) {
                        if (containsIgnoreCase(tg, needle)) {
                            matched = true;
                            break;
                        }
                    }
                }
                if (matched) filtered.push_back(&item);
            }

            // =================================================================
            // LEFT ~38%: FLUSH CONTINUOUS CMO / DCS MISSION ROSTER
            // (Zero floating cards, zero rounded borders, zero broken lines, zero double-click!)
            // =================================================================
            const float listPadX = std::round(24.0f * s);
            const float listHdrH = std::round(52.0f * s);
            dl->AddRectFilled(ImVec2(0.0f, topBarH), ImVec2(masterW, topBarH + listHdrH), colListHdrBg);
            dl->AddLine(ImVec2(0.0f, topBarH + listHdrH), ImVec2(masterW, topBarH + listHdrH), colRuleMain, 1.0f);
            {
                const float btnH = std::round(30.0f * s);
                const float btnY = topBarH + std::round((listHdrH - btnH) * 0.5f);
                const float btnCy = btnY + btnH * 0.5f;

                // Left: carbon hardware header with 2px amber left accent + mission count
                dl->AddRectFilled(ImVec2(listPadX, topBarH + 14.0f * s),
                                  ImVec2(listPadX + std::round(2.5f * s), topBarH + listHdrH - 14.0f * s), colTacOrange);
                const char* galTitle = "任务想定";
                const ImVec2 hSz = calcSizedText(FontTier::Header, s, pxRow, galTitle);
                drawSizedText(dl, FontTier::Header, s, pxRow,
                              ImVec2(listPadX + 11.0f * s, topBarH + (listHdrH - hSz.y) * 0.5f), colInkHero, galTitle);
                char cntStr[24];
                std::snprintf(cntStr, sizeof cntStr, "%02zu", filtered.size());
                const float cntX = listPadX + 11.0f * s + hSz.x + 12.0f * s;
                drawSizedText(dl, FontTier::Code, s, pxMeta,
                              ImVec2(cntX, topBarH + (listHdrH - hMono) * 0.5f + 1.0f * s), colInkDim, cntStr);
                const float leftTitleEndX = cntX + calcSizedText(FontTier::Code, s, pxMeta, cntStr).x + 20.0f * s;

                float hx = masterW - listPadX;

                // Quiet monochrome MCP status trigger
                {
                    const double nowS = ImGui::GetTime();
                    const bool copied = (mcpCopiedFeedbackUntilS_ > nowS);
                    const int port = controls_->mcpPort.load(std::memory_order_relaxed);
                    char mcpBuf[36];
                    if (copied) std::snprintf(mcpBuf, sizeof mcpBuf, "已复制");
                    else if (mcpOnline_) std::snprintf(mcpBuf, sizeof mcpBuf, "MCP :%d", port > 0 ? port : 19540);
                    else std::snprintf(mcpBuf, sizeof mcpBuf, "MCP 离线");
                    const ImVec2 mSz = calcSizedText(FontTier::Code, s, pxMeta, mcpBuf);
                    const float mcpW = std::round(mSz.x + 22.0f * s);
                    hx -= mcpW;
                    ImGui::SetCursorScreenPos(ImVec2(hx, btnY));
                    if (ImGui::InvisibleButton("##p2_mcp_pill", ImVec2(mcpW, btnH))) {
                        ImGui::SetClipboardText(mcpEndpointUrl_.c_str());
                        mcpCopiedFeedbackUntilS_ = nowS + 2.0;
                    }
                    const bool hov = ImGui::IsItemHovered();
                    if (hov || copied) dl->AddRectFilled(ImVec2(hx, btnY), ImVec2(hx + mcpW, btnY + btnH), colGhostHov);
                    dl->AddCircleFilled(ImVec2(hx + 8.5f * s, btnCy), 2.7f * s, mcpOnline_ ? colReadyGreen : colInkDim, 10);
                    drawSizedText(dl, FontTier::Code, s, pxMeta, ImVec2(hx + 16.0f * s, btnCy - mSz.y * 0.5f),
                                  copied ? colReadyGreen : (hov ? colInkHero : colInkDim), mcpBuf);
                    if (hov) ImGui::SetTooltip("点击复制内置 MCP 地址：%s", mcpEndpointUrl_.c_str());
                    hx -= 6.0f * s;
                }

                // [刷新]
                {
                    const char* refLbl = "刷新";
                    const ImVec2 rSz = calcSizedText(FontTier::Micro, s, pxMeta, refLbl);
                    const float refW = std::round(rSz.x + 24.0f * s);
                    hx -= refW;
                    ImGui::SetCursorScreenPos(ImVec2(hx, btnY));
                    const bool refClicked = ImGui::InvisibleButton("##p2_list_refresh", ImVec2(refW, btnH));
                    const bool refHov = ImGui::IsItemHovered();
                    if (refHov) dl->AddRectFilled(ImVec2(hx, btnY), ImVec2(hx + refW, btnY + btnH), colGhostHov);
                    drawResetArcIcon(dl, hx + 10.0f * s, btnCy, 3.9f * s, refHov ? colInkHero : colInkBody, s);
                    drawSizedText(dl, FontTier::Micro, s, pxMeta, ImVec2(hx + 18.0f * s, btnCy - rSz.y * 0.5f),
                                  refHov ? colInkHero : colInkBody, refLbl);
                    if (refHov) ImGui::SetTooltip("重新扫描 scenarios/ 目录与衍生回放");
                    if (refClicked) hasPendingRefresh_ = true;
                    hx -= 6.0f * s;
                }

                // [导入]
                {
                    const char* impLbl = "导入";
                    const ImVec2 iSz = calcSizedText(FontTier::Micro, s, pxMeta, impLbl);
                    const float impBtnW = std::round(iSz.x + 24.0f * s);
                    hx -= impBtnW;
                    ImGui::SetCursorScreenPos(ImVec2(hx, btnY));
                    const bool impClicked = ImGui::InvisibleButton("##p2_list_import", ImVec2(impBtnW, btnH));
                    const bool impHov = ImGui::IsItemHovered();
                    if (impHov) dl->AddRectFilled(ImVec2(hx, btnY), ImVec2(hx + impBtnW, btnY + btnH), colGhostHov);
                    drawImportIcon(dl, hx + 10.0f * s, btnCy, 4.0f * s, impHov ? colInkHero : colAccentSky, s);
                    drawSizedText(dl, FontTier::Micro, s, pxMeta, ImVec2(hx + 18.5f * s, btnCy - iSz.y * 0.5f),
                                  impHov ? colInkHero : colInkTitle, impLbl);
                    if (impHov) {
                        ImGui::SetTooltip("从 .fsimscene / .zip 场景包或 .py 脚本导入场景（也支持直接拖拽到列表）");
                    }
                    if (impClicked) {
                        WorkbenchAction act{};
                        act.kind = WorkbenchAction::Kind::ImportScenario;
                        queueAction(std::move(act));
                    }
                    hx -= 6.0f * s;
                }

                // [+ 新建场景]
                {
                    const char* newLbl = "新建场景";
                    const ImVec2 nlSz = calcSizedText(FontTier::Micro, s, pxMeta, newLbl);
                    const float newBtnW = std::round(nlSz.x + 24.0f * s);
                    hx -= newBtnW;
                    ImGui::SetCursorScreenPos(ImVec2(hx, btnY));
                    const bool newClicked = ImGui::InvisibleButton("##p2_list_new", ImVec2(newBtnW, btnH));
                    const bool newHov = ImGui::IsItemHovered();
                    if (newHov) dl->AddRectFilled(ImVec2(hx, btnY), ImVec2(hx + newBtnW, btnY + btnH), colGhostHov);
                    drawPlusGlyph(dl, hx + 10.0f * s, btnCy, 3.8f * s, newHov ? colInkHero : colTacOrange, s);
                    drawSizedText(dl, FontTier::Micro, s, pxMeta, ImVec2(hx + 18.5f * s, btnCy - nlSz.y * 0.5f),
                                  newHov ? colInkHero : colInkTitle, newLbl);
                    if (newClicked) {
                        newProjTitleBuf_[0] = '\0';
                        newProjDescBuf_[0] = '\0';
                        newProjModalOpen_ = true;
                        newProjFocusInput_ = true;
                    }
                    hx -= 14.0f * s;
                }

                // Recessed sharp 0px search input (no rounded pill)
                const float searchMaxW = std::max(110.0f * s, hx - leftTitleEndX - 4.0f * s);
                const float searchW = std::min(265.0f * s, searchMaxW);
                const float searchX = hx - searchW;
                const float padY = std::max(2.0f * s, std::round((btnH - calcTierText(FontTier::Body, s, "A").y) * 0.5f));
                const bool hasSearchText = (searchBuf_[0] != '\0');
                const float clrSz = hasSearchText ? std::round(22.0f * s) : 0.0f;
                const float iconPadL = std::round(24.0f * s);

                dl->AddRectFilled(ImVec2(searchX, btnY), ImVec2(searchX + searchW, btnY + btnH), colRecessWell);
                ImGui::SetCursorScreenPos(ImVec2(searchX + iconPadL - 4.0f * s, btnY));
                ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4.0f * s, padY));
                ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
                ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                ImGui::SetNextItemWidth(std::max(40.0f, searchW - iconPadL - clrSz));
                ImGui::InputTextWithHint("##p2_search", "检索任务 / 机型...", searchBuf_, sizeof(searchBuf_));
                const bool searchFocused = ImGui::IsItemActive();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(3);

                dl->AddRect(ImVec2(searchX, btnY), ImVec2(searchX + searchW, btnY + btnH),
                            searchFocused ? colTacOrange : colRuleBox, 0.0f, 1.0f, ImDrawFlags_None);
                drawSearchIcon(dl, searchX + 11.0f * s, btnCy, 4.4f * s,
                               (searchFocused || hasSearchText) ? colTacOrange : colInkDim, s);
                if (hasSearchText) {
                    const float cx = searchX + searchW - clrSz;
                    const float cy = btnY + (btnH - clrSz) * 0.5f;
                    ImGui::SetCursorScreenPos(ImVec2(cx, cy));
                    if (ImGui::InvisibleButton("##p2_search_clr", ImVec2(clrSz, clrSz))) searchBuf_[0] = '\0';
                    const bool cHov = ImGui::IsItemHovered();
                    drawCrossIcon(dl, cx + clrSz * 0.5f, cy + clrSz * 0.5f, 3.2f * s, cHov ? colInkHero : colInkDim, s * 0.85f);
                }
            }

            // Flush full-width continuous rows inside recessed well (zero floating cards, zero broken lines!)
            const float scrollTopY = topBarH + listHdrH + 1.0f;
            const float dropFootH = std::round(36.0f * s);
            const float masterListH = std::max(60.0f, disp.y - scrollTopY - dropFootH);
            ImGui::SetCursorScreenPos(ImVec2(0.0f, scrollTopY));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, std::round(6.0f * s));
            if (ImGui::BeginChild("##p2_master_scroll",
                                  ImVec2(masterW - 1.0f, masterListH),
                                  false)) {
                ImDrawList* mdl = ImGui::GetWindowDrawList();
                const float availW = std::max(240.0f, ImGui::GetContentRegionAvail().x);
                const float padY   = std::round(17.0f * s);
                const float lineGap = std::round(6.0f * s);
                const float rowH   = std::round(padY * 2.0f + hRow + hMono + lineGap);
                const float idxColW = std::round(std::max(54.0f * s, calcSizedText(FontTier::Code, s, pxMeta, "WVR").x + 22.0f * s));
                const float durColW = std::round(std::max(84.0f * s, calcSizedText(FontTier::Micro, s, pxMeta, "3 分 30 秒").x + 14.0f * s));
                const LiveScenarioItem* curSel = findSelectedScenario();

                const float x0 = ImGui::GetCursorScreenPos().x;
                float cy = ImGui::GetCursorScreenPos().y;

                for (std::size_t idx = 0; idx < filtered.size(); ++idx) {
                    const LiveScenarioItem* item = filtered[idx];
                    const ScenarioCategoryVisual catVis = classifyScenarioCategory(*item);
                    const TacticalPreviewPlot& rowPlot = getOrBuildTacticalPlot(*item);
                    const bool isSel = (curSel && curSel->id == item->id);

                    const ImVec2 rLo(x0, cy);
                    const ImVec2 rHi(x0 + availW, cy + rowH);
                    cy += rowH;

                    const std::string title = item->title.empty() ? item->id : item->title;

                    ImGui::PushID(item->id.c_str());
                    ImGui::SetCursorScreenPos(rLo);
                    const bool rowClicked = ImGui::InvisibleButton("##p2_list_row", ImVec2(availW, rowH));
                    const bool rowHov = ImGui::IsItemHovered();

                    // Uniform calm left-well rows (no alternating zebra stripes!) + solid CMO selection + continuous 1px rule
                    if (isSel) {
                        mdl->AddRectFilled(rLo, rHi, colRowSel);
                        mdl->AddRectFilled(rLo, ImVec2(rLo.x + std::round(3.5f * s), rHi.y), colTacOrange);
                    } else if (rowHov) {
                        mdl->AddRectFilled(rLo, rHi, colRowHov);
                    }
                    // Continuous full-width bottom rule (zero gaps, zero broken segments!)
                    mdl->AddLine(ImVec2(rLo.x, rHi.y - 0.5f), ImVec2(rHi.x, rHi.y - 0.5f), colRuleRow, 1.0f);

                    const float line1Y = rLo.y + padY;
                    const float line2Y = line1Y + hRow + lineGap;
                    const float innerL = rLo.x + listPadX;
                    const float innerR = rHi.x - listPadX;

                    // Left mission index (01..10) + crisp discipline code
                    char idxBuf[12];
                    std::snprintf(idxBuf, sizeof idxBuf, "%02zu", idx + 1u);
                    drawSizedText(mdl, FontTier::Code, s, pxMeta,
                                  ImVec2(innerL, line1Y + (hRow - hMono) * 0.5f),
                                  isSel ? colTacOrange : colInkDim, idxBuf);
                    drawSizedText(mdl, FontTier::Code, s, pxMeta,
                                  ImVec2(innerL, line2Y),
                                  isSel ? colInkTitle : colInkDim, catVis.code);

                    // Far right: ONLY duration (or live emerald indicator) + replay badge when > 0
                    if (item->isRunningLive) {
                        const char* runTxt = "运行中";
                        const float rw = calcSizedText(FontTier::Micro, s, pxMeta, runTxt).x;
                        mdl->AddCircleFilled(ImVec2(innerR - rw - 8.0f * s, line1Y + hRow * 0.5f), 3.0f * s, colReadyGreen, 10);
                        drawSizedText(mdl, FontTier::Micro, s, pxMeta,
                                      ImVec2(innerR - rw, line1Y + (hRow - hMeta) * 0.5f), colReadyGreen, runTxt);
                    } else {
                        const std::string durStr = formatDurationZh(parseScenarioDurationS(*item));
                        const float dw = calcSizedText(FontTier::Micro, s, pxMeta, durStr.c_str()).x;
                        drawSizedText(mdl, FontTier::Micro, s, pxMeta,
                                      ImVec2(innerR - dw, line1Y + (hRow - hMeta) * 0.5f),
                                      isSel ? colInkHero : colInkDim, durStr.c_str());
                    }
                    if (!item->derivedRuns.empty()) {
                        char rBuf[24];
                        std::snprintf(rBuf, sizeof rBuf, "%zu 回放", item->derivedRuns.size());
                        const float rw = calcSizedText(FontTier::Micro, s, pxMeta, rBuf).x;
                        drawSizedText(mdl, FontTier::Micro, s, pxMeta, ImVec2(innerR - rw, line2Y), colWarnAmber, rBuf);
                    }

                    // Main Content: Bold Title + Structured Order-of-Battle (OOB) line (zero chopped paragraphs!)
                    const float textX = innerL + idxColW;
                    const float textMaxW = std::max(100.0f, innerR - durColW - 18.0f * s - textX);
                    drawSizedText(mdl, FontTier::CardTitle, s, pxRow, ImVec2(textX, line1Y),
                                  isSel ? colour(255, 255, 255, 255) : (rowHov ? colInkHero : colInkTitle),
                                  truncateSizedUtf8(FontTier::CardTitle, s, pxRow, title, textMaxW).c_str());
                    const std::string& subLine = !rowPlot.oobSummary.empty() ? rowPlot.oobSummary : item->description;
                    if (!subLine.empty()) {
                        const FontTier subTier = !rowPlot.oobSummary.empty() ? FontTier::Code : FontTier::Body;
                        const float subPx = !rowPlot.oobSummary.empty() ? pxMeta : pxBody;
                        drawSizedText(mdl, subTier, s, subPx, ImVec2(textX, line2Y),
                                      isSel ? colour(178, 190, 206, 255) : colInkBody,
                                      truncateSizedUtf8(subTier, s, subPx, subLine, textMaxW).c_str());
                    }

                    // Single click selects ONLY — double-click launch disabled
                    if (rowClicked) {
                        confirmDeleteId_.clear();
                        externalSyncFlag_ = false;
                        loadSelectedCodeIntoEditor(item);
                    }
                    ImGui::PopID();
                }

                if (!filtered.empty()) {
                    ImGui::SetCursorScreenPos(ImVec2(x0, cy));
                    ImGui::Dummy(ImVec2(availW, 12.0f * s));
                } else {
                    const ImVec2 ep = ImGui::GetCursorScreenPos();
                    const char* emptyTxt = liveScenarios_.empty() ? "暂无场景，点击上方「新建场景」创建。" : "未找到匹配的任务想定";
                    const ImVec2 eSz = calcSizedText(FontTier::Body, s, pxBody, emptyTxt);
                    const float ecx = ep.x + availW * 0.5f;
                    drawSearchIcon(mdl, ecx, ep.y + 72.0f * s, 14.0f * s, colInkDim, s * 1.2f);
                    drawSizedText(mdl, FontTier::Body, s, pxBody, ImVec2(ecx - eSz.x * 0.5f, ep.y + 102.0f * s), colInkDim, emptyTxt);
                }
            }
            ImGui::EndChild();
            ImGui::PopStyleVar(2);

            // Pinned Drag-and-Drop Import Strip at bottom of Scenario List
            {
                const float dzY = disp.y - dropFootH;
                const float dzW = masterW - 1.0f;
                ImGui::SetCursorScreenPos(ImVec2(0.0f, dzY));
                const bool dzClicked = ImGui::InvisibleButton("##p2_drop_footer_import", ImVec2(dzW, dropFootH));
                const bool dzHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(0.0f, dzY), ImVec2(dzW, disp.y),
                                  dzHov ? colGhostHov : colRecessWell);
                drawDashedLine(dl, ImVec2(0.0f, dzY + 0.5f), ImVec2(dzW, dzY + 0.5f),
                               dzHov ? colAccentSky : colRuleBox, 1.0f, 5.0f * s, 4.0f * s);
                const char* dzTxt = "拖拽 .fsimscene / .zip 场景包或文件夹至此导入，或点击选择文件";
                const std::string dzFit = truncateSizedUtf8(FontTier::Micro, s, pxMeta, dzTxt,
                                                            std::max(80.0f, dzW - 44.0f * s));
                const ImVec2 dzSz = calcSizedText(FontTier::Micro, s, pxMeta, dzFit.c_str());
                const float icoGap = 15.0f * s;
                const float totalDzW = icoGap + dzSz.x;
                const float dzStartX = std::max(listPadX, (dzW - totalDzW) * 0.5f);
                const float dzCy = dzY + dropFootH * 0.5f;
                drawImportIcon(dl, dzStartX + 4.5f * s, dzCy, 4.1f * s,
                               dzHov ? colAccentSky : colInkDim, s);
                drawSizedText(dl, FontTier::Micro, s, pxMeta,
                              ImVec2(dzStartX + icoGap, dzCy - dzSz.y * 0.5f),
                              dzHov ? colInkHero : colInkDim, dzFit.c_str());
                if (dzHov) {
                    ImGui::SetTooltip("点击选择文件，或直接将 .fsimscene / .zip / .py / 场景文件夹拖拽到程序窗口中导入");
                }
                if (dzClicked) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::ImportScenario;
                    queueAction(std::move(act));
                }
            }

            // =================================================================
            // RIGHT ~62%: CMO / SEA POWER GEOSPATIAL TACTICAL DISPLAY + CARBON BRIEFING SHEET
            // =================================================================
            const LiveScenarioItem* insp = findSelectedScenario();
            if (insp) {
                int inspRank = 1;
                for (std::size_t ri = 0; ri < filtered.size(); ++ri) {
                    if (filtered[ri]->id == insp->id) { inspRank = static_cast<int>(ri) + 1; break; }
                }

                ImGui::SetCursorScreenPos(ImVec2(masterW + 1.0f, topBarH));
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, std::round(6.0f * s));
                if (ImGui::BeginChild("##p2_insp_scroll",
                                      ImVec2(std::max(160.0f, inspectorW - 1.0f), std::max(60.0f, bodyH)),
                                      false)) {
                    ImDrawList* idl = ImGui::GetWindowDrawList();
                    const float fullW = std::max(180.0f, ImGui::GetContentRegionAvail().x);
                    const float padX = std::round(26.0f * s);
                    const float icw = std::max(140.0f, fullW - padX * 2.0f);
                    const std::string title = insp->title.empty() ? insp->id : insp->title;
                    const std::string dirLabel = "scenarios/" + insp->id + "/";
                    const ScenarioCategoryVisual inspCat = classifyScenarioCategory(*insp);

                    // ---------------------------------------------------------
                    // A. CMO / SEA POWER LIVE GEOSPATIAL TACTICAL DISPLAY
                    // (Real vector coastlines + MIL-STD-2525D symbology + 1px wireframe sensor arcs)
                    // ---------------------------------------------------------
                    {
                        const TacticalPreviewPlot& plot = getOrBuildTacticalPlot(*insp);
                        const float chartHdrH = std::round(34.0f * s);
                        const float chartFtrH = std::round(30.0f * s);
                        const float mapAreaH = std::round(std::clamp(bodyH * 0.43f, 250.0f * s, 520.0f * s));
                        const ImVec2 hdrLo = ImGui::GetCursorScreenPos();
                        const ImVec2 pLo(hdrLo.x, hdrLo.y + chartHdrH);
                        const ImVec2 pHi(hdrLo.x + fullW, pLo.y + mapAreaH);
                        const ImVec2 ftrHi(hdrLo.x + fullW, pHi.y + chartFtrH);
                        const float pW = pHi.x - pLo.x;
                        const float pH = pHi.y - pLo.y;
                        const float nowT = static_cast<float>(ImGui::GetTime());

                        // Framing transform
                        const float safePadX = std::round(44.0f * s);
                        const float safePadY = std::round(30.0f * s);
                        const float safeW = std::max(80.0f, pW - safePadX * 2.0f);
                        const float safeH = std::max(60.0f, pH - safePadY * 2.0f);
                        const ImVec2 plotCenter(pLo.x + pW * 0.5f, pLo.y + pH * 0.5f);
                        const float pxPerKm = std::min(safeW / std::max(0.4f, plot.halfSpanKm * 1.92f),
                                                       safeH / std::max(0.4f, plot.halfSpanKm * 1.48f));
                        auto kmToScreen = [&](float ek, float nk) -> ImVec2 {
                            return ImVec2(plotCenter.x + (ek - plot.centerEastKm) * pxPerKm,
                                          plotCenter.y - (nk - plot.centerNorthKm) * pxPerKm);
                        };

                        static constexpr float kNiceKm[] = {0.25f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f, 25.0f, 40.0f, 50.0f, 75.0f, 100.0f, 150.0f};
                        const float targetRingKm = std::max(0.25f, (std::min(safeW, safeH) * 0.28f) / std::max(0.01f, pxPerKm));
                        float ringStepKm = kNiceKm[0];
                        for (float cand : kNiceKm) {
                            ringStepKm = cand;
                            if (cand >= targetRingKm * 0.85f) break;
                        }
                        const float ringR1 = ringStepKm * pxPerKm;
                        const float ringR2 = ringR1 * 2.0f;

                        // Top Chart Header Bar (Sea Power / CMO style — continuous 1px bottom rule)
                        idl->AddRectFilled(hdrLo, ImVec2(hdrLo.x + fullW, hdrLo.y + chartHdrH), colChassis);
                        idl->AddLine(ImVec2(hdrLo.x, hdrLo.y + chartHdrH), ImVec2(hdrLo.x + fullW, hdrLo.y + chartHdrH), colRuleMain, 1.0f);
                        {
                            const float tx = hdrLo.x + 18.0f * s;
                            const float ty = hdrLo.y + (chartHdrH - hMeta) * 0.5f;
                            const float pulseA = 0.55f + 0.45f * std::sin(nowT * 3.0f);
                            idl->AddCircleFilled(ImVec2(tx + 3.5f * s, hdrLo.y + chartHdrH * 0.5f), 2.8f * s,
                                                 colour(47, 179, 121, static_cast<int>(std::lround(pulseA * 255.0f))), 10);
                            char topLeftBuf[128];
                            if (plot.isCarrierOps && plot.carrierCount > 0) {
                                std::snprintf(topLeftBuf, sizeof topLeftBuf, "实时战术态势  ·  %d 艘航母编队", plot.carrierCount);
                            } else if (plot.isRefuelOps) {
                                std::snprintf(topLeftBuf, sizeof topLeftBuf, "实时战术态势  ·  双模空中加油编队");
                            } else if (plot.isRunwayOps) {
                                std::snprintf(topLeftBuf, sizeof topLeftBuf, "实时战术态势  ·  双跑道起降空域");
                            } else if (plot.blueCount > 0 && plot.redCount > 0) {
                                std::snprintf(topLeftBuf, sizeof topLeftBuf, "实时战术态势  ·  蓝方 %d  VS  红方 %d", plot.blueCount, plot.redCount);
                            } else {
                                std::snprintf(topLeftBuf, sizeof topLeftBuf, "实时战术态势  ·  %s", inspCat.labelZh.c_str());
                            }
                            drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(tx + 12.0f * s, ty), colInkTitle, topLeftBuf);

                            // Right: crisp chart scale bar + North indicator
                            char scBuf[32];
                            if (ringStepKm < 1.0f) std::snprintf(scBuf, sizeof scBuf, "%.0f m", ringStepKm * 1000.0f);
                            else std::snprintf(scBuf, sizeof scBuf, "%.0f km", ringStepKm);
                            const float scTxtW = calcSizedText(FontTier::Code, s, pxMeta, scBuf).x;
                            const float nTxtW = calcSizedText(FontTier::Code, s, pxMeta, "N").x;
                            const float barPx = std::clamp(ringR1, 42.0f * s, 92.0f * s);
                            const float nX = hdrLo.x + fullW - 18.0f * s - nTxtW;
                            drawSizedText(idl, FontTier::Code, s, pxMeta, ImVec2(nX, hdrLo.y + (chartHdrH - hMono) * 0.5f), colTacOrange, "N");
                            const float scX = nX - 16.0f * s - scTxtW;
                            drawSizedText(idl, FontTier::Code, s, pxMeta, ImVec2(scX, hdrLo.y + (chartHdrH - hMono) * 0.5f), colInkBody, scBuf);
                            const float barR = scX - 8.0f * s;
                            const float barL = barR - barPx;
                            const float barY = hdrLo.y + chartHdrH * 0.5f;
                            if (barL > tx + 240.0f * s) {
                                idl->AddLine(ImVec2(barL, barY), ImVec2(barR, barY), colInkDim, 1.15f);
                                idl->AddLine(ImVec2(barL, barY - 3.0f * s), ImVec2(barL, barY + 3.0f * s), colInkDim, 1.15f);
                                idl->AddLine(ImVec2(barR, barY - 3.0f * s), ImVec2(barR, barY + 3.0f * s), colInkDim, 1.15f);
                            }
                        }

                        // Map Canvas Body
                        idl->PushClipRect(pLo, pHi, true);
                        idl->AddRectFilled(pLo, pHi, colSeaBg);

                        // 1. Real regional vector coastlines & landmass (California / SF Bay & South China Sea)
                        drawTacticalCoastlines(idl, pLo, pHi, plot.originLat, plot.originLon,
                                               plot.centerEastKm, plot.centerNorthKm, pxPerKm,
                                               plotCenter, colLandFill, colSeaBg, colCoastLine, s);

                        // 2. Cartographic lat/lon graticule grid
                        const ImU32 gridCol = colour(168, 192, 218, 14);
                        for (int gi = 1; gi < 6; ++gi) {
                            const float gx = std::round(pLo.x + pW * static_cast<float>(gi) / 6.0f);
                            idl->AddLine(ImVec2(gx, pLo.y), ImVec2(gx, pHi.y), gridCol, 1.0f);
                        }
                        for (int gi = 1; gi < 4; ++gi) {
                            const float gy = std::round(pLo.y + pH * static_cast<float>(gi) / 4.0f);
                            idl->AddLine(ImVec2(pLo.x, gy), ImVec2(pHi.x, gy), gridCol, 1.0f);
                        }

                        // 3. Concentric 1px tactical range rings (CMO crisp thin circles, zero murkiness)
                        if (ringR1 >= 26.0f * s && ringR1 <= pW * 0.58f) {
                            idl->AddCircle(plotCenter, ringR1, colour(156, 178, 204, 34), 72, 1.0f);
                            char r1Buf[24];
                            if (ringStepKm < 1.0f) std::snprintf(r1Buf, sizeof r1Buf, "%.0fm", ringStepKm * 1000.0f);
                            else std::snprintf(r1Buf, sizeof r1Buf, "%.0fkm", ringStepKm);
                            const float r1W = calcSizedText(FontTier::Code, s, pxMeta * 0.88f, r1Buf).x;
                            const float r1Y = plotCenter.y - ringR1 - hMono * 0.45f;
                            if (r1Y > pLo.y + 6.0f * s) {
                                idl->AddRectFilled(ImVec2(plotCenter.x - r1W * 0.5f - 3.0f * s, r1Y),
                                                   ImVec2(plotCenter.x + r1W * 0.5f + 3.0f * s, r1Y + hMono * 0.9f),
                                                   colour(13, 18, 24, 210));
                                drawSizedText(idl, FontTier::Code, s, pxMeta * 0.88f,
                                              ImVec2(plotCenter.x - r1W * 0.5f, r1Y), colour(116, 134, 156, 200), r1Buf);
                            }
                        }
                        if (ringR2 >= 50.0f * s && ringR2 <= pW * 0.88f) {
                            drawDashedCircle(idl, plotCenter, ringR2, colour(156, 178, 204, 26), 1.0f, 56);
                        }

                        // Precompute live animated positions
                        constexpr float kDeg2Rad = 0.01745329252f;
                        const float glidePhase = std::fmod(nowT * 0.12f, 1.0f);
                        std::vector<ImVec2> entScreenPos(plot.entities.size());
                        ImVec2 blueCent(0.0f, 0.0f), redCent(0.0f, 0.0f);
                        int blueCentN = 0, redCentN = 0;

                        for (std::size_t ei = 0; ei < plot.entities.size(); ++ei) {
                            const auto& e = plot.entities[ei];
                            ImVec2 sp = kmToScreen(e.eastKm, e.northKm);
                            if (e.kind <= 3) {
                                const float rad = e.headingDeg * kDeg2Rad;
                                const float maxDriftPx = std::min(13.0f * s, std::max(4.0f * s, plot.isWvrMerge ? 9.0f * s : 11.0f * s));
                                const float drift = (glidePhase - 0.35f) * maxDriftPx;
                                sp.x += std::sin(rad) * drift;
                                sp.y -= std::cos(rad) * drift;
                                if (e.side == 0) { blueCent.x += sp.x; blueCent.y += sp.y; ++blueCentN; }
                                else if (e.side == 1) { redCent.x += sp.x; redCent.y += sp.y; ++redCentN; }
                            } else if (e.kind == 6) {
                                if (e.side == 0) { blueCent.x += sp.x; blueCent.y += sp.y; ++blueCentN; }
                                else if (e.side == 1) { redCent.x += sp.x; redCent.y += sp.y; ++redCentN; }
                            }
                            entScreenPos[ei] = sp;
                        }
                        if (blueCentN > 0) { blueCent.x /= static_cast<float>(blueCentN); blueCent.y /= static_cast<float>(blueCentN); }
                        if (redCentN > 0)  { redCent.x /= static_cast<float>(redCentN);   redCent.y /= static_cast<float>(redCentN); }

                        // 4. Crisp 1px Wireframe Sensor / WEZ Arcs (CMO / AFSIM clinical precision — NO cartoon filled flashlights!)
                        if (!plot.isCarrierOps && !plot.isRefuelOps && !plot.isRunwayOps) {
                            const float fConeR = std::clamp(pW * 0.14f, 44.0f * s, 82.0f * s);
                            const float halfCone = 0.42f;
                            for (std::size_t ei = 0; ei < plot.entities.size(); ++ei) {
                                const auto& e = plot.entities[ei];
                                if (e.kind != 0) continue;
                                const ImVec2 sp = entScreenPos[ei];
                                const float scAng = (e.headingDeg - 90.0f) * kDeg2Rad;
                                const ImU32 fArc  = (e.side == 1) ? colour(240, 78, 84, 72) : colour(56, 182, 255, 72);
                                const ImU32 fRay  = (e.side == 1) ? colour(240, 78, 84, 34) : colour(56, 182, 255, 34);
                                const ImVec2 c1(sp.x + std::cos(scAng - halfCone) * fConeR, sp.y + std::sin(scAng - halfCone) * fConeR);
                                const ImVec2 c2(sp.x + std::cos(scAng + halfCone) * fConeR, sp.y + std::sin(scAng + halfCone) * fConeR);
                                idl->AddLine(sp, c1, fRay, 1.0f);
                                idl->AddLine(sp, c2, fRay, 1.0f);
                                idl->PathClear();
                                idl->PathArcTo(sp, fConeR, scAng - halfCone, scAng + halfCone, 14);
                                idl->PathStroke(fArc, 1.0f, ImDrawFlags_None);
                            }
                        }

                        // Link-16 datalink mesh
                        if (plot.hasDatalink && !plot.isCarrierOps) {
                            std::vector<std::size_t> linkNodes;
                            for (std::size_t ei = 0; ei < plot.entities.size(); ++ei) {
                                if (plot.entities[ei].kind <= 3 && plot.entities[ei].side == 0) linkNodes.push_back(ei);
                            }
                            if (linkNodes.size() >= 2u) {
                                const std::size_t hub = linkNodes.front();
                                const ImVec2 hp = entScreenPos[hub];
                                for (std::size_t li = 1u; li < linkNodes.size(); ++li) {
                                    const ImVec2 tp = entScreenPos[linkNodes[li]];
                                    drawDashedLine(idl, hp, tp, colour(56, 182, 255, 64), 1.0f, 4.0f * s, 5.0f * s);
                                    const float pulse = std::fmod(nowT * 0.42f + static_cast<float>(li) * 0.27f, 1.0f);
                                    const ImVec2 dotP(hp.x + (tp.x - hp.x) * pulse, hp.y + (tp.y - hp.y) * pulse);
                                    idl->AddCircleFilled(dotP, 2.0f * s, colour(138, 212, 255, 190), 8);
                                }
                            }
                        }

                        // AWACS clinical 1px radar ring & sweep ray + EW dashed ECM strobe + Tanker track
                        for (std::size_t ei = 0; ei < plot.entities.size(); ++ei) {
                            const auto& e = plot.entities[ei];
                            const ImVec2 sp = entScreenPos[ei];
                            if (e.kind == 1) {
                                const float sweepR = std::min(pH * 0.42f, 128.0f * s);
                                const float ang = std::fmod(nowT * 0.85f, 6.2831853f);
                                drawDashedCircle(idl, sp, sweepR, colour(56, 182, 255, 62), 1.0f, 48);
                                idl->AddLine(sp, ImVec2(sp.x + std::cos(ang) * sweepR, sp.y + std::sin(ang) * sweepR),
                                             colour(96, 198, 255, 150), 1.15f);
                                // Subtle 6-slice thin trailing sweep fade
                                for (int si = 0; si < 6; ++si) {
                                    const float a0 = ang - 0.30f * (static_cast<float>(si) / 6.0f);
                                    const float a1 = ang - 0.30f * (static_cast<float>(si + 1) / 6.0f);
                                    const int aAlpha = static_cast<int>(std::lround((1.0f - static_cast<float>(si) / 6.0f) * 20.0f));
                                    idl->AddTriangleFilled(sp,
                                                           ImVec2(sp.x + std::cos(a0) * sweepR, sp.y + std::sin(a0) * sweepR),
                                                           ImVec2(sp.x + std::cos(a1) * sweepR, sp.y + std::sin(a1) * sweepR),
                                                           colour(56, 182, 255, aAlpha));
                                }
                            } else if (e.kind == 2 && redCentN > 0) {
                                const float dir = std::atan2(redCent.y - sp.y, redCent.x - sp.x);
                                const float coneR = std::min(pW * 0.34f, 138.0f * s);
                                const float halfSpread = 0.22f;
                                drawDashedLine(idl, sp, ImVec2(sp.x + std::cos(dir - halfSpread) * coneR, sp.y + std::sin(dir - halfSpread) * coneR),
                                               colour(228, 172, 64, 72), 1.0f, 4.0f * s, 5.0f * s);
                                drawDashedLine(idl, sp, ImVec2(sp.x + std::cos(dir + halfSpread) * coneR, sp.y + std::sin(dir + halfSpread) * coneR),
                                               colour(228, 172, 64, 72), 1.0f, 4.0f * s, 5.0f * s);
                                for (int ji = 0; ji < 3; ++ji) {
                                    const float ju = std::fmod(nowT * 0.40f + static_cast<float>(ji) * 0.33f, 1.0f);
                                    idl->PathClear();
                                    idl->PathArcTo(sp, 14.0f * s + ju * (coneR - 14.0f * s), dir - halfSpread, dir + halfSpread, 12);
                                    idl->PathStroke(colour(228, 172, 64, static_cast<int>(std::lround((1.0f - ju) * 105.0f))),
                                                    1.0f, ImDrawFlags_None);
                                }
                            } else if (e.kind == 3) {
                                const float rad = e.headingDeg * kDeg2Rad;
                                const float fx = std::sin(rad), fy = -std::cos(rad);
                                drawDashedLine(idl, ImVec2(sp.x - fx * 105.0f * s, sp.y - fy * 105.0f * s),
                                               ImVec2(sp.x + fx * 75.0f * s, sp.y + fy * 75.0f * s),
                                               colour(47, 179, 121, 90), 1.0f, 5.0f * s, 5.0f * s);
                            } else if (e.kind == 6) {
                                const float samR = std::clamp(pH * 0.30f, 36.0f * s, 96.0f * s);
                                const ImU32 sRing = (e.side == 1) ? colour(240, 78, 84, 72) : colour(56, 182, 255, 72);
                                drawDashedCircle(idl, sp, samR, sRing, 1.0f, 32);
                                const float ang = std::fmod(nowT * 0.72f + static_cast<float>(ei) * 1.1f, 6.2831853f);
                                idl->AddLine(sp, ImVec2(sp.x + std::cos(ang) * samR, sp.y + std::sin(ang) * samR),
                                             (e.side == 1) ? colour(240, 78, 84, 130) : colour(96, 198, 255, 130), 1.05f);
                            }
                        }

                        if (plot.isWvrMerge && blueCentN > 0 && redCentN > 0) {
                            const float arcR = std::clamp(std::hypot(redCent.x - blueCent.x, redCent.y - blueCent.y) * 0.36f,
                                                          26.0f * s, 72.0f * s);
                            idl->PathClear();
                            idl->PathArcTo(ImVec2(plotCenter.x, plotCenter.y - arcR * 0.55f), arcR, 0.35f, 2.75f, 24);
                            idl->PathStroke(colour(56, 182, 255, 68), 1.0f, ImDrawFlags_None);
                            idl->PathClear();
                            idl->PathArcTo(ImVec2(plotCenter.x, plotCenter.y + arcR * 0.55f), arcR, 3.48f, 5.90f, 24);
                            idl->PathStroke(colour(240, 78, 84, 68), 1.0f, ImDrawFlags_None);
                        }

                        // Opposing force dashed range line + crisp amber distance readout
                        if (blueCentN > 0 && redCentN > 0 && plot.separationKm > 0.1f) {
                            drawDashedLine(idl, blueCent, redCent, colour(255, 255, 255, 48), 1.0f, 5.0f * s, 5.0f * s);
                            char sepBuf[48];
                            if (plot.sepMaxKm > plot.sepMinKm + 0.5f) {
                                std::snprintf(sepBuf, sizeof sepBuf, "%.0f-%.0f km", plot.sepMinKm, plot.sepMaxKm);
                            } else if (plot.separationKm < 10.0f) {
                                std::snprintf(sepBuf, sizeof sepBuf, "%.1f km", plot.separationKm);
                            } else {
                                std::snprintf(sepBuf, sizeof sepBuf, "%.0f km", plot.separationKm);
                            }
                            const ImVec2 sSz = calcSizedText(FontTier::Code, s, pxMeta, sepBuf);
                            const ImVec2 mid((blueCent.x + redCent.x) * 0.5f, (blueCent.y + redCent.y) * 0.5f);
                            idl->AddRectFilled(ImVec2(mid.x - sSz.x * 0.5f - 6.0f * s, mid.y - sSz.y * 0.5f - 2.0f * s),
                                               ImVec2(mid.x + sSz.x * 0.5f + 6.0f * s, mid.y + sSz.y * 0.5f + 2.0f * s),
                                               colour(13, 18, 24, 236));
                            idl->AddRect(ImVec2(mid.x - sSz.x * 0.5f - 6.0f * s, mid.y - sSz.y * 0.5f - 2.0f * s),
                                         ImVec2(mid.x + sSz.x * 0.5f + 6.0f * s, mid.y + sSz.y * 0.5f + 2.0f * s),
                                         colour(228, 172, 64, 90), 0.0f, 1.0f, ImDrawFlags_None);
                            drawSizedText(idl, FontTier::Code, s, pxMeta,
                                          ImVec2(mid.x - sSz.x * 0.5f, mid.y - sSz.y * 0.5f), colWarnAmber, sepBuf);
                        }

                        // 5. Render Runways, Carriers, and MIL-STD-2525D Air Units + compact CMO data blocks
                        std::vector<ImVec4> placedLabels;
                        if (blueCentN > 0 && redCentN > 0 && plot.separationKm > 0.1f) {
                            const ImVec2 mid((blueCent.x + redCent.x) * 0.5f, (blueCent.y + redCent.y) * 0.5f);
                            placedLabels.push_back(ImVec4(mid.x - 46.0f * s, mid.y - 18.0f * s, mid.x + 46.0f * s, mid.y + 18.0f * s));
                        }

                        auto tryPlaceDataBlock = [&](ImVec2 anchor, const std::string& text, ImU32 col, int preferSide) {
                            if (text.empty()) return;
                            const ImVec2 sz = calcSizedText(FontTier::Code, s, pxMeta, text.c_str());
                            const float offX = 16.0f * s;
                            const float offY = 14.0f * s;
                            ImVec2 cands[6];
                            if (preferSide == 0) {
                                cands[0] = ImVec2(anchor.x - offX - sz.x, anchor.y - sz.y * 0.5f);
                                cands[1] = ImVec2(anchor.x - sz.x * 0.5f, anchor.y - offY - sz.y);
                                cands[2] = ImVec2(anchor.x - sz.x * 0.5f, anchor.y + offY);
                                cands[3] = ImVec2(anchor.x + offX, anchor.y - sz.y * 0.5f);
                                cands[4] = ImVec2(anchor.x - offX - sz.x, anchor.y - offY - sz.y);
                                cands[5] = ImVec2(anchor.x - offX - sz.x, anchor.y + offY);
                            } else {
                                cands[0] = ImVec2(anchor.x + offX, anchor.y - sz.y * 0.5f);
                                cands[1] = ImVec2(anchor.x - sz.x * 0.5f, anchor.y - offY - sz.y);
                                cands[2] = ImVec2(anchor.x - sz.x * 0.5f, anchor.y + offY);
                                cands[3] = ImVec2(anchor.x - offX - sz.x, anchor.y - sz.y * 0.5f);
                                cands[4] = ImVec2(anchor.x + offX, anchor.y - offY - sz.y);
                                cands[5] = ImVec2(anchor.x + offX, anchor.y + offY);
                            }
                            const float pad = 4.0f * s;
                            for (const ImVec2& c : cands) {
                                if (c.x < pLo.x + 10.0f * s || c.x + sz.x > pHi.x - 10.0f * s) continue;
                                if (c.y < pLo.y + 8.0f * s || c.y + sz.y > pHi.y - 8.0f * s) continue;
                                const ImVec4 r(c.x - pad, c.y - pad, c.x + sz.x + pad, c.y + sz.y + pad);
                                bool collides = false;
                                for (const ImVec4& o : placedLabels) {
                                    if (!(r.z <= o.x || r.x >= o.z || r.w <= o.y || r.y >= o.w)) {
                                        collides = true;
                                        break;
                                    }
                                }
                                if (!collides) {
                                    placedLabels.push_back(r);
                                    const ImVec2 edgePt(std::clamp(anchor.x, c.x, c.x + sz.x),
                                                        std::clamp(anchor.y, c.y, c.y + sz.y));
                                    idl->AddLine(anchor, edgePt, (col & 0x00FFFFFFu) | (86u << 24), 1.0f);
                                    idl->AddRectFilled(ImVec2(c.x - 3.0f * s, c.y - 1.0f),
                                                       ImVec2(c.x + sz.x + 3.0f * s, c.y + sz.y + 1.0f),
                                                       colour(13, 18, 24, 200));
                                    drawSizedText(idl, FontTier::Code, s, pxMeta, c, col, text.c_str());
                                    return;
                                }
                            }
                        };

                        for (std::size_t ei = 0; ei < plot.entities.size(); ++ei) {
                            const auto& e = plot.entities[ei];
                            const ImVec2 sp = entScreenPos[ei];
                            if (e.kind == 5) {
                                const float lenPx = std::clamp(e.lengthKm * pxPerKm, 78.0f * s, pW * 0.48f);
                                drawTacticalRunwayStrip(idl, sp, e.headingDeg, lenPx, 9.5f * s, s);
                                tryPlaceDataBlock(sp, e.label, colWarnAmber, 1);
                            } else if (e.kind == 4) {
                                const ImU32 cCol = (e.side == 1) ? colHostileRed : colFriendBlue;
                                const float deckPx = std::clamp(e.lengthKm * pxPerKm, 30.0f * s, 58.0f * s);
                                drawTacticalCarrierUnit(idl, sp, e.headingDeg, deckPx, cCol, nowT, s);
                                tryPlaceDataBlock(sp, e.label, (e.side == 1) ? colour(252, 152, 158, 255) : colour(156, 214, 255, 255), e.side);
                            } else if (e.kind == 6) {
                                const ImU32 sCol = (e.side == 1) ? colHostileRed : colFriendBlue;
                                drawMil2525SamUnit(idl, sp, 8.6f * s, e.side, sCol, s);
                                tryPlaceDataBlock(sp, e.label, (e.side == 1) ? colour(252, 152, 158, 255) : colour(156, 214, 255, 255), e.side);
                            }
                        }

                        for (std::size_t ei = 0; ei < plot.entities.size(); ++ei) {
                            const auto& e = plot.entities[ei];
                            if (e.kind > 3) continue;
                            const ImVec2 sp = entScreenPos[ei];
                            const ImU32 uCol = (e.kind == 3) ? colReadyGreen
                                             : (e.kind == 2) ? colWarnAmber
                                             : (e.side == 1) ? colHostileRed
                                                             : colFriendBlue;
                            const float rad = e.headingDeg * kDeg2Rad;
                            const float fx = std::sin(rad), fy = -std::cos(rad);
                            const float vecLen = std::clamp((e.speedMs / 240.0f) * 24.0f * s, 14.0f * s, 32.0f * s);
                            // Crisp heading/velocity leader projecting out from MIL-STD-2525 datum
                            idl->AddLine(sp, ImVec2(sp.x + fx * vecLen, sp.y + fy * vecLen), uCol, std::max(1.2f, 1.3f * s));
                            const float uSz = (e.kind == 1 || e.kind == 3) ? (9.0f * s) : (7.8f * s);
                            drawMil2525AirUnit(idl, sp, e.headingDeg, uSz, e.kind, e.side, uCol, s);

                            // Compact CMO tag: "F-22A 12k" when altitude > 500m
                            std::string tagTxt = e.label;
                            if (e.altM >= 500.0f) {
                                char altB[20];
                                std::snprintf(altB, sizeof altB, " %.0fk", e.altM * 0.001f);
                                tagTxt += altB;
                            }
                            const ImU32 lblCol = (e.kind == 3) ? colour(142, 226, 190, 245)
                                               : (e.kind == 2) ? colour(242, 202, 122, 245)
                                               : (e.side == 1) ? colour(252, 152, 158, 245)
                                                               : colour(156, 214, 255, 245);
                            tryPlaceDataBlock(sp, tagTxt, lblCol, e.side);
                        }

                        if (plot.entities.empty()) {
                            const float swR = std::min(safeW, safeH) * 0.36f;
                            const float ang = std::fmod(nowT * 0.9f, 6.2831853f);
                            idl->AddLine(plotCenter, ImVec2(plotCenter.x + std::cos(ang) * swR, plotCenter.y + std::sin(ang) * swR),
                                         colour(56, 182, 255, 120), 1.15f);
                            const char* waitLbl = "等待脚本实体部署";
                            const ImVec2 wSz = calcSizedText(FontTier::Micro, s, pxMeta, waitLbl);
                            drawSizedText(idl, FontTier::Micro, s, pxMeta,
                                          ImVec2(plotCenter.x - wSz.x * 0.5f, plotCenter.y + 16.0f * s), colInkDim, waitLbl);
                        }

                        idl->PopClipRect();

                        // Bottom Chart Status Bar (continuous 1px top & bottom rules)
                        idl->AddRectFilled(ImVec2(pLo.x, pHi.y), ftrHi, colRecessWell);
                        idl->AddLine(ImVec2(pLo.x, pHi.y), ImVec2(pHi.x, pHi.y), colRuleMain, 1.0f);
                        idl->AddLine(ImVec2(pLo.x, ftrHi.y), ImVec2(pHi.x, ftrHi.y), colRuleMain, 1.0f);
                        {
                            const int wCodeT = weatherPresetFromCode(insp->weather);
                            char blBuf[112];
                            std::snprintf(blBuf, sizeof blBuf, "%s   ·   %sL   ·   %s / %d级海况",
                                          formatLatLonZh(insp->originLatDeg, insp->originLonDeg).c_str(),
                                          formatSolarClock(insp->localSolarHour).c_str(),
                                          wCodeT >= 0 ? weatherPresetLabelZh(wCodeT) : "场景默认",
                                          std::clamp(insp->seaState, 0, 6));
                            const float by = pHi.y + (chartFtrH - hMeta) * 0.5f;
                            drawSizedText(idl, FontTier::Code, s, pxMeta, ImVec2(pLo.x + 18.0f * s, by), colInkBody, blBuf);

                            const char* brTxt = plot.isRandomized ? "随机初始态势" : "地理实景映射";
                            const float brW = calcSizedText(FontTier::Micro, s, pxMeta, brTxt).x;
                            drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(pHi.x - 18.0f * s - brW, by), colInkDim, brTxt);
                        }

                        ImGui::SetCursorScreenPos(ImVec2(hdrLo.x + padX, ftrHi.y + 22.0f * s));
                    }

                    // ---------------------------------------------------------
                    // B. ACHROMATIC CARBON MISSION BRIEFING (TACTICAL OS + CMO + Nexora)
                    // ---------------------------------------------------------
                    {
                        const ImVec2 eb = ImGui::GetCursorScreenPos();
                        char mTag[32];
                        std::snprintf(mTag, sizeof mTag, "MISSION %02d", inspRank);
                        drawSizedText(idl, FontTier::Code, s, pxMeta, eb, colTacOrange, mTag);
                        const float mW = calcSizedText(FontTier::Code, s, pxMeta, mTag).x;
                        const std::string catPart = "   ·   " + inspCat.labelZh;
                        drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(eb.x + mW, eb.y), colInkBody, catPart.c_str());
                        const float cW = calcSizedText(FontTier::Micro, s, pxMeta, catPart.c_str()).x;
                        const std::string idPart = "   ·   " + insp->id;
                        drawSizedText(idl, FontTier::Code, s, pxMeta, ImVec2(eb.x + mW + cW, eb.y), colInkDim, idPart.c_str());

                        if (insp->isRunningLive) {
                            const char* runLbl = "实时运行中";
                            const float rw = calcSizedText(FontTier::Micro, s, pxMeta, runLbl).x;
                            const float rx = eb.x + icw - rw;
                            idl->AddCircleFilled(ImVec2(rx - 9.0f * s, eb.y + hMeta * 0.5f), 3.0f * s, colReadyGreen, 10);
                            drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(rx, eb.y), colReadyGreen, runLbl);
                        }
                        ImGui::SetCursorScreenPos(ImVec2(eb.x, eb.y + hMeta + 8.0f * s));
                    }

                    // Bold 24px Mission Title with crisp 2.5px vertical Tactical Orange prefix bar
                    {
                        const ImVec2 tp = ImGui::GetCursorScreenPos();
                        const ImVec2 tSz = calcSizedText(FontTier::Title, s, pxHero, title.c_str(), icw - 14.0f * s);
                        const float clampedH = std::min(tSz.y, hHero * 2.15f);
                        idl->AddRectFilled(ImVec2(tp.x, tp.y + 3.0f * s),
                                           ImVec2(tp.x + std::round(3.0f * s), tp.y + clampedH - 3.0f * s), colTacOrange);
                        idl->PushClipRect(ImVec2(tp.x + 12.0f * s, tp.y), ImVec2(tp.x + icw, tp.y + clampedH + 2.0f), true);
                        drawSizedText(idl, FontTier::Title, s, pxHero, ImVec2(tp.x + 12.0f * s, tp.y), colInkHero, title.c_str(), icw - 14.0f * s);
                        idl->PopClipRect();
                        ImGui::SetCursorScreenPos(ImVec2(tp.x, tp.y + clampedH + 10.0f * s));
                    }

                    if (!insp->description.empty()) {
                        const ImVec2 dp = ImGui::GetCursorScreenPos();
                        const ImVec2 dSz = calcSizedText(FontTier::Body, s, pxBody, insp->description.c_str(), icw);
                        const float clampedH = std::min(dSz.y, hBody * 3.15f);
                        idl->PushClipRect(dp, ImVec2(dp.x + icw, dp.y + clampedH + 2.0f), true);
                        drawSizedText(idl, FontTier::Body, s, pxBody, dp, colInkBody, insp->description.c_str(), icw);
                        idl->PopClipRect();
                        ImGui::SetCursorScreenPos(ImVec2(dp.x, dp.y + clampedH + 16.0f * s));
                    }

                    // CMO / Nexora Recessed Sharp-Corner Parameter Block (0px hardware geometry, 1px hairline perimeter)
                    {
                        const ImVec2 g0 = ImGui::GetCursorScreenPos();
                        const int wCodeG = weatherPresetFromCode(insp->weather);
                        char wxBuf[64];
                        std::snprintf(wxBuf, sizeof wxBuf, "%s · %d级", wCodeG >= 0 ? weatherPresetLabelZh(wCodeG) : "默认",
                                      std::clamp(insp->seaState, 0, 6));
                        const double hr = std::fmod(std::max(0.0, insp->localSolarHour) + 24.0, 24.0);
                        const bool isDay = hr >= 6.0 && hr < 18.5;
                        const char* statLabels[4] = {"推演时长", "战场坐标", "当地时间", "气象海况"};
                        const std::string statValues[4] = {
                            formatDurationZh(parseScenarioDurationS(*insp)),
                            formatLatLonZh(insp->originLatDeg, insp->originLonDeg),
                            formatSolarClock(insp->localSolarHour) + (isDay ? " 昼" : " 夜"),
                            wxBuf};

                        const bool fourCol = (icw >= 540.0f * s);
                        const float rowStepH = std::round(hMeta + hBody + 22.0f * s);
                        const float stripH = fourCol ? rowStepH : (rowStepH * 2.0f);
                        idl->AddRectFilled(g0, ImVec2(g0.x + icw, g0.y + stripH), colRecessWell);
                        idl->AddRect(g0, ImVec2(g0.x + icw, g0.y + stripH), colRuleBox, 0.0f, 1.0f, ImDrawFlags_None);

                        if (fourCol) {
                            const float colW = icw * 0.25f;
                            for (int k = 0; k < 4; ++k) {
                                const float cx = g0.x + static_cast<float>(k) * colW;
                                const float tx = cx + 14.0f * s;
                                const float tw = std::max(30.0f, colW - 22.0f * s);
                                drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(tx, g0.y + 9.0f * s), colInkDim, statLabels[k]);
                                drawSizedText(idl, FontTier::Body, s, pxBody, ImVec2(tx, g0.y + 11.0f * s + hMeta), colInkTitle,
                                              truncateSizedUtf8(FontTier::Body, s, pxBody, statValues[k], tw).c_str());
                            }
                        } else {
                            const float colW = icw * 0.5f;
                            idl->AddLine(ImVec2(g0.x, g0.y + rowStepH), ImVec2(g0.x + icw, g0.y + rowStepH), colRuleMain, 1.0f);
                            for (int k = 0; k < 4; ++k) {
                                const float cx = g0.x + static_cast<float>(k % 2) * colW;
                                const float cy0 = g0.y + static_cast<float>(k / 2) * rowStepH;
                                const float tx = cx + 14.0f * s;
                                const float tw = std::max(30.0f, colW - 22.0f * s);
                                drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(tx, cy0 + 9.0f * s), colInkDim, statLabels[k]);
                                drawSizedText(idl, FontTier::Body, s, pxBody, ImVec2(tx, cy0 + 11.0f * s + hMeta), colInkTitle,
                                              truncateSizedUtf8(FontTier::Body, s, pxBody, statValues[k], tw).c_str());
                            }
                        }
                        ImGui::SetCursorScreenPos(ImVec2(g0.x, g0.y + stripH + 18.0f * s));
                    }

                    // ---------------------------------------------------------
                    // C. TACTICAL OS 45°-CHAMFERED LAUNCH DECK
                    // ---------------------------------------------------------
                    {
                        const float btnH = std::round(42.0f * s);
                        const float gap = std::round(8.0f * s);
                        const float chamfer = std::round(9.0f * s);
                        const ImVec2 row0 = ImGui::GetCursorScreenPos();

                        const float sideBtnW = std::round(std::clamp(icw * 0.21f, 100.0f * s, 200.0f * s));
                        const float runW = std::max(120.0f * s, icw - sideBtnW * 2.0f - gap * 2.0f);

                        // Primary Deploy CTA: 45-degree chamfered hardware geometry in Tactical Amber-Orange
                        ImGui::SetCursorScreenPos(row0);
                        const bool runClicked = ImGui::InvisibleButton("##p2_insp_run", ImVec2(runW, btnH));
                        const bool runHov = ImGui::IsItemHovered();
                        const bool runAct = ImGui::IsItemActive();
                        const ImU32 runBg = runAct ? colTacOrgAct : (runHov ? colTacOrgHov : colTacOrange);
                        drawChamferRectFilled(idl, row0, ImVec2(row0.x + runW, row0.y + btnH), chamfer, runBg);
                        const char* runLbl = "启动实时推演";
                        const float pxCta = std::round(18.5f * s);
                        const ImVec2 rlSz = calcSizedText(FontTier::CardTitle, s, pxCta, runLbl);
                        const float rStartX = row0.x + std::max(10.0f * s, (runW - (14.0f * s + rlSz.x)) * 0.5f);
                        drawPlayTriangle(idl, rStartX, row0.y + btnH * 0.5f, 6.4f * s, 7.8f * s, colour(255, 255, 255, 255));
                        drawSizedText(idl, FontTier::CardTitle, s, pxCta,
                                      ImVec2(rStartX + 14.0f * s, row0.y + (btnH - rlSz.y) * 0.5f), colour(255, 255, 255, 255), runLbl);
                        if (runClicked) {
                            confirmDeleteId_.clear();
                            openProjectAction(insp->id, false, true, {}, true);
                        }

                        // [分屏编辑] sharp 0px armor-grey hardware button
                        const ImVec2 spLo(row0.x + runW + gap, row0.y);
                        ImGui::SetCursorScreenPos(spLo);
                        const bool splitClicked = ImGui::InvisibleButton("##p2_insp_split", ImVec2(sideBtnW, btnH));
                        const bool splitHov = ImGui::IsItemHovered();
                        idl->AddRectFilled(spLo, ImVec2(spLo.x + sideBtnW, spLo.y + btnH), splitHov ? colArmorHov : colArmorBtn);
                        idl->AddRect(spLo, ImVec2(spLo.x + sideBtnW, spLo.y + btnH), colRuleBox, 0.0f, 1.0f, ImDrawFlags_None);
                        const ImVec2 spSz = calcSizedText(FontTier::Body, s, pxBody, "分屏编辑");
                        const float spStartX = spLo.x + std::max(6.0f * s, (sideBtnW - (14.0f * s + spSz.x)) * 0.5f);
                        drawCodeBracketsIcon(idl, spStartX + 4.4f * s, spLo.y + btnH * 0.5f, 4.4f * s,
                                             splitHov ? colInkHero : colInkBody, s);
                        drawSizedText(idl, FontTier::Body, s, pxBody,
                                      ImVec2(spStartX + 14.0f * s, spLo.y + (btnH - spSz.y) * 0.5f),
                                      splitHov ? colInkHero : colInkTitle, "分屏编辑");
                        if (splitClicked) {
                            confirmDeleteId_.clear();
                            editorStandaloneOpen_ = false;
                            openProjectAction(insp->id, true, false);
                        }

                        // [独立窗口] sharp 0px armor-grey hardware button
                        const ImVec2 stLo(spLo.x + sideBtnW + gap, row0.y);
                        ImGui::SetCursorScreenPos(stLo);
                        const bool stClicked = ImGui::InvisibleButton("##p2_insp_standalone", ImVec2(sideBtnW, btnH));
                        const bool stHov = ImGui::IsItemHovered();
                        idl->AddRectFilled(stLo, ImVec2(stLo.x + sideBtnW, stLo.y + btnH), stHov ? colArmorHov : colArmorBtn);
                        idl->AddRect(stLo, ImVec2(stLo.x + sideBtnW, stLo.y + btnH), colRuleBox, 0.0f, 1.0f, ImDrawFlags_None);
                        const ImVec2 stSz = calcSizedText(FontTier::Body, s, pxBody, "独立窗口");
                        const float stStartX = stLo.x + std::max(6.0f * s, (sideBtnW - (14.0f * s + stSz.x)) * 0.5f);
                        drawDetachWindowIcon(idl, stStartX + 4.4f * s, stLo.y + btnH * 0.5f, 4.5f * s,
                                             stHov ? colTacOrange : colInkBody, s);
                        drawSizedText(idl, FontTier::Body, s, pxBody,
                                      ImVec2(stStartX + 14.0f * s, stLo.y + (btnH - stSz.y) * 0.5f),
                                      stHov ? colInkHero : colInkTitle, "独立窗口");
                        if (stHov) ImGui::SetTooltip("在可自由拖拽/缩放/最大化的独立窗口中编辑代码（无需先启动 3-D 推演）");
                        if (stClicked) {
                            confirmDeleteId_.clear();
                            if (editorLoadedScenarioId_ != insp->id) {
                                loadSelectedCodeIntoEditor(insp);
                            }
                            editorStandaloneScenarioId_ = insp->id;
                            editorStandaloneOpen_ = true;
                            editorStandaloneBringToFront_ = true;
                            controls_->leftActivityTab.store(0, std::memory_order_relaxed);
                        }

                        // Row 2: Neutral monochrome ghost utilities + inline record toggle & seed input
                        const float utilY = row0.y + btnH + 10.0f * s;
                        const float utilH = std::round(30.0f * s);
                        const float utilCy = utilY + utilH * 0.5f;
                        const bool confirmingDel = (confirmDeleteId_ == insp->id);
                        float ux = row0.x;

                        auto drawGhostUtil = [&](const char* id, const char* lbl, int iconKind, bool danger, const char* tip) -> bool {
                            const float txtW = (lbl && lbl[0]) ? calcSizedText(FontTier::Micro, s, pxMeta, lbl).x : 0.0f;
                            const float icoW = (iconKind > 0) ? 13.0f * s : 0.0f;
                            const float bw = (lbl && lbl[0]) ? std::round(txtW + icoW + 12.0f * s) : std::round(26.0f * s);
                            ImGui::SetCursorScreenPos(ImVec2(ux, utilY));
                            const bool clk = ImGui::InvisibleButton(id, ImVec2(bw, utilH));
                            const bool hv = ImGui::IsItemHovered();
                            if (danger) {
                                idl->AddRectFilled(ImVec2(ux, utilY), ImVec2(ux + bw, utilY + utilH),
                                                   hv ? colour(198, 52, 60, 255) : colour(152, 36, 44, 255));
                            } else if (hv) {
                                idl->AddRectFilled(ImVec2(ux, utilY), ImVec2(ux + bw, utilY + utilH), colGhostHov);
                            }
                            const ImU32 fg = danger ? colInkHero : (hv ? (iconKind == 3 ? colHostileRed : colInkHero) : colInkBody);
                            if (!lbl || !lbl[0]) {
                                drawGearGlyphIcon(idl, ux + bw * 0.5f, utilCy, 4.7f * s, hv ? colInkHero : colInkBody, s);
                            } else {
                                const float sx = ux + 6.0f * s;
                                if (iconKind == 1) drawExternalArrowIcon(idl, sx + 4.0f * s, utilCy, 3.9f * s, fg, s);
                                else if (iconKind == 2) drawCloneIcon(idl, sx + 4.0f * s, utilCy, 4.0f * s, fg, s);
                                else if (iconKind == 3) drawTrashIcon(idl, sx + 4.0f * s, utilCy, 4.0f * s, fg, s);
                                else if (iconKind == 4) drawExportIcon(idl, sx + 4.0f * s, utilCy, 4.0f * s, fg, s);
                                drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(sx + icoW, utilCy - hMeta * 0.5f), fg, lbl);
                            }
                            if (hv && tip && tip[0]) ImGui::SetTooltip("%s", tip);
                            ux += bw + 4.0f * s;
                            return clk;
                        };

                        std::string extTip = extEditorPath_.empty()
                            ? "在外部编辑器中打开项目目录（当前：自动检测）"
                            : ("在外部编辑器中打开项目目录（当前：" + extEditorPath_ + "）");
                        if (drawGhostUtil("##p2_insp_ext", "外部编辑", 1, false, extTip.c_str())) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::OpenProjectExternalDir;
                            act.scenarioId = insp->id;
                            act.relFilePath = resolveEntryFileName(*insp);
                            act.editorLine = 1;
                            queueAction(std::move(act));
                        }
                        if (drawGhostUtil("##p2_insp_ext_cfg", "", 0, false, "配置外部代码编辑器路径与启动参数")) {
                            std::snprintf(extEditorPathBuf_, sizeof extEditorPathBuf_, "%s", extEditorPath_.c_str());
                            std::snprintf(extEditorArgsBuf_, sizeof extEditorArgsBuf_, "%s", extEditorArgs_.c_str());
                            extEditorStatusMsg_.clear();
                            extEditorModalOpen_ = true;
                        }
                        if (drawGhostUtil("##p2_insp_clone", "克隆", 2, false, "复制该场景项目为独立副本")) {
                            confirmDeleteId_.clear();
                            const std::string cloneId = makeUniqueScenarioId(insp->id + "_copy");
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::CloneScenario;
                            act.scenarioId = insp->id;
                            act.newScenarioId = cloneId;
                            act.pythonCode = insp->pythonCode;
                            queueAction(std::move(act));
                        }
                        if (drawGhostUtil("##p2_insp_export", "导出", 4, false, "将当前场景导出为可分享的 .fsimscene 场景包")) {
                            confirmDeleteId_.clear();
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::ExportScenario;
                            act.scenarioId = insp->id;
                            queueAction(std::move(act));
                        }
                        if (confirmingDel) {
                            if (drawGhostUtil("##p2_insp_del_ok", "确认删除", 0, true, nullptr)) {
                                WorkbenchAction act{};
                                act.kind = WorkbenchAction::Kind::DeleteScenario;
                                act.scenarioId = insp->id;
                                queueAction(std::move(act));
                                confirmDeleteId_.clear();
                            }
                            if (drawGhostUtil("##p2_insp_del_no", "取消", 0, false, nullptr)) {
                                confirmDeleteId_.clear();
                            }
                        } else if (drawGhostUtil("##p2_insp_del", "删除", 3, false, "删除该场景及其所有衍生回放")) {
                            confirmDeleteId_ = insp->id;
                        }

                        const char* recLbl = "录制回放";
                        const float recTxtW = calcSizedText(FontTier::Micro, s, pxMeta, recLbl).x;
                        const float swW = std::round(30.0f * s);
                        const float swH = std::round(16.0f * s);
                        const float seedLblW = calcSizedText(FontTier::Micro, s, pxMeta, "种子").x;
                        const float seedBoxW = std::round(60.0f * s);
                        const float optTotalW = swW + 8.0f * s + recTxtW + 16.0f * s + seedLblW + 6.0f * s + seedBoxW;
                        const bool inlineOpts = (row0.x + icw - optTotalW >= ux + 8.0f * s);
                        const float optY = inlineOpts ? utilY : (utilY + utilH + 6.0f * s);
                        const float optCy = optY + utilH * 0.5f;
                        const float optStartX = inlineOpts ? (row0.x + icw - optTotalW) : row0.x;

                        drawModernToggleSwitch(idl, "##p2_insp_rec_sw", ImVec2(optStartX, optCy - swH * 0.5f), s * 0.85f, recordDerivedReplay_);
                        drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(optStartX + swW + 6.0f * s, optCy - hMeta * 0.5f),
                                      recordDerivedReplay_ ? colInkHero : colInkBody, recLbl);

                        const float sdLblX = optStartX + swW + 6.0f * s + recTxtW + 16.0f * s;
                        drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(sdLblX, optCy - hMeta * 0.5f), colInkDim, "种子");
                        const float sdInX = sdLblX + seedLblW + 6.0f * s;
                        const float sdPadY = std::max(1.0f * s, std::round((utilH - calcTierText(FontTier::Body, s, "A").y) * 0.5f));
                        ImGui::SetCursorScreenPos(ImVec2(sdInX, optY));
                        ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
                        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(4.0f * s, sdPadY));
                        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
                        ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                        ImGui::SetNextItemWidth(seedBoxW);
                        ImGui::InputTextWithHint("##p2_insp_seed", "自动", seedBuf_, sizeof(seedBuf_),
                                                 ImGuiInputTextFlags_CharsDecimal);
                        const bool sdFoc = ImGui::IsItemActive();
                        ImGui::PopStyleColor(1);
                        ImGui::PopStyleVar(3);
                        idl->AddLine(ImVec2(sdInX, optY + utilH - 2.0f), ImVec2(sdInX + seedBoxW, optY + utilH - 2.0f),
                                     sdFoc ? colTacOrange : colRuleBox, sdFoc ? 1.5f : 1.0f);

                        ImGui::SetCursorScreenPos(ImVec2(row0.x, optY + utilH + 16.0f * s));
                    }

                    // ---------------------------------------------------------
                    // D. FLUSH PROJECT FILES & DERIVED REPLAYS
                    // ---------------------------------------------------------
                    {
                        const std::string entryName = resolveEntryFileName(*insp);
                        const auto files = sortedProjectFileList(*insp);
                        const ImVec2 f0 = ImGui::GetCursorScreenPos();
                        const float hdrH = std::round(30.0f * s);
                        const float fRowH = std::round(32.0f * s);

                        idl->AddLine(f0, ImVec2(f0.x + icw, f0.y), colRuleMain, 1.0f);
                        char fHdr[64];
                        std::snprintf(fHdr, sizeof fHdr, "目录文件  %zu", files.size());
                        drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(f0.x, f0.y + (hdrH - hMeta) * 0.5f + 2.0f * s), colInkDim, fHdr);
                        {
                            const float hdrTxtW = calcSizedText(FontTier::Micro, s, pxMeta, fHdr).x;
                            const float pathMaxW = icw - hdrTxtW - 18.0f * s;
                            if (pathMaxW > 60.0f * s) {
                                const std::string pathTrim = truncateSizedUtf8(FontTier::Code, s, pxMeta, dirLabel, pathMaxW);
                                const float pw = calcSizedText(FontTier::Code, s, pxMeta, pathTrim.c_str()).x;
                                drawSizedText(idl, FontTier::Code, s, pxMeta,
                                              ImVec2(f0.x + icw - pw, f0.y + (hdrH - hMono) * 0.5f + 2.0f * s),
                                              colour(96, 104, 116, 255), pathTrim.c_str());
                            }
                        }

                        float fy = f0.y + hdrH + 4.0f * s;
                        for (std::size_t fi = 0; fi < files.size(); ++fi) {
                            const auto& fn = files[fi];
                            const bool isEntry = (fn == entryName);
                            const ImVec2 rLo(f0.x - 8.0f * s, fy);
                            const ImVec2 rHi(f0.x + icw + 8.0f * s, fy + fRowH);

                            ImGui::PushID(fn.c_str());
                            ImGui::SetCursorScreenPos(rLo);
                            const bool fClicked = ImGui::InvisibleButton("##p2_insp_file", ImVec2(rHi.x - rLo.x, fRowH));
                            const bool fHov = ImGui::IsItemHovered();
                            if (fHov) idl->AddRectFilled(rLo, rHi, colGhostHov);

                            drawFileTypeIcon(idl, f0.x + 7.0f * s, fy + fRowH * 0.5f, 6.8f * s, fn, s);
                            const float entryW = isEntry ? (calcSizedText(FontTier::Micro, s, pxMeta, "入口").x + 12.0f * s) : 0.0f;
                            const float nameX = f0.x + 22.0f * s;
                            const float nameMaxW = std::max(40.0f, f0.x + icw - entryW - nameX);
                            drawSizedText(idl, FontTier::Body, s, pxBody, ImVec2(nameX, fy + (fRowH - hBody) * 0.5f),
                                          fHov ? colInkHero : colInkTitle,
                                          truncateSizedUtf8(FontTier::Body, s, pxBody, fn, nameMaxW).c_str());
                            if (isEntry) {
                                const float ew = calcSizedText(FontTier::Micro, s, pxMeta, "入口").x;
                                drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(f0.x + icw - ew, fy + (fRowH - hMeta) * 0.5f),
                                              colTacOrange, "入口");
                            }
                            if (fClicked) openProjectAction(insp->id, true, false, fn);
                            ImGui::PopID();
                            fy += fRowH;
                        }
                        ImGui::SetCursorScreenPos(ImVec2(f0.x, fy + 14.0f * s));
                    }

                    {
                        const ImVec2 r0 = ImGui::GetCursorScreenPos();
                        const float hdrH = std::round(30.0f * s);
                        const float rRowH = std::round(42.0f * s);

                        idl->AddLine(r0, ImVec2(r0.x + icw, r0.y), colRuleMain, 1.0f);
                        char rHdr[64];
                        std::snprintf(rHdr, sizeof rHdr, "下属回放  %zu", insp->derivedRuns.size());
                        drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(r0.x, r0.y + (hdrH - hMeta) * 0.5f + 2.0f * s),
                                      insp->derivedRuns.empty() ? colInkDim : colWarnAmber, rHdr);

                        float ry = r0.y + hdrH + 4.0f * s;
                        if (insp->derivedRuns.empty()) {
                            drawSizedText(idl, FontTier::Micro, s, pxMeta, ImVec2(r0.x, ry + 4.0f * s),
                                          colour(96, 104, 116, 255), "暂无回放记录（开启上方「录制回放」即可自动归档）");
                            ry += hMeta + 20.0f * s;
                        } else {
                            for (const auto& run : insp->derivedRuns) {
                                ImGui::PushID(run.runId.c_str());
                                const float delW = std::round(24.0f * s);
                                const float playW = std::round(46.0f * s);
                                const float bH = std::round(24.0f * s);
                                const float bY = ry + (rRowH - bH) * 0.5f;
                                const float delX = r0.x + icw - delW;
                                const float playX = delX - 4.0f * s - playW;

                                const float txtW = std::max(40.0f, playX - r0.x - 10.0f * s);
                                drawSizedText(idl, FontTier::Body, s, pxBody, ImVec2(r0.x, ry + 2.0f * s),
                                              colInkTitle, truncateSizedUtf8(FontTier::Body, s, pxBody, run.runId, txtW).c_str());
                                char metaBuf[96];
                                std::snprintf(metaBuf, sizeof metaBuf, "Seed %llu  ·  %.1f s",
                                              static_cast<unsigned long long>(run.seed), run.durationS);
                                drawSizedText(idl, FontTier::Code, s, pxMeta, ImVec2(r0.x, ry + 4.0f * s + hBody),
                                              colInkDim, truncateSizedUtf8(FontTier::Code, s, pxMeta, metaBuf, txtW).c_str());

                                ImGui::SetCursorScreenPos(ImVec2(playX, bY));
                                const bool playClicked = ImGui::InvisibleButton("##p2_insp_play_run", ImVec2(playW, bH));
                                const bool playHov = ImGui::IsItemHovered();
                                if (playHov) idl->AddRectFilled(ImVec2(playX, bY), ImVec2(playX + playW, bY + bH), colGhostHov);
                                const ImVec2 pSz = calcSizedText(FontTier::Micro, s, pxMeta, "播放");
                                drawSizedText(idl, FontTier::Micro, s, pxMeta,
                                              ImVec2(playX + (playW - pSz.x) * 0.5f, bY + (bH - pSz.y) * 0.5f),
                                              playHov ? colInkHero : colWarnAmber, "播放");

                                ImGui::SetCursorScreenPos(ImVec2(delX, bY));
                                const bool delClicked = ImGui::InvisibleButton("##p2_insp_del_run", ImVec2(delW, bH));
                                const bool delHov = ImGui::IsItemHovered();
                                if (delHov) idl->AddRectFilled(ImVec2(delX, bY), ImVec2(delX + delW, bY + bH), colGhostHov);
                                drawCrossIcon(idl, delX + delW * 0.5f, bY + bH * 0.5f, 3.4f * s, delHov ? colHostileRed : colInkDim, s);

                                if (playClicked) {
                                    openProjectAction(insp->id, false, false);
                                    WorkbenchAction act{};
                                    act.kind = WorkbenchAction::Kind::ReplayChildRun;
                                    act.scenarioId = insp->id;
                                    act.childRunId = run.runId;
                                    act.fsrecPath = run.fsrecPath;
                                    act.seed = static_cast<std::int64_t>(run.seed);
                                    queueAction(std::move(act));
                                } else if (delClicked) {
                                    WorkbenchAction act{};
                                    act.kind = WorkbenchAction::Kind::DeleteChildRun;
                                    act.scenarioId = insp->id;
                                    act.childRunId = run.runId;
                                    act.fsrecPath = run.fsrecPath;
                                    queueAction(std::move(act));
                                }
                                ImGui::PopID();
                                ry += rRowH + 4.0f * s;
                            }
                        }

                        ImGui::SetCursorScreenPos(ImVec2(r0.x, ry + 14.0f * s));
                        ImGui::Dummy(ImVec2(icw, 0.0f));
                    }
                }
                ImGui::EndChild();
                ImGui::PopStyleVar(2);
            }
        }
        ImGui::End();
        ImGui::PopStyleColor(1);
        ImGui::PopStyleVar(3);
    } else {
        // =====================================================================
        // 3. PROJECT WORKSPACE STRICT DOCKED GRID (activeWorkspaceTab >= 1)
        //    No left activity bar (actW == 0); each dock is an independent
        //    borderless window leaving center 3-D viewport 100% open to mouse!
        // =====================================================================

        // --- 3A. Left Collapsible Resizable Multi-File Code Dock (only when leftActivityTab == 1) ---
        if (codeDockOpen && leftDockW > 40.0f && activeWsProj) {
            ImGui::SetNextWindowPos(ImVec2(actW, topBarH), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(leftDockW, bodyH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);

            if (ImGui::Begin("##plan2_left_dock", nullptr, dockWinFlags)) {
                renderCodeEditorBody(activeWsProj, ImGui::GetWindowDrawList(), actW, topBarH, leftDockW, bodyH, false);
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        }

        // --- 3B. Draggable 5px Vertical Splitter (only when left code dock open) ---
        if (codeDockOpen && splitterW > 0.0f) {
            const float spX = actW + leftDockW;
            ImGui::SetNextWindowPos(ImVec2(spX, topBarH), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(splitterW, bodyH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgBaseV4);
            if (ImGui::Begin("##plan2_splitter", nullptr, dockWinFlags)) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                ImGui::SetCursorScreenPos(ImVec2(spX, topBarH));
                ImGui::InvisibleButton("##p2_split_drag", ImVec2(splitterW, bodyH));
                const bool hov = ImGui::IsItemHovered();
                const bool drag = ImGui::IsItemActive();
                if (hov || drag) {
                    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                }
                if (drag) {
                    const float newFrac = std::clamp((io.MousePos.x - actW) / std::max(1.0f, disp.x), 0.22f, 0.56f);
                    controls_->leftDockWidthFrac.store(newFrac, std::memory_order_relaxed);
                }
                const float midX = spX + splitterW * 0.5f;
                dl->AddLine(ImVec2(midX, topBarH), ImVec2(midX, disp.y),
                            (hov || drag) ? colAccentSky : colDivider, (hov || drag) ? 2.0f : 1.0f);
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(4);
        }

        // Prepare live focused telemetry summary (FPS · focused carrier or vehicle · alt / speed / heading)
        const double ctlFps = controls_->fps.load(std::memory_order_relaxed);
        const double telemFps = (ctlFps > 0.1) ? ctlFps : liveFps_;
        const std::uint32_t curSelCarrierTelem = controls_->selectedCarrierId.load(std::memory_order_relaxed);
        const CarrierRosterRow* focusedCarrier = nullptr;
        if (curSelCarrierTelem != 0u) {
            for (const auto& c : carrierRoster_) {
                if (c.id == curSelCarrierTelem) {
                    focusedCarrier = &c;
                    break;
                }
            }
        }
        const int curSelSlotTelem = controls_->selectedVehicle.load(std::memory_order_relaxed);
        const VehicleRosterRow* focusedRow = nullptr;
        for (const auto& r : vehicleRoster_) {
            if (r.alive && r.slot == curSelSlotTelem) {
                focusedRow = &r;
                break;
            }
        }
        if (!focusedRow) {
            for (const auto& r : vehicleRoster_) {
                if (r.alive) {
                    focusedRow = &r;
                    break;
                }
            }
        }
        std::string telemCallsign;
        std::string telemFaction;
        bool telemHasKin = false;
        double telemAltM = 0.0;
        double telemSpdMs = 0.0;
        double telemHdgDeg = 0.0;
        if (focusedCarrier) {
            telemCallsign = focusedCarrier->name.empty() ? "航母" : focusedCarrier->name;
            telemFaction = "carrier";
            telemHasKin = true;
            telemAltM = focusedCarrier->deckHeightM;
            telemSpdMs = focusedCarrier->speedMs;
            telemHdgDeg = std::fmod(focusedCarrier->headingDeg + 360.0, 360.0);
        } else if (focusedRow) {
            telemCallsign = focusedRow->callsign.empty() ? "entity" : focusedRow->callsign;
            telemFaction = focusedRow->faction;
            telemHasKin = true;
            telemAltM = focusedRow->altitudeMslM;
            telemSpdMs = focusedRow->airspeedMs;
            telemHdgDeg = std::fmod(focusedRow->headingDeg + 360.0, 360.0);
        } else if (!liveFocusedName_.empty()) {
            telemCallsign = liveFocusedName_;
        }

        char fpsTxt[24];
        if (telemFps > 0.1) std::snprintf(fpsTxt, sizeof fpsTxt, "%.0f FPS", telemFps);
        else std::snprintf(fpsTxt, sizeof fpsTxt, "-- FPS");
        const ImU32 fpsDotCol = (telemFps >= 48.0) ? colEmerald
                              : (telemFps >= 25.0) ? colAmber
                              : (telemFps > 0.1)   ? colRose
                                                   : colTextMut;

        // Simulation-layer compute latency / stutter pill displayed immediately to the right of FPS.
        const int simHealth = controls_->simHealthState.load(std::memory_order_relaxed);
        const double simAvgMs = controls_->simStepAvgMs.load(std::memory_order_relaxed);
        const double simPeakMs = controls_->simStepPeakMs.load(std::memory_order_relaxed);
        const double simBudgetMs = controls_->simStepBudgetMs.load(std::memory_order_relaxed);
        const double simRtfVal = controls_->simRtf.load(std::memory_order_relaxed);
        const double simAgeS = controls_->simAgeSeconds.load(std::memory_order_relaxed);
        char simTxt[64];
        simTxt[0] = '\0';
        char simTip[256];
        simTip[0] = '\0';
        ImU32 simDotCol = colTextMut;
        ImU32 simTxtCol = colTextSec;
        if (simHealth >= 1 && simHealth <= 4) {
            const char* stateLbl = (simHealth == 1) ? "流畅"
                                 : (simHealth == 2) ? "偏慢"
                                 : (simHealth == 3) ? "卡顿"
                                                    : "停滞";
            if (simHealth == 1) {
                simDotCol = colEmerald;
                simTxtCol = colEmerald;
                if (simAvgMs > 0.05) std::snprintf(simTxt, sizeof simTxt, "仿真流畅 %.1fms", simAvgMs);
                else if (simRtfVal > 0.01) std::snprintf(simTxt, sizeof simTxt, "仿真流畅 %.2fx", simRtfVal);
                else std::snprintf(simTxt, sizeof simTxt, "仿真流畅");
            } else if (simHealth == 2) {
                simDotCol = colAmber;
                simTxtCol = colAmber;
                if (simBudgetMs > 0.1 && simPeakMs >= 1.8 * simBudgetMs && simAvgMs < 0.85 * simBudgetMs) {
                    std::snprintf(simTxt, sizeof simTxt, "仿真偶卡 %.0fms", simPeakMs);
                } else if (simRtfVal > 0.01 && simRtfVal < 0.92 && simAvgMs > 0.05) {
                    std::snprintf(simTxt, sizeof simTxt, "仿真偏慢 %.2fx·%.1fms", simRtfVal, simAvgMs);
                } else if (simAvgMs > 0.05) {
                    std::snprintf(simTxt, sizeof simTxt, "仿真偏慢 %.1fms", simAvgMs);
                } else {
                    std::snprintf(simTxt, sizeof simTxt, "仿真偏慢");
                }
            } else if (simHealth == 3) {
                simDotCol = colRose;
                simTxtCol = colRose;
                if (simRtfVal > 0.01 && simRtfVal < 0.85 && simAvgMs > 0.05) {
                    std::snprintf(simTxt, sizeof simTxt, "仿真卡顿 %.2fx·%.0fms", simRtfVal, simAvgMs);
                } else if (simBudgetMs > 0.1 && simPeakMs >= 3.0 * simBudgetMs && simAvgMs < simBudgetMs) {
                    std::snprintf(simTxt, sizeof simTxt, "仿真卡顿 峰值%.0fms", simPeakMs);
                } else if (simAvgMs > 0.05) {
                    std::snprintf(simTxt, sizeof simTxt, "仿真卡顿 %.0fms", simAvgMs);
                } else if (simRtfVal > 0.01) {
                    std::snprintf(simTxt, sizeof simTxt, "仿真卡顿 %.2fx", simRtfVal);
                } else {
                    std::snprintf(simTxt, sizeof simTxt, "仿真卡顿");
                }
            } else {
                simDotCol = colRose;
                simTxtCol = colRose;
                std::snprintf(simTxt, sizeof simTxt, "仿真停滞 %.1fs", simAgeS);
            }
            const double loadPct = (simBudgetMs > 0.1 && simAvgMs > 0.0) ? (100.0 * simAvgMs / simBudgetMs) : 0.0;
            if (simBudgetMs > 0.1 && simAvgMs > 0.0) {
                std::snprintf(simTip, sizeof simTip,
                              "仿真层状态: %s\n单步平均耗时: %.2f ms（预算 %.1f ms · 负载 %.0f%%）\n1秒峰值耗时: %.1f ms\n实时推进倍率: %.2fx · 快照延迟: %.0f ms",
                              stateLbl, simAvgMs, simBudgetMs, loadPct, simPeakMs, simRtfVal, simAgeS * 1000.0);
            } else {
                std::snprintf(simTip, sizeof simTip,
                              "仿真层状态: %s\n实时推进倍率: %.2fx · 快照延迟: %.0f ms",
                              stateLbl, simRtfVal, simAgeS * 1000.0);
            }
        } else if (simHealth == 6) {
            simDotCol = colAmber;
            simTxtCol = colTextSec;
            std::snprintf(simTxt, sizeof simTxt, "仿真暂停");
            std::snprintf(simTip, sizeof simTip, "仿真层已暂停（按 Space 继续）");
        }

        const ImU32 jetIconCol = (telemFaction == "red")    ? colRose
                               : (telemFaction == "blue")   ? colAccentSky
                               : (telemFaction == "weapon") ? colAmber
                                                            : colTextChip;
        char kinTxt[96];
        kinTxt[0] = '\0';
        if (telemHasKin) {
            std::snprintf(kinTxt, sizeof kinTxt, "· 高度 %.0fm · 速度 %.0fm/s · 航向 %03.0f°",
                          telemAltM, telemSpdMs, telemHdgDeg);
        }

        const ImVec2 fpsSz = calcTierText(FontTier::Micro, s, fpsTxt);
        const ImVec2 sepSz = calcTierText(FontTier::Micro, s, " · ");
        const ImVec2 simSz = (simTxt[0] != '\0') ? calcTierText(FontTier::Micro, s, simTxt) : ImVec2(0.0f, 0.0f);
        const std::string callsignDisp = telemCallsign.empty() ? "待机" : telemCallsign;
        const ImVec2 callSz = calcTierText(FontTier::Micro, s, callsignDisp.c_str());
        const ImVec2 kinSz = (kinTxt[0] != '\0') ? calcTierText(FontTier::Micro, s, kinTxt) : ImVec2(0.0f, 0.0f);
        const float dotSegW = 10.0f * s + fpsSz.x;
        const float simSegW = (simTxt[0] != '\0') ? (sepSz.x + 10.0f * s + simSz.x) : 0.0f;
        const float jetSegW = sepSz.x + 13.0f * s + callSz.x;
        const float kinSegW = (kinTxt[0] != '\0') ? (6.0f * s + kinSz.x) : 0.0f;

        auto drawTelemetryLine = [&](ImDrawList* tdl, float x0, float cy, float availW, bool rightAlign) -> float {
            if (availW < dotSegW) return 0.0f;
            int mode = 0; // 0 = fps only, 1 = fps + sim, 2 = fps + sim + callsign, 3 = full
            float usedW = dotSegW;
            if (availW >= dotSegW + simSegW + jetSegW + kinSegW && kinTxt[0] != '\0') {
                mode = 3;
                usedW = dotSegW + simSegW + jetSegW + kinSegW;
            } else if (availW >= dotSegW + simSegW + jetSegW) {
                mode = 2;
                usedW = dotSegW + simSegW + jetSegW;
            } else if (simSegW > 0.0f && availW >= dotSegW + simSegW) {
                mode = 1;
                usedW = dotSegW + simSegW;
            }
            float curX = rightAlign ? (x0 + availW - usedW) : x0;
            const float microHLocal = fpsSz.y;
            tdl->AddCircleFilled(ImVec2(curX + 3.0f * s, cy), 2.8f * s, fpsDotCol, 10);
            curX += 10.0f * s;
            drawTierText(tdl, FontTier::Micro, s, ImVec2(curX, cy - microHLocal * 0.5f), colTextChip, fpsTxt);
            curX += fpsSz.x;
            if (mode >= 1 && simTxt[0] != '\0') {
                drawTierText(tdl, FontTier::Micro, s, ImVec2(curX, cy - microHLocal * 0.5f), colTextMut, " · ");
                curX += sepSz.x;
                const float simStartX = curX;
                tdl->AddCircleFilled(ImVec2(curX + 3.0f * s, cy), 2.8f * s, simDotCol, 10);
                curX += 10.0f * s;
                drawTierText(tdl, FontTier::Micro, s, ImVec2(curX, cy - microHLocal * 0.5f), simTxtCol, simTxt);
                curX += simSz.x;
                if (simTip[0] != '\0' &&
                    ImGui::IsMouseHoveringRect(ImVec2(simStartX - 3.0f * s, cy - microHLocal * 0.75f),
                                               ImVec2(curX + 3.0f * s, cy + microHLocal * 0.75f), false)) {
                    ImGui::BeginTooltip();
                    ImGui::TextUnformatted(simTip);
                    ImGui::EndTooltip();
                }
            }
            if (mode >= 2) {
                drawTierText(tdl, FontTier::Micro, s, ImVec2(curX, cy - microHLocal * 0.5f), colTextMut, " · ");
                curX += sepSz.x;
                drawJetSilhouetteIcon(tdl, curX + 4.8f * s, cy, 4.6f * s, jetIconCol);
                curX += 13.0f * s;
                drawTierText(tdl, FontTier::Micro, s, ImVec2(curX, cy - microHLocal * 0.5f),
                             telemCallsign.empty() ? colTextMut : colTextPri, callsignDisp.c_str());
                curX += callSz.x;
            }
            if (mode >= 3) {
                curX += 6.0f * s;
                drawTierText(tdl, FontTier::Micro, s, ImVec2(curX, cy - microHLocal * 0.5f), colTextSec, kinTxt);
            }
            return usedW;
        };

        // --- 3C. Bottom Collapsible Resizable Tray: Entity/Carrier Roster (Left) | Live Runtime Log (Right) ---
        if (bottomOpen && bottomH > 32.0f && vpRight > vpLeft + 40.0f) {
            const float trayW = vpRight - vpLeft;
            const float topSplitH = std::max(5.0f, std::round(5.0f * s));

            ImGui::SetNextWindowPos(ImVec2(vpLeft, vpBottom), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(trayW, bottomH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);

            if (ImGui::Begin("##plan2_bottom_tray", nullptr, dockWinFlags)) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddRectFilled(ImVec2(vpLeft, vpBottom), ImVec2(vpRight, disp.y), colDockBg);
                dl->AddRectFilled(ImVec2(vpLeft, vpBottom), ImVec2(vpRight, vpBottom + bottomTabH), colSubHdrBg);
                dl->AddLine(ImVec2(vpLeft, vpBottom + bottomTabH), ImVec2(vpRight, vpBottom + bottomTabH), colDivider, 1.0f);

                // Top 5px NS-resize drag bar for bottom dock height
                ImGui::SetCursorScreenPos(ImVec2(vpLeft, vpBottom));
                ImGui::InvisibleButton("##p2_bottom_hsplit", ImVec2(trayW, topSplitH));
                const bool bhHov = ImGui::IsItemHovered();
                const bool bhAct = ImGui::IsItemActive();
                if (bhHov || bhAct) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
                if (bhAct) {
                    const float newLogicalH = std::clamp((disp.y - io.MousePos.y) / std::max(0.5f, s), 130.0f, 440.0f);
                    controls_->bottomTrayHeightPx.store(newLogicalH, std::memory_order_relaxed);
                }
                dl->AddLine(ImVec2(vpLeft, vpBottom + 1.0f), ImVec2(vpRight, vpBottom + 1.0f),
                            (bhHov || bhAct) ? colAccentSky : colDividerStr, (bhHov || bhAct) ? 2.0f : 1.0f);

                const int curBTab = std::clamp(controls_->bottomTrayTab.load(std::memory_order_relaxed), 0, 1);
                const std::size_t runCnt = activeWsProj ? activeWsProj->derivedRuns.size() : 0u;
                const std::size_t entityCnt = carrierRoster_.size() + vehicleRoster_.size();
                char tab0Lbl[48], tab1Lbl[48];
                std::snprintf(tab0Lbl, sizeof tab0Lbl, "实体列表 (%zu)", entityCnt);
                std::snprintf(tab1Lbl, sizeof tab1Lbl, "回放记录 (%zu)", runCnt);
                const char* bLabels[2] = {tab0Lbl, tab1Lbl};

                float bx = vpLeft + 10.0f * s;
                const float bBtnH = std::round(28.0f * s);
                const float bBtnY = vpBottom + topSplitH * 0.4f + (bottomTabH - bBtnH) * 0.5f;
                for (int bi = 0; bi < 2; ++bi) {
                    const bool on = (curBTab == bi);
                    const ImVec2 bSz = calcTierText(FontTier::Micro, s, bLabels[bi]);
                    const float bw = std::round(bSz.x + 18.0f * s);
                    ImGui::SetCursorScreenPos(ImVec2(bx, bBtnY));
                    char bid[24];
                    std::snprintf(bid, sizeof bid, "##p2_btab_%d", bi);
                    const bool clicked = ImGui::InvisibleButton(bid, ImVec2(bw, bBtnH));
                    const bool hov = ImGui::IsItemHovered();
                    if (on) {
                        dl->AddRectFilled(ImVec2(bx, bBtnY), ImVec2(bx + bw, bBtnY + bBtnH), colPillActBg, 5.0f * s);
                        dl->AddRect(ImVec2(bx, bBtnY), ImVec2(bx + bw, bBtnY + bBtnH), colPillActBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                    } else if (hov) {
                        dl->AddRectFilled(ImVec2(bx, bBtnY), ImVec2(bx + bw, bBtnY + bBtnH), colChipBg, 5.0f * s);
                    }
                    drawTierText(dl, FontTier::Micro, s, ImVec2(bx + 9.0f * s, bBtnY + (bBtnH - bSz.y) * 0.5f),
                                 on ? colPillActTxt : (hov ? colTextPri : colTextSec), bLabels[bi]);
                    if (clicked) controls_->bottomTrayTab.store(bi, std::memory_order_relaxed);
                    bx += bw + 6.0f * s;
                }

                // Right × collapse button
                const float closeSz = std::round(22.0f * s);
                const float closeX = vpRight - closeSz - 8.0f * s;
                const float closeY = vpBottom + (bottomTabH - closeSz) * 0.5f;

                // Compact live telemetry readout on right side of bottom tray header bar
                const float telemAvailW = (closeX - 10.0f * s) - (bx + 10.0f * s);
                if (telemAvailW > 48.0f * s) {
                    drawTelemetryLine(dl, bx + 10.0f * s, vpBottom + bottomTabH * 0.5f, telemAvailW, true);
                }

                ImGui::SetCursorScreenPos(ImVec2(closeX, closeY));
                const bool closeClicked = ImGui::InvisibleButton("##p2_bottom_close", ImVec2(closeSz, closeSz));
                const bool closeHov = ImGui::IsItemHovered();
                if (closeHov) dl->AddRectFilled(ImVec2(closeX, closeY), ImVec2(closeX + closeSz, closeY + closeSz), colChipHover, 5.0f * s);
                drawCrossIcon(dl, closeX + closeSz * 0.5f, closeY + closeSz * 0.5f, 4.0f * s,
                              closeHov ? colTextPri : colTextMut, s);
                if (closeClicked) controls_->bottomTrayOpen.store(false, std::memory_order_relaxed);

                // Side-by-side split inside Bottom Tray: Left = Entity Roster/Replays, Right = Live Runtime Log
                const float contentY = vpBottom + bottomTabH + 1.0f;
                const float contentH = std::max(24.0f, bottomH - bottomTabH - 1.0f);
                const bool showLogPane = (trayW >= 460.0f * s);
                const float vSplitW = showLogPane ? std::max(5.0f, std::round(5.0f * s)) : 0.0f;
                const float splitFrac = std::clamp(controls_->bottomSplitFrac.load(std::memory_order_relaxed), 0.32f, 0.84f);
                const float leftPaneW = showLogPane
                    ? std::round(std::clamp(trayW * splitFrac, 220.0f * s, std::max(220.0f * s, trayW - 180.0f * s - vSplitW)))
                    : trayW;
                const float rightPaneX = vpLeft + leftPaneW + vSplitW;
                const float rightPaneW = showLogPane ? std::max(120.0f * s, trayW - leftPaneW - vSplitW) : 0.0f;

                // Left pane: Entity/Carrier Roster or Derived Replays
                ImGui::SetCursorScreenPos(ImVec2(vpLeft, contentY));
                if (ImGui::BeginChild("##p2_bottom_body", ImVec2(leftPaneW, contentH), false)) {
                    if (curBTab == 0) {
                        drawRosterTableBody("##p2_bottom_roster_tbl");
                    } else {
                        ImDrawList* bdl = ImGui::GetWindowDrawList();
                        if (!activeWsProj || activeWsProj->derivedRuns.empty()) {
                            const ImVec2 cp = ImGui::GetCursorScreenPos();
                            drawTierText(bdl, FontTier::Body, s, ImVec2(cp.x + 14.0f * s, cp.y + 14.0f * s),
                                         colTextMut, "暂无回放记录");
                        } else {
                            const float pad = std::round(12.0f * s);
                            const float availW = std::max(140.0f, ImGui::GetContentRegionAvail().x - pad * 2.0f);
                            const int cols = std::clamp(static_cast<int>(availW / (240.0f * s)), 1, 3);
                            const float gap = std::round(10.0f * s);
                            const float cardW = std::floor((availW - gap * static_cast<float>(cols - 1)) / static_cast<float>(cols));
                            const float cardH = std::round(50.0f * s);
                            const float bodyHLine = calcTierText(FontTier::Body, s, "A").y;
                            const ImVec2 baseP = ImGui::GetCursorScreenPos();

                            for (std::size_t ri = 0; ri < activeWsProj->derivedRuns.size(); ++ri) {
                                const auto& run = activeWsProj->derivedRuns[ri];
                                const int col = static_cast<int>(ri) % cols;
                                const int row = static_cast<int>(ri) / cols;
                                const ImVec2 cLo(baseP.x + pad + static_cast<float>(col) * (cardW + gap),
                                                 baseP.y + pad + static_cast<float>(row) * (cardH + gap));
                                const ImVec2 cHi(cLo.x + cardW, cLo.y + cardH);

                                ImGui::PushID(run.runId.c_str());
                                bdl->AddRectFilled(cLo, cHi, colCardBg, 7.0f * s);
                                bdl->AddRect(cLo, cHi, colDivider, 7.0f * s, 1.0f, ImDrawFlags_None);

                                const float delW = std::round(24.0f * s);
                                const float playW = std::round(50.0f * s);
                                const float bH = std::round(24.0f * s);
                                const float bY = cLo.y + (cardH - bH) * 0.5f;
                                const float delX = cHi.x - 8.0f * s - delW;
                                const float playX = delX - 5.0f * s - playW;
                                const float txtW = std::max(40.0f, playX - cLo.x - 14.0f * s);

                                drawTierText(bdl, FontTier::Body, s, ImVec2(cLo.x + 10.0f * s, cLo.y + 6.0f * s),
                                             colTextPri, truncateUtf8(FontTier::Body, s, run.runId, txtW).c_str());
                                char mBuf[96];
                                std::snprintf(mBuf, sizeof mBuf, "Seed %llu · %.1f s",
                                              static_cast<unsigned long long>(run.seed), run.durationS);
                                drawTierText(bdl, FontTier::Micro, s, ImVec2(cLo.x + 10.0f * s, cLo.y + 8.0f * s + bodyHLine),
                                             colTextMut, truncateUtf8(FontTier::Micro, s, mBuf, txtW).c_str());

                                ImGui::SetCursorScreenPos(ImVec2(playX, bY));
                                const bool playClicked = ImGui::InvisibleButton("##p2_brun_play", ImVec2(playW, bH));
                                const bool playHov = ImGui::IsItemHovered();
                                bdl->AddRectFilled(ImVec2(playX, bY), ImVec2(playX + playW, bY + bH),
                                                   playHov ? colAmberPillHv : colAmberPillBg, 5.0f * s);
                                bdl->AddRect(ImVec2(playX, bY), ImVec2(playX + playW, bY + bH),
                                             colAmberPillBd, 5.0f * s, 1.0f, ImDrawFlags_None);
                                const ImVec2 pSz = calcTierText(FontTier::Micro, s, "播放");
                                drawTierText(bdl, FontTier::Micro, s,
                                             ImVec2(playX + (playW - pSz.x) * 0.5f, bY + (bH - pSz.y) * 0.5f),
                                             colAmberText, "播放");

                                ImGui::SetCursorScreenPos(ImVec2(delX, bY));
                                const bool delClicked = ImGui::InvisibleButton("##p2_brun_del", ImVec2(delW, bH));
                                const bool delHov = ImGui::IsItemHovered();
                                if (delHov) bdl->AddRectFilled(ImVec2(delX, bY), ImVec2(delX + delW, bY + bH), colChipHover, 5.0f * s);
                                drawCrossIcon(bdl, delX + delW * 0.5f, bY + bH * 0.5f, 3.8f * s, delHov ? colRose : colTextMut, s);

                                if (playClicked) {
                                    WorkbenchAction act{};
                                    act.kind = WorkbenchAction::Kind::ReplayChildRun;
                                    act.scenarioId = activeWsProj->id;
                                    act.childRunId = run.runId;
                                    act.fsrecPath = run.fsrecPath;
                                    act.seed = static_cast<std::int64_t>(run.seed);
                                    queueAction(std::move(act));
                                } else if (delClicked) {
                                    WorkbenchAction act{};
                                    act.kind = WorkbenchAction::Kind::DeleteChildRun;
                                    act.scenarioId = activeWsProj->id;
                                    act.childRunId = run.runId;
                                    act.fsrecPath = run.fsrecPath;
                                    queueAction(std::move(act));
                                }
                                ImGui::PopID();
                            }
                            const int totalRows = (static_cast<int>(activeWsProj->derivedRuns.size()) + cols - 1) / cols;
                            ImGui::SetCursorScreenPos(ImVec2(baseP.x, baseP.y + pad + static_cast<float>(totalRows) * (cardH + gap)));
                            ImGui::Dummy(ImVec2(availW, 6.0f * s));
                        }
                    }
                }
                ImGui::EndChild();

                // Center Vertical Draggable Splitter & Right Live Runtime Log Pane
                if (showLogPane) {
                    const float spX = vpLeft + leftPaneW;
                    ImGui::SetCursorScreenPos(ImVec2(spX, contentY));
                    ImGui::InvisibleButton("##p2_bottom_vsplit", ImVec2(vSplitW, contentH));
                    const bool vsHov = ImGui::IsItemHovered();
                    const bool vsAct = ImGui::IsItemActive();
                    if (vsHov || vsAct) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                    if (vsAct) {
                        const float newFrac = std::clamp((io.MousePos.x - vpLeft) / std::max(1.0f, trayW), 0.32f, 0.84f);
                        controls_->bottomSplitFrac.store(newFrac, std::memory_order_relaxed);
                    }
                    const float midX = spX + vSplitW * 0.5f;
                    dl->AddLine(ImVec2(midX, contentY), ImVec2(midX, disp.y),
                                (vsHov || vsAct) ? colAccentSky : colDivider, (vsHov || vsAct) ? 2.0f : 1.0f);

                    // Live Runtime Log Pane (right side of bottom tray)
                    const float logHdrH = std::round(26.0f * s);
                    dl->AddRectFilled(ImVec2(rightPaneX, contentY), ImVec2(vpRight, contentY + logHdrH), colBaseBg);
                    dl->AddLine(ImVec2(rightPaneX, contentY + logHdrH), ImVec2(vpRight, contentY + logHdrH), colDivider, 1.0f);
                    char logHdrLbl[48];
                    std::snprintf(logHdrLbl, sizeof logHdrLbl, "实时日志 (%zu)", runtimeLog_.size());
                    const ImVec2 lhSz = calcTierText(FontTier::Micro, s, logHdrLbl);
                    drawTierText(dl, FontTier::Micro, s,
                                 ImVec2(rightPaneX + 10.0f * s, contentY + (logHdrH - lhSz.y) * 0.5f),
                                 colTextChip, logHdrLbl);

                    // Compact right-aligned [自动滚] & [清空] pills
                    const float clrW = std::round(calcTierText(FontTier::Micro, s, "清空").x + 14.0f * s);
                    const float autoW = std::round(calcTierText(FontTier::Micro, s, "自动滚动").x + 14.0f * s);
                    const float pH = std::round(20.0f * s);
                    const float pY = contentY + (logHdrH - pH) * 0.5f;
                    const float clrX = vpRight - clrW - 8.0f * s;
                    const float autoX = clrX - autoW - 5.0f * s;

                    if (autoX > rightPaneX + lhSz.x + 16.0f * s) {
                        ImGui::SetCursorScreenPos(ImVec2(autoX, pY));
                        if (ImGui::InvisibleButton("##p2_log_auto", ImVec2(autoW, pH))) {
                            runtimeLogAutoScroll_ = !runtimeLogAutoScroll_;
                        }
                        const bool aHov = ImGui::IsItemHovered();
                        dl->AddRectFilled(ImVec2(autoX, pY), ImVec2(autoX + autoW, pY + pH),
                                          runtimeLogAutoScroll_ ? colPillActBg : (aHov ? colChipHover : colChipBg), 4.0f * s);
                        dl->AddRect(ImVec2(autoX, pY), ImVec2(autoX + autoW, pY + pH),
                                    runtimeLogAutoScroll_ ? colPillActBdr : colChipBdr, 4.0f * s, 1.0f, ImDrawFlags_None);
                        const ImVec2 aSz = calcTierText(FontTier::Micro, s, "自动滚动");
                        drawTierText(dl, FontTier::Micro, s,
                                     ImVec2(autoX + (autoW - aSz.x) * 0.5f, pY + (pH - aSz.y) * 0.5f),
                                     runtimeLogAutoScroll_ ? colPillActTxt : colTextSec, "自动滚动");
                    }
                    if (clrX > rightPaneX + lhSz.x + 16.0f * s) {
                        ImGui::SetCursorScreenPos(ImVec2(clrX, pY));
                        if (ImGui::InvisibleButton("##p2_log_clr", ImVec2(clrW, pH))) {
                            runtimeLog_.clear();
                        }
                        const bool cHov = ImGui::IsItemHovered();
                        dl->AddRectFilled(ImVec2(clrX, pY), ImVec2(clrX + clrW, pY + pH),
                                          cHov ? colChipHover : colChipBg, 4.0f * s);
                        dl->AddRect(ImVec2(clrX, pY), ImVec2(clrX + clrW, pY + pH), colChipBdr, 4.0f * s, 1.0f, ImDrawFlags_None);
                        const ImVec2 cSz = calcTierText(FontTier::Micro, s, "清空");
                        drawTierText(dl, FontTier::Micro, s,
                                     ImVec2(clrX + (clrW - cSz.x) * 0.5f, pY + (pH - cSz.y) * 0.5f),
                                     cHov ? colTextPri : colTextSec, "清空");
                    }

                    ImGui::SetCursorScreenPos(ImVec2(rightPaneX, contentY + logHdrH + 1.0f));
                    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f * s, 6.0f * s));
                    ImGui::PushStyleColor(ImGuiCol_ChildBg, bgBaseV4);
                    if (ImGui::BeginChild("##p2_bottom_log_scroll",
                                          ImVec2(rightPaneW, std::max(20.0f, contentH - logHdrH - 1.0f)),
                                          ImGuiChildFlags_AlwaysUseWindowPadding, ImGuiWindowFlags_None)) {
                        const bool pushedCodeFont = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.code);
                        if (pushedCodeFont) ImGui::PushFont(gProductFonts.code);
                        ImGui::PushTextWrapPos(0.0f);
                        if (runtimeLog_.empty()) {
                            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextMut), "等待推演与事件日志...");
                        } else {
                            for (const auto& entry : runtimeLog_) {
                                const ImU32 col = (entry.level == 2) ? colRose
                                                : (entry.level == 1) ? colAmber
                                                : (entry.level == 3) ? colAccentSky
                                                                     : colTextChip;
                                char tsBuf[20];
                                std::snprintf(tsBuf, sizeof tsBuf, "[%6.1fs] ", std::max(0.0, entry.simTimeS));
                                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextMut), "%s", tsBuf);
                                ImGui::SameLine(0.0f, 0.0f);
                                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(col), "%s", entry.text.c_str());
                            }
                            if (runtimeLogAutoScroll_ && ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 24.0f) {
                                ImGui::SetScrollHereY(1.0f);
                            }
                        }
                        ImGui::PopTextWrapPos();
                        if (pushedCodeFont) ImGui::PopFont();
                    }
                    ImGui::EndChild();
                    ImGui::PopStyleColor(1);
                    ImGui::PopStyleVar(1);
                }
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        }

        // --- 3E. Modular Customizable Right Dock (Outer Width Splitter + Tab CRUD + Scrollable Widget Stack + Inner Splitters) ---
        if (rightOpen && rightW > 40.0f) {
            rightDockLayout_ = sanitizeRightDockLayout(std::move(rightDockLayout_));
            const float rightDockX = vpRight + rightSplitterW;

            // 1. Outer Left 5px EW-resize Splitter (drags Right Dock width smoothly in [280..640] px!)
            if (rightSplitterW > 0.0f) {
                ImGui::SetNextWindowPos(ImVec2(vpRight, topBarH), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(rightSplitterW, bodyH), ImGuiCond_Always);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_WindowBg, bgBaseV4);
                if (ImGui::Begin("##plan2_right_splitter", nullptr, dockWinFlags)) {
                    ImDrawList* dl = ImGui::GetWindowDrawList();
                    ImGui::SetCursorScreenPos(ImVec2(vpRight, topBarH));
                    ImGui::InvisibleButton("##p2_rsplit_drag", ImVec2(rightSplitterW, bodyH));
                    const bool hov = ImGui::IsItemHovered();
                    const bool drag = ImGui::IsItemActive();
                    if (hov || drag) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
                    if (drag) {
                        const float newLogicalW = std::clamp((disp.x - io.MousePos.x - rightSplitterW) / std::max(0.5f, s), 280.0f, 640.0f);
                        controls_->rightDockWidthPx.store(newLogicalW, std::memory_order_relaxed);
                    }
                    const float midX = vpRight + rightSplitterW * 0.5f;
                    dl->AddLine(ImVec2(midX, topBarH), ImVec2(midX, disp.y),
                                (hov || drag) ? colAccentSky : colDivider, (hov || drag) ? 2.0f : 1.0f);
                }
                ImGui::End();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(4);
            }

            // 2. Unified Modular Right Dock Window (Customizable Tab Bar + Vertically Scrollable Resizable Widget Stack)
            ImGui::SetNextWindowPos(ImVec2(rightDockX, topBarH), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(std::max(60.0f, disp.x - rightDockX), bodyH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);

            if (ImGui::Begin("##plan2_right_dock", nullptr, dockWinFlags)) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                const float dockW = std::max(60.0f, disp.x - rightDockX);
                dl->AddRectFilled(ImVec2(rightDockX, topBarH), ImVec2(disp.x, disp.y), colDockBg);
                dl->AddRectFilled(ImVec2(rightDockX, topBarH), ImVec2(disp.x, topBarH + slotTabH), colSubHdrBg);
                dl->AddLine(ImVec2(rightDockX, topBarH + slotTabH), ImVec2(disp.x, topBarH + slotTabH), colDivider, 1.0f);

                // Right-aligned Tab CRUD buttons: [+] New Tab & [编辑] Edit Active Tab
                const float btnH = std::round(26.0f * s);
                const float btnY = topBarH + (slotTabH - btnH) * 0.5f;
                const ImVec2 edSz = calcTierText(FontTier::Micro, s, "编辑");
                const float editBtnW = std::round(edSz.x + 14.0f * s);
                const float addBtnW = std::round(24.0f * s);
                const float editBtnX = disp.x - 8.0f * s - editBtnW;
                const float addBtnX = editBtnX - 5.0f * s - addBtnW;

                // [+] New Tab button
                ImGui::SetCursorScreenPos(ImVec2(addBtnX, btnY));
                const bool addClicked = ImGui::InvisibleButton("##p2_rtab_add", ImVec2(addBtnW, btnH));
                const bool addHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(addBtnX, btnY), ImVec2(addBtnX + addBtnW, btnY + btnH),
                                  addHov ? colChipHover : colChipBg, 5.0f * s);
                dl->AddRect(ImVec2(addBtnX, btnY), ImVec2(addBtnX + addBtnW, btnY + btnH),
                            addHov ? colDividerStr : colChipBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                drawPlusGlyph(dl, addBtnX + addBtnW * 0.5f, btnY + btnH * 0.5f, 4.0f * s,
                              addHov ? colAccentSky : colTextChip, s);
                if (addHov) ImGui::SetTooltip("新建自定义面板标签页");
                if (addClicked) {
                    rightTabModalOpen_ = true;
                    rightTabModalFocusInput_ = true;
                    rightTabModalIsNew_ = true;
                    rightTabEditIndex_ = -1;
                    std::snprintf(rightTabNameBuf_, sizeof rightTabNameBuf_, "自定义 %zu", rightDockLayout_.tabs.size() + 1u);
                    rightTabDraftWidgets_.clear();
                    rightTabDraftWidgets_.push_back(RightDockWidgetItem{RightWidgetId::Hsd, rightWidgetMeta(RightWidgetId::Hsd).defaultHeightPx});
                    rightTabDraftWidgets_.push_back(RightDockWidgetItem{RightWidgetId::Pfd, rightWidgetMeta(RightWidgetId::Pfd).defaultHeightPx});
                }

                // [编辑] Edit Active Tab button
                ImGui::SetCursorScreenPos(ImVec2(editBtnX, btnY));
                const bool editClicked = ImGui::InvisibleButton("##p2_rtab_edit", ImVec2(editBtnW, btnH));
                const bool editHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(editBtnX, btnY), ImVec2(editBtnX + editBtnW, btnY + btnH),
                                  editHov ? colPillActHov : colChipBg, 5.0f * s);
                dl->AddRect(ImVec2(editBtnX, btnY), ImVec2(editBtnX + editBtnW, btnY + btnH),
                            editHov ? colPillActBdr : colChipBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                drawTierText(dl, FontTier::Micro, s,
                             ImVec2(editBtnX + (editBtnW - edSz.x) * 0.5f, btnY + (btnH - edSz.y) * 0.5f),
                             editHov ? colPillActTxt : colTextChip, "编辑");
                if (editHov) ImGui::SetTooltip("编辑当前标签页（改名、从小面板库增删、调整顺序或删除标签页）");
                if (editClicked && !rightDockLayout_.tabs.empty()) {
                    const int idx = std::clamp(rightDockLayout_.activeTab, 0, static_cast<int>(rightDockLayout_.tabs.size()) - 1);
                    rightTabModalOpen_ = true;
                    rightTabModalFocusInput_ = true;
                    rightTabModalIsNew_ = false;
                    rightTabEditIndex_ = idx;
                    std::snprintf(rightTabNameBuf_, sizeof rightTabNameBuf_, "%s",
                                  rightDockLayout_.tabs[static_cast<std::size_t>(idx)].title.c_str());
                    rightTabDraftWidgets_ = rightDockLayout_.tabs[static_cast<std::size_t>(idx)].widgets;
                }

                // Scrollable horizontal tab strip on left side of Right Dock header
                const float tabsAvailW = std::max(40.0f * s, addBtnX - (rightDockX + 8.0f * s) - 6.0f * s);
                ImGui::SetCursorScreenPos(ImVec2(rightDockX + 6.0f * s, topBarH));
                if (ImGui::BeginChild("##p2_rtab_strip", ImVec2(tabsAvailW, slotTabH - 1.0f), false,
                                      ImGuiWindowFlags_NoScrollbar)) {
                    ImDrawList* tdl = ImGui::GetWindowDrawList();
                    float tx = ImGui::GetCursorScreenPos().x + 2.0f * s;
                    for (std::size_t ti = 0; ti < rightDockLayout_.tabs.size(); ++ti) {
                        const auto& tab = rightDockLayout_.tabs[ti];
                        const bool on = (static_cast<int>(ti) == rightDockLayout_.activeTab);
                        const ImVec2 lSz = calcTierText(FontTier::Micro, s, tab.title.c_str());
                        const float bw = std::round(lSz.x + 14.0f * s);
                        ImGui::SetCursorScreenPos(ImVec2(tx, btnY));
                        char bid[32];
                        std::snprintf(bid, sizeof bid, "##p2_rtab_%zu", ti);
                        const bool clicked = ImGui::InvisibleButton(bid, ImVec2(bw, btnH));
                        const bool hov = ImGui::IsItemHovered();
                        if (on) {
                            tdl->AddRectFilled(ImVec2(tx, btnY), ImVec2(tx + bw, btnY + btnH), colPillActBg, 5.0f * s);
                            tdl->AddRect(ImVec2(tx, btnY), ImVec2(tx + bw, btnY + btnH), colPillActBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                        } else if (hov) {
                            tdl->AddRectFilled(ImVec2(tx, btnY), ImVec2(tx + bw, btnY + btnH), colChipBg, 5.0f * s);
                        }
                        drawTierText(tdl, FontTier::Micro, s,
                                     ImVec2(tx + 7.0f * s, btnY + (btnH - lSz.y) * 0.5f),
                                     on ? colPillActTxt : (hov ? colTextPri : colTextSec), tab.title.c_str());
                        if (clicked) rightDockLayout_.activeTab = static_cast<int>(ti);
                        tx += bw + 4.0f * s;
                    }
                    ImGui::SetCursorScreenPos(ImVec2(tx, btnY));
                    ImGui::Dummy(ImVec2(2.0f * s, btnH));
                }
                ImGui::EndChild();

                // 3. Vertically Scrollable Modular Widget Stack (mouse-wheel + scrollbar when widgets overflow!)
                const float stackY = topBarH + slotTabH + 1.0f;
                const float stackH = std::max(40.0f, bodyH - slotTabH - 1.0f);
                ImGui::SetCursorScreenPos(ImVec2(rightDockX, stackY));
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f * s, 8.0f * s));
                ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleColor(ImGuiCol_ChildBg, bgDockV4);
                if (ImGui::BeginChild("##p2_right_scroll", ImVec2(dockW, stackH), false)) {
                    auto& activeTabCfg = rightDockLayout_.tabs[static_cast<std::size_t>(rightDockLayout_.activeTab)];
                    const float cardAvailW = std::max(120.0f, ImGui::GetContentRegionAvail().x);
                    const float cardHdrH = std::round(27.0f * s);
                    const float hSplitH = std::max(7.0f, std::round(7.0f * s));

                    // Inline helpers for the 3 domain-native live glass-cockpit vector widgets:
                    // CarrierDeck, AerialRefuel, EnvTerrain
                    auto drawCarrierDeckWidget = [&]() {
                        if (carrierRoster_.empty()) {
                            ImGui::TextDisabled("当前场景无航母实体");
                            return;
                        }
                        const std::uint32_t selCarId = controls_->selectedCarrierId.load(std::memory_order_relaxed);
                        const CarrierRosterRow* car = &carrierRoster_.front();
                        if (selCarId != 0u) {
                            for (const auto& c : carrierRoster_) {
                                if (c.id == selCarId) { car = &c; break; }
                            }
                        }
                        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colAccentTeal), "%s", car->name.c_str());
                        ImGui::SameLine();
                        ImGui::TextDisabled("%.1fkt", car->speedMs * 1.943844);
                        ImGui::SameLine();
                        const bool followingThis = (selCarId == car->id && selCarId != 0u);
                        if (ImGui::SmallButton(followingThis ? "取消跟随##car_fol" : "跟随##car_fol")) {
                            if (followingThis) {
                                controls_->selectedCarrierId.store(0u, std::memory_order_relaxed);
                            } else {
                                controls_->selectedCarrierId.store(car->id, std::memory_order_relaxed);
                                controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                            }
                        }

                        const ImVec2 avail = ImGui::GetContentRegionAvail();
                        const float totalW = std::max(140.0f, avail.x);
                        const float totalH = std::max(118.0f * s, avail.y - 2.0f * s);
                        const ImVec2 p0 = ImGui::GetCursorScreenPos();
                        const ImVec2 p1(p0.x + totalW, p0.y + totalH);
                        ImGui::InvisibleButton("##w_car_glass", ImVec2(totalW, totalH));
                        ImDrawList* wdl = ImGui::GetWindowDrawList();
                        const float txtH = ImGui::GetTextLineHeight();
                        constexpr float kPiF = 3.14159265f;

                        // Left (~58%): Top-Down Dynamic Carrier Flight Deck Schematic + Arresting Wires + WOD Vector
                        const float leftW = std::clamp(totalW * 0.58f, 118.0f * s, totalW - 96.0f * s);
                        const ImVec2 d0 = p0;
                        const ImVec2 d1(p0.x + leftW, p1.y);
                        wdl->AddRectFilled(d0, d1, IM_COL32(8, 14, 24, 255), 5.0f * s);
                        wdl->AddRect(d0, d1, colDivider, 5.0f * s, ImDrawFlags_None, 1.0f);

                        // Subtle sea-wave horizontal background lines
                        for (int wi = 1; wi <= 4; ++wi) {
                            const float wy = d0.y + (d1.y - d0.y) * (static_cast<float>(wi) / 5.0f);
                            wdl->AddLine(ImVec2(d0.x + 4.0f * s, wy), ImVec2(d1.x - 4.0f * s, wy), IM_COL32(22, 42, 66, 90), 1.0f);
                        }

                        const ImVec2 dc((d0.x + d1.x) * 0.50f, (d0.y + d1.y) * 0.52f);
                        const float deckL = std::min((d1.y - d0.y) * 0.80f, (d1.x - d0.x) * 1.45f);
                        const float deckW = std::min((d1.x - d0.x) * 0.36f, deckL * 0.30f);
                        const float bowY = dc.y - deckL * 0.50f;
                        const float sternY = dc.y + deckL * 0.50f;

                        // Authentic carrier hull/flight deck polygon (port angled sponson + starboard waist)
                        const ImVec2 deckPoly[8] = {
                            {dc.x - deckW * 0.42f, bowY},
                            {dc.x + deckW * 0.42f, bowY},
                            {dc.x + deckW * 0.68f, bowY + deckL * 0.30f},
                            {dc.x + deckW * 0.66f, sternY - deckL * 0.14f},
                            {dc.x + deckW * 0.44f, sternY},
                            {dc.x - deckW * 0.48f, sternY},
                            {dc.x - deckW * 0.92f, bowY + deckL * 0.56f},
                            {dc.x - deckW * 0.80f, bowY + deckL * 0.24f},
                        };
                        wdl->AddConvexPolyFilled(deckPoly, 8, IM_COL32(36, 46, 58, 245));
                        wdl->AddPolyline(deckPoly, 8, IM_COL32(128, 152, 178, 220), ImDrawFlags_Closed, 1.3f * s);

                        // Starboard Island superstructure + Foul/Clear Deck status beacon
                        const ImVec2 isl0(dc.x + deckW * 0.44f, bowY + deckL * 0.52f);
                        const ImVec2 isl1(dc.x + deckW * 0.72f, bowY + deckL * 0.72f);
                        wdl->AddRectFilled(isl0, isl1, IM_COL32(64, 78, 96, 250), 2.0f * s);
                        wdl->AddCircleFilled(ImVec2(isl1.x + 5.0f * s, (isl0.y + isl1.y) * 0.5f), 3.6f * s,
                                            car->foulDeck ? colAmber : colEmerald, 12);

                        // Angled landing strip centerline (port canted)
                        const ImVec2 angA(dc.x + deckW * 0.04f, sternY - 2.0f * s);
                        const ImVec2 angB(dc.x - deckW * 0.64f, bowY + deckL * 0.28f);
                        wdl->AddLine(angA, angB, IM_COL32(238, 242, 248, 165), 1.3f * s);

                        // Arresting wires (3 or 4 wires across angled landing zone)
                        const int nWires = std::clamp(car->totalWireCount, 3, 4);
                        for (int wi = 0; wi < nWires; ++wi) {
                            const float tW = 0.14f + static_cast<float>(wi) * 0.095f;
                            const float wx = angA.x + (angB.x - angA.x) * tW;
                            const float wy = angA.y + (angB.y - angA.y) * tW;
                            const bool engaged = (car->engagedWireCount > 0 && wi == std::min(1, nWires - 1));
                            const ImVec2 wL(wx - deckW * 0.36f, wy - deckW * 0.06f);
                            const ImVec2 wR(wx + deckW * 0.34f, wy + deckW * 0.06f);
                            if (engaged) {
                                // Live V-deflection chevron showing arrested hook pull!
                                const ImVec2 apex(wx - deckW * 0.12f, wy - deckL * 0.13f);
                                wdl->AddLine(wL, apex, colAmber, 2.2f * s);
                                wdl->AddLine(wR, apex, colAmber, 2.2f * s);
                                wdl->AddCircleFilled(apex, 3.0f * s, colEmerald, 10);
                            } else {
                                wdl->AddLine(wL, wR, IM_COL32(180, 198, 218, 200), 1.2f * s);
                            }
                        }

                        // Bow Launch Tracks: STOBAR Ski-Jump chevrons OR CATOBAR Catapult slots
                        if (car->isStobar) {
                            for (int si = 0; si < 3; ++si) {
                                const float sy = bowY + (0.06f + static_cast<float>(si) * 0.055f) * deckL;
                                wdl->AddLine(ImVec2(dc.x - deckW * 0.34f, sy + 4.0f * s), ImVec2(dc.x, sy), colAccentSky, 1.4f * s);
                                wdl->AddLine(ImVec2(dc.x + deckW * 0.34f, sy + 4.0f * s), ImVec2(dc.x, sy), colAccentSky, 1.4f * s);
                            }
                        } else {
                            const int nCat = std::clamp(car->totalCatapultCount, 2, 4);
                            for (int ci = 0; ci < nCat; ++ci) {
                                const bool firing = (ci < car->activeCatapultCount);
                                const ImU32 cCol = firing ? colAccentSky : IM_COL32(148, 172, 198, 155);
                                const float cx = (ci < 2) ? (dc.x + (ci == 0 ? -0.18f : 0.18f) * deckW)
                                                          : (dc.x - (0.30f + 0.20f * static_cast<float>(ci - 2)) * deckW);
                                const float cy0 = (ci < 2) ? (bowY + deckL * 0.36f) : (bowY + deckL * 0.62f);
                                const float cy1 = (ci < 2) ? (bowY + deckL * 0.04f) : (bowY + deckL * 0.30f);
                                wdl->AddLine(ImVec2(cx, cy0), ImVec2(cx, cy1), cCol, firing ? 2.4f * s : 1.4f * s);
                                if (firing) wdl->AddCircleFilled(ImVec2(cx, cy1 + 4.0f * s), 3.0f * s, colAccentSky, 10);
                            }
                        }

                        // Live WOD (Wind-Over-Deck) Vector Arrow at top-left of deck canvas
                        const double wodKt = std::hypot(car->wodHeadMs, car->wodCrossMs) * 1.943844;
                        const float wodAng = static_cast<float>(std::atan2(-car->wodCrossMs, std::max(car->wodHeadMs, 0.1)));
                        const ImVec2 wCen(d0.x + 22.0f * s, d0.y + 22.0f * s);
                        const float wLen = 13.0f * s;
                        const ImVec2 wTail(wCen.x - std::sin(wodAng) * wLen * 0.6f, wCen.y - std::cos(wodAng) * wLen * 0.6f);
                        const ImVec2 wTip(wCen.x + std::sin(wodAng) * wLen * 0.7f, wCen.y + std::cos(wodAng) * wLen * 0.7f);
                        wdl->AddCircle(wCen, 14.0f * s, IM_COL32(38, 62, 88, 175), 20, 1.0f);
                        wdl->AddLine(wTail, wTip, colAccentSky, 2.0f * s);
                        wdl->AddCircleFilled(wTip, 2.6f * s, colAccentSky, 8);
                        char wodTxt[24];
                        std::snprintf(wodTxt, sizeof wodTxt, "WOD %.0fkt", wodKt);
                        wdl->AddText(ImVec2(d0.x + 5.0f * s, d1.y - txtH - 2.0f * s), colAccentSky, wodTxt);
                        const char* deckTag = car->foulDeck ? "FOUL" : "CLEAR";
                        const ImVec2 dsz = ImGui::CalcTextSize(deckTag);
                        wdl->AddText(ImVec2(d1.x - dsz.x - 5.0f * s, d1.y - txtH - 2.0f * s),
                                    car->foulDeck ? colAmber : colEmerald, deckTag);

                        // Right (~42%): Ship Roll/Pitch Clinometer Horizon + Wave Heave + Shaft/Rudder Bars
                        const ImVec2 r0(d1.x + 5.0f * s, p0.y);
                        const ImVec2 r1 = p1;
                        wdl->AddRectFilled(r0, r1, IM_COL32(9, 13, 20, 255), 5.0f * s);
                        wdl->AddRect(r0, r1, colDivider, 5.0f * s, ImDrawFlags_None, 1.0f);

                        const float rw = r1.x - r0.x;
                        const float rh = r1.y - r0.y;
                        const float cRad = std::clamp(std::min(rw * 0.32f, rh * 0.30f), 16.0f * s, 32.0f * s);
                        const ImVec2 hc(r0.x + rw * 0.42f, r0.y + cRad + 8.0f * s);
                        wdl->AddCircleFilled(hc, cRad, IM_COL32(12, 22, 36, 255), 24);
                        // Tilted sea horizon line representing live ship Roll & Pitch
                        const float rollR = static_cast<float>(car->rollDeg * kPiF / 180.0);
                        const float pitchOff = static_cast<float>(std::clamp(car->pitchDeg / 6.0, -0.75, 0.75)) * cRad;
                        const float cosR = std::cos(rollR), sinR = std::sin(rollR);
                        wdl->AddLine(ImVec2(hc.x - cosR * cRad * 0.90f, hc.y + pitchOff - sinR * cRad * 0.90f),
                                    ImVec2(hc.x + cosR * cRad * 0.90f, hc.y + pitchOff + sinR * cRad * 0.90f),
                                    colAccentTeal, 2.0f * s);
                        // Fixed deck silhouette reticle at center
                        wdl->AddLine(ImVec2(hc.x - cRad * 0.45f, hc.y), ImVec2(hc.x + cRad * 0.45f, hc.y), IM_COL32(236, 244, 252, 220), 1.4f * s);
                        wdl->AddCircle(hc, cRad, (std::abs(car->rollDeg) > 3.0 || std::abs(car->pitchDeg) > 1.5) ? colAmber : colDivider, 24, 1.3f * s);

                        // Vertical Wave Heave Bar right of clinometer
                        const float hx0 = r1.x - 16.0f * s;
                        const float hx1 = r1.x - 6.0f * s;
                        const float hy0 = hc.y - cRad;
                        const float hy1 = hc.y + cRad;
                        const float hMid = (hy0 + hy1) * 0.5f;
                        wdl->AddRectFilled(ImVec2(hx0, hy0), ImVec2(hx1, hy1), IM_COL32(18, 28, 42, 240), 2.5f * s);
                        wdl->AddLine(ImVec2(hx0, hMid), ImVec2(hx1, hMid), IM_COL32(94, 118, 144, 210), 1.0f);
                        const float hScale = static_cast<float>(std::max(car->significantWaveHeightM, 1.0));
                        const float hFrac = static_cast<float>(std::clamp(car->heaveM / hScale, -1.0, 1.0));
                        const float hyVal = hMid - hFrac * (cRad * 0.92f);
                        wdl->AddRectFilled(ImVec2(hx0 + 1.0f, std::min(hMid, hyVal)), ImVec2(hx1 - 1.0f, std::max(hMid, hyVal)), colAccentSky, 1.5f * s);

                        // Live numeric readouts + Shaft Power & Rudder bars at bottom of right box
                        const float infoY = hc.y + cRad + 4.0f * s;
                        char attBuf[32];
                        std::snprintf(attBuf, sizeof attBuf, "倾%+.1f° 纵%+.1f°", car->rollDeg, car->pitchDeg);
                        wdl->AddText(ImVec2(r0.x + 5.0f * s, infoY), IM_COL32(204, 220, 236, 245), attBuf);

                        const float barY = std::min(r1.y - 16.0f * s, infoY + txtH + 4.0f * s);
                        const float bx0 = r0.x + 6.0f * s, bx1 = r1.x - 6.0f * s;
                        if (barY + 12.0f * s <= r1.y) {
                            const float bw = std::max(20.0f, bx1 - bx0);
                            wdl->AddRectFilled(ImVec2(bx0, barY), ImVec2(bx1, barY + 5.0f * s), IM_COL32(20, 30, 44, 240), 2.0f * s);
                            wdl->AddRectFilled(ImVec2(bx0, barY), ImVec2(bx0 + bw * static_cast<float>(std::clamp(car->shaftPowerFrac, 0.0, 1.0)), barY + 5.0f * s), colEmerald, 2.0f * s);
                            const float rudY = barY + 7.5f * s;
                            const float rMid = (bx0 + bx1) * 0.5f;
                            const float rudX = rMid + static_cast<float>(std::clamp(car->rudderDeg / 35.0, -1.0, 1.0)) * (bw * 0.48f);
                            wdl->AddRectFilled(ImVec2(bx0, rudY), ImVec2(bx1, rudY + 4.5f * s), IM_COL32(20, 30, 44, 240), 2.0f * s);
                            wdl->AddLine(ImVec2(rMid, rudY), ImVec2(rMid, rudY + 4.5f * s), IM_COL32(110, 130, 152, 200), 1.0f);
                            wdl->AddRectFilled(ImVec2(std::min(rMid, rudX), rudY), ImVec2(std::max(rMid, rudX), rudY + 4.5f * s), colAmber, 1.5f * s);
                        }
                    };

                    auto drawAerialRefuelWidget = [&]() {
                        if (refuelTelemetry_.empty()) {
                            ImGui::TextDisabled("当前场景无空中加油作业编队");
                            return;
                        }
                        const ImVec2 avail = ImGui::GetContentRegionAvail();
                        const float totalW = std::max(140.0f, avail.x);
                        const std::size_t nRigs = std::min<std::size_t>(refuelTelemetry_.size(), 2u);
                        const float gapY = 5.0f * s;
                        const float cardH = std::max(72.0f * s, (avail.y - gapY * static_cast<float>(nRigs - 1u) - 2.0f * s) / static_cast<float>(nRigs));
                        const float txtH = ImGui::GetTextLineHeight();
                        constexpr float kPiF = 3.14159265f;

                        for (std::size_t ri = 0; ri < nRigs; ++ri) {
                            const auto& rf = refuelTelemetry_[ri];
                            const ImVec2 c0 = ImGui::GetCursorScreenPos();
                            const ImVec2 c1(c0.x + totalW, c0.y + cardH);
                            char btnId[32];
                            std::snprintf(btnId, sizeof btnId, "##w_rf_glass_%zu", ri);
                            ImGui::InvisibleButton(btnId, ImVec2(totalW, cardH));
                            ImDrawList* wdl = ImGui::GetWindowDrawList();

                            wdl->AddRectFilled(c0, c1, IM_COL32(9, 13, 20, 255), 5.0f * s);
                            wdl->AddRect(c0, c1, rf.inContact ? colEmerald : colDivider, 5.0f * s, ImDrawFlags_None, rf.inContact ? 1.4f : 1.0f);

                            // Header line: Tanker -> Receiver (clipped cleanly before status badge!)
                            const char* stBadge = rf.impactWarning ? "撞击/脱开!"
                                                : rf.hoseWhipActive ? "软管甩鞭!"
                                                : rf.inContact ? (rf.isBoom ? "硬管输油" : "软管输油")
                                                : (rf.deployed ? (rf.isBoom ? "硬管待接" : "锥套放出") : "收拢");
                            const ImU32 stCol = rf.impactWarning ? colRose
                                              : rf.hoseWhipActive ? colAmber
                                              : rf.inContact ? colEmerald
                                              : (rf.deployed ? colAmber : colTextMut);
                            const ImVec2 bsz = ImGui::CalcTextSize(stBadge);
                            const float badgeX = c1.x - 6.0f * s - bsz.x;
                            wdl->AddText(ImVec2(badgeX, c0.y + 3.0f * s), stCol, stBadge);
                            char hdr[80];
                            std::snprintf(hdr, sizeof hdr, "%s -> %s",
                                          rf.tankerCallsign.empty() ? "加油机" : rf.tankerCallsign.c_str(),
                                          rf.receiverCallsign.empty() ? "待位" : rf.receiverCallsign.c_str());
                            wdl->PushClipRect(c0, ImVec2(std::max(c0.x + 12.0f * s, badgeX - 5.0f * s), c0.y + txtH + 6.0f * s), true);
                            wdl->AddText(ImVec2(c0.x + 6.0f * s, c0.y + 3.0f * s), IM_COL32(226, 236, 246, 250), hdr);
                            wdl->PopClipRect();

                            const float bodyY0 = c0.y + txtH + 6.0f * s;
                            const float bodyY1 = c1.y - 4.0f * s;
                            const float rfBodyH = std::max(36.0f * s, bodyY1 - bodyY0);

                            // 1. Left (~24%): Illuminated Belly PDL (Pilot Director Lights: UP/DN + FWD/AFT)
                            const float pdlW = std::clamp(totalW * 0.24f, 44.0f * s, 72.0f * s);
                            const ImVec2 pd0(c0.x + 5.0f * s, bodyY0);
                            const ImVec2 pd1(pd0.x + pdlW, bodyY1);
                            wdl->AddRectFilled(pd0, pd1, IM_COL32(14, 20, 30, 245), 3.0f * s);
                            const float lenFrac = static_cast<float>(std::clamp(rf.lengthM / std::max(rf.maxLengthM, 1.0), 0.0, 1.0));
                            int upIdx = 2;
                            int fwIdx = 2;
                            if (rf.hasNativePdl) {
                                upIdx = std::clamp(rf.pdlUpDown + 2, 0, 4);
                                fwIdx = std::clamp(rf.pdlFwdAft + 2, 0, 4);
                            } else {
                                // Legacy fallback only when viewing pre-extension recordings without native PDL bands
                                const float elErrNorm = static_cast<float>(std::clamp((rf.elDeg - (-30.0)) / 14.0, -1.0, 1.0));
                                const float lenErrNorm = std::clamp((lenFrac - 0.70f) / 0.28f, -1.0f, 1.0f);
                                upIdx = std::clamp(static_cast<int>(std::lround((1.0f - elErrNorm) * 2.0f)), 0, 4);
                                fwIdx = std::clamp(static_cast<int>(std::lround((lenErrNorm + 1.0f) * 2.0f)), 0, 4);
                            }
                            const float ledX0 = pd0.x + 6.0f * s, ledX1 = pd0.x + pdlW * 0.46f;
                            const float ledX2 = pd0.x + pdlW * 0.54f, ledX3 = pd1.x - 6.0f * s;
                            for (int li = 0; li < 5; ++li) {
                                const float ly0 = pd0.y + 3.0f * s + static_cast<float>(li) * ((rfBodyH - 6.0f * s) / 5.0f);
                                const float ly1 = ly0 + std::max(3.0f * s, (rfBodyH - 14.0f * s) / 5.0f);
                                const bool activeU = rf.deployed && (li == upIdx);
                                const bool activeF = rf.deployed && (li == fwIdx);
                                const ImU32 uCol = (li == 2) ? colEmerald : (li == 0 || li == 4 ? colRose : colAmber);
                                wdl->AddRectFilled(ImVec2(ledX0, ly0), ImVec2(ledX1, ly1), activeU ? uCol : IM_COL32(28, 38, 52, 180), 1.5f * s);
                                wdl->AddRectFilled(ImVec2(ledX2, ly0), ImVec2(ledX3, ly1), activeF ? uCol : IM_COL32(28, 38, 52, 180), 1.5f * s);
                            }

                            // 2. Center (~48%): Side-Profile Mechanical Refueling Envelope Box + Live Boom/Drogue Geometry
                            const float flowW = std::clamp(totalW * 0.26f, 52.0f * s, 84.0f * s);
                            const ImVec2 env0(pd1.x + 5.0f * s, bodyY0);
                            const ImVec2 env1(c1.x - flowW - 10.0f * s, bodyY1);
                            wdl->AddRectFilled(env0, env1, IM_COL32(10, 18, 28, 250), 3.0f * s);
                            wdl->PushClipRect(env0, env1, true);
                            const float ew = std::max(30.0f, env1.x - env0.x);
                            const float eh = std::max(24.0f, env1.y - env0.y);
                            // Tanker tail pivot at top-right (flying right -> receiver trails aft-left & below!)
                            const ImVec2 piv(env1.x - 10.0f * s, env0.y + 8.0f * s);
                            // Green safe contact envelope zone + amber outer margin
                            const ImVec2 safe0(env0.x + ew * 0.14f, env0.y + eh * 0.34f);
                            const ImVec2 safe1(env0.x + ew * 0.56f, env0.y + eh * 0.84f);
                            wdl->AddRectFilled(safe0, safe1, IM_COL32(18, 72, 52, 95), 2.0f * s);
                            wdl->AddRect(safe0, safe1, IM_COL32(52, 211, 153, 175), 2.0f * s, ImDrawFlags_None, 1.0f);

                            // Live tip coordinates from actual lengthM & elDeg
                            const float elRad = static_cast<float>(std::clamp(-rf.elDeg, 5.0, 55.0) * kPiF / 180.0);
                            const float pxLen = std::max(10.0f * s, lenFrac * std::min(ew * 0.82f, eh * 1.35f));
                            const ImVec2 tip(piv.x - std::cos(elRad) * pxLen, piv.y + std::sin(elRad) * pxLen);
                            if (rf.deployed) {
                                if (rf.isBoom) {
                                    // Rigid telescoping flying boom + ruddervator V-tail tick
                                    wdl->AddLine(piv, tip, rf.inContact ? colEmerald : colAccentSky, 2.4f * s);
                                    const ImVec2 mid((piv.x + tip.x) * 0.55f, (piv.y + tip.y) * 0.55f);
                                    wdl->AddLine(ImVec2(mid.x - 3.0f * s, mid.y - 4.0f * s), ImVec2(mid.x + 3.0f * s, mid.y + 4.0f * s), colAmber, 1.6f * s);
                                } else {
                                    // Side-profile drogue curve driven strictly by native simulated Mode 1 vertical sag!
                                    const float sagPx = static_cast<float>(std::clamp(rf.hoseMode1VertM, -1.2, 3.0)) * (eh * 0.16f);
                                    const ImVec2 ctrl((piv.x + tip.x) * 0.5f, (piv.y + tip.y) * 0.5f + sagPx);
                                    const ImU32 hoseCol = rf.impactWarning ? colRose
                                                        : rf.hoseWhipActive ? colAmber
                                                        : rf.inContact ? colEmerald : IM_COL32(204, 218, 232, 235);
                                    wdl->AddBezierQuadratic(piv, ctrl, tip, hoseCol, 1.8f * s, 16);
                                    wdl->AddTriangleFilled(tip, ImVec2(tip.x - 6.0f * s, tip.y - 4.0f * s), ImVec2(tip.x - 6.0f * s, tip.y + 4.0f * s),
                                                          rf.inContact ? colEmerald : (rf.impactWarning ? colRose : colAmber));
                                }
                                wdl->AddCircleFilled(tip, 2.8f * s, rf.inContact ? colEmerald : colAmber, 10);
                                if (rf.inContact) {
                                    wdl->AddCircle(tip, 6.2f * s, colEmerald, 14, 1.4f * s);
                                }
                            }
                            wdl->AddCircleFilled(piv, 2.5f * s, IM_COL32(180, 200, 222, 230), 8);
                            char geomBuf[40];
                            std::snprintf(geomBuf, sizeof geomBuf, "%.1fm · %+.0f°", rf.lengthM, rf.elDeg);
                            wdl->AddText(ImVec2(env0.x + 4.0f * s, env0.y + 2.0f * s), IM_COL32(148, 176, 204, 230), geomBuf);
                            wdl->PopClipRect();

                            // 3. Right (~26%): Circular Fuel Flowmeter Ring + Cumulative Transferred kg
                            const ImVec2 fl0(env1.x + 5.0f * s, bodyY0);
                            const ImVec2 fl1(c1.x - 5.0f * s, bodyY1);
                            wdl->AddRectFilled(fl0, fl1, IM_COL32(12, 18, 28, 245), 3.0f * s);
                            const float fRad = std::clamp(std::min((fl1.x - fl0.x) * 0.36f, (fl1.y - fl0.y) * 0.34f), 11.0f * s, 22.0f * s);
                            const ImVec2 fc((fl0.x + fl1.x) * 0.5f, fl0.y + fRad + 5.0f * s);
                            const float fFrac = static_cast<float>(std::clamp(rf.flowRateKgS / (rf.isBoom ? 45.0 : 22.0), 0.0, 1.0));
                            wdl->AddCircle(fc, fRad, IM_COL32(28, 42, 58, 230), 20, 3.2f * s);
                            if (fFrac > 0.01f) {
                                wdl->PathClear();
                                wdl->PathArcTo(fc, fRad, -kPiF * 0.5f, -kPiF * 0.5f + 2.0f * kPiF * fFrac, 24);
                                wdl->PathStroke(colEmerald, ImDrawFlags_None, 3.4f * s);
                            }
                            char fVal[16];
                            std::snprintf(fVal, sizeof fVal, "%.0f", rf.flowRateKgS);
                            const ImVec2 fvsz = ImGui::CalcTextSize(fVal);
                            wdl->AddText(ImVec2(fc.x - fvsz.x * 0.5f, fc.y - fvsz.y * 0.5f),
                                        rf.inContact ? colEmerald : IM_COL32(180, 198, 218, 230), fVal);
                            char xferBuf[24];
                            std::snprintf(xferBuf, sizeof xferBuf, "%.0fkg", rf.transferredKg);
                            const ImVec2 xsz = ImGui::CalcTextSize(xferBuf);
                            wdl->AddText(ImVec2(fc.x - xsz.x * 0.5f, fl1.y - txtH - 1.0f * s), colAccentSky, xferBuf);

                            if (ri + 1u < nRigs) ImGui::Dummy(ImVec2(0.0f, gapY));
                        }
                    };

                    auto drawEnvTerrainWidget = [&]() {
                        const auto& e = envTelemetry_;
                        // Update rolling 48-sample terrain-clearance history sparkline (~4 Hz)
                        if (e.hasFocusedAircraft) {
                            if (envTerrainLastCallsign_ != e.focusedCallsign || liveSimTimeS_ + 0.5 < envTerrainLastSampleS_) {
                                envTerrainHistory_.clear();
                                envTerrainLastCallsign_ = e.focusedCallsign;
                                envTerrainLastSampleS_ = -1.0;
                            }
                            if (envTerrainHistory_.empty() || (liveSimTimeS_ - envTerrainLastSampleS_) >= 0.25) {
                                envTerrainHistory_.emplace_back(static_cast<float>(e.aircraftAltMslM), static_cast<float>(e.terrainElevMslM));
                                while (envTerrainHistory_.size() > 48u) envTerrainHistory_.pop_front();
                                envTerrainLastSampleS_ = liveSimTimeS_;
                            }
                        } else {
                            envTerrainHistory_.clear();
                        }

                        const ImVec2 avail = ImGui::GetContentRegionAvail();
                        const float totalW = std::max(140.0f, avail.x);
                        const float totalH = std::max(120.0f * s, avail.y - 2.0f * s);
                        const ImVec2 p0 = ImGui::GetCursorScreenPos();
                        const ImVec2 p1(p0.x + totalW, p0.y + totalH);
                        ImGui::InvisibleButton("##w_env_glass", ImVec2(totalW, totalH));
                        ImDrawList* wdl = ImGui::GetWindowDrawList();
                        const float txtH = ImGui::GetTextLineHeight();
                        constexpr float kPiF = 3.14159265f;

                        const float stripH = std::clamp(totalH * 0.24f, 24.0f * s, 34.0f * s);
                        const float topH = std::max(72.0f * s, totalH - stripH - 5.0f * s);

                        // 1. Top-Left (~56%): Live TAWS Terrain-Clearance Vertical Cross-Section
                        const float tawsW = std::clamp(totalW * 0.56f, 114.0f * s, totalW - 96.0f * s);
                        const ImVec2 t0 = p0;
                        const ImVec2 t1(p0.x + tawsW, p0.y + topH);
                        wdl->AddRectFilled(t0, t1, IM_COL32(8, 13, 21, 255), 5.0f * s);
                        wdl->PushClipRect(t0, t1, true);

                        const char* tawsLbl = !e.hasFocusedAircraft ? "地形剖面 (待聚焦)"
                                            : e.tawsWarning         ? "TAWS 拉起告警!"
                                            : e.onGround            ? "接地滑行"
                                                                    : "TAWS 净空安全";
                        const ImU32 tawsCol = !e.hasFocusedAircraft ? colTextMut
                                            : e.tawsWarning         ? colRose
                                            : e.onGround            ? colAmber
                                                                    : colEmerald;
                        wdl->AddText(ImVec2(t0.x + 6.0f * s, t0.y + 3.0f * s), tawsCol, tawsLbl);

                        const float gx0 = t0.x + 5.0f * s, gx1 = t1.x - 5.0f * s;
                        const float gy0 = t0.y + txtH + 6.0f * s, gy1 = t1.y - txtH - 4.0f * s;
                        if (e.hasFocusedAircraft && !envTerrainHistory_.empty() && gy1 > gy0 + 16.0f * s) {
                            float minZ = envTerrainHistory_.front().second;
                            float maxZ = envTerrainHistory_.front().first;
                            for (const auto& pt : envTerrainHistory_) {
                                minZ = std::min({minZ, pt.first, pt.second});
                                maxZ = std::max({maxZ, pt.first, pt.second});
                            }
                            minZ = std::max(0.0f, minZ - 40.0f);
                            maxZ = std::max(minZ + 220.0f, maxZ + 80.0f);
                            auto yOf = [&](float z) {
                                return gy1 - std::clamp((z - minZ) / (maxZ - minZ), 0.0f, 1.0f) * (gy1 - gy0);
                            };
                            const std::size_t n = envTerrainHistory_.size();
                            const float stepX = (n > 1u) ? ((gx1 - gx0) / static_cast<float>(n - 1u)) : 0.0f;

                            // Filled DEM terrain silhouette + GPWS caution band (+120 m above DEM)
                            for (std::size_t i = 0; i + 1u < n; ++i) {
                                const float xA = gx0 + static_cast<float>(i) * stepX;
                                const float xB = gx0 + static_cast<float>(i + 1u) * stepX;
                                const float yTA = yOf(envTerrainHistory_[i].second);
                                const float yTB = yOf(envTerrainHistory_[i + 1u].second);
                                const float yGA = yOf(envTerrainHistory_[i].second + 120.0f);
                                const float yGB = yOf(envTerrainHistory_[i + 1u].second + 120.0f);
                                wdl->AddQuadFilled(ImVec2(xA, yTA), ImVec2(xB, yTB), ImVec2(xB, gy1), ImVec2(xA, gy1), IM_COL32(34, 68, 48, 175));
                                wdl->AddLine(ImVec2(xA, yTA), ImVec2(xB, yTB), IM_COL32(82, 196, 124, 225), 1.5f * s);
                                wdl->AddLine(ImVec2(xA, yGA), ImVec2(xB, yGB), IM_COL32(245, 168, 42, 115), 1.0f);
                                // Aircraft flight-path track line
                                const float yAA = yOf(envTerrainHistory_[i].first);
                                const float yAB = yOf(envTerrainHistory_[i + 1u].first);
                                wdl->AddLine(ImVec2(xA, yAA), ImVec2(xB, yAB), colAccentSky, 1.8f * s);
                            }
                            const float curX = (n > 1u) ? gx1 : (gx0 + gx1) * 0.5f;
                            const float curY = yOf(static_cast<float>(e.aircraftAltMslM));
                            wdl->AddCircleFilled(ImVec2(curX, curY), 3.2f * s, e.tawsWarning ? colRose : colAccentSky, 10);
                            // Vertical flight-path velocity tick
                            const float vzDy = static_cast<float>(std::clamp(-e.verticalSpeedMs * 0.45, -14.0, 14.0)) * s;
                            wdl->AddLine(ImVec2(curX, curY), ImVec2(curX - 8.0f * s, curY - vzDy), IM_COL32(236, 246, 255, 220), 1.4f * s);

                            char aglBuf[40];
                            std::snprintf(aglBuf, sizeof aglBuf, "AGL %.0fm · 地形 %.0fm",
                                          e.clearanceAglM, e.terrainElevMslM);
                            wdl->AddText(ImVec2(t0.x + 6.0f * s, t1.y - txtH - 2.0f * s), IM_COL32(186, 212, 234, 240), aglBuf);
                        } else {
                            wdl->AddText(ImVec2(t0.x + 8.0f * s, (t0.y + t1.y) * 0.5f), colTextMut, "无聚焦载具采样");
                        }
                        wdl->PopClipRect();
                        wdl->AddRect(t0, t1, e.tawsWarning ? colRose : colDivider, 5.0f * s, ImDrawFlags_None, e.tawsWarning ? 1.5f : 1.0f);

                        // 2. Top-Right (~44%): 360-Deg Vector Wind-Rose Compass & Sun Elevation Indicator
                        const ImVec2 w0(t1.x + 5.0f * s, p0.y);
                        const ImVec2 w1(p1.x, p0.y + topH);
                        wdl->AddRectFilled(w0, w1, IM_COL32(9, 13, 20, 255), 5.0f * s);
                        wdl->AddRect(w0, w1, colDivider, 5.0f * s, ImDrawFlags_None, 1.0f);

                        const float cRad = std::clamp(std::min((w1.x - w0.x) * 0.34f, (w1.y - w0.y - txtH) * 0.38f), 16.0f * s, 34.0f * s);
                        const ImVec2 wc((w0.x + w1.x) * 0.5f, w0.y + cRad + 8.0f * s);
                        wdl->AddCircleFilled(wc, cRad, IM_COL32(12, 20, 32, 255), 28);
                        wdl->AddCircle(wc, cRad, IM_COL32(52, 78, 108, 220), 28, 1.3f * s);
                        for (int deg = 0; deg < 360; deg += 45) {
                            const float a = static_cast<float>(deg) * kPiF / 180.0f - kPiF * 0.5f;
                            const float rIn = (deg % 90 == 0) ? (cRad * 0.78f) : (cRad * 0.88f);
                            wdl->AddLine(ImVec2(wc.x + std::cos(a) * rIn, wc.y + std::sin(a) * rIn),
                                        ImVec2(wc.x + std::cos(a) * cRad, wc.y + std::sin(a) * cRad),
                                        IM_COL32(110, 140, 172, 200), (deg % 90 == 0) ? 1.5f * s : 1.0f);
                        }
                        wdl->AddText(ImVec2(wc.x - 3.5f * s, wc.y - cRad - 2.0f * s), IM_COL32(180, 210, 238, 235), "N");

                        // Meteorological Wind Vector Arrow pointing FROM windFromDeg toward center
                        const float wFromRad = static_cast<float>(e.windFromDeg * kPiF / 180.0) - kPiF * 0.5f;
                        const ImVec2 arrowStart(wc.x + std::cos(wFromRad) * (cRad * 0.84f), wc.y + std::sin(wFromRad) * (cRad * 0.84f));
                        const ImVec2 arrowEnd(wc.x - std::cos(wFromRad) * (cRad * 0.52f), wc.y - std::sin(wFromRad) * (cRad * 0.52f));
                        wdl->AddLine(arrowStart, arrowEnd, colAccentSky, 2.2f * s);
                        wdl->AddCircleFilled(arrowEnd, 3.0f * s, colAccentSky, 10);
                        // Sun dot on horizon ring scaled by solar local hour
                        const float sunAng = static_cast<float>((e.solarLocalHours - 6.0) / 12.0 * kPiF) - kPiF;
                        if (e.sunElevationDeg > -5.0) {
                            wdl->AddCircleFilled(ImVec2(wc.x + std::cos(sunAng) * (cRad + 2.0f * s),
                                                       wc.y + std::sin(sunAng) * (cRad + 2.0f * s)),
                                                3.2f * s, colAmber, 10);
                        }

                        char windTxt[36];
                        std::snprintf(windTxt, sizeof windTxt, "%03.0f° %.0fkt (%.0fm/s)",
                                      std::fmod(e.windFromDeg + 360.0, 360.0), e.windSpeedMs * 1.943844, e.windSpeedMs);
                        const ImVec2 wsz = ImGui::CalcTextSize(windTxt);
                        wdl->AddText(ImVec2(wc.x - wsz.x * 0.5f, w1.y - txtH - 2.0f * s), colAccentSky, windTxt);

                        // 3. Bottom Strip: ISA Atmosphere, Cloud Cover Bar & Sea State
                        const ImVec2 b0(p0.x, t1.y + 5.0f * s);
                        const ImVec2 b1 = p1;
                        wdl->AddRectFilled(b0, b1, IM_COL32(9, 13, 20, 255), 5.0f * s);
                        wdl->AddRect(b0, b1, colDivider, 5.0f * s, ImDrawFlags_None, 1.0f);
                        char isaBuf[80];
                        std::snprintf(isaBuf, sizeof isaBuf, "%.0fhPa · %.1f°C · 云%.0f%% · %s · SS%d",
                                      e.seaLevelPressureHpa, e.seaLevelTempC, e.cloudCover * 100.0,
                                      formatSolarClock(e.solarLocalHours).c_str(), e.seaState);
                        wdl->AddText(ImVec2(b0.x + 7.0f * s, b0.y + (stripH - txtH) * 0.5f), IM_COL32(198, 218, 238, 245), isaBuf);
                    };

                    if (activeTabCfg.widgets.empty()) {
                        ImGui::Dummy(ImVec2(0.0f, 24.0f * s));
                        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextSec), "当前标签页尚未添加任何小面板");
                        ImGui::Dummy(ImVec2(0.0f, 10.0f * s));
                        if (ImGui::Button("+ 从小面板库添加##p2_empty_add")) {
                            const int idx = std::clamp(rightDockLayout_.activeTab, 0, static_cast<int>(rightDockLayout_.tabs.size()) - 1);
                            rightTabModalOpen_ = true;
                            rightTabModalFocusInput_ = false;
                            rightTabModalIsNew_ = false;
                            rightTabEditIndex_ = idx;
                            std::snprintf(rightTabNameBuf_, sizeof rightTabNameBuf_, "%s", activeTabCfg.title.c_str());
                            rightTabDraftWidgets_ = activeTabCfg.widgets;
                        }
                    } else {
                        int removeIdx = -1;
                        int swapIdxA = -1, swapIdxB = -1;
                        for (std::size_t wi = 0; wi < activeTabCfg.widgets.size(); ++wi) {
                            auto& wItem = activeTabCfg.widgets[wi];
                            const auto& wMeta = rightWidgetMeta(wItem.id);
                            const float bodyCardH = std::round(std::clamp(wItem.heightPx, wMeta.minHeightPx, kMaxRightWidgetHeightPx) * s);

                            ImGui::PushID(static_cast<int>(wi * 100u + static_cast<std::size_t>(wItem.id)));
                            ImDrawList* sdl = ImGui::GetWindowDrawList();
                            const ImVec2 cardLo = ImGui::GetCursorScreenPos();
                            const ImVec2 cardHi(cardLo.x + cardAvailW, cardLo.y + cardHdrH + bodyCardH);

                            // Card outer frame + header strip
                            sdl->AddRectFilled(cardLo, ImVec2(cardHi.x, cardLo.y + cardHdrH), colCardElev, 6.0f * s, ImDrawFlags_RoundCornersTop);
                            sdl->AddRectFilled(ImVec2(cardLo.x, cardLo.y + cardHdrH), cardHi, colCardBg, 6.0f * s, ImDrawFlags_RoundCornersBottom);
                            sdl->AddLine(ImVec2(cardLo.x, cardLo.y + cardHdrH), ImVec2(cardHi.x, cardLo.y + cardHdrH), colDivider, 1.0f);

                            const ImU32 catDotCol = (static_cast<int>(wItem.id) <= 3) ? colAccentSky
                                                  : (static_cast<int>(wItem.id) <= 6) ? colEmerald
                                                  : (static_cast<int>(wItem.id) <= 8) ? colAmber
                                                                                      : colAccentTeal;
                            sdl->AddCircleFilled(ImVec2(cardLo.x + 10.0f * s, cardLo.y + cardHdrH * 0.5f), 3.0f * s, catDotCol, 10);
                            const ImVec2 wtSz = calcTierText(FontTier::Micro, s, wMeta.titleZh);
                            drawTierText(sdl, FontTier::Micro, s,
                                         ImVec2(cardLo.x + 18.0f * s, cardLo.y + (cardHdrH - wtSz.y) * 0.5f),
                                         colTextPri, wMeta.titleZh);

                            // Quick card header action buttons: [↑] [↓] [×]
                            const float actBtnW = std::round(20.0f * s);
                            const float actBtnH = std::round(20.0f * s);
                            const float actY = cardLo.y + (cardHdrH - actBtnH) * 0.5f;
                            float actX = cardHi.x - 5.0f * s - actBtnW;

                            ImGui::SetCursorScreenPos(ImVec2(actX, actY));
                            const bool rmClick = ImGui::InvisibleButton("##w_rm", ImVec2(actBtnW, actBtnH));
                            const bool rmHov = ImGui::IsItemHovered();
                            if (rmHov) {
                                sdl->AddRectFilled(ImVec2(actX, actY), ImVec2(actX + actBtnW, actY + actBtnH), colChipHover, 4.0f * s);
                                ImGui::SetTooltip("从当前标签页移除");
                            }
                            drawCrossIcon(sdl, actX + actBtnW * 0.5f, actY + actBtnH * 0.5f, 3.4f * s, rmHov ? colRose : colTextMut, s * 0.85f);
                            if (rmClick) removeIdx = static_cast<int>(wi);

                            if (wi + 1u < activeTabCfg.widgets.size()) {
                                actX -= actBtnW + 2.0f * s;
                                ImGui::SetCursorScreenPos(ImVec2(actX, actY));
                                const bool dnClick = ImGui::InvisibleButton("##w_dn", ImVec2(actBtnW, actBtnH));
                                const bool dnHov = ImGui::IsItemHovered();
                                if (dnHov) {
                                    sdl->AddRectFilled(ImVec2(actX, actY), ImVec2(actX + actBtnW, actY + actBtnH), colChipHover, 4.0f * s);
                                    ImGui::SetTooltip("下移小面板");
                                }
                                const ImVec2 dSz = calcTierText(FontTier::Micro, s, "↓");
                                drawTierText(sdl, FontTier::Micro, s, ImVec2(actX + (actBtnW - dSz.x) * 0.5f, actY + (actBtnH - dSz.y) * 0.5f),
                                             dnHov ? colTextPri : colTextMut, "↓");
                                if (dnClick) { swapIdxA = static_cast<int>(wi); swapIdxB = static_cast<int>(wi + 1u); }
                            }
                            if (wi > 0u) {
                                actX -= actBtnW + 2.0f * s;
                                ImGui::SetCursorScreenPos(ImVec2(actX, actY));
                                const bool upClick = ImGui::InvisibleButton("##w_up", ImVec2(actBtnW, actBtnH));
                                const bool upHov = ImGui::IsItemHovered();
                                if (upHov) {
                                    sdl->AddRectFilled(ImVec2(actX, actY), ImVec2(actX + actBtnW, actY + actBtnH), colChipHover, 4.0f * s);
                                    ImGui::SetTooltip("上移小面板");
                                }
                                const ImVec2 uSz = calcTierText(FontTier::Micro, s, "↑");
                                drawTierText(sdl, FontTier::Micro, s, ImVec2(actX + (actBtnW - uSz.x) * 0.5f, actY + (actBtnH - uSz.y) * 0.5f),
                                             upHov ? colTextPri : colTextMut, "↑");
                                if (upClick) { swapIdxA = static_cast<int>(wi - 1u); swapIdxB = static_cast<int>(wi); }
                            }

                            // Card Body Child Window
                            ImGui::SetCursorScreenPos(ImVec2(cardLo.x + 1.0f, cardLo.y + cardHdrH + 1.0f));
                            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0f * s, 6.0f * s));
                            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6.0f * s, 4.0f * s));
                            ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                            char bodyId[40];
                            std::snprintf(bodyId, sizeof bodyId, "##w_body_%zu", wi);
                            if (ImGui::BeginChild(bodyId, ImVec2(cardAvailW - 2.0f, bodyCardH - 2.0f),
                                                  ImGuiChildFlags_AlwaysUseWindowPadding)) {
                                ImGui::SetWindowFontScale(curPanelScale);
                                switch (wItem.id) {
                                case RightWidgetId::Hsd:
                                    if (avionicsProvider_) avionicsProvider_->drawInlineHsdBody(curPanelScale);
                                    break;
                                case RightWidgetId::Radar:
                                    if (missionProvider_) missionProvider_->drawInlineRadarBody(curPanelScale);
                                    break;
                                case RightWidgetId::RangeDoppler:
                                    if (missionProvider_) missionProvider_->drawInlineRangeDopplerBody(curPanelScale);
                                    break;
                                case RightWidgetId::RwrEw:
                                    if (missionProvider_) missionProvider_->drawInlineRwrEwBody(curPanelScale);
                                    break;
                                case RightWidgetId::Pfd:
                                    if (missionProvider_) missionProvider_->drawInlinePfdBody(curPanelScale);
                                    break;
                                case RightWidgetId::PropulsionFuel:
                                    if (missionProvider_) {
                                        missionProvider_->drawInlinePropulsionBody(
                                            curPanelScale, avionicsProvider_ ? avionicsProvider_->ownSmsCg() : nullptr);
                                    }
                                    break;
                                case RightWidgetId::AirframeGear:
                                    if (missionProvider_) missionProvider_->drawInlineAirframeGearBody(curPanelScale);
                                    break;
                                case RightWidgetId::WeaponsSms:
                                    if (avionicsProvider_) avionicsProvider_->drawInlineWeaponsSmsBody(curPanelScale);
                                    break;
                                case RightWidgetId::DatalinkC2:
                                    if (avionicsProvider_) avionicsProvider_->drawInlineDatalinkC2Body(curPanelScale);
                                    break;
                                case RightWidgetId::CarrierDeck:
                                    drawCarrierDeckWidget();
                                    break;
                                case RightWidgetId::AerialRefuel:
                                    drawAerialRefuelWidget();
                                    break;
                                case RightWidgetId::EnvTerrain:
                                    drawEnvTerrainWidget();
                                    break;
                                case RightWidgetId::TelemetryCurves:
                                    if (avionicsProvider_) avionicsProvider_->drawInlineTelemetryCurvesBody(curPanelScale);
                                    break;
                                case RightWidgetId::Count:
                                default:
                                    break;
                                }
                            }
                            ImGui::EndChild();
                            ImGui::PopStyleColor(1);
                            ImGui::PopStyleVar(2);

                            sdl->AddRect(cardLo, cardHi, colDivider, 6.0f * s, 1.0f, ImDrawFlags_None);

                            // Interactive 7px NS-resize horizontal splitter beneath EVERY widget card!
                            ImGui::SetCursorScreenPos(ImVec2(cardLo.x, cardHi.y));
                            ImGui::InvisibleButton("##w_hsplit", ImVec2(cardAvailW, hSplitH));
                            const bool hsHov = ImGui::IsItemHovered();
                            const bool hsAct = ImGui::IsItemActive();
                            if (hsHov || hsAct) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
                            if (hsAct) {
                                wItem.heightPx = std::clamp(
                                    wItem.heightPx + io.MouseDelta.y / std::max(0.5f, s),
                                    wMeta.minHeightPx, kMaxRightWidgetHeightPx);
                            }
                            const float gripY = cardHi.y + hSplitH * 0.5f;
                            const float gripHalfW = (hsHov || hsAct) ? (cardAvailW * 0.42f) : (22.0f * s);
                            const float gripMidX = cardLo.x + cardAvailW * 0.5f;
                            sdl->AddLine(ImVec2(gripMidX - gripHalfW, gripY), ImVec2(gripMidX + gripHalfW, gripY),
                                         (hsHov || hsAct) ? colAccentSky : colDividerStr, (hsHov || hsAct) ? 2.2f : 1.5f);
                            if (hsHov && !hsAct) ImGui::SetTooltip("上下拖拽调整此小面板高度");

                            ImGui::PopID();
                        }
                        if (removeIdx >= 0 && static_cast<std::size_t>(removeIdx) < activeTabCfg.widgets.size()) {
                            activeTabCfg.widgets.erase(activeTabCfg.widgets.begin() + removeIdx);
                        } else if (swapIdxA >= 0 && swapIdxB >= 0 &&
                                   static_cast<std::size_t>(swapIdxB) < activeTabCfg.widgets.size()) {
                            std::swap(activeTabCfg.widgets[static_cast<std::size_t>(swapIdxA)],
                                      activeTabCfg.widgets[static_cast<std::size_t>(swapIdxB)]);
                        }
                        ImGui::Dummy(ImVec2(cardAvailW, 12.0f * s));
                    }
                }
                ImGui::EndChild();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(2);
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        }

        // --- 3E. Center 3-D Viewport Minimal Overlays (Collapsed telemetry pill, WGS-84 coord line & Replay scrubber pill) ---
        const float vpW = vpRight - vpLeft;
        float bottomLeftOverlayTopY = vpBottom - 10.0f * s;
        if (!bottomOpen && vpW >= 140.0f * s) {
            // Subtle click-through dark-glass live telemetry pill in bottom-left of 3-D viewport
            const float padX = std::round(11.0f * s);
            const float pillH = std::round(26.0f * s);
            const float maxAllowedW = isReplayNow ? std::max(80.0f * s, vpW * 0.36f) : std::max(100.0f * s, vpW - 24.0f * s);
            const float availContentW = std::max(40.0f * s, maxAllowedW - padX * 2.0f);
            float contentW = dotSegW;
            if (availContentW >= dotSegW + simSegW + jetSegW + kinSegW && kinTxt[0] != '\0') {
                contentW = dotSegW + simSegW + jetSegW + kinSegW;
            } else if (availContentW >= dotSegW + simSegW + jetSegW) {
                contentW = dotSegW + simSegW + jetSegW;
            } else if (simSegW > 0.0f && availContentW >= dotSegW + simSegW) {
                contentW = dotSegW + simSegW;
            }
            if (availContentW >= dotSegW) {
                const float pillW = std::round(contentW + padX * 2.0f);
                const ImVec2 pLo(std::round(vpLeft + 12.0f * s), std::round(vpBottom - pillH - 10.0f * s));
                const ImVec2 pHi(pLo.x + pillW, pLo.y + pillH);
                ImDrawList* bgDl = ImGui::GetBackgroundDrawList();
                bgDl->AddRectFilled(pLo, pHi, colour(13, 18, 26, 214), pillH * 0.5f);
                bgDl->AddRect(pLo, pHi, colour(35, 45, 64, 216), pillH * 0.5f, 1.0f, ImDrawFlags_None);
                drawTelemetryLine(bgDl, pLo.x + padX, (pLo.y + pHi.y) * 0.5f, availContentW, false);
                bottomLeftOverlayTopY = pLo.y - 6.0f * s;
            }
        }

        if (controls_->emptyEarthActive.load(std::memory_order_relaxed)) {
            const std::string coordLine = formatEarthCoordLine(
                controls_->eyeLatDeg.load(std::memory_order_relaxed),
                controls_->eyeLonDeg.load(std::memory_order_relaxed),
                controls_->eyeAltM.load(std::memory_order_relaxed));
            const ImVec2 cSz = calcTierText(FontTier::Micro, s, coordLine.c_str());
            drawTierText(ImGui::GetBackgroundDrawList(), FontTier::Micro, s,
                         ImVec2(vpLeft + 14.0f * s, bottomLeftOverlayTopY - cSz.y),
                         colTextSec, coordLine.c_str());
        }

        if (isReplayNow && vpW >= 240.0f * s) {
            const double rStart = controls_->replayStart.load(std::memory_order_relaxed);
            const double rEnd = std::max(rStart + 0.1, controls_->replayEnd.load(std::memory_order_relaxed));
            const double curT = std::clamp(liveSimTimeS_ > 0.0 ? liveSimTimeS_ : controls_->simTime.load(std::memory_order_relaxed), rStart, rEnd);
            const float pillW = std::min(380.0f * s, vpW * 0.88f);
            const float pillH = std::round(34.0f * s);
            const float pillX = std::round((vpLeft + vpRight - pillW) * 0.5f);
            const float pillY = std::round(vpBottom - pillH - 12.0f * s);

            ImGui::SetNextWindowPos(ImVec2(pillX, pillY), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(pillW, pillH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, pillH * 0.5f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f * s, 4.0f * s));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);
            ImGui::PushStyleColor(ImGuiCol_Border, tint(49.0f / 255.0f, 63.0f / 255.0f, 89.0f / 255.0f, 1.0f));

            if (ImGui::Begin("##plan2_replay_pill", nullptr, dockWinFlags)) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                const float microH = calcTierText(FontTier::Micro, s, "A").y;
                const float cy = pillY + pillH * 0.5f;
                float cx = pillX + 12.0f * s;

                drawReplayHalfCircle(dl, cx + 4.0f * s, cy, 4.0f * s, colAmber, s);
                cx += 12.0f * s;
                const std::string runTag = truncateUtf8(FontTier::Micro, s,
                                                        liveActiveRunId_.empty() ? "回放" : liveActiveRunId_, 96.0f * s);
                const ImVec2 rtSz = calcTierText(FontTier::Micro, s, runTag.c_str());
                drawTierText(dl, FontTier::Micro, s, ImVec2(cx, cy - microH * 0.5f), colAmber, runTag.c_str());
                cx += rtSz.x + 8.0f * s;

                const float liveBtnW = std::round(48.0f * s);
                const float liveBtnH = std::round(24.0f * s);
                const float liveBtnX = pillX + pillW - 10.0f * s - liveBtnW;
                char timeBuf[24];
                std::snprintf(timeBuf, sizeof timeBuf, "%.1fs", curT);
                const ImVec2 tmSz = calcTierText(FontTier::Micro, s, timeBuf);
                const float timeX = liveBtnX - 8.0f * s - tmSz.x;

                const float sliderW = std::max(40.0f * s, timeX - 8.0f * s - cx);
                float scrubVal = static_cast<float>(curT);
                ImGui::SetCursorScreenPos(ImVec2(cx, cy - 9.0f * s));
                ImGui::SetNextItemWidth(sliderW);
                ImGui::PushStyleColor(ImGuiCol_SliderGrab, tint(251.0f / 255.0f, 191.0f / 255.0f, 36.0f / 255.0f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_SliderGrabActive, tint(253.0f / 255.0f, 224.0f / 255.0f, 71.0f / 255.0f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_FrameBg, tint(28.0f / 255.0f, 38.0f / 255.0f, 56.0f / 255.0f, 1.0f));
                if (ImGui::SliderFloat("##p2_replay_scrub", &scrubVal, static_cast<float>(rStart), static_cast<float>(rEnd), "")) {
                    controls_->seekTo.store(static_cast<double>(scrubVal), std::memory_order_relaxed);
                }
                ImGui::PopStyleColor(3);

                drawTierText(dl, FontTier::Micro, s, ImVec2(timeX, cy - microH * 0.5f), colTextSec, timeBuf);

                ImGui::SetCursorScreenPos(ImVec2(liveBtnX, cy - liveBtnH * 0.5f));
                const bool backLive = ImGui::InvisibleButton("##p2_back_live", ImVec2(liveBtnW, liveBtnH));
                const bool blHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(liveBtnX, cy - liveBtnH * 0.5f), ImVec2(liveBtnX + liveBtnW, cy + liveBtnH * 0.5f),
                                  blHov ? colNeuBtnHov : colNeuBtnBg, liveBtnH * 0.5f);
                dl->AddRect(ImVec2(liveBtnX, cy - liveBtnH * 0.5f), ImVec2(liveBtnX + liveBtnW, cy + liveBtnH * 0.5f),
                            colNeuBtnBdr, liveBtnH * 0.5f, 1.0f, ImDrawFlags_None);
                const ImVec2 lSz = calcTierText(FontTier::Micro, s, "实时");
                drawTierText(dl, FontTier::Micro, s,
                             ImVec2(liveBtnX + (liveBtnW - lSz.x) * 0.5f, cy - lSz.y * 0.5f),
                             colTextPri, "实时");
                if (backLive) {
                    controls_->switchToLiveRequested.store(true, std::memory_order_relaxed);
                }
            }
            ImGui::End();
            ImGui::PopStyleColor(2);
            ImGui::PopStyleVar(3);
        }
        // --- 3F. Scene Initialization Loading Curtain (strictly covers center 3-D viewport until entities/clouds/camera settle) ---
        if ((sceneLoading_.active || sceneLoading_.fadingOut) && sceneLoading_.alpha > 0.01f &&
            vpRight > vpLeft + 80.0f && vpBottom > vpTop + 80.0f) {
            const float curA = std::clamp(sceneLoading_.alpha, 0.0f, 1.0f);
            const float cW = vpRight - vpLeft;
            const float cH = vpBottom - vpTop;

            ImGui::SetNextWindowPos(ImVec2(vpLeft, vpTop), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(cW, cH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));

            const ImGuiWindowFlags curtainFlags = dockWinFlags | ImGuiWindowFlags_NoBringToFrontOnFocus |
                (sceneLoading_.fadingOut ? ImGuiWindowFlags_NoInputs : ImGuiWindowFlags_None);
            if (ImGui::Begin("##plan2_scene_loading_curtain", nullptr, curtainFlags)) {
                ImDrawList* cdl = ImGui::GetWindowDrawList();
                const ImVec2 p0(vpLeft, vpTop);
                const ImVec2 p1(vpRight, vpBottom);

                // Clean deep matte carbon backdrop (#0F1115 + subtle cartographic graticule; ZERO blurry static cover bitmap!)
                const auto aCol = [&](int r, int g, int b, int a = 255) -> ImU32 {
                    return colour(r, g, b, static_cast<int>(std::lround(static_cast<float>(a) * curA)));
                };
                cdl->AddRectFilled(p0, p1, aCol(15, 17, 21, 255));
                const float gStep = std::round(48.0f * s);
                for (float gx = vpLeft + gStep; gx < vpRight; gx += gStep) {
                    cdl->AddLine(ImVec2(gx, vpTop), ImVec2(gx, vpBottom), aCol(168, 192, 218, 12), 1.0f);
                }
                for (float gy = vpTop + gStep; gy < vpBottom; gy += gStep) {
                    cdl->AddLine(ImVec2(vpLeft, gy), ImVec2(vpRight, gy), aCol(168, 192, 218, 12), 1.0f);
                }

                // Centered sharp 0px CMO / Sea Power / TACTICAL OS Carbon Hardware Loading Chassis
                const float cardW = std::round(std::min(516.0f * s, cW - 36.0f * s));
                const float cardH = std::round(std::min(266.0f * s, cH - 36.0f * s));
                const ImVec2 cl(std::round(vpLeft + (cW - cardW) * 0.5f), std::round(vpTop + (cH - cardH) * 0.5f));
                const ImVec2 ch(cl.x + cardW, cl.y + cardH);
                const float hdrH = std::round(36.0f * s);
                const float padX = std::round(24.0f * s);
                const float barX = cl.x + padX;
                const float barW = std::max(80.0f, cardW - padX * 2.0f);
                const float nowT = static_cast<float>(ImGui::GetTime());

                // Subtle drop shadow + sharp 0px elevated carbon chassis (#1B1E24) + quiet top header (#121419)
                cdl->AddRectFilled(ImVec2(cl.x - 4.0f * s, cl.y + 4.0f * s), ImVec2(ch.x + 4.0f * s, ch.y + 10.0f * s), aCol(0, 0, 0, 88));
                cdl->AddRectFilled(cl, ch, aCol(27, 30, 36, 255));
                cdl->AddRectFilled(cl, ImVec2(ch.x, cl.y + hdrH), aCol(18, 20, 25, 255));
                cdl->AddLine(ImVec2(cl.x, cl.y + hdrH), ImVec2(ch.x, cl.y + hdrH), aCol(48, 53, 64, 255), 1.0f);
                cdl->AddRect(cl, ch, aCol(48, 53, 64, 255), 0.0f, 1.0f, ImDrawFlags_None);

                // Top Header Bar: 2.5px Tactical Amber-Orange accent + mode eyebrow + elapsed timer
                const char* modeCode = sceneLoading_.isRestart ? "RESTART"
                                     : (sceneLoading_.isReplay ? "REPLAY" : "SCENE INIT");
                const char* modeTag = sceneLoading_.isRestart ? "重启推演"
                                    : (sceneLoading_.isReplay ? "加载回放" : "场景初始化");
                const float hdrCy = cl.y + hdrH * 0.5f;
                cdl->AddRectFilled(ImVec2(barX, cl.y + 10.0f * s),
                                   ImVec2(barX + std::round(2.5f * s), cl.y + hdrH - 10.0f * s), aCol(216, 108, 32, 255));
                const ImVec2 mcSz = calcTierText(FontTier::Micro, s, modeCode);
                drawTierText(cdl, FontTier::Micro, s, ImVec2(barX + 10.0f * s, hdrCy - mcSz.y * 0.5f),
                             aCol(216, 108, 32, 255), modeCode);
                const std::string tagPart = std::string("  ·  ") + modeTag;
                drawTierText(cdl, FontTier::Micro, s, ImVec2(barX + 10.0f * s + mcSz.x, hdrCy - mcSz.y * 0.5f),
                             aCol(156, 164, 176, 255), tagPart.c_str());

                if (sceneLoading_.elapsedSeconds >= 0.1) {
                    char elBuf[48];
                    std::snprintf(elBuf, sizeof elBuf, "已耗时 %.1fs", sceneLoading_.elapsedSeconds);
                    const ImVec2 elSz = calcTierText(FontTier::Micro, s, elBuf);
                    drawTierText(cdl, FontTier::Micro, s, ImVec2(ch.x - padX - elSz.x, hdrCy - elSz.y * 0.5f),
                                 aCol(112, 120, 132, 255), elBuf);
                }

                // Title Row: 3px Tactical Amber-Orange left bar + Bold Scenario Title + clinical 1px radar reticle on right
                const float titleY = cl.y + hdrH + 18.0f * s;
                const float spR = 14.0f * s;
                const ImVec2 spC(ch.x - padX - spR, titleY + spR);
                const float titleMaxW = std::max(80.0f, (spC.x - spR - 14.0f * s) - (barX + 12.0f * s));
                const std::string dispTitle = sceneLoading_.scenarioTitle.empty() ? sceneLoading_.scenarioId : sceneLoading_.scenarioTitle;
                const ImVec2 tSz = calcTierText(FontTier::Header, s, dispTitle.c_str());
                cdl->AddRectFilled(ImVec2(barX, titleY + 2.0f * s),
                                   ImVec2(barX + std::round(3.0f * s), titleY + std::max(22.0f * s, tSz.y) - 2.0f * s),
                                   aCol(216, 108, 32, 255));
                drawTierText(cdl, FontTier::Header, s, ImVec2(barX + 12.0f * s, titleY),
                             aCol(242, 245, 248, 255),
                             truncateUtf8(FontTier::Header, s, dispTitle, titleMaxW).c_str());

                // Clinical 1px tactical scope spinner
                cdl->AddCircleFilled(spC, spR, aCol(15, 17, 21, 255), 24);
                cdl->AddCircle(spC, spR, aCol(56, 62, 74, 255), 24, 1.0f);
                cdl->AddCircle(spC, spR * 0.55f, aCol(156, 178, 204, 38), 20, 1.0f);
                const float a0 = std::fmod(nowT * 3.2f, 6.2831853f);
                cdl->AddLine(spC, ImVec2(spC.x + std::cos(a0) * (spR - 1.5f * s), spC.y + std::sin(a0) * (spR - 1.5f * s)),
                             aCol(56, 182, 255, 220), 1.3f * s);
                cdl->PathClear();
                cdl->PathArcTo(spC, spR - 1.5f * s, a0 - 1.25f, a0, 14);
                cdl->PathStroke(aCol(216, 108, 32, 235), 1.8f * s, ImDrawFlags_None);
                cdl->AddCircleFilled(spC, 2.2f * s, aCol(47, 179, 121, 255), 10);

                // Progress bar + phase text (sharp 0px recessed track + Tactical Amber-Orange fill)
                const float barY = cl.y + hdrH + 86.0f * s;
                const float barH = std::round(8.0f * s);
                const std::string phaseStr = sceneLoading_.phaseText.empty() ? "正在初始化场景与实体模型，请稍候..." : sceneLoading_.phaseText;
                const ImVec2 phSz = calcTierText(FontTier::Micro, s, phaseStr.c_str());
                drawTierText(cdl, FontTier::Micro, s, ImVec2(barX, barY - phSz.y - 7.0f * s),
                             aCol(156, 164, 176, 255),
                             truncateUtf8(FontTier::Micro, s, phaseStr, barW - 52.0f * s).c_str());

                const float prog = std::clamp(sceneLoading_.progress01, 0.04f, 1.0f);
                char pctBuf[16];
                std::snprintf(pctBuf, sizeof pctBuf, "%d%%", static_cast<int>(std::lround(prog * 100.0f)));
                const ImVec2 pctSz = calcTierText(FontTier::Micro, s, pctBuf);
                drawTierText(cdl, FontTier::Micro, s, ImVec2(barX + barW - pctSz.x, barY - pctSz.y - 7.0f * s),
                             aCol(216, 108, 32, 255), pctBuf);

                cdl->AddRectFilled(ImVec2(barX, barY), ImVec2(barX + barW, barY + barH), aCol(15, 17, 21, 255));
                cdl->AddRect(ImVec2(barX, barY), ImVec2(barX + barW, barY + barH), aCol(56, 62, 74, 255), 0.0f, 1.0f, ImDrawFlags_None);
                const float fillW = std::max(6.0f * s, (barW - 2.0f) * prog);
                cdl->AddRectFilled(ImVec2(barX + 1.0f, barY + 1.0f), ImVec2(barX + 1.0f + fillW, barY + barH - 1.0f),
                                   aCol(216, 108, 32, 255));
                cdl->AddRectFilled(ImVec2(barX + 1.0f + std::max(0.0f, fillW - 3.0f * s), barY + 1.0f),
                                   ImVec2(barX + 1.0f + fillW, barY + barH - 1.0f), aCol(234, 124, 44, 255));

                // 4-Stage Readiness Matrix in Recessed 0px Hardware Well (#14171C + 1px #383E4A border)
                const float chkBoxY = barY + barH + 16.0f * s;
                const float chkBoxH = std::round(44.0f * s);
                cdl->AddRectFilled(ImVec2(barX, chkBoxY), ImVec2(barX + barW, chkBoxY + chkBoxH), aCol(20, 23, 28, 255));
                cdl->AddRect(ImVec2(barX, chkBoxY), ImVec2(barX + barW, chkBoxY + chkBoxH), aCol(56, 62, 74, 255), 0.0f, 1.0f, ImDrawFlags_None);
                struct StageItem { const char* lbl; bool done; };
                const StageItem stages[4] = {
                    {"推演引擎", sceneLoading_.runnerReady},
                    {"大气云海", sceneLoading_.cloudsReady},
                    {"实体模型", sceneLoading_.entitiesReady},
                    {"初始视角", sceneLoading_.cameraReady},
                };
                const float colStep = barW * 0.25f;
                const float chkMidY = chkBoxY + chkBoxH * 0.5f;
                for (int si = 0; si < 4; ++si) {
                    const float sx = barX + static_cast<float>(si) * colStep;
                    if (si > 0) {
                        cdl->AddLine(ImVec2(sx, chkBoxY + 9.0f * s), ImVec2(sx, chkBoxY + chkBoxH - 9.0f * s),
                                     aCol(42, 47, 56, 255), 1.0f);
                    }
                    const ImU32 dotCol = stages[si].done ? aCol(47, 179, 121, 255) : aCol(112, 120, 132, 200);
                    cdl->AddCircleFilled(ImVec2(sx + 14.0f * s, chkMidY), 3.1f * s, dotCol, 10);
                    const ImVec2 lSz = calcTierText(FontTier::Micro, s, stages[si].lbl);
                    drawTierText(cdl, FontTier::Micro, s, ImVec2(sx + 23.0f * s, chkMidY - lSz.y * 0.5f),
                                 stages[si].done ? aCol(222, 227, 234, 255) : aCol(112, 120, 132, 255),
                                 stages[si].lbl);
                }

                // Bottom Cancel Button: sharp 0px armor-grey hardware button
                if (!sceneLoading_.fadingOut) {
                    const char* cancelLbl = "取消返回";
                    const ImVec2 cSz = calcTierText(FontTier::Micro, s, cancelLbl);
                    const float cbW = std::round(cSz.x + 28.0f * s);
                    const float cbH = std::round(28.0f * s);
                    const float cbX = ch.x - padX - cbW;
                    const float cbY = ch.y - 16.0f * s - cbH;
                    ImGui::SetCursorScreenPos(ImVec2(cbX, cbY));
                    const bool cClk = ImGui::InvisibleButton("##p2_load_cancel", ImVec2(cbW, cbH));
                    const bool cHov = ImGui::IsItemHovered();
                    cdl->AddRectFilled(ImVec2(cbX, cbY), ImVec2(cbX + cbW, cbY + cbH),
                                       cHov ? aCol(50, 55, 67, 255) : aCol(38, 42, 51, 255));
                    cdl->AddRect(ImVec2(cbX, cbY), ImVec2(cbX + cbW, cbY + cbH),
                                 aCol(56, 62, 74, 255), 0.0f, 1.0f, ImDrawFlags_None);
                    drawTierText(cdl, FontTier::Micro, s,
                                 ImVec2(cbX + (cbW - cSz.x) * 0.5f, cbY + (cbH - cSz.y) * 0.5f),
                                 cHov ? aCol(242, 245, 248, 255) : aCol(156, 164, 176, 255), cancelLbl);
                    if (cClk) {
                        WorkbenchAction act{};
                        act.kind = WorkbenchAction::Kind::CancelSceneLoading;
                        act.scenarioId = sceneLoading_.scenarioId;
                        queueAction(std::move(act));
                    }
                    const char* footHint = "双击 3-D 实体标签可快速锁定 / 跳转视角";
                    drawTierText(cdl, FontTier::Micro, s, ImVec2(barX, cbY + (cbH - cSz.y) * 0.5f),
                                 aCol(112, 120, 132, 255), footHint);
                }
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        }
    }

    // =========================================================================
    // =========================================================================
    // 3.5 STANDALONE / DETACHED BUILT-IN CODE EDITOR WINDOW (Draggable, Resizable, Maximizable)
    // =========================================================================
    if (editorStandaloneOpen_) {
        const LiveScenarioItem* stProj = !editorStandaloneScenarioId_.empty()
            ? findScenarioById(editorStandaloneScenarioId_)
            : (!isListView && activeWsProj ? activeWsProj : findSelectedScenario());
        if (!stProj) {
            editorStandaloneOpen_ = false;
        } else {
            // Keep editor synchronized with standalone target scenario
            if (editorLoadedScenarioId_ != stProj->id) {
                const std::string entry = resolveEntryFileName(*stProj);
                std::string targetFile = entry;
                if (auto it = activeFileByScenario_.find(stProj->id);
                    it != activeFileByScenario_.end() && !it->second.empty()) {
                    targetFile = it->second;
                } else if (!stProj->activeFile.empty()) {
                    targetFile = stProj->activeFile;
                }
                loadProjectFileIntoEditor(stProj, targetFile, false);
            }

            // On the Scenario List view, draw a soft obsidian dim scrim behind the standalone editor;
            // over a running 3-D scene, leave the live viewport crystal clear behind the floating window.
            if (isListView) {
                ImGui::SetNextWindowPos(ImVec2(0.0f, topBarH), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(disp.x, bodyH), ImGuiCond_Always);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(4.0f / 255.0f, 7.0f / 255.0f, 13.0f / 255.0f, 0.48f));
                ImGui::Begin("##plan2_standalone_dim", nullptr,
                             dockWinFlags | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
                ImGui::End();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(3);
            }

            if (!editorStandaloneGeomInit_ || editorStandaloneW_ < 320.0f || editorStandaloneH_ < 240.0f) {
                editorStandaloneW_ = std::round(std::clamp(disp.x * 0.74f, std::min(760.0f * s, disp.x - 32.0f), disp.x - 40.0f));
                editorStandaloneH_ = std::round(std::clamp(bodyH * 0.84f, std::min(480.0f * s, bodyH - 32.0f), bodyH - 32.0f));
                editorStandalonePosX_ = std::round((disp.x - editorStandaloneW_) * 0.5f);
                editorStandalonePosY_ = std::round(topBarH + (bodyH - editorStandaloneH_) * 0.5f);
                editorStandaloneGeomInit_ = true;
            }

            const float minW = std::min(620.0f * s, disp.x - 24.0f);
            const float minH = std::min(380.0f * s, bodyH - 24.0f);
            ImGui::SetNextWindowSizeConstraints(ImVec2(minW, minH), ImVec2(disp.x, bodyH));

            const bool isMax = editorStandaloneMaximized_;
            if (isMax) {
                ImGui::SetNextWindowPos(ImVec2(0.0f, topBarH), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(disp.x, bodyH), ImGuiCond_Always);
            } else if (editorStandaloneBringToFront_) {
                editorStandalonePosX_ = std::clamp(editorStandalonePosX_, 8.0f, std::max(8.0f, disp.x - editorStandaloneW_ - 8.0f));
                editorStandalonePosY_ = std::clamp(editorStandalonePosY_, topBarH + 4.0f, std::max(topBarH + 4.0f, disp.y - editorStandaloneH_ - 8.0f));
                ImGui::SetNextWindowPos(ImVec2(editorStandalonePosX_, editorStandalonePosY_), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(editorStandaloneW_, editorStandaloneH_), ImGuiCond_Always);
            } else {
                ImGui::SetNextWindowPos(ImVec2(editorStandalonePosX_, editorStandalonePosY_), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowSize(ImVec2(editorStandaloneW_, editorStandaloneH_), ImGuiCond_FirstUseEver);
            }
            if (editorStandaloneBringToFront_) {
                ImGui::SetNextWindowFocus();
                editorStandaloneBringToFront_ = false;
            }

            const float winRound = isMax ? 0.0f : std::round(10.0f * s);
            const ImGuiWindowFlags stWinFlags =
                ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
                ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollbar |
                ImGuiWindowFlags_NoScrollWithMouse |
                (isMax ? (ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize) : ImGuiWindowFlags_None);

            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, winRound);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, isMax ? 0.0f : 1.25f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);
            ImGui::PushStyleColor(ImGuiCol_Border, tint(52.0f / 255.0f, 76.0f / 255.0f, 112.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ResizeGrip, tint(56.0f / 255.0f, 189.0f / 255.0f, 248.0f / 255.0f, 0.22f));
            ImGui::PushStyleColor(ImGuiCol_ResizeGripHovered, tint(56.0f / 255.0f, 189.0f / 255.0f, 248.0f / 255.0f, 0.60f));
            ImGui::PushStyleColor(ImGuiCol_ResizeGripActive, tint(56.0f / 255.0f, 189.0f / 255.0f, 248.0f / 255.0f, 0.92f));

            if (ImGui::Begin("##plan2_standalone_code_win", nullptr, stWinFlags)) {
                ImVec2 wPos = ImGui::GetWindowPos();
                const ImVec2 wSz = ImGui::GetWindowSize();
                if (!isMax) {
                    // Keep titlebar reachable below the global top bar
                    const float clampedY = std::clamp(wPos.y, topBarH, std::max(topBarH, disp.y - 48.0f * s));
                    const float clampedX = std::clamp(wPos.x, -(wSz.x - 160.0f * s), disp.x - 160.0f * s);
                    if (std::abs(clampedX - wPos.x) > 0.5f || std::abs(clampedY - wPos.y) > 0.5f) {
                        wPos = ImVec2(clampedX, clampedY);
                        ImGui::SetWindowPos(wPos);
                    }
                    editorStandalonePosX_ = wPos.x;
                    editorStandalonePosY_ = wPos.y;
                    editorStandaloneW_ = wSz.x;
                    editorStandaloneH_ = wSz.y;
                }

                ImDrawList* wdl = ImGui::GetWindowDrawList();
                const float titleBarH = std::round(38.0f * s);
                const float microH = calcTierText(FontTier::Micro, s, "A").y;
                const float bodyHLine = calcTierText(FontTier::Body, s, "A").y;

                // Elevated studio titlebar with soft gradient & subtle top specular sheen
                drawRoundedGradientV(wdl, wPos, ImVec2(wPos.x + wSz.x, wPos.y + titleBarH),
                                     colour(22, 30, 44, 255), colour(16, 22, 33, 255),
                                     isMax ? 0.0f : winRound);
                if (!isMax) {
                    wdl->AddRectFilled(ImVec2(wPos.x, wPos.y + titleBarH * 0.5f),
                                       ImVec2(wPos.x + wSz.x, wPos.y + titleBarH), colour(16, 22, 33, 255));
                }
                wdl->AddLine(ImVec2(wPos.x, wPos.y + titleBarH), ImVec2(wPos.x + wSz.x, wPos.y + titleBarH),
                             colour(36, 49, 70, 255), 1.0f);

                // Right titlebar controls: [停靠分屏] [最大化/还原] [关闭]
                const float capBtnW = std::round(32.0f * s);
                const float capBtnH = std::round(26.0f * s);
                const float capY = wPos.y + (titleBarH - capBtnH) * 0.5f;
                const float closeX = wPos.x + wSz.x - capBtnW - 6.0f * s;
                const float maxX = closeX - capBtnW - 4.0f * s;
                const float dockX = maxX - capBtnW - 4.0f * s;

                // Draggable titlebar hit region (double-click toggles maximize/restore)
                const float dragW = std::max(60.0f, dockX - wPos.x - 8.0f * s);
                ImGui::SetCursorScreenPos(wPos);
                ImGui::InvisibleButton("##p2_st_title_drag", ImVec2(dragW, titleBarH));
                if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                    editorStandaloneMaximized_ = !editorStandaloneMaximized_;
                    if (!editorStandaloneMaximized_) editorStandaloneBringToFront_ = true;
                } else if (!isMax && ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.0f)) {
                    const ImVec2 delta = io.MouseDelta;
                    editorStandalonePosX_ = std::clamp(wPos.x + delta.x, -(wSz.x - 160.0f * s), disp.x - 160.0f * s);
                    editorStandalonePosY_ = std::clamp(wPos.y + delta.y, topBarH, std::max(topBarH, disp.y - 48.0f * s));
                    wPos = ImVec2(editorStandalonePosX_, editorStandalonePosY_);
                    ImGui::SetWindowPos(wPos);
                }

                // Titlebar left content: code glyph + scenario title + active file + badge
                const float tCy = wPos.y + titleBarH * 0.5f;
                float tx = wPos.x + 14.0f * s;
                drawCodeBracketsIcon(wdl, tx + 6.0f * s, tCy, 6.2f * s, colAccentSky, s);
                tx += 20.0f * s;
                const std::string projTitle = stProj->title.empty() ? stProj->id : stProj->title;
                const std::string curF = activeOpenFilePath();
                const std::string badgeTxt = "独立编辑窗口";
                const float badgeW = std::round(calcTierText(FontTier::Micro, s, badgeTxt.c_str()).x + 16.0f * s);
                const float badgeH = std::round(microH + 5.0f * s);
                const float titleAvail = std::max(60.0f, dockX - tx - badgeW - 22.0f * s);
                const std::string fullHdr = projTitle + "  ·  " + curF;
                const std::string trimHdr = truncateUtf8(FontTier::Body, s, fullHdr, titleAvail);
                drawTierText(wdl, FontTier::Body, s, ImVec2(tx, tCy - bodyHLine * 0.5f), colour(238, 244, 255, 255), trimHdr.c_str());
                tx += calcTierText(FontTier::Body, s, trimHdr.c_str()).x + 10.0f * s;
                if (editorDirty_) {
                    wdl->AddCircleFilled(ImVec2(tx + 3.0f * s, tCy), 3.4f * s, colAmber, 10);
                    tx += 12.0f * s;
                }
                if (tx + badgeW < dockX - 8.0f * s) {
                    const float by = tCy - badgeH * 0.5f;
                    wdl->AddRectFilled(ImVec2(tx, by), ImVec2(tx + badgeW, by + badgeH), colour(16, 40, 66, 255), badgeH * 0.5f);
                    wdl->AddRect(ImVec2(tx, by), ImVec2(tx + badgeW, by + badgeH), colour(42, 106, 160, 255), badgeH * 0.5f, 1.0f, ImDrawFlags_None);
                    drawTierText(wdl, FontTier::Micro, s, ImVec2(tx + 8.0f * s, by + (badgeH - microH) * 0.5f),
                                 colPillActTxt, badgeTxt.c_str());
                }

                // [停靠左侧分屏]
                ImGui::SetCursorScreenPos(ImVec2(dockX, capY));
                const bool dockClk = ImGui::InvisibleButton("##p2_st_dock_btn", ImVec2(capBtnW, capBtnH));
                const bool dockHov = ImGui::IsItemHovered();
                if (dockHov) {
                    wdl->AddRectFilled(ImVec2(dockX, capY), ImVec2(dockX + capBtnW, capY + capBtnH), colChipHover, 5.0f * s);
                    ImGui::SetTooltip("停靠回左侧分屏编辑器");
                }
                drawDockBackIcon(wdl, dockX + capBtnW * 0.5f, capY + capBtnH * 0.5f, 5.4f * s,
                                 dockHov ? colAccentSky : colTextChip, s);
                if (dockClk) {
                    editorStandaloneOpen_ = false;
                    if (isListView || !activeWsProj || activeWsProj->id != stProj->id) {
                        openProjectAction(stProj->id, true, false, curF);
                    } else {
                        controls_->leftActivityTab.store(1, std::memory_order_relaxed);
                    }
                }

                // [最大化 / 还原]
                ImGui::SetCursorScreenPos(ImVec2(maxX, capY));
                const bool maxClk = ImGui::InvisibleButton("##p2_st_max_btn", ImVec2(capBtnW, capBtnH));
                const bool maxHov = ImGui::IsItemHovered();
                if (maxHov) {
                    wdl->AddRectFilled(ImVec2(maxX, capY), ImVec2(maxX + capBtnW, capY + capBtnH), colChipHover, 5.0f * s);
                    ImGui::SetTooltip(isMax ? "还原浮动窗口大小" : "最大化独立编辑窗口");
                }
                drawWinCaptionIcon(wdl, maxX + capBtnW * 0.5f, capY + capBtnH * 0.5f, 5.0f * s, 1, isMax,
                                   maxHov ? colTextPri : colTextChip, s);
                if (maxClk) {
                    editorStandaloneMaximized_ = !editorStandaloneMaximized_;
                    if (!editorStandaloneMaximized_) editorStandaloneBringToFront_ = true;
                }

                // [关闭]
                ImGui::SetCursorScreenPos(ImVec2(closeX, capY));
                const bool clsClk = ImGui::InvisibleButton("##p2_st_cls_btn", ImVec2(capBtnW, capBtnH));
                const bool clsHov = ImGui::IsItemHovered();
                if (clsHov) {
                    wdl->AddRectFilled(ImVec2(closeX, capY), ImVec2(closeX + capBtnW, capY + capBtnH), colour(180, 38, 52, 255), 5.0f * s);
                    ImGui::SetTooltip("关闭独立编辑窗口（未保存改动将自动保留）");
                }
                drawCrossIcon(wdl, closeX + capBtnW * 0.5f, capY + capBtnH * 0.5f, 4.4f * s,
                              clsHov ? colTextPri : colTextChip, s);
                if (clsClk) {
                    editorStandaloneOpen_ = false;
                }

                // Render the full reusable IDE Code Editor directly beneath the studio titlebar
                if (editorStandaloneOpen_) {
                    renderCodeEditorBody(stProj, wdl, wPos.x, wPos.y + titleBarH + 1.0f,
                                         wSz.x, std::max(80.0f, wSz.y - titleBarH - 1.0f), true);
                }
            }
            ImGui::End();
            ImGui::PopStyleColor(5);
            ImGui::PopStyleVar(3);
        }
    }


    // 4. MINIMAL MODALS (新建场景 & 新建文件 & 外部编辑器配置)
    // =========================================================================
    auto drawModalBackdrop = [&]() {
        ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(disp, ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(4.0f / 255.0f, 7.0f / 255.0f, 13.0f / 255.0f, 0.68f));
        ImGui::Begin("##plan2_modal_dim", nullptr,
                     dockWinFlags | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
        ImGui::End();
        ImGui::PopStyleColor(1);
        ImGui::PopStyleVar(3);
    };

    if (newProjModalOpen_) {
        drawModalBackdrop();
        const float mw = std::round(std::min(390.0f * s, disp.x - 32.0f));
        const float mh = std::round(212.0f * s);
        ImGui::SetNextWindowPos(ImVec2((disp.x - mw) * 0.5f, (disp.y - mh) * 0.5f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(mw, mh), ImGuiCond_Always);
        ImGui::SetNextWindowFocus();
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 10.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(20.0f * s, 18.0f * s));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(21.0f / 255.0f, 27.0f / 255.0f, 38.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(49.0f / 255.0f, 63.0f / 255.0f, 89.0f / 255.0f, 1.0f));
        if (ImGui::Begin("新建场景###plan2_new_proj_modal", nullptr, dockWinFlags)) {
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "新建场景");
            ImGui::Dummy(ImVec2(0.0f, 8.0f * s));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * s, 7.0f * s));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
            ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
            ImGui::PushStyleColor(ImGuiCol_Border, tint(35.0f / 255.0f, 48.0f / 255.0f, 70.0f / 255.0f, 1.0f));
            if (newProjFocusInput_) {
                ImGui::SetKeyboardFocusHere();
                newProjFocusInput_ = false;
            }
            ImGui::SetNextItemWidth(-1.0f);
            const bool enter1 = ImGui::InputTextWithHint("##p2_np_title", "名称", newProjTitleBuf_, sizeof(newProjTitleBuf_),
                                                         ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::Dummy(ImVec2(0.0f, 6.0f * s));
            ImGui::SetNextItemWidth(-1.0f);
            const bool enter2 = ImGui::InputTextWithHint("##p2_np_desc", "简介（可选）", newProjDescBuf_, sizeof(newProjDescBuf_),
                                                         ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::PopStyleColor(2);
            ImGui::PopStyleVar(3);

            ImGui::Dummy(ImVec2(0.0f, 12.0f * s));
            const float bw = std::round(72.0f * s);
            const float bh = std::round(30.0f * s);
            const float rx0 = ImGui::GetContentRegionAvail().x - bw * 2.0f - 8.0f * s;
            if (rx0 > 0.0f) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + rx0);
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
            ImGui::PushStyleColor(ImGuiCol_Button, tint(22.0f / 255.0f, 30.0f / 255.0f, 45.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(29.0f / 255.0f, 40.0f / 255.0f, 59.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, tint(203.0f / 255.0f, 213.0f / 255.0f, 225.0f / 255.0f, 1.0f));
            const bool cancelClicked = ImGui::Button("取消##p2_np_cancel", ImVec2(bw, bh)) || ImGui::IsKeyPressed(ImGuiKey_Escape, false);
            ImGui::PopStyleColor(3);
            if (cancelClicked) {
                newProjModalOpen_ = false;
            }
            ImGui::SameLine(0.0f, 8.0f * s);
            ImGui::PushStyleColor(ImGuiCol_Button, tint(2.0f / 255.0f, 132.0f / 255.0f, 199.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(14.0f / 255.0f, 165.0f / 255.0f, 233.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, tint(248.0f / 255.0f, 250.0f / 255.0f, 252.0f / 255.0f, 1.0f));
            const bool createClicked = ImGui::Button("创建##p2_np_ok", ImVec2(bw, bh)) || enter1 || enter2;
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(1);

            if (createClicked) {
                const std::string rawTitle = newProjTitleBuf_;
                const std::string rawDesc = newProjDescBuf_;
                const std::string newId = makeUniqueScenarioId(rawTitle.empty() ? "scene" : rawTitle);
                const std::string finalTitle = rawTitle.empty() ? newId : rawTitle;
                const std::string code = makeEmptyEarthPythonScript(newId, finalTitle, rawDesc);

                LiveScenarioItem created{};
                created.id = newId;
                created.title = finalTitle;
                created.description = rawDesc;
                created.entryFile = "main.py";
                created.activeFile = "main.py";
                created.scriptPath = "scenarios/" + newId + "/main.py";
                created.pythonCode = code;
                created.projectFiles = {"main.py"};
                created.fileContents["main.py"] = code;
                liveScenarios_.insert(liveScenarios_.begin(), std::move(created));

                WorkbenchAction act{};
                act.kind = WorkbenchAction::Kind::CreateScenario;
                act.scenarioId = newId;
                act.newScenarioId = newId;
                act.relFilePath = "main.py";
                act.pythonCode = code;
                queueAction(std::move(act));

                controls_->emptyEarthActive.store(true, std::memory_order_relaxed);
                openProjectAction(newId, true, false, "main.py");
                newProjModalOpen_ = false;
            }
        }
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(3);
    }

    const LiveScenarioItem* newFileProj =
        (editorStandaloneOpen_ && !editorStandaloneScenarioId_.empty())
            ? findScenarioById(editorStandaloneScenarioId_)
            : ((!isListView && !activeWsId.empty()) ? findScenarioById(activeWsId) : nullptr);
    if (newFileModalOpen_ && newFileProj) {
        drawModalBackdrop();
        const float mw = std::round(std::min(390.0f * s, disp.x - 32.0f));
        const float mh = std::round((newFileError_.empty() ? 168.0f : 192.0f) * s);
        ImGui::SetNextWindowPos(ImVec2((disp.x - mw) * 0.5f, (disp.y - mh) * 0.5f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(mw, mh), ImGuiCond_Always);
        ImGui::SetNextWindowFocus();
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 10.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(20.0f * s, 18.0f * s));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(21.0f / 255.0f, 27.0f / 255.0f, 38.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(49.0f / 255.0f, 63.0f / 255.0f, 89.0f / 255.0f, 1.0f));
        if (ImGui::Begin("新建文件###plan2_new_file_modal", nullptr, dockWinFlags)) {
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "新建文件");
            ImGui::Dummy(ImVec2(0.0f, 8.0f * s));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * s, 7.0f * s));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
            ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
            ImGui::PushStyleColor(ImGuiCol_Border, tint(35.0f / 255.0f, 48.0f / 255.0f, 70.0f / 255.0f, 1.0f));
            if (newFileFocusInput_) {
                ImGui::SetKeyboardFocusHere();
                newFileFocusInput_ = false;
            }
            ImGui::SetNextItemWidth(-1.0f);
            const bool enterPressed = ImGui::InputTextWithHint("##p2_nf_path", "agents/tactics.py",
                                                               newFilePathBuf_, sizeof(newFilePathBuf_),
                                                               ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::PopStyleColor(2);
            ImGui::PopStyleVar(3);

            if (!newFileError_.empty()) {
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colRose), "%s", newFileError_.c_str());
            }

            ImGui::Dummy(ImVec2(0.0f, 10.0f * s));
            const float bw = std::round(72.0f * s);
            const float bh = std::round(30.0f * s);
            const float rx0 = ImGui::GetContentRegionAvail().x - bw * 2.0f - 8.0f * s;
            if (rx0 > 0.0f) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + rx0);
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
            ImGui::PushStyleColor(ImGuiCol_Button, tint(22.0f / 255.0f, 30.0f / 255.0f, 45.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(29.0f / 255.0f, 40.0f / 255.0f, 59.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, tint(203.0f / 255.0f, 213.0f / 255.0f, 225.0f / 255.0f, 1.0f));
            const bool cancelClicked = ImGui::Button("取消##p2_nf_cancel", ImVec2(bw, bh)) || ImGui::IsKeyPressed(ImGuiKey_Escape, false);
            ImGui::PopStyleColor(3);
            if (cancelClicked) {
                newFileModalOpen_ = false;
                newFileError_.clear();
            }
            ImGui::SameLine(0.0f, 8.0f * s);
            ImGui::PushStyleColor(ImGuiCol_Button, tint(2.0f / 255.0f, 132.0f / 255.0f, 199.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(14.0f / 255.0f, 165.0f / 255.0f, 233.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, tint(248.0f / 255.0f, 250.0f / 255.0f, 252.0f / 255.0f, 1.0f));
            const bool okClicked = ImGui::Button("创建##p2_nf_ok", ImVec2(bw, bh)) || enterPressed;
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(1);

            if (okClicked) {
                std::string rawPath = newFilePathBuf_;
                if (rawPath.empty()) rawPath = "agents/tactics.py";
                const std::string cleanRel = normalizeRelProjectPath(rawPath);
                if (cleanRel.empty()) {
                    newFileError_ = "路径无效";
                } else {
                    const bool isJson = (cleanRel.size() >= 5u && cleanRel.compare(cleanRel.size() - 5u, 5u, ".json") == 0);
                    const std::string initCode = isJson ? "{\n  \"enabled\": true\n}\n" : "def run(sim):\n    pass\n";
                    if (auto* mut = findScenarioMutable(newFileProj->id)) {
                        if (mut->fileContents.find(cleanRel) == mut->fileContents.end()) {
                            mut->fileContents[cleanRel] = initCode;
                        }
                        if (std::find(mut->projectFiles.begin(), mut->projectFiles.end(), cleanRel) == mut->projectFiles.end()) {
                            mut->projectFiles.push_back(cleanRel);
                            mut->projectFiles = sortedProjectFileList(*mut);
                        }
                    }
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::CreateProjectFile;
                    act.scenarioId = newFileProj->id;
                    act.relFilePath = cleanRel;
                    act.pythonCode = initCode;
                    queueAction(std::move(act));

                    if (const auto* updated = findScenarioById(newFileProj->id)) {
                        loadProjectFileIntoEditor(updated, cleanRel, false);
                    }
                    newFileModalOpen_ = false;
                    newFileError_.clear();
                }
            }
        }
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(3);
    }

    // 4C. Modular Right Dock Tab CRUD & Widget Library Modal
    if (rightTabModalOpen_) {
        drawModalBackdrop();
        const float mw = std::round(std::min(560.0f * s, disp.x - 36.0f));
        const float mh = std::round(std::min(620.0f * s, disp.y - 48.0f));
        ImGui::SetNextWindowPos(ImVec2((disp.x - mw) * 0.5f, (disp.y - mh) * 0.5f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(mw, mh), ImGuiCond_Always);
        ImGui::SetNextWindowFocus();
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 10.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(18.0f * s, 16.0f * s));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(21.0f / 255.0f, 27.0f / 255.0f, 38.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(49.0f / 255.0f, 63.0f / 255.0f, 89.0f / 255.0f, 1.0f));
        if (ImGui::Begin("配置右侧标签页###plan2_rtab_modal", nullptr, dockWinFlags)) {
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri),
                               rightTabModalIsNew_ ? "新建面板标签页" : "编辑面板标签页");
            ImGui::SameLine();
            ImGui::TextDisabled("（从小面板库勾选需要挂载的小面板）");
            ImGui::Dummy(ImVec2(0.0f, 6.0f * s));

            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * s, 6.0f * s));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
            ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
            ImGui::PushStyleColor(ImGuiCol_Border, tint(35.0f / 255.0f, 48.0f / 255.0f, 70.0f / 255.0f, 1.0f));
            if (rightTabModalFocusInput_) {
                ImGui::SetKeyboardFocusHere();
                rightTabModalFocusInput_ = false;
            }
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::InputTextWithHint("##p2_rtab_title_in", "标签页名称（如：空战火控 / 舰载起降）",
                                     rightTabNameBuf_, sizeof(rightTabNameBuf_));
            ImGui::PopStyleColor(2);
            ImGui::PopStyleVar(3);
            ImGui::Dummy(ImVec2(0.0f, 8.0f * s));

            // Scrollable 12-Widget Library Picker grouped by category
            const float footerBtnH = std::round(42.0f * s);
            const float pickerH = std::max(140.0f * s, ImGui::GetContentRegionAvail().y - footerBtnH);
            ImGui::PushStyleColor(ImGuiCol_ChildBg, bgBaseV4);
            if (ImGui::BeginChild("##p2_rtab_wlib", ImVec2(-1.0f, pickerH), true)) {
                const auto& catalog = rightWidgetCatalog();
                const char* lastCat = nullptr;
                for (const auto& meta : catalog) {
                    if (!lastCat || std::strcmp(lastCat, meta.categoryZh) != 0) {
                        if (lastCat) ImGui::Dummy(ImVec2(0.0f, 4.0f * s));
                        lastCat = meta.categoryZh;
                        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colAccentSky), "▎ %s", lastCat);
                        ImGui::Separator();
                    }
                    auto it = std::find_if(rightTabDraftWidgets_.begin(), rightTabDraftWidgets_.end(),
                                           [&](const RightDockWidgetItem& item) { return item.id == meta.id; });
                    bool checked = (it != rightTabDraftWidgets_.end());
                    ImGui::PushID(static_cast<int>(meta.id));
                    if (ImGui::Checkbox(meta.titleZh, &checked)) {
                        if (checked && it == rightTabDraftWidgets_.end()) {
                            rightTabDraftWidgets_.push_back(RightDockWidgetItem{meta.id, meta.defaultHeightPx});
                        } else if (!checked && it != rightTabDraftWidgets_.end()) {
                            rightTabDraftWidgets_.erase(it);
                        }
                    }
                    ImGui::SameLine();
                    ImGui::TextDisabled("— %s", meta.descZh);
                    ImGui::PopID();
                }
            }
            ImGui::EndChild();
            ImGui::PopStyleColor(1);

            ImGui::Dummy(ImVec2(0.0f, 8.0f * s));
            const float bh = std::round(30.0f * s);
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);

            if (!rightTabModalIsNew_ && rightDockLayout_.tabs.size() > 1u &&
                rightTabEditIndex_ >= 0 && static_cast<std::size_t>(rightTabEditIndex_) < rightDockLayout_.tabs.size()) {
                ImGui::PushStyleColor(ImGuiCol_Button, tint(138.0f / 255.0f, 26.0f / 255.0f, 36.0f / 255.0f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(185.0f / 255.0f, 32.0f / 255.0f, 44.0f / 255.0f, 1.0f));
                if (ImGui::Button("删除标签页##p2_rtab_del", ImVec2(96.0f * s, bh))) {
                    rightDockLayout_.tabs.erase(rightDockLayout_.tabs.begin() + rightTabEditIndex_);
                    rightDockLayout_ = sanitizeRightDockLayout(std::move(rightDockLayout_));
                    rightTabModalOpen_ = false;
                }
                ImGui::PopStyleColor(2);
                ImGui::SameLine(0.0f, 6.0f * s);
            }
            if (ImGui::Button("恢复默认##p2_rtab_rst", ImVec2(84.0f * s, bh))) {
                rightDockLayout_ = defaultRightDockLayout();
                rightTabModalOpen_ = false;
            }

            const float rightBtnsW = 156.0f * s;
            const float curX = ImGui::GetCursorPosX();
            const float targetX = ImGui::GetWindowContentRegionMax().x - rightBtnsW;
            if (targetX > curX + 8.0f * s) {
                ImGui::SameLine();
                ImGui::SetCursorPosX(targetX);
            } else {
                ImGui::SameLine(0.0f, 8.0f * s);
            }
            const bool cancelClick = ImGui::Button("取消##p2_rtab_cancel", ImVec2(72.0f * s, bh)) ||
                                     ImGui::IsKeyPressed(ImGuiKey_Escape, false);
            if (cancelClick) rightTabModalOpen_ = false;

            ImGui::SameLine(0.0f, 8.0f * s);
            ImGui::PushStyleColor(ImGuiCol_Button, tint(2.0f / 255.0f, 132.0f / 255.0f, 199.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(14.0f / 255.0f, 165.0f / 255.0f, 233.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, tint(248.0f / 255.0f, 250.0f / 255.0f, 252.0f / 255.0f, 1.0f));
            if (ImGui::Button("保存##p2_rtab_save", ImVec2(72.0f * s, bh))) {
                std::string finalName = rightTabNameBuf_;
                if (finalName.empty()) finalName = "自定义标签";
                if (rightTabModalIsNew_) {
                    rightDockLayout_.tabs.push_back(RightDockTabConfig{std::move(finalName), rightTabDraftWidgets_});
                    rightDockLayout_.activeTab = static_cast<int>(rightDockLayout_.tabs.size()) - 1;
                } else if (rightTabEditIndex_ >= 0 &&
                           static_cast<std::size_t>(rightTabEditIndex_) < rightDockLayout_.tabs.size()) {
                    rightDockLayout_.tabs[static_cast<std::size_t>(rightTabEditIndex_)].title = std::move(finalName);
                    rightDockLayout_.tabs[static_cast<std::size_t>(rightTabEditIndex_)].widgets = rightTabDraftWidgets_;
                }
                rightDockLayout_ = sanitizeRightDockLayout(std::move(rightDockLayout_));
                rightTabModalOpen_ = false;
            }
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(1);
        }
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(3);
    }

    // 4D. Configurable External Code Editor Modal
    if (extEditorModalOpen_) {
        drawModalBackdrop();
        const float mw = std::round(std::min(580.0f * s, disp.x - 36.0f));
        const float mh = std::round(std::min(430.0f * s, disp.y - 48.0f));
        ImGui::SetNextWindowPos(ImVec2((disp.x - mw) * 0.5f, (disp.y - mh) * 0.5f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(mw, mh), ImGuiCond_Always);
        ImGui::SetNextWindowFocus();
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 11.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(20.0f * s, 18.0f * s));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(17.0f / 255.0f, 23.0f / 255.0f, 35.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(52.0f / 255.0f, 74.0f / 255.0f, 108.0f / 255.0f, 1.0f));
        if (ImGui::Begin("外部编辑器配置###plan2_ext_ed_modal", nullptr, dockWinFlags)) {
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "外部代码编辑器配置");
            ImGui::SameLine();
            ImGui::TextDisabled("（保存后持久化到 viewer_prefs.json）");
            ImGui::Dummy(ImVec2(0.0f, 8.0f * s));

            // 1-Click Presets from auto-detected local editors
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colAccentSky), "已检测到的本地编辑器（点击一键填充）:");
            ImGui::Dummy(ImVec2(0.0f, 4.0f * s));
            {
                const float availW = ImGui::GetContentRegionAvail().x;
                float usedX = 0.0f;
                const float chipH = std::round(26.0f * s);
                ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
                auto drawPresetChip = [&](const char* id, const char* label, bool isSel) -> bool {
                    const float w = std::round(ImGui::CalcTextSize(label).x + 18.0f * s);
                    if (usedX > 0.0f && usedX + w > availW) {
                        usedX = 0.0f;
                    } else if (usedX > 0.0f) {
                        ImGui::SameLine(0.0f, 6.0f * s);
                    }
                    usedX += w + 6.0f * s;
                    ImGui::PushStyleColor(ImGuiCol_Button, isSel ? tint(18.0f / 255.0f, 52.0f / 255.0f, 84.0f / 255.0f, 1.0f)
                                                                 : tint(22.0f / 255.0f, 30.0f / 255.0f, 46.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(28.0f / 255.0f, 68.0f / 255.0f, 108.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_Text, isSel ? tint(125.0f / 255.0f, 211.0f / 255.0f, 252.0f / 255.0f, 1.0f)
                                                               : tint(206.0f / 255.0f, 218.0f / 255.0f, 234.0f / 255.0f, 1.0f));
                    const bool clk = ImGui::Button((std::string(label) + "##" + id).c_str(), ImVec2(w, chipH));
                    ImGui::PopStyleColor(3);
                    return clk;
                };

                if (drawPresetChip("auto", "自动检测 (推荐)", extEditorPathBuf_[0] == '\0')) {
                    extEditorPathBuf_[0] = '\0';
                    extEditorArgsBuf_[0] = '\0';
                    extEditorStatusMsg_.clear();
                }
                for (std::size_t di = 0; di < detectedEditors_.size(); ++di) {
                    const auto& ed = detectedEditors_[di];
                    const bool sel = (std::string(extEditorPathBuf_) == ed.executablePath);
                    if (drawPresetChip(ed.id.c_str(), ed.displayName.c_str(), sel)) {
                        std::snprintf(extEditorPathBuf_, sizeof extEditorPathBuf_, "%s", ed.executablePath.c_str());
                        std::snprintf(extEditorArgsBuf_, sizeof extEditorArgsBuf_, "%s", ed.defaultArgs.c_str());
                        extEditorStatusMsg_.clear();
                    }
                }
                ImGui::PopStyleVar(1);
            }

            ImGui::Dummy(ImVec2(0.0f, 10.0f * s));
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextChip), "编辑器可执行文件路径（留空则自动检测）：");
            ImGui::Dummy(ImVec2(0.0f, 3.0f * s));
            {
                const float browseW = std::round(78.0f * s);
                const float inpW = std::max(120.0f, ImGui::GetContentRegionAvail().x - browseW - 8.0f * s);
                ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * s, 6.0f * s));
                ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
                ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
                ImGui::PushStyleColor(ImGuiCol_Border, tint(42.0f / 255.0f, 58.0f / 255.0f, 84.0f / 255.0f, 1.0f));
                ImGui::SetNextItemWidth(inpW);
                ImGui::InputTextWithHint("##p2_ext_path", "例如：C:\\Program Files\\Microsoft VS Code\\Code.exe",
                                         extEditorPathBuf_, sizeof(extEditorPathBuf_));
                ImGui::PopStyleColor(2);
                ImGui::PopStyleVar(3);

                ImGui::SameLine(0.0f, 8.0f * s);
                ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
                ImGui::PushStyleColor(ImGuiCol_Button, tint(25.0f / 255.0f, 36.0f / 255.0f, 54.0f / 255.0f, 1.0f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(36.0f / 255.0f, 52.0f / 255.0f, 78.0f / 255.0f, 1.0f));
                if (ImGui::Button("浏览...##p2_ext_browse", ImVec2(browseW, ImGui::GetFrameHeight()))) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::BrowseExternalEditor;
                    queueAction(std::move(act));
                }
                ImGui::PopStyleColor(2);
                ImGui::PopStyleVar(1);
            }

            ImGui::Dummy(ImVec2(0.0f, 8.0f * s));
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextChip), "启动参数模板（可选，留空自动匹配）：");
            ImGui::Dummy(ImVec2(0.0f, 3.0f * s));
            {
                ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * s, 6.0f * s));
                ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
                ImGui::PushStyleColor(ImGuiCol_FrameBg, bgBaseV4);
                ImGui::PushStyleColor(ImGuiCol_Border, tint(42.0f / 255.0f, 58.0f / 255.0f, 84.0f / 255.0f, 1.0f));
                ImGui::SetNextItemWidth(-1.0f);
                ImGui::InputTextWithHint("##p2_ext_args", "{dir} -g {file}:{line}",
                                         extEditorArgsBuf_, sizeof(extEditorArgsBuf_));
                ImGui::PopStyleColor(2);
                ImGui::PopStyleVar(3);
                ImGui::TextDisabled("可用变量：{dir} 场景目录 · {file} 当前文件 · {line} 光标行号");
            }

            if (!extEditorStatusMsg_.empty()) {
                ImGui::Dummy(ImVec2(0.0f, 4.0f * s));
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colEmerald), "%s", extEditorStatusMsg_.c_str());
            }

            // Bottom action buttons
            const float bh = std::round(32.0f * s);
            const float bottomY = ImGui::GetWindowHeight() - bh - 18.0f * s;
            if (ImGui::GetCursorPosY() < bottomY) ImGui::SetCursorPosY(bottomY);
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
            if (ImGui::Button("恢复自动##p2_ext_reset", ImVec2(88.0f * s, bh))) {
                extEditorPathBuf_[0] = '\0';
                extEditorArgsBuf_[0] = '\0';
            }

            const float rightBtnsW = 176.0f * s;
            const float targetX = ImGui::GetWindowContentRegionMax().x - rightBtnsW;
            if (targetX > ImGui::GetCursorPosX() + 8.0f * s) {
                ImGui::SameLine();
                ImGui::SetCursorPosX(targetX);
            } else {
                ImGui::SameLine(0.0f, 8.0f * s);
            }
            const bool cancelClick = ImGui::Button("取消##p2_ext_cancel", ImVec2(76.0f * s, bh)) ||
                                     ImGui::IsKeyPressed(ImGuiKey_Escape, false);
            if (cancelClick) extEditorModalOpen_ = false;

            ImGui::SameLine(0.0f, 8.0f * s);
            ImGui::PushStyleColor(ImGuiCol_Button, tint(2.0f / 255.0f, 132.0f / 255.0f, 199.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(14.0f / 255.0f, 165.0f / 255.0f, 233.0f / 255.0f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_Text, tint(248.0f / 255.0f, 250.0f / 255.0f, 252.0f / 255.0f, 1.0f));
            if (ImGui::Button("保存配置##p2_ext_save", ImVec2(92.0f * s, bh))) {
                extEditorPath_ = extEditorPathBuf_;
                extEditorArgs_ = extEditorArgsBuf_;
                WorkbenchAction act{};
                act.kind = WorkbenchAction::Kind::SaveExternalEditorConfig;
                act.editorPath = extEditorPath_;
                act.editorArgs = extEditorArgs_;
                queueAction(std::move(act));
                extEditorModalOpen_ = false;
            }
            ImGui::PopStyleColor(3);
            ImGui::PopStyleVar(1);
        }
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(3);
    }

    // Plan-2 floating bottom-center status toast (Import / Export / Drag-Drop / CRUD feedback)
    if (!statusMessage_.empty()) {
        const double nowS = ImGui::GetTime();
        if (statusJustUpdated_ || statusShownAtS_ < 0.0) {
            statusShownAtS_ = nowS;
            statusJustUpdated_ = false;
        }
        const double ttlS = statusIsError_ ? 10.0 : 6.5;
        const float padX = std::round(14.0f * s);
        const float padY = std::round(9.0f * s);
        const float closeSz = std::round(22.0f * s);
        const float maxTextW = std::min(std::round(640.0f * s), std::max(200.0f, disp.x * 0.62f));
        const std::string fitMsg = truncateUtf8(FontTier::Body, s, statusMessage_, maxTextW);
        const ImVec2 mSz = calcTierText(FontTier::Body, s, fitMsg.c_str());
        const float toastW = std::round(padX + 14.0f * s + mSz.x + 12.0f * s + closeSz + 8.0f * s);
        const float toastH = std::round(std::max(36.0f * s, mSz.y + padY * 2.0f));
        const float toastX = std::round((disp.x - toastW) * 0.5f);
        const float toastY = std::round(disp.y - toastH - 46.0f * s);

        ImGui::SetNextWindowPos(ImVec2(toastX, toastY), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(toastW, toastH), ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
        constexpr ImGuiWindowFlags toastFlags =
            ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
            ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
            ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing;
        bool toastHovered = false;
        bool dismissClicked = false;
        if (ImGui::Begin("##plan2_status_toast", nullptr, toastFlags)) {
            ImDrawList* tdl = ImGui::GetWindowDrawList();
            const ImVec2 lo(toastX, toastY);
            const ImVec2 hi(toastX + toastW, toastY + toastH);
            const ImU32 accentCol = statusIsError_ ? colour(224, 82, 92, 255) : colour(52, 198, 134, 255);
            const ImU32 bgCol = statusIsError_ ? colour(34, 16, 20, 246) : colour(14, 24, 34, 246);
            drawSoftShadow(tdl, lo, hi, 6.0f * s, s, 96);
            tdl->AddRectFilled(lo, hi, bgCol, 6.0f * s);
            tdl->AddRect(lo, hi, accentCol, 6.0f * s, 1.0f, ImDrawFlags_None);
            tdl->AddCircleFilled(ImVec2(lo.x + padX + 3.0f * s, lo.y + toastH * 0.5f), 3.4f * s, accentCol, 12);
            drawTierText(tdl, FontTier::Body, s,
                         ImVec2(lo.x + padX + 14.0f * s, lo.y + (toastH - mSz.y) * 0.5f),
                         colour(242, 247, 252, 255), fitMsg.c_str());

            const float cx = hi.x - closeSz - 7.0f * s;
            const float cy = lo.y + (toastH - closeSz) * 0.5f;
            ImGui::SetCursorScreenPos(ImVec2(cx, cy));
            dismissClicked = ImGui::InvisibleButton("##p2_toast_close", ImVec2(closeSz, closeSz));
            const bool cHov = ImGui::IsItemHovered();
            drawCrossIcon(tdl, cx + closeSz * 0.5f, cy + closeSz * 0.5f, 3.6f * s,
                          cHov ? colour(255, 255, 255, 255) : colour(168, 184, 204, 220), s);
            toastHovered = ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem);
        }
        ImGui::End();
        ImGui::PopStyleColor(1);
        ImGui::PopStyleVar(3);

        if (dismissClicked || (!toastHovered && (nowS - statusShownAtS_) >= ttlS)) {
            statusMessage_.clear();
            statusShownAtS_ = -1.0;
        }
    }

    wasTextInputPrevFrame_ = io.WantTextInput;
    if (pushedBodyFont) ImGui::PopFont();
}

// =============================================================================
// Legacy Split-View Modal Workbench (plan2DockMode == false)
// =============================================================================

void ScenarioHubGui::recordLegacyWorkbench() const {
    if (!controls_ || !controls_->scenarioHubOpen.load(std::memory_order_relaxed)) {
        wasOpenPrevFrame_ = false;
        wasTextInputPrevFrame_ = false;
        return;
    }

    const bool justOpened = !wasOpenPrevFrame_;
    const float u = activeLayoutScale();
    const ImVec2 disp = ImGui::GetIO().DisplaySize;
    const float topBarY = std::max(0.0f, controls_->topBarBottomPx.load(std::memory_order_relaxed));

    // 1. Subtle viewport dimming painted PURELY on ImGui::GetBackgroundDrawList().
    // ZERO separate "##Backdrop" ImGui::Begin window — nothing can ever intercept clicks on
    // the Live Scenario Workbench or the Top Bar!
    {
        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        const ImVec2 p0(0.0f, topBarY);
        const ImVec2 p1(disp.x, disp.y);
        bg->AddRectFilled(p0, p1, palette::backdropScrim(188));
        const float vEdge = std::min(disp.x, disp.y) * 0.12f;
        bg->AddRectFilledMultiColor(p0, ImVec2(disp.x, topBarY + vEdge),
                                    colour(2, 5, 10, 104), colour(2, 5, 10, 104),
                                    colour(2, 5, 10, 0), colour(2, 5, 10, 0));
        bg->AddRectFilledMultiColor(ImVec2(0.0f, disp.y - vEdge), p1,
                                    colour(2, 5, 10, 0), colour(2, 5, 10, 0),
                                    colour(2, 5, 10, 118), colour(2, 5, 10, 118));
    }

    // 2. Centered engineering workbench modal (~90% x ~88%, cleanly below Top Bar)
    const float effDpi = std::max(u, disp.y / 1200.0f);
    const float maxW = std::min(1760.0f * effDpi, disp.x * 0.90f);
    const float maxH = std::min(1020.0f * effDpi, (disp.y - topBarY) * 0.90f);
    const float modalW = std::clamp(maxW, std::min(720.0f, disp.x - 20.0f), std::max(320.0f, disp.x - 24.0f));
    const float modalH = std::clamp(maxH, std::min(480.0f, disp.y - topBarY - 20.0f),
                                    std::max(280.0f, disp.y - topBarY - 24.0f));
    const float modalX = std::round((disp.x - modalW) * 0.5f);
    const float modalY = std::round(topBarY + ((disp.y - topBarY) - modalH) * 0.5f);

    {
        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        const float rad = 11.0f * u;
        for (int pass = 3; pass >= 1; --pass) {
            const float exp = static_cast<float>(pass) * 5.5f * u;
            bg->AddRectFilled(ImVec2(modalX - exp, modalY - exp * 0.5f),
                              ImVec2(modalX + modalW + exp, modalY + modalH + exp * 1.1f),
                              colour(0, 3, 8, 40 - pass * 8), rad + exp * 0.45f);
        }
    }

    ImGui::SetNextWindowPos(ImVec2(modalX, modalY), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(modalW, modalH), ImGuiCond_Always);
    // Edge-only focus bring-to-front so Workbench never steals focus on subsequent frames!
    if (justOpened) {
        ImGui::SetNextWindowFocus();
    }

    const bool pushedBodyFont = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.body);
    if (pushedBodyFont) ImGui::PushFont(gProductFonts.body);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 11.0f * u);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8.0f * u, 6.0f * u));
    ImGui::PushStyleVar(ImGuiStyleVar_ScrollbarSize, 9.0f * u);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(0.043f, 0.067f, 0.118f, 0.97f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.145f, 0.215f, 0.325f, 1.00f));
    ImGui::PushStyleColor(ImGuiCol_ChildBg, tint(0.0f, 0.0f, 0.0f, 0.0f));

    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar |
                                   ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;
    if (!ImGui::Begin("实时场景工作台###LiveScenarioWorkbench", nullptr, flags)) {
        ImGui::End();
        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar(5);
        if (pushedBodyFont) ImGui::PopFont();
        return;
    }

    // Determine whether a live simulation or child replay is currently running behind the workbench.
    bool hasRunningBehind = simulationRunning_ || !activeScenarioId_.empty() ||
                            (controls_->replayEnd.load(std::memory_order_relaxed) >
                             controls_->replayStart.load(std::memory_order_relaxed));
    if (!hasRunningBehind) {
        for (const auto& item : liveScenarios_) {
            if (item.isRunningLive) {
                hasRunningBehind = true;
                break;
            }
        }
    }

    // Single-owner Escape handling:
    // - KeyHandler toggles scenarioHubOpen when !WantCaptureKeyboard.
    // - Here we ONLY handle Escape when ImGui captured keyboard AND user was NOT editing text on
    //   either this frame or the previous frame (so Esc inside the Python editor simply unfocuses text!).
    const ImGuiIO& io = ImGui::GetIO();
    if (wasOpenPrevFrame_ && !justOpened && io.WantCaptureKeyboard &&
        !io.WantTextInput && !wasTextInputPrevFrame_ && hasRunningBehind &&
        ImGui::IsKeyPressed(ImGuiKey_Escape, false)) {
        controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
    }
    wasOpenPrevFrame_ = true;

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 winLo = ImGui::GetWindowPos();
    const ImVec2 winHi(winLo.x + modalW, winLo.y + modalH);
    const float padX = std::round(18.0f * u);

    // Subtle top sheen + luminous emerald-cyan accent stripe across top border
    dl->AddRectFilledMultiColor(winLo, ImVec2(winHi.x, winLo.y + 72.0f * u),
                                colour(15, 24, 42, 232), colour(15, 24, 42, 232),
                                colour(11, 17, 30, 0), colour(11, 17, 30, 0));
    dl->AddRectFilledMultiColor(ImVec2(winLo.x + 24.0f * u, winLo.y),
                                ImVec2(winLo.x + modalW * 0.5f, winLo.y + 2.0f * u),
                                colour(52, 211, 153, 30), palette::accentEmerald(235),
                                palette::accentEmerald(235), colour(52, 211, 153, 30));
    dl->AddRectFilledMultiColor(ImVec2(winLo.x + modalW * 0.5f, winLo.y),
                                ImVec2(winHi.x - 24.0f * u, winLo.y + 2.0f * u),
                                palette::accentCyan(235), colour(56, 189, 248, 25),
                                colour(56, 189, 248, 25), palette::accentCyan(235));

    // Shared crisp button palettes
    const ButtonPalette palEmerald{
        tint(0.08f, 0.52f, 0.40f, 0.96f),
        tint(0.11f, 0.64f, 0.48f, 0.98f),
        tint(0.06f, 0.42f, 0.32f, 1.00f),
        tint(0.24f, 0.85f, 0.62f, 0.90f),
        tint(0.96f, 1.00f, 0.98f, 1.00f),
        palette::textPrimary(255),
    };
    const ButtonPalette palCyan{
        tint(0.09f, 0.36f, 0.56f, 0.95f),
        tint(0.13f, 0.46f, 0.70f, 0.98f),
        tint(0.07f, 0.29f, 0.46f, 1.00f),
        tint(0.28f, 0.76f, 0.98f, 0.88f),
        tint(0.95f, 0.99f, 1.00f, 1.00f),
        palette::accentCyan(255),
    };
    const ButtonPalette palNeutral{
        tint(0.09f, 0.14f, 0.23f, 0.92f),
        tint(0.14f, 0.21f, 0.33f, 0.96f),
        tint(0.07f, 0.11f, 0.19f, 1.00f),
        tint(0.24f, 0.34f, 0.48f, 0.80f),
        tint(0.86f, 0.91f, 0.97f, 0.96f),
        palette::accentCyan(220),
    };
    const ButtonPalette palAmber{
        tint(0.42f, 0.27f, 0.07f, 0.94f),
        tint(0.54f, 0.36f, 0.10f, 0.98f),
        tint(0.34f, 0.21f, 0.05f, 1.00f),
        tint(0.96f, 0.70f, 0.20f, 0.88f),
        tint(1.00f, 0.96f, 0.86f, 1.00f),
        palette::accentAmber(255),
    };
    const ButtonPalette palDanger{
        tint(0.42f, 0.11f, 0.14f, 0.92f),
        tint(0.58f, 0.16f, 0.20f, 0.98f),
        tint(0.34f, 0.08f, 0.10f, 1.00f),
        tint(0.95f, 0.36f, 0.38f, 0.86f),
        tint(1.00f, 0.90f, 0.90f, 1.00f),
        palette::dangerRed(255),
    };

    // =========================================================================
    // TOP HEADER STRIP (~50px): Brand Masthead | Live MCP Badge + Copy + Close
    // =========================================================================
    const float headerH = std::round(50.0f * u);
    const float hdrBtnH = std::round(30.0f * u);
    const float hdrBtnY = winLo.y + std::round((headerH - hdrBtnH) * 0.5f);

    // Left: Emblem + 实时场景工作台 + Subtitle
    const float emblemR = 12.5f * u;
    drawAerospaceEmblem(dl, winLo.x + padX + emblemR, winLo.y + headerH * 0.5f, emblemR, u);
    const float brandX = winLo.x + padX + emblemR * 2.0f + 11.0f * u;
    const ImVec2 titleSz = calcTierText(FontTier::Header, u, "实时场景工作台");
    drawTierText(dl, FontTier::Header, u, ImVec2(brandX, winLo.y + (headerH - titleSz.y) * 0.5f - 0.5f * u),
                 palette::textPrimary(255), "实时场景工作台");
    float brandRightX = brandX + titleSz.x + 12.0f * u;
    if (modalW > 980.0f * u) {
        dl->AddLine(ImVec2(brandRightX, winLo.y + 14.0f * u), ImVec2(brandRightX, winLo.y + headerH - 14.0f * u),
                    palette::hairline(220), 1.0f);
        brandRightX += 11.0f * u;
        const char* subTxt = "Python 实时物理推演 · MCP 双向同步";
        const ImVec2 subSz = calcTierText(FontTier::Micro, u, subTxt);
        drawTierText(dl, FontTier::Micro, u, ImVec2(brandRightX, winLo.y + (headerH - subSz.y) * 0.5f),
                     palette::textSecondary(225), subTxt);
        brandRightX += subSz.x + 14.0f * u;
    }

    // Right side of Top Header Strip (laid out right-to-left cleanly so nothing ever clips)
    float rightEdgeX = winHi.x - padX;
    if (hasRunningBehind) {
        const float closeW = std::round(96.0f * u);
        rightEdgeX -= closeW;
        ImGui::SetCursorScreenPos(ImVec2(rightEdgeX, hdrBtnY));
        if (drawStyledButton("关闭 (Esc)##wb_close", ImVec2(closeW, hdrBtnH), palNeutral, u)) {
            controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
        }
        rightEdgeX -= 8.0f * u;
    }

    {
        const float refW = std::round(60.0f * u);
        rightEdgeX -= refW;
        ImGui::SetCursorScreenPos(ImVec2(rightEdgeX, hdrBtnY));
        if (drawStyledButton("刷新##wb_refresh", ImVec2(refW, hdrBtnH), palNeutral, u)) {
            hasPendingRefresh_ = true;
        }
        rightEdgeX -= 8.0f * u;
    }

    // Live MCP Server Badge + [复制地址] button
    {
        const double nowS = ImGui::GetTime();
        const bool showCopied = (mcpCopiedFeedbackUntilS_ > nowS);
        const char* copyLbl = showCopied ? "已复制##wb_copy_mcp" : "复制地址##wb_copy_mcp";
        const float copyW = std::round(82.0f * u);
        rightEdgeX -= copyW;
        ImGui::SetCursorScreenPos(ImVec2(rightEdgeX, hdrBtnY));
        if (drawStyledButton(copyLbl, ImVec2(copyW, hdrBtnH), showCopied ? palEmerald : palNeutral, u)) {
            ImGui::SetClipboardText(mcpEndpointUrl_.c_str());
            mcpCopiedFeedbackUntilS_ = nowS + 2.0;
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("复制内置 MCP 服务地址：%s", mcpEndpointUrl_.c_str());
        }
        rightEdgeX -= 8.0f * u;

        char mcpBadge[160];
        if (mcpOnline_) {
            std::snprintf(mcpBadge, sizeof mcpBadge, "MCP 内置服务在线  %s", mcpEndpointUrl_.c_str());
        } else {
            std::snprintf(mcpBadge, sizeof mcpBadge, "MCP 服务离线  %s", mcpEndpointUrl_.c_str());
        }
        const float maxBadgeW = std::max(120.0f * u, rightEdgeX - brandRightX - 10.0f * u);
        const std::string badgeTrim = truncateUtf8(FontTier::Micro, u, mcpBadge, maxBadgeW - 26.0f * u);
        const ImVec2 bSz = calcTierText(FontTier::Micro, u, badgeTrim.c_str());
        const float badgeW = bSz.x + 26.0f * u;
        if (rightEdgeX - badgeW >= brandRightX) {
            const float bx0 = rightEdgeX - badgeW;
            const ImVec2 bLo(bx0, hdrBtnY);
            const ImVec2 bHi(rightEdgeX, hdrBtnY + hdrBtnH);
            dl->AddRectFilled(bLo, bHi, mcpOnline_ ? palette::liveEmeraldBg(190) : palette::surfaceInset(220), 6.0f * u);
            dl->AddRect(bLo, bHi, mcpOnline_ ? palette::accentEmerald(165) : palette::hairline(200), 6.0f * u);
            dl->AddCircleFilled(ImVec2(bx0 + 11.0f * u, hdrBtnY + hdrBtnH * 0.5f), 3.6f * u,
                                mcpOnline_ ? palette::accentEmerald(255) : palette::textMuted(210), 12);
            drawTierText(dl, FontTier::Micro, u,
                         ImVec2(bx0 + 20.0f * u, hdrBtnY + (hdrBtnH - bSz.y) * 0.5f),
                         mcpOnline_ ? colour(188, 248, 222, 255) : palette::textMuted(230),
                         badgeTrim.c_str());
        }
    }

    dl->AddLine(ImVec2(winLo.x, winLo.y + headerH), ImVec2(winHi.x, winLo.y + headerH),
                palette::hairline(255), 1.0f);

    // Optional compact toast strip (only takes vertical space when statusMessage_ is non-empty)
    float bodyTopY = winLo.y + headerH + 12.0f * u;
    if (!statusMessage_.empty()) {
        const float toastH = std::round(26.0f * u);
        const ImVec2 tLo(winLo.x + padX, winLo.y + headerH + 7.0f * u);
        const ImVec2 tHi(winHi.x - padX, tLo.y + toastH);
        dl->AddRectFilled(tLo, tHi, statusIsError_ ? colour(78, 22, 26, 215) : palette::liveEmeraldBg(200), 6.0f * u);
        dl->AddRect(tLo, tHi, statusIsError_ ? palette::dangerRed(195) : palette::accentEmerald(175), 6.0f * u);
        const ImVec2 mSz = calcTierText(FontTier::Micro, u, statusMessage_.c_str());
        drawTierText(dl, FontTier::Micro, u, ImVec2(tLo.x + 11.0f * u, tLo.y + (toastH - mSz.y) * 0.5f),
                     statusIsError_ ? colour(255, 194, 190, 255) : colour(178, 248, 218, 255),
                     truncateUtf8(FontTier::Micro, u, statusMessage_, tHi.x - tLo.x - 22.0f * u).c_str());
        bodyTopY = tHi.y + 9.0f * u;
    }

    const float bodyW = std::max(300.0f, modalW - padX * 2.0f);
    const float bodyH = std::max(220.0f, (winHi.y - 14.0f * u) - bodyTopY);
    const float splitGap = std::round(14.0f * u);
    const float leftW = std::round((bodyW - splitGap) * 0.34f);
    const float rightW = std::max(260.0f, bodyW - splitGap - leftW);

    // =========================================================================
    // LEFT PANE (34%): 实时场景列表 (Dynamic Human & MCP CRUD + Nested Child Replays)
    // =========================================================================
    {
        const ImVec2 lLo(winLo.x + padX, bodyTopY);
        const ImVec2 lHi(lLo.x + leftW, lLo.y + bodyH);
        dl->AddRectFilled(lLo, lHi, palette::surfaceElevated(236), 9.0f * u);
        dl->AddRect(lLo, lHi, palette::hairline(255), 9.0f * u, 1.0f, ImDrawFlags_None);

        const float innerPad = std::round(12.0f * u);
        ImGui::SetCursorScreenPos(ImVec2(lLo.x + innerPad, lLo.y + innerPad));
        if (ImGui::BeginChild("##wb_left_pane", ImVec2(leftW - innerPad * 2.0f, bodyH - innerPad * 2.0f),
                              false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
            ImDrawList* ldl = ImGui::GetWindowDrawList();
            const float cw = ImGui::GetContentRegionAvail().x;

            // Section Title + Count
            {
                const ImVec2 hp = ImGui::GetCursorScreenPos();
                char hdr[64];
                std::snprintf(hdr, sizeof hdr, "实时场景列表 (%zu)", liveScenarios_.size());
                drawTierText(ldl, FontTier::CardTitle, u, hp, palette::textPrimary(255), hdr);
                const char* syncHint = "Human · MCP 同步";
                const ImVec2 shSz = calcTierText(FontTier::Micro, u, syncHint);
                drawTierText(ldl, FontTier::Micro, u, ImVec2(hp.x + cw - shSz.x, hp.y + 3.0f * u),
                             palette::textMuted(235), syncHint);
                ImGui::Dummy(ImVec2(cw, calcTierText(FontTier::CardTitle, u, "A").y + 4.0f * u));
            }

            // Search Input
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * u);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(9.0f * u, 6.0f * u));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
            ImGui::PushStyleColor(ImGuiCol_FrameBg, tint(0.028f, 0.045f, 0.078f, 0.98f));
            ImGui::PushStyleColor(ImGuiCol_Border, tint(0.145f, 0.220f, 0.335f, 1.00f));
            ImGui::SetNextItemWidth(cw);
            ImGui::InputTextWithHint("##wb_search", "搜索实时场景...", searchBuf_, sizeof(searchBuf_));
            ImGui::PopStyleColor(2);
            ImGui::PopStyleVar(3);

            // CRUD Toolbar Row: [+ 新建场景] [克隆] [删除 / 确认删除]
            const LiveScenarioItem* curSel = findSelectedScenario();
            const bool hasSel = (curSel != nullptr);
            const float crudBtnH = std::round(30.0f * u);
            const float btnGap = 6.0f * u;
            const bool confirmingDel = (hasSel && confirmDeleteId_ == curSel->id);

            const float newBtnW = std::round(112.0f * u);
            if (drawStyledButton("新建场景##wb_new", ImVec2(newBtnW, crudBtnH), palEmerald, u, ButtonGlyph::Plus, true)) {
                confirmDeleteId_.clear();
                const std::string newId = makeUniqueScenarioId("live_scenario");
                const std::string newTitle = "新建实时场景 " + newId;
                const std::string starter = makeStarterPythonScript(newId, newTitle);
                WorkbenchAction act{};
                act.kind = WorkbenchAction::Kind::CreateScenario;
                act.scenarioId = newId;
                act.newScenarioId = newId;
                act.pythonCode = starter;
                queueAction(std::move(act));
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("在 scenarios/ 下新建一个 Python 实时计算场景脚本");
            }

            ImGui::SameLine(0.0f, btnGap);
            const float cloneBtnW = std::round(56.0f * u);
            if (drawStyledButton("克隆##wb_clone", ImVec2(cloneBtnW, crudBtnH), palNeutral, u, ButtonGlyph::None, hasSel)) {
                confirmDeleteId_.clear();
                const std::string cloneId = makeUniqueScenarioId(curSel->id + "_copy");
                WorkbenchAction act{};
                act.kind = WorkbenchAction::Kind::CloneScenario;
                act.scenarioId = curSel->id;
                act.newScenarioId = cloneId;
                act.pythonCode = editorBuffer_.empty() ? curSel->pythonCode : editorBuffer_;
                queueAction(std::move(act));
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("复制当前选中的实时场景及其 Python 脚本");
            }

            ImGui::SameLine(0.0f, btnGap);
            const float remW = std::max(54.0f * u, ImGui::GetContentRegionAvail().x);
            if (confirmingDel) {
                const float okW = std::round((remW - btnGap) * 0.62f);
                const float canW = std::max(38.0f * u, remW - btnGap - okW);
                if (drawStyledButton("确认删除##wb_del_ok", ImVec2(okW, crudBtnH), palDanger, u)) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::DeleteScenario;
                    act.scenarioId = curSel->id;
                    queueAction(std::move(act));
                    confirmDeleteId_.clear();
                }
                ImGui::SameLine(0.0f, btnGap);
                if (drawStyledButton("取消##wb_del_cancel", ImVec2(canW, crudBtnH), palNeutral, u)) {
                    confirmDeleteId_.clear();
                }
            } else {
                if (drawStyledButton("删除##wb_delete", ImVec2(remW, crudBtnH), palDanger, u, ButtonGlyph::None, hasSel)) {
                    confirmDeleteId_ = curSel->id;
                }
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("删除选中的实时场景及其全部衍生回放");
                }
            }

            // Secondary Package Toolbar Row: [导入场景] [导出场景]
            ImGui::Dummy(ImVec2(0.0f, 3.0f * u));
            const float pkgBtnW = std::round((cw - btnGap) * 0.5f);
            if (drawStyledButton("导入场景##wb_import", ImVec2(pkgBtnW, std::round(26.0f * u)), palNeutral, u, ButtonGlyph::None, true)) {
                WorkbenchAction act{};
                act.kind = WorkbenchAction::Kind::ImportScenario;
                queueAction(std::move(act));
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("导入 .fsimscene / .zip 场景包或 .py 脚本（也支持直接拖拽至窗口）");
            }
            ImGui::SameLine(0.0f, btnGap);
            if (drawStyledButton("导出场景##wb_export", ImVec2(std::max(54.0f * u, ImGui::GetContentRegionAvail().x), std::round(26.0f * u)),
                                 palNeutral, u, ButtonGlyph::None, hasSel)) {
                WorkbenchAction act{};
                act.kind = WorkbenchAction::Kind::ExportScenario;
                act.scenarioId = curSel->id;
                queueAction(std::move(act));
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("导出当前选中的场景为可分享的 .fsimscene 场景包");
            }

            ImGui::Dummy(ImVec2(0.0f, 3.0f * u));
            const ImVec2 sepPos = ImGui::GetCursorScreenPos();
            ldl->AddLine(sepPos, ImVec2(sepPos.x + cw, sepPos.y), palette::hairline(185), 1.0f);
            ImGui::Dummy(ImVec2(0.0f, 4.0f * u));

            // Scrollable Live Scenario List + Strictly Nested Child Replays under Selected Card
            const std::string needle = toLowerAscii(searchBuf_);
            if (ImGui::BeginChild("##wb_scenario_scroll", ImVec2(0.0f, 0.0f), false)) {
                ImDrawList* sdl = ImGui::GetWindowDrawList();
                const float listAvailW = std::max(120.0f, ImGui::GetContentRegionAvail().x - 2.0f * u);
                int matchCount = 0;

                for (std::size_t idx = 0; idx < liveScenarios_.size(); ++idx) {
                    const auto& item = liveScenarios_[idx];
                    if (!needle.empty()) {
                        bool match = containsIgnoreCase(item.id, needle) ||
                                     containsIgnoreCase(item.title, needle) ||
                                     containsIgnoreCase(item.description, needle) ||
                                     containsIgnoreCase(item.scriptPath, needle);
                        for (const auto& tg : item.tags) {
                            if (containsIgnoreCase(tg, needle)) match = true;
                        }
                        if (!match) continue;
                    }
                    ++matchCount;

                    const bool isSel = (curSel && curSel->id == item.id);
                    const bool isLive = item.isRunningLive || (!activeScenarioId_.empty() && activeScenarioId_ == item.id);
                    const std::string displayTitle = item.title.empty() ? item.id : item.title;
                    const std::string displayPath = item.scriptPath.empty()
                        ? ("scenarios/" + item.id + "/scenario.py")
                        : item.scriptPath;

                    ImGui::PushID(item.id.c_str());

                    // 1. Clickable Scenario Header Card (STRICTLY non-overlapping with nested child replay rows!)
                    const float lineTitleH = calcTierText(FontTier::CardTitle, u, "A").y;
                    const float lineMicroH = calcTierText(FontTier::Micro, u, "A").y;
                    const bool hasTags = !item.tags.empty();
                    const float hdrH = std::round(12.0f * u + lineTitleH + 4.0f * u + lineMicroH +
                                                  (item.description.empty() ? 0.0f : (4.0f * u + lineMicroH)) +
                                                  (hasTags ? (5.0f * u + lineMicroH + 4.0f * u) : 0.0f) + 10.0f * u);
                    const ImVec2 hLo = ImGui::GetCursorScreenPos();
                    const ImVec2 hHi(hLo.x + listAvailW, hLo.y + hdrH);

                    const bool clickedRow = ImGui::InvisibleButton("##scen_row_btn", ImVec2(listAvailW, hdrH));
                    const bool rowHov = ImGui::IsItemHovered();
                    if (clickedRow && !isSel) {
                        confirmDeleteId_.clear();
                        externalSyncFlag_ = false;
                        loadSelectedCodeIntoEditor(&item);
                    }

                    const float rad = 7.0f * u;
                    const ImU32 cardBg = isSel    ? colour(20, 38, 66, 248)
                                       : rowHov   ? colour(20, 32, 54, 242)
                                                  : colour(13, 21, 36, 236);
                    const ImU32 cardBdr = isLive ? palette::accentEmerald(235)
                                        : isSel  ? palette::accentCyan(230)
                                        : rowHov ? palette::hairlineBright(225)
                                                 : palette::hairline(215);
                    sdl->AddRectFilled(hLo, hHi, cardBg, rad,
                                       isSel ? ImDrawFlags_RoundCornersTop : ImDrawFlags_RoundCornersAll);
                    sdl->AddRect(hLo, hHi, cardBdr, rad,
                                 (isSel || isLive) ? 1.4f : 1.0f,
                                 isSel ? ImDrawFlags_RoundCornersTop : ImDrawFlags_RoundCornersAll);

                    if (isLive || isSel) {
                        sdl->AddRectFilled(ImVec2(hLo.x, hLo.y + 6.0f * u),
                                           ImVec2(hLo.x + 3.5f * u, hHi.y - 6.0f * u),
                                           isLive ? palette::accentEmerald(255) : palette::accentCyan(255), 1.8f * u);
                    }

                    const float tx = hLo.x + 12.0f * u;
                    const float rowTextMaxW = std::max(60.0f, listAvailW - 22.0f * u);
                    float ty = hLo.y + 9.0f * u;

                    // Row 1: Pulsing Emerald live status dot/pill + Scenario Title
                    float titleStartX = tx;
                    if (isLive) {
                        const float pulse = 0.65f + 0.35f * static_cast<float>(std::sin(ImGui::GetTime() * 4.2));
                        const int dotA = static_cast<int>(std::clamp(pulse * 255.0f, 140.0f, 255.0f));
                        const char* liveLbl = "实时计算中";
                        const ImVec2 lSz = calcTierText(FontTier::Micro, u, liveLbl);
                        const float pillW = lSz.x + 19.0f * u;
                        const float pillH = lSz.y + 4.0f * u;
                        const float pillY = ty + (lineTitleH - pillH) * 0.5f;
                        sdl->AddRectFilled(ImVec2(tx, pillY), ImVec2(tx + pillW, pillY + pillH),
                                           palette::liveEmeraldBg(235), pillH * 0.5f);
                        sdl->AddRect(ImVec2(tx, pillY), ImVec2(tx + pillW, pillY + pillH),
                                     palette::accentEmerald(200), pillH * 0.5f);
                        sdl->AddCircleFilled(ImVec2(tx + 7.5f * u, pillY + pillH * 0.5f), 3.0f * u,
                                             palette::accentEmerald(dotA), 10);
                        drawTierText(sdl, FontTier::Micro, u, ImVec2(tx + 14.0f * u, pillY + 2.0f * u),
                                     palette::accentEmerald(255), liveLbl);
                        titleStartX += pillW + 7.0f * u;
                    } else {
                        sdl->AddCircleFilled(ImVec2(tx + 4.0f * u, ty + lineTitleH * 0.5f), 3.2f * u,
                                             isSel ? palette::accentCyan(245) : palette::textMuted(190), 10);
                        titleStartX += 13.0f * u;
                    }

                    const float titleAvailW = std::max(40.0f, (hHi.x - 10.0f * u) - titleStartX);
                    drawTierText(sdl, FontTier::CardTitle, u, ImVec2(titleStartX, ty),
                                 palette::textPrimary(255),
                                 truncateUtf8(FontTier::CardTitle, u, displayTitle, titleAvailW).c_str());
                    ty += lineTitleH + 4.0f * u;

                    // Row 2: Script path + compact derived run count hint (on unselected rows too)
                    char runBadge[32] = {};
                    float runBadgeW = 0.0f;
                    if (!item.derivedRuns.empty()) {
                        std::snprintf(runBadge, sizeof runBadge, "%zu 个回放", item.derivedRuns.size());
                        runBadgeW = calcTierText(FontTier::Micro, u, runBadge).x + 10.0f * u;
                        drawTierText(sdl, FontTier::Micro, u, ImVec2(hHi.x - 10.0f * u - (runBadgeW - 10.0f * u), ty),
                                     palette::accentAmber(230), runBadge);
                    }
                    drawTierText(sdl, FontTier::Micro, u, ImVec2(tx, ty), palette::accentCyan(205),
                                 truncateUtf8(FontTier::Micro, u, displayPath, std::max(40.0f, rowTextMaxW - runBadgeW)).c_str());
                    ty += lineMicroH + 4.0f * u;

                    // Row 3: 1-line description
                    if (!item.description.empty()) {
                        drawTierText(sdl, FontTier::Micro, u, ImVec2(tx, ty), palette::textSecondary(228),
                                     truncateUtf8(FontTier::Micro, u, item.description, rowTextMaxW).c_str());
                        ty += lineMicroH + 4.0f * u;
                    }

                    // Row 4: Tags
                    if (hasTags) {
                        float tagX = tx;
                        const float tagMaxX = hHi.x - 10.0f * u;
                        const float tagH = lineMicroH + 4.0f * u;
                        for (const auto& tg : item.tags) {
                            if (tg.empty()) continue;
                            const ImVec2 tSz = calcTierText(FontTier::Micro, u, tg.c_str());
                            const float tw = tSz.x + 10.0f * u;
                            if (tagX + tw > tagMaxX) break;
                            sdl->AddRectFilled(ImVec2(tagX, ty), ImVec2(tagX + tw, ty + tagH),
                                               colour(26, 42, 68, 210), 3.5f * u);
                            drawTierText(sdl, FontTier::Micro, u, ImVec2(tagX + 5.0f * u, ty + 2.0f * u),
                                         palette::textSecondary(235), tg.c_str());
                            tagX += tw + 5.0f * u;
                        }
                    }

                    // 2. STRICTLY NESTED Child Derived Replays Section (`↳ 衍生回放 (N)`)
                    // Rendered directly underneath the selected Live Scenario card (NEVER top-level!)
                    if (isSel) {
                        const ImVec2 nestTop = ImGui::GetCursorScreenPos();
                        const float nestPadX = 11.0f * u;
                        const float nestPadY = 7.0f * u;

                        // Reserve vertical start right flush against the card header bottom
                        ImGui::SetCursorScreenPos(ImVec2(hLo.x, hHi.y));
                        const ImVec2 boxLo = ImGui::GetCursorScreenPos();

                        // We draw the nested panel background AFTER laying out its real ImGui buttons
                        // using a channel split so background never paints over text/buttons!
                        sdl->ChannelsSplit(2);
                        sdl->ChannelsSetCurrent(1);

                        ImGui::SetCursorScreenPos(ImVec2(boxLo.x + nestPadX + 6.0f * u, boxLo.y + nestPadY));
                        ImGui::BeginGroup();

                        // Nested header: Vector `↳` icon + "衍生回放 (N)"
                        {
                            const ImVec2 nhp = ImGui::GetCursorScreenPos();
                            drawTreeBranchIcon(sdl, nhp.x + 2.0f * u, nhp.y + lineMicroH * 0.55f, 5.2f * u,
                                               palette::accentAmber(245), u);
                            char childHdr[64];
                            std::snprintf(childHdr, sizeof childHdr, "衍生回放 (%zu)", item.derivedRuns.size());
                            drawTierText(sdl, FontTier::Micro, u, ImVec2(nhp.x + 14.0f * u, nhp.y),
                                         palette::accentAmber(248), childHdr);
                            ImGui::Dummy(ImVec2(listAvailW - nestPadX * 2.0f - 8.0f * u, lineMicroH + 4.0f * u));
                        }

                        if (item.derivedRuns.empty()) {
                            ImGui::PushTextWrapPos(boxLo.x + listAvailW - nestPadX);
                            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(palette::textMuted(225)));
                            if (gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.micro)) {
                                ImGui::PushFont(gProductFonts.micro);
                                ImGui::TextWrapped("暂无衍生回放（勾选“同步生成衍生回放”运行实时计算后生成）");
                                ImGui::PopFont();
                            } else {
                                ImGui::TextWrapped("暂无衍生回放（勾选“同步生成衍生回放”运行实时计算后生成）");
                            }
                            ImGui::PopStyleColor();
                            ImGui::PopTextWrapPos();
                        } else {
                            const float innerRowW = std::max(100.0f, listAvailW - nestPadX * 2.0f - 8.0f * u);
                            const float playW = std::round(64.0f * u);
                            const float delW = std::round(26.0f * u);
                            const float btnH = std::round(24.0f * u);
                            const float textColW = std::max(60.0f, innerRowW - playW - delW - 12.0f * u);

                            for (std::size_t ri = 0; ri < item.derivedRuns.size(); ++ri) {
                                const auto& run = item.derivedRuns[ri];
                                ImGui::PushID(run.runId.c_str());
                                const ImVec2 rPos = ImGui::GetCursorScreenPos();
                                const float rowBlockH = std::max(btnH + 4.0f * u, lineMicroH * 2.0f + 6.0f * u);

                                // Subtle inset background per derived run row
                                sdl->AddRectFilled(ImVec2(rPos.x - 4.0f * u, rPos.y),
                                                   ImVec2(rPos.x + innerRowW, rPos.y + rowBlockH),
                                                   colour(10, 16, 28, 225), 5.0f * u);
                                sdl->AddRect(ImVec2(rPos.x - 4.0f * u, rPos.y),
                                             ImVec2(rPos.x + innerRowW, rPos.y + rowBlockH),
                                             colour(56, 48, 32, 165), 5.0f * u);

                                // Left metadata text (runId + timestamp / seed / duration)
                                drawTierText(sdl, FontTier::Micro, u, ImVec2(rPos.x + 2.0f * u, rPos.y + 3.0f * u),
                                             palette::textPrimary(245),
                                             truncateUtf8(FontTier::Micro, u, run.runId, textColW).c_str());
                                char metaBuf[128];
                                if (!run.createdAt.empty()) {
                                    std::snprintf(metaBuf, sizeof metaBuf, "%s · Seed %llu · %.0fs",
                                                  run.createdAt.c_str(),
                                                  static_cast<unsigned long long>(run.seed),
                                                  run.durationS);
                                } else {
                                    std::snprintf(metaBuf, sizeof metaBuf, "Seed %llu · %.0fs",
                                                  static_cast<unsigned long long>(run.seed),
                                                  run.durationS);
                                }
                                drawTierText(sdl, FontTier::Micro, u,
                                             ImVec2(rPos.x + 2.0f * u, rPos.y + 4.0f * u + lineMicroH),
                                             palette::textMuted(235),
                                             truncateUtf8(FontTier::Micro, u, metaBuf, textColW).c_str());

                                // Right real styled buttons: [▶ 回放] and [×]
                                const float btnY = rPos.y + (rowBlockH - btnH) * 0.5f;
                                const float playX = rPos.x + innerRowW - delW - 4.0f * u - playW - 4.0f * u;
                                ImGui::SetCursorScreenPos(ImVec2(playX, btnY));
                                if (drawStyledButton("回放##run_play", ImVec2(playW, btnH), palAmber, u, ButtonGlyph::Play)) {
                                    WorkbenchAction act{};
                                    act.kind = WorkbenchAction::Kind::ReplayChildRun;
                                    act.scenarioId = item.id;
                                    act.childRunId = run.runId;
                                    act.fsrecPath = run.fsrecPath;
                                    act.seed = static_cast<std::int64_t>(run.seed);
                                    queueAction(std::move(act));
                                    controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
                                }
                                if (ImGui::IsItemHovered()) {
                                    ImGui::SetTooltip("播放该实时场景生成的衍生回放：%s", run.runId.c_str());
                                }

                                ImGui::SetCursorScreenPos(ImVec2(playX + playW + 4.0f * u, btnY));
                                if (drawStyledButton("×##run_del", ImVec2(delW, btnH), palDanger, u)) {
                                    WorkbenchAction act{};
                                    act.kind = WorkbenchAction::Kind::DeleteChildRun;
                                    act.scenarioId = item.id;
                                    act.childRunId = run.runId;
                                    act.fsrecPath = run.fsrecPath;
                                    queueAction(std::move(act));
                                }
                                if (ImGui::IsItemHovered()) {
                                    ImGui::SetTooltip("删除此衍生回放文件（不影响父实时场景脚本）");
                                }

                                // Advance cleanly past this run row (Dummy clears IsSetPos for ImGui 1.92 safety)
                                ImGui::SetCursorScreenPos(ImVec2(rPos.x, rPos.y + rowBlockH + 4.0f * u));
                                ImGui::Dummy(ImVec2(innerRowW, 0.0f));
                                ImGui::PopID();
                            }
                        }

                        ImGui::EndGroup();
                        const float contentEndY = ImGui::GetItemRectMax().y + nestPadY;
                        const ImVec2 boxHi(hLo.x + listAvailW, std::max(boxLo.y + 36.0f * u, contentEndY));

                        // Paint nested container background on channel 0 behind foreground items
                        sdl->ChannelsSetCurrent(0);
                        sdl->AddRectFilled(boxLo, boxHi, colour(9, 15, 26, 245), rad, ImDrawFlags_RoundCornersBottom);
                        sdl->AddRect(boxLo, boxHi, isLive ? palette::accentEmerald(180) : palette::accentCyan(175),
                                     rad, 1.0f, ImDrawFlags_RoundCornersBottom);
                        // Amber vertical tree guide bar inside nested replay block
                        sdl->AddRectFilled(ImVec2(boxLo.x + 8.0f * u, boxLo.y + 6.0f * u),
                                           ImVec2(boxLo.x + 10.5f * u, boxHi.y - 6.0f * u),
                                           palette::accentAmber(175), 1.0f);
                        sdl->ChannelsMerge();

                        ImGui::SetCursorScreenPos(ImVec2(nestTop.x, boxHi.y));
                    }

                    ImGui::Dummy(ImVec2(0.0f, 5.0f * u));
                    ImGui::PopID();
                }

                if (matchCount == 0) {
                    const ImVec2 ep = ImGui::GetCursorScreenPos();
                    drawTierText(sdl, FontTier::Body, u, ImVec2(ep.x + 6.0f * u, ep.y + 14.0f * u),
                                 palette::textMuted(235),
                                 liveScenarios_.empty()
                                     ? "暂无实时场景，请点击上方「新建场景」或通过 MCP 创建。"
                                     : "未找到匹配的实时场景，请清空搜索关键词。",
                                 listAvailW - 12.0f * u);
                }
            }
            ImGui::EndChild();
        }
        ImGui::EndChild();
    }

    // =========================================================================
    // RIGHT PANE (66%): Selected Live Scenario Inspector & Built-In Python Editor
    // =========================================================================
    {
        const ImVec2 rLo(winLo.x + padX + leftW + splitGap, bodyTopY);
        const ImVec2 rHi(rLo.x + rightW, rLo.y + bodyH);
        dl->AddRectFilled(rLo, rHi, palette::surfaceElevated(238), 9.0f * u);
        dl->AddRect(rLo, rHi, palette::hairline(255), 9.0f * u, 1.0f, ImDrawFlags_None);

        const float innerPad = std::round(14.0f * u);
        ImGui::SetCursorScreenPos(ImVec2(rLo.x + innerPad, rLo.y + innerPad));
        if (ImGui::BeginChild("##wb_right_pane", ImVec2(rightW - innerPad * 2.0f, bodyH - innerPad * 2.0f),
                              false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
            ImDrawList* rdl = ImGui::GetWindowDrawList();
            const float rw = ImGui::GetContentRegionAvail().x;
            const LiveScenarioItem* sel = findSelectedScenario();

            if (!sel) {
                const ImVec2 p = ImGui::GetCursorScreenPos();
                const float cy = p.y + ImGui::GetContentRegionAvail().y * 0.36f;
                const char* emptyTitle = "尚未选择实时场景";
                const ImVec2 tSz = calcTierText(FontTier::Header, u, emptyTitle);
                drawTierText(rdl, FontTier::Header, u, ImVec2(p.x + (rw - tSz.x) * 0.5f, cy),
                             palette::textPrimary(240), emptyTitle);
                const char* emptySub = "点击左侧「新建场景」编写 Python 实时仿真脚本，或通过内置 MCP 接口动态创建场景。";
                const ImVec2 sSz = calcTierText(FontTier::Body, u, emptySub);
                drawTierText(rdl, FontTier::Body, u, ImVec2(p.x + std::max(8.0f * u, (rw - sSz.x) * 0.5f), cy + 34.0f * u),
                             palette::textSecondary(225), emptySub, rw - 16.0f * u);
            } else {
                const std::string displayTitle = sel->title.empty() ? sel->id : sel->title;
                const std::string displayPath = sel->scriptPath.empty()
                    ? ("scenarios/" + sel->id + "/scenario.py")
                    : sel->scriptPath;

                // --- 1. Inspector Title + Dirty / External Sync Badges + Script Path ---
                {
                    const ImVec2 hp = ImGui::GetCursorScreenPos();
                    const float titleH = calcTierText(FontTier::Header, u, "A").y;
                    const float microH = calcTierText(FontTier::Micro, u, "A").y;

                    const std::string titleTrim = truncateUtf8(FontTier::Header, u, displayTitle, rw * 0.58f);
                    drawTierText(rdl, FontTier::Header, u, hp, palette::textPrimary(255), titleTrim.c_str());
                    float bx = hp.x + calcTierText(FontTier::Header, u, titleTrim.c_str()).x + 10.0f * u;

                    if (editorDirty_) {
                        const char* dTxt = "* 未保存";
                        const ImVec2 dSz = calcTierText(FontTier::Micro, u, dTxt);
                        const float dy = hp.y + (titleH - (dSz.y + 4.0f * u)) * 0.5f;
                        rdl->AddRectFilled(ImVec2(bx, dy), ImVec2(bx + dSz.x + 12.0f * u, dy + dSz.y + 4.0f * u),
                                           palette::replayAmberBg(220), 4.0f * u);
                        drawTierText(rdl, FontTier::Micro, u, ImVec2(bx + 6.0f * u, dy + 2.0f * u),
                                     palette::accentAmber(255), dTxt);
                        bx += dSz.x + 18.0f * u;
                    }
                    if (externalSyncFlag_ && externalSyncScenarioId_ == sel->id) {
                        const char* eTxt = "(外部修改自动同步)";
                        const ImVec2 eSz = calcTierText(FontTier::Micro, u, eTxt);
                        drawTierText(rdl, FontTier::Micro, u, ImVec2(bx, hp.y + (titleH - eSz.y) * 0.5f),
                                     palette::accentEmerald(245), eTxt);
                    }

                    // Right-aligned script path + environment summary
                    char envInfo[128];
                    std::snprintf(envInfo, sizeof envInfo, "%s  ·  太阳时 %s  ·  %d 级海况",
                                  displayPath.c_str(), formatSolarClock(sel->localSolarHour).c_str(),
                                  std::clamp(sel->seaState, 0, 6));
                    const ImVec2 pSz = calcTierText(FontTier::Micro, u, envInfo);
                    if (hp.x + rw - pSz.x > bx + 8.0f * u) {
                        drawTierText(rdl, FontTier::Micro, u,
                                     ImVec2(hp.x + rw - pSz.x, hp.y + (titleH - microH) * 0.5f),
                                     palette::textMuted(235), envInfo);
                    }

                    ImGui::Dummy(ImVec2(rw, titleH + 5.0f * u));
                }

                // --- 2. Action Toolbar Row 1: Primary Real-Time Launch + Save + External Editor ---
                const float tbH = std::round(34.0f * u);
                const float tbGap = 8.0f * u;
                const float runW = std::round(156.0f * u);
                const float saveW = std::round(142.0f * u);
                const float extW = std::round(148.0f * u);

                if (drawStyledButton("启动实时计算##wb_run_live", ImVec2(runW, tbH), palEmerald, u, ButtonGlyph::Play)) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::RunLiveScenario;
                    act.scenarioId = sel->id;
                    act.pythonCode = editorBuffer_;
                    act.recordDerivedReplay = recordDerivedReplay_;
                    act.seed = parseOptionalSeed(seedBuf_);
                    queueAction(std::move(act));
                    editorDirty_ = false;
                    loadedEditorCode_ = editorBuffer_;
                    controls_->scenarioHubOpen.store(false, std::memory_order_relaxed);
                }
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("立即以 1x 实时物理计算启动当前 Python 场景脚本");
                }

                ImGui::SameLine(0.0f, tbGap);
                const char* saveLbl = editorDirty_ ? "保存脚本 * (Ctrl+S)##wb_save" : "保存脚本 (Ctrl+S)##wb_save";
                if (drawStyledButton(saveLbl, ImVec2(saveW, tbH), editorDirty_ ? palCyan : palNeutral, u)) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::SaveScenarioCode;
                    act.scenarioId = sel->id;
                    act.pythonCode = editorBuffer_;
                    queueAction(std::move(act));
                    loadedEditorCode_ = editorBuffer_;
                    editorDirty_ = false;
                    externalSyncFlag_ = false;
                }
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("保存修改到 %s [Ctrl+S]", displayPath.c_str());
                }

                ImGui::SameLine(0.0f, tbGap);
                if (drawStyledButton("外部编辑器打开##wb_ext_edit", ImVec2(extW, tbH), palNeutral, u, ButtonGlyph::External)) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::OpenExternalEditor;
                    act.scenarioId = sel->id;
                    act.pythonCode = editorBuffer_;
                    queueAction(std::move(act));
                }
                if (ImGui::IsItemHovered()) {
                    ImGui::SetTooltip("使用 VS Code / Cursor / 系统默认编辑器打开 %s（保存后自动热同步）", displayPath.c_str());
                }

                // Ctrl+S keyboard shortcut inside the Workbench (works even while typing in the code editor!)
                if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false)) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::SaveScenarioCode;
                    act.scenarioId = sel->id;
                    act.pythonCode = editorBuffer_;
                    queueAction(std::move(act));
                    loadedEditorCode_ = editorBuffer_;
                    editorDirty_ = false;
                    externalSyncFlag_ = false;
                }

                // --- 3. Action Toolbar Row 2: Derived Replay Recording Toggle + Optional Seed ---
                {
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5.0f * u);
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6.0f * u, 4.0f * u));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
                    ImGui::PushStyleColor(ImGuiCol_FrameBg, tint(0.028f, 0.045f, 0.078f, 0.98f));
                    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.16f, 0.24f, 0.36f, 0.95f));
                    ImGui::PushStyleColor(ImGuiCol_CheckMark, tint(0.20f, 0.83f, 0.60f, 1.0f));

                    ImGui::Checkbox("同步生成衍生回放##wb_rec_derived", &recordDerivedReplay_);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("勾选后，本次实时物理计算将同步录制一份衍生回放并归档至 scenarios/%s/runs/",
                                          sel->id.c_str());
                    }

                    ImGui::SameLine(0.0f, 18.0f * u);
                    ImGui::AlignTextToFramePadding();
                    ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(palette::textSecondary(240)), "随机种子");
                    ImGui::SameLine(0.0f, 6.0f * u);
                    ImGui::SetNextItemWidth(std::min(190.0f * u, std::max(110.0f * u, ImGui::GetContentRegionAvail().x)));
                    ImGui::InputTextWithHint("##wb_seed_input", "空 = 每次随机推演", seedBuf_, sizeof(seedBuf_),
                                             ImGuiInputTextFlags_CharsDecimal);
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("留空则每次实时计算生成新随机种子；输入整数可精准复现某次推演轨迹");
                    }

                    ImGui::PopStyleColor(3);
                    ImGui::PopStyleVar(3);
                }

                ImGui::Dummy(ImVec2(0.0f, 2.0f * u));

                // --- 4. Built-In Python Code Editor (#070B12 IDE Surface + Synced Line-Number Gutter) ---
                const float statusBarH = std::round(26.0f * u);
                const float consoleH = consoleExpanded_ ? std::round(110.0f * u) : 0.0f;
                const float consoleGap = consoleExpanded_ ? (6.0f * u) : 0.0f;
                const float availForEditor = ImGui::GetContentRegionAvail().y - statusBarH - consoleH - consoleGap - 4.0f * u;
                const float editorH = std::max(120.0f * u, availForEditor);
                const float gutterW = std::round(48.0f * u);
                const float codeW = std::max(120.0f, rw - gutterW);

                const ImVec2 edLo = ImGui::GetCursorScreenPos();
                const ImVec2 edHi(edLo.x + rw, edLo.y + editorH);

                // Dark IDE surface + gutter background + divider
                rdl->AddRectFilled(edLo, edHi, palette::editorBg(255), 6.0f * u);
                rdl->AddRectFilled(edLo, ImVec2(edLo.x + gutterW, edHi.y), palette::editorGutter(255),
                                   6.0f * u, ImDrawFlags_RoundCornersLeft);
                rdl->AddLine(ImVec2(edLo.x + gutterW, edLo.y + 1.0f),
                             ImVec2(edLo.x + gutterW, edHi.y - 1.0f), palette::hairline(210), 1.0f);

                const bool pushedCodeFont = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.code);
                if (pushedCodeFont) ImGui::PushFont(gProductFonts.code);

                const float codePadY = std::round(8.0f * u);
                const float codeLineH = ImGui::GetTextLineHeight();
                float editorScrollY = 0.0f;

                ImGui::SetCursorScreenPos(ImVec2(edLo.x + gutterW + 1.0f, edLo.y + 1.0f));
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleColor(ImGuiCol_ChildBg, tint(0.0f, 0.0f, 0.0f, 0.0f));
                if (ImGui::BeginChild("##wb_code_host", ImVec2(codeW - 2.0f, editorH - 2.0f), false,
                                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * u, codePadY));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
                    ImGui::PushStyleColor(ImGuiCol_FrameBg, tint(0.027f, 0.043f, 0.071f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_Text, tint(0.89f, 0.94f, 0.99f, 1.0f));

                    // Guarantee valid NUL-terminated buffer capacity for ImGui::InputTextMultiline
                    if (editorBuffer_.capacity() < 512u) editorBuffer_.reserve(512u);
                    CodeEditorCallbackCtx cbCtx{&editorBuffer_, &editorCursorLine_, &editorCursorCol_};
                    const ImGuiInputTextFlags edFlags = ImGuiInputTextFlags_AllowTabInput |
                                                        ImGuiInputTextFlags_CallbackResize |
                                                        ImGuiInputTextFlags_CallbackAlways;
                    if (ImGui::InputTextMultiline("##py_code_editor",
                                                  editorBuffer_.data(),
                                                  editorBuffer_.capacity() + 1u,
                                                  ImVec2(codeW - 2.0f, editorH - 2.0f),
                                                  edFlags,
                                                  &codeEditorInputCallback,
                                                  &cbCtx)) {
                        editorDirty_ = (editorBuffer_ != loadedEditorCode_);
                        externalSyncFlag_ = false;
                    }

                    // Read exact vertical scroll offset from InputTextMultiline's internal child window
                    if (ImGuiWindow* hostWin = ImGui::GetCurrentWindow(); hostWin && !hostWin->DC.ChildWindows.empty()) {
                        editorScrollY = hostWin->DC.ChildWindows.back()->Scroll.y;
                    }

                    ImGui::PopStyleColor(2);
                    ImGui::PopStyleVar(3);
                }
                ImGui::EndChild();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(1);

                // Paint pixel-synced line numbers clipped cleanly inside the left gutter
                const int totalLines = countLines(editorBuffer_);
                {
                    ImFont* gutterFont = ImGui::GetFont();
                    const float gutterPx = ImGui::GetFontSize();
                    rdl->PushClipRect(ImVec2(edLo.x + 1.0f, edLo.y + 1.0f),
                                      ImVec2(edLo.x + gutterW - 1.0f, edHi.y - 1.0f), true);
                    const int firstVis = std::max(0, static_cast<int>(std::floor((editorScrollY - codePadY) / std::max(1.0f, codeLineH))));
                    const int lastVis = std::min(totalLines - 1,
                                                 static_cast<int>(std::ceil((editorScrollY + editorH) / std::max(1.0f, codeLineH))) + 1);
                    for (int ln = firstVis; ln <= lastVis; ++ln) {
                        const float ly = edLo.y + 1.0f + codePadY + static_cast<float>(ln) * codeLineH - editorScrollY;
                        char numBuf[16];
                        std::snprintf(numBuf, sizeof numBuf, "%d", ln + 1);
                        const ImVec2 nSz = gutterFont->CalcTextSizeA(gutterPx, FLT_MAX, 0.0f, numBuf);
                        const bool isCur = (ln + 1 == editorCursorLine_);
                        if (isCur) {
                            rdl->AddRectFilled(ImVec2(edLo.x + 1.0f, ly),
                                               ImVec2(edLo.x + gutterW - 1.0f, ly + codeLineH),
                                               colour(56, 189, 248, 28));
                        }
                        rdl->AddText(gutterFont, gutterPx,
                                     ImVec2(edLo.x + gutterW - 9.0f * u - nSz.x, ly),
                                     isCur ? palette::accentCyan(255) : colour(96, 118, 148, 215),
                                     numBuf);
                    }
                    rdl->PopClipRect();
                }

                if (pushedCodeFont) ImGui::PopFont();

                // Crisp outer IDE frame border
                rdl->AddRect(edLo, edHi, palette::hairlineBright(190), 6.0f * u, 1.0f, ImDrawFlags_None);

                // --- 5. Non-Intrusive Editor Status Bar ---
                std::string syntaxMsg;
                const bool syntaxOk = quickCheckPythonSyntax(editorBuffer_, syntaxMsg);
                const bool effectiveErr = (!consoleOutput_.empty() && consoleIsError_) || !syntaxOk;

                const ImVec2 sbLo(edLo.x, edHi.y + 3.0f * u);
                const ImVec2 sbHi(edHi.x, sbLo.y + statusBarH);
                rdl->AddRectFilled(sbLo, sbHi, colour(11, 18, 30, 242), 5.0f * u);
                rdl->AddRect(sbLo, sbHi, palette::hairline(205), 5.0f * u);

                char statusLeft[144];
                std::snprintf(statusLeft, sizeof statusLeft,
                              "第 %d 行, 第 %d 列  ·  共 %d 行  ·  UTF-8  ·  Python SDK: fsim.live_scenario",
                              editorCursorLine_, editorCursorCol_, totalLines);
                const ImVec2 slSz = calcTierText(FontTier::Micro, u, statusLeft);
                drawTierText(rdl, FontTier::Micro, u,
                             ImVec2(sbLo.x + 10.0f * u, sbLo.y + (statusBarH - slSz.y) * 0.5f),
                             palette::textMuted(240), statusLeft);

                // Right side of status bar: Collapsible Console Toggle + Syntax Validation Indicator
                const float conBtnW = std::round(82.0f * u);
                const float conBtnH = std::round(statusBarH - 4.0f * u);
                ImGui::SetCursorScreenPos(ImVec2(sbHi.x - conBtnW - 4.0f * u, sbLo.y + 2.0f * u));
                if (drawStyledButton(consoleExpanded_ ? "控制台 ▼##wb_con_tog" : "控制台 ▲##wb_con_tog",
                                     ImVec2(conBtnW, conBtnH), palNeutral, u)) {
                    consoleExpanded_ = !consoleExpanded_;
                }

                const char* synTag = effectiveErr ? "语法 / 运行异常" : "Python 语法校验通过";
                const ImVec2 stSz = calcTierText(FontTier::Micro, u, synTag);
                const float synX = sbHi.x - conBtnW - 16.0f * u - stSz.x;
                if (synX > sbLo.x + slSz.x + 28.0f * u) {
                    const float synCy = sbLo.y + statusBarH * 0.5f;
                    if (effectiveErr) {
                        drawCrossIcon(rdl, synX - 9.0f * u, synCy, 5.0f * u, palette::dangerRed(255), u);
                    } else {
                        drawCheckIcon(rdl, synX - 9.0f * u, synCy, 5.2f * u, palette::accentEmerald(255), u);
                    }
                    drawTierText(rdl, FontTier::Micro, u,
                                 ImVec2(synX, sbLo.y + (statusBarH - stSz.y) * 0.5f),
                                 effectiveErr ? palette::dangerRed(250) : palette::accentEmerald(245), synTag);
                }

                // --- 6. Collapsible Console / Syntax Validation Strip (110px when expanded) ---
                if (consoleExpanded_) {
                    const ImVec2 cLo(sbLo.x, sbHi.y + 4.0f * u);
                    const ImVec2 cHi(sbHi.x, cLo.y + consoleH);
                    rdl->AddRectFilled(cLo, cHi, palette::editorConsoleBg(255), 6.0f * u);
                    rdl->AddRect(cLo, cHi,
                                 effectiveErr ? palette::dangerRed(175) : palette::hairline(220), 6.0f * u);

                    ImGui::SetCursorScreenPos(ImVec2(cLo.x + 10.0f * u, cLo.y + 7.0f * u));
                    if (ImGui::BeginChild("##wb_console_scroll",
                                          ImVec2(rw - 20.0f * u, consoleH - 14.0f * u), false)) {
                        const bool pushConFont = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.code);
                        if (pushConFont) ImGui::PushFont(gProductFonts.code);

                        if (!consoleOutput_.empty()) {
                            const ImVec4 col = consoleIsError_
                                ? ImGui::ColorConvertU32ToFloat4(palette::dangerRed(255))
                                : ImGui::ColorConvertU32ToFloat4(palette::textSecondary(245));
                            ImGui::PushStyleColor(ImGuiCol_Text, col);
                            ImGui::TextWrapped("%s", consoleOutput_.c_str());
                            ImGui::PopStyleColor();
                        } else {
                            const ImVec4 col = syntaxOk
                                ? ImGui::ColorConvertU32ToFloat4(palette::accentEmerald(245))
                                : ImGui::ColorConvertU32ToFloat4(palette::dangerRed(255));
                            ImGui::PushStyleColor(ImGuiCol_Text, col);
                            ImGui::TextWrapped("%s%s", syntaxOk ? "[OK] " : "[ERR] ", syntaxMsg.c_str());
                            ImGui::PopStyleColor();
                        }

                        if (pushConFont) ImGui::PopFont();
                    }
                    ImGui::EndChild();
                }
            }
        }
        ImGui::EndChild();
    }

    wasTextInputPrevFrame_ = ImGui::GetIO().WantTextInput;

    ImGui::End();
    ImGui::PopStyleColor(3);
    ImGui::PopStyleVar(5);
    if (pushedBodyFont) ImGui::PopFont();
}

} // namespace fsim::ui
