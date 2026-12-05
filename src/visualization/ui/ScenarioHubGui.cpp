#include "visualization/ui/ScenarioHubGui.h"

#include "foundation/core/Json.h"
#include "visualization/ui/Colour.h"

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
        return std::max(0.85f, gProductFonts.body->LegacySize / 15.0f);
    }
    return std::max(0.85f, uiScale());
}

void resolveTierFont(FontTier tier, float u, ImFont*& outFont, float& outPx) noexcept {
    ImFont* cand = nullptr;
    float fallbackPx = 15.0f * u;
    switch (tier) {
    case FontTier::Title:
        cand = gProductFonts.title;
        fallbackPx = 26.0f * u;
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
        fallbackPx = 15.0f * u;
        break;
    case FontTier::Micro:
        cand = gProductFonts.micro;
        fallbackPx = 13.2f * u;
        break;
    case FontTier::Code:
        cand = gProductFonts.code ? gProductFonts.code : gProductFonts.body;
        fallbackPx = 14.5f * u;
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
    dl->PathStroke(palette::accentEmerald(210), 0, lw * 0.9f);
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
    dl->AddPolyline(boxPts, 4, col, 0, lw);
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
    dl->AddPolyline(stem, 3, col, 0, lw);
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
    dl->AddPolyline(pts, 3, col, 0, lw);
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
    const float lw = std::max(1.3f, 1.45f * u);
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
    dl->AddPolyline(leftChev, 3, col, 0, lw);
    dl->AddPolyline(rightChev, 3, col, 0, lw);
    dl->AddLine(ImVec2(cx + r * 0.16f, cy - r * 0.68f), ImVec2(cx - r * 0.16f, cy + r * 0.68f), col, lw);
}

void drawOutlineListIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.3f, 1.45f * u);
    for (int i = -1; i <= 1; ++i) {
        const float y = cy + static_cast<float>(i) * r * 0.55f;
        dl->AddCircleFilled(ImVec2(cx - r * 0.68f, y), std::max(1.2f, 1.35f * u), col, 8);
        dl->AddLine(ImVec2(cx - r * 0.34f, y), ImVec2(cx + r * 0.82f, y), col, lw);
    }
}

void drawLayersStackIcon(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float u) {
    const float lw = std::max(1.1f, 1.2f * u);
    const ImVec2 top[4] = {
        ImVec2(cx, cy - r * 0.88f),
        ImVec2(cx + r * 0.92f, cy - r * 0.34f),
        ImVec2(cx, cy + r * 0.20f),
        ImVec2(cx - r * 0.92f, cy - r * 0.34f),
    };
    dl->AddPolyline(top, 4, col, ImDrawFlags_Closed, lw);
    const ImVec2 mid[3] = {
        ImVec2(cx - r * 0.82f, cy + r * 0.16f),
        ImVec2(cx, cy + r * 0.60f),
        ImVec2(cx + r * 0.82f, cy + r * 0.16f),
    };
    dl->AddPolyline(mid, 3, col, 0, lw);
    const ImVec2 bot[3] = {
        ImVec2(cx - r * 0.82f, cy + r * 0.54f),
        ImVec2(cx, cy + r * 0.96f),
        ImVec2(cx + r * 0.82f, cy + r * 0.54f),
    };
    dl->AddPolyline(bot, 3, col, 0, lw);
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
            dl->AddPolyline(back, 4, col, 0, lw);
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

void drawMiniJetChevron(ImDrawList* dl, ImVec2 center, float size, float angleRad, ImU32 col) {
    const float cs = std::cos(angleRad);
    const float sn = std::sin(angleRad);
    auto rot = [&](float x, float y) -> ImVec2 {
        return ImVec2(center.x + x * cs - y * sn, center.y + x * sn + y * cs);
    };
    const ImVec2 nose = rot(size * 1.15f, 0.0f);
    const ImVec2 lw = rot(-size * 0.85f, -size * 0.72f);
    const ImVec2 tail = rot(-size * 0.42f, 0.0f);
    const ImVec2 rw = rot(-size * 0.85f, size * 0.72f);
    dl->AddTriangleFilled(nose, lw, tail, col);
    dl->AddTriangleFilled(nose, tail, rw, col);
}

void drawScenarioThumbnail(ImDrawList* dl, ImVec2 tLo, ImVec2 tHi,
                           const LiveScenarioItem& item, float s, bool isSel) {
    const float w = tHi.x - tLo.x;
    const float h = tHi.y - tLo.y;
    const float cx = (tLo.x + tHi.x) * 0.5f;
    const float cy = (tLo.y + tHi.y) * 0.5f;
    const float rad = 6.0f * s;

    std::string key = item.id + " " + item.title + " " + item.description;
    for (const auto& tg : item.tags) {
        key.push_back(' ');
        key += tg;
    }
    const std::string lo = toLowerAscii(key);
    auto hasAny = [&](std::initializer_list<const char*> terms) {
        for (const char* t : terms) {
            if (lo.find(t) != std::string::npos) return true;
        }
        return false;
    };

    const bool isCarrier = hasAny({"carrier", "cv16", "cv17", "cv18", "cvn", "fujian", "nimitz", "ford",
                                   "liaoning", "shandong", "plan_carrier", "usn_dual", "航母", "舰载"});
    const bool isRefuel  = !isCarrier && hasAny({"refuel", "tanker", "kc135", "kc46", "加油"});
    const bool isRunway  = !isCarrier && !isRefuel && hasAny({"runway", "ksfo", "impact", "landing", "crosswind", "跑道", "着陆", "碰撞", "擦烟"});
    const bool isCombat  = !isCarrier && !isRefuel && !isRunway &&
                           hasAny({"bvr", "wvr", "awacs", "dogfight", "fox3", "rcs", "ew", "combat", "空战", "格斗", "预警", "编队"});

    dl->PushClipRect(tLo, tHi, true);
    if (isCarrier) {
        // Deep ocean gradient + tactical sea grid + angled flight deck silhouette + twin jet markers
        dl->AddRectFilledMultiColor(tLo, tHi,
                                    colour(7, 20, 34, 255), colour(9, 27, 45, 255),
                                    colour(11, 35, 58, 255), colour(8, 24, 41, 255));
        const ImU32 gridCol = colour(18, 49, 77, 255);
        for (int i = 1; i < 4; ++i) {
            const float gx = tLo.x + w * (static_cast<float>(i) / 4.0f);
            dl->AddLine(ImVec2(gx, tLo.y), ImVec2(gx, tHi.y), gridCol, 1.0f);
        }
        for (int j = 1; j < 3; ++j) {
            const float gy = tLo.y + h * (static_cast<float>(j) / 3.0f);
            dl->AddLine(ImVec2(tLo.x, gy), ImVec2(tHi.x, gy), gridCol, 1.0f);
        }
        // Angled carrier hull polygon tilted slightly up-right
        const float ang = -0.30f;
        const float cs = std::cos(ang), sn = std::sin(ang);
        auto dp = [&](float dx, float dy) -> ImVec2 {
            return ImVec2(cx + dx * w * cs - dy * h * sn, cy + dx * w * sn + dy * h * cs);
        };
        const ImVec2 hull[6] = {
            dp(-0.36f, -0.10f), dp(0.32f, -0.11f), dp(0.38f, 0.0f),
            dp(0.32f, 0.13f), dp(-0.08f, 0.19f), dp(-0.36f, 0.12f)
        };
        dl->AddConvexPolyFilled(hull, 6, colour(43, 57, 77, 255));
        dl->AddPolyline(hull, 6, colour(100, 116, 139, 255), ImDrawFlags_Closed, std::max(1.0f, 1.1f * s));
        // Island superstructure on starboard side
        const ImVec2 isl[4] = {dp(0.02f, -0.10f), dp(0.14f, -0.10f), dp(0.14f, -0.02f), dp(0.02f, -0.02f)};
        dl->AddConvexPolyFilled(isl, 4, colour(71, 85, 105, 255));
        // Dashed amber angled deck centerline
        dl->AddLine(dp(-0.30f, 0.07f), dp(-0.10f, 0.02f), colour(251, 191, 36, 255), std::max(1.0f, 1.1f * s));
        dl->AddLine(dp(-0.04f, 0.00f), dp(0.14f, -0.04f), colour(251, 191, 36, 255), std::max(1.0f, 1.1f * s));
        // Twin launching / recovering jet markers
        const ImVec2 j1(cx + w * 0.28f, cy - h * 0.24f);
        const ImVec2 j2(cx - w * 0.26f, cy + h * 0.26f);
        dl->AddLine(ImVec2(cx + w * 0.15f, cy - h * 0.14f), j1, colour(34, 92, 132, 255), 1.0f);
        drawMiniJetChevron(dl, j1, 4.2f * s, -0.35f, colour(56, 189, 248, 255));
        drawMiniJetChevron(dl, j2, 3.8f * s, -0.30f, colour(125, 211, 252, 255));
    } else if (isRefuel) {
        // High-altitude horizon gradient + tanker silhouette + boom + receiver formation trail
        dl->AddRectFilledMultiColor(tLo, tHi,
                                    colour(9, 20, 38, 255), colour(12, 28, 52, 255),
                                    colour(21, 48, 78, 255), colour(14, 34, 58, 255));
        const float horY = tLo.y + h * 0.72f;
        dl->AddLine(ImVec2(tLo.x, horY), ImVec2(tHi.x, horY), colour(38, 76, 114, 255), 1.0f);
        // Contrail curves
        dl->AddLine(ImVec2(tLo.x + w * 0.05f, cy + h * 0.14f), ImVec2(cx - w * 0.10f, cy + h * 0.08f),
                    colour(42, 86, 124, 255), std::max(1.0f, 1.1f * s));
        dl->AddLine(ImVec2(tLo.x + w * 0.05f, cy - h * 0.12f), ImVec2(cx + w * 0.12f, cy - h * 0.14f),
                    colour(52, 102, 144, 255), std::max(1.0f, 1.1f * s));
        // Swept tanker silhouette (upper right)
        const ImVec2 tk(cx + w * 0.16f, cy - h * 0.14f);
        drawMiniJetChevron(dl, tk, 6.2f * s, -0.05f, colour(203, 213, 225, 255));
        // Refueling boom & receiver fighter
        const ImVec2 rx(cx - w * 0.12f, cy + h * 0.08f);
        dl->AddLine(ImVec2(tk.x - 4.0f * s, tk.y + 1.5f * s), ImVec2(rx.x + 3.0f * s, rx.y - 1.0f * s),
                    colour(56, 189, 248, 255), std::max(1.1f, 1.2f * s));
        drawMiniJetChevron(dl, rx, 4.3f * s, -0.08f, colour(56, 189, 248, 255));
    } else if (isRunway) {
        // Perspective runway strip + centerline dashes + threshold bars + approach path
        dl->AddRectFilledMultiColor(tLo, tHi,
                                    colour(10, 17, 29, 255), colour(10, 17, 29, 255),
                                    colour(17, 28, 44, 255), colour(17, 28, 44, 255));
        const ImVec2 rwy[4] = {
            ImVec2(cx - w * 0.07f, tLo.y + h * 0.16f),
            ImVec2(cx + w * 0.07f, tLo.y + h * 0.16f),
            ImVec2(cx + w * 0.30f, tHi.y - h * 0.06f),
            ImVec2(cx - w * 0.30f, tHi.y - h * 0.06f),
        };
        dl->AddConvexPolyFilled(rwy, 4, colour(29, 39, 56, 255));
        dl->AddPolyline(rwy, 4, colour(71, 85, 105, 255), ImDrawFlags_Closed, 1.0f);
        // Centerline dashes
        for (int di = 0; di < 4; ++di) {
            const float f0 = 0.24f + static_cast<float>(di) * 0.16f;
            const float f1 = f0 + 0.08f;
            dl->AddLine(ImVec2(cx, tLo.y + h * f0), ImVec2(cx, tLo.y + h * f1),
                        colour(203, 213, 225, 255), std::max(1.0f, 1.1f * s));
        }
        // Threshold piano keys
        for (int ki = -2; ki <= 2; ++ki) {
            if (ki == 0) continue;
            const float kx = cx + static_cast<float>(ki) * w * 0.085f;
            dl->AddLine(ImVec2(kx, tHi.y - h * 0.17f), ImVec2(kx, tHi.y - h * 0.09f),
                        colour(148, 163, 184, 255), std::max(1.2f, 1.4f * s));
        }
        // Approach glide arc + jet
        dl->AddLine(ImVec2(tLo.x + w * 0.12f, tLo.y + h * 0.24f), ImVec2(cx, tLo.y + h * 0.56f),
                    colour(52, 211, 153, 255), std::max(1.0f, 1.1f * s));
        drawMiniJetChevron(dl, ImVec2(tLo.x + w * 0.24f, tLo.y + h * 0.36f), 4.2f * s, 0.72f, colour(56, 189, 248, 255));
    } else if (isCombat) {
        // Concentric radar rings + blue/red directional chevron tracks
        dl->AddRectFilled(tLo, tHi, colour(8, 18, 30, 255));
        const float rOut = std::min(w, h) * 0.42f;
        const ImU32 ringCol = colour(23, 50, 77, 255);
        dl->AddCircle(ImVec2(cx, cy), rOut, ringCol, 28, 1.0f);
        dl->AddCircle(ImVec2(cx, cy), rOut * 0.55f, ringCol, 24, 1.0f);
        dl->AddLine(ImVec2(cx - rOut, cy), ImVec2(cx + rOut, cy), colour(16, 36, 56, 255), 1.0f);
        dl->AddLine(ImVec2(cx, cy - rOut), ImVec2(cx, cy + rOut), colour(16, 36, 56, 255), 1.0f);
        // Engagement vector
        const ImVec2 b1(cx - w * 0.24f, cy + h * 0.10f);
        const ImVec2 b2(cx - w * 0.14f, cy - h * 0.14f);
        const ImVec2 r1(cx + w * 0.22f, cy - h * 0.12f);
        const ImVec2 r2(cx + w * 0.18f, cy + h * 0.16f);
        dl->AddLine(b1, r1, colour(44, 91, 130, 255), 1.0f);
        drawMiniJetChevron(dl, b1, 4.2f * s, -0.25f, colour(56, 189, 248, 255));
        drawMiniJetChevron(dl, b2, 3.6f * s, -0.10f, colour(125, 211, 252, 255));
        drawMiniJetChevron(dl, r1, 4.2f * s, 2.85f, colour(251, 113, 133, 255));
        drawMiniJetChevron(dl, r2, 3.6f * s, 2.98f, colour(251, 113, 133, 255));
    } else {
        // WGS-84 globe with latitude/longitude wireframe arcs & atmospheric rim
        dl->AddRectFilled(tLo, tHi, colour(7, 11, 20, 255));
        const float r = std::min(w, h) * 0.37f;
        dl->AddCircleFilled(ImVec2(cx, cy), r + 2.2f * s, colour(18, 52, 84, 255), 28);
        dl->AddCircleFilled(ImVec2(cx, cy), r, colour(13, 35, 58, 255), 28);
        // Latitude parallels
        const ImU32 wireCol = colour(30, 74, 114, 255);
        dl->AddLine(ImVec2(cx - r, cy), ImVec2(cx + r, cy), wireCol, 1.0f);
        const float latY = r * 0.48f;
        const float latW = std::sqrt(std::max(0.0f, r * r - latY * latY));
        dl->AddLine(ImVec2(cx - latW, cy - latY), ImVec2(cx + latW, cy - latY), wireCol, 1.0f);
        dl->AddLine(ImVec2(cx - latW, cy + latY), ImVec2(cx + latW, cy + latY), wireCol, 1.0f);
        // Meridian wireframe arcs
        for (float mx : {-0.48f, 0.0f, 0.48f}) {
            ImVec2 pts[13];
            for (int k = 0; k <= 12; ++k) {
                const float th = -1.5707963f + 3.1415926f * (static_cast<float>(k) / 12.0f);
                pts[k] = ImVec2(cx + std::cos(th) * r * mx, cy + std::sin(th) * r);
            }
            dl->AddPolyline(pts, 13, wireCol, 0, 1.0f);
        }
        // Crisp atmospheric rim & emerald orbital path
        dl->AddCircle(ImVec2(cx, cy), r, colour(56, 138, 198, 255), 28, std::max(1.1f, 1.2f * s));
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy), r * 1.18f, -2.35f, -0.55f, 16);
        dl->PathStroke(colour(52, 211, 153, 255), 0, std::max(1.0f, 1.1f * s));
    }
    dl->PopClipRect();
    dl->AddRect(tLo, tHi, isSel ? colour(44, 91, 130, 255) : colour(36, 52, 77, 255), rad, 1.0f, ImDrawFlags_None);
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

void tokenizeCodeLine(const std::string& buf, std::size_t lineStart, std::size_t lineEnd,
                      CodeSyntaxLang lang, char& inTripleQuote,
                      std::vector<CodeTokenSpan>& outSpans) {
    outSpans.clear();
    if (lineStart >= lineEnd) return;

    const ImU32 colKeyword = colour(192, 132, 252, 255); // #c084fc soft violet
    const ImU32 colFunc    = colour(125, 211, 252, 255); // #7dd3fc sky blue
    const ImU32 colString  = colour(134, 239, 172, 255); // #86efac mint green
    const ImU32 colJsonKey = colour(147, 197, 253, 255); // #93c5fd light blue
    const ImU32 colNumber  = colour(253, 186, 116, 255); // #fdba74 warm amber
    const ImU32 colComment = colour(100, 116, 139, 255); // #64748b muted slate
    const ImU32 colDefault = colour(226, 232, 240, 255); // #e2e8f0 crisp slate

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
                emit(idStart, i, isCallOrDef ? colFunc : colDefault);
                prevWasDefOrClass = false;
            }
            continue;
        }

        if (ch != ' ' && ch != '\t') {
            prevWasDefOrClass = false;
        }
        emit(i, i + 1u, colDefault);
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

unsigned countOverlayBits(std::uint32_t mask) noexcept {
    unsigned n = 0u;
    mask &= kOverlayAll;
    while (mask != 0u) {
        n += (mask & 1u);
        mask >>= 1u;
    }
    return n;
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
};

int codeEditorInputCallback(ImGuiInputTextCallbackData* data) {
    auto* ctx = static_cast<CodeEditorCallbackCtx*>(data->UserData);
    if (!ctx || !ctx->str) return 0;

    if (data->EventFlag == ImGuiInputTextFlags_CallbackResize) {
        ctx->str->resize(static_cast<std::size_t>(data->BufTextLen));
        data->Buf = ctx->str->data();
    } else if (data->EventFlag == ImGuiInputTextFlags_CallbackAlways) {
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
           "晴朗午后破晓黄金黄昏夜间晴空少云多云阴雨场景默认跟随太阳高度角当地时钟恢复";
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

    out.title     = addTier(boldPath,    26.0f, 1);
    out.header    = addTier(boldPath,    20.0f, 1);
    out.cardTitle = addTier(boldPath,    16.5f, 1);
    out.body      = addTier(regularPath, 15.0f, 2);
    out.micro     = addTier(regularPath, 13.2f, 2);

    // Monospace code font (Consolas for razor-sharp Python ASCII + merged non-ASCII CJK glyphs for Chinese comments)
    const std::filesystem::path consolaPath("C:/Windows/Fonts/consola.ttf");
    if (std::filesystem::is_regular_file(consolaPath, ec)) {
        ImFontConfig monoCfg;
        monoCfg.OversampleH = 2;
        monoCfg.OversampleV = 1;
        monoCfg.PixelSnapH = true;
        out.code = io.Fonts->AddFontFromFileTTF(consolaPath.string().c_str(), std::round(14.5f * dpi),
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
                io.Fonts->AddFontFromFileTTF(regularPath.string().c_str(), std::round(14.5f * dpi),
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
    consoleOutput_ = text;
    consoleIsError_ = isError;
    if (isError && !text.empty()) {
        consoleExpanded_ = true;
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

    const float topBarH = std::round(46.0f * s);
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
    const float actW = std::round(44.0f * s);
    const int leftActTab = std::clamp(controls_->leftActivityTab.load(std::memory_order_relaxed), 0, 2);
    const bool rightOpen = controls_->rightDockOpen.load(std::memory_order_relaxed);
    const bool bottomOpen = controls_->bottomTrayOpen.load(std::memory_order_relaxed);
    const float slotTabH = std::round(34.0f * s);
    const float bottomTabH = std::round(32.0f * s);

    float rightW = rightOpen ? std::round(std::clamp(disp.x * 0.16f, std::min(320.0f * s, disp.x * 0.30f), 420.0f * s)) : 0.0f;
    float splitterW = (leftActTab == 1) ? std::max(5.0f, std::round(5.0f * s)) : 0.0f;
    float leftDockW = 0.0f;
    if (leftActTab == 1) {
        const float frac = std::clamp(controls_->leftDockWidthFrac.load(std::memory_order_relaxed), 0.22f, 0.56f);
        const float maxLeftW = std::max(180.0f * s, disp.x - actW - rightW - splitterW - std::min(220.0f * s, disp.x * 0.28f));
        const float minLeftW = std::min(240.0f * s, maxLeftW);
        leftDockW = std::round(std::clamp(disp.x * frac, minLeftW, maxLeftW));
    } else if (leftActTab == 2) {
        leftDockW = std::round(std::min(276.0f * s, std::max(190.0f * s, disp.x * 0.22f)));
    }

    float vpLeft = actW + leftDockW + splitterW;
    float vpRight = disp.x - rightW;
    if (vpRight < vpLeft + 64.0f) {
        const float deficit = (vpLeft + 64.0f) - vpRight;
        const float trimLeft = std::min(leftDockW, deficit);
        leftDockW -= trimLeft;
        vpLeft = actW + leftDockW + splitterW;
        if (vpRight < vpLeft + 64.0f && rightW > 0.0f) {
            rightW = std::max(0.0f, rightW - ((vpLeft + 64.0f) - vpRight));
            vpRight = disp.x - rightW;
        }
    }
    const float bottomH = bottomOpen ? std::round(std::min(188.0f * s, bodyH * 0.36f)) : 0.0f;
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

    // Plan-2 opaque pre-composited obsidian sRGB tokens (alpha = 255 eliminates Vulkan sRGB blend wash-out).
    const ImU32 colTopBarBg    = palette::p2TopBar();             // #090c12
    const ImU32 colActBarBg    = palette::p2TopBar();             // #090c12
    const ImU32 colBaseBg      = palette::p2Base();               // #0b0f17
    const ImU32 colEditorBg    = palette::p2Base();               // #0b0f17
    const ImU32 colGutterBg    = colour(9, 13, 20, 255);          // #090d14
    const ImU32 colActiveLnBg  = colour(18, 26, 41, 255);         // #121a29
    const ImU32 colDockBg      = palette::p2Dock();               // #0e131d
    const ImU32 colSubHdrBg    = palette::p2SubHeader();          // #0b1018
    const ImU32 colCardBg      = palette::p2Card();               // #111722
    const ImU32 colCardHover   = palette::p2CardHover();          // #151d2c
    const ImU32 colCardSel     = palette::p2CardSelected();       // #132033
    const ImU32 colCardSelBdr  = palette::p2CardSelectedBorder(); // #2b5a8a
    const ImU32 colDivider     = palette::p2Divider();            // #1c2638
    const ImU32 colDividerStr  = palette::p2DividerStrong();      // #283750
    const ImU32 colChipBg      = palette::p2ChipBg();             // #161e2d
    const ImU32 colChipHover   = palette::p2ChipHover();          // #1d283b
    const ImU32 colChipBdr     = palette::p2ChipBorder();         // #233046
    const ImU32 colPillActBg   = palette::p2PillActiveBg();       // #15283d
    const ImU32 colPillActHov  = palette::p2PillActiveHover();    // #1c3551
    const ImU32 colPillActBdr  = palette::p2PillActiveBorder();   // #2c5b82
    const ImU32 colPillActTxt  = palette::p2PillActiveText();     // #7dd3fc
    const ImU32 colCtaBg       = palette::p2PrimaryCta();         // #0284c7
    const ImU32 colCtaHover    = palette::p2PrimaryCtaHover();    // #0ea5e9
    const ImU32 colCtaText     = colour(248, 250, 252, 255);      // #f8fafc
    const ImU32 colNeuBtnBg    = palette::p2NeutralBtn();         // #182334
    const ImU32 colNeuBtnHov   = palette::p2NeutralBtnHover();    // #23344d
    const ImU32 colNeuBtnBdr   = palette::p2NeutralBtnBorder();   // #2d4260
    const ImU32 colAccentSky   = colour(56, 189, 248, 255);       // #38bdf8
    const ImU32 colEmerald     = colour(52, 211, 153, 255);       // #34d399
    const ImU32 colAmber       = colour(251, 191, 36, 255);       // #fbbf24
    const ImU32 colRose        = colour(251, 113, 133, 255);      // #fb7185
    const ImU32 colAmberPillBg = colour(43, 33, 14, 255);         // #2b210e
    const ImU32 colAmberPillHv = colour(59, 45, 18, 255);         // #3b2d12
    const ImU32 colAmberPillBd = colour(110, 82, 27, 255);        // #6e521b
    const ImU32 colAmberText   = colour(253, 230, 138, 255);      // #fde68a
    const ImU32 colMcpPillBg   = colour(15, 41, 34, 255);         // #0f2922
    const ImU32 colMcpPillBd   = colour(29, 87, 69, 255);         // #1d5745
    const ImU32 colTextPri     = colour(241, 245, 249, 255);      // #f1f5f9
    const ImU32 colTextChip    = colour(203, 213, 225, 255);      // #cbd5e1
    const ImU32 colTextSec     = colour(148, 163, 184, 255);      // #94a3b8
    const ImU32 colTextMut     = colour(100, 116, 139, 255);      // #64748b

    const ImVec4 bgTopBarV4 = palette::p2TopBarV4();
    const ImVec4 bgBaseV4   = palette::p2BaseV4();
    const ImVec4 bgDockV4   = palette::p2DockV4();
    const ImVec4 bgActBarV4 = palette::p2TopBarV4();
    const ImVec4 bgSubHdrV4 = palette::p2SubHeaderV4();

    const bool pushedBodyFont = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.body);
    if (pushedBodyFont) ImGui::PushFont(gProductFonts.body);

    const ImGuiWindowFlags dockWinFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                          ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                          ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                                          ImGuiWindowFlags_NoSavedSettings;

    auto openProjectAction = [&](const std::string& scenarioId, bool showCodeDock, bool runLiveNow,
                                 const std::string& openSpecificFile = {}) {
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
            act.recordDerivedReplay = liveRecordingDerived_;
            act.seed = -1;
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

    auto drawRosterTableBody = [&](const char* tableId, bool compactCols) {
        if (vehicleRoster_.empty()) {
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
        const int colCount = compactCols ? 5 : 6;
        const ImGuiTableFlags tFlags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH |
                                       ImGuiTableFlags_ScrollY |
                                       (compactCols ? ImGuiTableFlags_SizingStretchProp : ImGuiTableFlags_SizingFixedFit);
        ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(10.0f * s, 5.5f * s));
        ImGui::PushStyleColor(ImGuiCol_TableHeaderBg, bgSubHdrV4);
        ImGui::PushStyleColor(ImGuiCol_TableRowBg, bgDockV4);
        ImGui::PushStyleColor(ImGuiCol_TableRowBgAlt, tint(17.0f / 255.0f, 24.0f / 255.0f, 39.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_TableBorderLight, tint(28.0f / 255.0f, 38.0f / 255.0f, 56.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Header, tint(19.0f / 255.0f, 32.0f / 255.0f, 51.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_HeaderHovered, tint(22.0f / 255.0f, 32.0f / 255.0f, 51.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_HeaderActive, tint(21.0f / 255.0f, 40.0f / 255.0f, 61.0f / 255.0f, 1.0f));

        if (ImGui::BeginTable(tableId, colCount, tFlags)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            if (compactCols) {
                ImGui::TableSetupColumn("名称", ImGuiTableColumnFlags_WidthStretch, 2.1f);
                ImGui::TableSetupColumn("机型", ImGuiTableColumnFlags_WidthStretch, 1.3f);
                ImGui::TableSetupColumn("海高", ImGuiTableColumnFlags_WidthStretch, 1.0f);
                ImGui::TableSetupColumn("空速", ImGuiTableColumnFlags_WidthStretch, 0.9f);
                ImGui::TableSetupColumn("状态", ImGuiTableColumnFlags_WidthStretch, 1.15f);
            } else {
                const float availW = std::max(420.0f * s, ImGui::GetContentRegionAvail().x);
                const float nameW = std::round(std::clamp(availW * 0.24f, 168.0f * s, 260.0f * s));
                const float typeW = std::round(std::clamp(availW * 0.14f, 108.0f * s, 152.0f * s));
                const float altW  = std::round(std::clamp(availW * 0.12f, 96.0f * s, 132.0f * s));
                const float spdW  = std::round(std::clamp(availW * 0.11f, 88.0f * s, 120.0f * s));
                const float hdgW  = std::round(std::clamp(availW * 0.10f, 78.0f * s, 108.0f * s));
                ImGui::TableSetupColumn("名称", ImGuiTableColumnFlags_WidthFixed, nameW);
                ImGui::TableSetupColumn("机型", ImGuiTableColumnFlags_WidthFixed, typeW);
                ImGui::TableSetupColumn("海高", ImGuiTableColumnFlags_WidthFixed, altW);
                ImGui::TableSetupColumn("空速", ImGuiTableColumnFlags_WidthFixed, spdW);
                ImGui::TableSetupColumn("航向", ImGuiTableColumnFlags_WidthFixed, hdgW);
                ImGui::TableSetupColumn("状态", ImGuiTableColumnFlags_WidthStretch, 1.0f);
            }

            const bool hasMicro = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.micro);
            if (hasMicro) ImGui::PushFont(gProductFonts.micro);
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::ColorConvertU32ToFloat4(colTextSec));
            ImGui::TableHeadersRow();
            ImGui::PopStyleColor();
            if (hasMicro) ImGui::PopFont();

            // Compact left outline uses Micro for tight width; full bottom tray uses Body for crisp 4K legibility.
            const bool pushRowMicro = compactCols && hasMicro;
            if (pushRowMicro) ImGui::PushFont(gProductFonts.micro);

            const int curSelSlot = controls_->selectedVehicle.load(std::memory_order_relaxed);
            for (std::size_t i = 0; i < vehicleRoster_.size(); ++i) {
                const auto& row = vehicleRoster_[i];
                if (!row.alive) continue;
                const bool isSel = (row.slot == curSelSlot);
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
                    controls_->selectedVehicle.store(row.slot, std::memory_order_relaxed);
                    controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                }

                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextSec), "%s", row.aircraftType.c_str());

                ImGui::TableSetColumnIndex(2);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "%.0f m", row.altitudeMslM);

                ImGui::TableSetColumnIndex(3);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextPri), "%.0f m/s", row.airspeedMs);

                int colIdx = 4;
                if (!compactCols) {
                    ImGui::TableSetColumnIndex(colIdx++);
                    const double hdgNorm = std::fmod(row.headingDeg + 360.0, 360.0);
                    ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextChip), "%03.0f°", hdgNorm);
                }
                ImGui::TableSetColumnIndex(colIdx);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextSec), "%s",
                                   row.statusText.empty() ? "正常" : row.statusText.c_str());
                ImGui::PopID();
            }
            if (pushRowMicro) ImGui::PopFont();
            ImGui::EndTable();
        }
        ImGui::PopStyleColor(7);
        ImGui::PopStyleVar(1);
    };

    const bool isReplayNow = liveIsReplay_ ||
                             (controls_->replayEnd.load(std::memory_order_relaxed) >
                              controls_->replayStart.load(std::memory_order_relaxed));

    // =========================================================================
    // 1. SINGLE-ROW 46px*s TOP TAB-BAR ("##plan2_topbar")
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

            // Right-side layout measured right-to-left cleanly so tabs never collide with controls.
            const float winBtnW = std::round(36.0f * s);
            const float winGroupW = winBtnW * 3.0f;
            float rx = disp.x - winGroupW;

            // Flush top-right OS window buttons: Minimize | Fullscreen/Windowed | Close
            const bool isFs = controls_->windowIsFullscreen.load(std::memory_order_relaxed);
            const ImU32 winHoverBg = srgbMix(9, 12, 18, 255, 255, 255, 0.08f);
            const ImU32 winActBg   = srgbMix(9, 12, 18, 255, 255, 255, 0.14f);
            for (int wi = 0; wi < 3; ++wi) {
                const float bx = rx + static_cast<float>(wi) * winBtnW;
                ImGui::SetCursorScreenPos(ImVec2(bx, 0.0f));
                char wid[24];
                std::snprintf(wid, sizeof wid, "##p2_wcap_%d", wi);
                const bool clicked = ImGui::InvisibleButton(wid, ImVec2(winBtnW, topBarH - 1.0f));
                const bool hov = ImGui::IsItemHovered();
                const bool act = ImGui::IsItemActive();
                if (wi == 2) {
                    if (act) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), colour(185, 28, 38, 255));
                    else if (hov) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), colour(220, 38, 48, 255));
                } else {
                    if (act) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), winActBg);
                    else if (hov) dl->AddRectFilled(ImVec2(bx, 0.0f), ImVec2(bx + winBtnW, topBarH - 1.0f), winHoverBg);
                }
                const ImU32 ic = (wi == 2 && hov) ? colTextPri : (hov ? colTextPri : colTextSec);
                drawWinCaptionIcon(dl, bx + winBtnW * 0.5f, topBarH * 0.5f, 5.4f * s, wi, isFs, ic, s);
                if (clicked) {
                    if (wi == 0) controls_->windowMinimizeRequested.store(true, std::memory_order_relaxed);
                    else if (wi == 1) controls_->windowToggleModeRequested.store(true, std::memory_order_relaxed);
                    else controls_->quit.store(true, std::memory_order_relaxed);
                }
                if (hov) {
                    ImGui::SetTooltip("%s", wi == 0 ? "最小化" : wi == 1 ? (isFs ? "窗口化" : "全屏") : "关闭");
                }
            }

            const float ctlH = std::round(28.0f * s);
            const float ctlY = std::round((topBarH - ctlH) * 0.5f);
            const float ctlGap = std::round(6.0f * s);
            const float microH = calcTierText(FontTier::Micro, s, "A").y;

            if (isListView) {
                // Right on Scenario List tab: ● MCP :19540
                const int port = controls_->mcpPort.load(std::memory_order_relaxed);
                char mcpBuf[36];
                if (mcpOnline_) std::snprintf(mcpBuf, sizeof mcpBuf, "MCP :%d", port > 0 ? port : 19540);
                else std::snprintf(mcpBuf, sizeof mcpBuf, "MCP 离线");
                const ImVec2 mSz = calcTierText(FontTier::Micro, s, mcpBuf);
                const float mcpW = std::round(mSz.x + 26.0f * s);
                rx -= (mcpW + 10.0f * s);
                ImGui::SetCursorScreenPos(ImVec2(rx, ctlY));
                if (ImGui::InvisibleButton("##p2_mcp_pill", ImVec2(mcpW, ctlH))) {
                    ImGui::SetClipboardText(mcpEndpointUrl_.c_str());
                    mcpCopiedFeedbackUntilS_ = ImGui::GetTime() + 2.0;
                }
                const bool hov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(rx, ctlY), ImVec2(rx + mcpW, ctlY + ctlH),
                                  hov ? colChipHover : colChipBg, 6.0f * s);
                dl->AddRect(ImVec2(rx, ctlY), ImVec2(rx + mcpW, ctlY + ctlH),
                            hov ? colDividerStr : colChipBdr, 6.0f * s, 1.0f, ImDrawFlags_None);
                if (hov) {
                    ImGui::SetTooltip("点击复制 %s", mcpEndpointUrl_.c_str());
                }
                dl->AddCircleFilled(ImVec2(rx + 10.0f * s, topBarH * 0.5f), 3.3f * s,
                                    mcpOnline_ ? colEmerald : colTextMut, 10);
                drawTierText(dl, FontTier::Micro, s, ImVec2(rx + 18.0f * s, ctlY + (ctlH - microH) * 0.5f),
                             hov ? colTextPri : colTextChip, mcpBuf);
            } else {
                // Right on Project Workspace tab (laid out right-to-left before OS caption buttons):
                // [航电栏] [底栏] [图层 (N)] [写实/Tacview] [Transport Pill]
                auto drawRightToggle = [&](const char* id, const char* lbl, bool active, float& curRx) -> bool {
                    const ImVec2 tSz = calcTierText(FontTier::Micro, s, lbl);
                    const float bw = std::round(tSz.x + 18.0f * s);
                    curRx -= (bw + ctlGap);
                    ImGui::SetCursorScreenPos(ImVec2(curRx, ctlY));
                    const bool clicked = ImGui::InvisibleButton(id, ImVec2(bw, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    const ImU32 bg  = active ? (hov ? colPillActHov : colPillActBg) : (hov ? colChipHover : colChipBg);
                    const ImU32 bdr = active ? colPillActBdr : (hov ? colDividerStr : colChipBdr);
                    const ImU32 fg  = active ? colPillActTxt : (hov ? colTextPri : colTextChip);
                    dl->AddRectFilled(ImVec2(curRx, ctlY), ImVec2(curRx + bw, ctlY + ctlH), bg, 6.0f * s);
                    dl->AddRect(ImVec2(curRx, ctlY), ImVec2(curRx + bw, ctlY + ctlH), bdr, 6.0f * s, 1.0f, ImDrawFlags_None);
                    drawTierText(dl, FontTier::Micro, s,
                                 ImVec2(curRx + (bw - tSz.x) * 0.5f, ctlY + (ctlH - tSz.y) * 0.5f), fg, lbl);
                    return clicked;
                };

                rx -= 8.0f * s;
                if (drawRightToggle("##p2_tog_right", "航电栏", rightOpen, rx)) {
                    controls_->rightDockOpen.store(!rightOpen, std::memory_order_relaxed);
                }
                if (drawRightToggle("##p2_tog_bottom", "底栏", bottomOpen, rx)) {
                    controls_->bottomTrayOpen.store(!bottomOpen, std::memory_order_relaxed);
                }

                // [图层 (N)] popover button with 6 real 3-D tactical layers
                {
                    std::uint32_t ovMask = controls_->tacticalOverlayMask.load(std::memory_order_relaxed);
                    const unsigned ovCnt = countOverlayBits(ovMask);
                    char lyrLbl[32];
                    if (ovCnt > 0u) std::snprintf(lyrLbl, sizeof lyrLbl, "图层 (%u)", ovCnt);
                    else std::snprintf(lyrLbl, sizeof lyrLbl, "图层");
                    const ImVec2 lSz = calcTierText(FontTier::Micro, s, lyrLbl);
                    const float lyrW = std::round(lSz.x + 32.0f * s);
                    rx -= (lyrW + ctlGap);
                    const float lyrAnchorX = rx;
                    ImGui::SetCursorScreenPos(ImVec2(rx, ctlY));
                    const bool clicked = ImGui::InvisibleButton("##p2_layers_btn", ImVec2(lyrW, ctlH));
                    const bool hov = ImGui::IsItemHovered();
                    const bool on = (ovCnt > 0u);
                    const ImU32 bg  = on ? (hov ? colPillActHov : colPillActBg) : (hov ? colChipHover : colChipBg);
                    const ImU32 bdr = on ? colPillActBdr : (hov ? colDividerStr : colChipBdr);
                    const ImU32 fg  = on ? colPillActTxt : (hov ? colTextPri : colTextChip);
                    dl->AddRectFilled(ImVec2(rx, ctlY), ImVec2(rx + lyrW, ctlY + ctlH), bg, 6.0f * s);
                    dl->AddRect(ImVec2(rx, ctlY), ImVec2(rx + lyrW, ctlY + ctlH), bdr, 6.0f * s, 1.0f, ImDrawFlags_None);
                    drawLayersStackIcon(dl, rx + 12.0f * s, topBarH * 0.5f, 5.0f * s, fg, s);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(rx + 22.0f * s, ctlY + (ctlH - lSz.y) * 0.5f), fg, lyrLbl);
                    if (clicked) {
                        ImGui::OpenPopup("##p2_layers_popup");
                    }

                    ImGui::SetNextWindowPos(ImVec2(std::min(lyrAnchorX, std::max(8.0f, disp.x - 260.0f * s)), topBarH + 4.0f * s),
                                            ImGuiCond_Appearing);
                    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f * s, 10.0f * s));
                    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f * s);
                    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6.0f * s, 6.0f * s));
                    ImGui::PushStyleColor(ImGuiCol_PopupBg, tint(14.0f / 255.0f, 19.0f / 255.0f, 29.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_Border, tint(40.0f / 255.0f, 55.0f / 255.0f, 80.0f / 255.0f, 1.0f));
                    if (ImGui::BeginPopup("##p2_layers_popup")) {
                        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colTextSec), "3-D 图层");
                        ImGui::Separator();
                        struct LayerEntry { std::uint32_t bit; const char* label; };
                        static constexpr LayerEntry kLayers[6] = {
                            {kOverlayRadar,   "雷达扫描波束与锁控"},
                            {kOverlayJammer,  "电子干扰波瓣"},
                            {kOverlayEsm,     "ESM 测向射线"},
                            {kOverlayLinks,   "Link 16 / C2 数据链"},
                            {kOverlayWeapons, "5-D 火控包线 DLZ"},
                            {kOverlaySwaths,  "SAR / 气象条带"},
                        };
                        for (int li = 0; li < 6; ++li) {
                            bool onBit = (ovMask & kLayers[li].bit) != 0u;
                            if (ImGui::Checkbox(kLayers[li].label, &onBit)) {
                                if (onBit) ovMask |= kLayers[li].bit;
                                else ovMask &= ~kLayers[li].bit;
                                controls_->tacticalOverlayMask.store(ovMask, std::memory_order_relaxed);
                            }
                        }
                        ImGui::EndPopup();
                    }
                    ImGui::PopStyleColor(2);
                    ImGui::PopStyleVar(3);
                }

                // [写实 / Tacview] toggle (subtle slate-sky active pill — zero screaming neon blocks)
                const bool isTac = (controls_->viewMode.load(std::memory_order_relaxed) == static_cast<int>(ViewMode::Tacview));
                if (drawRightToggle("##p2_vstyle", isTac ? "Tacview" : "写实", isTac, rx)) {
                    controls_->viewMode.store(isTac ? static_cast<int>(ViewMode::Realistic)
                                                    : static_cast<int>(ViewMode::Tacview),
                                              std::memory_order_relaxed);
                }

                // Compact live/replay transport pill: [dot | ▶ | 暂停/继续 | 单步 | ● 录制/停止 | T+...s]
                {
                    const bool paused = controls_->paused.load(std::memory_order_relaxed);
                    const double shownSimT = (liveSimTimeS_ > 0.0 || isReplayNow)
                        ? liveSimTimeS_
                        : controls_->simTime.load(std::memory_order_relaxed);
                    char tStr[28];
                    std::snprintf(tStr, sizeof tStr, "T+%.1fs", std::max(0.0, shownSimT));
                    const char* pauseLbl = paused ? "继续" : "暂停";
                    const char* stepLbl = "单步";
                    const char* recLbl = liveRecordingDerived_ ? "停止" : "录制";

                    const float reloadW = std::round(24.0f * s);
                    const float pauseW = std::round(calcTierText(FontTier::Micro, s, pauseLbl).x + 12.0f * s);
                    const float stepW = std::round(calcTierText(FontTier::Micro, s, stepLbl).x + 12.0f * s);
                    const float recW = std::round(calcTierText(FontTier::Micro, s, recLbl).x + 20.0f * s);
                    const float timeW = std::round(calcTierText(FontTier::Micro, s, tStr).x + 10.0f * s);
                    const float pillW = std::round(20.0f * s + reloadW + pauseW + stepW + recW + timeW + 6.0f * s);
                    rx -= (pillW + ctlGap);

                    dl->AddRectFilled(ImVec2(rx, ctlY), ImVec2(rx + pillW, ctlY + ctlH), colSubHdrBg, 6.0f * s);
                    dl->AddRect(ImVec2(rx, ctlY), ImVec2(rx + pillW, ctlY + ctlH), colChipBdr, 6.0f * s, 1.0f, ImDrawFlags_None);

                    float px = rx + 9.0f * s;
                    if (isReplayNow) {
                        drawReplayHalfCircle(dl, px + 2.8f * s, topBarH * 0.5f, 3.8f * s, colAmber, s);
                    } else {
                        dl->AddCircleFilled(ImVec2(px + 2.8f * s, topBarH * 0.5f), 3.3f * s, colEmerald, 10);
                    }
                    px += 11.0f * s;

                    // Reload ▶
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_reload", ImVec2(reloadW, ctlH))) {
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
                    const bool relHov = ImGui::IsItemHovered();
                    if (relHov) {
                        dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + reloadW, ctlY + ctlH - 2.0f), colChipBg, 4.0f * s);
                        ImGui::SetTooltip("重载实时推演");
                    }
                    drawPlayTriangle(dl, px + (reloadW - 6.4f * s) * 0.5f, topBarH * 0.5f, 6.4f * s, 7.8f * s,
                                     relHov ? colour(167, 243, 208, 255) : colEmerald);
                    px += reloadW;

                    // Pause / Resume
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_pause", ImVec2(pauseW, ctlH))) {
                        controls_->paused.store(!paused, std::memory_order_relaxed);
                    }
                    const bool pHov = ImGui::IsItemHovered();
                    if (pHov) dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + pauseW, ctlY + ctlH - 2.0f), colChipBg, 4.0f * s);
                    const ImVec2 pSz = calcTierText(FontTier::Micro, s, pauseLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(px + (pauseW - pSz.x) * 0.5f, ctlY + (ctlH - pSz.y) * 0.5f),
                                 pHov ? colTextPri : colTextChip, pauseLbl);
                    px += pauseW;

                    // Single step
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_step", ImVec2(stepW, ctlH))) {
                        controls_->singleStep.store(true, std::memory_order_relaxed);
                    }
                    const bool sHov = ImGui::IsItemHovered();
                    if (sHov) dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + stepW, ctlY + ctlH - 2.0f), colChipBg, 4.0f * s);
                    const ImVec2 sSz = calcTierText(FontTier::Micro, s, stepLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(px + (stepW - sSz.x) * 0.5f, ctlY + (ctlH - sSz.y) * 0.5f),
                                 sHov ? colTextPri : colTextChip, stepLbl);
                    px += stepW;

                    // Record / Stop derived replay
                    ImGui::SetCursorScreenPos(ImVec2(px, ctlY));
                    if (ImGui::InvisibleButton("##p2_rec", ImVec2(recW, ctlH))) {
                        controls_->toggleRecordDerivedRequested.store(true, std::memory_order_relaxed);
                        WorkbenchAction act{};
                        act.kind = WorkbenchAction::Kind::ToggleRecordDerived;
                        act.scenarioId = activeWsProj ? activeWsProj->id : activeScenarioId_;
                        act.recordDerivedReplay = !liveRecordingDerived_;
                        queueAction(std::move(act));
                    }
                    const bool rHov = ImGui::IsItemHovered();
                    if (rHov) dl->AddRectFilled(ImVec2(px, ctlY + 2.0f), ImVec2(px + recW, ctlY + ctlH - 2.0f), colChipBg, 4.0f * s);
                    dl->AddCircleFilled(ImVec2(px + 7.5f * s, topBarH * 0.5f), 3.0f * s,
                                        liveRecordingDerived_ ? colRose : (rHov ? colRose : colTextSec), 10);
                    const ImVec2 rSz = calcTierText(FontTier::Micro, s, recLbl);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(px + 14.5f * s, ctlY + (ctlH - rSz.y) * 0.5f),
                                 liveRecordingDerived_ ? colRose : (rHov ? colTextPri : colTextChip), recLbl);
                    px += recW;

                    // Sim time T+...s
                    const ImVec2 tmSz = calcTierText(FontTier::Micro, s, tStr);
                    drawTierText(dl, FontTier::Micro, s, ImVec2(px + 4.0f * s, ctlY + (ctlH - tmSz.y) * 0.5f),
                                 colTextMut, tStr);
                }
            }

            // Left side of top bar: Emblem + Pinned [场景列表] tab + Open Project Tabs + [+]
            const float tabsMaxX = std::max(160.0f * s, rx - 10.0f * s);
            float tx = 12.0f * s;
            const float embR = 9.5f * s;
            drawAerospaceEmblem(dl, tx + embR, topBarH * 0.5f, embR, s);
            tx += embR * 2.0f + 10.0f * s;

            const float tabH = std::round(36.0f * s);
            const float tabY = topBarH - tabH;
            const float tabAccentH = std::max(2.0f, std::round(2.0f * s));
            const ImU32 tabHoverBg = srgbMix(9, 12, 18, 255, 255, 255, 0.05f);

            // Pinned [场景列表] tab (index 0) — uses FontTier::Body + fixed AddRect(thickness, flags) + 2px top accent!
            {
                const char* listLbl = "场景列表";
                const ImVec2 lSz = calcTierText(FontTier::Body, s, listLbl);
                const float tw = std::round(lSz.x + 36.0f * s);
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
                drawHomeGridIcon(dl, tx + 13.0f * s, tabY + tabH * 0.5f, 4.8f * s, isListView ? colAccentSky : fg, s);
                drawTierText(dl, FontTier::Body, s, ImVec2(tx + 24.0f * s, tabY + (tabH - lSz.y) * 0.5f), fg, listLbl);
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
            for (std::size_t ti = 0; ti < openProjectTabs_.size(); ++ti) {
                const std::string& pid = openProjectTabs_[ti];
                const LiveScenarioItem* proj = findScenarioById(pid);
                const std::string rawTitle = (proj && !proj->title.empty()) ? proj->title : pid;
                const std::string trimmed = truncateUtf8(FontTier::Body, s, rawTitle, 160.0f * s);
                const ImVec2 tSz = calcTierText(FontTier::Body, s, trimmed.c_str());
                const float closeW = std::round(18.0f * s);
                const float tw = std::round(tSz.x + 28.0f * s + closeW);
                if (tx + tw + 34.0f * s > tabsMaxX) break;

                const bool isOn = (!isListView && static_cast<int>(ti + 1u) == activeTab);
                ImGui::PushID(static_cast<int>(ti));

                // Close button positioned on the right inside the tab (hit-tested first!)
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
                dl->AddCircleFilled(ImVec2(tx + 11.0f * s, tabY + tabH * 0.5f), 3.1f * s, dotCol, 10);
                const ImU32 fg = isOn ? colTextPri : (tabHov ? colTextChip : colTextSec);
                drawTierText(dl, FontTier::Body, s, ImVec2(tx + 20.0f * s, tabY + (tabH - tSz.y) * 0.5f), fg, trimmed.c_str());

                if (closeHov) {
                    dl->AddRectFilled(ImVec2(cx0, cy0), ImVec2(cx0 + closeW, cy0 + closeW), colChipHover, 4.0f * s);
                }
                drawCrossIcon(dl, cx0 + closeW * 0.5f, cy0 + closeW * 0.5f, 3.8f * s,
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
                const float plusSz = std::round(28.0f * s);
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
                    drawPlusGlyph(dl, tx + 2.0f * s + plusSz * 0.5f, plusY + plusSz * 0.5f, 4.8f * s,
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
    // 2. [场景列表] FULL-WINDOW MASTER-DETAIL ENTRY VIEW (activeWorkspaceTab == 0)
    // =========================================================================
    if (isListView) {
        ImGui::SetNextWindowPos(ImVec2(0.0f, topBarH), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(disp.x, bodyH), ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, bgBaseV4);

        if (ImGui::Begin("##plan2_scenario_list", nullptr, dockWinFlags)) {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const float inspectorW = std::round(std::clamp(disp.x * 0.36f, std::min(360.0f * s, disp.x * 0.42f), disp.x * 0.38f));
            const float masterW = std::max(240.0f, disp.x - inspectorW);

            // Solid split backgrounds + crisp 1px obsidian divider
            dl->AddRectFilled(ImVec2(0.0f, topBarH), ImVec2(masterW, disp.y), colBaseBg);
            dl->AddRectFilled(ImVec2(masterW, topBarH), ImVec2(disp.x, disp.y), colDockBg);
            dl->AddLine(ImVec2(masterW, topBarH), ImVec2(masterW, disp.y), colDivider, 1.0f);

            const std::string needle = toLowerAscii(searchBuf_);
            std::vector<const LiveScenarioItem*> filtered;
            filtered.reserve(liveScenarios_.size());
            for (const auto& item : liveScenarios_) {
                if (needle.empty() ||
                    containsIgnoreCase(item.id, needle) ||
                    containsIgnoreCase(item.title, needle) ||
                    containsIgnoreCase(item.description, needle)) {
                    filtered.push_back(&item);
                }
            }

            // --- Left Master Pane (~64%) ---
            const float listPad = std::round(24.0f * s);
            const float listHdrH = std::round(56.0f * s);
            dl->AddLine(ImVec2(0.0f, topBarH + listHdrH), ImVec2(masterW, topBarH + listHdrH), colDivider, 1.0f);
            {
                char hdrTxt[64];
                std::snprintf(hdrTxt, sizeof hdrTxt, "场景列表 (%zu)", filtered.size());
                const ImVec2 hSz = calcTierText(FontTier::Header, s, hdrTxt);
                drawTierText(dl, FontTier::Header, s,
                             ImVec2(listPad, topBarH + (listHdrH - hSz.y) * 0.5f), colTextPri, hdrTxt);

                // Right of header: search input + [+ 新建] primary aerospace blue CTA
                const float newBtnW = std::round(88.0f * s);
                const float btnH = std::round(32.0f * s);
                const float btnY = topBarH + std::round((listHdrH - btnH) * 0.5f);
                const float newBtnX = masterW - listPad - newBtnW;

                ImGui::SetCursorScreenPos(ImVec2(newBtnX, btnY));
                const bool newClicked = ImGui::InvisibleButton("##p2_list_new", ImVec2(newBtnW, btnH));
                const bool newHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(newBtnX, btnY), ImVec2(newBtnX + newBtnW, btnY + btnH),
                                  newHov ? colCtaHover : colCtaBg, 7.0f * s);
                const char* newLbl = "+ 新建";
                const ImVec2 nlSz = calcTierText(FontTier::Body, s, newLbl);
                drawTierText(dl, FontTier::Body, s,
                             ImVec2(newBtnX + (newBtnW - nlSz.x) * 0.5f, btnY + (btnH - nlSz.y) * 0.5f),
                             colCtaText, newLbl);
                if (newClicked) {
                    newProjTitleBuf_[0] = '\0';
                    newProjDescBuf_[0] = '\0';
                    newProjModalOpen_ = true;
                    newProjFocusInput_ = true;
                }

                const float searchW = std::min(240.0f * s, std::max(120.0f * s, newBtnX - 200.0f * s));
                const float searchX = newBtnX - 12.0f * s - searchW;
                const float bodyHLine = calcTierText(FontTier::Body, s, "A").y;
                const float padY = std::max(3.0f * s, std::round((btnH - bodyHLine) * 0.5f));
                ImGui::SetCursorScreenPos(ImVec2(searchX, btnY));
                ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 7.0f * s);
                ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * s, padY));
                ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.0f);
                ImGui::PushStyleColor(ImGuiCol_FrameBg, bgDockV4);
                ImGui::PushStyleColor(ImGuiCol_Border, tint(35.0f / 255.0f, 48.0f / 255.0f, 70.0f / 255.0f, 1.0f));
                ImGui::SetNextItemWidth(searchW);
                ImGui::InputTextWithHint("##p2_search", "搜索...", searchBuf_, sizeof(searchBuf_));
                ImGui::PopStyleColor(2);
                ImGui::PopStyleVar(3);
            }

            // Responsive 2-Column Scenario Card Grid (falls back to 1-col when masterAvailW < 760*s)
            ImGui::SetCursorScreenPos(ImVec2(listPad, topBarH + listHdrH + 16.0f * s));
            if (ImGui::BeginChild("##p2_master_scroll",
                                  ImVec2(masterW - listPad * 2.0f, std::max(60.0f, bodyH - listHdrH - 28.0f * s)),
                                  false)) {
                ImDrawList* mdl = ImGui::GetWindowDrawList();
                const float availW = std::max(180.0f, ImGui::GetContentRegionAvail().x - 4.0f * s);
                const float cardGap = std::round(14.0f * s);
                const int gridCols = (availW >= 760.0f * s) ? 2 : 1;
                const float cardW = (gridCols == 2) ? std::floor((availW - cardGap) * 0.5f) : availW;
                const float cardH = std::round(136.0f * s);
                const float cardRad = 10.0f * s;
                const float thumbW = std::round(72.0f * s);
                const float thumbH = std::round(54.0f * s);
                const float titleH = calcTierText(FontTier::CardTitle, s, "A").y;
                const float bodyLineH = calcTierText(FontTier::Body, s, "A").y;
                const float microH = calcTierText(FontTier::Micro, s, "A").y;
                const LiveScenarioItem* curSel = findSelectedScenario();
                const ImVec2 gridOrigin = ImGui::GetCursorScreenPos();

                for (std::size_t idx = 0; idx < filtered.size(); ++idx) {
                    const LiveScenarioItem* item = filtered[idx];
                    const int colIdx = static_cast<int>(idx) % gridCols;
                    const int rowIdx = static_cast<int>(idx) / gridCols;
                    const ImVec2 rLo(gridOrigin.x + static_cast<float>(colIdx) * (cardW + cardGap),
                                     gridOrigin.y + static_cast<float>(rowIdx) * (cardH + cardGap));
                    const ImVec2 rHi(rLo.x + cardW, rLo.y + cardH);

                    const bool isSel = (curSel && curSel->id == item->id);
                    const std::string title = item->title.empty() ? item->id : item->title;
                    const std::size_t fileCnt = std::max<std::size_t>(1u, item->projectFiles.size());

                    ImGui::PushID(item->id.c_str());

                    // Footer action buttons on bottom-right (hit-tested BEFORE card body)
                    const bool confirmingDel = (confirmDeleteId_ == item->id);
                    const float actH = std::round(28.0f * s);
                    const float openW = std::round(64.0f * s);
                    const float delW = confirmingDel ? std::round(56.0f * s) : std::round(28.0f * s);
                    const float actY = rHi.y - 12.0f * s - actH;
                    const float delX = rHi.x - 14.0f * s - delW;
                    const float openX = delX - 8.0f * s - openW;

                    // Card selection hitbox (AllowOverlap so footer [打开]/[×] buttons cleanly capture clicks on top)
                    ImGui::SetCursorScreenPos(rLo);
                    ImGui::SetNextItemAllowOverlap();
                    const bool rowClicked = ImGui::InvisibleButton("##p2_row_sel", ImVec2(cardW, cardH));
                    const bool rowDbl = ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left);
                    const bool rowBodyHov = ImGui::IsItemHovered();

                    ImGui::SetCursorScreenPos(ImVec2(openX, actY));
                    const bool openClicked = ImGui::InvisibleButton("##p2_row_open", ImVec2(openW, actH));
                    const bool openHov = ImGui::IsItemHovered();

                    ImGui::SetCursorScreenPos(ImVec2(delX, actY));
                    const bool delClicked = ImGui::InvisibleButton("##p2_row_del", ImVec2(delW, actH));
                    const bool delHov = ImGui::IsItemHovered();

                    const bool rowHov = rowBodyHov || openHov || delHov;

                    const ImU32 cardBg  = isSel ? colCardSel : (rowHov ? colCardHover : colCardBg);
                    const ImU32 cardBdr = isSel ? colCardSelBdr : (rowHov ? colDividerStr : colDivider);
                    mdl->AddRectFilled(rLo, rHi, cardBg, cardRad);
                    mdl->AddRect(rLo, rHi, cardBdr, cardRad, 1.0f, ImDrawFlags_None);
                    if (isSel) {
                        mdl->AddRectFilled(ImVec2(rLo.x + 1.0f, rLo.y + 10.0f * s),
                                           ImVec2(rLo.x + 1.0f + std::round(3.0f * s), rHi.y - 10.0f * s),
                                           colAccentSky, 1.5f * s);
                    }

                    // Left procedural aerospace tactical thumbnail (72x54*s)
                    const ImVec2 tLo(rLo.x + 14.0f * s, rLo.y + 16.0f * s);
                    const ImVec2 tHi(tLo.x + thumbW, tLo.y + thumbH);
                    drawScenarioThumbnail(mdl, tLo, tHi, *item, s, isSel);

                    // Title + live emerald dot + optional MCP badge
                    const float tx0 = tHi.x + 14.0f * s;
                    const float textMaxW = std::max(60.0f, rHi.x - 14.0f * s - tx0);
                    float ty = rLo.y + 14.0f * s;
                    float titleX = tx0;

                    if (item->isRunningLive) {
                        mdl->AddCircleFilled(ImVec2(titleX + 4.0f * s, ty + titleH * 0.5f), 3.6f * s, colEmerald, 10);
                        titleX += 12.0f * s;
                    }
                    float badgeReserve = 0.0f;
                    if (!item->sourceLabel.empty()) {
                        badgeReserve = calcTierText(FontTier::Micro, s, item->sourceLabel.c_str()).x + 20.0f * s;
                    }
                    const float titleAvailW = std::max(40.0f, (rHi.x - 14.0f * s) - titleX - badgeReserve);
                    const std::string titleTrim = truncateUtf8(FontTier::CardTitle, s, title, titleAvailW);
                    drawTierText(mdl, FontTier::CardTitle, s, ImVec2(titleX, ty), colTextPri, titleTrim.c_str());

                    if (!item->sourceLabel.empty()) {
                        const float bx = titleX + calcTierText(FontTier::CardTitle, s, titleTrim.c_str()).x + 8.0f * s;
                        const ImVec2 bSz = calcTierText(FontTier::Micro, s, item->sourceLabel.c_str());
                        const float bh = bSz.y + 4.0f * s;
                        const float by = ty + (titleH - bh) * 0.5f;
                        mdl->AddRectFilled(ImVec2(bx, by), ImVec2(bx + bSz.x + 10.0f * s, by + bh), colMcpPillBg, 4.0f * s);
                        mdl->AddRect(ImVec2(bx, by), ImVec2(bx + bSz.x + 10.0f * s, by + bh), colMcpPillBd, 4.0f * s, 1.0f, ImDrawFlags_None);
                        drawTierText(mdl, FontTier::Micro, s, ImVec2(bx + 5.0f * s, by + 2.0f * s), colEmerald, item->sourceLabel.c_str());
                    }
                    ty += titleH + 6.0f * s;

                    // 2-line wrapped Body description clipped cleanly above footer
                    if (!item->description.empty()) {
                        const float descMaxH = std::max(bodyLineH, actY - 8.0f * s - ty);
                        mdl->PushClipRect(ImVec2(tx0, ty), ImVec2(rHi.x - 14.0f * s, ty + std::min(descMaxH, bodyLineH * 2.15f)), true);
                        drawTierText(mdl, FontTier::Body, s, ImVec2(tx0, ty), colTextSec,
                                     item->description.c_str(), textMaxW);
                        mdl->PopClipRect();
                    }

                    // Bottom footer hairline + metadata + neutral-elevated [打开] + subtle [×]
                    const float footerMetaMaxW = std::max(40.0f, openX - (rLo.x + 14.0f * s) - 10.0f * s);
                    char metaLine[160];
                    std::snprintf(metaLine, sizeof metaLine, "%s/ · %zu 文件 · %zu 回放",
                                  item->id.c_str(), fileCnt, item->derivedRuns.size());
                    drawTierText(mdl, FontTier::Micro, s,
                                 ImVec2(rLo.x + 14.0f * s, actY + (actH - microH) * 0.5f),
                                 colTextMut, truncateUtf8(FontTier::Micro, s, metaLine, footerMetaMaxW).c_str());

                    // Neutral-elevated [打开] button (#182334 resting, #23344d hover, 1px #2d4260 border, #e2e8f0 text)
                    mdl->AddRectFilled(ImVec2(openX, actY), ImVec2(openX + openW, actY + actH),
                                       openHov ? colNeuBtnHov : colNeuBtnBg, 6.0f * s);
                    mdl->AddRect(ImVec2(openX, actY), ImVec2(openX + openW, actY + actH),
                                 openHov ? colCardSelBdr : colNeuBtnBdr, 6.0f * s, 1.0f, ImDrawFlags_None);
                    const ImVec2 oSz = calcTierText(FontTier::Body, s, "打开");
                    drawTierText(mdl, FontTier::Body, s,
                                 ImVec2(openX + (openW - oSz.x) * 0.5f, actY + (actH - oSz.y) * 0.5f),
                                 colour(226, 232, 240, 255), "打开");

                    if (confirmingDel) {
                        mdl->AddRectFilled(ImVec2(delX, actY), ImVec2(delX + delW, actY + actH),
                                           delHov ? colour(220, 38, 48, 255) : colour(180, 32, 44, 255), 6.0f * s);
                        const ImVec2 cSz = calcTierText(FontTier::Micro, s, "确认");
                        drawTierText(mdl, FontTier::Micro, s,
                                     ImVec2(delX + (delW - cSz.x) * 0.5f, actY + (actH - cSz.y) * 0.5f),
                                     colTextPri, "确认");
                    } else {
                        if (delHov) {
                            mdl->AddRectFilled(ImVec2(delX, actY), ImVec2(delX + delW, actY + actH), colChipHover, 6.0f * s);
                        }
                        drawCrossIcon(mdl, delX + delW * 0.5f, actY + actH * 0.5f, 4.4f * s,
                                      delHov ? colRose : colTextMut, s);
                    }

                    if (openClicked || rowDbl) {
                        confirmDeleteId_.clear();
                        openProjectAction(item->id, true, false);
                    } else if (delClicked) {
                        if (confirmingDel) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::DeleteScenario;
                            act.scenarioId = item->id;
                            queueAction(std::move(act));
                            confirmDeleteId_.clear();
                        } else {
                            confirmDeleteId_ = item->id;
                        }
                    } else if (rowClicked) {
                        confirmDeleteId_.clear();
                        externalSyncFlag_ = false;
                        loadSelectedCodeIntoEditor(item);
                    }

                    ImGui::PopID();
                }

                if (!filtered.empty()) {
                    const int totalRows = (static_cast<int>(filtered.size()) + gridCols - 1) / gridCols;
                    ImGui::SetCursorScreenPos(ImVec2(gridOrigin.x, gridOrigin.y + static_cast<float>(totalRows) * (cardH + cardGap)));
                    ImGui::Dummy(ImVec2(availW, 8.0f * s));
                } else {
                    const ImVec2 ep = ImGui::GetCursorScreenPos();
                    drawTierText(mdl, FontTier::Body, s, ImVec2(ep.x + 8.0f * s, ep.y + 16.0f * s), colTextMut,
                                 liveScenarios_.empty() ? "暂无场景" : "未找到匹配场景");
                }
            }
            ImGui::EndChild();

            // --- Right Inspector Pane (~36%, content capped at 560*s so buttons never stretch excessively) ---
            const LiveScenarioItem* insp = findSelectedScenario();
            if (insp) {
                const float inspPad = std::round(24.0f * s);
                const float ix0 = masterW + inspPad;
                const float iw = std::min(560.0f * s, std::max(160.0f, inspectorW - inspPad * 2.0f));
                const std::string title = insp->title.empty() ? insp->id : insp->title;
                const std::string dirLabel = "scenarios/" + insp->id + "/";

                float iy = topBarH + inspPad;
                const float hdrH = calcTierText(FontTier::Header, s, "A").y;
                const float bodyHLine = calcTierText(FontTier::Body, s, "A").y;
                const float microH = calcTierText(FontTier::Micro, s, "A").y;

                drawTierText(dl, FontTier::Header, s, ImVec2(ix0, iy), colTextPri,
                             truncateUtf8(FontTier::Header, s, title, iw).c_str());
                iy += hdrH + 6.0f * s;

                const ImVec2 pathSz = calcTierText(FontTier::Code, s, dirLabel.c_str());
                drawTierText(dl, FontTier::Code, s, ImVec2(ix0, iy), colTextMut,
                             truncateUtf8(FontTier::Code, s, dirLabel, iw).c_str());
                iy += pathSz.y + 10.0f * s;

                if (!insp->description.empty()) {
                    const ImVec2 dSz = calcTierText(FontTier::Body, s, insp->description.c_str(), iw);
                    const float clampedDescH = std::min(dSz.y, bodyHLine * 3.2f);
                    dl->PushClipRect(ImVec2(ix0, iy), ImVec2(ix0 + iw, iy + clampedDescH + 2.0f), true);
                    drawTierText(dl, FontTier::Body, s, ImVec2(ix0, iy), colTextSec, insp->description.c_str(), iw);
                    dl->PopClipRect();
                    iy += clampedDescH + 10.0f * s;
                }

                if (!insp->tags.empty()) {
                    float tagX = ix0;
                    const float tagH = microH + 6.0f * s;
                    for (const auto& tg : insp->tags) {
                        if (tg.empty()) continue;
                        const ImVec2 tSz = calcTierText(FontTier::Micro, s, tg.c_str());
                        const float tw = std::round(tSz.x + 14.0f * s);
                        if (tagX + tw > ix0 + iw) break;
                        dl->AddRectFilled(ImVec2(tagX, iy), ImVec2(tagX + tw, iy + tagH), colChipBg, 5.0f * s);
                        dl->AddRect(ImVec2(tagX, iy), ImVec2(tagX + tw, iy + tagH), colChipBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                        drawTierText(dl, FontTier::Micro, s, ImVec2(tagX + 7.0f * s, iy + 3.0f * s), colTextSec, tg.c_str());
                        tagX += tw + 6.0f * s;
                    }
                    iy += tagH + 12.0f * s;
                } else {
                    iy += 4.0f * s;
                }

                // Balanced action bar (34px*s height): [▶ 运行实时计算] [分屏编辑] [↗ 外部编辑器]
                const float btnH = std::round(34.0f * s);
                const float btnGap = std::round(8.0f * s);
                const float extW = std::round(118.0f * s);
                const float splitW = std::round(92.0f * s);
                const float runW = std::max(120.0f * s, iw - extW - splitW - btnGap * 2.0f);

                // ▶ 运行实时计算 (Primary Aerospace Blue CTA)
                ImGui::SetCursorScreenPos(ImVec2(ix0, iy));
                const bool runClicked = ImGui::InvisibleButton("##p2_insp_run", ImVec2(runW, btnH));
                const bool runHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(ix0, iy), ImVec2(ix0 + runW, iy + btnH),
                                  runHov ? colCtaHover : colCtaBg, 7.0f * s);
                const char* runLbl = "运行实时计算";
                const ImVec2 rlSz = calcTierText(FontTier::Body, s, runLbl);
                const float runContentW = 12.0f * s + rlSz.x;
                const float runStartX = ix0 + std::max(8.0f * s, (runW - runContentW) * 0.5f);
                drawPlayTriangle(dl, runStartX, iy + btnH * 0.5f, 6.8f * s, 8.2f * s, colCtaText);
                drawTierText(dl, FontTier::Body, s, ImVec2(runStartX + 12.0f * s, iy + (btnH - rlSz.y) * 0.5f),
                             colCtaText, runLbl);
                if (runClicked) {
                    openProjectAction(insp->id, false, true);
                }

                // 分屏编辑
                const float splitX = ix0 + runW + btnGap;
                ImGui::SetCursorScreenPos(ImVec2(splitX, iy));
                const bool splitClicked = ImGui::InvisibleButton("##p2_insp_split", ImVec2(splitW, btnH));
                const bool splitHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(splitX, iy), ImVec2(splitX + splitW, iy + btnH),
                                  splitHov ? colNeuBtnHov : colNeuBtnBg, 7.0f * s);
                dl->AddRect(ImVec2(splitX, iy), ImVec2(splitX + splitW, iy + btnH),
                            splitHov ? colCardSelBdr : colNeuBtnBdr, 7.0f * s, 1.0f, ImDrawFlags_None);
                const ImVec2 spSz = calcTierText(FontTier::Body, s, "分屏编辑");
                drawTierText(dl, FontTier::Body, s,
                             ImVec2(splitX + (splitW - spSz.x) * 0.5f, iy + (btnH - spSz.y) * 0.5f),
                             colTextPri, "分屏编辑");
                if (splitClicked) {
                    openProjectAction(insp->id, true, false);
                }

                // ↗ 外部编辑器
                const float extX = splitX + splitW + btnGap;
                ImGui::SetCursorScreenPos(ImVec2(extX, iy));
                const bool extClicked = ImGui::InvisibleButton("##p2_insp_ext", ImVec2(extW, btnH));
                const bool extHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(extX, iy), ImVec2(extX + extW, iy + btnH),
                                  extHov ? colChipHover : colChipBg, 7.0f * s);
                dl->AddRect(ImVec2(extX, iy), ImVec2(extX + extW, iy + btnH),
                            extHov ? colDividerStr : colChipBdr, 7.0f * s, 1.0f, ImDrawFlags_None);
                const ImVec2 exSz = calcTierText(FontTier::Body, s, "外部编辑器");
                const float exTotalW = 15.0f * s + exSz.x;
                const float exStartX = extX + std::max(6.0f * s, (extW - exTotalW) * 0.5f);
                drawExternalArrowIcon(dl, exStartX + 4.8f * s, iy + btnH * 0.5f, 4.8f * s,
                                      extHov ? colTextPri : colTextChip, s);
                drawTierText(dl, FontTier::Body, s,
                             ImVec2(exStartX + 15.0f * s, iy + (btnH - exSz.y) * 0.5f),
                             extHov ? colTextPri : colTextChip, "外部编辑器");
                if (extClicked) {
                    WorkbenchAction act{};
                    act.kind = WorkbenchAction::Kind::OpenProjectExternalDir;
                    act.scenarioId = insp->id;
                    queueAction(std::move(act));
                }

                iy += btnH + 16.0f * s;
                dl->AddLine(ImVec2(masterW, iy), ImVec2(disp.x, iy), colDivider, 1.0f);
                iy += 14.0f * s;

                // Scrollable Directory Files + Nested Runs Inspector
                ImGui::SetCursorScreenPos(ImVec2(ix0, iy));
                if (ImGui::BeginChild("##p2_insp_scroll", ImVec2(iw, std::max(40.0f, disp.y - iy - 16.0f * s)), false)) {
                    ImDrawList* idl = ImGui::GetWindowDrawList();
                    const float icw = std::max(120.0f, ImGui::GetContentRegionAvail().x - 2.0f * s);
                    const std::string entryName = resolveEntryFileName(*insp);
                    const auto files = sortedProjectFileList(*insp);

                    // Section: 目录文件 (K)
                    char fHdr[64];
                    std::snprintf(fHdr, sizeof fHdr, "目录文件 (%zu)", files.size());
                    const ImVec2 fhPos = ImGui::GetCursorScreenPos();
                    drawTierText(idl, FontTier::Micro, s, fhPos, colTextSec, fHdr);
                    ImGui::Dummy(ImVec2(icw, microH + 8.0f * s));

                    for (const auto& fn : files) {
                        const bool isEntry = (fn == entryName);
                        const bool isJson = (fn.size() >= 5u && fn.compare(fn.size() - 5u, 5u, ".json") == 0);
                        const bool isPy   = (fn.size() >= 3u && fn.compare(fn.size() - 3u, 3u, ".py") == 0);
                        const float fRowH = std::round(34.0f * s);
                        const ImVec2 fLo = ImGui::GetCursorScreenPos();
                        const ImVec2 fHi(fLo.x + icw, fLo.y + fRowH);
                        ImGui::PushID(fn.c_str());
                        const bool fClicked = ImGui::InvisibleButton("##p2_insp_file", ImVec2(icw, fRowH));
                        const bool fHov = ImGui::IsItemHovered();
                        idl->AddRectFilled(fLo, fHi, fHov ? colCardHover : colCardBg, 6.0f * s);
                        idl->AddRect(fLo, fHi, fHov ? colDividerStr : colDivider, 6.0f * s, 1.0f, ImDrawFlags_None);

                        // Colored py (sky) / {} (amber) pill badge
                        const char* extLbl = isJson ? "{}" : (isPy ? "py" : "tx");
                        const ImU32 badgeBg = isJson ? colAmberPillBg : (isPy ? colPillActBg : colChipBg);
                        const ImU32 badgeFg = isJson ? colAmber : (isPy ? colAccentSky : colTextSec);
                        const float badgeW = std::round(28.0f * s);
                        const float badgeH = std::round(20.0f * s);
                        const float badgeX = fLo.x + 9.0f * s;
                        const float badgeY = fLo.y + (fRowH - badgeH) * 0.5f;
                        idl->AddRectFilled(ImVec2(badgeX, badgeY), ImVec2(badgeX + badgeW, badgeY + badgeH), badgeBg, 4.0f * s);
                        const ImVec2 ebSz = calcTierText(FontTier::Micro, s, extLbl);
                        drawTierText(idl, FontTier::Micro, s,
                                     ImVec2(badgeX + (badgeW - ebSz.x) * 0.5f, badgeY + (badgeH - ebSz.y) * 0.5f),
                                     badgeFg, extLbl);

                        const float entryPillW = isEntry ? std::round(calcTierText(FontTier::Micro, s, "入口").x + 14.0f * s) : 0.0f;
                        const float nameX = badgeX + badgeW + 10.0f * s;
                        const float nameMaxW = std::max(40.0f, fHi.x - 10.0f * s - (isEntry ? (entryPillW + 8.0f * s) : 0.0f) - nameX);
                        drawTierText(idl, FontTier::Body, s,
                                     ImVec2(nameX, fLo.y + (fRowH - bodyHLine) * 0.5f),
                                     fHov ? colTextPri : colTextChip,
                                     truncateUtf8(FontTier::Body, s, fn, nameMaxW).c_str());

                        if (isEntry) {
                            const float epX = fHi.x - 9.0f * s - entryPillW;
                            const float epY = fLo.y + (fRowH - badgeH) * 0.5f;
                            idl->AddRectFilled(ImVec2(epX, epY), ImVec2(epX + entryPillW, epY + badgeH), colPillActBg, 4.0f * s);
                            idl->AddRect(ImVec2(epX, epY), ImVec2(epX + entryPillW, epY + badgeH), colPillActBdr, 4.0f * s, 1.0f, ImDrawFlags_None);
                            const ImVec2 enSz = calcTierText(FontTier::Micro, s, "入口");
                            drawTierText(idl, FontTier::Micro, s,
                                         ImVec2(epX + (entryPillW - enSz.x) * 0.5f, epY + (badgeH - enSz.y) * 0.5f),
                                         colPillActTxt, "入口");
                        }
                        if (fClicked) {
                            openProjectAction(insp->id, true, false, fn);
                        }
                        ImGui::PopID();
                        ImGui::Dummy(ImVec2(0.0f, 5.0f * s));
                    }

                    ImGui::Dummy(ImVec2(0.0f, 14.0f * s));

                    // Section: 下属回放 runs/ (M)
                    char rHdr[64];
                    std::snprintf(rHdr, sizeof rHdr, "下属回放 runs/ (%zu)", insp->derivedRuns.size());
                    const ImVec2 rhPos = ImGui::GetCursorScreenPos();
                    drawTierText(idl, FontTier::Micro, s, rhPos, colTextSec, rHdr);
                    ImGui::Dummy(ImVec2(icw, microH + 8.0f * s));

                    if (insp->derivedRuns.empty()) {
                        const ImVec2 np = ImGui::GetCursorScreenPos();
                        drawTierText(idl, FontTier::Body, s, np, colTextMut, "暂无回放记录");
                        ImGui::Dummy(ImVec2(icw, bodyHLine + 4.0f * s));
                    } else {
                        for (const auto& run : insp->derivedRuns) {
                            ImGui::PushID(run.runId.c_str());
                            const float rRowH = std::round(52.0f * s);
                            const ImVec2 rLo = ImGui::GetCursorScreenPos();
                            const ImVec2 rHi(rLo.x + icw, rLo.y + rRowH);

                            const float delW = std::round(28.0f * s);
                            const float playW = std::round(56.0f * s);
                            const float bH = std::round(28.0f * s);
                            const float bY = rLo.y + (rRowH - bH) * 0.5f;
                            const float delX = rHi.x - 10.0f * s - delW;
                            const float playX = delX - 6.0f * s - playW;

                            idl->AddRectFilled(rLo, rHi, colCardBg, 8.0f * s);
                            idl->AddRect(rLo, rHi, colDivider, 8.0f * s, 1.0f, ImDrawFlags_None);

                            const float txtW = std::max(40.0f, playX - rLo.x - 16.0f * s);
                            drawTierText(idl, FontTier::Body, s, ImVec2(rLo.x + 12.0f * s, rLo.y + 7.0f * s),
                                         colTextPri, truncateUtf8(FontTier::Body, s, run.runId, txtW).c_str());
                            char metaBuf[96];
                            std::snprintf(metaBuf, sizeof metaBuf, "Seed %llu · %.1f s",
                                          static_cast<unsigned long long>(run.seed), run.durationS);
                            drawTierText(idl, FontTier::Micro, s, ImVec2(rLo.x + 12.0f * s, rLo.y + 9.0f * s + bodyHLine),
                                         colTextMut, truncateUtf8(FontTier::Micro, s, metaBuf, txtW).c_str());

                            ImGui::SetCursorScreenPos(ImVec2(playX, bY));
                            const bool playClicked = ImGui::InvisibleButton("##p2_insp_play_run", ImVec2(playW, bH));
                            const bool playHov = ImGui::IsItemHovered();
                            idl->AddRectFilled(ImVec2(playX, bY), ImVec2(playX + playW, bY + bH),
                                               playHov ? colAmberPillHv : colAmberPillBg, 6.0f * s);
                            idl->AddRect(ImVec2(playX, bY), ImVec2(playX + playW, bY + bH),
                                         colAmberPillBd, 6.0f * s, 1.0f, ImDrawFlags_None);
                            const ImVec2 pSz = calcTierText(FontTier::Micro, s, "播放");
                            drawTierText(idl, FontTier::Micro, s,
                                         ImVec2(playX + (playW - pSz.x) * 0.5f, bY + (bH - pSz.y) * 0.5f),
                                         colAmberText, "播放");

                            ImGui::SetCursorScreenPos(ImVec2(delX, bY));
                            const bool delClicked = ImGui::InvisibleButton("##p2_insp_del_run", ImVec2(delW, bH));
                            const bool delHov = ImGui::IsItemHovered();
                            if (delHov) idl->AddRectFilled(ImVec2(delX, bY), ImVec2(delX + delW, bY + bH), colChipHover, 6.0f * s);
                            drawCrossIcon(idl, delX + delW * 0.5f, bY + bH * 0.5f, 4.0f * s, delHov ? colRose : colTextMut, s);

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

                            ImGui::SetCursorScreenPos(ImVec2(rLo.x, rHi.y + 6.0f * s));
                            ImGui::Dummy(ImVec2(icw, 0.0f));
                            ImGui::PopID();
                        }
                    }
                }
                ImGui::EndChild();
            }
        }
        ImGui::End();
        ImGui::PopStyleColor(1);
        ImGui::PopStyleVar(3);
    } else {
        // =====================================================================
        // 3. PROJECT WORKSPACE STRICT DOCKED GRID (activeWorkspaceTab >= 1)
        //    Each dock is an independent borderless window leaving center 3-D
        //    viewport [vpLeft, vpTop, vpRight, vpBottom] 100% open to mouse!
        // =====================================================================

        // --- 3A. Far-Left Activity Bar (44px*s) ---
        {
            ImGui::SetNextWindowPos(ImVec2(0.0f, topBarH), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(actW, bodyH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgActBarV4);

            if (ImGui::Begin("##plan2_activity_bar", nullptr, dockWinFlags)) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddRectFilled(ImVec2(0.0f, topBarH), ImVec2(actW, disp.y), colActBarBg);
                dl->AddLine(ImVec2(actW - 0.5f, topBarH), ImVec2(actW - 0.5f, disp.y), colDivider, 1.0f);

                const float btnSz = std::round(32.0f * s);
                const float btnX = std::round((actW - btnSz) * 0.5f);
                const int items[2] = {1, 2};
                const char* tips[2] = {"工程代码", "载具大纲"};
                for (int bi = 0; bi < 2; ++bi) {
                    const int target = items[bi];
                    const bool on = (leftActTab == target);
                    const float by = topBarH + 10.0f * s + static_cast<float>(bi) * (btnSz + 8.0f * s);
                    ImGui::SetCursorScreenPos(ImVec2(btnX, by));
                    char bid[24];
                    std::snprintf(bid, sizeof bid, "##p2_act_%d", target);
                    const bool clicked = ImGui::InvisibleButton(bid, ImVec2(btnSz, btnSz));
                    const bool hov = ImGui::IsItemHovered();
                    if (on) {
                        dl->AddRectFilled(ImVec2(btnX, by), ImVec2(btnX + btnSz, by + btnSz), colPillActBg, 7.0f * s);
                        dl->AddRect(ImVec2(btnX, by), ImVec2(btnX + btnSz, by + btnSz), colPillActBdr, 7.0f * s, 1.0f, ImDrawFlags_None);
                        dl->AddRectFilled(ImVec2(0.0f, by + 5.0f * s), ImVec2(2.5f * s, by + btnSz - 5.0f * s), colAccentSky, 1.2f * s);
                    } else if (hov) {
                        dl->AddRectFilled(ImVec2(btnX, by), ImVec2(btnX + btnSz, by + btnSz), colChipBg, 7.0f * s);
                    }
                    const ImU32 ic = on ? colPillActTxt : (hov ? colTextPri : colTextMut);
                    if (target == 1) drawCodeBracketsIcon(dl, btnX + btnSz * 0.5f, by + btnSz * 0.5f, 7.5f * s, ic, s);
                    else drawOutlineListIcon(dl, btnX + btnSz * 0.5f, by + btnSz * 0.5f, 7.2f * s, ic, s);
                    if (hov) ImGui::SetTooltip("%s", tips[bi]);
                    if (clicked) {
                        controls_->leftActivityTab.store(on ? 0 : target, std::memory_order_relaxed);
                    }
                }

                // Bottom emerald MCP status dot
                const float dotY = disp.y - 18.0f * s;
                ImGui::SetCursorScreenPos(ImVec2(btnX, dotY - 10.0f * s));
                ImGui::InvisibleButton("##p2_act_mcp", ImVec2(btnSz, 20.0f * s));
                if (ImGui::IsItemHovered()) {
                    const int port = controls_->mcpPort.load(std::memory_order_relaxed);
                    ImGui::SetTooltip("MCP :%d", port > 0 ? port : 19540);
                }
                dl->AddCircleFilled(ImVec2(actW * 0.5f, dotY), 3.6f * s, mcpOnline_ ? colEmerald : colTextMut, 12);
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        }

        // --- 3B. Left Collapsible Resizable Dock (工程代码 or 载具大纲) ---
        if (leftActTab == 1 && leftDockW > 40.0f && activeWsProj) {
            ImGui::SetNextWindowPos(ImVec2(actW, topBarH), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(leftDockW, bodyH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);

            if (ImGui::Begin("##plan2_left_dock", nullptr, dockWinFlags)) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                const float treeW = std::round(std::min(188.0f * s, leftDockW * 0.38f));
                const float edX = actW + treeW;
                const float edW = std::max(80.0f, leftDockW - treeW);
                const float hdrH = std::round(32.0f * s);
                const float bodyHLine = calcTierText(FontTier::Body, s, "A").y;
                const float microH = calcTierText(FontTier::Micro, s, "A").y;

                // Backgrounds + crisp obsidian hairlines
                dl->AddRectFilled(ImVec2(actW, topBarH), ImVec2(actW + treeW, disp.y), colDockBg);
                dl->AddRectFilled(ImVec2(edX, topBarH), ImVec2(actW + leftDockW, disp.y), colEditorBg);
                dl->AddLine(ImVec2(edX, topBarH), ImVec2(edX, disp.y), colDivider, 1.0f);

                // -- Left Sub-Column: Multi-File Directory Tree --
                dl->AddRectFilled(ImVec2(actW, topBarH), ImVec2(edX, topBarH + hdrH), colSubHdrBg);
                dl->AddLine(ImVec2(actW, topBarH + hdrH), ImVec2(edX, topBarH + hdrH), colDivider, 1.0f);
                {
                    const std::string dirHdr = activeWsProj->id + "/";
                    drawTierText(dl, FontTier::Micro, s,
                                 ImVec2(actW + 10.0f * s, topBarH + (hdrH - microH) * 0.5f),
                                 colTextChip,
                                 truncateUtf8(FontTier::Micro, s, dirHdr, std::max(40.0f, treeW - 38.0f * s)).c_str());

                    const float pBtn = std::round(24.0f * s);
                    const float pX = edX - pBtn - 5.0f * s;
                    const float pY = topBarH + (hdrH - pBtn) * 0.5f;
                    ImGui::SetCursorScreenPos(ImVec2(pX, pY));
                    const bool clicked = ImGui::InvisibleButton("##p2_tree_new_file", ImVec2(pBtn, pBtn));
                    const bool hov = ImGui::IsItemHovered();
                    if (hov) {
                        dl->AddRectFilled(ImVec2(pX, pY), ImVec2(pX + pBtn, pY + pBtn), colChipHover, 5.0f * s);
                        ImGui::SetTooltip("新建文件");
                    }
                    drawPlusGlyph(dl, pX + pBtn * 0.5f, pY + pBtn * 0.5f, 4.2f * s, hov ? colTextPri : colTextSec, s);
                    if (clicked) {
                        newFilePathBuf_[0] = '\0';
                        newFileError_.clear();
                        newFileModalOpen_ = true;
                        newFileFocusInput_ = true;
                    }
                }

                const float extFooterH = std::round(38.0f * s);
                const float treeScrollH = std::max(40.0f, bodyH - hdrH - extFooterH);
                ImGui::SetCursorScreenPos(ImVec2(actW, topBarH + hdrH));
                ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
                if (ImGui::BeginChild("##p2_file_tree", ImVec2(treeW - 1.0f, treeScrollH), false)) {
                    ImDrawList* tdl = ImGui::GetWindowDrawList();
                    const float tcW = std::max(60.0f, ImGui::GetContentRegionAvail().x - 8.0f * s);
                    const std::string entryName = resolveEntryFileName(*activeWsProj);
                    const std::string curFile = activeOpenFilePath();
                    const auto allFiles = sortedProjectFileList(*activeWsProj);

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
                            tdl->AddRectFilled(ImVec2(rx0, pos.y), ImVec2(rx0 + rw, pos.y + rowH), colPillActBg, 5.0f * s);
                            tdl->AddRectFilled(ImVec2(rx0, pos.y + 4.0f * s), ImVec2(rx0 + 2.2f * s, pos.y + rowH - 4.0f * s),
                                               colAccentSky, 1.0f * s);
                        } else if (rowHov) {
                            tdl->AddRectFilled(ImVec2(rx0, pos.y), ImVec2(rx0 + rw, pos.y + rowH), colCardHover, 5.0f * s);
                        }

                        const bool isJson = (fullPath.size() >= 5u && fullPath.compare(fullPath.size() - 5u, 5u, ".json") == 0);
                        const bool isPy   = (fullPath.size() >= 3u && fullPath.compare(fullPath.size() - 3u, 3u, ".py") == 0);
                        const char* extTag = isJson ? "{}" : (isPy ? "py" : "tx");
                        const ImU32 extCol = isJson ? colAmber : (isPy ? colAccentSky : colTextMut);
                        drawTierText(tdl, FontTier::Micro, s,
                                     ImVec2(rx0 + 7.0f * s, pos.y + (rowH - microH) * 0.5f),
                                     extCol, extTag);
                        const float nameX = rx0 + 26.0f * s;
                        const float nameMaxW = std::max(24.0f, (rx0 + rw - (canDelete ? delSz + 6.0f * s : 6.0f * s)) - nameX);
                        drawTierText(tdl, FontTier::Body, s,
                                     ImVec2(nameX, pos.y + (rowH - bodyHLine) * 0.5f),
                                     isAct ? colTextPri : (rowHov ? colTextChip : colTextSec),
                                     truncateUtf8(FontTier::Body, s, displayName, nameMaxW).c_str());

                        if (canDelete && rowHov) {
                            drawCrossIcon(tdl, rx0 + rw - delSz * 0.5f - 2.0f * s, pos.y + rowH * 0.5f, 3.4f * s,
                                          delHov ? colRose : colTextMut, s * 0.85f);
                        }

                        if (delClicked) {
                            WorkbenchAction act{};
                            act.kind = WorkbenchAction::Kind::DeleteProjectFile;
                            act.scenarioId = activeWsProj->id;
                            act.relFilePath = fullPath;
                            queueAction(std::move(act));
                        } else if (rowClicked) {
                            loadProjectFileIntoEditor(activeWsProj, fullPath, true);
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
                        drawFolderChevronDown(tdl, dp.x + 11.0f * s, dp.y + bodyHLine * 0.5f, 3.4f * s, colTextMut);
                        const std::string dLbl = dirName + "/";
                        drawTierText(tdl, FontTier::Body, s, ImVec2(dp.x + 19.0f * s, dp.y), colTextSec,
                                     truncateUtf8(FontTier::Body, s, dLbl, std::max(24.0f, tcW - 20.0f * s)).c_str());
                        ImGui::Dummy(ImVec2(tcW, bodyHLine + 3.0f * s));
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
                    std::snprintf(runTreeHdr, sizeof runTreeHdr, "runs/ (%zu)", activeWsProj->derivedRuns.size());
                    const ImVec2 rhp = ImGui::GetCursorScreenPos();
                    drawTierText(tdl, FontTier::Micro, s, ImVec2(rhp.x + 8.0f * s, rhp.y), colTextMut, runTreeHdr);
                    ImGui::Dummy(ImVec2(tcW, microH + 4.0f * s));

                    if (activeWsProj->derivedRuns.empty()) {
                        const ImVec2 ep = ImGui::GetCursorScreenPos();
                        drawTierText(tdl, FontTier::Micro, s, ImVec2(ep.x + 14.0f * s, ep.y), colTextMut, "空");
                        ImGui::Dummy(ImVec2(tcW, microH + 2.0f * s));
                    } else {
                        for (const auto& run : activeWsProj->derivedRuns) {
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
                                act.scenarioId = activeWsProj->id;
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

                // Bottom ↗ 外部编辑器 button
                const float extY = disp.y - extFooterH;
                dl->AddLine(ImVec2(actW, extY), ImVec2(edX, extY), colDivider, 1.0f);
                {
                    const float pad = 5.0f * s;
                    const ImVec2 eLo(actW + pad, extY + pad);
                    const ImVec2 eHi(edX - pad, disp.y - pad);
                    ImGui::SetCursorScreenPos(eLo);
                    const bool clicked = ImGui::InvisibleButton("##p2_tree_ext", ImVec2(eHi.x - eLo.x, eHi.y - eLo.y));
                    const bool hov = ImGui::IsItemHovered();
                    dl->AddRectFilled(eLo, eHi, hov ? colChipHover : colChipBg, 6.0f * s);
                    dl->AddRect(eLo, eHi, hov ? colDividerStr : colChipBdr, 6.0f * s, 1.0f, ImDrawFlags_None);
                    const ImVec2 eSz = calcTierText(FontTier::Body, s, "外部编辑器");
                    const float totW = 14.0f * s + eSz.x;
                    const float sx = eLo.x + std::max(4.0f * s, ((eHi.x - eLo.x) - totW) * 0.5f);
                    drawExternalArrowIcon(dl, sx + 4.5f * s, (eLo.y + eHi.y) * 0.5f, 4.4f * s,
                                          hov ? colTextPri : colTextChip, s);
                    drawTierText(dl, FontTier::Body, s,
                                 ImVec2(sx + 14.0f * s, (eLo.y + eHi.y - eSz.y) * 0.5f),
                                 hov ? colTextPri : colTextChip, "外部编辑器");
                    if (clicked) {
                        WorkbenchAction act{};
                        act.kind = WorkbenchAction::Kind::OpenProjectExternalDir;
                        act.scenarioId = activeWsProj->id;
                        queueAction(std::move(act));
                    }
                }

                // -- Right Sub-Column: Multi-Tab Syntax-Highlighted Code Editor --
                dl->AddRectFilled(ImVec2(edX + 1.0f, topBarH), ImVec2(actW + leftDockW, topBarH + hdrH), colSubHdrBg);
                dl->AddLine(ImVec2(edX, topBarH + hdrH), ImVec2(actW + leftDockW, topBarH + hdrH), colDivider, 1.0f);

                const std::string curFile = activeOpenFilePath();
                auto& openFiles = openFileTabsByScenario_[activeWsProj->id];
                if (openFiles.empty()) openFiles.push_back(curFile);
                if (std::find(openFiles.begin(), openFiles.end(), curFile) == openFiles.end()) {
                    openFiles.push_back(curFile);
                }

                // Save & Reload CTA on right of editor tab bar (subtle slate-sky pill)
                const ImVec2 srSz = calcTierText(FontTier::Micro, s, "保存重载");
                const float saveBtnW = std::round(std::max(72.0f * s, srSz.x + 18.0f * s));
                const float saveBtnH = std::round(24.0f * s);
                const float saveBtnX = actW + leftDockW - saveBtnW - 6.0f * s;
                const float saveBtnY = topBarH + (hdrH - saveBtnH) * 0.5f;
                ImGui::SetCursorScreenPos(ImVec2(saveBtnX, saveBtnY));
                const bool saveRelClicked = ImGui::InvisibleButton("##p2_save_reload", ImVec2(saveBtnW, saveBtnH));
                const bool saveRelHov = ImGui::IsItemHovered();
                dl->AddRectFilled(ImVec2(saveBtnX, saveBtnY), ImVec2(saveBtnX + saveBtnW, saveBtnY + saveBtnH),
                                  saveRelHov ? colPillActHov : colPillActBg, 5.0f * s);
                dl->AddRect(ImVec2(saveBtnX, saveBtnY), ImVec2(saveBtnX + saveBtnW, saveBtnY + saveBtnH),
                            colPillActBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                drawTierText(dl, FontTier::Micro, s,
                             ImVec2(saveBtnX + (saveBtnW - srSz.x) * 0.5f, saveBtnY + (saveBtnH - srSz.y) * 0.5f),
                             colPillActTxt, "保存重载");
                if (saveRelClicked) {
                    triggerSaveFile(activeWsProj, true);
                }

                // Ctrl+S saves current file cleanly
                if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false)) {
                    triggerSaveFile(activeWsProj, false);
                }

                // Open file tabs
                float ftx = edX + 6.0f * s;
                const float ftxLimit = saveBtnX - 8.0f * s;
                std::string closeFileTarget;
                for (std::size_t fi = 0; fi < openFiles.size(); ++fi) {
                    const std::string& fn = openFiles[fi];
                    const bool isCur = (fn == curFile);
                    const bool isDirtyTab = (isCur && editorDirty_) ||
                                            unsavedFileBuffers_.count(unsavedBufferKey(activeWsProj->id, fn)) > 0u;
                    const std::string tabLabel = isDirtyTab ? (fn + " *") : fn;
                    const ImVec2 fSz = calcTierText(FontTier::Micro, s, tabLabel.c_str());
                    const bool showX = (openFiles.size() > 1u);
                    const float xBtnW = showX ? std::round(15.0f * s) : 0.0f;
                    const float tabW = std::round(fSz.x + 16.0f * s + xBtnW);
                    if (ftx + tabW > ftxLimit) break;

                    const float fty = topBarH + std::round(4.0f * s);
                    const float fth = hdrH - std::round(8.0f * s);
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
                        dl->AddRectFilled(ImVec2(ftx, fty), ImVec2(ftx + tabW, fty + fth), colCardHover, 5.0f * s);
                        dl->AddRect(ImVec2(ftx, fty), ImVec2(ftx + tabW, fty + fth), colDividerStr, 5.0f * s, 1.0f, ImDrawFlags_None);
                    } else if (tHov) {
                        dl->AddRectFilled(ImVec2(ftx, fty), ImVec2(ftx + tabW, fty + fth), colChipBg, 5.0f * s);
                    }
                    drawTierText(dl, FontTier::Micro, s, ImVec2(ftx + 8.0f * s, fty + (fth - fSz.y) * 0.5f),
                                 isCur ? colTextPri : (tHov ? colTextChip : colTextMut), tabLabel.c_str());
                    if (showX) {
                        drawCrossIcon(dl, ftx + tabW - xBtnW * 0.5f - 3.0f * s, fty + fth * 0.5f, 3.2f * s,
                                      xHov ? colTextPri : colTextMut, s * 0.8f);
                    }

                    if (xClicked) {
                        closeFileTarget = fn;
                    } else if (tClicked && !isCur) {
                        loadProjectFileIntoEditor(activeWsProj, fn, true);
                    }

                    ImGui::PopID();
                    ftx += tabW + 4.0f * s;
                }
                if (!closeFileTarget.empty() && openFiles.size() > 1u) {
                    openFiles.erase(std::remove(openFiles.begin(), openFiles.end(), closeFileTarget), openFiles.end());
                    if (curFile == closeFileTarget && !openFiles.empty()) {
                        loadProjectFileIntoEditor(activeWsProj, openFiles.back(), false);
                    }
                }

                // Code Editor Body with synced line-number gutter, VS Code Dark+ syntax highlighting & compact status bar
                const float statusH = std::round(26.0f * s);
                const float conH = (consoleExpanded_ && !consoleOutput_.empty()) ? std::round(96.0f * s) : 0.0f;
                const float codeTopY = topBarH + hdrH + 1.0f;
                const float codeH = std::max(80.0f * s, disp.y - codeTopY - statusH - conH);
                const float gutterW = std::round(44.0f * s);
                const float inputW = std::max(60.0f, edW - gutterW - 1.0f);

                const ImVec2 edLo(edX + 1.0f, codeTopY);
                const ImVec2 edHi(actW + leftDockW, codeTopY + codeH);
                dl->AddRectFilled(edLo, ImVec2(edLo.x + gutterW, edHi.y), colGutterBg);
                dl->AddRectFilled(ImVec2(edLo.x + gutterW, edLo.y), edHi, colEditorBg);
                dl->AddLine(ImVec2(edLo.x + gutterW, edLo.y), ImVec2(edLo.x + gutterW, edHi.y), colDivider, 1.0f);

                const bool pushedCode = gProductFonts.loaded && isFontValidForActiveAtlas(gProductFonts.code);
                if (pushedCode) ImGui::PushFont(gProductFonts.code);

                const float codePadX = std::round(10.0f * s);
                const float codePadY = std::round(8.0f * s);
                const float codeLineH = ImGui::GetTextLineHeight();
                float edScrollY = 0.0f;

                // Precompute line start byte offsets once for both syntax rendering and synced gutter.
                std::vector<std::size_t> lineStarts;
                lineStarts.reserve(128u);
                lineStarts.push_back(0u);
                for (std::size_t bi = 0; bi < editorBuffer_.size(); ++bi) {
                    if (editorBuffer_[bi] == '\n') lineStarts.push_back(bi + 1u);
                }

                ImGui::SetCursorScreenPos(ImVec2(edLo.x + gutterW + 1.0f, edLo.y));
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                if (ImGui::BeginChild("##p2_code_host", ImVec2(inputW, codeH), false,
                                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
                    ImDrawList* hostDl = ImGui::GetWindowDrawList();
                    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(codePadX, codePadY));
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
                    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
                    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
                    ImGui::PushStyleColor(ImGuiCol_TextSelectedBg,
                                          tint(56.0f / 255.0f, 189.0f / 255.0f, 248.0f / 255.0f, 70.0f / 255.0f));
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarBg, bgBaseV4);
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrab, tint(31.0f / 255.0f, 45.0f / 255.0f, 66.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrabHovered, tint(45.0f / 255.0f, 66.0f / 255.0f, 96.0f / 255.0f, 1.0f));
                    ImGui::PushStyleColor(ImGuiCol_ScrollbarGrabActive, tint(56.0f / 255.0f, 189.0f / 255.0f, 248.0f / 255.0f, 1.0f));

                    if (editorBuffer_.capacity() < 512u) editorBuffer_.reserve(512u);
                    CodeEditorCallbackCtx cbCtx{&editorBuffer_, &editorCursorLine_, &editorCursorCol_, &editorCursorBytePos_};
                    const ImGuiInputTextFlags edFlags = ImGuiInputTextFlags_AllowTabInput |
                                                        ImGuiInputTextFlags_CallbackResize |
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
                        // Refresh line starts immediately after edit so syntax overlay matches this frame's edit!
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
                    float edScrollX = 0.0f;
                    if (innerChild) {
                        edScrollY = innerChild->Scroll.y;
                        edScrollX = innerChild->Scroll.x;
                    }
                    if (inputState && inputState->Scroll.x > edScrollX) {
                        edScrollX = inputState->Scroll.x;
                    }

                    const ImVec2 codeViewLo(edLo.x + gutterW + 1.0f, edLo.y);
                    const float clipR = (innerChild && innerChild->InnerClipRect.Max.x > codeViewLo.x + 1.0f)
                                            ? innerChild->InnerClipRect.Max.x
                                            : edHi.x;
                    const float clipB = (innerChild && innerChild->InnerClipRect.Max.y > codeViewLo.y + 1.0f)
                                            ? innerChild->InnerClipRect.Max.y
                                            : edHi.y;
                    const ImVec2 codeViewHi(clipR, clipB);

                    // Active-line highlight strip (#121a29) drawn on hostDl strictly BEHIND innerChild's selection & text!
                    const int curLineIdx = std::clamp(editorCursorLine_ - 1, 0, std::max(0, static_cast<int>(lineStarts.size()) - 1));
                    const float curLineY = edLo.y + codePadY + static_cast<float>(curLineIdx) * codeLineH - edScrollY;
                    if (curLineY + codeLineH >= codeViewLo.y && curLineY <= codeViewHi.y) {
                        hostDl->PushClipRect(codeViewLo, codeViewHi, true);
                        hostDl->AddRectFilled(ImVec2(codeViewLo.x, curLineY),
                                              ImVec2(codeViewHi.x, curLineY + codeLineH),
                                              colActiveLnBg);
                        hostDl->PopClipRect();
                    }

                    // Visible-lines-only syntax-highlighted text & blinking #38bdf8 caret on innerChild->DrawList
                    // (strictly ON TOP of selection highlight and clipped inside InnerClipRect so scrollbars stay clear!)
                    ImDrawList* synDl = (innerChild && innerChild->DrawList && innerChild->WasActive)
                                            ? innerChild->DrawList
                                            : hostDl;
                    ImFont* cFont = ImGui::GetFont();
                    const float cPx = ImGui::GetFontSize();
                    const int numLinesNow = static_cast<int>(lineStarts.size());
                    const int firstVis = std::max(0, static_cast<int>(std::floor((edScrollY - codePadY) / std::max(1.0f, codeLineH))));
                    const int lastVis = std::min(numLinesNow - 1,
                                                 static_cast<int>(std::ceil((edScrollY + codeH) / std::max(1.0f, codeLineH))) + 1);
                    const CodeSyntaxLang synLang = detectCodeSyntaxLang(curFile);
                    char inTriple = (synLang == CodeSyntaxLang::Python && firstVis > 0 && firstVis < numLinesNow)
                                        ? scanPythonTripleQuoteStateUpTo(editorBuffer_, lineStarts[static_cast<std::size_t>(firstVis)])
                                        : 0;

                    std::vector<CodeTokenSpan> spans;
                    spans.reserve(24u);
                    const char* bufPtr = editorBuffer_.data();

                    synDl->PushClipRect(codeViewLo, codeViewHi, false);
                    for (int ln = firstVis; ln <= lastVis; ++ln) {
                        const std::size_t lStart = lineStarts[static_cast<std::size_t>(ln)];
                        std::size_t lEnd = (ln + 1 < numLinesNow)
                                               ? (lineStarts[static_cast<std::size_t>(ln + 1)] - 1u)
                                               : editorBuffer_.size();
                        if (lEnd > lStart && editorBuffer_[lEnd - 1u] == '\r') --lEnd;
                        if (lEnd <= lStart) continue;

                        tokenizeCodeLine(editorBuffer_, lStart, lEnd, synLang, inTriple, spans);
                        const float ly = edLo.y + codePadY + static_cast<float>(ln) * codeLineH - edScrollY;
                        const float lineOriginX = codeViewLo.x + codePadX - edScrollX;
                        const bool usePrefixMeasure = ((lEnd - lStart) <= 512u);
                        float runningX = lineOriginX;

                        for (const auto& sp : spans) {
                            float spanX = runningX;
                            if (usePrefixMeasure) {
                                spanX = lineOriginX + ((sp.start > lStart)
                                                           ? cFont->CalcTextSizeA(cPx, FLT_MAX, 0.0f,
                                                                                  bufPtr + lStart, bufPtr + sp.start).x
                                                           : 0.0f);
                            }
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

                    // Crisp blinking 1.8px #38bdf8 caret at exact UTF-8 byte offset when focused!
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
                            const std::size_t caretByte = std::clamp(
                                static_cast<std::size_t>(std::max(0, editorCursorBytePos_)), lStart, lEnd);
                            const float caretOffX = (caretByte > lStart)
                                                        ? cFont->CalcTextSizeA(cPx, FLT_MAX, 0.0f,
                                                                               bufPtr + lStart, bufPtr + caretByte).x
                                                        : 0.0f;
                            const float caretX = std::round(codeViewLo.x + codePadX - edScrollX + caretOffX);
                            const float caretY = edLo.y + codePadY + static_cast<float>(cLn) * codeLineH - edScrollY;
                            const float caretW = std::max(1.8f, 1.8f * std::min(s, 1.35f));
                            synDl->AddRectFilled(ImVec2(caretX, caretY + 1.0f),
                                                 ImVec2(caretX + caretW, caretY + codeLineH - 1.0f),
                                                 colAccentSky);
                        }
                    }
                    synDl->PopClipRect();

                    ImGui::PopStyleColor(7);
                    ImGui::PopStyleVar(3);
                }
                ImGui::EndChild();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(1);

                // Pixel-synced line-number gutter
                const int finalTotalLines = std::max(1, static_cast<int>(lineStarts.size()));
                {
                    ImFont* gFont = ImGui::GetFont();
                    const float gPx = ImGui::GetFontSize();
                    dl->PushClipRect(edLo, ImVec2(edLo.x + gutterW - 1.0f, edHi.y), true);
                    const int firstVis = std::max(0, static_cast<int>(std::floor((edScrollY - codePadY) / std::max(1.0f, codeLineH))));
                    const int lastVis = std::min(finalTotalLines - 1,
                                                 static_cast<int>(std::ceil((edScrollY + codeH) / std::max(1.0f, codeLineH))) + 1);
                    for (int ln = firstVis; ln <= lastVis; ++ln) {
                        const float ly = edLo.y + codePadY + static_cast<float>(ln) * codeLineH - edScrollY;
                        char numBuf[16];
                        std::snprintf(numBuf, sizeof numBuf, "%d", ln + 1);
                        const ImVec2 nSz = gFont->CalcTextSizeA(gPx, FLT_MAX, 0.0f, numBuf);
                        const bool isCurLn = (ln + 1 == editorCursorLine_);
                        if (isCurLn) {
                            dl->AddRectFilled(ImVec2(edLo.x, ly), ImVec2(edLo.x + gutterW - 1.0f, ly + codeLineH),
                                              colActiveLnBg);
                        }
                        dl->AddText(gFont, gPx, ImVec2(edLo.x + gutterW - 9.0f * s - nSz.x, ly),
                                    isCurLn ? colAccentSky : colTextMut, numBuf);
                    }
                    dl->PopClipRect();
                }
                if (pushedCode) ImGui::PopFont();

                // Slim editor status strip
                const float stY = edHi.y;
                dl->AddRectFilled(ImVec2(edX + 1.0f, stY), ImVec2(actW + leftDockW, stY + statusH), colSubHdrBg);
                dl->AddLine(ImVec2(edX + 1.0f, stY), ImVec2(actW + leftDockW, stY), colDivider, 1.0f);
                char stBuf[96];
                std::snprintf(stBuf, sizeof stBuf, "第 %d 行, 第 %d 列 · 共 %d 行 · UTF-8",
                              editorCursorLine_, editorCursorCol_, finalTotalLines);
                drawTierText(dl, FontTier::Micro, s, ImVec2(edX + 10.0f * s, stY + (statusH - microH) * 0.5f),
                             colTextMut, stBuf);

                // Optional syntax / console toggle on right of status strip
                float stRightX = actW + leftDockW - 10.0f * s;
                if (!consoleOutput_.empty()) {
                    const char* conLbl = consoleExpanded_ ? "控制台 ▼" : "控制台 ▲";
                    const ImVec2 cSz = calcTierText(FontTier::Micro, s, conLbl);
                    const float cw = cSz.x + 12.0f * s;
                    stRightX -= cw;
                    ImGui::SetCursorScreenPos(ImVec2(stRightX, stY + 1.0f));
                    if (ImGui::InvisibleButton("##p2_con_tog", ImVec2(cw, statusH - 2.0f))) {
                        consoleExpanded_ = !consoleExpanded_;
                    }
                    drawTierText(dl, FontTier::Micro, s, ImVec2(stRightX + 6.0f * s, stY + (statusH - microH) * 0.5f),
                                 consoleIsError_ ? colRose : colTextSec, conLbl);
                    stRightX -= 10.0f * s;
                }
                const bool isPyFile = (curFile.size() >= 3u && curFile.compare(curFile.size() - 3u, 3u, ".py") == 0);
                if (isPyFile) {
                    std::string synMsg;
                    const bool synOk = quickCheckPythonSyntax(editorBuffer_, synMsg);
                    const char* synLbl = synOk ? "语法通过" : "语法错误";
                    const ImVec2 sSz = calcTierText(FontTier::Micro, s, synLbl);
                    if (stRightX - sSz.x > edX + 180.0f * s) {
                        drawTierText(dl, FontTier::Micro, s, ImVec2(stRightX - sSz.x, stY + (statusH - microH) * 0.5f),
                                     synOk ? colEmerald : colRose, synLbl);
                    }
                }

                // Collapsible console drawer (only visible when expanded & non-empty)
                if (conH > 1.0f) {
                    const float conY = stY + statusH;
                    dl->AddRectFilled(ImVec2(edX + 1.0f, conY), ImVec2(actW + leftDockW, disp.y), colGutterBg);
                    dl->AddLine(ImVec2(edX + 1.0f, conY), ImVec2(actW + leftDockW, conY), colDivider, 1.0f);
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
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        } else if (leftActTab == 2 && leftDockW > 40.0f) {
            // Left Vehicle Outline Dock
            ImGui::SetNextWindowPos(ImVec2(actW, topBarH), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(leftDockW, bodyH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);
            if (ImGui::Begin("##plan2_left_dock", nullptr, dockWinFlags)) {
                ImDrawList* dl = ImGui::GetWindowDrawList();
                const float hdrH = std::round(32.0f * s);
                const float microH = calcTierText(FontTier::Micro, s, "A").y;
                dl->AddRectFilled(ImVec2(actW, topBarH), ImVec2(actW + leftDockW, disp.y), colDockBg);
                dl->AddRectFilled(ImVec2(actW, topBarH), ImVec2(actW + leftDockW, topBarH + hdrH), colSubHdrBg);
                dl->AddLine(ImVec2(actW, topBarH + hdrH), ImVec2(actW + leftDockW, topBarH + hdrH), colDivider, 1.0f);
                dl->AddLine(ImVec2(actW + leftDockW - 0.5f, topBarH), ImVec2(actW + leftDockW - 0.5f, disp.y), colDivider, 1.0f);
                char hdr[48];
                std::snprintf(hdr, sizeof hdr, "场景载具 (%zu)", vehicleRoster_.size());
                drawTierText(dl, FontTier::Micro, s, ImVec2(actW + 10.0f * s, topBarH + (hdrH - microH) * 0.5f), colTextPri, hdr);

                ImGui::SetCursorScreenPos(ImVec2(actW, topBarH + hdrH + 1.0f));
                if (ImGui::BeginChild("##p2_outline_scroll", ImVec2(leftDockW - 1.0f, std::max(24.0f, bodyH - hdrH - 1.0f)), false)) {
                    drawRosterTableBody("##p2_outline_tbl", true);
                }
                ImGui::EndChild();
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        }

        // --- 3C. Draggable 5px Vertical Splitter (only when left code dock open) ---
        if (leftActTab == 1 && splitterW > 0.0f) {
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

        // --- 3D. Bottom Collapsible Fixed Tray (between Left Dock & Right Dock) ---
        if (bottomOpen && bottomH > 32.0f && vpRight > vpLeft + 40.0f) {
            const float trayW = vpRight - vpLeft;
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
                dl->AddLine(ImVec2(vpLeft, vpBottom + 0.5f), ImVec2(vpRight, vpBottom + 0.5f), colDividerStr, 1.0f);
                dl->AddLine(ImVec2(vpLeft, vpBottom + bottomTabH), ImVec2(vpRight, vpBottom + bottomTabH), colDivider, 1.0f);

                const int curBTab = std::clamp(controls_->bottomTrayTab.load(std::memory_order_relaxed), 0, 1);
                const std::size_t runCnt = activeWsProj ? activeWsProj->derivedRuns.size() : 0u;
                char tab0Lbl[48], tab1Lbl[48];
                std::snprintf(tab0Lbl, sizeof tab0Lbl, "载具列表 (%zu)", vehicleRoster_.size());
                std::snprintf(tab1Lbl, sizeof tab1Lbl, "回放记录 (%zu)", runCnt);
                const char* bLabels[2] = {tab0Lbl, tab1Lbl};

                float bx = vpLeft + 10.0f * s;
                const float bBtnH = std::round(24.0f * s);
                const float bBtnY = vpBottom + (bottomTabH - bBtnH) * 0.5f;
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
                ImGui::SetCursorScreenPos(ImVec2(closeX, closeY));
                const bool closeClicked = ImGui::InvisibleButton("##p2_bottom_close", ImVec2(closeSz, closeSz));
                const bool closeHov = ImGui::IsItemHovered();
                if (closeHov) dl->AddRectFilled(ImVec2(closeX, closeY), ImVec2(closeX + closeSz, closeY + closeSz), colChipHover, 5.0f * s);
                drawCrossIcon(dl, closeX + closeSz * 0.5f, closeY + closeSz * 0.5f, 4.0f * s,
                              closeHov ? colTextPri : colTextMut, s);
                if (closeClicked) controls_->bottomTrayOpen.store(false, std::memory_order_relaxed);

                // Bottom tray content
                ImGui::SetCursorScreenPos(ImVec2(vpLeft, vpBottom + bottomTabH + 1.0f));
                if (ImGui::BeginChild("##p2_bottom_body",
                                      ImVec2(trayW, std::max(24.0f, bottomH - bottomTabH - 1.0f)), false)) {
                    if (curBTab == 0) {
                        drawRosterTableBody("##p2_bottom_roster_tbl", false);
                    } else {
                        ImDrawList* bdl = ImGui::GetWindowDrawList();
                        if (!activeWsProj || activeWsProj->derivedRuns.empty()) {
                            const ImVec2 cp = ImGui::GetCursorScreenPos();
                            drawTierText(bdl, FontTier::Body, s, ImVec2(cp.x + 14.0f * s, cp.y + 14.0f * s),
                                         colTextMut, "暂无回放记录");
                        } else {
                            const float pad = std::round(12.0f * s);
                            const float availW = std::max(140.0f, ImGui::GetContentRegionAvail().x - pad * 2.0f);
                            const int cols = std::clamp(static_cast<int>(availW / (260.0f * s)), 1, 3);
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
            }
            ImGui::End();
            ImGui::PopStyleColor(1);
            ImGui::PopStyleVar(3);
        }

        // --- 3E. Right Collapsible Fixed Avionics Dock Chrome ---
        if (rightOpen && rightW > 40.0f) {
            // Paint solid right-rail backdrop + 1px left border + 1px horizontal divider on BackgroundDrawList
            // so AvionicsMfdGui and MissionGui dock seamlessly into the two slots with zero overlap.
            ImDrawList* bg = ImGui::GetBackgroundDrawList();
            bg->AddRectFilled(ImVec2(vpRight, topBarH), ImVec2(disp.x, disp.y), colDockBg);
            bg->AddLine(ImVec2(vpRight + 0.5f, topBarH), ImVec2(vpRight + 0.5f, disp.y), colDivider, 1.0f);
            bg->AddLine(ImVec2(vpRight, splitY + 0.5f), ImVec2(disp.x, splitY + 0.5f), colDividerStr, 1.0f);

            auto drawSlotTabBar = [&](const char* winId, float y0, int count, const char* const* labels,
                                      std::atomic<int>& tabAtomic) {
                ImGui::SetNextWindowPos(ImVec2(vpRight + 1.0f, y0), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(rightW - 1.0f, slotTabH), ImGuiCond_Always);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
                ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
                ImGui::PushStyleColor(ImGuiCol_WindowBg, bgSubHdrV4);
                if (ImGui::Begin(winId, nullptr, dockWinFlags)) {
                    ImDrawList* dl = ImGui::GetWindowDrawList();
                    dl->AddRectFilled(ImVec2(vpRight + 1.0f, y0), ImVec2(disp.x, y0 + slotTabH), colSubHdrBg);
                    dl->AddLine(ImVec2(vpRight + 1.0f, y0 + slotTabH - 0.5f), ImVec2(disp.x, y0 + slotTabH - 0.5f), colDivider, 1.0f);

                    const int cur = std::clamp(tabAtomic.load(std::memory_order_relaxed), 0, count - 1);
                    float tx = vpRight + 10.0f * s;
                    const float btnH = std::round(24.0f * s);
                    const float btnY = y0 + (slotTabH - btnH) * 0.5f;
                    for (int i = 0; i < count; ++i) {
                        const bool on = (cur == i);
                        const ImVec2 lSz = calcTierText(FontTier::Micro, s, labels[i]);
                        const float bw = std::round(lSz.x + 16.0f * s);
                        ImGui::SetCursorScreenPos(ImVec2(tx, btnY));
                        char bid[32];
                        std::snprintf(bid, sizeof bid, "##p2_stab_%d", i);
                        const bool clicked = ImGui::InvisibleButton(bid, ImVec2(bw, btnH));
                        const bool hov = ImGui::IsItemHovered();
                        if (on) {
                            dl->AddRectFilled(ImVec2(tx, btnY), ImVec2(tx + bw, btnY + btnH), colPillActBg, 5.0f * s);
                            dl->AddRect(ImVec2(tx, btnY), ImVec2(tx + bw, btnY + btnH), colPillActBdr, 5.0f * s, 1.0f, ImDrawFlags_None);
                        } else if (hov) {
                            dl->AddRectFilled(ImVec2(tx, btnY), ImVec2(tx + bw, btnY + btnH), colChipBg, 5.0f * s);
                        }
                        drawTierText(dl, FontTier::Micro, s, ImVec2(tx + 8.0f * s, btnY + (btnH - lSz.y) * 0.5f),
                                     on ? colPillActTxt : (hov ? colTextPri : colTextSec), labels[i]);
                        if (clicked) tabAtomic.store(i, std::memory_order_relaxed);
                        tx += bw + 5.0f * s;
                    }
                }
                ImGui::End();
                ImGui::PopStyleColor(1);
                ImGui::PopStyleVar(3);
            };

            static constexpr const char* kTopTabs[3] = {"HSD 态势", "机载雷达", "R-D 谱"};
            static constexpr const char* kBotTabs[2] = {"360° RWR", "飞控 PFD"};
            drawSlotTabBar("##plan2_rtop_bar", topBarH, 3, kTopTabs, controls_->rightTopPanelTab);
            drawSlotTabBar("##plan2_rbot_bar", splitY + 1.0f, 2, kBotTabs, controls_->rightBotPanelTab);
        }

        // --- 3F. Center 3-D Viewport Minimal Overlays (WGS-84 coord line & Replay scrubber pill) ---
        if (controls_->emptyEarthActive.load(std::memory_order_relaxed)) {
            const std::string coordLine = formatEarthCoordLine(
                controls_->eyeLatDeg.load(std::memory_order_relaxed),
                controls_->eyeLonDeg.load(std::memory_order_relaxed),
                controls_->eyeAltM.load(std::memory_order_relaxed));
            const ImVec2 cSz = calcTierText(FontTier::Micro, s, coordLine.c_str());
            drawTierText(ImGui::GetBackgroundDrawList(), FontTier::Micro, s,
                         ImVec2(vpLeft + 14.0f * s, vpBottom - cSz.y - 10.0f * s),
                         colTextSec, coordLine.c_str());
        }

        if (isReplayNow && vpRight - vpLeft >= 240.0f * s) {
            const double rStart = controls_->replayStart.load(std::memory_order_relaxed);
            const double rEnd = std::max(rStart + 0.1, controls_->replayEnd.load(std::memory_order_relaxed));
            const double curT = std::clamp(liveSimTimeS_ > 0.0 ? liveSimTimeS_ : controls_->simTime.load(std::memory_order_relaxed), rStart, rEnd);
            const float pillW = std::min(380.0f * s, (vpRight - vpLeft) * 0.88f);
            const float pillH = std::round(34.0f * s);
            const float pillX = std::round((vpLeft + vpRight - pillW) * 0.5f);
            const float pillY = std::round(vpBottom - pillH - 12.0f * s);

            ImGui::SetNextWindowPos(ImVec2(pillX, pillY), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(pillW, pillH), ImGuiCond_Always);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, pillH * 0.5f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f * s, 4.0f * s));
            ImGui::PushStyleColor(ImGuiCol_WindowBg, bgDockV4);
            ImGui::PushStyleColor(ImGuiCol_Border, tint(40.0f / 255.0f, 55.0f / 255.0f, 80.0f / 255.0f, 1.0f));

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
    }

    // =========================================================================
    // 4. MINIMAL MODALS (新建场景 & 新建文件)
    // =========================================================================
    if (newProjModalOpen_) {
        ImGui::GetForegroundDrawList()->AddRectFilled(ImVec2(0.0f, 0.0f), disp, colour(4, 7, 13, 175));
        const float mw = std::round(std::min(390.0f * s, disp.x - 32.0f));
        const float mh = std::round(212.0f * s);
        ImGui::SetNextWindowPos(ImVec2((disp.x - mw) * 0.5f, (disp.y - mh) * 0.5f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(mw, mh), ImGuiCond_Always);
        ImGui::SetNextWindowFocus();
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 10.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(20.0f * s, 18.0f * s));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(17.0f / 255.0f, 23.0f / 255.0f, 34.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(40.0f / 255.0f, 55.0f / 255.0f, 80.0f / 255.0f, 1.0f));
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

    const LiveScenarioItem* newFileProj = (!isListView && !activeWsId.empty()) ? findScenarioById(activeWsId) : nullptr;
    if (newFileModalOpen_ && newFileProj) {
        ImGui::GetForegroundDrawList()->AddRectFilled(ImVec2(0.0f, 0.0f), disp, colour(4, 7, 13, 175));
        const float mw = std::round(std::min(390.0f * s, disp.x - 32.0f));
        const float mh = std::round((newFileError_.empty() ? 168.0f : 192.0f) * s);
        ImGui::SetNextWindowPos(ImVec2((disp.x - mw) * 0.5f, (disp.y - mh) * 0.5f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(mw, mh), ImGuiCond_Always);
        ImGui::SetNextWindowFocus();
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 10.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(20.0f * s, 18.0f * s));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(17.0f / 255.0f, 23.0f / 255.0f, 34.0f / 255.0f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(40.0f / 255.0f, 55.0f / 255.0f, 80.0f / 255.0f, 1.0f));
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
