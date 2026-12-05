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
#include <iterator>
#include <set>
#include <vector>

namespace fsim::ui {

namespace {

// Process-wide product font registry (validated against active ImGui::GetIO().Fonts on every draw).
ProductFonts gProductFonts{};

enum class FontTier : int {
    Title = 0,     ///< 28 px * dpi (bold)
    Header = 1,    ///< 20 px * dpi (bold)
    CardTitle = 2, ///< 17 px * dpi (bold)
    Body = 3,      ///< 14.5 px * dpi (regular)
    Micro = 4,     ///< 12 px * dpi (regular)
    Code = 5,      ///< 14 px * dpi monospace (Consolas + merged CJK)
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
    case FontTier::Code:
        cand = gProductFonts.code ? gProductFonts.code : gProductFonts.body;
        fallbackPx = 14.0f * u;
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
};

int codeEditorInputCallback(ImGuiInputTextCallbackData* data) {
    auto* ctx = static_cast<CodeEditorCallbackCtx*>(data->UserData);
    if (!ctx || !ctx->str) return 0;

    if (data->EventFlag == ImGuiInputTextFlags_CallbackResize) {
        ctx->str->resize(static_cast<std::size_t>(data->BufTextLen));
        data->Buf = ctx->str->data();
    } else if (data->EventFlag == ImGuiInputTextFlags_CallbackAlways) {
        if (ctx->cursorLine && ctx->cursorCol) {
            const int pos = std::clamp(data->CursorPos, 0, data->BufTextLen);
            int line = 1;
            int col = 1;
            for (int i = 0; i < pos; ++i) {
                if (data->Buf[i] == '\n') {
                    ++line;
                    col = 1;
                } else {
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
    return "°±·×≤≥—…→←↗▲▼●○★☆【】（）《》：；，。！？、“”‘’"
           "实时场景工作台物理推演双向同步内置服务在线离线复制地址已复制关闭刷新"
           "实时场景列表搜索新建克隆删除确认取消暂无衍生回放勾选同步生成运行后"
           "计算中源自启动随机种子空每次保存脚本外部编辑器打开修改自动未保存"
           "行数第列共控制台语法校验通过错误未闭合括号字符串检测到缺失"
           "场景重启切回光照海况天气生效写实录制点击展开收起创建目录归档"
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

    // Monospace code font (Consolas for razor-sharp Python ASCII + merged non-ASCII CJK glyphs for Chinese comments)
    const std::filesystem::path consolaPath("C:/Windows/Fonts/consola.ttf");
    if (std::filesystem::is_regular_file(consolaPath, ec)) {
        ImFontConfig monoCfg;
        monoCfg.OversampleH = 2;
        monoCfg.OversampleV = 1;
        monoCfg.PixelSnapH = true;
        out.code = io.Fonts->AddFontFromFileTTF(consolaPath.string().c_str(), std::round(14.0f * dpi),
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
                io.Fonts->AddFontFromFileTTF(regularPath.string().c_str(), std::round(14.0f * dpi),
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
        editorDirty_ = false;
        editorCursorLine_ = 1;
        editorCursorCol_ = 1;
        return;
    }
    selectedScenarioId_ = item->id;
    editorBuffer_ = item->pythonCode;
    loadedEditorCode_ = item->pythonCode;
    editorDirty_ = false;
    editorCursorLine_ = 1;
    editorCursorCol_ = 1;
}

void ScenarioHubGui::queueAction(WorkbenchAction action) const {
    pendingWorkbenchAction_ = std::move(action);
    hasPendingWorkbenchAction_ = true;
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
    if (cleanBase.empty()) cleanBase = "live_scenario";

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
    code += "    \"id\": \"" + id + "\",\n";
    code += "    \"title\": \"" + title + "\",\n";
    code += "    \"description\": \"实时物理推演场景（支持人类与 MCP 随时编辑、重启与录制衍生回放）\",\n";
    code += "    \"tags\": [\"实时计算\", \"自定义\"],\n";
    code += "    \"origin_lat\": 37.62,\n";
    code += "    \"origin_lon\": -122.38,\n";
    code += "    \"local_solar_hour\": 14.2,\n";
    code += "    \"weather\": \"few\",\n";
    code += "    \"sea_state\": 3,\n";
    code += "    \"default_view\": \"realistic\",\n";
    code += "}\n\n";
    code += "def setup(sim):\n";
    code += "    \"\"\"初始化实时仿真实体与闭环任务。\"\"\"\n";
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
    code += "    \"\"\"每步闭环控制与随机扰动钩子（按 sim.seed 可复现）。\"\"\"\n";
    code += "    pass\n";
    return code;
}

void ScenarioHubGui::setScenarios(const std::vector<LiveScenarioItem>& items) {
    liveScenarios_ = items;
    if (liveScenarios_.empty()) {
        selectedScenarioId_.clear();
        loadSelectedCodeIntoEditor(nullptr);
        confirmDeleteId_.clear();
        return;
    }

    const LiveScenarioItem* found = nullptr;
    for (const auto& item : liveScenarios_) {
        if (item.id == selectedScenarioId_) {
            found = &item;
            break;
        }
    }
    if (!found) {
        confirmDeleteId_.clear();
        loadSelectedCodeIntoEditor(&liveScenarios_.front());
        return;
    }

    // Preserve unsaved local edits; otherwise sync disk/MCP updates transparently.
    if (!editorDirty_ && found->pythonCode != loadedEditorCode_) {
        editorBuffer_ = found->pythonCode;
        loadedEditorCode_ = found->pythonCode;
        externalSyncFlag_ = true;
        externalSyncScenarioId_ = found->id;
    }
}

void ScenarioHubGui::updateScenarioCodeExternal(const std::string& id, const std::string& code) {
    for (auto& item : liveScenarios_) {
        if (item.id == id) {
            item.pythonCode = code;
            break;
        }
    }
    if (selectedScenarioId_ == id) {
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
    if (!hasPendingWorkbenchAction_) return false;
    out = std::move(pendingWorkbenchAction_);
    pendingWorkbenchAction_ = WorkbenchAction{};
    hasPendingWorkbenchAction_ = false;
    return true;
}

bool ScenarioHubGui::selectScenarioById(const std::string& id) {
    for (const auto& item : liveScenarios_) {
        if (item.id == id) {
            confirmDeleteId_.clear();
            externalSyncFlag_ = false;
            loadSelectedCodeIntoEditor(&item);
            return true;
        }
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
// Single Unified Split-View Live Scenario Workbench ("实时场景工作台")
// =============================================================================

void ScenarioHubGui::record(vsg::CommandBuffer&) const {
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
        dl->AddRect(lLo, lHi, palette::hairline(255), 9.0f * u, 0, 1.0f);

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
                                 isSel ? ImDrawFlags_RoundCornersTop : ImDrawFlags_RoundCornersAll,
                                 (isSel || isLive) ? 1.4f : 1.0f);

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
                                     rad, ImDrawFlags_RoundCornersBottom, 1.0f);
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
        dl->AddRect(rLo, rHi, palette::hairline(255), 9.0f * u, 0, 1.0f);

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
                rdl->AddRect(edLo, edHi, palette::hairlineBright(190), 6.0f * u, 0, 1.0f);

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
