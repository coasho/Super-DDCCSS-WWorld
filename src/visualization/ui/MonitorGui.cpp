#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/MandatoryPanel.h"

#include "foundation/core/Units.h"
#include "visualization/scene/CameraController.h"
#include "visualization/ui/Colour.h"

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace fsim::ui {

namespace {

double steadyNowSeconds() noexcept {
    using clock = std::chrono::steady_clock;
    return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

struct Layout {
    float scale;
    float panelScale;
    float margin;
    ImVec2 display;
    float topBarMaxWidth;
    float listWidth, listHeight, listTop;
};

Layout layout(const ViewerControls* controls) {
    Layout l;
    l.scale = uiScale();
    l.panelScale = controls ? std::clamp(controls->panelScale.load(std::memory_order_relaxed), 0.75f, 1.35f) : 1.0f;
    l.margin = 10.0f * l.scale;
    l.display = ImGui::GetIO().DisplaySize;
    // Edge-to-edge full-width studio header spans [0 .. display.x].
    l.topBarMaxWidth = std::max(1.0f, l.display.x);
    const float ps = l.panelScale;
    l.listWidth = std::min(510.0f * l.scale * ps, std::max(280.0f, l.display.x * 0.42f));
    l.listHeight = std::min((195.0f * ps + 28.0f) * l.scale, std::max(100.0f, l.display.y * 0.28f));
    l.listTop = std::max(l.margin, l.display.y - l.listHeight - l.margin);
    return l;
}

std::uint32_t constraintsOf(const ipc::FlightStatus& status) noexcept {
    const double c = status.derived[ipc::kDerivedConstraints];
    return c > 0.0 && c < 65536.0 ? static_cast<std::uint32_t>(c) : 0u;
}

enum class StudioIcon : std::uint8_t {
    None = 0,
    Camera,
    Reset,
    Layers,
    EyeTruth,
    EyeFog,
    EyeSplit,
    Sun,
    Moon,
    Gear,
    Plus,
    Tacview,
    ScenarioHub,
    PlayLive,
    ReplayHalf,
    McpNode,
    WinMinimize,
    WinToWindowed,
    WinToFullscreen,
    WinClose,
};

void drawChevronDown(ImDrawList* dl, float cx, float cy, float r, ImU32 col, float lw) {
    const ImVec2 pts[3] = {
        ImVec2(cx - r, cy - r * 0.32f),
        ImVec2(cx, cy + r * 0.48f),
        ImVec2(cx + r, cy - r * 0.32f),
    };
    dl->AddPolyline(pts, 3, col, 0, lw);
}

void drawStudioIcon(ImDrawList* dl, float cx, float cy, float r, StudioIcon icon, ImU32 col, float s) {
    const float lw = std::max(1.1f, 1.25f * s);
    auto P = [&](float u, float v) { return ImVec2(cx + u * r, cy + v * r); };

    switch (icon) {
    case StudioIcon::Camera: {
        dl->AddRect(P(-0.92f, -0.58f), P(0.32f, 0.58f), col, 1.8f * s, 0, lw);
        const ImVec2 cone[4] = {P(0.34f, -0.22f), P(0.95f, -0.52f), P(0.95f, 0.52f), P(0.34f, 0.22f)};
        dl->AddPolyline(cone, 4, col, ImDrawFlags_Closed, lw);
        break;
    }
    case StudioIcon::Reset: {
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy), r * 0.78f, -2.55f, 2.20f, 14);
        dl->PathStroke(col, 0, lw);
        // Arrowhead at top-left end of arc (~ -2.55 rad)
        const ImVec2 tip = P(-0.66f, -0.44f);
        dl->AddLine(tip, P(-0.74f, -0.94f), col, lw);
        dl->AddLine(tip, P(-0.20f, -0.44f), col, lw);
        break;
    }
    case StudioIcon::Layers: {
        const ImVec2 top[4] = {P(0.0f, -0.88f), P(0.92f, -0.36f), P(0.0f, 0.16f), P(-0.92f, -0.36f)};
        dl->AddPolyline(top, 4, col, ImDrawFlags_Closed, lw);
        const ImVec2 mid[3] = {P(-0.84f, 0.12f), P(0.0f, 0.58f), P(0.84f, 0.12f)};
        dl->AddPolyline(mid, 3, col, 0, lw);
        const ImVec2 bot[3] = {P(-0.84f, 0.52f), P(0.0f, 0.96f), P(0.84f, 0.52f)};
        dl->AddPolyline(bot, 3, col, 0, lw);
        break;
    }
    case StudioIcon::EyeTruth:
    case StudioIcon::EyeFog:
    case StudioIcon::EyeSplit: {
        const ImVec2 upper[5] = {P(-0.96f, 0.0f), P(-0.48f, -0.54f), P(0.0f, -0.64f), P(0.48f, -0.54f), P(0.96f, 0.0f)};
        const ImVec2 lower[5] = {P(-0.96f, 0.0f), P(-0.48f, 0.54f), P(0.0f, 0.64f), P(0.48f, 0.54f), P(0.96f, 0.0f)};
        dl->AddPolyline(upper, 5, col, 0, lw);
        dl->AddPolyline(lower, 5, col, 0, lw);
        dl->AddCircle(ImVec2(cx, cy), r * 0.30f, col, 12, lw);
        if (icon == StudioIcon::EyeFog) {
            dl->AddLine(P(-0.78f, 0.72f), P(0.78f, -0.72f), col, lw * 1.1f);
        } else if (icon == StudioIcon::EyeSplit) {
            dl->AddLine(P(0.0f, -0.86f), P(0.0f, 0.86f), col, lw);
        }
        break;
    }
    case StudioIcon::Sun: {
        dl->AddCircle(ImVec2(cx, cy), r * 0.44f, col, 14, lw);
        constexpr float kPi4 = 0.785398163f;
        for (int i = 0; i < 8; ++i) {
            const float a = static_cast<float>(i) * kPi4;
            const float ca = std::cos(a), sa = std::sin(a);
            dl->AddLine(P(ca * 0.68f, sa * 0.68f), P(ca * 0.96f, sa * 0.96f), col, lw);
        }
        break;
    }
    case StudioIcon::Moon: {
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy), r * 0.76f, 0.52f, 5.18f, 16);
        dl->PathStroke(col, 0, lw);
        dl->PathClear();
        dl->PathArcTo(P(0.32f, -0.22f), r * 0.62f, 1.35f, 4.35f, 12);
        dl->PathStroke(col, 0, lw);
        break;
    }
    case StudioIcon::Gear: {
        dl->AddCircle(ImVec2(cx, cy), r * 0.42f, col, 14, lw);
        dl->AddCircle(ImVec2(cx, cy), r * 0.72f, col, 14, lw * 0.85f);
        constexpr float kPi4 = 0.785398163f;
        for (int i = 0; i < 8; ++i) {
            const float a = static_cast<float>(i) * kPi4;
            const float ca = std::cos(a), sa = std::sin(a);
            dl->AddLine(P(ca * 0.70f, sa * 0.70f), P(ca * 0.98f, sa * 0.98f), col, lw * 1.15f);
        }
        break;
    }
    case StudioIcon::Plus: {
        dl->AddLine(P(0.0f, -0.68f), P(0.0f, 0.68f), col, lw * 1.1f);
        dl->AddLine(P(-0.68f, 0.0f), P(0.68f, 0.0f), col, lw * 1.1f);
        break;
    }
    case StudioIcon::Tacview: {
        // Stylized 3-D tactical flight ribbon wave + ground drop-line
        const ImVec2 wave[4] = {P(-0.92f, 0.42f), P(-0.28f, -0.52f), P(0.32f, 0.08f), P(0.92f, -0.68f)};
        dl->AddPolyline(wave, 4, col, 0, lw * 1.15f);
        dl->AddLine(P(-0.28f, -0.52f), P(-0.28f, 0.84f), col, lw * 0.85f);
        dl->AddLine(P(0.92f, -0.68f), P(0.92f, 0.84f), col, lw * 0.85f);
        dl->AddLine(P(-0.92f, 0.84f), P(0.96f, 0.84f), col, lw * 0.85f);
        break;
    }
    case StudioIcon::ScenarioHub: {
        // 2x2 scenario card grid icon
        const float g = 0.14f;
        dl->AddRect(P(-0.86f, -0.86f), P(-g, -g), col, 1.2f * s, 0, lw);
        dl->AddRect(P(g, -0.86f), P(0.86f, -g), col, 1.2f * s, 0, lw);
        dl->AddRect(P(-0.86f, g), P(-g, 0.86f), col, 1.2f * s, 0, lw);
        dl->AddRect(P(g, g), P(0.86f, 0.86f), col, 1.2f * s, 0, lw);
        break;
    }
    case StudioIcon::PlayLive: {
        dl->AddTriangleFilled(P(-0.48f, -0.68f), P(0.76f, 0.0f), P(-0.48f, 0.68f), col);
        break;
    }
    case StudioIcon::ReplayHalf: {
        // Crisp half-filled circle icon (◐) for Derived Replay mode without Unicode tofu risk
        dl->AddCircle(ImVec2(cx, cy), r * 0.78f, col, 16, lw);
        dl->PathClear();
        dl->PathArcTo(ImVec2(cx, cy), r * 0.76f, 1.5707963f, 4.7123890f, 10);
        dl->PathFillConvex(col);
        break;
    }
    case StudioIcon::McpNode: {
        dl->AddCircleFilled(ImVec2(cx, cy), r * 0.56f, col, 12);
        dl->AddCircle(ImVec2(cx, cy), r * 0.88f, (col & 0x00FFFFFFu) | (120u << 24), 14, lw * 0.85f);
        break;
    }
    case StudioIcon::WinMinimize: {
        const float y = std::round(cy + 0.5f);
        dl->AddLine(ImVec2(std::round(cx - r * 0.88f), y), ImVec2(std::round(cx + r * 0.88f), y), col, lw);
        break;
    }
    case StudioIcon::WinToWindowed: {
        // Overlapping dual-square "restore / windowed" glyph
        const float d = r * 0.68f;
        const float off = r * 0.28f;
        dl->AddRect(ImVec2(std::round(cx - d), std::round(cy - d + off)),
                    ImVec2(std::round(cx + d - off), std::round(cy + d)), col, 0.0f, 0, lw);
        const ImVec2 back[3] = {
            ImVec2(std::round(cx - d + off), std::round(cy - d + off)),
            ImVec2(std::round(cx - d + off), std::round(cy - d)),
            ImVec2(std::round(cx + d), std::round(cy - d)),
        };
        const ImVec2 backR[2] = {
            ImVec2(std::round(cx + d), std::round(cy - d)),
            ImVec2(std::round(cx + d), std::round(cy + d - off)),
        };
        dl->AddPolyline(back, 3, col, 0, lw);
        dl->AddLine(backR[0], backR[1], col, lw);
        dl->AddLine(backR[1], ImVec2(std::round(cx + d - off), std::round(cy + d - off)), col, lw);
        break;
    }
    case StudioIcon::WinToFullscreen: {
        const float d = r * 0.72f;
        dl->AddRect(ImVec2(std::round(cx - d), std::round(cy - d)),
                    ImVec2(std::round(cx + d), std::round(cy + d)), col, 0.0f, 0, lw);
        break;
    }
    case StudioIcon::WinClose: {
        const float d = r * 0.72f;
        dl->AddLine(ImVec2(cx - d, cy - d), ImVec2(cx + d, cy + d), col, lw);
        dl->AddLine(ImVec2(cx + d, cy - d), ImVec2(cx - d, cy + d), col, lw);
        break;
    }
    case StudioIcon::None:
    default:
        break;
    }
}

void drawStudioHairline(ImDrawList* dl, float x, float barH, float s) {
    const float sx = std::round(x) + 0.5f;
    dl->AddLine(ImVec2(sx, barH * 0.24f), ImVec2(sx, barH * 0.76f), colour(148, 182, 220, 52), std::max(1.0f, 1.0f * s * 0.5f));
}

bool beginStudioPopup(const char* id, float anchorX, float anchorY, float s) {
    ImGui::SetNextWindowPos(ImVec2(anchorX, anchorY), ImGuiCond_Appearing);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f * s, 9.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 4.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7.0f * s, 4.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(7.0f * s, 5.5f * s));
    ImGui::PushStyleColor(ImGuiCol_PopupBg, tint(0.055f, 0.078f, 0.118f, 0.96f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.32f, 0.45f, 0.62f, 0.48f));
    if (ImGui::BeginPopup(id)) return true;
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(5);
    return false;
}

void endStudioPopup() {
    ImGui::EndPopup();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(5);
}

std::string normalizeToken(std::string_view raw) {
    if (raw.rfind("jsbsim:", 0) == 0) raw.remove_prefix(7);
    std::string out;
    out.reserve(raw.size());
    for (char ch : raw) {
        const unsigned char u = static_cast<unsigned char>(ch);
        if (std::isalnum(u)) out.push_back(static_cast<char>(std::tolower(u)));
    }
    return out;
}

MonitorGui::LabelGlyph classifyNormalized(const std::string& tok) noexcept {
    using G = MonitorGui::LabelGlyph;
    if (tok.empty()) return G::Auto;
    auto has = [&](const char* sub) { return tok.find(sub) != std::string::npos; };
    auto starts = [&](const char* pfx) { return tok.rfind(pfx, 0) == 0; };

    // 1. Stores / tanks / pods / bombs first (so e.g. f22tank600gal or a10tank600gal never matches Fighter/Attack)
    if (has("tank600") || has("tank1600") || has("tank800") || has("tank1100") || has("tank1000") ||
        has("tank300") || has("tank370") || has("tank610") || starts("ptb") || starts("fpu") || starts("rpl") ||
        has("pallet") || starts("cdsa22") || starts("anaaq") || starts("analq") || starts("anasq") ||
        has("damocles") || starts("mk8") || starts("gbu") || has("jdam") || has("bomb") || tok == "store") {
        return G::BombStore;
    }

    // 2. Missiles (before Fighter so cj10a matches Missile before j10!)
    if (starts("aim120") || starts("aim9") || starts("aim7") || starts("agm") || starts("sam") ||
        starts("pl15") || starts("pl12") || starts("pl10") || starts("pl8") ||
        starts("r77") || starts("r73") || starts("r60") || starts("r37") || starts("r27") ||
        starts("meteor") || starts("mica") || starts("irist") || starts("asraam") || starts("magic2") ||
        starts("super530") || starts("cj10") || has("missile") || tok == "aam") {
        return G::Missile;
    }

    // 3. Electronic Warfare (before Fighter/Transport so ea18g & ec130h get EW icon)
    if (starts("ea18") || starts("ea6") || starts("ec130") || has("growler") || has("prowler") ||
        has("compasscall") || has("electronicwarfare") || tok == "ew") {
        return G::ElectronicWarfare;
    }

    // 4. AWACS / Early Warning (before Transport so e3g & e7a get AWACS rotodome icon)
    if (starts("e3g") || tok == "e3" || starts("e7a") || tok == "e7" || starts("e2d") || starts("e2c") ||
        starts("kj500") || starts("kj2000") || starts("a50") || has("awacs") || has("aew") ||
        has("sentry") || has("wedgetail") || has("hawkeye")) {
        return G::Awacs;
    }

    // 5. Aerial Refueling Tanker (before Transport so kc135r & kc46a get Tanker boom icon)
    if (starts("kc135") || starts("kc46") || starts("kc10") || starts("kc30") || starts("il78") ||
        starts("yy20") || has("tanker")) {
        return G::Tanker;
    }

    // 6. Reconnaissance / ISR (before Transport so rc135w, rq4b, u2s get long-wing Recon icon)
    if (starts("u2s") || tok == "u2" || starts("rq4") || starts("rc135") || starts("sr71") ||
        has("globalhawk") || has("recon")) {
        return G::Recon;
    }

    // 7. Heavy Strategic Bomber
    if (starts("b52") || starts("h6k") || tok == "h6" || starts("b1b") || starts("b2a") || starts("b21") ||
        starts("tu95") || starts("tu160") || starts("tu22") || has("bomber")) {
        return G::Bomber;
    }

    // 8. Ground Attack / CAS
    if (starts("a10") || starts("su25") || starts("su34") || starts("av8") || has("warthog") ||
        has("frogfoot") || has("attack")) {
        return G::Attack;
    }

    // 9. Transport / Cargo Airlifter
    if (starts("c130") || starts("c17a") || tok == "c17" || starts("c5m") || starts("a400") || starts("y20") ||
        starts("il76") || starts("an124") || has("transport") || has("cargo")) {
        return G::Transport;
    }

    // 10. Helicopter / Rotorcraft
    if (starts("uh60") || starts("uh1") || starts("ah64") || starts("ch47") || starts("mi24") ||
        starts("mi28") || starts("mi8") || starts("ka52") || starts("z10") || starts("ec135") ||
        has("heli") || has("blackhawk") || has("huey") || has("apache")) {
        return G::Helicopter;
    }

    // 11. Multirotor
    if (starts("iris") || tok == "cf2" || has("crazyflie") || has("multirotor") || has("quadcopter")) {
        return G::Multirotor;
    }

    // 12. Unmanned Fixed-Wing UAV
    if (starts("skua") || starts("mq9") || starts("mq1") || starts("tb2") || has("uav") || has("drone")) {
        return G::Uav;
    }

    // 13. Light GA / Propeller / Trainer
    if (starts("c172") || has("cessna") || starts("pa28") || starts("sr22") || has("lightga") || has("trainer")) {
        return G::LightGa;
    }

    // 14. Fighter / Air Superiority
    if (starts("f15") || starts("f16") || starts("f22") || starts("f35") || starts("fa18") || starts("f18") ||
        starts("f14") || starts("su27") || starts("su30") || starts("su35") || starts("su57") ||
        starts("mig29") || starts("mig31") || starts("mig21") || starts("j10") || starts("j11") ||
        starts("j15") || starts("j16") || starts("j20") || starts("typhoon") || starts("rafale") ||
        starts("gripen") || starts("jas39") || starts("mirage") || has("fighter")) {
        return G::Fighter;
    }

    return G::Auto;
}

MonitorGui::LabelGlyph resolveGlyph(MonitorGui::LabelGlyph glyph, std::uint8_t iconKind) noexcept {
    using G = MonitorGui::LabelGlyph;
    if (glyph != G::Auto) return glyph;
    if (iconKind == 3u) return G::Missile;
    if (iconKind == 4u) return G::RadarTrack;
    if (iconKind == 1u || iconKind == 2u) return G::Fighter;
    return G::Auto;
}

void drawTacticalGlyph(ImDrawList* dl, float cx, float cy, float r,
                       MonitorGui::LabelGlyph glyph, std::uint8_t iconKind,
                       ImU32 fg, ImU32 accent, float scale) {
    using G = MonitorGui::LabelGlyph;
    const G g = resolveGlyph(glyph, iconKind);
    const float lw = std::max(1.25f, 1.35f * scale);
    const float thin = std::max(1.0f, 1.05f * scale);
    const ImU32 darkCut = colour(12, 18, 28, 235);

    auto P = [&](float u, float v) -> ImVec2 { return ImVec2(cx + u * r, cy + v * r); };
    auto poly4 = [&](float x0, float y0, float x1, float y1, float x2, float y2, float x3, float y3, ImU32 col) {
        const ImVec2 pts[4] = {P(x0, y0), P(x1, y1), P(x2, y2), P(x3, y3)};
        dl->AddConvexPolyFilled(pts, 4, col);
    };
    auto poly3 = [&](float x0, float y0, float x1, float y1, float x2, float y2, ImU32 col) {
        dl->AddTriangleFilled(P(x0, y0), P(x1, y1), P(x2, y2), col);
    };
    auto line = [&](float x0, float y0, float x1, float y1, ImU32 col, float w) {
        dl->AddLine(P(x0, y0), P(x1, y1), col, w);
    };
    auto drawArc = [&](float ax, float ay, float rad, float a0, float a1, ImU32 col, float w, int segs = 10) {
        dl->PathClear();
        dl->PathArcTo(P(ax, ay), rad * r, a0, a1, segs);
        dl->PathStroke(col, 0, w);
    };

    switch (g) {
    case G::Fighter: {
        // Sharp swept-wing air-superiority fighter silhouette (pointing up)
        poly3(0.0f, -1.00f, 0.16f, -0.30f, -0.16f, -0.30f, fg);
        poly4(-0.15f, -0.32f, 0.15f, -0.32f, 0.12f, 0.86f, -0.12f, 0.86f, fg);
        // Left & right swept main wings
        poly4(-0.12f, -0.16f, -0.96f, 0.34f, -0.88f, 0.50f, -0.12f, 0.28f, fg);
        poly4(0.12f, -0.16f, 0.96f, 0.34f, 0.88f, 0.50f, 0.12f, 0.28f, fg);
        // Swept tailplanes
        poly4(-0.10f, 0.56f, -0.50f, 0.84f, -0.44f, 0.96f, -0.10f, 0.80f, fg);
        poly4(0.10f, 0.56f, 0.50f, 0.84f, 0.44f, 0.96f, 0.10f, 0.80f, fg);
        break;
    }
    case G::Attack: {
        // Straight thick unswept wing + wide twin-fin H-tail (A-10C / Su-25 CAS)
        poly3(0.0f, -0.96f, 0.17f, -0.44f, -0.17f, -0.44f, fg);
        poly4(-0.16f, -0.46f, 0.16f, -0.46f, 0.12f, 0.84f, -0.12f, 0.84f, fg);
        // Broad unswept straight wing
        poly4(-0.98f, -0.16f, 0.98f, -0.16f, 0.94f, 0.16f, -0.94f, 0.16f, fg);
        // Wide H-tail stabilizer + prominent twin vertical fins
        poly4(-0.56f, 0.66f, 0.56f, 0.66f, 0.56f, 0.84f, -0.56f, 0.84f, fg);
        line(-0.56f, 0.52f, -0.56f, 0.96f, accent, lw * 1.15f);
        line(0.56f, 0.52f, 0.56f, 0.96f, accent, lw * 1.15f);
        break;
    }
    case G::Awacs: {
        // Swept jet airframe with unmistakable contrasting overhead rotodome radar disc + top emission arc
        poly3(0.0f, -0.84f, 0.15f, -0.40f, -0.15f, -0.40f, fg);
        poly4(-0.14f, -0.42f, 0.14f, -0.42f, 0.11f, 0.88f, -0.11f, 0.88f, fg);
        poly4(-0.12f, -0.12f, -0.96f, 0.24f, -0.90f, 0.38f, -0.12f, 0.18f, fg);
        poly4(0.12f, -0.12f, 0.96f, 0.24f, 0.90f, 0.38f, 0.12f, 0.18f, fg);
        poly4(-0.10f, 0.64f, -0.44f, 0.86f, -0.38f, 0.96f, -0.10f, 0.82f, fg);
        poly4(0.10f, 0.64f, 0.44f, 0.86f, 0.38f, 0.96f, 0.10f, 0.82f, fg);
        // Prominent rotodome radar disc over mid-fuselage
        const ImVec2 dome = P(0.0f, 0.10f);
        dl->AddCircleFilled(dome, 0.44f * r, darkCut, 16);
        dl->AddCircleFilled(dome, 0.34f * r, accent, 16);
        line(-0.22f, 0.10f, 0.22f, 0.10f, darkCut, lw);
        // Overhead radar sweep arc
        drawArc(0.0f, -0.10f, 0.92f, -2.35f, -0.79f, accent, thin, 10);
        break;
    }
    case G::Bomber: {
        // Long-body heavy strategic bomber with wide swept wings and 4 distinct wing-mounted engine pods
        poly3(0.0f, -1.00f, 0.14f, -0.58f, -0.14f, -0.58f, fg);
        poly4(-0.13f, -0.60f, 0.13f, -0.60f, 0.10f, 0.94f, -0.10f, 0.94f, fg);
        // Wide-span swept wings
        poly4(-0.12f, -0.30f, -1.00f, 0.24f, -0.94f, 0.38f, -0.12f, 0.04f, fg);
        poly4(0.12f, -0.30f, 1.00f, 0.24f, 0.94f, 0.38f, 0.12f, 0.04f, fg);
        // 4 distinct under-wing engine nacelle pods (2 left, 2 right)
        for (float px : {-0.68f, -0.38f, 0.38f, 0.68f}) {
            const float py = -0.18f + std::abs(px) * 0.42f;
            line(px, py - 0.20f, px, py + 0.12f, accent, lw * 1.25f);
        }
        // Heavy swept tailplane
        poly4(-0.09f, 0.68f, -0.48f, 0.90f, -0.42f, 0.99f, -0.09f, 0.86f, fg);
        poly4(0.09f, 0.68f, 0.48f, 0.90f, 0.42f, 0.99f, 0.09f, 0.86f, fg);
        break;
    }
    case G::Transport: {
        // Sturdy wide cargo fuselage + broad high wings + prominent T-tail
        dl->AddCircleFilled(P(0.0f, -0.74f), 0.21f * r, fg, 12);
        poly4(-0.21f, -0.74f, 0.21f, -0.74f, 0.16f, 0.78f, -0.16f, 0.78f, fg);
        // High broad cargo wings (mildly tapered)
        poly4(-0.98f, -0.18f, 0.98f, -0.18f, 0.92f, 0.14f, -0.92f, 0.14f, fg);
        // Prominent wide T-tail bar at extreme aft
        poly4(-0.54f, 0.74f, 0.54f, 0.74f, 0.48f, 0.94f, -0.48f, 0.94f, accent);
        break;
    }
    case G::Tanker: {
        // Swept airliner-class jet + unmistakable extended aft refueling boom & drogue chevron
        poly3(0.0f, -0.96f, 0.15f, -0.58f, -0.15f, -0.58f, fg);
        poly4(-0.15f, -0.60f, 0.15f, -0.60f, 0.12f, 0.48f, -0.12f, 0.48f, fg);
        poly4(-0.12f, -0.26f, -0.94f, 0.14f, -0.88f, 0.28f, -0.12f, 0.02f, fg);
        poly4(0.12f, -0.26f, 0.94f, 0.14f, 0.88f, 0.28f, 0.12f, 0.02f, fg);
        poly4(-0.10f, 0.30f, -0.42f, 0.48f, -0.36f, 0.56f, -0.10f, 0.46f, fg);
        poly4(0.10f, 0.30f, 0.42f, 0.48f, 0.36f, 0.56f, 0.10f, 0.46f, fg);
        // Refueling boom + drogue basket extending aft-right
        line(0.0f, 0.46f, 0.36f, 0.90f, accent, lw * 1.15f);
        line(0.20f, 0.92f, 0.36f, 0.90f, accent, lw);
        line(0.46f, 0.76f, 0.36f, 0.90f, accent, lw);
        break;
    }
    case G::Recon: {
        // Ultra-high-aspect long thin ISR glider wings + optical/ELINT sensor eye
        poly3(0.0f, -0.94f, 0.11f, -0.50f, -0.11f, -0.50f, fg);
        poly4(-0.10f, -0.52f, 0.10f, -0.52f, 0.08f, 0.86f, -0.08f, 0.86f, fg);
        // Full-span razor-thin high-aspect wings
        poly4(-1.02f, -0.14f, 1.02f, -0.14f, 1.00f, 0.04f, -1.00f, 0.04f, fg);
        poly4(-0.34f, 0.72f, 0.34f, 0.72f, 0.30f, 0.84f, -0.30f, 0.84f, fg);
        // Optical/ISR sensor aperture highlight
        dl->AddCircleFilled(P(0.0f, -0.05f), 0.24f * r, darkCut, 12);
        dl->AddCircle(P(0.0f, -0.05f), 0.22f * r, accent, 12, thin);
        dl->AddCircleFilled(P(0.0f, -0.05f), 0.09f * r, accent, 8);
        break;
    }
    case G::ElectronicWarfare: {
        // Compact jet flanked on left & right by crisp RF jamming emission waves: (( jet ))
        poly3(0.0f, -0.90f, 0.13f, -0.34f, -0.13f, -0.34f, fg);
        poly4(-0.12f, -0.36f, 0.12f, -0.36f, 0.10f, 0.82f, -0.10f, 0.82f, fg);
        poly4(-0.10f, -0.14f, -0.58f, 0.26f, -0.52f, 0.40f, -0.10f, 0.22f, fg);
        poly4(0.10f, -0.14f, 0.58f, 0.26f, 0.52f, 0.40f, 0.10f, 0.22f, fg);
        poly4(-0.08f, 0.58f, -0.34f, 0.80f, -0.28f, 0.90f, -0.08f, 0.76f, fg);
        poly4(0.08f, 0.58f, 0.34f, 0.80f, 0.28f, 0.90f, 0.08f, 0.76f, fg);
        // Flanking twin RF jamming arcs
        const ImU32 ewCol = colour(208, 122, 255, 255);
        drawArc(-0.42f, -0.04f, 0.38f, 2.25f, 4.03f, ewCol, thin, 8);
        drawArc(-0.42f, -0.04f, 0.62f, 2.35f, 3.93f, ewCol, thin, 8);
        drawArc(0.42f, -0.04f, 0.38f, -0.89f, 0.89f, ewCol, thin, 8);
        drawArc(0.42f, -0.04f, 0.62f, -0.79f, 0.79f, ewCol, thin, 8);
        break;
    }
    case G::Helicopter: {
        // Cabin pod + slender tail boom with tail rotor + bold X-crossed main rotor blades
        dl->AddCircleFilled(P(0.0f, -0.24f), 0.28f * r, fg, 12);
        poly4(-0.20f, -0.18f, 0.20f, -0.18f, 0.09f, 0.34f, -0.09f, 0.34f, fg);
        line(0.0f, 0.26f, 0.0f, 0.92f, fg, lw * 1.25f);
        line(-0.24f, 0.86f, 0.26f, 0.86f, fg, lw);
        // Large X-crossed main rotor blades
        line(-0.86f, -0.82f, 0.86f, 0.42f, accent, lw * 1.25f);
        line(0.86f, -0.82f, -0.86f, 0.42f, accent, lw * 1.25f);
        dl->AddCircleFilled(P(0.0f, -0.20f), 0.16f * r, darkCut, 10);
        dl->AddCircleFilled(P(0.0f, -0.20f), 0.09f * r, accent, 8);
        break;
    }
    case G::Multirotor: {
        // X-frame arms + 4 distinct corner rotor rings
        line(-0.56f, -0.56f, 0.56f, 0.56f, fg, lw);
        line(0.56f, -0.56f, -0.56f, 0.56f, fg, lw);
        dl->AddCircleFilled(P(0.0f, 0.0f), 0.20f * r, fg, 10);
        const float o = 0.58f;
        for (float sx : {-o, o}) {
            for (float sy : {-o, o}) {
                dl->AddCircle(P(sx, sy), 0.33f * r, accent, 12, lw * 0.95f);
            }
        }
        break;
    }
    case G::Uav: {
        // Sleek pusher drone: long mid-wing + unmistakable inverted V-tail
        poly3(0.0f, -0.92f, 0.12f, -0.44f, -0.12f, -0.44f, fg);
        poly4(-0.11f, -0.46f, 0.11f, -0.46f, 0.09f, 0.52f, -0.09f, 0.52f, fg);
        poly4(-0.96f, -0.06f, 0.96f, -0.06f, 0.92f, 0.12f, -0.92f, 0.12f, fg);
        // Inverted V-tail
        line(0.0f, 0.46f, -0.50f, 0.90f, accent, lw * 1.3f);
        line(0.0f, 0.46f, 0.50f, 0.90f, accent, lw * 1.3f);
        break;
    }
    case G::LightGa: {
        // Light single-prop aircraft: straight high-wing + spinning horizontal nose propeller
        poly4(-0.14f, -0.74f, 0.14f, -0.74f, 0.08f, 0.82f, -0.08f, 0.82f, fg);
        poly4(-0.88f, -0.24f, 0.88f, -0.24f, 0.84f, 0.04f, -0.84f, 0.04f, fg);
        poly4(-0.38f, 0.68f, 0.38f, 0.68f, 0.34f, 0.84f, -0.34f, 0.84f, fg);
        // Spinning nose propeller bar
        line(-0.44f, -0.90f, 0.44f, -0.90f, accent, lw * 1.25f);
        dl->AddCircleFilled(P(0.0f, -0.86f), 0.11f * r, fg, 8);
        break;
    }
    case G::Missile: {
        // 45-deg angled sleek guided missile: ogive nosecone + tube + swept cruciform tail fins + motor spark
        const ImVec2 nose[3] = {P(0.92f, -0.92f), P(0.60f, -0.28f), P(0.28f, -0.60f)};
        dl->AddTriangleFilled(nose[0], nose[1], nose[2], fg);
        const ImVec2 body[4] = {P(0.28f, -0.60f), P(0.60f, -0.28f), P(-0.36f, 0.68f), P(-0.68f, 0.36f)};
        dl->AddConvexPolyFilled(body, 4, fg);
        // Swept tail fins
        poly3(-0.30f, 0.30f, -0.86f, 0.44f, -0.56f, 0.56f, accent);
        poly3(-0.30f, 0.30f, -0.44f, 0.86f, -0.56f, 0.56f, accent);
        // Hot motor exhaust chevron
        line(-0.68f, 0.68f, -0.94f, 0.94f, colour(255, 168, 52, 255), lw * 1.2f);
        break;
    }
    case G::BombStore: {
        // 45-deg angled munition / bomb body with boxy stabilizer tail shroud
        const ImVec2 tip[3] = {P(0.76f, -0.76f), P(0.46f, -0.08f), P(0.08f, -0.46f)};
        dl->AddTriangleFilled(tip[0], tip[1], tip[2], fg);
        const ImVec2 casing[4] = {P(0.08f, -0.46f), P(0.46f, -0.08f), P(-0.18f, 0.56f), P(-0.56f, 0.18f)};
        dl->AddConvexPolyFilled(casing, 4, fg);
        line(-0.66f, 0.24f, -0.24f, 0.66f, accent, lw * 1.2f);
        line(-0.84f, 0.42f, -0.42f, 0.84f, accent, lw * 1.2f);
        line(-0.66f, 0.24f, -0.84f, 0.42f, accent, lw);
        line(-0.24f, 0.66f, -0.42f, 0.84f, accent, lw);
        break;
    }
    case G::RadarTrack: {
        // Crisp radar scan sector wedge + inner range arc + confirmed target blip
        const ImVec2 apex = P(0.0f, 0.84f);
        const ImVec2 leftRim = P(-0.84f, -0.42f);
        const ImVec2 rightRim = P(0.84f, -0.42f);
        dl->AddLine(apex, leftRim, accent, lw);
        dl->AddLine(apex, rightRim, accent, lw);
        drawArc(0.0f, 0.84f, 1.48f, -2.14f, -1.00f, accent, lw, 12);
        drawArc(0.0f, 0.84f, 0.90f, -2.12f, -1.02f, colour(255, 210, 96, 150), thin, 10);
        // Target blip inside scan cone
        dl->AddCircleFilled(P(0.18f, -0.20f), 0.24f * r, fg, 10);
        break;
    }
    case G::RadarLock: {
        // Bold 4-corner STT target-designator lock brackets + precision reticle + hot center
        const float b = 0.88f, arm = 0.44f;
        // Top-left
        line(-b, -b, -b + arm, -b, accent, lw * 1.2f);
        line(-b, -b, -b, -b + arm, accent, lw * 1.2f);
        // Top-right
        line(b, -b, b - arm, -b, accent, lw * 1.2f);
        line(b, -b, b, -b + arm, accent, lw * 1.2f);
        // Bottom-left
        line(-b, b, -b + arm, b, accent, lw * 1.2f);
        line(-b, b, -b, b - arm, accent, lw * 1.2f);
        // Bottom-right
        line(b, b, b - arm, b, accent, lw * 1.2f);
        line(b, b, b, b - arm, accent, lw * 1.2f);
        // Center diamond + hot lock dot
        const ImVec2 d[4] = {P(0.0f, -0.42f), P(0.42f, 0.0f), P(0.0f, 0.42f), P(-0.42f, 0.0f)};
        dl->AddPolyline(d, 4, fg, ImDrawFlags_Closed, thin);
        dl->AddCircleFilled(P(0.0f, 0.0f), 0.18f * r, accent, 8);
        break;
    }
    case G::RadarEcho: {
        // Unconfirmed raw radar echo / chaff return: concentric broken pulse waves around hollow dot
        dl->AddCircle(P(0.0f, 0.0f), 0.28f * r, fg, 12, lw);
        drawArc(0.0f, 0.0f, 0.62f, -0.75f, 0.75f, accent, thin, 8);
        drawArc(0.0f, 0.0f, 0.62f, 2.39f, 3.89f, accent, thin, 8);
        drawArc(0.0f, 0.0f, 0.94f, -0.58f, 0.58f, accent, thin, 8);
        drawArc(0.0f, 0.0f, 0.94f, 2.56f, 3.72f, accent, thin, 8);
        break;
    }
    case G::LinkTrack: {
        // Datalink / Link 16 track: clean hollow diamond node flanked by twin network signal arcs
        const ImVec2 d[4] = {P(0.0f, -0.56f), P(0.50f, 0.0f), P(0.0f, 0.56f), P(-0.50f, 0.0f)};
        dl->AddPolyline(d, 4, fg, ImDrawFlags_Closed, lw);
        dl->AddCircleFilled(P(0.0f, 0.0f), 0.16f * r, accent, 8);
        drawArc(-0.34f, 0.0f, 0.56f, 2.30f, 3.98f, accent, thin, 8);
        drawArc(0.34f, 0.0f, 0.56f, -0.84f, 0.84f, accent, thin, 8);
        break;
    }
    case G::FusedTrack: {
        // Multi-sensor fused track: double precision ring + 4 cardinal ticks + core
        dl->AddCircle(P(0.0f, 0.0f), 0.72f * r, accent, 16, lw);
        dl->AddCircleFilled(P(0.0f, 0.0f), 0.24f * r, fg, 10);
        line(0.0f, -1.00f, 0.0f, -0.62f, fg, lw);
        line(0.0f, 0.62f, 0.0f, 1.00f, fg, lw);
        line(-1.00f, 0.0f, -0.62f, 0.0f, fg, lw);
        line(0.62f, 0.0f, 1.00f, 0.0f, fg, lw);
        break;
    }
    case G::Auto:
    default: {
        dl->AddCircleFilled(P(0.0f, 0.0f), r * 0.58f, fg, 12);
        break;
    }
    }
}

ImU32 glyphAccentFor(MonitorGui::LabelGlyph glyph, std::uint8_t iconKind, int severity, bool selected) noexcept {
    using G = MonitorGui::LabelGlyph;
    if (severity == 1) return colour(26, 20, 0, 255);
    const G g = resolveGlyph(glyph, iconKind);
    switch (g) {
    case G::RadarLock:  return colour(255, 92, 82, 255);
    case G::RadarTrack: return colour(255, 206, 74, 255);
    case G::RadarEcho:  return colour(216, 198, 136, 240);
    case G::LinkTrack:  return colour(76, 242, 186, 255);
    case G::FusedTrack: return colour(96, 218, 255, 255);
    case G::Missile:
    case G::BombStore:  return colour(255, 210, 78, 255);
    case G::Awacs:      return colour(82, 224, 255, 255);
    case G::Tanker:     return colour(94, 232, 178, 255);
    case G::Recon:      return colour(132, 224, 255, 255);
    case G::ElectronicWarfare: return colour(208, 122, 255, 255);
    default: break;
    }
    if (selected) return colour(255, 236, 168, 255);
    if (iconKind == 1u) return colour(92, 198, 255, 255);
    if (iconKind == 2u) return colour(255, 118, 114, 255);
    return colour(198, 214, 232, 255);
}

std::uint8_t inferListIconKind(const MonitorGui::VehicleMeta& v, MonitorGui::LabelGlyph g) noexcept {
    using G = MonitorGui::LabelGlyph;
    if (g == G::Missile || g == G::BombStore) return 3u;
    std::string lo;
    lo.reserve(v.name.size());
    for (char ch : v.name) lo.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    if (lo.find("red") != std::string::npos || lo.find("bandit") != std::string::npos ||
        lo.find("hostile") != std::string::npos || lo.find("opfor") != std::string::npos ||
        lo.find("enemy") != std::string::npos || lo.find("flanker") != std::string::npos ||
        lo.find("fulcrum") != std::string::npos || lo.find("aggressor") != std::string::npos ||
        lo.find("su27") != std::string::npos || lo.find("su30") != std::string::npos ||
        lo.find("su35") != std::string::npos || lo.find("su57") != std::string::npos ||
        lo.find("su25") != std::string::npos || lo.find("mig29") != std::string::npos ||
        lo.find("j10") != std::string::npos || lo.find("j11") != std::string::npos ||
        lo.find("j16") != std::string::npos || lo.find("j20") != std::string::npos ||
        lo.find("h6k") != std::string::npos) {
        return 2u;
    }
    if (lo.find("blue") != std::string::npos || lo.find("viper") != std::string::npos ||
        lo.find("eagle") != std::string::npos || lo.find("raptor") != std::string::npos ||
        lo.find("hornet") != std::string::npos || lo.find("lightning") != std::string::npos ||
        lo.find("friendly") != std::string::npos || lo.find("allied") != std::string::npos ||
        lo.find("awacs") != std::string::npos || lo.find("hawk") != std::string::npos ||
        lo.find("sentry") != std::string::npos || lo.find("wedgetail") != std::string::npos ||
        lo.find("f15") != std::string::npos || lo.find("f16") != std::string::npos ||
        lo.find("f18") != std::string::npos || lo.find("f22") != std::string::npos ||
        lo.find("f35") != std::string::npos || lo.find("a10") != std::string::npos ||
        lo.find("b52") != std::string::npos || lo.find("e3g") != std::string::npos ||
        lo.find("e7a") != std::string::npos) {
        return 1u;
    }
    return 0u;
}

} // namespace

MonitorGui::LabelGlyph MonitorGui::classifyVehicleGlyph(std::string_view type, std::string_view name) noexcept {
    if (const LabelGlyph byType = classifyNormalized(normalizeToken(type)); byType != LabelGlyph::Auto) {
        return byType;
    }
    return classifyNormalized(normalizeToken(name));
}

MonitorGui::MonitorGui(std::shared_ptr<ViewerControls> controls, std::string aircraft)
    : controls_(std::move(controls)), aircraft_(std::move(aircraft)) {}

int MonitorGui::severity(const ipc::FlightStatus& status, const char** word) noexcept {
    const std::uint32_t c = constraintsOf(status);
    const char* say = "";
    int level = 0;
    if (c & ipc::kConstraintUpset) say = "失控", level = 2;
    else if (c & ipc::kConstraintDeviating) say = "偏航", level = 2;
    else if (c & ipc::kConstraintLowEnergy) say = "低能量", level = 1;
    if (word) *word = say;
    return level;
}

void MonitorGui::record(vsg::CommandBuffer&) const {
    drawLabels();
    drawMonitor();
    drawVehicleList();
    drawReplayBar();
}

void MonitorGui::projectLabel(const vsg::dvec3& posEcef, const vsg::dmat4& view, const vsg::dmat4& proj,
                              std::uint32_t width, std::uint32_t height, Label& out) noexcept {
    const double w = static_cast<double>(std::max(1u, width));
    const double h = static_cast<double>(std::max(1u, height));
    const vsg::dvec4 v = view * vsg::dvec4(posEcef.x, posEcef.y, posEcef.z, 1.0);
    const vsg::dvec4 clip = proj * v;

    if (v.z < -0.5 && clip.w > 1e-6) {
        const double nx = clip.x / clip.w;
        const double ny = clip.y / clip.w;
        if (std::isfinite(nx) && std::isfinite(ny) && std::abs(nx) <= 0.99 && std::abs(ny) <= 0.99) {
            out.x = static_cast<float>((nx * 0.5 + 0.5) * w);
            out.y = static_cast<float>((ny * 0.5 + 0.5) * h);
            out.offscreen = false;
            out.dirX = 0.0f;
            out.dirY = 0.0f;
            return;
        }
    }

    // Off-screen or behind camera: compute singularity-free screen-space unit vector from viewport center.
    // In view space (+x right, +y up, -z forward), proj[0][0] > 0 and Vulkan proj[1][1] < 0 maps y-up -> screen y-down.
    double dx = v.x * std::abs(proj[0][0]);
    double dy = -v.y * std::abs(proj[1][1]);
    if (v.z < -0.5 && clip.w > 1e-6) {
        const double nx = clip.x / clip.w;
        const double ny = clip.y / clip.w;
        if (std::isfinite(nx) && std::isfinite(ny)) {
            dx = nx * (w * 0.5);
            dy = ny * (h * 0.5);
        }
    } else {
        dx *= (w * 0.5);
        dy *= (h * 0.5);
    }
    const double len = std::hypot(dx, dy);
    if (len > 1e-6) {
        out.dirX = static_cast<float>(dx / len);
        out.dirY = static_cast<float>(dy / len);
    } else {
        // Directly behind eye: point toward bottom edge.
        out.dirX = 0.0f;
        out.dirY = 1.0f;
    }
    out.offscreen = true;
    out.x = static_cast<float>(w * 0.5);
    out.y = static_cast<float>(h * 0.5);
}

void MonitorGui::drawLabels() const {
    const bool plan2 = controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed);
    float clipL = 0.0f, clipT = 0.0f, clipR = 0.0f, clipB = 0.0f;
    if (plan2) {
        if (controls_->activeWorkspaceTab.load(std::memory_order_relaxed) <= 0) {
            return;
        }
        clipL = controls_->viewportLeftPx.load(std::memory_order_relaxed);
        clipT = controls_->viewportTopPx.load(std::memory_order_relaxed);
        clipR = controls_->viewportRightPx.load(std::memory_order_relaxed);
        clipB = controls_->viewportBottomPx.load(std::memory_order_relaxed);
        if (clipR - clipL < 32.0f || clipB - clipT < 32.0f) {
            return;
        }
    }

    // Solid tactical entity/track badges with geometric IFF markers + off-screen viewport edge indicators.
    ImDrawList* dl = ImGui::GetBackgroundDrawList();
    const float k = uiScale();
    const ImVec2 disp = ImGui::GetIO().DisplaySize;
    const float w = std::max(1.0f, disp.x);
    const float h = std::max(1.0f, disp.y);

    struct Box { float x0, y0, x1, y1; };
    std::vector<Box> dockBoxes;
    dockBoxes.reserve(6);
    const float topBarY = controls_ ? controls_->topBarBottomPx.load(std::memory_order_relaxed) : 0.0f;
    const float topBarR = controls_ ? controls_->topBarRightPx.load(std::memory_order_relaxed) : 0.0f;
    const float leftDockR = controls_ ? controls_->leftDockRightPx.load(std::memory_order_relaxed) : 0.0f;
    const float leftDockT = controls_ ? controls_->leftDockTopPx.load(std::memory_order_relaxed) : 0.0f;
    const float bottomBarY = controls_ ? controls_->bottomBarTopPx.load(std::memory_order_relaxed) : 0.0f;
    const float rightDockX = controls_ ? controls_->rightDockLeftPx.load(std::memory_order_relaxed) : 0.0f;

    if (!plan2) {
        if (topBarY > 10.0f) dockBoxes.push_back({0.0f, 0.0f, topBarR > 10.0f ? topBarR + 8.0f * k : w * 0.76f, topBarY + 6.0f * k});
        if (leftDockR > 10.0f && leftDockT > 10.0f) dockBoxes.push_back({0.0f, leftDockT - 6.0f * k, leftDockR + 6.0f * k, h});
        if (bottomBarY > 10.0f && bottomBarY < h - 4.0f) {
            const float bL = leftDockR > 10.0f ? leftDockR : w * 0.25f;
            const float bR = (rightDockX > 10.0f && rightDockX < w - 10.0f) ? rightDockX : w * 0.75f;
            dockBoxes.push_back({bL, bottomBarY - 6.0f * k, bR, h});
        }
        if (rightDockX > 10.0f && rightDockX < w - 10.0f) dockBoxes.push_back({rightDockX - 6.0f * k, 0.0f, w, h});
    } else {
        dl->PushClipRect(ImVec2(clipL, clipT), ImVec2(clipR, clipB), true);
    }

    std::vector<Box> placedEdge = dockBoxes;
    placedEdge.reserve(dockBoxes.size() + labels_.size());
    std::vector<Box> placedOnScreen = dockBoxes;
    placedOnScreen.reserve(dockBoxes.size() + labels_.size());

    auto badgeColors = [](const Label& l, ImU32& bg, ImU32& border, ImU32& fg, ImU32& accent) {
        const LabelGlyph g = resolveGlyph(l.glyph, l.iconKind);
        const bool isLock = (g == LabelGlyph::RadarLock);
        const bool isLink = (g == LabelGlyph::LinkTrack);
        const bool isFused = (g == LabelGlyph::FusedTrack);
        const bool isEcho = (g == LabelGlyph::RadarEcho);
        const bool isWpn = (g == LabelGlyph::Missile || g == LabelGlyph::BombStore || l.iconKind == 3u);

        bg = l.severity >= 2 ? colour(196, 40, 36, 240)
           : l.severity == 1 ? colour(228, 166, 28, 240)
           : l.selected      ? colour(198, 114, 18, 238)
           : isLock          ? colour(62, 18, 24, 232)
           : isLink          ? colour(16, 42, 38, 226)
           : isFused         ? colour(16, 36, 54, 226)
           : isEcho          ? colour(24, 28, 38, 212)
           : l.iconKind == 4 ? colour(24, 34, 52, 224)
           : isWpn           ? colour(46, 34, 14, 230)
           : l.iconKind == 2 ? colour(112, 24, 30, 224)
           : l.iconKind == 1 ? colour(16, 36, 62, 224)
                             : colour(22, 29, 42, 222);
        border = l.selected      ? colour(255, 232, 162, 245)
               : isLock          ? colour(255, 92, 84, 242)
               : isLink          ? colour(76, 238, 184, 230)
               : isFused         ? colour(92, 214, 255, 230)
               : isEcho          ? colour(216, 194, 128, 195)
               : l.iconKind == 4 ? colour(252, 188, 66, 230)
               : isWpn           ? colour(250, 198, 72, 232)
               : l.iconKind == 2 ? colour(248, 108, 104, 220)
               : l.iconKind == 1 ? colour(74, 188, 255, 220)
                                 : colour(128, 152, 180, 165);
        fg = (l.severity == 1) ? colour(18, 14, 0, 255) : colour(246, 250, 255, 255);
        accent = glyphAccentFor(l.glyph, l.iconKind, l.severity, l.selected);
    };

    const float padEdge = 16.0f * k;
    const float safeL = plan2 ? (clipL + 10.0f * k) : padEdge;
    const float safeR = plan2
        ? std::max(safeL + 40.0f, clipR - 10.0f * k)
        : ((rightDockX > 10.0f && rightDockX < w - 10.0f)
               ? std::max(safeL + 80.0f, rightDockX - 10.0f * k)
               : std::max(safeL + 80.0f, w - padEdge));
    const float safeT = plan2 ? (clipT + 10.0f * k) : std::max(padEdge, topBarY + 8.0f * k);
    const float safeB = plan2
        ? std::max(safeT + 40.0f, clipB - 10.0f * k)
        : ((bottomBarY > 10.0f && bottomBarY < h - 4.0f)
               ? std::max(safeT + 60.0f, bottomBarY - 10.0f * k)
               : std::max(safeT + 60.0f, h - padEdge));

    // Pre-register small screen-space keep-out cores around every on-screen 3-D Tacview entity
    // so neighboring aircraft callout pills never cover another jet's 3-D mesh silhouette!
    std::vector<Box> entityCores;
    entityCores.reserve(labels_.size());
    for (const Label& l : labels_) {
        if (!l.offscreen && l.tacviewGlyph) {
            const float coreR = (l.iconKind == 3u ? 14.0f : 24.0f) * k;
            entityCores.push_back({l.x - coreR, l.y - coreR, l.x + coreR, l.y + coreR});
        }
    }

    auto boxesOverlap = [](const Box& a, const Box& b, float gap) noexcept {
        return a.x0 < b.x1 + gap && a.x1 + gap > b.x0 && a.y0 < b.y1 + gap && a.y1 + gap > b.y0;
    };

    // Priority placement order: selected entity first, aircraft second, missiles/stores last,
    // so dense BVR missile salvos never displace primary aircraft callouts.
    std::vector<std::size_t> drawOrder(labels_.size());
    for (std::size_t i = 0; i < labels_.size(); ++i) drawOrder[i] = i;
    std::stable_sort(drawOrder.begin(), drawOrder.end(), [&](std::size_t a, std::size_t b) {
        const Label& la = labels_[a];
        const Label& lb = labels_[b];
        auto rank = [](const Label& x) noexcept {
            if (x.selected) return 0;
            if (!x.offscreen && x.iconKind != 3u) return 1;
            if (!x.offscreen && x.iconKind == 3u) return 2;
            return (x.iconKind != 3u) ? 3 : 4;
        };
        const int ra = rank(la), rb = rank(lb);
        if (ra != rb) return ra < rb;
        return la.rangeKm < lb.rangeKm;
    });

    ImFont* labelFont = ImGui::GetFont();
    const float baseFontSize = ImGui::GetFontSize();

    struct LabelHitEntry {
        std::size_t idx = 0u;
        ImVec2 lo{0.0f, 0.0f};
        ImVec2 hi{0.0f, 0.0f};
        float rounding = 0.0f;
    };
    std::vector<LabelHitEntry> hitEntries;
    hitEntries.reserve(labels_.size());

    for (std::size_t idx : drawOrder) {
        const Label& l = labels_[idx];
        ImU32 bg = 0, border = 0, fg = 0, accent = 0;
        badgeColors(l, bg, border, fg, accent);

        if (!l.offscreen) {
            if (l.tacviewGlyph) {
                // True 3-D Tacview mode: NEVER draw a cheap 2-D circle-airplane icon on top of
                // the live 3-D force-colored GLB aircraft/missile! Keep the center 100% unobstructed.
                const bool isWpn = (l.iconKind == 3u);
                const float clearR = (isWpn ? 14.0f : 24.0f) * k;

                // Projected 3-D velocity vector starts outside the 3-D model clearance ring
                if (l.hasVelocityVec) {
                    const float vx = l.velTipX - l.x;
                    const float vy = l.velTipY - l.y;
                    const float vlen = std::hypot(vx, vy);
                    if (vlen > clearR + 7.0f * k) {
                        const float ux = vx / vlen;
                        const float uy = vy / vlen;
                        const float nx = -uy;
                        const float ny = ux;
                        const ImVec2 p0(l.x + ux * clearR, l.y + uy * clearR);
                        const ImVec2 p1(l.velTipX, l.velTipY);
                        const float lineW = (isWpn && !l.selected) ? 1.15f * k : 1.55f * k;
                        dl->AddLine(p0, p1, colour(6, 12, 20, isWpn ? 130 : 175), lineW + 1.3f * k);
                        dl->AddLine(p0, p1, border, lineW);
                        const float headLen = (isWpn && !l.selected ? 4.8f : 6.2f) * k;
                        const float headW = (isWpn && !l.selected ? 2.3f : 3.0f) * k;
                        const ImVec2 h0(p1.x - ux * headLen + nx * headW, p1.y - uy * headLen + ny * headW);
                        const ImVec2 h1(p1.x - ux * headLen - nx * headW, p1.y - uy * headLen - ny * headW);
                        dl->AddTriangleFilled(p1, h0, h1, border);
                    }
                }

                // Minimalist open Imperial Gold corner reticle ONLY on the selected 3-D target
                if (l.selected) {
                    const float br = 30.0f * k;
                    const float arm = 8.0f * k;
                    const ImU32 goldCol = colour(255, 224, 102, 240);
                    const ImU32 shadowCol = colour(6, 10, 18, 175);
                    auto drawCorner = [&](float sx, float sy) {
                        const ImVec2 c(l.x + sx * br, l.y + sy * br);
                        const ImVec2 hx(c.x - sx * arm, c.y);
                        const ImVec2 hy(c.x, c.y - sy * arm);
                        dl->AddLine(hx, c, shadowCol, 3.0f * k);
                        dl->AddLine(c, hy, shadowCol, 3.0f * k);
                        dl->AddLine(hx, c, goldCol, 1.65f * k);
                        dl->AddLine(c, hy, goldCol, 1.65f * k);
                    };
                    drawCorner(-1.0f, -1.0f);
                    drawCorner(+1.0f, -1.0f);
                    drawCorner(-1.0f, +1.0f);
                    drawCorner(+1.0f, +1.0f);
                }

                // Compact translucent glassmorphic telemetry pill offset diagonally from the 3-D model
                const float fontScale = l.selected ? 0.90f : (isWpn ? 0.72f : 0.80f);
                const float fontSize = std::max(9.0f, baseFontSize * fontScale);
                const ImVec2 size = labelFont
                    ? labelFont->CalcTextSizeA(fontSize, FLT_MAX, 0.0f, l.text.c_str())
                    : ImGui::CalcTextSize(l.text.c_str());
                const float accentBarW = (isWpn && !l.selected ? 2.0f : 2.5f) * k;
                const float padX = (isWpn && !l.selected ? 4.0f : 5.0f) * k;
                const float padY = (isWpn && !l.selected ? 1.5f : 2.0f) * k;
                const float boxW = accentBarW + size.x + padX * 2.0f;
                const float boxH = size.y + padY * 2.0f;
                const float offX = (isWpn ? 14.0f : 24.0f) * k;
                const float offY = (isWpn ? 12.0f : 20.0f) * k;
                const float gap = 3.5f * k;

                // Evaluate 4 clean diagonal quadrants (UR, UL, LR, LL) and pick the clearest spot
                const Box candidates[4] = {
                    {l.x + offX,        l.y - offY - boxH, l.x + offX + boxW, l.y - offY},
                    {l.x - offX - boxW, l.y - offY - boxH, l.x - offX,        l.y - offY},
                    {l.x + offX,        l.y + offY,        l.x + offX + boxW, l.y + offY + boxH},
                    {l.x - offX - boxW, l.y + offY,        l.x - offX,        l.y + offY + boxH},
                };
                auto scoreCandidate = [&](Box cand) {
                    float bx = std::clamp(cand.x0, safeL, std::max(safeL, safeR - boxW));
                    float by = std::clamp(cand.y0, safeT, std::max(safeT, safeB - boxH));
                    Box clamped{bx, by, bx + boxW, by + boxH};
                    float penalty = std::abs(bx - cand.x0) + std::abs(by - cand.y0);
                    for (const auto& b : placedOnScreen) {
                        if (boxesOverlap(clamped, b, gap)) penalty += 1000.0f;
                    }
                    for (const auto& c : entityCores) {
                        if (boxesOverlap(clamped, c, 2.0f * k)) penalty += 520.0f;
                    }
                    // Mild preference away from the entity's own velocity arrow tip
                    if (l.hasVelocityVec) {
                        const float bcx = 0.5f * (clamped.x0 + clamped.x1);
                        const float bcy = 0.5f * (clamped.y0 + clamped.y1);
                        if (std::hypot(bcx - l.velTipX, bcy - l.velTipY) < 36.0f * k) penalty += 120.0f;
                    }
                    return penalty;
                };

                int bestIdx = 0;
                float bestScore = scoreCandidate(candidates[0]);
                for (int ci = 1; ci < 4; ++ci) {
                    const float sc = scoreCandidate(candidates[ci]);
                    if (sc < bestScore) {
                        bestScore = sc;
                        bestIdx = ci;
                    }
                }

                float boxX = std::clamp(candidates[bestIdx].x0, safeL, std::max(safeL, safeR - boxW));
                float boxY = std::clamp(candidates[bestIdx].y0, safeT, std::max(safeT, safeB - boxH));
                for (int iter = 0; iter < 12; ++iter) {
                    bool hit = false;
                    const Box cur{boxX, boxY, boxX + boxW, boxY + boxH};
                    for (const auto& b : placedOnScreen) {
                        if (boxesOverlap(cur, b, gap)) {
                            if (b.y1 + gap + boxH <= safeB) boxY = b.y1 + gap;
                            else if (b.y0 - boxH - gap >= safeT) boxY = b.y0 - boxH - gap;
                            else if (b.x0 - boxW - gap >= safeL) boxX = b.x0 - boxW - gap;
                            else boxX = std::min(std::max(safeL, safeR - boxW), b.x1 + gap);
                            hit = true;
                            break;
                        }
                    }
                    if (!hit) break;
                }
                boxX = std::clamp(boxX, safeL, std::max(safeL, safeR - boxW));
                boxY = std::clamp(boxY, safeT, std::max(safeT, safeB - boxH));
                placedOnScreen.push_back({boxX, boxY, boxX + boxW, boxY + boxH});

                const ImVec2 lo(boxX, boxY);
                const ImVec2 hi(boxX + boxW, boxY + boxH);
                const float anchorEdgeX = (lo.x >= l.x) ? lo.x : hi.x;
                const float anchorEdgeY = (lo.y + hi.y) * 0.5f;

                // Subtle diagonal leader tick starting cleanly OUTSIDE the 3-D model silhouette
                const float ldx = anchorEdgeX - l.x;
                const float ldy = anchorEdgeY - l.y;
                const float ldist = std::hypot(ldx, ldy);
                const float leadStart = (isWpn ? 12.0f : 21.0f) * k;
                if (ldist > leadStart + 3.0f * k) {
                    const ImVec2 lp0(l.x + (ldx / ldist) * leadStart, l.y + (ldy / ldist) * leadStart);
                    const ImVec2 lp1(anchorEdgeX, anchorEdgeY);
                    const std::uint32_t leadAlpha = (isWpn && !l.selected) ? 130u : 175u;
                    const ImU32 leadCol = (border & 0x00FFFFFFu) | (leadAlpha << 24);
                    dl->AddLine(lp0, lp1, colour(6, 12, 20, (isWpn && !l.selected) ? 95 : 130), (isWpn && !l.selected ? 1.5f : 2.0f) * k);
                    dl->AddLine(lp0, lp1, leadCol, (isWpn && !l.selected ? 0.80f : 1.0f) * k);
                    dl->AddCircleFilled(lp0, (isWpn && !l.selected ? 1.3f : 1.7f) * k, leadCol, 8);
                }

                // Compact translucent glassmorphic telemetry pill with crisp left force accent stripe
                const ImU32 glassBg = l.severity >= 2 ? colour(158, 28, 26, 204)
                                    : l.severity == 1 ? colour(198, 144, 22, 204)
                                    : l.selected      ? colour(20, 30, 48, 205)
                                    : isWpn           ? colour(32, 24, 10, 165)
                                    : l.iconKind == 2 ? colour(46, 12, 16, 182)
                                    : l.iconKind == 1 ? colour(10, 24, 46, 182)
                                                      : colour(14, 22, 34, 175);
                const ImU32 glassBorder = (border & 0x00FFFFFFu) | ((l.selected ? 235u : (isWpn ? 148u : 172u)) << 24);
                const float roundR = 3.0f * k;
                dl->AddRectFilled(lo, hi, glassBg, roundR);
                dl->AddRectFilled(lo, ImVec2(lo.x + accentBarW, hi.y), border, roundR, ImDrawFlags_RoundCornersLeft);
                dl->AddRect(lo, hi, glassBorder, roundR, 0, (l.selected ? 1.25f : 0.85f) * k);
                const ImVec2 textPos(lo.x + accentBarW + padX, lo.y + (boxH - size.y) * 0.5f);
                if (labelFont) {
                    dl->AddText(labelFont, fontSize, textPos, fg, l.text.c_str());
                } else {
                    dl->AddText(textPos, fg, l.text.c_str());
                }
                hitEntries.push_back({idx, lo, hi, roundR});
                continue;
            }

            // Realistic mode entity / sensor track callout with de-overlap
            const ImVec2 size = ImGui::CalcTextSize(l.text.c_str());
            const float iconSpace = 20.0f * k;
            const float padX = 6.0f * k;
            const float padY = 2.5f * k;
            const float boxW = iconSpace + size.x + padX * 2.0f;
            const float boxH = std::max(size.y + padY * 2.0f, 17.5f * k);
            float boxX = l.x + 12.0f * k;
            float boxY = l.y - boxH * 0.5f;
            if (boxX + boxW > safeR) boxX = std::max(safeL, l.x - 12.0f * k - boxW);
            boxX = std::clamp(boxX, safeL, std::max(safeL, safeR - boxW));
            boxY = std::clamp(boxY, safeT, std::max(safeT, safeB - boxH));
            const float gap = 4.0f * k;
            for (int iter = 0; iter < 8; ++iter) {
                bool hit = false;
                const Box cur{boxX, boxY, boxX + boxW, boxY + boxH};
                for (const auto& b : placedOnScreen) {
                    if (boxesOverlap(cur, b, gap)) {
                        if (b.y1 + gap + boxH <= safeB) boxY = b.y1 + gap;
                        else boxY = std::max(safeT, b.y0 - boxH - gap);
                        hit = true;
                        break;
                    }
                }
                if (!hit) break;
            }
            placedOnScreen.push_back({boxX, boxY, boxX + boxW, boxY + boxH});

            const ImVec2 lo(boxX, boxY);
            const ImVec2 hi(lo.x + boxW, lo.y + boxH);
            const float anchorEdgeX = (lo.x >= l.x) ? lo.x : hi.x;
            const float anchorEdgeY = (lo.y + hi.y) * 0.5f;

            dl->AddRectFilled(lo, hi, bg, 3.5f * k);
            dl->AddRect(lo, hi, border, 3.5f * k, 0, (l.selected ? 1.5f : 1.0f) * k);
            dl->AddLine(ImVec2(l.x, l.y), ImVec2(anchorEdgeX, anchorEdgeY), border, 1.25f * k);

            drawTacticalGlyph(dl, lo.x + padX + 7.2f * k, lo.y + boxH * 0.5f, 6.6f * k, l.glyph, l.iconKind, fg, accent, k);
            dl->AddText(ImVec2(lo.x + padX + iconSpace, lo.y + (boxH - size.y) * 0.5f), fg, l.text.c_str());
            hitEntries.push_back({idx, lo, hi, 3.5f * k});
            continue;
        }

        // Off-screen known entity / radar track: directional viewport edge badge!
        std::string edgeText = l.text;
        if (l.rangeKm >= 0.0f && edgeText.find("km") == std::string::npos) {
            char rBuf[32];
            if (l.rangeKm >= 100.0f) std::snprintf(rBuf, sizeof rBuf, " · %.0f km", static_cast<double>(l.rangeKm));
            else std::snprintf(rBuf, sizeof rBuf, " · %.1f km", static_cast<double>(l.rangeKm));
            edgeText += rBuf;
        }

        const ImVec2 size = ImGui::CalcTextSize(edgeText.c_str());
        const float iconSpace = 19.0f * k;
        const float padX = 6.0f * k;
        const float padY = 3.0f * k;
        const float boxW = iconSpace + size.x + padX * 2.0f;
        const float boxH = std::max(size.y + padY * 2.0f, 17.5f * k);
        const float arrowR = 9.0f * k;

        const float dx = (std::hypot(l.dirX, l.dirY) > 1e-4f) ? l.dirX : 0.0f;
        const float dy = (std::hypot(l.dirX, l.dirY) > 1e-4f) ? l.dirY : 1.0f;

        const float minCx = safeL + boxW * 0.5f + arrowR;
        const float maxCx = std::max(minCx + 1.0f, safeR - boxW * 0.5f - arrowR);
        const float minCy = safeT + boxH * 0.5f + arrowR;
        const float maxCy = std::max(minCy + 1.0f, safeB - boxH * 0.5f - arrowR);
        const float cx0 = (minCx + maxCx) * 0.5f;
        const float cy0 = (minCy + maxCy) * 0.5f;
        const float halfW = std::max(1.0f, (maxCx - minCx) * 0.5f);
        const float halfH = std::max(1.0f, (maxCy - minCy) * 0.5f);

        const float tx = (std::abs(dx) > 1e-5f) ? (halfW / std::abs(dx)) : 1e9f;
        const float ty = (std::abs(dy) > 1e-5f) ? (halfH / std::abs(dy)) : 1e9f;
        const float t = std::min(tx, ty);
        float px = std::clamp(cx0 + dx * t - boxW * 0.5f, safeL + arrowR, std::max(safeL + arrowR, safeR - boxW - arrowR));
        float py = std::clamp(cy0 + dy * t - boxH * 0.5f, safeT + arrowR, std::max(safeT + arrowR, safeB - boxH - arrowR));

        // Gently dodge HUD panels & previously placed edge indicators without jumping off the border
        const float gap = 5.0f * k;
        for (int iter = 0; iter < 12; ++iter) {
            bool hit = false;
            for (const auto& b : placedEdge) {
                if (px < b.x1 + gap && px + boxW + gap > b.x0 && py < b.y1 + gap && py + boxH + gap > b.y0) {
                    if (b.x0 > w * 0.55f && px + boxW > b.x0) {
                        px = std::max(safeL + arrowR, b.x0 - boxW - gap);
                    } else if (b.y0 < h * 0.25f && py < b.y1) {
                        py = std::min(safeB - boxH - arrowR, b.y1 + gap);
                    } else if (b.y0 > h * 0.65f && py + boxH > b.y0) {
                        py = std::max(safeT + arrowR, b.y0 - boxH - gap);
                    } else if (py + boxH + gap + boxH <= safeB - arrowR) {
                        py += boxH + gap;
                    } else {
                        py = std::max(safeT + arrowR, py - boxH - gap);
                    }
                    hit = true;
                    break;
                }
            }
            if (!hit) break;
        }
        px = std::clamp(px, safeL + arrowR, std::max(safeL + arrowR, safeR - boxW - arrowR));
        py = std::clamp(py, safeT + arrowR, std::max(safeT + arrowR, safeB - boxH - arrowR));

        const ImVec2 lo(px, py);
        const ImVec2 hi(px + boxW, py + boxH);
        placedEdge.push_back({lo.x, lo.y, hi.x, hi.y});

        // Draw crisp capsule + rotated outer directional chevron pointing right at the off-screen entity
        dl->AddRectFilled(lo, hi, bg, 4.5f * k);
        dl->AddRect(lo, hi, border, 4.5f * k, 0, (l.selected ? 1.6f : 1.15f) * k);

        const float bcx = (lo.x + hi.x) * 0.5f;
        const float bcy = (lo.y + hi.y) * 0.5f;
        const float ex = (std::abs(dx) > 1e-5f) ? ((boxW * 0.5f) / std::abs(dx)) : 1e9f;
        const float ey = (std::abs(dy) > 1e-5f) ? ((boxH * 0.5f) / std::abs(dy)) : 1e9f;
        const float et = std::min(ex, ey);
        const float tipDist = et + 8.5f * k;
        const float baseDist = et + 2.0f * k;
        const float nx = -dy, ny = dx;
        const float halfWing = 4.6f * k;
        const ImVec2 tip(bcx + dx * tipDist, bcy + dy * tipDist);
        const ImVec2 w0(bcx + dx * baseDist + nx * halfWing, bcy + dy * baseDist + ny * halfWing);
        const ImVec2 w1(bcx + dx * baseDist - nx * halfWing, bcy + dy * baseDist - ny * halfWing);
        dl->AddTriangleFilled(tip, w0, w1, border);

        drawTacticalGlyph(dl, lo.x + padX + 6.8f * k, bcy, 6.2f * k, l.glyph, l.iconKind, fg, accent, k);
        dl->AddText(ImVec2(lo.x + padX + iconSpace, lo.y + (boxH - size.y) * 0.5f), fg, edgeText.c_str());
        hitEntries.push_back({idx, lo, hi, 4.5f * k});
    }

    // Interactive double-click on any entity/track label:
    //  - Non-Free camera (Chase / Orbit / Overview): lock camera onto the clicked entity (or reset view if already locked).
    //  - Free camera: jump Free camera focus directly to that entity / track 3-D viewpoint while remaining in Free mode.
    const LabelHitEntry* hoveredHit = nullptr;
    bool hoveredIsFreeCam = false;
    bool hoveredIsEntity = false;
    bool hoveredAlreadySel = false;
    if (controls_ && !hitEntries.empty()) {
        const ImGuiIO& io = ImGui::GetIO();
        const ImVec2 mp = io.MousePos;
        const bool mouseValid = std::isfinite(mp.x) && std::isfinite(mp.y) && mp.x > -1e5f && mp.y > -1e5f;
        const bool inVp = !plan2 || (mp.x >= clipL && mp.x <= clipR && mp.y >= clipT && mp.y <= clipB);
        const bool uiOwnsMouse = io.WantCaptureMouse || ImGui::IsAnyItemHovered() ||
                                 ImGui::IsWindowHovered(ImGuiHoveredFlags_AnyWindow | ImGuiHoveredFlags_AllowWhenBlockedByPopup);
        const int camModeInt = controls_->cameraMode.load(std::memory_order_relaxed);
        const bool isFreeCam = (camModeInt == static_cast<int>(world::CameraController::Mode::Free));
        hoveredIsFreeCam = isFreeCam;

        if (mouseValid && inVp && !uiOwnsMouse) {
            const float hitPad = 4.0f * k;
            for (auto it = hitEntries.rbegin(); it != hitEntries.rend(); ++it) {
                const Label& lbl = labels_[it->idx];
                const bool hasEntity = (lbl.vehicleSlot >= 0 || lbl.carrierId != 0u);
                const bool interactive = hasEntity || (isFreeCam && lbl.hasWorldPos);
                if (!interactive) continue;
                if (mp.x >= it->lo.x - hitPad && mp.x <= it->hi.x + hitPad &&
                    mp.y >= it->lo.y - hitPad && mp.y <= it->hi.y + hitPad) {
                    hoveredHit = &(*it);
                    hoveredIsEntity = hasEntity;
                    hoveredAlreadySel = lbl.selected;
                    break;
                }
            }

            if (hoveredHit) {
                dl->AddRectFilled(hoveredHit->lo, hoveredHit->hi, colour(255, 255, 255, 24), hoveredHit->rounding);
                dl->AddRect(hoveredHit->lo, hoveredHit->hi, colour(255, 224, 128, 242), hoveredHit->rounding, 1.75f * k, ImDrawFlags_None);
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);

                if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                    const Label& lbl = labels_[hoveredHit->idx];
                    lastLabelClickWallS_ = ImGui::GetTime();
                    lastLabelClickX_ = mp.x;
                    lastLabelClickY_ = mp.y;
                    lastLabelClickSlot_ = lbl.vehicleSlot;
                    lastLabelClickCarrierId_ = lbl.carrierId;
                    lastLabelClickHasPos_ = lbl.hasWorldPos;
                    lastLabelClickWorldPos_[0] = lbl.worldPosEcef[0];
                    lastLabelClickWorldPos_[1] = lbl.worldPosEcef[1];
                    lastLabelClickWorldPos_[2] = lbl.worldPosEcef[2];
                }
            }

            if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                int targetSlot = -1;
                std::uint32_t targetCarrierId = 0u;
                bool targetHasPos = false;
                double targetWorldPos[3] = {0.0, 0.0, 0.0};
                if (hoveredHit) {
                    const Label& lbl = labels_[hoveredHit->idx];
                    targetSlot = lbl.vehicleSlot;
                    targetCarrierId = lbl.carrierId;
                    targetHasPos = lbl.hasWorldPos;
                    targetWorldPos[0] = lbl.worldPosEcef[0];
                    targetWorldPos[1] = lbl.worldPosEcef[1];
                    targetWorldPos[2] = lbl.worldPosEcef[2];
                } else {
                    const double nowS = ImGui::GetTime();
                    const float dragDist = std::hypot(mp.x - lastLabelClickX_, mp.y - lastLabelClickY_);
                    if (nowS - lastLabelClickWallS_ <= 0.55 && dragDist <= 26.0f * k) {
                        targetSlot = lastLabelClickSlot_;
                        targetCarrierId = lastLabelClickCarrierId_;
                        targetHasPos = lastLabelClickHasPos_;
                        targetWorldPos[0] = lastLabelClickWorldPos_[0];
                        targetWorldPos[1] = lastLabelClickWorldPos_[1];
                        targetWorldPos[2] = lastLabelClickWorldPos_[2];
                    }
                }

                if (targetCarrierId != 0u) {
                    const bool sameCar = (controls_->selectedCarrierId.load(std::memory_order_relaxed) == targetCarrierId);
                    controls_->selectedCarrierId.store(targetCarrierId, std::memory_order_relaxed);
                    controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                    if (!isFreeCam && sameCar) {
                        controls_->cameraReset.store(true, std::memory_order_relaxed);
                    }
                    lastLabelClickWallS_ = -10.0;
                } else if (targetSlot >= 0) {
                    const int prevSlot = controls_->selectedVehicle.load(std::memory_order_relaxed);
                    const std::uint32_t prevCar = controls_->selectedCarrierId.load(std::memory_order_relaxed);
                    controls_->selectedCarrierId.store(0u, std::memory_order_relaxed);
                    controls_->selectedVehicle.store(targetSlot, std::memory_order_relaxed);
                    controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                    if (!isFreeCam && prevCar == 0u && prevSlot == targetSlot) {
                        controls_->cameraReset.store(true, std::memory_order_relaxed);
                    }
                    lastLabelClickWallS_ = -10.0;
                } else if (isFreeCam && targetHasPos) {
                    controls_->focusJumpPointEcefX.store(targetWorldPos[0], std::memory_order_relaxed);
                    controls_->focusJumpPointEcefY.store(targetWorldPos[1], std::memory_order_relaxed);
                    controls_->focusJumpPointEcefZ.store(targetWorldPos[2], std::memory_order_relaxed);
                    controls_->focusJumpPointRequested.store(true, std::memory_order_relaxed);
                    lastLabelClickWallS_ = -10.0;
                }
            }
        }
    }

    if (plan2) {
        dl->PopClipRect();
    }

    if (hoveredHit) {
        const char* hint = hoveredIsFreeCam
            ? (hoveredIsEntity ? "双击跳转自由视角至此目标" : "双击跳转自由视角至此航迹")
            : (hoveredAlreadySel ? "已锁定此视角（双击重置观察角）" : "双击锁定此实体视角");
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(9.0f * k, 5.0f * k));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleColor(ImGuiCol_PopupBg, tint(27.0f / 255.0f, 30.0f / 255.0f, 36.0f / 255.0f, 0.96f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(56.0f / 255.0f, 62.0f / 255.0f, 74.0f / 255.0f, 1.0f));
        ImGui::BeginTooltip();
        ImGui::TextUnformatted(hint);
        ImGui::EndTooltip();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(2);
    }
}

void MonitorGui::drawMonitor() const {
    if (controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed)) {
        return;
    }
    const Layout l = layout(controls_.get());
    const float s = l.scale;
    const float barW = std::max(320.0f, l.display.x);
    const float textH = ImGui::GetTextLineHeight();
    const float barH = std::round(std::max(textH + 12.0f * s, 32.0f * s));
    const float btnH = std::round(std::max(textH + 6.0f * s, barH - 8.0f * s));
    const float btnY = std::round((barH - btnH) * 0.5f);
    const float textY = std::round((barH - textH) * 0.5f);
    const bool compact = (barW / s) < 1380.0f;

    // Scheme B: Full-width edge-to-edge ultra-slim studio header (Blender / DaVinci / Cesium style)
    // with Ghost controls, bottom-lit workspace tabs, and flush top-right window controls.
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(barW, barH), ImGuiCond_Always);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(0.047f, 0.067f, 0.098f, 0.91f));

    const ImGuiWindowFlags barFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                                      ImGuiWindowFlags_NoCollapse;
    if (!beginMandatoryPanel("飞行监控###flightsim", barFlags)) {
        ImGui::End();
        ImGui::PopStyleColor(1);
        ImGui::PopStyleVar(4);
        return;
    }

    ImDrawList* dl = ImGui::GetWindowDrawList();
    // Subtle studio top-to-bottom sheen + razor-crisp bottom luminous hairline + soft drop shadow over bright sky.
    dl->AddRectFilledMultiColor(ImVec2(0.0f, 0.0f), ImVec2(barW, barH),
                                colour(18, 25, 36, 236), colour(18, 25, 36, 236),
                                colour(11, 16, 24, 232), colour(11, 16, 24, 232));
    dl->AddLine(ImVec2(0.0f, barH - 0.5f), ImVec2(barW, barH - 0.5f), colour(148, 186, 224, 58), 1.0f);
    ImGui::GetBackgroundDrawList()->AddRectFilledMultiColor(
        ImVec2(0.0f, barH), ImVec2(barW, barH + 7.0f * s),
        colour(0, 0, 0, 56), colour(0, 0, 0, 56), colour(0, 0, 0, 0), colour(0, 0, 0, 0));

    auto studioTooltip = [&](const char* text) {
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(9.0f * s, 6.0f * s));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 5.0f * s);
        ImGui::PushStyleColor(ImGuiCol_PopupBg, tint(0.055f, 0.078f, 0.118f, 0.96f));
        ImGui::PushStyleColor(ImGuiCol_Border, tint(0.32f, 0.45f, 0.62f, 0.48f));
        ImGui::BeginTooltip();
        ImGui::TextUnformatted(text);
        ImGui::EndTooltip();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(2);
    };
    const float popupY = barH + 2.0f * s;

    const float padBtnX = 7.5f * s;
    const float iconR = 5.4f * s;
    const float iconSlotW = 14.5f * s;
    const float iconGap = 4.5f * s;
    const float chevR = 2.8f * s;
    const float chevGap = 4.5f * s;
    const float chevSlotW = 7.5f * s;
    const float iconLw = std::max(1.1f, 1.25f * s);

    auto measureGhost = [&](StudioIcon icon, const char* label, bool hasChevron) -> float {
        const bool hasText = (label && label[0] != '\0');
        const bool hasIcon = (icon != StudioIcon::None);
        if (!hasText && !hasChevron && hasIcon) return btnH + 2.0f * s;
        float w = padBtnX * 2.0f;
        if (hasIcon) w += iconSlotW + (hasText ? iconGap : 0.0f);
        if (hasText) w += ImGui::CalcTextSize(label).x;
        if (hasChevron) w += (hasText || hasIcon ? chevGap : 0.0f) + chevSlotW;
        return std::round(w);
    };

    // accent: 0 = neutral ghost, 1 = cyan active, 2 = teal active, 3 = emerald live CTA, 4 = amber replay accent
    auto drawGhostBtn = [&](const char* id, float x, float w, StudioIcon icon, ImU32 iconTint,
                            const char* label, bool hasChevron, int accent) -> bool {
        ImGui::SetCursorPos(ImVec2(x, btnY));
        const bool clicked = ImGui::InvisibleButton(id, ImVec2(w, btnH));
        const bool hovered = ImGui::IsItemHovered();
        const bool held = ImGui::IsItemActive();

        const ImVec2 lo(x, btnY);
        const ImVec2 hi(x + w, btnY + btnH);
        const float rad = 4.0f * s;
        if (accent == 1) {
            dl->AddRectFilled(lo, hi, held ? colour(30, 96, 142, 185) : hovered ? colour(26, 86, 128, 170) : colour(20, 70, 106, 142), rad);
            dl->AddRect(lo, hi, colour(86, 198, 255, 118), rad, 0, 1.0f);
        } else if (accent == 2) {
            dl->AddRectFilled(lo, hi, held ? colour(18, 102, 108, 185) : hovered ? colour(16, 92, 98, 170) : colour(14, 76, 82, 148), rad);
            dl->AddRect(lo, hi, colour(72, 224, 214, 122), rad, 0, 1.0f);
        } else if (accent == 3) {
            dl->AddRectFilled(lo, hi, held ? colour(14, 104, 78, 220) : hovered ? colour(18, 126, 94, 205) : colour(14, 86, 66, 180), rad);
            dl->AddRect(lo, hi, palette::accentEmerald(hovered ? 240 : 175), rad, 0, 1.0f);
        } else if (accent == 4) {
            dl->AddRectFilled(lo, hi, held ? colour(116, 76, 18, 220) : hovered ? colour(104, 68, 16, 200) : colour(78, 50, 14, 175), rad);
            dl->AddRect(lo, hi, palette::accentAmber(hovered ? 245 : 185), rad, 0, 1.0f);
        } else if (held) {
            dl->AddRectFilled(lo, hi, colour(255, 255, 255, 36), rad);
        } else if (hovered) {
            dl->AddRectFilled(lo, hi, colour(255, 255, 255, 22), rad);
        }

        const ImU32 fg = accent == 1   ? colour(138, 224, 255, 255)
                       : accent == 2   ? colour(124, 242, 232, 255)
                       : accent == 3   ? colour(210, 255, 236, 255)
                       : accent == 4   ? colour(255, 232, 178, 255)
                       : hovered       ? colour(248, 252, 255, 255)
                                       : colour(214, 226, 240, 242);
        const ImU32 icCol = (iconTint != 0u && accent == 0) ? iconTint : fg;
        const bool hasText = (label && label[0] != '\0');
        const bool hasIcon = (icon != StudioIcon::None);
        const float cy = btnY + btnH * 0.5f;

        if (!hasText && !hasChevron && hasIcon) {
            drawStudioIcon(dl, x + w * 0.5f, cy, iconR, icon, icCol, s);
        } else {
            float cx = x + padBtnX;
            if (hasIcon) {
                drawStudioIcon(dl, cx + iconSlotW * 0.5f, cy, iconR, icon, icCol, s);
                cx += iconSlotW + (hasText ? iconGap : 0.0f);
            }
            if (hasText) {
                dl->AddText(ImVec2(cx, btnY + (btnH - textH) * 0.5f), fg, label);
                cx += ImGui::CalcTextSize(label).x;
            }
            if (hasChevron) {
                cx += (hasText || hasIcon ? chevGap : 0.0f);
                drawChevronDown(dl, cx + chevSlotW * 0.5f, cy, chevR,
                                hovered ? colour(220, 234, 248, 220) : colour(148, 170, 196, 175), iconLw);
            }
        }
        return clicked;
    };

    auto countBits = [](std::uint32_t v) noexcept -> unsigned {
        unsigned n = 0u;
        while (v != 0u) {
            n += (v & 1u);
            v >>= 1u;
        }
        return n;
    };

    // Gather live state once for deterministic width planning across Left / Center / Right zones.
    const double fps = controls_->fps.load(std::memory_order_relaxed);
    const double frameMs = controls_->frameMs.load(std::memory_order_relaxed);
    const double sps = controls_->simThroughput.load(std::memory_order_relaxed);
    const double simTime = controls_->simTime.load(std::memory_order_relaxed);
    std::size_t live = 0;
    if (!vehicles_.empty()) {
        for (const auto& v : vehicles_) live += v.alive ? 1 : 0;
    } else if (batch_) {
        live = batch_->states.size();
    }

    int activePreset = std::clamp(controls_->workspacePreset.load(std::memory_order_relaxed), 0, kWorkspacePresetCount - 1);
    const int camMode = std::clamp(controls_->cameraMode.load(std::memory_order_relaxed), 0, world::CameraController::kModeCount - 1);
    bool alignNose = controls_->alignCameraWithNose.load(std::memory_order_relaxed);
    bool followWpn = controls_->followLaunchedWeapon.load(std::memory_order_relaxed);
    std::uint32_t mask = controls_->tacticalOverlayMask.load(std::memory_order_relaxed);
    std::uint32_t engMask = controls_->engineeringOverlayMask.load(std::memory_order_relaxed);
    int fowMode = std::clamp(controls_->fogOfWarMode.load(std::memory_order_relaxed), 0, kFogOfWarModeCount - 1);
    bool clearClouds = controls_->clearCloudsAboveEntities.load(std::memory_order_relaxed);
    const double reqSolar = controls_->solarLocalHours.load(std::memory_order_relaxed);
    const double shownSolar = controls_->activeSolarLocalHours.load(std::memory_order_relaxed);
    const double sunEl = controls_->activeSunElevationDeg.load(std::memory_order_relaxed);
    const double normH = std::fmod(std::max(0.0, shownSolar) + 24.0, 24.0);
    const int dispHr = static_cast<int>(normH) % 24;
    const int dispMin = static_cast<int>(std::floor((normH - std::floor(normH)) * 60.0 + 0.5)) % 60;
    const bool realClock = (reqSolar < -0.5 && reqSolar > -1.5);
    const int curResPreset = std::clamp(controls_->renderResolution.load(std::memory_order_relaxed),
                                        0, kRenderResolutionPresetCount - 1);
    const bool isFullscreen = controls_->windowIsFullscreen.load(std::memory_order_relaxed);
    const EffectiveViewState effView = resolveEffectiveViewState(*controls_);
    const bool isTacview = effView.isTacview;
    std::uint32_t tacFlags = controls_->tacviewFlags.load(std::memory_order_relaxed) & kTacviewAllFlags;
    int ribColor = effView.ribbonColorMode;
    float ribLen = effView.ribbonLengthSeconds;
    bool hubOpen = controls_->scenarioHubOpen.load(std::memory_order_relaxed);

    // Format Right-Zone dynamic button strings & pre-measure exact Right Zone width.
    const char* camShort[] = {"追踪", "环绕", "总览", "自由"};
    char camText[40];
    if (alignNose && (camMode == 0 || camMode == 1)) std::snprintf(camText, sizeof camText, "%s·视线", camShort[camMode]);
    else std::snprintf(camText, sizeof camText, "%s", camShort[camMode]);

    const char* viewPillLabel = isTacview ? "Tacview" : "写实";
    const float viewPillW = measureGhost(StudioIcon::Tacview, viewPillLabel, false);
    const float viewDropW = std::round(18.0f * s);
    const float viewGroupW = viewPillW + viewDropW;

    const unsigned activeLayerCount = countBits(mask) + countBits(engMask) + (clearClouds ? 1u : 0u) +
                                      (effView.stripClouds ? 1u : 0u) + (effView.stripSmoke ? 1u : 0u) +
                                      (effView.showRibbons ? 1u : 0u);
    char layerText[40];
    if (activeLayerCount > 0u) {
        std::snprintf(layerText, sizeof layerText, compact ? "图层 (%u)" : "3-D 图层 (%u)", activeLayerCount);
    } else {
        std::snprintf(layerText, sizeof layerText, "%s", compact ? "图层" : "3-D 图层");
    }

    const char* fowLabels[3] = {"真值", "迷雾", "分屏"};
    const StudioIcon fowIcons[3] = {StudioIcon::EyeTruth, StudioIcon::EyeFog, StudioIcon::EyeSplit};

    const int curWeather = controls_->weatherPreset.load(std::memory_order_relaxed);
    const int curSeaTop = std::clamp(controls_->seaState.load(std::memory_order_relaxed), 0, 6);
    char clockText[64];
    if (!compact && curWeather >= 0 && curWeather < kWeatherPresetCount) {
        std::snprintf(clockText, sizeof clockText, "%02d:%02d · %s · %d级", dispHr, dispMin,
                      weatherPresetLabelZh(curWeather), curSeaTop);
    } else if (!compact) {
        std::snprintf(clockText, sizeof clockText, "%02d:%02d · 光照/海况", dispHr, dispMin);
    } else {
        std::snprintf(clockText, sizeof clockText, "%02d:%02d", dispHr, dispMin);
    }

    const bool mcpOn = controls_->mcpOnline.load(std::memory_order_relaxed);
    const int mcpPort = controls_->mcpPort.load(std::memory_order_relaxed);
    char mcpText[32];
    if (mcpOn) std::snprintf(mcpText, sizeof mcpText, "MCP :%d", mcpPort > 0 ? mcpPort : 19540);
    else std::snprintf(mcpText, sizeof mcpText, "MCP 离线");

    const char* resShortLabels[3] = {"1K", "2K", "4K"};
    const char* settingsText = compact ? "" : resShortLabels[curResPreset];

    const float gapTool = 2.0f * s;
    const float sepPad = 6.0f * s;
    const float mcpW = compact ? 0.0f : measureGhost(StudioIcon::McpNode, mcpText, false);
    const float camW = measureGhost(StudioIcon::Camera, camText, true);
    const float resetW = measureGhost(StudioIcon::Reset, "", false);
    const float layerW = measureGhost(StudioIcon::Layers, layerText, false);
    const float fowW = compact ? 0.0f : measureGhost(fowIcons[fowMode], fowLabels[fowMode], false);
    const float clockW = measureGhost(sunEl >= -2.0 ? StudioIcon::Sun : StudioIcon::Moon, clockText, true);
    const float gearW = measureGhost(StudioIcon::Gear, settingsText, false);
    const float winBtnW = std::round((compact ? 30.0f : 36.0f) * s);
    const float winGroupW = isFullscreen ? (winBtnW * 3.0f) : 0.0f;

    const float rightZoneW = (compact ? 0.0f : (mcpW + sepPad * 2.0f)) +
                             viewGroupW + sepPad * 2.0f + camW + gapTool + resetW + sepPad * 2.0f + layerW +
                             (compact ? 0.0f : (gapTool + fowW)) + sepPad * 2.0f +
                             clockW + gapTool + gearW + (isFullscreen ? (sepPad * 2.0f + winGroupW) : (8.0f * s));
    const float rightZoneX = std::max(0.0f, barW - rightZoneW);

    // Pre-measure Center Zone (Workspace Underline Tabs + "+ 面板").
    const struct PresetDef {
        WorkspacePreset id;
        const char* label;
        const char* tip;
    } presets[] = {
        {WorkspacePreset::Clean,    "纯净", "纯观战模式（关闭全部侧边与底栏面板，零遮挡）"},
        {WorkspacePreset::AirRadar, "空战", "机载雷达 / 导引头 + 原生信号级多普勒（可用时）+ 载具列表"},
        {WorkspacePreset::Avionics, "航电", "完整座舱航电组：雷达 + 信号级 R-D + 360° RWR + HSD/火控挂载 + 载具列表"},
        {WorkspacePreset::Flight,   "飞控", "主飞行仪表 (PFD) + 舵面示意 + 多发推进仪表 + 载具列表"},
    };
    const float tabPadX = (compact ? 8.5f : 11.0f) * s;
    float tabWidths[4] = {};
    float centerTabsW = 0.0f;
    for (int i = 0; i < 4; ++i) {
        if (compact && presets[i].id == WorkspacePreset::Avionics) continue;
        tabWidths[i] = std::round(ImGui::CalcTextSize(presets[i].label).x + tabPadX * 2.0f);
        centerTabsW += tabWidths[i] + 2.0f * s;
    }
    const char* panelBtnText = compact ? "" : "面板";
    const float panelBtnW = measureGhost(StudioIcon::Plus, panelBtnText, false);
    const float centerW = centerTabsW + 3.0f * s + panelBtnW;

    // Maximum X budget for Left Zone before it would push Center Zone into Right Zone.
    const float leftHardLimitX = std::max(120.0f * s, rightZoneX - centerW - 18.0f * s);
    float curX = 11.0f * s;

    // =========================================================================
    // LEFT ZONE: FPS Status | Focus Vehicle Selector | Inline Telemetry | World
    // =========================================================================
    {
        const float dotR = 3.2f * s;
        const ImU32 dotCol = fps >= 55.0 ? colour(61, 224, 131, 255)
                           : fps >= 30.0 ? colour(245, 182, 56, 255)
                                         : colour(242, 87, 87, 255);
        const ImU32 fpsCol = fps >= 55.0 ? colour(156, 232, 188, 255)
                           : fps >= 30.0 ? colour(255, 200, 72, 255)
                                         : colour(255, 102, 92, 255);
        char fpsBuf[24];
        if (compact) std::snprintf(fpsBuf, sizeof fpsBuf, "%.0f", fps);
        else std::snprintf(fpsBuf, sizeof fpsBuf, "%.0f FPS", fps);
        const float fpsTextW = ImGui::CalcTextSize(fpsBuf).x;
        const float fpsBlockW = dotR * 2.0f + 5.5f * s + fpsTextW;

        ImGui::SetCursorPos(ImVec2(curX, btnY));
        ImGui::InvisibleButton("##fps_ind", ImVec2(fpsBlockW, btnH));
        if (ImGui::IsItemHovered()) {
            char tip[64];
            std::snprintf(tip, sizeof tip, "帧耗时 %.1f ms · %.0f 步/s", frameMs, sps);
            studioTooltip(tip);
        }

        dl->AddCircleFilled(ImVec2(curX + dotR, barH * 0.5f), dotR, dotCol, 12);
        dl->AddText(ImVec2(curX + dotR * 2.0f + 5.5f * s, textY), fpsCol, fpsBuf);
        curX += fpsBlockW;
    }

    // Simulation-layer compute latency / stutter indicator directly to the right of FPS.
    {
        const int simHealth = controls_->simHealthState.load(std::memory_order_relaxed);
        const double simAvgMs = controls_->simStepAvgMs.load(std::memory_order_relaxed);
        const double simPeakMs = controls_->simStepPeakMs.load(std::memory_order_relaxed);
        const double simBudgetMs = controls_->simStepBudgetMs.load(std::memory_order_relaxed);
        const double simRtfVal = controls_->simRtf.load(std::memory_order_relaxed);
        const double simAgeS = controls_->simAgeSeconds.load(std::memory_order_relaxed);
        char simBuf[64];
        simBuf[0] = '\0';
        char simTip[256];
        simTip[0] = '\0';
        ImU32 simDotCol = colour(148, 163, 184, 255);
        ImU32 simTxtCol = colour(186, 198, 214, 255);
        if (simHealth >= 1 && simHealth <= 4) {
            const char* stateLbl = (simHealth == 1) ? "流畅"
                                 : (simHealth == 2) ? "偏慢"
                                 : (simHealth == 3) ? "卡顿"
                                                    : "停滞";
            if (simHealth == 1) {
                simDotCol = colour(61, 224, 131, 255);
                simTxtCol = colour(156, 232, 188, 255);
                if (simAvgMs > 0.05) {
                    if (compact) std::snprintf(simBuf, sizeof simBuf, "仿真 %.1fms", simAvgMs);
                    else std::snprintf(simBuf, sizeof simBuf, "仿真流畅 %.1fms", simAvgMs);
                } else if (simRtfVal > 0.01) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真流畅 %.2fx", simRtfVal);
                } else {
                    std::snprintf(simBuf, sizeof simBuf, "仿真流畅");
                }
            } else if (simHealth == 2) {
                simDotCol = colour(245, 182, 56, 255);
                simTxtCol = colour(255, 204, 86, 255);
                if (simBudgetMs > 0.1 && simPeakMs >= 1.8 * simBudgetMs && simAvgMs < 0.85 * simBudgetMs) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真偶卡 %.0fms", simPeakMs);
                } else if (simRtfVal > 0.01 && simRtfVal < 0.92 && simAvgMs > 0.05) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真偏慢 %.2fx·%.1fms", simRtfVal, simAvgMs);
                } else if (simAvgMs > 0.05) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真偏慢 %.1fms", simAvgMs);
                } else {
                    std::snprintf(simBuf, sizeof simBuf, "仿真偏慢");
                }
            } else if (simHealth == 3) {
                simDotCol = colour(242, 87, 87, 255);
                simTxtCol = colour(255, 118, 110, 255);
                if (simRtfVal > 0.01 && simRtfVal < 0.85 && simAvgMs > 0.05) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真卡顿 %.2fx·%.0fms", simRtfVal, simAvgMs);
                } else if (simBudgetMs > 0.1 && simPeakMs >= 3.0 * simBudgetMs && simAvgMs < simBudgetMs) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真卡顿 峰值%.0fms", simPeakMs);
                } else if (simAvgMs > 0.05) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真卡顿 %.0fms", simAvgMs);
                } else if (simRtfVal > 0.01) {
                    std::snprintf(simBuf, sizeof simBuf, "仿真卡顿 %.2fx", simRtfVal);
                } else {
                    std::snprintf(simBuf, sizeof simBuf, "仿真卡顿");
                }
            } else {
                simDotCol = colour(242, 87, 87, 255);
                simTxtCol = colour(255, 118, 110, 255);
                std::snprintf(simBuf, sizeof simBuf, "仿真停滞 %.1fs", simAgeS);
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
            simDotCol = colour(245, 182, 56, 255);
            simTxtCol = colour(186, 198, 214, 255);
            std::snprintf(simBuf, sizeof simBuf, "仿真暂停");
            std::snprintf(simTip, sizeof simTip, "仿真层已暂停（按 Space 继续）");
        }
        if (simBuf[0] != '\0') {
            const float dotR = 3.0f * s;
            const float simTextW = ImGui::CalcTextSize(simBuf).x;
            const float simBlockW = dotR * 2.0f + 5.0f * s + simTextW;
            if (curX + sepPad * 2.0f + simBlockW <= leftHardLimitX) {
                curX += sepPad;
                drawStudioHairline(dl, curX, barH, s);
                curX += sepPad;
                ImGui::SetCursorPos(ImVec2(curX, btnY));
                ImGui::InvisibleButton("##sim_health_ind", ImVec2(simBlockW, btnH));
                if (ImGui::IsItemHovered() && simTip[0] != '\0') {
                    studioTooltip(simTip);
                }
                dl->AddCircleFilled(ImVec2(curX + dotR, barH * 0.5f), dotR, simDotCol, 12);
                dl->AddText(ImVec2(curX + dotR * 2.0f + 5.0f * s, textY), simTxtCol, simBuf);
                curX += simBlockW;
            }
        }
    }

    // Live Scenario Workbench quick-entry button ("场景工作台 [Esc]")
    {
        const char* hubTxt = compact ? "工作台" : "场景工作台";
        const float hubW = measureGhost(StudioIcon::ScenarioHub, hubTxt, false);
        if (curX + sepPad * 2.0f + hubW <= leftHardLimitX) {
            curX += sepPad;
            drawStudioHairline(dl, curX, barH, s);
            curX += sepPad;
            if (drawGhostBtn("##scenario_hub_btn", curX, hubW, StudioIcon::ScenarioHub,
                             colour(96, 212, 255, 245), hubTxt, false, hubOpen ? 1 : 0)) {
                hubOpen = !hubOpen;
                controls_->scenarioHubOpen.store(hubOpen, std::memory_order_relaxed);
            }
            if (ImGui::IsItemHovered()) {
                studioTooltip("打开 / 关闭实时场景工作台 [Esc]（Python 实时计算脚本 · 衍生回放 · MCP 同步）");
            }
            curX += hubW;
        }
    }

    // Prominent Execution Mode Pill: Clear distinction between Real-Time Calculation (emerald)
    // and Derived Child Replay (amber-gold), with 1-click Restart Live / Switch Back to Live buttons!
    const double rStartTop = controls_->replayStart.load(std::memory_order_relaxed);
    const double rEndTop = controls_->replayEnd.load(std::memory_order_relaxed);
    const bool isDerivedReplayMode = execCtx_.isDerivedReplay || (!source_.mirror && (rEndTop > rStartTop));
    {
        auto trimToWidth = [&](std::string text, float maxPx) -> std::string {
            if (maxPx <= 32.0f || ImGui::CalcTextSize(text.c_str()).x <= maxPx) return text;
            while (text.size() > 3u && ImGui::CalcTextSize((text + "...").c_str()).x > maxPx) {
                while (!text.empty() && (static_cast<unsigned char>(text.back()) & 0xC0u) == 0x80u) {
                    text.pop_back();
                }
                if (!text.empty()) text.pop_back();
            }
            return text + "...";
        };

        std::string sceneTitle = execCtx_.scenarioTitle;
        if (sceneTitle.empty()) {
            if (isDerivedReplayMode) {
                sceneTitle = aircraft_;
                const std::string pfx = "回放: ";
                if (sceneTitle.rfind(pfx, 0) == 0) sceneTitle = sceneTitle.substr(pfx.size());
            } else if (source_.mirror && source_.attached && !source_.world.empty()) {
                sceneTitle = source_.world;
            } else {
                sceneTitle = aircraft_;
            }
        }

        std::string pillLabel;
        if (isDerivedReplayMode) {
            pillLabel = "衍生回放";
            if (!sceneTitle.empty()) {
                pillLabel += " · 源自: " + sceneTitle;
                if (!execCtx_.childRunId.empty()) pillLabel += " / " + execCtx_.childRunId;
            }
        } else {
            pillLabel = "实时计算中";
            if (!sceneTitle.empty()) pillLabel += " · " + sceneTitle;
            if (execCtx_.hasSeed) {
                char seedPart[40];
                std::snprintf(seedPart, sizeof seedPart, " (Seed: %llu)",
                              static_cast<unsigned long long>(execCtx_.seed));
                pillLabel += seedPart;
            }
            if (execCtx_.isRecordingDerived) {
                pillLabel += " · 录制中";
            }
        }

        const char* actBtnLabel = isDerivedReplayMode ? (compact ? "切回实时" : "切回实时计算")
                                                      : (compact ? "重启推演" : "重启实时推演");
        const StudioIcon actBtnIcon = isDerivedReplayMode ? StudioIcon::PlayLive : StudioIcon::Reset;
        const float actBtnW = measureGhost(actBtnIcon, actBtnLabel, false);

        const float modeAvail = leftHardLimitX - (curX + sepPad * 2.0f);
        if (modeAvail > 96.0f * s) {
            curX += sepPad;
            drawStudioHairline(dl, curX, barH, s);
            curX += sepPad;

            const bool showActBtn = (modeAvail >= actBtnW + 110.0f * s);
            const float pillBudget = std::min(compact ? 220.0f * s : 390.0f * s,
                                              showActBtn ? (modeAvail - actBtnW - 6.0f * s) : modeAvail);
            const float iconArea = 16.0f * s;
            const std::string shownPill = trimToWidth(pillLabel, std::max(44.0f * s, pillBudget - padBtnX * 2.0f - iconArea));
            const float pillW = std::min(pillBudget, std::round(padBtnX * 2.0f + iconArea + ImGui::CalcTextSize(shownPill.c_str()).x));

            ImGui::SetCursorPos(ImVec2(curX, btnY));
            ImGui::InvisibleButton("##exec_mode_pill", ImVec2(pillW, btnH));
            const bool pillHov = ImGui::IsItemHovered();

            const ImVec2 pLo(curX, btnY);
            const ImVec2 pHi(curX + pillW, btnY + btnH);
            const float pRad = 5.0f * s;
            const float pCy = btnY + btnH * 0.5f;
            if (isDerivedReplayMode) {
                dl->AddRectFilled(pLo, pHi, palette::replayAmberBg(226), pRad);
                dl->AddRect(pLo, pHi, palette::accentAmber(pillHov ? 255 : 210), pRad, 0, 1.15f);
                drawStudioIcon(dl, curX + padBtnX + 4.8f * s, pCy, 5.0f * s,
                               StudioIcon::ReplayHalf, palette::accentAmber(255), s);
                dl->AddText(ImVec2(curX + padBtnX + iconArea, textY), colour(255, 232, 174, 255), shownPill.c_str());
                if (pillHov) {
                    char tip[224];
                    std::snprintf(tip, sizeof tip, "当前正在播放衍生回放（非实时物理计算）\n%s\n点击右侧「切回实时计算」立即重新启动实时推演",
                                  pillLabel.c_str());
                    studioTooltip(tip);
                }
            } else {
                const float pulse = 0.65f + 0.35f * static_cast<float>(std::sin(ImGui::GetTime() * 4.0));
                const int dotA = static_cast<int>(std::clamp(pulse * 255.0f, 150.0f, 255.0f));
                dl->AddRectFilled(pLo, pHi, palette::liveEmeraldBg(222), pRad);
                dl->AddRect(pLo, pHi, palette::accentEmerald(pillHov ? 250 : 190), pRad, 0, 1.15f);
                dl->AddCircleFilled(ImVec2(curX + padBtnX + 4.5f * s, pCy), 3.6f * s,
                                    palette::accentEmerald(dotA), 12);
                dl->AddText(ImVec2(curX + padBtnX + iconArea, textY), colour(198, 255, 228, 255), shownPill.c_str());
                if (pillHov) {
                    char tip[224];
                    std::snprintf(tip, sizeof tip, "当前处于 1x 实时物理计算模式\n%s", pillLabel.c_str());
                    studioTooltip(tip);
                }
            }
            curX += pillW;

            if (showActBtn) {
                curX += 5.0f * s;
                if (isDerivedReplayMode) {
                    if (drawGhostBtn("##switch_live_btn", curX, actBtnW, StudioIcon::PlayLive,
                                     palette::accentEmerald(255), actBtnLabel, false, 3)) {
                        controls_->switchToLiveRequested.store(true, std::memory_order_relaxed);
                    }
                    if (ImGui::IsItemHovered()) {
                        studioTooltip("退出衍生回放，立即切回父实时场景的 1x 实时物理计算");
                    }
                } else {
                    if (drawGhostBtn("##restart_live_btn", curX, actBtnW, StudioIcon::Reset,
                                     palette::accentEmerald(245), actBtnLabel, false, 0)) {
                        controls_->restartLiveRequested.store(true, std::memory_order_relaxed);
                    }
                    if (ImGui::IsItemHovered()) {
                        studioTooltip("立即重启当前实时场景物理推演");
                    }
                }
                curX += actBtnW;
            }
        }
    }

    // Focus target quick-switch Ghost button with faction tactical silhouette glyph
    if (batch_ && !batch_->states.empty() && (curX + sepPad * 2.0f + 78.0f * s <= leftHardLimitX)) {
        const int nVeh = static_cast<int>(batch_->states.size());
        const int sel = std::clamp(controls_->selectedVehicle.load(std::memory_order_relaxed), 0, nVeh - 1);
        const auto& st = batch_->states[static_cast<std::size_t>(sel)];
        const auto* meta = static_cast<std::size_t>(sel) < vehicles_.size() ? &vehicles_[static_cast<std::size_t>(sel)] : nullptr;
        char fallbackName[32];
        std::snprintf(fallbackName, sizeof fallbackName, "v%d", sel);
        const char* rawName = (meta && !meta->name.empty()) ? meta->name.c_str() : fallbackName;

        curX += sepPad;
        drawStudioHairline(dl, curX, barH, s);
        curX += sepPad;

        const LabelGlyph curGlyph = meta ? classifyVehicleGlyph(meta->type, meta->name)
                                         : classifyVehicleGlyph(aircraft_, rawName);
        const std::uint8_t curIk = meta ? inferListIconKind(*meta, curGlyph) : 1u;
        const ImU32 glyphAcc = glyphAccentFor(curGlyph, curIk, 0, true);
        const float nameMaxW = std::max(54.0f * s, std::min(compact ? 118.0f * s : 190.0f * s, leftHardLimitX - curX - 42.0f * s));
        std::string shownName(rawName);
        if (ImGui::CalcTextSize(shownName.c_str()).x > nameMaxW && shownName.size() > 4u) {
            while (shownName.size() > 4u && ImGui::CalcTextSize((shownName + "...").c_str()).x > nameMaxW) {
                while (!shownName.empty() && (static_cast<unsigned char>(shownName.back()) & 0xC0u) == 0x80u) {
                    shownName.pop_back();
                }
                if (!shownName.empty()) shownName.pop_back();
            }
            shownName += "...";
        }

        const float focusTextW = ImGui::CalcTextSize(shownName.c_str()).x;
        const float focusW = std::round(padBtnX * 2.0f + iconSlotW + iconGap + focusTextW + chevGap + chevSlotW);
        ImGui::SetCursorPos(ImVec2(curX, btnY));
        if (ImGui::InvisibleButton("##focus_btn", ImVec2(focusW, btnH))) ImGui::OpenPopup("focus_vehicle_popup");
        const bool focHov = ImGui::IsItemHovered();
        const bool focAct = ImGui::IsItemActive();
        if (focAct) dl->AddRectFilled(ImVec2(curX, btnY), ImVec2(curX + focusW, btnY + btnH), colour(255, 255, 255, 34), 4.0f * s);
        else if (focHov) dl->AddRectFilled(ImVec2(curX, btnY), ImVec2(curX + focusW, btnY + btnH), colour(255, 255, 255, 22), 4.0f * s);

        drawTacticalGlyph(dl, curX + padBtnX + iconSlotW * 0.5f, barH * 0.5f, 5.6f * s,
                          curGlyph, curIk, colour(246, 250, 255, 255), glyphAcc, s);
        dl->AddText(ImVec2(curX + padBtnX + iconSlotW + iconGap, textY), colour(248, 252, 255, 255), shownName.c_str());
        drawChevronDown(dl, curX + focusW - padBtnX - chevSlotW * 0.5f, barH * 0.5f, chevR,
                        focHov ? colour(224, 236, 250, 225) : colour(148, 170, 196, 175), iconLw);
        if (focHov) {
            char tip[160];
            std::snprintf(tip, sizeof tip, "当前聚焦：%s（点击切换或按 Tab 轮切）", rawName);
            studioTooltip(tip);
        }
        const float focusAnchorX = curX;
        curX += focusW;

        if (beginStudioPopup("focus_vehicle_popup", focusAnchorX, popupY, s)) {
            ImGui::TextDisabled("聚焦载具（%zu 架在空）", live);
            ImGui::Separator();
            for (int i = 0; i < nVeh; ++i) {
                const bool hasMeta = static_cast<std::size_t>(i) < vehicles_.size();
                if (hasMeta && !vehicles_[static_cast<std::size_t>(i)].alive) continue;
                const LabelGlyph g = hasMeta
                    ? classifyVehicleGlyph(vehicles_[static_cast<std::size_t>(i)].type, vehicles_[static_cast<std::size_t>(i)].name)
                    : classifyVehicleGlyph(aircraft_, "");
                const std::uint8_t ik = hasMeta ? inferListIconKind(vehicles_[static_cast<std::size_t>(i)], g) : 1u;
                const ImVec2 rowPos = ImGui::GetCursorScreenPos();
                const float rowH = ImGui::GetTextLineHeight();
                char rowLabel[144];
                char fbRow[24];
                std::snprintf(fbRow, sizeof fbRow, "v%d", i);
                const char* nm = (hasMeta && !vehicles_[static_cast<std::size_t>(i)].name.empty())
                                     ? vehicles_[static_cast<std::size_t>(i)].name.c_str()
                                     : fbRow;
                const char* tp = (hasMeta && !vehicles_[static_cast<std::size_t>(i)].type.empty())
                                     ? vehicles_[static_cast<std::size_t>(i)].type.c_str()
                                     : aircraft_.c_str();
                std::snprintf(rowLabel, sizeof rowLabel, "     %s  [%s]###foc_%d", nm, tp, i);
                if (ImGui::Selectable(rowLabel, i == sel)) {
                    controls_->selectedVehicle.store(i, std::memory_order_relaxed);
                    controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                }
                drawTacticalGlyph(ImGui::GetWindowDrawList(), rowPos.x + 8.0f * s, rowPos.y + rowH * 0.5f,
                                  5.8f * s, g, ik, colour(242, 247, 255, 255), glyphAccentFor(g, ik, 0, i == sel), s);
            }
            endStudioPopup();
        }

        // Clean studio inline telemetry ("ALT 9990m  TAS 976m/s  HDG 076°") when horizontal space allows.
        if (!compact) {
            char altV[24], spdV[24], hdgV[16];
            std::snprintf(altV, sizeof altV, "%.0fm", st.altitudeMslM);
            std::snprintf(spdV, sizeof spdV, "%.0fm/s", st.airspeedTrueMs);
            std::snprintf(hdgV, sizeof hdgV, "%03.0f°", std::fmod(units::radiansToDegrees(st.eulerRad[2]) + 360.0, 360.0));
            const float lblGap = 3.0f * s;
            const float grpGap = 9.0f * s;
            const float telemW = 8.0f * s +
                ImGui::CalcTextSize("ALT").x + lblGap + ImGui::CalcTextSize(altV).x + grpGap +
                ImGui::CalcTextSize("TAS").x + lblGap + ImGui::CalcTextSize(spdV).x + grpGap +
                ImGui::CalcTextSize("HDG").x + lblGap + ImGui::CalcTextSize(hdgV).x;
            if (curX + telemW < leftHardLimitX) {
                const ImU32 dimCol = colour(114, 138, 166, 220);
                const ImU32 valCol = colour(224, 236, 248, 245);
                curX += 8.0f * s;
                auto drawPair = [&](const char* key, const char* val) {
                    dl->AddText(ImVec2(curX, textY), dimCol, key);
                    curX += ImGui::CalcTextSize(key).x + lblGap;
                    dl->AddText(ImVec2(curX, textY), valCol, val);
                    curX += ImGui::CalcTextSize(val).x;
                };
                drawPair("ALT", altV);
                curX += grpGap;
                drawPair("TAS", spdV);
                curX += grpGap;
                drawPair("HDG", hdgV);
            }
        }
    }

    // Mirror world status or Demo-only compact playback controls (auto-hides gracefully if width is tight).
    const double rStart = controls_->replayStart.load(std::memory_order_relaxed);
    const double rEnd = controls_->replayEnd.load(std::memory_order_relaxed);
    if (source_.mirror) {
        const float worldAnchorX = curX;
        if (!source_.attached) {
            const char* waitTxt = source_.available.empty() ? "等待仿真" : "接入仿真";
            const float wW = measureGhost(StudioIcon::None, waitTxt, !source_.available.empty());
            if (curX + sepPad * 2.0f + wW <= leftHardLimitX) {
                curX += sepPad;
                drawStudioHairline(dl, curX, barH, s);
                curX += sepPad;
                if (drawGhostBtn("##wait_world", curX, wW, StudioIcon::None, 0u, waitTxt, !source_.available.empty(), 0) &&
                    !source_.available.empty()) {
                    ImGui::OpenPopup("mirror_world_popup");
                }
                curX += wW;
            }
        } else {
            char wTxt[96];
            if (!source_.publisherAlive) std::snprintf(wTxt, sizeof wTxt, "%s · 已退出", source_.world.c_str());
            else if (source_.ageSeconds > 2.0) std::snprintf(wTxt, sizeof wTxt, "%s · 停更", source_.world.c_str());
            else std::snprintf(wTxt, sizeof wTxt, "%s · %.0fs", source_.world.c_str(), source_.simTime);
            const bool multiW = source_.available.size() > 1u;
            const float wW = measureGhost(StudioIcon::None, wTxt, multiW);
            if (curX + sepPad * 2.0f + wW <= leftHardLimitX) {
                curX += sepPad;
                drawStudioHairline(dl, curX, barH, s);
                curX += sepPad;
                if (drawGhostBtn("##world_btn", curX, wW, StudioIcon::None, 0u, wTxt, multiW, 0) && multiW) {
                    ImGui::OpenPopup("mirror_world_popup");
                }
                if (!source_.publisherAlive || source_.ageSeconds > 2.0) {
                    const ImU32 warnC = !source_.publisherAlive ? colour(255, 96, 86, 255) : colour(255, 198, 64, 255);
                    dl->AddRect(ImVec2(curX, btnY), ImVec2(curX + wW, btnY + btnH), warnC, 4.0f * s, 0, 1.0f);
                }
                curX += wW;
            }
        }
        if (beginStudioPopup("mirror_world_popup", worldAnchorX, popupY, s)) {
            for (std::size_t i = 0; i < source_.available.size(); ++i) {
                const bool sel = (source_.available[i] == source_.world);
                if (ImGui::Selectable(source_.available[i].c_str(), sel) && !sel)
                    controls_->attachWorld.store(static_cast<int>(i), std::memory_order_relaxed);
            }
            endStudioPopup();
        }
    } else if (!(rEnd > rStart)) {
        bool paused = controls_->paused.load(std::memory_order_relaxed);
        const char* pTxt = paused ? "继续" : "暂停";
        const float pW = measureGhost(StudioIcon::None, pTxt, false);
        const float stepW = measureGhost(StudioIcon::None, "单步", false);
        if (curX + sepPad * 2.0f + pW + gapTool + stepW <= leftHardLimitX) {
            curX += sepPad;
            drawStudioHairline(dl, curX, barH, s);
            curX += sepPad;
            if (drawGhostBtn("##demo_pause", curX, pW, StudioIcon::None, 0u, pTxt, false, paused ? 1 : 0)) {
                controls_->paused.store(!paused, std::memory_order_relaxed);
            }
            curX += pW + gapTool;
            if (drawGhostBtn("##demo_step", curX, stepW, StudioIcon::None, 0u, "单步", false, 0)) {
                controls_->singleStep.store(true, std::memory_order_relaxed);
            }
            curX += stepW;
            if (!compact) {
                char tTxt[24];
                std::snprintf(tTxt, sizeof tTxt, "T+%.1fs", simTime);
                const float tW = ImGui::CalcTextSize(tTxt).x + 8.0f * s;
                if (curX + tW <= leftHardLimitX) {
                    dl->AddText(ImVec2(curX + 6.0f * s, textY), colour(128, 152, 180, 220), tTxt);
                    curX += tW;
                }
            }
        }
    }

    // =========================================================================
    // CENTER ZONE: Studio Underline Workspace Tabs + "+ 面板"
    // =========================================================================
    const float idealCenterX = std::round((barW - centerW) * 0.5f);
    const float minCenterX = curX + 10.0f * s;
    const float maxCenterX = std::max(minCenterX, rightZoneX - centerW - 10.0f * s);
    float cx = std::clamp(idealCenterX, minCenterX, maxCenterX);

    for (int i = 0; i < 4; ++i) {
        if (compact && presets[i].id == WorkspacePreset::Avionics) continue;
        const float tw = tabWidths[i];
        const bool isAct = (activePreset == static_cast<int>(presets[i].id));
        char tabId[32];
        std::snprintf(tabId, sizeof tabId, "##ws_tab_%d", i);
        ImGui::SetCursorPos(ImVec2(cx, 0.0f));
        if (ImGui::InvisibleButton(tabId, ImVec2(tw, barH))) {
            activePreset = static_cast<int>(presets[i].id);
            controls_->workspacePreset.store(activePreset, std::memory_order_relaxed);
            controls_->customPanelMask.store(panelsForWorkspace(presets[i].id, 0u), std::memory_order_relaxed);
        }
        const bool hov = ImGui::IsItemHovered();
        if (hov && !isAct) {
            dl->AddRectFilled(ImVec2(cx + 2.0f * s, btnY), ImVec2(cx + tw - 2.0f * s, btnY + btnH),
                              colour(255, 255, 255, 18), 4.0f * s);
        }
        const ImVec2 lblSz = ImGui::CalcTextSize(presets[i].label);
        const ImU32 lblCol = isAct ? colour(250, 253, 255, 255)
                           : hov   ? colour(232, 242, 252, 248)
                                   : colour(154, 174, 198, 232);
        dl->AddText(ImVec2(cx + (tw - lblSz.x) * 0.5f, textY), lblCol, presets[i].label);
        if (isAct) {
            const float barThick = std::max(2.0f, 2.2f * s);
            const float inset = 5.0f * s;
            dl->AddRectFilled(ImVec2(cx + inset, barH - barThick), ImVec2(cx + tw - inset, barH),
                              colour(56, 174, 255, 255), barThick * 0.5f);
        }
        if (hov) studioTooltip(presets[i].tip);
        cx += tw + 2.0f * s;
    }

    cx += 3.0f * s;
    const bool isCustomOrExt = (activePreset == static_cast<int>(WorkspacePreset::Custom) ||
                                activePreset == static_cast<int>(WorkspacePreset::Emso) ||
                                activePreset == static_cast<int>(WorkspacePreset::Weapon) ||
                                (compact && activePreset == static_cast<int>(WorkspacePreset::Avionics)));
    if (drawGhostBtn("##workspace_plugins_btn", cx, panelBtnW, StudioIcon::Plus, 0u, panelBtnText, false, isCustomOrExt ? 1 : 0)) {
        ImGui::OpenPopup("workspace_plugins_popup");
    }
    if (ImGui::IsItemHovered()) studioTooltip("定制多功能座舱面板与预设");

    if (beginStudioPopup("workspace_plugins_popup", cx, popupY, s)) {
        ImGui::TextDisabled("座舱多功能面板（100%% 真实原生数据，关闭即零开销）");
        if (ImGui::SmallButton("全航电预设")) {
            controls_->workspacePreset.store(static_cast<int>(WorkspacePreset::Avionics), std::memory_order_relaxed);
            controls_->customPanelMask.store(panelsForWorkspace(WorkspacePreset::Avionics, 0u), std::memory_order_relaxed);
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("电子战预设")) {
            controls_->workspacePreset.store(static_cast<int>(WorkspacePreset::Emso), std::memory_order_relaxed);
            controls_->customPanelMask.store(panelsForWorkspace(WorkspacePreset::Emso, 0u), std::memory_order_relaxed);
        }
        ImGui::Separator();
        std::uint32_t curMask = panelsForWorkspace(static_cast<WorkspacePreset>(activePreset),
                                                   controls_->customPanelMask.load(std::memory_order_relaxed));
        bool changed = false;
        auto modCheck = [&](const char* name, std::uint32_t bit) {
            bool on = (curMask & bit) != 0u;
            if (ImGui::Checkbox(name, &on)) {
                if (on) curMask |= bit;
                else curMask &= ~bit;
                changed = true;
            }
        };
        modCheck("机载雷达 / 导弹导引头（B-Scope / PPI / 框架视线）", kPanelRadar);
        modCheck("原生距离-多普勒（绿磷信号级 R-D · 实时/回放同构）", kPanelSignal);
        modCheck("360° 极坐标 RWR 威胁环与本机电子战", kPanelEw);
        modCheck("HSD 战术态势与火控挂载（数据链 / 融合 / DLZ / 弹药质心）", kPanelHsdSms);
        modCheck("主飞行仪表 PFD 与飞控推进（姿态地平仪 / 舵面 / 多发）", kPanelAero);
        ImGui::Separator();
        modCheck("左下角载具列表", kPanelFleet);
        if (changed) {
            controls_->customPanelMask.store(normalizePanelMask(curMask), std::memory_order_relaxed);
            controls_->workspacePreset.store(static_cast<int>(WorkspacePreset::Custom), std::memory_order_relaxed);
        }
        endStudioPopup();
    }

    // =========================================================================
    // RIGHT ZONE: MCP Status | ViewMode (写实 / Tacview) | Camera | 3-D Layers | Fog-of-War | 光照/海况 | Settings | Window Controls
    // =========================================================================
    float rx = rightZoneX;

    // Compact embedded MCP server badge ("● MCP :19540")
    if (!compact) {
        const float mcpAnchorX = rx;
        if (drawGhostBtn("##mcp_status_btn", rx, mcpW, StudioIcon::McpNode,
                         mcpOn ? palette::accentEmerald(255) : palette::textMuted(200),
                         mcpText, false, 0)) {
            ImGui::OpenPopup("mcp_status_popup");
        }
        if (ImGui::IsItemHovered()) {
            char tip[128];
            std::snprintf(tip, sizeof tip, "内置 MCP 服务：%s (http://127.0.0.1:%d/mcp)",
                          mcpOn ? "在线 · AI 与工作台双向同步" : "离线",
                          mcpPort > 0 ? mcpPort : 19540);
            studioTooltip(tip);
        }
        if (beginStudioPopup("mcp_status_popup", mcpAnchorX, popupY, s)) {
            char urlBuf[96];
            std::snprintf(urlBuf, sizeof urlBuf, "http://127.0.0.1:%d/mcp", mcpPort > 0 ? mcpPort : 19540);
            ImGui::TextColored(mcpOn ? tint(0.28f, 0.88f, 0.62f) : tint(0.60f, 0.68f, 0.78f),
                               mcpOn ? "● 内置 MCP 服务在线" : "○ 内置 MCP 服务离线");
            ImGui::TextDisabled("%s", urlBuf);
            ImGui::Separator();
            if (ImGui::SmallButton("复制地址")) {
                ImGui::SetClipboardText(urlBuf);
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("打开场景工作台")) {
                controls_->scenarioHubOpen.store(true, std::memory_order_relaxed);
                ImGui::CloseCurrentPopup();
            }
            endStudioPopup();
        }
        rx += mcpW + sepPad;
        drawStudioHairline(dl, rx, barH, s);
        rx += sepPad;
    }

    // Split pill: left half toggles Realistic <-> Tacview [V], right chevron opens Tacview customization popup.
    {
        const float viewAnchorX = rx;
        if (drawGhostBtn("##view_mode_toggle", rx, viewPillW, StudioIcon::Tacview,
                         isTacview ? colour(110, 244, 232, 255) : colour(168, 198, 224, 235),
                         viewPillLabel, false, isTacview ? 2 : 0)) {
            controls_->viewMode.store(isTacview ? static_cast<int>(ViewMode::Realistic)
                                                : static_cast<int>(ViewMode::Tacview),
                                      std::memory_order_relaxed);
        }
        if (ImGui::IsItemHovered()) {
            studioTooltip(isTacview ? "当前：Tacview 战术观测模式（点击或按 [V] 切回写实模式）"
                                    : "当前：完整写实模式（点击或按 [V] 一键切换 Tacview 战术观测模式）");
        }
        rx += viewPillW;
        if (drawGhostBtn("##view_mode_menu", rx, viewDropW, StudioIcon::None, 0u, "", true, isTacview ? 2 : 0)) {
            ImGui::OpenPopup("tacview_mode_popup");
        }
        if (ImGui::IsItemHovered()) studioTooltip("配置 Tacview 除云除烟、3-D 姿态轨迹带、高度幕帘与着色模式");
        rx += viewDropW;

        if (beginStudioPopup("tacview_mode_popup", viewAnchorX, popupY, s)) {
            ImGui::TextDisabled("观测模式 [V]（默认完整写实 · 可一键切换 Tacview 战术视图）");
            if (ImGui::RadioButton("完整写实模式 (Realistic)", !isTacview)) {
                controls_->viewMode.store(static_cast<int>(ViewMode::Realistic), std::memory_order_relaxed);
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("Tacview 战术模式", isTacview)) {
                controls_->viewMode.store(static_cast<int>(ViewMode::Tacview), std::memory_order_relaxed);
            }
            ImGui::Separator();
            ImGui::TextDisabled("除云除烟与简洁渲染（关闭项均为 0 ms GPU 开销）");
            auto tacCheck = [&](const char* label, std::uint32_t bit) {
                bool on = (tacFlags & bit) != 0u;
                if (ImGui::Checkbox(label, &on)) {
                    if (on) tacFlags |= bit;
                    else tacFlags &= ~bit;
                    controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                }
            };
            if (isTacview) {
                tacCheck("除云：隐藏体积云与云影 (0 ms)", kTacviewStripClouds);
                tacCheck("除烟：隐藏尾迹、火箭烟、火球烟与热浪 (0 ms)", kTacviewStripSmoke);
                tacCheck("3-D 姿态飞行轨迹带（翼展滚转带 + 中心脊线）", kTacviewFlightRibbons);
                tacCheck("高度垂线幕帘与地面投影标记", kTacviewAltCurtain);
                tacCheck("高对比战术地面参考网格与距离环", kTacviewTacticalGrid);
                tacCheck("BVR 3-D 实体自适应缩放、速度矢量与呼号标牌", kTacviewBvrGlyphs);
            } else {
                bool mClouds = controls_->manualStripClouds.load(std::memory_order_relaxed);
                bool mSmoke = controls_->manualStripSmoke.load(std::memory_order_relaxed);
                bool mRib = controls_->manualFlightRibbons.load(std::memory_order_relaxed);
                if (ImGui::Checkbox("写实模式下除云（隐藏体积云 · 0 ms）", &mClouds)) {
                    controls_->manualStripClouds.store(mClouds, std::memory_order_relaxed);
                }
                if (ImGui::Checkbox("写实模式下除烟（隐藏尾迹/火烟/热浪 · 0 ms）", &mSmoke)) {
                    controls_->manualStripSmoke.store(mSmoke, std::memory_order_relaxed);
                }
                if (ImGui::Checkbox("写实模式下叠加 3-D 姿态飞行轨迹带", &mRib)) {
                    controls_->manualFlightRibbons.store(mRib, std::memory_order_relaxed);
                }
                tacCheck("叠加高度垂线幕帘", kTacviewAltCurtain);
            }
            ImGui::Separator();
            ImGui::TextDisabled("飞行轨迹着色方案");
            const char* colorLabels[kRibbonColorModeCount] = {"红蓝阵营", "马赫数", "高度", "过载 G"};
            for (int cm = 0; cm < kRibbonColorModeCount; ++cm) {
                if (cm > 0) ImGui::SameLine(0.0f, 6.0f * s);
                if (ImGui::RadioButton(colorLabels[cm], ribColor == cm)) {
                    ribColor = cm;
                    controls_->ribbonColorMode.store(ribColor, std::memory_order_relaxed);
                }
            }
            ImGui::SetNextItemWidth(240.0f * s);
            if (ImGui::SliderFloat("轨迹保留时长", &ribLen, 5.0f, 240.0f, "%.0f s")) {
                controls_->ribbonLengthSeconds.store(ribLen, std::memory_order_relaxed);
            }
            endStudioPopup();
        }
    }

    rx += sepPad;
    drawStudioHairline(dl, rx, barH, s);
    rx += sepPad;

    const char* camLong[] = {"追踪视角 (Chase)", "环绕视角 (Orbit)", "正北总览 (Overview)", "自由视角 (右键水平拖拽)"};
    const bool camAligned = (alignNose && (camMode == 0 || camMode == 1));
    const float camAnchorX = rx;
    if (drawGhostBtn("##cam_btn", rx, camW, StudioIcon::Camera, 0u, camText, true, camAligned ? 1 : 0)) {
        ImGui::OpenPopup("cam_mode_popup");
    }
    if (ImGui::IsItemHovered()) studioTooltip("切换机位视角、视线对齐与发射切弹选项（快捷键 C）");
    rx += camW + gapTool;

    if (beginStudioPopup("cam_mode_popup", camAnchorX, popupY, s)) {
        ImGui::TextDisabled("视角模式 [C]");
        ImGui::Separator();
        for (int i = 0; i < world::CameraController::kModeCount; ++i) {
            if (ImGui::Selectable(camLong[i], i == camMode)) {
                controls_->cameraMode.store(i, std::memory_order_relaxed);
            }
        }
        ImGui::Separator();
        ImGui::TextDisabled("跟随与姿态选项");
        if (ImGui::Checkbox("视角与机头视线一致", &alignNose)) {
            controls_->alignCameraWithNose.store(alignNose, std::memory_order_relaxed);
        }
        if (ImGui::IsItemHovered()) {
            studioTooltip("开启后相机航向/俯仰/滚转随载具 3-D 机头视线同步（追踪/环绕模式），关闭则保持水平地平线基准");
        }
        if (ImGui::Checkbox("导弹发射自动切弹跟随", &followWpn)) {
            controls_->followLaunchedWeapon.store(followWpn, std::memory_order_relaxed);
        }
        if (ImGui::IsItemHovered()) {
            studioTooltip("开启后，仅当当前正在跟随发射机时才平滑过渡并切至其发射的导弹；跟随其他飞机时保持不动");
        }
        endStudioPopup();
    }

    if (drawGhostBtn("##cam_reset", rx, resetW, StudioIcon::Reset, colour(158, 178, 202, 230), "", false, 0)) {
        controls_->cameraReset.store(true, std::memory_order_relaxed);
    }
    if (ImGui::IsItemHovered()) studioTooltip("重置相机视距与角度 [R]");
    rx += resetW;

    rx += sepPad;
    drawStudioHairline(dl, rx, barH, s);
    rx += sepPad;

    const bool any3d = (mask != 0u || engMask != 0u || clearClouds || (compact && fowMode != 0));
    const float layerAnchorX = rx;
    if (drawGhostBtn("##tact_layers_btn", rx, layerW, StudioIcon::Layers, 0u, layerText, false, any3d ? 1 : 0)) {
        ImGui::OpenPopup("tact_overlay_popup");
    }
    if (ImGui::IsItemHovered()) studioTooltip("3-D 战术态势、工程透视与避云图层（全关即 0 ms 开销）");
    rx += layerW;

    if (beginStudioPopup("tact_overlay_popup", layerAnchorX, popupY, s)) {
        ImGui::TextDisabled("3-D 态势图层（仅显示当前聚焦载具）");
        if (ImGui::SmallButton("全开")) mask = kOverlayAll;
        ImGui::SameLine();
        if (ImGui::SmallButton("全关 (0 ms)")) {
            mask = 0u;
            engMask = 0u;
        }
        ImGui::Separator();
        auto toggleBit = [&](const char* label, std::uint32_t& targetMask, std::uint32_t bit, ImU32 swatchCol) {
            bool on = (targetMask & bit) != 0u;
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const float dotR = 3.5f * s;
            const float cy = p.y + ImGui::GetFrameHeight() * 0.5f;
            ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + dotR, cy), dotR, swatchCol);
            ImGui::Dummy(ImVec2(dotR * 2.4f, 0.0f));
            ImGui::SameLine(0.0f, 4.0f * s);
            if (ImGui::Checkbox(label, &on)) {
                if (on) targetMask |= bit;
                else targetMask &= ~bit;
            }
        };
        toggleBit("雷达走廊 / 导弹导引头与烧穿", mask, kOverlayRadar, colour(56, 184, 255, 255));
        toggleBit("电子干扰锥 (EA)", mask, kOverlayJammer, colour(198, 96, 252, 255));
        toggleBit("电子侦察与误差椭球", mask, kOverlayEsm, colour(252, 206, 56, 255));
        toggleBit("武器射程门 (DLZ/LCOS)", mask, kOverlayWeapons, colour(50, 224, 132, 255));
        toggleBit("数据链 / IFF / 导航", mask, kOverlayLinks, colour(46, 228, 168, 255));
        toggleBit("SAR / 气象条带", mask, kOverlaySwaths, colour(56, 208, 236, 255));
        controls_->tacticalOverlayMask.store(mask, std::memory_order_relaxed);
        ImGui::Separator();
        ImGui::TextDisabled("VIS-M15 工程透视与杀伤复盘 3-D 层");
        toggleBit("3-D RCS 极瓣包络 · 当前挂载态 (B-37)", engMask, kEngRcsLoaded, colour(255, 168, 52, 255));
        toggleBit("3-D RCS 极瓣对比 · 洁净机身态 (B-37)", engMask, kEngRcsClean, colour(72, 236, 255, 255));
        toggleBit("机身 X-Ray 内部透视（油箱/发动机/质心/舵面）", engMask, kEngXRay, colour(62, 232, 146, 255));
        toggleBit("末段杀伤复盘（破片射线 / 超压球 / THOR 命中）", engMask, kEngKillCam, colour(255, 84, 68, 255));
        controls_->engineeringOverlayMask.store(engMask, std::memory_order_relaxed);
        if (compact) {
            ImGui::Separator();
            ImGui::TextDisabled("战争迷雾双视界 [F]");
            const char* fowNames[3] = {"裁判真值 (Truth)", "纯智能体战争迷雾 (truth=0)", "左右同步分屏对比 (Truth | Agent)"};
            for (int m = 0; m < kFogOfWarModeCount; ++m) {
                if (ImGui::RadioButton(fowNames[m], fowMode == m)) {
                    fowMode = m;
                    controls_->fogOfWarMode.store(fowMode, std::memory_order_relaxed);
                }
            }
        }
        ImGui::Separator();
        ImGui::TextDisabled("除云除烟与 3-D 飞行轨迹（与顶部 写实 / Tacview 联动）");
        {
            bool sc = effView.stripClouds;
            if (ImGui::Checkbox("除云（隐藏体积云 · 0 ms）##layer_sc", &sc)) {
                if (isTacview) {
                    if (sc) tacFlags |= kTacviewStripClouds;
                    else tacFlags &= ~kTacviewStripClouds;
                    controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                } else {
                    controls_->manualStripClouds.store(sc, std::memory_order_relaxed);
                }
            }
            bool ss = effView.stripSmoke;
            if (ImGui::Checkbox("除烟（隐藏尾迹/火烟/热浪 · 0 ms）##layer_ss", &ss)) {
                if (isTacview) {
                    if (ss) tacFlags |= kTacviewStripSmoke;
                    else tacFlags &= ~kTacviewStripSmoke;
                    controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                } else {
                    controls_->manualStripSmoke.store(ss, std::memory_order_relaxed);
                }
            }
            bool sr = effView.showRibbons;
            if (ImGui::Checkbox("3-D 姿态飞行轨迹带##layer_sr", &sr)) {
                if (isTacview) {
                    if (sr) tacFlags |= kTacviewFlightRibbons;
                    else tacFlags &= ~kTacviewFlightRibbons;
                    controls_->tacviewFlags.store(tacFlags, std::memory_order_relaxed);
                } else {
                    controls_->manualFlightRibbons.store(sr, std::memory_order_relaxed);
                }
            }
        }
        ImGui::Separator();
        ImGui::TextDisabled("远距视野防云遮挡");
        if (ImGui::Checkbox("实体区域上方隐藏云层（柔和边缘）", &clearClouds)) {
            controls_->clearCloudsAboveEntities.store(clearClouds, std::memory_order_relaxed);
        }
        if (ImGui::IsItemHovered()) {
            studioTooltip("开启后平滑清除所有实体所在区域上方的云层，保留边缘缓慢过渡与下方云海");
        }
        endStudioPopup();
    }

    if (!compact) {
        rx += gapTool;
        const float fowAnchorX = rx;
        if (drawGhostBtn("##fow_btn", rx, fowW, fowIcons[fowMode], 0u, fowLabels[fowMode], false, fowMode != 0 ? 2 : 0)) {
            ImGui::OpenPopup("fow_mode_popup");
        }
        if (ImGui::IsItemHovered()) studioTooltip("切换裁判真值 / 纯智能体战争迷雾 (truth=0) / 分屏对比 [F]");
        rx += fowW;
        if (beginStudioPopup("fow_mode_popup", fowAnchorX, popupY, s)) {
            ImGui::TextDisabled("战争迷雾双视界 [F]");
            ImGui::Separator();
            const char* fowItems[3] = {
                "裁判真值视图 (Referee Truth)",
                "纯智能体战争迷雾 (Agent truth=0 · 隐藏未探测敌机)",
                "左右同步分屏对比 (Truth | Agent)"
            };
            for (int m = 0; m < kFogOfWarModeCount; ++m) {
                if (ImGui::Selectable(fowItems[m], fowMode == m)) {
                    fowMode = m;
                    controls_->fogOfWarMode.store(fowMode, std::memory_order_relaxed);
                }
            }
            endStudioPopup();
        }
    }

    rx += sepPad;
    drawStudioHairline(dl, rx, barH, s);
    rx += sepPad;

    const StudioIcon solarIcon = sunEl >= -2.0 ? StudioIcon::Sun : StudioIcon::Moon;
    const ImU32 solarTint = sunEl >= -2.0 ? colour(244, 198, 104, 255) : colour(156, 194, 248, 255);
    const float clockAnchorX = rx;
    if (drawGhostBtn("##solar_clk", rx, clockW, solarIcon, solarTint, clockText, true, 0)) {
        ImGui::OpenPopup("solar_clock_popup");
    }
    if (ImGui::IsItemHovered()) {
        char tip[128];
        std::snprintf(tip, sizeof tip, "光照 / 天气 / 海况实时调节（太阳高度角 %+.0f° · %s · %d 级海况）",
                      sunEl, weatherPresetLabelZh(curWeather), curSeaTop);
        studioTooltip(tip);
    }
    rx += clockW + gapTool;

    if (beginStudioPopup("solar_clock_popup", std::min(clockAnchorX, std::max(0.0f, barW - 310.0f * s)), popupY, s)) {
        ImGui::TextColored(tint(0.92f, 0.96f, 1.0f), "光照 / 天气 / 海况（实时生效）");
        ImGui::SameLine(0.0f, 12.0f * s);
        ImGui::TextColored(sunEl > 5.0 ? tint(1.0f, 0.84f, 0.36f) : tint(0.56f, 0.72f, 0.96f),
                           "太阳高度角 %+.0f°", sunEl);
        ImGui::Separator();

        ImGui::TextDisabled("当地太阳时 (00:00 - 24:00)");
        float sliderH = static_cast<float>(normH);
        char fmtBuf[16];
        std::snprintf(fmtBuf, sizeof fmtBuf, "%02d:%02d", dispHr, dispMin);
        ImGui::SetNextItemWidth(276.0f * s);
        if (ImGui::SliderFloat("##solar_slider", &sliderH, 0.0f, 23.98f, fmtBuf)) {
            controls_->solarLocalHours.store(static_cast<double>(sliderH), std::memory_order_relaxed);
        }
        struct SolarPreset { const char* label; double hours; };
        static constexpr SolarPreset kPresets[] = {
            {"破晓 06:30", 6.5}, {"午后 14:00", 14.0}, {"黄昏 17:45", 17.75}, {"夜间 21:30", 21.5}, {"实时", -1.0},
        };
        for (int i = 0; i < 5; ++i) {
            if (i > 0) ImGui::SameLine(0.0f, 4.0f * s);
            const bool act = (kPresets[i].hours < 0.0) ? realClock
                                                       : (reqSolar >= 0.0 && std::abs(reqSolar - kPresets[i].hours) < 0.35);
            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.16f, 0.48f, 0.78f, 0.96f));
            if (ImGui::SmallButton(kPresets[i].label)) {
                controls_->solarLocalHours.store(kPresets[i].hours, std::memory_order_relaxed);
            }
            if (act) ImGui::PopStyleColor();
        }

        ImGui::Separator();
        ImGui::TextDisabled("云量与天气预设");
        struct WeatherOpt { const char* label; int preset; };
        static constexpr WeatherOpt kWeatherOpts[] = {
            {"晴空", static_cast<int>(WeatherPreset::Clear)},
            {"少云", static_cast<int>(WeatherPreset::Few)},
            {"多云", static_cast<int>(WeatherPreset::Scattered)},
            {"阴雨", static_cast<int>(WeatherPreset::Rain)},
            {"场景默认", -1},
        };
        for (int i = 0; i < 5; ++i) {
            if (i > 0) ImGui::SameLine(0.0f, 4.0f * s);
            const bool act = (curWeather == kWeatherOpts[i].preset);
            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.16f, 0.48f, 0.78f, 0.96f));
            char wId[40];
            std::snprintf(wId, sizeof wId, "%s##top_wx_%d", kWeatherOpts[i].label, i);
            if (ImGui::SmallButton(wId)) {
                controls_->weatherPreset.store(kWeatherOpts[i].preset, std::memory_order_relaxed);
                controls_->weatherChanged.store(true, std::memory_order_relaxed);
            }
            if (act) ImGui::PopStyleColor();
        }

        int curSea = std::clamp(controls_->seaState.load(std::memory_order_relaxed), 0, 6);
        ImGui::TextDisabled("海况风浪等级");
        ImGui::SetNextItemWidth(276.0f * s);
        if (ImGui::SliderInt("##top_sea_state", &curSea, 0, 6, "%d 级海况")) {
            controls_->seaState.store(curSea, std::memory_order_relaxed);
            controls_->seaStateChanged.store(true, std::memory_order_relaxed);
        }
        endStudioPopup();
    }

    const bool nonNativeRes = (curResPreset != static_cast<int>(RenderResolutionPreset::Res4K));
    const float gearAnchorX = rx;
    if (drawGhostBtn("##layout_btn", rx, gearW, StudioIcon::Gear, colour(168, 188, 210, 238), settingsText, false, nonNativeRes ? 1 : 0)) {
        ImGui::OpenPopup("layout_settings_popup");
    }
    if (ImGui::IsItemHovered()) studioTooltip("渲染分辨率（1K / 2K / 4K）与面板布局缩放设置");
    rx += gearW;

    if (beginStudioPopup("layout_settings_popup", gearAnchorX, popupY, s)) {
        ImGui::Text("渲染分辨率（始终全屏 · UI 原生清晰）");
        struct ResOption { const char* label; int preset; };
        static constexpr ResOption kResOpts[] = {
            {"1K (1080p)", static_cast<int>(RenderResolutionPreset::Res1K)},
            {"2K (1440p)", static_cast<int>(RenderResolutionPreset::Res2K)},
            {"4K (2160p)", static_cast<int>(RenderResolutionPreset::Res4K)},
        };
        int resPreset = curResPreset;
        for (int i = 0; i < 3; ++i) {
            if (i > 0) ImGui::SameLine(0.0f, 5.0f * s);
            const bool act = (resPreset == kResOpts[i].preset);
            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.18f, 0.46f, 0.76f, 0.96f));
            if (ImGui::SmallButton(kResOpts[i].label)) {
                resPreset = kResOpts[i].preset;
                controls_->renderResolution.store(resPreset, std::memory_order_relaxed);
            }
            if (act) ImGui::PopStyleColor();
        }
        const std::uint32_t actW = controls_->activeRenderWidth.load(std::memory_order_relaxed);
        const std::uint32_t actH = controls_->activeRenderHeight.load(std::memory_order_relaxed);
        const std::uint32_t dispW = controls_->displayWidth.load(std::memory_order_relaxed);
        const std::uint32_t dispH = controls_->displayHeight.load(std::memory_order_relaxed);
        if (actW > 0u && actH > 0u && dispW > 0u && dispH > 0u) {
            ImGui::TextDisabled("当前 3-D 渲染: %ux%u · 输出窗口: %ux%u",
                                static_cast<unsigned>(actW), static_cast<unsigned>(actH),
                                static_cast<unsigned>(dispW), static_cast<unsigned>(dispH));
        }

        ImGui::Separator();
        ImGui::Text("小面板大小与布局设置");
        float pScale = std::clamp(controls_->panelScale.load(std::memory_order_relaxed), 0.75f, 1.35f);
        float dockW = std::clamp(controls_->rightDockWidthPx.load(std::memory_order_relaxed), 280.0f, 520.0f);

        struct SizePreset { const char* label; float sc; float w; };
        static constexpr SizePreset kSz[] = {
            {"紧凑 85%%", 0.85f, 320.0f},
            {"标准 100%%", 1.00f, 370.0f},
            {"宽松 118%%", 1.18f, 430.0f},
        };
        for (int i = 0; i < 3; ++i) {
            if (i > 0) ImGui::SameLine(0.0f, 5.0f * s);
            const bool act = std::abs(pScale - kSz[i].sc) < 0.03f;
            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.18f, 0.46f, 0.76f, 0.96f));
            if (ImGui::SmallButton(kSz[i].label)) {
                pScale = kSz[i].sc;
                dockW = kSz[i].w;
                controls_->panelScale.store(pScale, std::memory_order_relaxed);
                controls_->rightDockWidthPx.store(dockW, std::memory_order_relaxed);
            }
            if (act) ImGui::PopStyleColor();
        }

        ImGui::TextDisabled("面板与字号缩放 (%.0f%%)", static_cast<double>(pScale * 100.0f));
        ImGui::SetNextItemWidth(240.0f * s);
        if (ImGui::SliderFloat("##panel_scale", &pScale, 0.75f, 1.35f, "%.2fx")) {
            controls_->panelScale.store(pScale, std::memory_order_relaxed);
        }
        ImGui::TextDisabled("右侧面板宽度 (%.0f px)", static_cast<double>(dockW));
        ImGui::SetNextItemWidth(240.0f * s);
        if (ImGui::SliderFloat("##dock_width", &dockW, 280.0f, 520.0f, "%.0f px")) {
            controls_->rightDockWidthPx.store(dockW, std::memory_order_relaxed);
        }

        ImGui::Separator();
        ImGui::Text("3-D 物理声学音效（多普勒 / 音速延迟 / RWR）");
        float audVolPct = std::clamp(controls_->audioVolume.load(std::memory_order_relaxed), 0.0f, 1.0f) * 100.0f;
        bool audMuted = controls_->audioMuted.load(std::memory_order_relaxed);
        bool audRwr = controls_->audioRwrEnabled.load(std::memory_order_relaxed);
        if (ImGui::Checkbox("静音##top_aud_mute", &audMuted)) {
            controls_->audioMuted.store(audMuted, std::memory_order_relaxed);
        }
        ImGui::SameLine(0.0f, 10.0f * s);
        if (ImGui::Checkbox("座舱 RWR / 导弹告警音##top_aud_rwr", &audRwr)) {
            controls_->audioRwrEnabled.store(audRwr, std::memory_order_relaxed);
        }
        ImGui::SetNextItemWidth(240.0f * s);
        if (ImGui::SliderFloat("##top_aud_vol", &audVolPct, 0.0f, 100.0f, "主音量 %.0f%%")) {
            controls_->audioVolume.store(std::clamp(audVolPct * 0.01f, 0.0f, 1.0f), std::memory_order_relaxed);
        }
        {
            const bool devOpen = controls_->audioDeviceOpen.load(std::memory_order_relaxed);
            const int voices = controls_->audioActiveVoices.load(std::memory_order_relaxed);
            const float dop = controls_->audioFocusedDoppler.load(std::memory_order_relaxed);
            const float delayS = controls_->audioLastExplDelayS.load(std::memory_order_relaxed);
            if (devOpen) {
                ImGui::TextDisabled("活跃声道 %d · 多普勒 %.2f× · 爆炸声传播 %.2fs",
                                    voices, static_cast<double>(dop), static_cast<double>(delayS));
            } else {
                ImGui::TextDisabled("声学输出未就绪（无可用音频设备）");
            }
        }
        endStudioPopup();
    }

    // Flush Top-Right OS Window Controls (borderless fullscreen only): Minimize | Windowed | Close.
    // In windowed mode, Windows already renders native OS titlebar controls and no fullscreen button is drawn.
    if (isFullscreen) {
        rx += sepPad;
        drawStudioHairline(dl, rx, barH, s);
        rx += sepPad;

        auto drawWindowControl = [&](const char* id, float wx, StudioIcon icon, bool isClose, const char* tip) -> bool {
            ImGui::SetCursorPos(ImVec2(wx, 0.0f));
            const bool clicked = ImGui::InvisibleButton(id, ImVec2(winBtnW, barH));
            const bool hov = ImGui::IsItemHovered();
            const bool held = ImGui::IsItemActive();
            if (isClose) {
                if (held) dl->AddRectFilled(ImVec2(wx, 0.0f), ImVec2(wx + winBtnW, barH - 1.0f), colour(184, 34, 42, 245));
                else if (hov) dl->AddRectFilled(ImVec2(wx, 0.0f), ImVec2(wx + winBtnW, barH - 1.0f), colour(216, 48, 56, 238));
            } else {
                if (held) dl->AddRectFilled(ImVec2(wx, 0.0f), ImVec2(wx + winBtnW, barH - 1.0f), colour(255, 255, 255, 36));
                else if (hov) dl->AddRectFilled(ImVec2(wx, 0.0f), ImVec2(wx + winBtnW, barH - 1.0f), colour(255, 255, 255, 22));
            }
            const ImU32 icCol = (isClose && hov) ? colour(255, 255, 255, 255)
                              : hov              ? colour(246, 250, 255, 255)
                                                 : colour(176, 194, 214, 224);
            drawStudioIcon(dl, wx + winBtnW * 0.5f, barH * 0.5f, 5.4f * s, icon, icCol, s);
            if (hov) studioTooltip(tip);
            return clicked;
        };

        if (drawWindowControl("##win_min", rx, StudioIcon::WinMinimize, false, "最小化窗口")) {
            controls_->windowMinimizeRequested.store(true, std::memory_order_relaxed);
        }
        rx += winBtnW;

        if (drawWindowControl("##win_mode", rx, StudioIcon::WinToWindowed, false, "切换为窗口化")) {
            controls_->windowToggleModeRequested.store(true, std::memory_order_relaxed);
        }
        rx += winBtnW;

        if (drawWindowControl("##win_close", rx, StudioIcon::WinClose, true, "关闭视图 [Shift+Esc]")) {
            controls_->quit.store(true, std::memory_order_relaxed);
        }
    }

    const ImVec2 winPos = ImGui::GetWindowPos();
    const ImVec2 winSz = ImGui::GetWindowSize();
    controls_->topBarBottomPx.store(winPos.y + winSz.y, std::memory_order_relaxed);
    controls_->topBarRightPx.store(winPos.x + winSz.x, std::memory_order_relaxed);

    ImGui::End();
    ImGui::PopStyleColor(1);
    ImGui::PopStyleVar(4);

    // Floating VIS-M15 Engineering Telemetry Strip right beneath the top bar when any 3-D engineering layer is active
    if (!engineeringSummary_.empty() && controls_->engineeringOverlayMask.load(std::memory_order_relaxed) != 0u) {
        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        const ImVec2 tSz = ImGui::CalcTextSize(engineeringSummary_.c_str());
        const float padX = 11.0f * s, padY = 4.0f * s;
        const float x0 = l.margin;
        const float y0 = winPos.y + winSz.y + 6.0f * s;
        const float x1 = std::min(l.display.x - l.margin, x0 + tSz.x + padX * 2.0f);
        const float y1 = y0 + tSz.y + padY * 2.0f;
        bg->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), colour(12, 22, 34, 226), 5.0f * s);
        bg->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), colour(86, 212, 244, 195), 5.0f * s, 0, 1.1f * s);
        bg->AddText(ImVec2(x0 + padX, y0 + padY), colour(224, 246, 255, 255), engineeringSummary_.c_str());
    }
}

void MonitorGui::drawReplayBar() const {
    if (controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed)) {
        return;
    }
    const double start = controls_->replayStart.load(std::memory_order_relaxed);
    const double end = controls_->replayEnd.load(std::memory_order_relaxed);
    if (source_.mirror || !(end > start) || controls_->scenarioHubOpen.load(std::memory_order_relaxed)) {
        controls_->bottomBarTopPx.store(0.0f, std::memory_order_relaxed);
        return;
    }

    const Layout l = layout(controls_.get());
    const float s = l.scale;
    const bool hasChapters = debriefTimeline_.hasChapters();
    const float barW = hasChapters
        ? std::min(820.0f * s, std::max(400.0f * s, l.display.x * 0.56f))
        : std::min(680.0f * s, std::max(340.0f * s, l.display.x * 0.48f));
    const float leftR = controls_->leftDockRightPx.load(std::memory_order_relaxed);
    const float rightL = controls_->rightDockLeftPx.load(std::memory_order_relaxed);
    const float availLeft = leftR > 10.0f ? (leftR + 12.0f * s) : l.margin;
    const float availRight = (rightL > 10.0f && rightL < l.display.x - 10.0f) ? (rightL - 12.0f * s) : (l.display.x - l.margin);
    const float actualW = std::min(barW, std::max(240.0f * s, availRight - availLeft));
    const float centerX = (availLeft + availRight) * 0.5f;
    const float posX = std::clamp(centerX - actualW * 0.5f, availLeft, std::max(availLeft, availRight - actualW));
    const float barH = hasChapters ? (70.0f * s) : (42.0f * s);

    ImGui::SetNextWindowPos(ImVec2(posX, l.display.y - l.margin - barH), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(actualW, barH), ImGuiCond_Always);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, (hasChapters ? 12.0f : 18.0f) * s);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f * s, 6.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(5.0f * s, 4.0f * s));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(0.055f, 0.058f, 0.086f, 0.94f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.92f, 0.68f, 0.22f, 0.56f));

    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;
    if (!beginMandatoryPanel("回放控制###replay_bar", flags)) {
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(4);
        return;
    }

    const double curReplayT = controls_->simTime.load(std::memory_order_relaxed);
    if (hasChapters) {
        DebriefChapter clickedCh;
        if (debriefTimeline_.drawChapterBar(curReplayT, actualW - 24.0f * s, s, &clickedCh)) {
            controls_->seekTo.store(clickedCh.simTimeS, std::memory_order_relaxed);
            if (clickedCh.followSlot >= 0) {
                controls_->selectedVehicle.store(clickedCh.followSlot, std::memory_order_relaxed);
                controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
            }
        }
    }

    // Derived Replay amber badge so bottom scrubber is unmistakably distinct from Live Calculation
    ImGui::PushStyleColor(ImGuiCol_Button, tint(0.42f, 0.27f, 0.07f, 0.92f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.48f, 0.32f, 0.09f, 0.94f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, tint(0.42f, 0.27f, 0.07f, 0.92f));
    ImGui::PushStyleColor(ImGuiCol_Text, tint(1.00f, 0.88f, 0.58f, 1.00f));
    if (ImGui::Button("衍生回放##rb_badge")) {
        controls_->scenarioHubOpen.store(true, std::memory_order_relaxed);
    }
    ImGui::PopStyleColor(4);
    if (ImGui::IsItemHovered()) {
        if (!debriefTimeline_.parentScenarioTitle().empty()) {
            ImGui::SetTooltip("衍生回放 · 源自实时场景：%s%s%s\n点击打开实时场景工作台",
                              debriefTimeline_.parentScenarioTitle().c_str(),
                              debriefTimeline_.derivedRunId().empty() ? "" : " / ",
                              debriefTimeline_.derivedRunId().c_str());
        } else {
            ImGui::SetTooltip("当前为衍生回放时间轴（点击打开实时场景工作台）");
        }
    }

    ImGui::SameLine(0.0f, 5.0f * s);
    bool paused = controls_->paused.load(std::memory_order_relaxed);
    ImGui::PushStyleColor(ImGuiCol_Button, tint(0.14f, 0.46f, 0.78f, 0.94f));
    if (ImGui::Button(paused ? "继续" : "暂停")) {
        controls_->paused.store(!paused, std::memory_order_relaxed);
    }
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("暂停 / 继续回放 [Space]");

    ImGui::SameLine(0.0f, 4.0f * s);
    if (ImGui::Button("单步")) controls_->singleStep.store(true, std::memory_order_relaxed);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("单步前进一帧 [.]");

    // VIS-M15 Replay-Only Slow-Motion / Playback Speed Selector (0.05x .. 2.0x; NEVER available in 1x live runs!)
    ImGui::SameLine(0.0f, 4.0f * s);
    const float curSpeed = clampReplaySpeed(controls_->replaySpeed.load(std::memory_order_relaxed));
    char spdBtn[32];
    if (curSpeed < 0.1f) std::snprintf(spdBtn, sizeof spdBtn, "%.2f×▼###rspd", static_cast<double>(curSpeed));
    else std::snprintf(spdBtn, sizeof spdBtn, "%.1f×▼###rspd", static_cast<double>(curSpeed));
    const bool isSlowMo = curSpeed < 0.95f;
    if (isSlowMo) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.68f, 0.36f, 0.08f, 0.94f));
    if (ImGui::Button(spdBtn)) ImGui::OpenPopup("replay_speed_popup");
    if (isSlowMo) ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("仅限回放慢放倍速（实时仿真严格保持 1.0×）");
    if (ImGui::BeginPopup("replay_speed_popup")) {
        ImGui::TextDisabled("回放倍速（末段杀伤复盘专用）");
        ImGui::Separator();
        struct SpdOpt { float v; const char* lbl; };
        static constexpr SpdOpt kSpeeds[] = {
            {0.05f, "0.05×  极慢杀伤复盘"},
            {0.10f, "0.10×  近炸/破片慢放"},
            {0.20f, "0.20×  末段拦截慢速"},
            {0.50f, "0.50×  半速分析"},
            {1.00f, "1.00×  标准实时"},
            {2.00f, "2.00×  快进"},
        };
        for (const auto& opt : kSpeeds) {
            if (ImGui::Selectable(opt.lbl, std::abs(curSpeed - opt.v) < 0.02f)) {
                controls_->replaySpeed.store(opt.v, std::memory_order_relaxed);
            }
        }
        ImGui::EndPopup();
    }

    // Quick "+ 书签" button so analysts can drop timestamped debrief bookmarks during replay
    ImGui::SameLine(0.0f, 4.0f * s);
    if (ImGui::Button("+ 书签##rb_add_bm")) {
        controls_->addBookmarkRequested.store(true, std::memory_order_relaxed);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("在当前时刻添加复盘书签（一键回跳聚焦）");

    // One-click Tacview ACMI 2.2 export button
    ImGui::SameLine(0.0f, 4.0f * s);
    if (ImGui::Button("导出 ACMI##rb_export_acmi")) {
        controls_->exportAcmiRequested.store(true, std::memory_order_relaxed);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("一键导出 Tacview 2.2 标准复盘文件 (.txt.acmi) 到录像同目录");

    // One-click FSZ1 chunked compression button (shown when viewing an uncompressed .fsrec file)
    if (!controls_->replayIsCompressed.load(std::memory_order_relaxed)) {
        ImGui::SameLine(0.0f, 4.0f * s);
        if (ImGui::Button("压缩录像##rb_compress")) {
            controls_->compressReplayRequested.store(true, std::memory_order_relaxed);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("将当前原始录像压缩为 FSZ1 分块格式 (.fsz)，可缩小 5-20 倍并支持快速跳转");
    }

    // Optional Debrief Event List Popover button when recording has chronological events
    const bool hasEvents = !debriefEvents_.empty();
    if (hasEvents) {
        ImGui::SameLine(0.0f, 4.0f * s);
        char evBtn[32];
        std::snprintf(evBtn, sizeof evBtn, "事件(%zu)▼###devt", debriefEvents_.size());
        if (ImGui::Button(evBtn)) ImGui::OpenPopup("debrief_events_popup");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("点击展开 Tacview 级复盘事件轴并跳转聚焦");
        if (ImGui::BeginPopup("debrief_events_popup")) {
            ImGui::TextDisabled("复盘事件轴（点击即跳转时刻并聚焦目标）");
            ImGui::Separator();
            if (ImGui::BeginChild("debrief_list", ImVec2(320.0f * s, std::min(280.0f * s, 26.0f * s * static_cast<float>(debriefEvents_.size()) + 12.0f * s)))) {
                for (std::size_t idx = 0; idx < debriefEvents_.size(); ++idx) {
                    const auto& ev = debriefEvents_[idx];
                    const ImU32 col = debriefKindColor(ev.kind);
                    ImVec4 tc = ImGui::ColorConvertU32ToFloat4(col);
                    ImGui::PushStyleColor(ImGuiCol_Text, tc);
                    char row[160];
                    std::snprintf(row, sizeof row, "%5.1fs [%s] %s###dev_%zu",
                                  ev.simTime, debriefKindName(ev.kind), ev.label.c_str(), idx);
                    if (ImGui::Selectable(row)) {
                        controls_->seekTo.store(ev.simTime, std::memory_order_relaxed);
                        controls_->selectedVehicle.store(static_cast<int>(ev.slot), std::memory_order_relaxed);
                        controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                        ImGui::CloseCurrentPopup();
                    }
                    ImGui::PopStyleColor();
                }
            }
            ImGui::EndChild();
            ImGui::EndPopup();
        }
    }

    ImGui::SameLine(0.0f, 6.0f * s);
    const double simTime = controls_->simTime.load(std::memory_order_relaxed);
    char tBuf[40];
    std::snprintf(tBuf, sizeof tBuf, "%.1fs / %.1fs", simTime, end);
    const float readoutW = ImGui::CalcTextSize(tBuf).x + 10.0f * s;
    const float sliderW = std::max(72.0f * s, ImGui::GetContentRegionAvail().x - readoutW);
    const ImVec2 sliderPos = ImGui::GetCursorScreenPos();
    const float sliderH = ImGui::GetFrameHeight();
    float at = static_cast<float>(simTime);
    ImGui::SetNextItemWidth(sliderW);
    if (ImGui::SliderFloat("##replay_timeline", &at, static_cast<float>(start), static_cast<float>(end), "")) {
        controls_->seekTo.store(static_cast<double>(at), std::memory_order_relaxed);
    }

    // Gold diamond chapter markers along the scrubber track (when chapters are attached)
    if (hasChapters && (end - start) > 1e-4) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float padX = 6.0f * s;
        const float trackW = std::max(10.0f, sliderW - padX * 2.0f);
        const float dr = 3.2f * s;
        const float cy = sliderPos.y + 3.0f * s;
        for (const auto& ch : debriefTimeline_.chapters()) {
            const float u = static_cast<float>(std::clamp((ch.simTimeS - start) / (end - start), 0.0, 1.0));
            const float mx = sliderPos.x + padX + u * trackW;
            const ImVec2 d[4] = {ImVec2(mx, cy - dr), ImVec2(mx + dr, cy), ImVec2(mx, cy + dr), ImVec2(mx - dr, cy)};
            dl->AddConvexPolyFilled(d, 4, palette::accentGold(245));
        }
    }

    // VIS-M15 Color-coded Tacview-grade event marker pins on the scrubber track with hover tooltips & click-to-jump
    if (hasEvents && (end - start) > 1e-4) {
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const bool mouseDown = ImGui::IsMouseClicked(ImGuiMouseButton_Left);
        const float padX = 6.0f * s;
        const float trackW = std::max(10.0f, sliderW - padX * 2.0f);
        const DebriefEvent* hoveredEv = nullptr;
        float bestDist = 7.0f * s;
        for (const auto& ev : debriefEvents_) {
            const float u = static_cast<float>(std::clamp((ev.simTime - start) / (end - start), 0.0, 1.0));
            const float mx = sliderPos.x + padX + u * trackW;
            const ImU32 col = debriefKindColor(ev.kind);
            dl->AddLine(ImVec2(mx, sliderPos.y + 2.0f), ImVec2(mx, sliderPos.y + sliderH - 2.0f), col, 2.0f * s);
            dl->AddCircleFilled(ImVec2(mx, sliderPos.y + 3.0f * s), 2.8f * s, col, 8);
            const float dx = std::abs(mouse.x - mx);
            if (mouse.y >= sliderPos.y - 3.0f * s && mouse.y <= sliderPos.y + sliderH + 3.0f * s && dx < bestDist) {
                bestDist = dx;
                hoveredEv = &ev;
            }
        }
        if (hoveredEv) {
            ImGui::BeginTooltip();
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(debriefKindColor(hoveredEv->kind)),
                               "t=%.2fs · [%s] %s", hoveredEv->simTime, debriefKindName(hoveredEv->kind),
                               hoveredEv->label.c_str());
            ImGui::TextDisabled("点击直接跳转该事件并聚焦载具");
            ImGui::EndTooltip();
            if (mouseDown) {
                controls_->seekTo.store(hoveredEv->simTime, std::memory_order_relaxed);
                controls_->selectedVehicle.store(static_cast<int>(hoveredEv->slot), std::memory_order_relaxed);
                controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
            }
        }
    }

    ImGui::SameLine(0.0f, 6.0f * s);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tBuf);
    if (ImGui::IsItemHovered() && !aircraft_.empty()) ImGui::SetTooltip("%s", aircraft_.c_str());

    const ImVec2 barPos = ImGui::GetWindowPos();
    const ImVec2 barSize = ImGui::GetWindowSize();
    controls_->bottomBarTopPx.store(barPos.y, std::memory_order_relaxed);
    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(4);

    if (!replayToastMessage_.empty() && steadyNowSeconds() < replayToastExpiresWallS_) {
        const ImVec2 txtSize = ImGui::CalcTextSize(replayToastMessage_.c_str());
        const float padX = 12.0f * s;
        const float padY = 6.0f * s;
        const float toastW = txtSize.x + padX * 2.0f;
        const float toastH = txtSize.y + padY * 2.0f;
        const float toastX = std::max(8.0f * s, barPos.x + (barSize.x - toastW) * 0.5f);
        const float toastY = std::max(8.0f * s, barPos.y - toastH - 8.0f * s);
        ImGui::SetNextWindowPos(ImVec2(toastX, toastY), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(toastW, toastH), ImGuiCond_Always);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f * s);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(padX, padY));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, replayToastIsError_ ? tint(0.32f, 0.08f, 0.08f, 0.94f)
                                                                     : tint(0.07f, 0.24f, 0.16f, 0.94f));
        ImGui::PushStyleColor(ImGuiCol_Border, replayToastIsError_ ? tint(0.95f, 0.36f, 0.32f, 0.85f)
                                                                   : tint(0.26f, 0.86f, 0.56f, 0.85f));
        const ImGuiWindowFlags tFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs |
                                        ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove |
                                        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing;
        if (ImGui::Begin("##replay_export_toast", nullptr, tFlags)) {
            ImGui::TextUnformatted(replayToastMessage_.c_str());
        }
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(2);
    }
}

void MonitorGui::setReplayStatusToast(std::string message, double durationSeconds, bool isError) {
    replayToastMessage_ = std::move(message);
    replayToastExpiresWallS_ = steadyNowSeconds() + std::max(0.5, durationSeconds);
    replayToastIsError_ = isError;
}

void MonitorGui::drawStatus(const sim::VehicleState& s, const ipc::FlightStatus& status, bool state) const {
    const double* d = status.derived;
    if (!(d[ipc::kDerivedMassKg] > 0.0)) return;
    const float gap = 10.0f * uiScale();
    char text[64];
    bool first = true;
    enum class Tone { Plain, Dim, Caution, Warning };
    const auto item = [&](Tone tone) {
        if (!first) {
            ImGui::SameLine(0.0f, gap);
            if (ImGui::GetContentRegionAvail().x < ImGui::CalcTextSize(text).x) ImGui::NewLine();
        }
        first = false;
        switch (tone) {
        case Tone::Plain: ImGui::TextUnformatted(text); break;
        case Tone::Dim: ImGui::TextDisabled("%s", text); break;
        case Tone::Caution: ImGui::TextColored(cautionText(), "%s", text); break;
        case Tone::Warning: ImGui::TextColored(warningText(), "%s", text); break;
        }
        return ImGui::IsItemHovered();
    };
    const bool flying = !s.onGround && !s.crashed;
    if (state && flying) {
        const char* word = "";
        if (const int level = severity(status, &word)) {
            std::snprintf(text, sizeof text, "%s", word);
            item(level >= 2 ? Tone::Warning : Tone::Caution);
        }
    }
    const double mass = d[ipc::kDerivedMassKg];
    std::snprintf(text, sizeof text, mass < 100.0 ? "质量 %.2f kg" : "质量 %.0f kg", mass);
    if (item(Tone::Plain)) {
        if (std::isfinite(s.fuelKg) && s.fuelKg > 0.0) ImGui::SetTooltip("当前总质量（含燃油 %.0f kg）", s.fuelKg);
        else ImGui::SetTooltip("当前总质量");
    }
    const double stall = d[ipc::kDerivedStallCasMs], least = d[ipc::kDerivedLeastCasMs], floor = d[ipc::kDerivedFloorCasMs];
    if (!(stall > 0.0) || !(least > 0.0)) return;
    const double cas = s.airspeedCalibratedMs;
    std::snprintf(text, sizeof text, "表速 %.0f", cas);
    if (item(flying && cas < stall ? Tone::Warning : flying && cas < least ? Tone::Caution : Tone::Plain))
        ImGui::SetTooltip("当前校准空速 (m/s)");
    std::snprintf(text, sizeof text, "最低 %.0f", least);
    if (item(Tone::Dim)) ImGui::SetTooltip("指令允许的最低校准空速 (m/s)");
    std::snprintf(text, sizeof text, "失速 %.0f", stall);
    if (item(Tone::Dim))
        ImGui::SetTooltip("当前重量下的失速速度 (m/s，载荷倍率 %.3f)",
                          d[ipc::kDerivedLoadRatio] > 0.0 ? d[ipc::kDerivedLoadRatio] : 1.0);
    if (flying && floor > 0.0) {
        std::snprintf(text, sizeof text, "底速 %.0f", floor);
        if (item(Tone::Caution)) ImGui::SetTooltip("保持高度的最低保护速度 (m/s)");
    }
    const double cap = d[ipc::kDerivedBankCapRad];
    if (flying && cap > 0.0 && cap < 1.05) {
        const double bank = std::abs(units::radiansToDegrees(s.eulerRad[0])), most = units::radiansToDegrees(cap);
        std::snprintf(text, sizeof text, "坡度 ≤ %.0f°", most);
        if (item(bank > most + 5.0 ? Tone::Caution : Tone::Dim))
            ImGui::SetTooltip("当前空速允许的最大转弯坡度");
    }
}

void MonitorGui::drawVehicleList() const {
    if (controls_ && controls_->plan2DockMode.load(std::memory_order_relaxed)) {
        return;
    }
    const auto preset = static_cast<WorkspacePreset>(
        std::clamp(controls_->workspacePreset.load(std::memory_order_relaxed), 0, kWorkspacePresetCount - 1));
    const std::uint32_t activePanels = panelsForWorkspace(preset, controls_->customPanelMask.load(std::memory_order_relaxed));
    if (!batch_ || (activePanels & kPanelFleet) == 0u) {
        controls_->leftDockRightPx.store(0.0f, std::memory_order_relaxed);
        controls_->leftDockTopPx.store(0.0f, std::memory_order_relaxed);
        return;
    }

    const Layout l = layout(controls_.get());
    ImGui::SetNextWindowPos(ImVec2(l.margin, l.listTop), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(l.listWidth, l.listHeight), ImGuiCond_Always);
    if (!beginMandatoryPanel("载具列表###vehicles", ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        ImGui::End();
        return;
    }
    ImGui::SetWindowFontScale(l.panelScale);

    const int selected = controls_->selectedVehicle.load(std::memory_order_relaxed);
    if (status_ && selected >= 0 && static_cast<std::size_t>(selected) < status_->size() &&
        static_cast<std::size_t>(selected) < batch_->states.size() &&
        (static_cast<std::size_t>(selected) >= vehicles_.size() || vehicles_[static_cast<std::size_t>(selected)].alive))
        drawStatus(batch_->states[static_cast<std::size_t>(selected)], (*status_)[static_cast<std::size_t>(selected)], false);

    const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY |
                                  ImGuiTableFlags_SizingStretchProp;
    if (ImGui::BeginTable("vehicles", 7, flags)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("名称", ImGuiTableColumnFlags_WidthStretch, 2.35f);
        ImGui::TableSetupColumn("控制", ImGuiTableColumnFlags_WidthStretch, 1.05f);
        ImGui::TableSetupColumn("海高 m");
        ImGui::TableSetupColumn("离地 m");
        ImGui::TableSetupColumn("空速");
        ImGui::TableSetupColumn("航向");
        ImGui::TableSetupColumn("状态");
        ImGui::TableHeadersRow();

        const bool strictAgentFog = controls_->fogOfWarMode.load(std::memory_order_relaxed) ==
                                    static_cast<int>(FogOfWarMode::AgentFogOfWar);
        for (std::size_t i = 0; i < batch_->states.size(); ++i) {
            if (i < vehicles_.size() && !vehicles_[i].alive) continue;
            if (strictAgentFog && !agentVisibleMask_.empty() &&
                (i >= agentVisibleMask_.size() || agentVisibleMask_[i] == 0u)) {
                continue; // Strict zero-truth-leakage: hide unperceived enemy slots in Agent Fog-of-War!
            }
            const auto& s = batch_->states[i];
            const bool isSelected = (static_cast<int>(i) == selected);
            const char* word = "";
            const int level =
                status_ && i < status_->size() && !s.onGround && !s.crashed ? severity((*status_)[i], &word) : 0;

            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            const ImVec2 cellPos = ImGui::GetCursorScreenPos();
            const float cellH = ImGui::GetTextLineHeight();
            const bool hasMeta = i < vehicles_.size();
            const LabelGlyph rowGlyph = hasMeta ? classifyVehicleGlyph(vehicles_[i].type, vehicles_[i].name) : LabelGlyph::Auto;
            const std::uint8_t rowIk = hasMeta ? inferListIconKind(vehicles_[i], rowGlyph) : 0u;
            char label[80];
            if (hasMeta && !vehicles_[i].name.empty()) std::snprintf(label, sizeof label, "%s", vehicles_[i].name.c_str());
            else std::snprintf(label, sizeof label, "v%zu", i);
            char selectableId[112];
            std::snprintf(selectableId, sizeof selectableId, "     %s##veh_%zu", label, i);
            if (ImGui::Selectable(selectableId, isSelected, ImGuiSelectableFlags_SpanAllColumns)) {
                controls_->selectedVehicle.store(static_cast<int>(i), std::memory_order_relaxed);
                controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
            }
            const float iconScale = l.scale * l.panelScale;
            drawTacticalGlyph(ImGui::GetWindowDrawList(), cellPos.x + 7.5f * iconScale, cellPos.y + cellH * 0.5f,
                              5.5f * iconScale, rowGlyph, rowIk, colour(242, 247, 255, 255),
                              glyphAccentFor(rowGlyph, rowIk, level, isSelected), iconScale);
            if (level) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1,
                                              level >= 2 ? colour(165, 32, 32, 100) : colour(180, 130, 20, 85));

            ImGui::TableSetColumnIndex(1);
            ImGui::TextDisabled("%s", i < vehicles_.size() && vehicles_[i].level ? vehicles_[i].level : "");
            ImGui::TableSetColumnIndex(2);
            ImGui::Text("%.0f", s.altitudeMslM);
            ImGui::TableSetColumnIndex(3);
            ImGui::Text("%.0f", s.altitudeAglM);
            ImGui::TableSetColumnIndex(4);
            ImGui::Text("%.0f", s.airspeedTrueMs);
            ImGui::TableSetColumnIndex(5);
            ImGui::Text("%.0f°", std::fmod(units::radiansToDegrees(s.eulerRad[2]) + 360.0, 360.0));
            ImGui::TableSetColumnIndex(6);
            if (s.diverged) ImGui::TextColored(warningText(), "发散");
            else if (s.crashed) ImGui::TextColored(warningText(), "坠毁");
            else if (level) ImGui::TextColored(level >= 2 ? warningText() : cautionText(), "%s", word);
            else ImGui::TextUnformatted(s.onGround ? "地面" : "空中");
        }
        ImGui::EndTable();
    }

    const ImVec2 winPos = ImGui::GetWindowPos();
    const ImVec2 winSz = ImGui::GetWindowSize();
    controls_->leftDockRightPx.store(winPos.x + winSz.x, std::memory_order_relaxed);
    controls_->leftDockTopPx.store(winPos.y, std::memory_order_relaxed);
    ImGui::End();
}

} // namespace fsim::ui
