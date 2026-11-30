#include "visualization/ui/MonitorGui.h"
#include "visualization/ui/MandatoryPanel.h"

#include "foundation/core/Units.h"
#include "visualization/scene/CameraController.h"
#include "visualization/ui/Colour.h"

#include <vsgImGui/imgui.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdio>

namespace fsim::ui {

namespace {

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
    // Frameless top command strip stays cleanly inside [margin .. 76% width] on 4K (clearing top-right clock)
    // and wraps cleanly without clipping on 1600x900 @ 150% DPI (B-43).
    l.topBarMaxWidth = std::min(l.display.x - 2.0f * l.margin, std::max(720.0f * l.scale, l.display.x * 0.76f));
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

void drawVerticalHairline(float s) {
    ImGui::SameLine(0.0f, 7.0f * s);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float fh = ImGui::GetFrameHeight();
    ImGui::GetWindowDrawList()->AddLine(ImVec2(p.x, p.y + fh * 0.16f), ImVec2(p.x, p.y + fh * 0.84f),
                                        colour(148, 178, 214, 58), 1.0f);
    ImGui::Dummy(ImVec2(1.0f, fh));
    ImGui::SameLine(0.0f, 7.0f * s);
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

    if (topBarY > 10.0f) dockBoxes.push_back({0.0f, 0.0f, topBarR > 10.0f ? topBarR + 8.0f * k : w * 0.76f, topBarY + 6.0f * k});
    if (leftDockR > 10.0f && leftDockT > 10.0f) dockBoxes.push_back({0.0f, leftDockT - 6.0f * k, leftDockR + 6.0f * k, h});
    if (bottomBarY > 10.0f && bottomBarY < h - 4.0f) {
        const float bL = leftDockR > 10.0f ? leftDockR : w * 0.25f;
        const float bR = (rightDockX > 10.0f && rightDockX < w - 10.0f) ? rightDockX : w * 0.75f;
        dockBoxes.push_back({bL, bottomBarY - 6.0f * k, bR, h});
    }
    if (rightDockX > 10.0f && rightDockX < w - 10.0f) dockBoxes.push_back({rightDockX - 6.0f * k, 0.0f, w, h});

    std::vector<Box> placedEdge = dockBoxes;
    placedEdge.reserve(dockBoxes.size() + labels_.size());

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
    const float safeL = padEdge;
    const float safeR = std::max(safeL + 60.0f, w - padEdge);
    const float safeT = padEdge;
    const float safeB = std::max(safeT + 60.0f, h - padEdge);

    for (const Label& l : labels_) {
        ImU32 bg = 0, border = 0, fg = 0, accent = 0;
        badgeColors(l, bg, border, fg, accent);

        if (!l.offscreen) {
            const ImVec2 size = ImGui::CalcTextSize(l.text.c_str());
            const float iconSpace = 20.0f * k;
            const float padX = 6.0f * k;
            const float padY = 2.5f * k;
            const float boxW = iconSpace + size.x + padX * 2.0f;
            const float boxH = std::max(size.y + padY * 2.0f, 17.5f * k);
            const ImVec2 lo(l.x + 10.0f * k, l.y - boxH * 0.5f);
            const ImVec2 hi(lo.x + boxW, lo.y + boxH);

            dl->AddRectFilled(lo, hi, bg, 3.5f * k);
            dl->AddRect(lo, hi, border, 3.5f * k, 0, (l.selected ? 1.5f : 1.0f) * k);
            dl->AddLine(ImVec2(l.x, l.y), ImVec2(lo.x, l.y), border, 1.3f * k);

            drawTacticalGlyph(dl, lo.x + padX + 7.2f * k, l.y, 6.6f * k, l.glyph, l.iconKind, fg, accent, k);
            dl->AddText(ImVec2(lo.x + padX + iconSpace, lo.y + (boxH - size.y) * 0.5f), fg, l.text.c_str());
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
    }
}

void MonitorGui::drawMonitor() const {
    const Layout l = layout(controls_.get());
    const float s = l.scale;
    const bool compact = (l.display.x / s) < 1380.0f;

    // Style A: Sleek Frameless Single-Row Viewport Command Strip (no bulky window title bar!).
    ImGui::SetNextWindowPos(ImVec2(l.margin, l.margin), ImGuiCond_Always);
    ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f),
                                        ImVec2(l.topBarMaxWidth, std::max(120.0f, l.listTop - 2.0f * l.margin)));

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 9.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f * s, 5.5f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5.5f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(8.0f * s, 4.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(5.0f * s, 5.0f * s));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(0.043f, 0.063f, 0.094f, 0.88f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.46f, 0.62f, 0.82f, 0.28f));

    const ImGuiWindowFlags barFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_AlwaysAutoResize;
    if (!beginMandatoryPanel("飞行监控###flightsim", barFlags)) {
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(5);
        return;
    }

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

    // =========================================================================
    // CLUSTER 1: Live FPS Indicator | Focus Vehicle Selector Pill | Telemetry
    // =========================================================================
    {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float fh = ImGui::GetFrameHeight();
        const float dotR = 3.6f * s;
        const ImU32 dotCol = fps >= 55.0 ? colour(59, 224, 131, 255)
                           : fps >= 30.0 ? colour(245, 182, 56, 255)
                                         : colour(242, 87, 87, 255);
        ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + dotR, p.y + fh * 0.5f), dotR, dotCol);
        ImGui::Dummy(ImVec2(dotR * 2.4f, fh));
        ImGui::SameLine(0.0f, 3.0f * s);
        ImGui::AlignTextToFramePadding();
        const ImVec4 fpsCol = fps >= 55.0 ? tint(0.32f, 0.94f, 0.56f)
                            : fps >= 30.0 ? cautionText()
                                          : warningText();
        ImGui::TextColored(fpsCol, "%.0f FPS", fps);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("帧耗时 %.1f ms · %.0f 步/s", frameMs, sps);
        }
    }

    // Focus target quick-switch pill ("◆ viper-1 ▾")
    if (batch_ && !batch_->states.empty()) {
        const int nVeh = static_cast<int>(batch_->states.size());
        const int sel = std::clamp(controls_->selectedVehicle.load(std::memory_order_relaxed), 0, nVeh - 1);
        const auto& st = batch_->states[static_cast<std::size_t>(sel)];
        const auto* meta = static_cast<std::size_t>(sel) < vehicles_.size() ? &vehicles_[static_cast<std::size_t>(sel)] : nullptr;
        const char* curName = (meta && !meta->name.empty()) ? meta->name.c_str() : "载具";

        drawVerticalHairline(s);
        const LabelGlyph curGlyph = meta ? classifyVehicleGlyph(meta->type, meta->name) : LabelGlyph::Auto;
        const std::uint8_t curIk = meta ? inferListIconKind(*meta, curGlyph) : 0u;
        const ImVec2 btnPos = ImGui::GetCursorScreenPos();
        const float btnFh = ImGui::GetFrameHeight();
        char focusBtn[112];
        std::snprintf(focusBtn, sizeof focusBtn, "     %s ▼###focus_btn", curName);
        ImGui::PushStyleColor(ImGuiCol_Button, tint(0.42f, 0.28f, 0.08f, 0.72f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.56f, 0.36f, 0.10f, 0.88f));
        if (ImGui::Button(focusBtn)) ImGui::OpenPopup("focus_vehicle_popup");
        ImGui::PopStyleColor(2);
        drawTacticalGlyph(ImGui::GetWindowDrawList(), btnPos.x + 14.0f * s, btnPos.y + btnFh * 0.5f,
                          5.6f * s, curGlyph, curIk, colour(255, 250, 238, 255),
                          glyphAccentFor(curGlyph, curIk, 0, true), s);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("点击直接切换聚焦载具（或按 Tab 轮切）");

        if (ImGui::BeginPopup("focus_vehicle_popup")) {
            ImGui::TextDisabled("聚焦载具（%zu 架在空）", live);
            ImGui::Separator();
            for (int i = 0; i < nVeh; ++i) {
                const bool hasMeta = static_cast<std::size_t>(i) < vehicles_.size();
                if (hasMeta && !vehicles_[static_cast<std::size_t>(i)].alive) continue;
                const LabelGlyph g = hasMeta
                    ? classifyVehicleGlyph(vehicles_[static_cast<std::size_t>(i)].type, vehicles_[static_cast<std::size_t>(i)].name)
                    : LabelGlyph::Auto;
                const std::uint8_t ik = hasMeta ? inferListIconKind(vehicles_[static_cast<std::size_t>(i)], g) : 0u;
                const ImVec2 rowPos = ImGui::GetCursorScreenPos();
                const float rowH = ImGui::GetTextLineHeight();
                char rowLabel[144];
                const char* nm = (hasMeta && !vehicles_[static_cast<std::size_t>(i)].name.empty())
                                     ? vehicles_[static_cast<std::size_t>(i)].name.c_str()
                                     : "载具";
                const char* tp = (hasMeta && !vehicles_[static_cast<std::size_t>(i)].type.empty())
                                     ? vehicles_[static_cast<std::size_t>(i)].type.c_str()
                                     : "";
                std::snprintf(rowLabel, sizeof rowLabel, "     %s  [%s]###foc_%d", nm, tp, i);
                if (ImGui::Selectable(rowLabel, i == sel)) {
                    controls_->selectedVehicle.store(i, std::memory_order_relaxed);
                    controls_->focusJumpRequested.store(true, std::memory_order_relaxed);
                }
                const ImU32 fgCol = colour(242, 247, 255, 255);
                const ImU32 accCol = glyphAccentFor(g, ik, 0, i == sel);
                drawTacticalGlyph(ImGui::GetWindowDrawList(), rowPos.x + 8.0f * s, rowPos.y + rowH * 0.5f,
                                  5.8f * s, g, ik, fgCol, accCol, s);
            }
            ImGui::EndPopup();
        }

        if (!compact) {
            ImGui::SameLine(0.0f, 6.0f * s);
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("%.0fm · %.0fm/s · %03.0f°",
                                st.altitudeMslM, st.airspeedTrueMs,
                                std::fmod(units::radiansToDegrees(st.eulerRad[2]) + 360.0, 360.0));
        }
    }

    // Mirror status pill (only when mirroring a live simulation world)
    if (source_.mirror) {
        drawVerticalHairline(s);
        if (!source_.attached) {
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(cautionText(), "等待仿真");
            if (!source_.available.empty()) {
                ImGui::SameLine();
                if (ImGui::Button("接入")) ImGui::OpenPopup("mirror_world_popup");
            }
        } else {
            char wBtn[96];
            std::snprintf(wBtn, sizeof wBtn, "%s %.0fs%s###world_btn", source_.world.c_str(), source_.simTime,
                          source_.available.size() > 1 ? " ▼" : "");
            if (ImGui::Button(wBtn) && source_.available.size() > 1) ImGui::OpenPopup("mirror_world_popup");
            if (!source_.publisherAlive) {
                ImGui::SameLine();
                ImGui::TextColored(warningText(), "已退出");
            } else if (source_.ageSeconds > 2.0) {
                ImGui::SameLine();
                ImGui::TextColored(cautionText(), "停更");
            }
        }
        if (ImGui::BeginPopup("mirror_world_popup")) {
            for (std::size_t i = 0; i < source_.available.size(); ++i) {
                const bool sel = (source_.available[i] == source_.world);
                if (ImGui::Selectable(source_.available[i].c_str(), sel) && !sel)
                    controls_->attachWorld.store(static_cast<int>(i), std::memory_order_relaxed);
            }
            ImGui::EndPopup();
        }
    }

    // =========================================================================
    // CLUSTER 2: Role-Based Workspace Segmented Control + Extensible "+ 面板"
    // =========================================================================
    drawVerticalHairline(s);
    int activePreset = std::clamp(controls_->workspacePreset.load(std::memory_order_relaxed), 0, kWorkspacePresetCount - 1);
    const struct PresetDef {
        WorkspacePreset id;
        const char* label;
        const char* tip;
    } presets[] = {
        {WorkspacePreset::Clean,    "纯净", "纯观战模式（关闭全部侧边与底栏面板，零遮挡）"},
        {WorkspacePreset::AirRadar, "空战", "机载雷达 + 原生信号级多普勒（可用时）+ 载具列表"},
        {WorkspacePreset::Flight,   "飞控", "本机 6-DOF 气动推进 + 数据链/融合航迹 + 载具列表"},
    };
    for (int i = 0; i < 3; ++i) {
        if (i > 0) ImGui::SameLine(0.0f, 3.0f * s);
        const bool isAct = (activePreset == static_cast<int>(presets[i].id));
        if (isAct) {
            ImGui::PushStyleColor(ImGuiCol_Button, tint(0.14f, 0.46f, 0.78f, 0.96f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.18f, 0.54f, 0.88f, 1.0f));
        } else {
            ImGui::PushStyleColor(ImGuiCol_Button, tint(0.10f, 0.14f, 0.20f, 0.65f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.16f, 0.22f, 0.32f, 0.85f));
        }
        if (ImGui::Button(presets[i].label)) {
            activePreset = static_cast<int>(presets[i].id);
            controls_->workspacePreset.store(activePreset, std::memory_order_relaxed);
            controls_->customPanelMask.store(panelsForWorkspace(presets[i].id, 0u), std::memory_order_relaxed);
        }
        ImGui::PopStyleColor(2);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", presets[i].tip);
    }

    ImGui::SameLine(0.0f, 4.0f * s);
    const bool isCustomOrExt = (activePreset == static_cast<int>(WorkspacePreset::Custom) ||
                                activePreset == static_cast<int>(WorkspacePreset::Emso) ||
                                activePreset == static_cast<int>(WorkspacePreset::Weapon) ||
                                activePreset == static_cast<int>(WorkspacePreset::Avionics));
    if (isCustomOrExt) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.14f, 0.46f, 0.78f, 0.92f));
    if (ImGui::Button("+ 面板 ▼")) ImGui::OpenPopup("workspace_plugins_popup");
    if (isCustomOrExt) ImGui::PopStyleColor();

    if (ImGui::BeginPopup("workspace_plugins_popup")) {
        ImGui::TextDisabled("自由勾选面板（100%% 真实原生数据，不再强制显示雷达）");
        if (ImGui::SmallButton("航电全开预设 (VIS-M15)")) {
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
        modCheck("机载雷达 B-Scope / PPI（含干扰条与凹口）", kPanelRadar);
        modCheck("原生距离-多普勒（绿磷信号级 R-D · 实时/回放同构）", kPanelSignal);
        modCheck("360° 极坐标 RWR 威胁环与本机电子战", kPanelEw);
        modCheck("EO/IR 热成像吊舱 FLIR（白热/黑热 + LRF）", kPanelEoir);
        modCheck("导弹导引头实时画面 PiP（焦平面 / RF R-D）", kPanelSeekerPip);
        modCheck("SAR 聚束 / 气象 dBZ / 地形净空雷达", kPanelSarWx);
        modCheck("HSD 战术态势与 SMS 弹药 / 机炮 / 质心", kPanelHsdSms);
        ImGui::Separator();
        modCheck("本机武器包线与外挂状态", kPanelWeapon);
        modCheck("本机 6-DOF 气动舵面与推进", kPanelAero);
        modCheck("本机数据链 / PNT / 融合航迹", kPanelComms);
        modCheck("左下角载具列表", kPanelFleet);
        if (changed) {
            controls_->customPanelMask.store(curMask, std::memory_order_relaxed);
            controls_->workspacePreset.store(static_cast<int>(WorkspacePreset::Custom), std::memory_order_relaxed);
        }
        ImGui::EndPopup();
    }

    // =========================================================================
    // CLUSTER 3: Viewport Environment Tools (Camera | 3-D Layers | Clock | Layout)
    // =========================================================================
    if (!compact) {
        drawVerticalHairline(s);
    }

    // Camera Mode Dropdown Pill + Reset
    int camMode = std::clamp(controls_->cameraMode.load(std::memory_order_relaxed), 0, world::CameraController::kModeCount - 1);
    bool alignNose = controls_->alignCameraWithNose.load(std::memory_order_relaxed);
    bool followWpn = controls_->followLaunchedWeapon.load(std::memory_order_relaxed);
    const char* camShort[] = {"追踪", "环绕", "总览", "自由"};
    const char* camLong[] = {"追踪视角 (Chase)", "环绕视角 (Orbit)", "正北总览 (Overview)", "自由视角 (右键水平拖拽)"};
    char camBtn[64];
    if (alignNose && (camMode == 0 || camMode == 1))
        std::snprintf(camBtn, sizeof camBtn, "%s·视线 ▼###cam_btn", camShort[camMode]);
    else
        std::snprintf(camBtn, sizeof camBtn, "%s ▼###cam_btn", camShort[camMode]);
    if (alignNose && (camMode == 0 || camMode == 1)) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.12f, 0.44f, 0.68f, 0.92f));
    if (ImGui::Button(camBtn)) ImGui::OpenPopup("cam_mode_popup");
    if (alignNose && (camMode == 0 || camMode == 1)) ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("切换机位视角、视线对齐与发射切弹选项（快捷键 C 轮切模式）");
    if (ImGui::BeginPopup("cam_mode_popup")) {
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
            ImGui::SetTooltip("开启后相机航向/俯仰/滚转随载具 3-D 机头视线同步（追踪/环绕模式），关闭则保持水平地平线基准");
        }
        if (ImGui::Checkbox("导弹发射自动切弹跟随", &followWpn)) {
            controls_->followLaunchedWeapon.store(followWpn, std::memory_order_relaxed);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("开启后，仅当当前正在跟随发射机时才平滑过渡并切至其发射的导弹；跟随其他飞机时保持不动；关闭则始终保持跟随发射机");
        }
        ImGui::EndPopup();
    }
    ImGui::SameLine(0.0f, 3.0f * s);
    if (ImGui::Button("重置")) controls_->cameraReset.store(true, std::memory_order_relaxed);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("重置相机视距与角度 [R]");

    // 3-D Tactical Overlays, VIS-M15 Engineering Overlays, Fog-of-War & Cloud Clearance Popover
    std::uint32_t mask = controls_->tacticalOverlayMask.load(std::memory_order_relaxed);
    std::uint32_t engMask = controls_->engineeringOverlayMask.load(std::memory_order_relaxed);
    int fowMode = std::clamp(controls_->fogOfWarMode.load(std::memory_order_relaxed), 0, kFogOfWarModeCount - 1);
    bool clearClouds = controls_->clearCloudsAboveEntities.load(std::memory_order_relaxed);
    ImGui::SameLine(0.0f, 5.0f * s);
    const bool any3d = (mask != 0u || engMask != 0u || clearClouds || (compact && fowMode != 0));
    if (any3d) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.11f, 0.39f, 0.50f, 0.88f));
    const char* layerLabel = (engMask != 0u && mask != 0u)        ? "3-D 图层 · 全/透视 ▼"
                           : (engMask != 0u)                      ? "3-D 图层 · 透视 ▼"
                           : (mask == kOverlayAll && clearClouds) ? "3-D 图层 · 全开/避云 ▼"
                           : (mask == kOverlayAll)                ? "3-D 图层 · 全开 ▼"
                           : (mask != 0u && clearClouds)          ? "3-D 图层 · 部分/避云 ▼"
                           : (mask != 0u)                         ? "3-D 图层 · 部分 ▼"
                           : clearClouds                          ? "3-D 图层 · 避云 ▼"
                                                                  : "3-D 图层 · 关 ▼";
    if (ImGui::Button(layerLabel)) ImGui::OpenPopup("tact_overlay_popup");
    if (any3d) ImGui::PopStyleColor();

    if (ImGui::BeginPopup("tact_overlay_popup")) {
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
        ImGui::TextDisabled("远距视野防云遮挡");
        if (ImGui::Checkbox("实体区域上方隐藏云层（柔和边缘）", &clearClouds)) {
            controls_->clearCloudsAboveEntities.store(clearClouds, std::memory_order_relaxed);
        }
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("开启后平滑清除所有实体所在区域上方的云层，保留边缘缓慢过渡与下方云海");
        }
        ImGui::EndPopup();
    }

    // Dedicated Fog-of-War Dual-Reality Pill on wide screens (4K / 1440p / 1080p)
    if (!compact) {
        ImGui::SameLine(0.0f, 5.0f * s);
        const char* fowShort[3] = {"真值 ▼###fow_btn", "迷雾 ▼###fow_btn", "分屏 ▼###fow_btn"};
        if (fowMode != 0) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.10f, 0.48f, 0.56f, 0.94f));
        if (ImGui::Button(fowShort[fowMode])) ImGui::OpenPopup("fow_mode_popup");
        if (fowMode != 0) ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("切换裁判真值 / 纯智能体战争迷雾 (truth=0) / 分屏对比 [快捷键 F]");
        if (ImGui::BeginPopup("fow_mode_popup")) {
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
            ImGui::EndPopup();
        }
    }

    // Scene Solar Clock Popover (00:00..24:00 local solar time + presets + Real-Time UTC)
    const double reqSolar = controls_->solarLocalHours.load(std::memory_order_relaxed);
    const double shownSolar = controls_->activeSolarLocalHours.load(std::memory_order_relaxed);
    const double normH = std::fmod(std::max(0.0, shownSolar) + 24.0, 24.0);
    const int dispHr = static_cast<int>(normH) % 24;
    const int dispMin = static_cast<int>(std::floor((normH - std::floor(normH)) * 60.0 + 0.5)) % 60;
    const bool realClock = (reqSolar < -0.5 && reqSolar > -1.5);
    char clockBtn[48];
    if (realClock) std::snprintf(clockBtn, sizeof clockBtn, "时钟 实时 %02d:%02d ▼###solar_clk", dispHr, dispMin);
    else std::snprintf(clockBtn, sizeof clockBtn, "时钟 %02d:%02d ▼###solar_clk", dispHr, dispMin);
    ImGui::SameLine(0.0f, 5.0f * s);
    ImGui::PushStyleColor(ImGuiCol_Button, tint(0.32f, 0.25f, 0.11f, 0.86f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, tint(0.44f, 0.34f, 0.15f, 0.96f));
    if (ImGui::Button(clockBtn)) ImGui::OpenPopup("solar_clock_popup");
    ImGui::PopStyleColor(2);

    if (ImGui::BeginPopup("solar_clock_popup")) {
        const double sunEl = controls_->activeSunElevationDeg.load(std::memory_order_relaxed);
        ImGui::Text("场景光照时钟（当地太阳时）");
        ImGui::SameLine(0.0f, 10.0f * s);
        ImGui::TextColored(sunEl > 5.0 ? tint(1.0f, 0.84f, 0.36f) : tint(0.56f, 0.72f, 0.96f),
                           "高度角 %+.0f°", sunEl);
        float sliderH = static_cast<float>(normH);
        char fmtBuf[16];
        std::snprintf(fmtBuf, sizeof fmtBuf, "%02d:%02d", dispHr, dispMin);
        ImGui::SetNextItemWidth(250.0f * s);
        if (ImGui::SliderFloat("##solar_slider", &sliderH, 0.0f, 23.98f, fmtBuf)) {
            controls_->solarLocalHours.store(static_cast<double>(sliderH), std::memory_order_relaxed);
        }
        struct SolarPreset { const char* label; double hours; };
        static constexpr SolarPreset kPresets[] = {
            {"清晨", 7.5}, {"正午", 12.5}, {"午后", 14.5}, {"黄昏", 17.25}, {"夜晚", 22.0}, {"实时", -1.0},
        };
        for (int i = 0; i < 6; ++i) {
            if (i > 0) ImGui::SameLine(0.0f, 4.0f * s);
            const bool act = (kPresets[i].hours < 0.0) ? realClock
                                                       : (reqSolar >= 0.0 && std::abs(reqSolar - kPresets[i].hours) < 0.35);
            if (act) ImGui::PushStyleColor(ImGuiCol_Button, tint(0.18f, 0.46f, 0.76f, 0.96f));
            if (ImGui::SmallButton(kPresets[i].label)) {
                controls_->solarLocalHours.store(kPresets[i].hours, std::memory_order_relaxed);
            }
            if (act) ImGui::PopStyleColor();
        }
        ImGui::EndPopup();
    }

    // Display Resolution & Layout Settings Popover
    const int curResPreset = std::clamp(controls_->renderResolution.load(std::memory_order_relaxed),
                                        0, kRenderResolutionPresetCount - 1);
    const char* resShortLabels[3] = {"1K", "2K", "4K"};
    char settingsBtn[40];
    if (compact) std::snprintf(settingsBtn, sizeof settingsBtn, "设置 ▼###layout_btn");
    else std::snprintf(settingsBtn, sizeof settingsBtn, "设置 %s ▼###layout_btn", resShortLabels[curResPreset]);
    ImGui::SameLine(0.0f, 5.0f * s);
    if (curResPreset != static_cast<int>(RenderResolutionPreset::Res4K)) {
        ImGui::PushStyleColor(ImGuiCol_Button, tint(0.14f, 0.34f, 0.56f, 0.90f));
    }
    if (ImGui::Button(settingsBtn)) ImGui::OpenPopup("layout_settings_popup");
    if (curResPreset != static_cast<int>(RenderResolutionPreset::Res4K)) {
        ImGui::PopStyleColor();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("切换 1K / 2K / 4K 渲染分辨率（始终全屏，UI 原生清晰）及面板布局缩放");

    if (ImGui::BeginPopup("layout_settings_popup")) {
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
            ImGui::TextDisabled("当前 3-D 渲染: %ux%u · 全屏输出: %ux%u",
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
        ImGui::EndPopup();
    }

    // Demo-only compact pause/step inline (when NOT in mirror and NOT showing replay bottom bar)
    const double rStart = controls_->replayStart.load(std::memory_order_relaxed);
    const double rEnd = controls_->replayEnd.load(std::memory_order_relaxed);
    if (!source_.mirror && !(rEnd > rStart)) {
        drawVerticalHairline(s);
        bool paused = controls_->paused.load(std::memory_order_relaxed);
        if (ImGui::Button(paused ? "继续" : "暂停")) controls_->paused.store(!paused, std::memory_order_relaxed);
        ImGui::SameLine(0.0f, 3.0f * s);
        if (ImGui::Button("单步")) controls_->singleStep.store(true, std::memory_order_relaxed);
        if (!compact) {
            ImGui::SameLine(0.0f, 6.0f * s);
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("t=%.1fs", simTime);
        }
    }

    const ImVec2 winPos = ImGui::GetWindowPos();
    const ImVec2 winSz = ImGui::GetWindowSize();
    controls_->topBarBottomPx.store(winPos.y + winSz.y, std::memory_order_relaxed);
    controls_->topBarRightPx.store(winPos.x + winSz.x, std::memory_order_relaxed);

    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(5);

    // Floating VIS-M15 Engineering Telemetry Strip right beneath the top bar when any 3-D engineering layer is active
    if (!engineeringSummary_.empty() && controls_->engineeringOverlayMask.load(std::memory_order_relaxed) != 0u) {
        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        const ImVec2 tSz = ImGui::CalcTextSize(engineeringSummary_.c_str());
        const float padX = 11.0f * s, padY = 4.0f * s;
        const float x0 = l.margin;
        const float y0 = winPos.y + winSz.y + 6.0f * s;
        const float x1 = std::min(l.display.x - l.margin, x0 + tSz.x + padX * 2.0f);
        const float y1 = y0 + tSz.y + padY * 2.0f;
        bg->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), colour(12, 22, 34, 226), 7.0f * s);
        bg->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), colour(86, 212, 244, 195), 7.0f * s, 0, 1.1f * s);
        bg->AddText(ImVec2(x0 + padX, y0 + padY), colour(224, 246, 255, 255), engineeringSummary_.c_str());
    }
}

void MonitorGui::drawReplayBar() const {
    const double start = controls_->replayStart.load(std::memory_order_relaxed);
    const double end = controls_->replayEnd.load(std::memory_order_relaxed);
    if (source_.mirror || !(end > start)) {
        controls_->bottomBarTopPx.store(0.0f, std::memory_order_relaxed);
        return;
    }

    const Layout l = layout(controls_.get());
    const float s = l.scale;
    const float barW = std::min(680.0f * s, std::max(340.0f * s, l.display.x * 0.48f));
    const float leftR = controls_->leftDockRightPx.load(std::memory_order_relaxed);
    const float rightL = controls_->rightDockLeftPx.load(std::memory_order_relaxed);
    const float availLeft = leftR > 10.0f ? (leftR + 12.0f * s) : l.margin;
    const float availRight = (rightL > 10.0f && rightL < l.display.x - 10.0f) ? (rightL - 12.0f * s) : (l.display.x - l.margin);
    const float actualW = std::min(barW, std::max(240.0f * s, availRight - availLeft));
    const float centerX = (availLeft + availRight) * 0.5f;
    const float posX = std::clamp(centerX - actualW * 0.5f, availLeft, std::max(availLeft, availRight - actualW));
    const float barH = 42.0f * s;

    ImGui::SetNextWindowPos(ImVec2(posX, l.display.y - l.margin - barH), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(actualW, barH), ImGuiCond_Always);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 18.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f * s, 6.0f * s));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 6.0f * s);
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(5.0f * s, 4.0f * s));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, tint(0.043f, 0.063f, 0.094f, 0.90f));
    ImGui::PushStyleColor(ImGuiCol_Border, tint(0.46f, 0.62f, 0.82f, 0.30f));

    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                   ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;
    if (!beginMandatoryPanel("回放控制###replay_bar", flags)) {
        ImGui::End();
        ImGui::PopStyleColor(2);
        ImGui::PopStyleVar(4);
        return;
    }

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

    controls_->bottomBarTopPx.store(ImGui::GetWindowPos().y, std::memory_order_relaxed);
    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(4);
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
