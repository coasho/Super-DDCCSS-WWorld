#include "visualization/scene/CarrierVisuals.h"

#include "visualization/scene/FlatGeometry.h"

#include <algorithm>
#include <cmath>

namespace fsim::world {

namespace {

void emitTri(std::vector<vsg::vec3>& verts, std::vector<vsg::vec3>& norms, std::vector<vsg::vec4>& cols,
             const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c, const vsg::vec4& color) {
    const vsg::vec3 ab = b - a;
    const vsg::vec3 ac = c - a;
    vsg::vec3 n = vsg::cross(ab, ac);
    const float len = vsg::length(n);
    n = len > 1e-6f ? (n / len) : vsg::vec3(0.0f, 0.0f, -1.0f);
    verts.push_back(a); verts.push_back(b); verts.push_back(c);
    norms.push_back(n); norms.push_back(n); norms.push_back(n);
    cols.push_back(color); cols.push_back(color); cols.push_back(color);
}

void emitQuad(std::vector<vsg::vec3>& verts, std::vector<vsg::vec3>& norms, std::vector<vsg::vec4>& cols,
              const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c, const vsg::vec3& d,
              const vsg::vec4& color) {
    emitTri(verts, norms, cols, a, b, c, color);
    emitTri(verts, norms, cols, a, c, d, color);
}

vsg::vec4 scaleRgb(const vsg::vec4& c, float s) noexcept {
    return vsg::vec4(c.r * s, c.g * s, c.b * s, c.a);
}

void emitBox(std::vector<vsg::vec3>& verts, std::vector<vsg::vec3>& norms, std::vector<vsg::vec4>& cols,
             float x0, float x1, float y0, float y1, float zTop, float zBot, const vsg::vec4& color) {
    // Ship body frame: +x fwd, +y starboard, +z down (so zTop < zBot)
    const vsg::vec3 t00(x0, y0, zTop), t10(x1, y0, zTop), t11(x1, y1, zTop), t01(x0, y1, zTop);
    const vsg::vec3 b00(x0, y0, zBot), b10(x1, y0, zBot), b11(x1, y1, zBot), b01(x0, y1, zBot);
    // Top face (outward normal -z = up)
    emitQuad(verts, norms, cols, t00, t01, t11, t10, color);
    // Bottom face (+z)
    emitQuad(verts, norms, cols, b00, b10, b11, b01, scaleRgb(color, 0.65f));
    // Bow (+x)
    emitQuad(verts, norms, cols, t10, t11, b11, b10, scaleRgb(color, 0.92f));
    // Stern (-x)
    emitQuad(verts, norms, cols, t01, t00, b00, b01, scaleRgb(color, 0.80f));
    // Starboard (+y)
    emitQuad(verts, norms, cols, t11, t01, b01, b11, scaleRgb(color, 0.88f));
    // Port (-y)
    emitQuad(verts, norms, cols, t00, t10, b10, b00, scaleRgb(color, 0.86f));
}

void emitDeckStrip(std::vector<vsg::vec3>& verts, std::vector<vsg::vec3>& norms, std::vector<vsg::vec4>& cols,
                   const effects::CarrierGeometry& g, double along0, double along1,
                   double crossCenter, double halfWidth, float zLiftM, const vsg::vec4& color) {
    double x00 = 0, y00 = 0, x01 = 0, y01 = 0, x11 = 0, y11 = 0, x10 = 0, y10 = 0;
    g.angledToShipXY(along0, crossCenter - halfWidth, x00, y00);
    g.angledToShipXY(along0, crossCenter + halfWidth, x01, y01);
    g.angledToShipXY(along1, crossCenter + halfWidth, x11, y11);
    g.angledToShipXY(along1, crossCenter - halfWidth, x10, y10);
    const float z = static_cast<float>(-g.deckHeightMslM - static_cast<double>(zLiftM));
    emitQuad(verts, norms, cols,
             vsg::vec3(static_cast<float>(x00), static_cast<float>(y00), z),
             vsg::vec3(static_cast<float>(x01), static_cast<float>(y01), z),
             vsg::vec3(static_cast<float>(x11), static_cast<float>(y11), z),
             vsg::vec3(static_cast<float>(x10), static_cast<float>(y10), z),
             color);
}

void writeQuadRaw(vsg::vec3* outV, vsg::vec4* outC, std::size_t& idx, std::size_t maxV,
                  const vsg::vec3& a, const vsg::vec3& b, const vsg::vec3& c, const vsg::vec3& d,
                  const vsg::vec4& color) noexcept {
    if (idx + 6u > maxV) return;
    outV[idx + 0] = a; outV[idx + 1] = b; outV[idx + 2] = c;
    outV[idx + 3] = a; outV[idx + 4] = c; outV[idx + 5] = d;
    for (std::size_t k = 0; k < 6u; ++k) outC[idx + k] = color;
    idx += 6u;
}

void writeRibbonSegment(vsg::vec3* outV, vsg::vec4* outC, std::size_t& idx, std::size_t maxV,
                        const vsg::vec3& p0, const vsg::vec3& p1, float halfWidth,
                        const vsg::vec4& color) noexcept {
    const vsg::vec3 d = p1 - p0;
    const float horiz = std::hypot(d.x, d.y);
    vsg::vec3 side(0.0f, halfWidth, 0.0f);
    if (horiz > 1e-4f) {
        side = vsg::vec3(-d.y / horiz * halfWidth, d.x / horiz * halfWidth, 0.0f);
    }
    writeQuadRaw(outV, outC, idx, maxV, p0 - side, p0 + side, p1 + side, p1 - side, color);
}

} // namespace

vsg::dmat4 CarrierVisuals::shipToEcefMatrix(const effects::CarrierState& state) noexcept {
    const double* R = state.rotationShipToEcef;
    vsg::dmat4 m;
    for (std::size_t r = 0; r < 3; ++r)
        for (std::size_t c = 0; c < 3; ++c) m(c, r) = R[r * 3 + c];
    m(3, 0) = state.positionEcef[0];
    m(3, 1) = state.positionEcef[1];
    m(3, 2) = state.positionEcef[2];
    m(0, 3) = m(1, 3) = m(2, 3) = 0.0;
    m(3, 3) = 1.0;
    return m;
}

CarrierVisuals::MeshStats CarrierVisuals::buildStaticCarrierMesh(
    const effects::CarrierGeometry& geom,
    std::vector<vsg::vec3>& vertices,
    std::vector<vsg::vec3>& normals,
    std::vector<vsg::vec4>& colors) {

    vertices.clear();
    normals.clear();
    colors.clear();
    MeshStats stats{};

    // Authentic US Navy linear-space PBR palette
    const vsg::vec4 kHullGrey(0.28f, 0.31f, 0.34f, 1.0f);       // Navy haze grey
    const vsg::vec4 kHullDark(0.18f, 0.20f, 0.23f, 1.0f);       // Sponson underside shadow
    const vsg::vec4 kBootRed(0.32f, 0.07f, 0.06f, 1.0f);        // Anti-fouling red boot-topping
    const vsg::vec4 kDeckNonskid(0.075f, 0.080f, 0.088f, 1.0f); // Dark charcoal flight deck nonskid
    const vsg::vec4 kIslandGrey(0.33f, 0.36f, 0.39f, 1.0f);     // Superstructure island
    const vsg::vec4 kBridgeGlass(0.04f, 0.08f, 0.11f, 1.0f);    // PriFly bridge windows
    const vsg::vec4 kWhiteMark(0.86f, 0.86f, 0.84f, 1.0f);      // Crisp runway white
    const vsg::vec4 kYellowMark(0.85f, 0.65f, 0.10f, 1.0f);     // Foul line / catapult amber-yellow
    const vsg::vec4 kRedMark(0.75f, 0.12f, 0.10f, 1.0f);        // Foul line red stripe
    const vsg::vec4 kCatRail(0.16f, 0.17f, 0.19f, 1.0f);        // Steel catapult track slot

    const float zDeck = static_cast<float>(-geom.deckHeightMslM);
    const float zGallery = zDeck + 4.8f; // Gallery deck underside
    const float zWater = 0.0f;
    const float zKeel = 11.3f;           // 37 ft draft below calm waterline

    // 1. Longitudinal lofted hull + flight deck matching exact CarrierGeometry::isPointOnDeck planform!
    const std::array<float, 7> xStations = {-166.4f, -125.0f, -75.0f, 0.0f, 72.0f, 125.0f, 166.4f};
    auto deckEdgesAt = [&](float x, float& yPort, float& yStbd) {
        const float halfLen = static_cast<float>(0.5 * geom.lengthM);
        yStbd = 34.3f;
        if (x > 85.0f) {
            const float t = std::clamp((x - 85.0f) / (halfLen - 85.0f), 0.0f, 1.0f);
            yStbd = 34.3f + t * (19.5f - 34.3f);
        } else if (x < -125.0f) {
            const float t = std::clamp((-125.0f - x) / (halfLen - 125.0f), 0.0f, 1.0f);
            yStbd = 34.3f + t * (28.0f - 34.3f);
        }
        yPort = -42.5f;
        if (x > 72.0f) {
            const float t = std::clamp((x - 72.0f) / (halfLen - 72.0f), 0.0f, 1.0f);
            yPort = -42.5f + t * (-19.5f - (-42.5f));
        } else if (x < -75.0f) {
            const float t = std::clamp((-75.0f - x) / (halfLen - 75.0f), 0.0f, 1.0f);
            yPort = -42.5f + t * (-26.5f - (-42.5f));
        }
    };
    auto hullHalfBeamAt = [&](float x) {
        const float halfW = static_cast<float>(0.5 * geom.hullWaterlineWidthM);
        if (x > 95.0f) {
            const float t = std::clamp((x - 95.0f) / (166.4f - 95.0f), 0.0f, 1.0f);
            return halfW * (1.0f - 0.82f * t * t);
        }
        if (x < -115.0f) {
            const float t = std::clamp((-115.0f - x) / (166.4f - 115.0f), 0.0f, 1.0f);
            return halfW * (1.0f - 0.30f * t);
        }
        return halfW;
    };

    for (std::size_t i = 0; i + 1 < xStations.size(); ++i) {
        const float x0 = xStations[i], x1 = xStations[i + 1];
        float yp0 = 0, ys0 = 0, yp1 = 0, ys1 = 0;
        deckEdgesAt(x0, yp0, ys0);
        deckEdgesAt(x1, yp1, ys1);
        const float hb0 = hullHalfBeamAt(x0), hb1 = hullHalfBeamAt(x1);
        const float kb0 = hb0 * 0.72f, kb1 = hb1 * 0.72f;

        // Flight deck top surface (exact physics deck elevation zDeck)
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x0, yp0, zDeck), vsg::vec3(x0, ys0, zDeck),
                 vsg::vec3(x1, ys1, zDeck), vsg::vec3(x1, yp1, zDeck), kDeckNonskid);

        // Flight deck coaming / gallery deck edge fascia (vertical band)
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x1, ys1, zDeck), vsg::vec3(x0, ys0, zDeck),
                 vsg::vec3(x0, ys0, zGallery), vsg::vec3(x1, ys1, zGallery), kHullGrey);
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x0, yp0, zDeck), vsg::vec3(x1, yp1, zDeck),
                 vsg::vec3(x1, yp1, zGallery), vsg::vec3(x0, yp0, zGallery), kHullGrey);

        // Flared sponson underside connecting gallery deck edge down to waterline hull topside
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x1, ys1, zGallery), vsg::vec3(x0, ys0, zGallery),
                 vsg::vec3(x0, hb0, zWater - 2.5f), vsg::vec3(x1, hb1, zWater - 2.5f), kHullDark);
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x0, yp0, zGallery), vsg::vec3(x1, yp1, zGallery),
                 vsg::vec3(x1, -hb1, zWater - 2.5f), vsg::vec3(x0, -hb0, zWater - 2.5f), kHullDark);

        // Upper waterline hull grey band
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x1, hb1, zWater - 2.5f), vsg::vec3(x0, hb0, zWater - 2.5f),
                 vsg::vec3(x0, hb0, zWater + 1.0f), vsg::vec3(x1, hb1, zWater + 1.0f), kHullGrey);
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x0, -hb0, zWater - 2.5f), vsg::vec3(x1, -hb1, zWater - 2.5f),
                 vsg::vec3(x1, -hb1, zWater + 1.0f), vsg::vec3(x0, -hb0, zWater + 1.0f), kHullGrey);

        // Underwater red anti-fouling boot-topping to keel
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x1, hb1, zWater + 1.0f), vsg::vec3(x0, hb0, zWater + 1.0f),
                 vsg::vec3(x0, kb0, zKeel), vsg::vec3(x1, kb1, zKeel), kBootRed);
        emitQuad(vertices, normals, colors,
                 vsg::vec3(x0, -hb0, zWater + 1.0f), vsg::vec3(x1, -hb1, zWater + 1.0f),
                 vsg::vec3(x1, -kb1, zKeel), vsg::vec3(x0, -kb0, zKeel), kBootRed);
    }

    // Stern transom & bow stem closures
    {
        float yp = 0, ys = 0;
        deckEdgesAt(-166.4f, yp, ys);
        const float hb = hullHalfBeamAt(-166.4f);
        emitQuad(vertices, normals, colors,
                 vsg::vec3(-166.4f, ys, zDeck), vsg::vec3(-166.4f, yp, zDeck),
                 vsg::vec3(-166.4f, -hb, zWater + 1.0f), vsg::vec3(-166.4f, hb, zWater + 1.0f), kHullDark);
        deckEdgesAt(166.4f, yp, ys);
        const float hbf = hullHalfBeamAt(166.4f);
        emitQuad(vertices, normals, colors,
                 vsg::vec3(166.4f, yp, zDeck), vsg::vec3(166.4f, ys, zDeck),
                 vsg::vec3(166.4f, hbf, zWater + 1.0f), vsg::vec3(166.4f, -hbf, zWater + 1.0f), kHullGrey);
    }

    // 2. Starboard Island Superstructure (Ford/Nimitz aft-starboard profile) + PriFly + Radar Mast
    // Positioned safely clear of angled landing strip & catapults: x in [-96, -54], y in [22.5, 34.0]
    emitBox(vertices, normals, colors, -94.0f, -56.0f, 23.0f, 33.8f, zDeck - 17.5f, zDeck, kIslandGrey);
    // PriFly bridge deck overhang & dark tinted glazing
    emitBox(vertices, normals, colors, -86.0f, -60.0f, 21.8f, 33.2f, zDeck - 22.5f, zDeck - 17.5f, kIslandGrey);
    emitBox(vertices, normals, colors, -84.0f, -61.5f, 21.5f, 23.0f, zDeck - 21.4f, zDeck - 18.6f, kBridgeGlass);
    // Upper phased-array radar deckhouse & main mast spire
    emitBox(vertices, normals, colors, -82.0f, -66.0f, 24.5f, 32.0f, zDeck - 31.0f, zDeck - 22.5f, kIslandGrey);
    emitBox(vertices, normals, colors, -75.5f, -72.5f, 27.2f, 29.8f, zDeck - 44.0f, zDeck - 31.0f, kHullGrey);
    // Yardarm & TACAN radome atop mast
    emitBox(vertices, normals, colors, -74.5f, -73.5f, 22.0f, 35.0f, zDeck - 38.0f, zDeck - 37.2f, kHullGrey);
    emitBox(vertices, normals, colors, -75.0f, -73.0f, 27.5f, 29.5f, zDeck - 46.5f, zDeck - 44.0f, kWhiteMark);

    // Port IFLOLS lens housing box on port sponson abeam Wire #3
    double lx = 0, ly = 0, lz = 0;
    geom.iflolsLensLocal(lx, ly, lz);
    emitBox(vertices, normals, colors,
            static_cast<float>(lx - 1.5), static_cast<float>(lx + 1.5),
            static_cast<float>(ly - 2.4), static_cast<float>(ly + 2.4),
            static_cast<float>(lz - 1.8), zDeck, kHullDark);

    stats.hullVertices = static_cast<std::uint32_t>(vertices.size());

    // 3. Flight Deck Markings (angled landing strip, dashed centerline, foul lines, catapult tracks & JBDs)
    const std::size_t markStart = vertices.size();
    const float kLift = 0.045f; // 4.5 cm proud of nonskid to avoid Z-fighting at 5 km altitude
    const double halfStripW = 0.5 * geom.angledDeckWidthM;

    // Angled landing strip border lines (solid white) + outer red/white foul lines
    emitDeckStrip(vertices, normals, colors, geom, 2.0, geom.angledDeckLengthM - 4.0, -halfStripW, 0.35, kLift, kWhiteMark);
    emitDeckStrip(vertices, normals, colors, geom, 2.0, geom.angledDeckLengthM - 4.0, +halfStripW, 0.35, kLift, kWhiteMark);
    emitDeckStrip(vertices, normals, colors, geom, 6.0, geom.angledDeckLengthM - 8.0, +halfStripW + 2.4, 0.25, kLift, kRedMark);
    emitDeckStrip(vertices, normals, colors, geom, 6.0, geom.angledDeckLengthM - 8.0, -halfStripW - 2.4, 0.25, kLift, kYellowMark);

    // Stern ramp threshold white bar & angled centerline dashes
    emitDeckStrip(vertices, normals, colors, geom, 1.5, 4.5, 0.0, halfStripW, kLift, kWhiteMark);
    for (double s = 12.0; s < geom.angledDeckLengthM - 12.0; s += 14.0) {
        emitDeckStrip(vertices, normals, colors, geom, s, std::min(s + 7.5, geom.angledDeckLengthM - 8.0),
                      0.0, 0.32, kLift, kWhiteMark);
    }

    // Wire station touchdown zone chevrons / target Wire #3 amber marker ticks
    for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
        const double ws = geom.wireStationAlongM(w);
        const vsg::vec4 wc = (w == 2u) ? kYellowMark : kWhiteMark;
        emitDeckStrip(vertices, normals, colors, geom, ws - 0.5, ws + 0.5, -halfStripW + 1.8, 1.4, kLift + 0.005f, wc);
        emitDeckStrip(vertices, normals, colors, geom, ws - 0.5, ws + 0.5, +halfStripW - 1.8, 1.4, kLift + 0.005f, wc);
    }

    // 4 Catapult slot tracks (94.5 m) + foul lines + Jet Blast Deflector (JBD) panels
    for (std::size_t c = 0; c < effects::CarrierGeometry::kCatapultCount; ++c) {
        const auto cat = geom.catapultTrack(c);
        const float ch = static_cast<float>(std::cos(cat.headingOffsetRad));
        const float sh = static_cast<float>(std::sin(cat.headingOffsetRad));
        const vsg::vec3 fwd(ch, sh, 0.0f);
        const vsg::vec3 rgt(-sh, ch, 0.0f);
        const vsg::vec3 p0(static_cast<float>(cat.startX), static_cast<float>(cat.startY), zDeck - kLift);
        const vsg::vec3 p1(static_cast<float>(cat.endX), static_cast<float>(cat.endY), zDeck - kLift);
        emitQuad(vertices, normals, colors, p0 - rgt * 0.45f, p0 + rgt * 0.45f, p1 + rgt * 0.45f, p1 - rgt * 0.45f, kCatRail);
        // Yellow centerline safety stripe beside catapult track
        emitQuad(vertices, normals, colors, p0 + rgt * 1.4f, p0 + rgt * 1.75f, p1 + rgt * 1.75f, p1 + rgt * 1.4f, kYellowMark);
        emitQuad(vertices, normals, colors, p0 - rgt * 1.75f, p0 - rgt * 1.4f, p1 - rgt * 1.4f, p1 - rgt * 1.75f, kYellowMark);
        // Jet Blast Deflector (JBD) plate aft of launch shuttle
        const vsg::vec3 j0 = p0 - fwd * 12.0f;
        const vsg::vec3 j1 = p0 - fwd * 5.0f;
        emitQuad(vertices, normals, colors, j0 - rgt * 3.8f, j0 + rgt * 3.8f, j1 + rgt * 3.8f, j1 - rgt * 3.8f, kHullDark);
    }

    stats.markingVertices = static_cast<std::uint32_t>(vertices.size() - markStart);
    stats.dynamicWireVertices = static_cast<std::uint32_t>(kWireVertexCount);
    stats.steamVertices = static_cast<std::uint32_t>(kSteamVertexCount);
    stats.iflolsVertices = static_cast<std::uint32_t>(kIflolsVertexCount);
    return stats;
}

void CarrierVisuals::fillDynamicWireVertices(const effects::CarrierGeometry& geom,
                                             const effects::CarrierVisualOverlayState& overlay,
                                             vsg::vec3* outVerts,
                                             vsg::vec4* outColors,
                                             std::size_t maxVerts) noexcept {
    std::size_t idx = 0;
    const vsg::vec4 kCableIdle(0.18f, 0.19f, 0.21f, 1.0f);
    const vsg::vec4 kCableTaut(0.85f, 0.65f, 0.20f, 1.0f); // Highlighted steel glint under peak hydraulic load

    for (std::size_t w = 0; w < effects::CarrierGeometry::kWireCount; ++w) {
        const auto ep = geom.wireEndpoints(w);
        const vsg::vec3 port(static_cast<float>(ep.portX), static_cast<float>(ep.portY), static_cast<float>(ep.portZ));
        const vsg::vec3 stbd(static_cast<float>(ep.stbdX), static_cast<float>(ep.stbdY), static_cast<float>(ep.stbdZ));
        vsg::vec3 mid = (port + stbd) * 0.5f;
        vsg::vec4 col = kCableIdle;

        if (overlay.wireEngaged[w]) {
            mid = vsg::vec3(static_cast<float>(overlay.wireHookShipLocal[w][0]),
                            static_cast<float>(overlay.wireHookShipLocal[w][1]),
                            static_cast<float>(std::min(overlay.wireHookShipLocal[w][2], ep.portZ)));
            const float load01 = static_cast<float>(std::clamp(overlay.wireTensionN[w] / 450000.0, 0.0, 1.0));
            col = kCableIdle * (1.0f - load01) + kCableTaut * load01;
        }
        // Two V-leg cable ribbons: port sheave -> mid/hook, and mid/hook -> starboard sheave
        writeRibbonSegment(outVerts, outColors, idx, maxVerts, port, mid, 0.14f, col);
        writeRibbonSegment(outVerts, outColors, idx, maxVerts, mid, stbd, 0.14f, col);
    }

    while (idx < maxVerts) {
        outVerts[idx] = vsg::vec3(0.0f, 0.0f, 0.0f);
        outColors[idx] = vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
        ++idx;
    }
}

void CarrierVisuals::fillCatapultSteamVertices(const effects::CarrierGeometry& geom,
                                               const effects::CarrierVisualOverlayState& overlay,
                                               double simTimeS,
                                               vsg::vec3* outVerts,
                                               vsg::vec4* outColors,
                                               std::size_t maxVerts) noexcept {
    std::size_t idx = 0;
    const float zDeck = static_cast<float>(-geom.deckHeightMslM);

    for (std::size_t c = 0; c < effects::CarrierGeometry::kCatapultCount; ++c) {
        const auto cat = geom.catapultTrack(c);
        const float prog = static_cast<float>(std::clamp(overlay.catapultShuttleProgress[c], 0.0, 1.0));
        const bool active = overlay.catapultFiring[c] && prog > 0.01f;
        const float ch = static_cast<float>(std::cos(cat.headingOffsetRad));
        const float sh = static_cast<float>(std::sin(cat.headingOffsetRad));
        const vsg::vec3 fwd(ch, sh, 0.0f);
        const vsg::vec3 start(static_cast<float>(cat.startX), static_cast<float>(cat.startY), zDeck - 0.35f);

        constexpr int kSegs = 6;
        for (int s = 0; s < kSegs; ++s) {
            if (!active) {
                writeQuadRaw(outVerts, outColors, idx, maxVerts,
                             vsg::vec3(0.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, 0.0f),
                             vsg::vec3(0.0f, 0.0f, 0.0f), vsg::vec3(0.0f, 0.0f, 0.0f),
                             vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
                continue;
            }
            const float f0 = (static_cast<float>(s) / static_cast<float>(kSegs)) * prog;
            const float f1 = (static_cast<float>(s + 1) / static_cast<float>(kSegs)) * prog;
            const float d0 = f0 * static_cast<float>(cat.strokeM);
            const float d1 = f1 * static_cast<float>(cat.strokeM);
            const float flutter = 0.25f * std::sin(static_cast<float>(simTimeS * 7.0) + static_cast<float>(s) * 1.3f);
            const float width = 1.2f + 1.8f * (1.0f - f0) + 0.2f * flutter;
            const float alpha = std::clamp(0.45f * (0.35f + 0.65f * f1), 0.0f, 0.55f);
            const vsg::vec3 p0 = start + fwd * d0 + vsg::vec3(0.0f, 0.0f, -0.35f - 0.8f * (1.0f - f0));
            const vsg::vec3 p1 = start + fwd * d1 + vsg::vec3(0.0f, 0.0f, -0.35f - 0.8f * (1.0f - f1));
            writeRibbonSegment(outVerts, outColors, idx, maxVerts, p0, p1, width,
                               vsg::vec4(0.92f, 0.95f, 0.98f, alpha));
        }
    }

    while (idx < maxVerts) {
        outVerts[idx] = vsg::vec3(0.0f, 0.0f, 0.0f);
        outColors[idx] = vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
        ++idx;
    }
}

void CarrierVisuals::fillIflolsVertices(const effects::CarrierGeometry& geom,
                                        const effects::CarrierVisualOverlayState& overlay,
                                        double simTimeS,
                                        float daylight,
                                        vsg::vec3* outVerts,
                                        vsg::vec4* outColors,
                                        std::size_t maxVerts) noexcept {
    std::size_t idx = 0;
    double lx = 0, ly = 0, lz = 0;
    geom.iflolsLensLocal(lx, ly, lz);

    // Face lights aft along the angled approach course so approaching pilots see the optical lens clearly!
    const float a = static_cast<float>(geom.angledDeckRad());
    const vsg::vec3 rightVec(-std::sin(a), std::cos(a), 0.0f); // +starboard across angled strip
    const vsg::vec3 upVec(0.0f, 0.0f, -1.0f);                  // ship -z = up
    const vsg::vec3 aftShift(-std::cos(a) * 1.6f, -std::sin(a) * 1.6f, 0.0f);
    const vsg::vec3 origin(static_cast<float>(lx) + aftShift.x,
                           static_cast<float>(ly) + aftShift.y,
                           static_cast<float>(lz) - 0.9f);

    const float boost = 0.85f + 0.35f * (1.0f - std::clamp(daylight, 0.0f, 1.0f));
    auto emitLamp = [&](float rOff, float uOff, float halfW, float halfH, const vsg::vec4& col) {
        const vsg::vec3 c = origin + rightVec * rOff + upVec * uOff;
        writeQuadRaw(outVerts, outColors, idx, maxVerts,
                     c - rightVec * halfW - upVec * halfH,
                     c + rightVec * halfW - upVec * halfH,
                     c + rightVec * halfW + upVec * halfH,
                     c - rightVec * halfW + upVec * halfH, col);
    };

    // Horizontal green datum bar (4 lamps left + 4 lamps right = 8 lamps)
    const vsg::vec4 kDatumGreen(0.10f * boost, 0.98f * boost, 0.32f * boost, 0.96f);
    for (int k = 1; k <= 4; ++k) {
        const float r = 0.55f + 0.42f * static_cast<float>(k);
        emitLamp(-r, 0.0f, 0.16f, 0.12f, kDatumGreen);
        emitLamp(+r, 0.0f, 0.16f, 0.12f, kDatumGreen);
    }

    // Center amber meatball (shifts vertically +/- 0.85 m according to meatballNorm in [-1, +1];
    // turns solid red at the very bottom cell when dangerously low!)
    const float ball = static_cast<float>(std::clamp(overlay.meatballNorm, -1.0, 1.0));
    const vsg::vec4 kBallCol = ball < -0.75f
                                   ? vsg::vec4(1.0f * boost, 0.15f, 0.08f, 1.0f)
                                   : vsg::vec4(1.0f * boost, 0.72f * boost, 0.10f, 1.0f);
    emitLamp(0.0f, ball * 0.85f, 0.24f, 0.24f, kBallCol);

    // Flashing red Wave-Off vertical light columns (2 left + 2 right)
    const bool flashOn = std::fmod(simTimeS, 0.4) < 0.22;
    const vsg::vec4 kWaveCol = (overlay.waveOffLights && flashOn)
                                   ? vsg::vec4(1.0f * boost, 0.08f, 0.05f, 1.0f)
                                   : vsg::vec4(0.15f, 0.02f, 0.02f, 0.0f);
    emitLamp(-0.55f, +0.45f, 0.16f, 0.32f, kWaveCol);
    emitLamp(-0.55f, -0.45f, 0.16f, 0.32f, kWaveCol);
    emitLamp(+0.55f, +0.45f, 0.16f, 0.32f, kWaveCol);
    emitLamp(+0.55f, -0.45f, 0.16f, 0.32f, kWaveCol);

    // Green Cut lights bar across top of IFLOLS
    const vsg::vec4 kCutCol = overlay.cutLights
                                  ? vsg::vec4(0.12f * boost, 1.0f * boost, 0.35f * boost, 1.0f)
                                  : vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
    emitLamp(0.0f, +1.05f, 0.65f, 0.14f, kCutCol);

    while (idx < maxVerts) {
        outVerts[idx] = vsg::vec3(0.0f, 0.0f, 0.0f);
        outColors[idx] = vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f);
        ++idx;
    }
}

CarrierVisuals::CarrierVisuals(vsg::ref_ptr<const vsg::Options> options)
    : root_(vsg::Group::create()) {

    const effects::CarrierGeometry defaultGeom{};

    // Build shared static carrier PBR hull + island + markings geometry once
    std::vector<vsg::vec3> hullV, hullN;
    std::vector<vsg::vec4> hullC;
    buildStaticCarrierMesh(defaultGeom, hullV, hullN, hullC);

    const auto hullVertCount = static_cast<std::uint32_t>(hullV.size());
    auto staticVerts = vsg::vec3Array::create(hullVertCount);
    auto staticNorms = vsg::vec3Array::create(hullVertCount);
    auto staticCols = vsg::vec4Array::create(hullVertCount);
    for (std::size_t i = 0; i < hullV.size(); ++i) {
        (*staticVerts)[i] = hullV[i];
        (*staticNorms)[i] = hullN[i];
        (*staticCols)[i] = hullC[i];
    }

    FlatGeometrySettings hullSettings{};
    hullSettings.lit = true;
    hullSettings.aerialPerspective = true;
    hullSettings.cullBackFaces = false;
    hullSettings.depthWrite = true;
    hullSettings.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
    hullSettings.ambient = vsg::vec4(0.45f, 0.45f, 0.45f, 1.0f);

    auto hullState = createFlatStateGroup(hullSettings, options);
    if (hullState) hullState->addChild(createFlatDraw(staticVerts, staticCols, false, staticNorms));

    FlatGeometrySettings wireSettings{};
    wireSettings.lit = true;
    wireSettings.aerialPerspective = true;
    wireSettings.cullBackFaces = false;
    wireSettings.depthWrite = true;
    wireSettings.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
    wireSettings.ambient = vsg::vec4(0.50f, 0.50f, 0.50f, 1.0f);

    FlatGeometrySettings fxSettings{};
    fxSettings.lit = false;
    fxSettings.blending = true;
    fxSettings.cullBackFaces = false;
    fxSettings.depthWrite = false;
    fxSettings.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;

    const effects::CarrierVisualOverlayState emptyOverlay{};
    constexpr auto kWireCountU32 = static_cast<std::uint32_t>(kWireVertexCount);
    constexpr auto kSteamCountU32 = static_cast<std::uint32_t>(kSteamVertexCount);
    constexpr auto kIflolsCountU32 = static_cast<std::uint32_t>(kIflolsVertexCount);

    for (std::size_t i = 0; i < kMaxCarriers; ++i) {
        CarrierSlot& slot = slots_[i];
        slot.toggle = vsg::Switch::create();
        slot.transform = vsg::MatrixTransform::create();

        // Static hull + deck + island + markings
        if (hullState) slot.transform->addChild(hullState);

        // Dynamic 4 arresting wires
        slot.wireVerts = vsg::vec3Array::create(kWireCountU32);
        slot.wireColors = vsg::vec4Array::create(kWireCountU32);
        fillDynamicWireVertices(defaultGeom, emptyOverlay, slot.wireVerts->data(), slot.wireColors->data(), kWireVertexCount);
        if (auto wireGroup = createFlatStateGroup(wireSettings, options)) {
            wireGroup->addChild(createFlatDraw(slot.wireVerts, slot.wireColors, true));
            slot.transform->addChild(wireGroup);
        }

        // Dynamic catapult steam trail ribbons
        slot.steamVerts = vsg::vec3Array::create(kSteamCountU32);
        slot.steamColors = vsg::vec4Array::create(kSteamCountU32);
        fillCatapultSteamVertices(defaultGeom, emptyOverlay, 0.0, slot.steamVerts->data(), slot.steamColors->data(), kSteamVertexCount);
        if (auto steamGroup = createFlatStateGroup(fxSettings, options)) {
            steamGroup->addChild(createFlatDraw(slot.steamVerts, slot.steamColors, true));
            slot.transform->addChild(steamGroup);
        }

        // Dynamic glowing IFLOLS meatball / datum / wave-off lights
        slot.iflolsVerts = vsg::vec3Array::create(kIflolsCountU32);
        slot.iflolsColors = vsg::vec4Array::create(kIflolsCountU32);
        fillIflolsVertices(defaultGeom, emptyOverlay, 0.0, 1.0f, slot.iflolsVerts->data(), slot.iflolsColors->data(), kIflolsVertexCount);
        if (auto iflolsGroup = createFlatStateGroup(fxSettings, options)) {
            iflolsGroup->addChild(createFlatDraw(slot.iflolsVerts, slot.iflolsColors, true));
            slot.transform->addChild(iflolsGroup);
        }

        slot.toggle->addChild(false, slot.transform);
        root_->addChild(slot.toggle);
    }
}

void CarrierVisuals::update(const std::vector<effects::CarrierState>& carriers,
                            const std::vector<effects::CarrierVisualOverlayState>& overlays,
                            double simTimeS,
                            float daylight) {
    activeCount_ = std::min(carriers.size(), kMaxCarriers);
    const effects::CarrierVisualOverlayState defaultOverlay{};

    for (std::size_t i = 0; i < kMaxCarriers; ++i) {
        CarrierSlot& slot = slots_[i];
        const bool active = i < activeCount_;
        slot.toggle->children[0].mask = active ? vsg::MASK_ALL : vsg::MASK_OFF;
        if (!active) {
            slot.lastId = effects::kNoCarrier;
            continue;
        }

        const effects::CarrierState& c = carriers[i];
        slot.lastId = c.id;
        slot.transform->matrix = shipToEcefMatrix(c);

        const effects::CarrierVisualOverlayState* ov = &defaultOverlay;
        for (const auto& candidate : overlays) {
            if (candidate.carrierId == c.id) {
                ov = &candidate;
                break;
            }
        }

        fillDynamicWireVertices(c.geometry, *ov, slot.wireVerts->data(), slot.wireColors->data(), kWireVertexCount);
        slot.wireVerts->dirty();
        slot.wireColors->dirty();

        fillCatapultSteamVertices(c.geometry, *ov, simTimeS, slot.steamVerts->data(), slot.steamColors->data(), kSteamVertexCount);
        slot.steamVerts->dirty();
        slot.steamColors->dirty();

        fillIflolsVertices(c.geometry, *ov, simTimeS, daylight, slot.iflolsVerts->data(), slot.iflolsColors->data(), kIflolsVertexCount);
        slot.iflolsVerts->dirty();
        slot.iflolsColors->dirty();
    }
}

} // namespace fsim::world
