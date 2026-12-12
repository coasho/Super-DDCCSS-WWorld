#include "visualization/scene/Atmosphere.h"

#include "visualization/scene/FlatGeometry.h"

#include <algorithm>
#include <cmath>

namespace fsim::world {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kRings = 32;    // latitude bands: the limb is a silhouette, so it wants a round edge
constexpr int kSegments = 64; // longitude segments
constexpr double kEarthRadiusM = 6371008.8;
constexpr double kShellM = 80000.0;       ///< top of visible Rayleigh shell
constexpr double kFadeInStartM = 90000.0; ///< eye altitude: above the shell, so the eye is never inside it
constexpr double kFadeInEndM = 260000.0;
constexpr double kHR = 8000.0;
constexpr double kBetaR[3] = {5.802e-6, 13.558e-6, 33.100e-6};
constexpr double kBetaO3[3] = {0.650e-6, 1.881e-6, 0.085e-6};
} // namespace

Atmosphere::Atmosphere(vsg::ref_ptr<const vsg::Options> options, vsg::ref_ptr<vsg::EllipsoidModel> ellipsoid,
                       const vsg::dvec3& sunDirectionEcef)
    : sun_(vsg::normalize(sunDirectionEcef)) {
    root_ = vsg::Group::create();

    // A sphere in ECEF at the top of the air. The ellipsoid is flattened, so
    // the shell follows it rather than being a plain sphere, or the rim would
    // sit low over the poles.
    const int quads = kRings * kSegments;
    vertices_ = vsg::vec3Array::create(static_cast<std::uint32_t>(quads * 6));
    normals_ = vsg::vec3Array::create(static_cast<std::uint32_t>(quads * 6));
    colors_ = vsg::vec4Array::create(static_cast<std::uint32_t>(quads * 6), vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));

    const auto point = [&](int ring, int seg) {
        const double lat = -90.0 + 180.0 * ring / kRings;
        const double lon = -180.0 + 360.0 * seg / kSegments;
        const vsg::dvec3 p = ellipsoid->convertLatLongAltitudeToECEF(vsg::dvec3(lat, lon, kShellM));
        return vsg::vec3(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
    };
    std::uint32_t i = 0;
    for (int r = 0; r < kRings; ++r)
        for (int s = 0; s < kSegments; ++s) {
            const vsg::vec3 a = point(r, s), b = point(r, s + 1), c = point(r + 1, s + 1), d = point(r + 1, s);
            for (const vsg::vec3& v : {a, c, b, a, d, c}) {
                vertices_->set(i, v);
                normals_->set(i, vsg::normalize(v));
                ++i;
            }
        }

    FlatGeometrySettings settings;
    settings.blending = true;      // the whole point: it is a veil, not a surface
    settings.depthWrite = false;   // never hide what is behind it
    settings.cullBackFaces = false; // at the limb the ray crosses the shell twice, and both sides count
    if (auto state = createFlatStateGroup(settings, options)) {
        state->addChild(createFlatDraw(vertices_, colors_, /*dynamic=*/true, normals_));
        switch_ = vsg::Switch::create();
        // Kept active for initial pipeline compilation; update() disables it below 90 km so zero alpha=0
        // full-screen 4K 4x MSAA fragments are rasterized inside the lower atmosphere.
        switch_->addChild(true, state);
        root_->addChild(switch_);
    }
}

void Atmosphere::colour(const vsg::dvec3& eyeEcef, float strength) {
    // Physical tangential-limb Rayleigh + Ozone Chappuis scattering integral for orbital views:
    // Chapman grazing-ray optical thickness through the spherical shell along the line of sight
    // multiplied by Beer-Lambert solar terminator transmittance.
    const double rEye = vsg::length(eyeEcef);
    for (std::uint32_t i = 0; i < vertices_->size(); ++i) {
        const vsg::vec3& v = vertices_->at(i);
        const vsg::dvec3 p(v.x, v.y, v.z);
        const vsg::dvec3 n = vsg::normalize(p);

        vsg::dvec3 toVertex = p - eyeEcef;
        const double range = vsg::length(toVertex);
        if (range < 1.0) continue;
        toVertex /= range;

        // Tangent height h_tan of the sightline closest to Earth's centre:
        // rays skimming the limb have h_tan in [0..80 km], nadir rays have h_tan <= 0 (intersect Earth).
        const double bProj = vsg::dot(eyeEcef, toVertex);
        const double rMin = std::sqrt(std::max(0.0, rEye * rEye - bProj * bProj));
        const double hTan = std::max(0.0, rMin - kEarthRadiusM);
        const double cosGraz = std::abs(vsg::dot(toVertex, n));

        // Chapman optical path length L_view through the exponential Rayleigh shell (scale height 8 km).
        const double chapmanLimb = std::sqrt(2.0 * kPi * kEarthRadiusM * kHR);
        const double viewPathM = (cosGraz > 0.15)
                                     ? (kHR / cosGraz)
                                     : std::min(chapmanLimb * std::exp(-hTan / kHR), kHR / std::max(cosGraz, 0.015));

        // Solar optical airmass along the spherical shell normal at the limb point.
        const double sunDot = vsg::dot(n, sun_);
        const double sunVis = std::clamp((sunDot + 0.16) / 0.24, 0.0, 1.0);
        if (sunVis <= 1e-4) {
            colors_->set(i, vsg::vec4(0.0f, 0.0f, 0.0f, 0.0f));
            continue;
        }
        const double sunAirMass = (sunDot > 0.02)
                                      ? std::min(1.0 / (sunDot + 0.15 * std::pow(std::max(sunDot * 57.2958 + 3.885, 0.5), -1.253)), 38.0)
                                      : 38.0;

        vsg::vec3 scatter(0.0f, 0.0f, 0.0f);
        double maxExt = 0.0;
        const double cosTheta = vsg::dot(toVertex, sun_);
        const double phaseR = 0.75 * (1.0 + cosTheta * cosTheta);
        for (std::size_t ch = 0; ch < 3; ++ch) {
            const double tauView = kBetaR[ch] * viewPathM;
            const double tauSun = (kBetaR[ch] * kHR + kBetaO3[ch] * 15000.0) * sunAirMass;
            const double ex = 1.0 - std::exp(-tauView);
            maxExt = std::max(maxExt, ex);
            const double sunT = std::exp(-std::min(tauSun, 30.0));
            const double rad = ex * sunT * phaseR * 1.45 * sunVis;
            scatter[ch] = static_cast<float>(rad / (1.0 + rad));
        }

        // Limb emphasis matches the physical single-scattered opacity (transparent at nadir, crisp glowing arc on the limb)
        const double limbMask = std::pow(std::clamp(1.0 - cosGraz, 0.0, 1.0), 1.6);
        const float alpha = static_cast<float>(std::clamp(maxExt * limbMask * sunVis * static_cast<double>(strength) * 0.92, 0.0, 1.0));
        const vsg::vec3 outRgb = scatter * brightnessScale_;
        colors_->set(i, vsg::vec4(std::clamp(outRgb.x, 0.0f, 1.0f),
                                  std::clamp(outRgb.y, 0.0f, 1.0f),
                                  std::clamp(outRgb.z, 0.0f, 1.0f), alpha));
    }
    colors_->dirty();
}

void Atmosphere::update(const vsg::dvec3& eyeEcef) {
    // Out of sight until the eye is clear of the shell; below that the sky
    // dome is painting the same air from the inside.
    const double altitude = vsg::length(eyeEcef) - kEarthRadiusM;
    const float strength =
        static_cast<float>(std::clamp((altitude - kFadeInStartM) / (kFadeInEndM - kFadeInStartM), 0.0, 1.0));
    if (switch_) switch_->setAllChildren(strength > 1e-4f);
    if (strength <= 1e-4f && lastStrength_ <= 1e-4f) return; // nothing drawn, nothing to recompute

    // Recolour when the view has moved enough to show: a degree or so around
    // the globe, or a visible step in the fade.
    const double moved = vsg::length(eyeEcef - lastEye_);
    if (coloured_ && moved < 0.01 * vsg::length(eyeEcef) && std::abs(strength - lastStrength_) < 0.02) return;
    colour(eyeEcef, strength);
    lastEye_ = eyeEcef;
    lastStrength_ = strength;
    coloured_ = true;
}

} // namespace fsim::world
