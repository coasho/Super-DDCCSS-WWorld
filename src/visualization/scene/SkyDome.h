#pragma once

#include "visualization/scene/ShadingRate.h"

#include <vsg/all.h>

#include <cstdint>

namespace fsim::world {

/// Physically-based eye-centred spherical-atmosphere sky dome:
/// Evaluates Rayleigh molecular scattering, Koschmieder Mie aerosol scattering
/// (driven by live EnvironmentState::visibilityM), stratospheric Ozone Chappuis-band
/// absorption (Bruneton 2017 density profiles), spherical Earth shadow / Belt of Venus
/// twilight arch, stratospheric zenith darkening with altitude (0..100+ km), physical
/// solar disc with limb darkening, and high-altitude/night starfield in a per-pixel
/// Vulkan GLSL shader (with matching pure-CPU radiance fallback & test API).
class SkyDome {
public:
    SkyDome(vsg::ref_ptr<const vsg::Options> options, const vsg::dvec3& sunDirectionEcef,
            double radiusM = 60000.0, bool coarseShading = false);

    /// Update screen dimensions for coarse 2x2 VRS shading on high-DPI / 4K displays.
    void setScreen(std::uint32_t width, std::uint32_t height) noexcept;

    vsg::ref_ptr<vsg::Node> node() const { return transform_; }

    /// Move the dome to the eye, align to local ENU vertical, and update atmospheric uniforms.
    void update(const vsg::dvec3& eyeEcef);

    /// Change the sun direction in ECEF.
    void setSun(const vsg::dvec3& sunDirectionEcef) {
        sun_ = vsg::normalize(sunDirectionEcef);
        coloured_ = false;
    }

    /// Synchronize live weather visibility (m, Koschmieder Mie turbidity) and cloud overcast fraction (0..1).
    void setWeather(double visibilityM, double overcast) noexcept;

    /// Linear radiance multiplier (1.0 in Realistic mode; dimmed in Tacview to separate Earth from entities).
    void setBrightnessScale(float scale) noexcept;
    float brightnessScale() const noexcept { return brightnessScale_; }

    /// Pure-CPU evaluation of the physical sky radiance (linear sRGB, tone-mapped for display)
    /// for a unit view ray `viewDirLocal` and unit sun vector `sunDirLocal` in local ENU (+z up).
    static vsg::vec3 radianceAt(const vsg::vec3& viewDirLocal, const vsg::vec3& sunDirLocal,
                                double altitudeM, double visibilityM = 50000.0, double overcast = 0.0) noexcept;

private:
    void colourFallback(const vsg::dvec3& upEcef, double altitudeM);

    vsg::ref_ptr<vsg::MatrixTransform> transform_;
    vsg::ref_ptr<vsg::vec3Array> vertices_; ///< unit sphere, local frame (z up)
    vsg::ref_ptr<vsg::vec4Array> colors_;   ///< fallback CPU vertex colors when GPU shader unavailable
    vsg::ref_ptr<vsg::vec4Array> frameUbo_; ///< GPU uniform buffer (sunLocal, alt/betaM/overcast/sunRadius)
    vsg::ref_ptr<ShadingRate> shadingRate_; ///< optional 2x2 VRS on >= 1440p/4K displays
    bool useGpuShader_ = false;
    vsg::dvec3 sun_;
    double radius_;
    double visibilityM_ = 50000.0;
    double overcast_ = 0.0;
    float brightnessScale_ = 1.0f;
    vsg::dvec3 lastUp_{0.0, 0.0, 0.0};
    double lastAltitudeM_ = -1e9;
    double lastVisM_ = -1.0;
    double lastOvercast_ = -1.0;
    float lastBrightnessScale_ = -1.0f;
    bool coloured_ = false;
};

} // namespace fsim::world
