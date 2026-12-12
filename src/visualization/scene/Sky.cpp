#include "visualization/scene/Sky.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>

namespace fsim::world {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kEarthRadiusM = 6371008.8;
constexpr double kRayleighScaleHeightM = 8000.0;
constexpr double kMieScaleHeightM = 1200.0;
// Bruneton (2017) AtmosphereParameters.DEFAULT sea-level scattering & Ozone Chappuis absorption (m^-1).
constexpr double kBetaR[3] = {5.802e-6, 13.558e-6, 33.100e-6};
constexpr double kBetaO3[3] = {0.650e-6, 1.881e-6, 0.085e-6};
constexpr double kOzoneLayerThicknessM = 15000.0; // integral of Bruneton's triangular [10..40 km, peak 25 km] ozone profile

float smooth(double a, double b, double x) {
    const double t = std::clamp((x - a) / (b - a), 0.0, 1.0);
    return static_cast<float>(t * t * (3.0 - 2.0 * t));
}
vsg::vec3 mix(const vsg::vec3& a, const vsg::vec3& b, float t) { return a * (1.0f - t) + b * t; }

/// Kasten & Young (1989) relative optical air mass for apparent zenith angle zDeg in [0, 93].
double kastenYoungAirMass(double zenithDeg) noexcept {
    const double z = std::clamp(zenithDeg, 0.0, 92.5);
    const double cosZ = std::cos(z * kDeg);
    const double term = 96.07995 - z;
    const double denom = cosZ + 0.50572 * std::pow(std::max(term, 0.25), -1.6364);
    return std::clamp(1.0 / std::max(denom, 1e-4), 1.0, 42.0);
}

/// Fraction of Bruneton's stratospheric ozone column (10..40 km triangular layer, peak 25 km) remaining above altitude h.
double ozoneColumnFractionAbove(double hM) noexcept {
    if (hM <= 10000.0) return 1.0;
    if (hM >= 40000.0) return 0.0;
    if (hM <= 25000.0) {
        const double u = (hM - 10000.0) / 15000.0;
        return 1.0 - 0.5 * u * u;
    }
    const double v = (40000.0 - hM) / 15000.0;
    return 0.5 * v * v;
}
} // namespace

double koschmiederBetaM(double visibilityM) noexcept {
    // Koschmieder law (2% contrast threshold): beta_ext = -ln(0.02) / V = 3.912023 / V.
    // Subtract clean-air molecular Rayleigh extinction at 550 nm (~1.3558e-5 m^-1) to isolate Mie aerosol extinction.
    const double v = (std::isfinite(visibilityM) && visibilityM > 50.0) ? std::clamp(visibilityM, 150.0, 200000.0) : 50000.0;
    const double totalExt = 3.912023005428146 / v;
    return std::clamp(totalExt - kBetaR[1], 1.5e-6, 0.025);
}

double exponentialOpticalPathM(double distM, double h0M, double h1M, double scaleHeightM) noexcept {
    if (!(distM > 0.0) || !(scaleHeightM > 1.0)) return 0.0;
    const double h0 = std::max(h0M, 0.0);
    const double h1 = std::max(h1M, 0.0);
    const double e0 = std::exp(-h0 / scaleHeightM);
    const double delta = (h1 - h0) / scaleHeightM;
    if (std::abs(delta) < 1e-4) {
        // Exact Taylor expansion of (1 - exp(-delta)) / delta avoids catastrophic cancellation on near-level rays.
        return distM * e0 * (1.0 - 0.5 * delta + (delta * delta) / 6.0);
    }
    const double e1 = std::exp(-h1 / scaleHeightM);
    return distM * (e0 - e1) / delta;
}

vsg::dvec3 sunDirectionEcef(int dayOfYear, double utcHours) {
    // Spencer (1971) / NOAA solar declination & Equation of Time (matches OpticalSensor::sunDirectionEcef exactly).
    const double gamma = (2.0 * kPi / 365.0) * (static_cast<double>(dayOfYear - 1) + (utcHours - 12.0) / 24.0);
    const double declination = 0.006918 - 0.399912 * std::cos(gamma) + 0.070257 * std::sin(gamma)
                               - 0.006758 * std::cos(2.0 * gamma) + 0.000907 * std::sin(2.0 * gamma)
                               - 0.002697 * std::cos(3.0 * gamma) + 0.001480 * std::sin(3.0 * gamma);
    const double eqTimeMin = 229.18 * (0.000075 + 0.001868 * std::cos(gamma) - 0.032077 * std::sin(gamma)
                                       - 0.014615 * std::cos(2.0 * gamma) - 0.040849 * std::sin(2.0 * gamma));
    const double subsolarLon = (180.0 - 15.0 * utcHours - 0.25 * eqTimeMin) * kDeg;
    return vsg::dvec3(std::cos(declination) * std::cos(subsolarLon), std::cos(declination) * std::sin(subsolarLon),
                      std::sin(declination));
}

Daylight daylightAt(const vsg::dvec3& toSunEcef, const vsg::dvec3& upEcef, double overcast,
                    double altitudeM, double visibilityM) {
    Daylight d;
    const double upLen = vsg::length(upEcef);
    const vsg::dvec3 upN = upLen > 1e-9 ? (upEcef / upLen) : vsg::dvec3(0.0, 0.0, 1.0);
    const double sunLen = vsg::length(toSunEcef);
    const vsg::dvec3 sunN = sunLen > 1e-9 ? (toSunEcef / sunLen) : vsg::dvec3(0.0, 0.0, 1.0);
    const double s = std::clamp(vsg::dot(sunN, upN), -1.0, 1.0);
    d.sinElevation = s;

    // Infer altitude MSL automatically when a full ECEF position is passed (|upEcef| > 1e6 m).
    double altM = altitudeM;
    if (!(altM >= 0.0)) {
        altM = (upLen > 1.0e6) ? std::max(0.0, upLen - kEarthRadiusM) : 0.0;
    }
    const double elevDeg = std::asin(s) * kRadToDeg;
    const double rhoR = std::exp(-altM / kRayleighScaleHeightM);
    const double rhoM = std::exp(-altM / kMieScaleHeightM);
    const double ozoneFrac = ozoneColumnFractionAbove(altM);

    // Geometric horizon dip at altitude h: acos(R_E / (R_E + h)), plus standard refraction (0.567 deg * rhoR)
    // and solar angular semi-diameter (0.266 deg). Aircraft at 18 km remain sunlit down to -4.3 deg depression!
    const double dipDeg = std::acos(kEarthRadiusM / (kEarthRadiusM + altM)) * kRadToDeg;
    const double horizonRefractDeg = 0.567 * rhoR + 0.266;
    const double apparentElevDeg = elevDeg + dipDeg + horizonRefractDeg;
    const double sunVis = static_cast<double>(smooth(-0.35, 1.80, apparentElevDeg));

    // Optical air mass via Kasten & Young (1989) with limb-tangent floor when viewing below local horizontal from altitude.
    const double effElevDeg = std::max(elevDeg + 0.5 * dipDeg, -1.5);
    const double airMass = kastenYoungAirMass(90.0 - effElevDeg);
    const double betaM = koschmiederBetaM(visibilityM);

    // Beer-Lambert spectral direct solar transmittance through Rayleigh + Ozone Chappuis + Mie aerosol.
    vsg::vec3 trans(1.0f, 1.0f, 1.0f);
    for (std::size_t ch = 0; ch < 3; ++ch) {
        const double tauR = kBetaR[ch] * kRayleighScaleHeightM * rhoR * airMass;
        const double tauO3 = kBetaO3[ch] * kOzoneLayerThicknessM * ozoneFrac * std::min(airMass, 22.0);
        // Mie extinction carries subtle Angstrom wavelength slope (alpha ~ 0.65)
        const double mieWave = (ch == 0) ? 0.90 : (ch == 1 ? 1.00 : 1.14);
        const double tauM = betaM * kMieScaleHeightM * rhoM * mieWave * airMass;
        trans[ch] = static_cast<float>(std::exp(-(tauR + tauO3 + tauM)));
    }
    // Reference clear sea-level zenith transmittance so exposed daylight imagery preserves calibrated brightness (~0.80 sun).
    const vsg::vec3 zenithRef(
        static_cast<float>(std::exp(-(kBetaR[0] * kRayleighScaleHeightM + kBetaO3[0] * kOzoneLayerThicknessM + 4.0e-6 * kMieScaleHeightM * 0.90))),
        static_cast<float>(std::exp(-(kBetaR[1] * kRayleighScaleHeightM + kBetaO3[1] * kOzoneLayerThicknessM + 4.0e-6 * kMieScaleHeightM * 1.00))),
        static_cast<float>(std::exp(-(kBetaR[2] * kRayleighScaleHeightM + kBetaO3[2] * kOzoneLayerThicknessM + 4.0e-6 * kMieScaleHeightM * 1.14))));
    const float refLum = 0.2126f * zenithRef.x + 0.7152f * zenithRef.y + 0.0722f * zenithRef.z;
    const float transLum = 0.2126f * trans.x + 0.7152f * trans.y + 0.0722f * trans.z;
    const float maxC = std::max({trans.x, trans.y, trans.z, 1e-4f});

    // Normalized solar chromaticity (warm crimson/amber at sunset -> crisp neutral-white in stratosphere).
    const vsg::vec3 sunChroma(trans.x / maxC, trans.y / maxC, trans.z / maxC);
    // Relative direct solar irradiance vs sea-level zenith (rises modestly to ~1.12 in the unattenuated stratosphere;
    // gentle visual adaptation exponent keeps low-angle golden-hour sunlight warm and crisp rather than muddy).
    const float relIrrad = std::clamp(transLum / std::max(refLum, 1e-4f), 0.0f, 1.20f);
    d.sun = static_cast<float>(0.84 * sunVis * std::pow(static_cast<double>(relIrrad), 0.52));
    d.sunColour = sunChroma;

    // Civil (-6 deg) -> Nautical (-12 deg) -> Astronomical (-18 deg) twilight transition for diffuse sky hemisphere.
    const float civilTwilight = smooth(-12.0, 6.0, elevDeg + dipDeg);
    const float deepTwilight = smooth(-18.0, -3.0, elevDeg + dipDeg);
    const float highSun = smooth(0.0, 22.0, elevDeg + dipDeg);

    // Stratospheric sky darkening: diffuse sky fill falls with atmospheric column density exp(-h/H_R),
    // shifting sky tint toward deeper cobalt-indigo aloft while preserving legibility of shaded undersides.
    const float stratSkyScale = static_cast<float>(std::clamp(0.18 + 0.82 * rhoR, 0.14, 1.0));
    const float clearSkyDay = (0.032f + 0.168f * civilTwilight) * stratSkyScale;
    d.sky = clearSkyDay;

    // Sky colour: deep ozone-Chappuis twilight blue -> crisp daytime Rayleigh sky -> deep cobalt in stratosphere.
    const vsg::vec3 nightSkyCol(0.32f, 0.42f, 0.72f);
    const vsg::vec3 twilightSkyCol(0.44f, 0.56f, 0.90f);
    const vsg::vec3 daySkySeaCol(0.72f, 0.84f, 1.00f);
    const vsg::vec3 daySkyStratCol(0.36f, 0.54f, 0.96f);
    const vsg::vec3 daySkyCol = mix(daySkyStratCol, daySkySeaCol, static_cast<float>(rhoR));
    d.skyColour = mix(mix(nightSkyCol, twilightSkyCol, deepTwilight), daySkyCol, highSun);

    // Ground bounce tracks downward solar+sky irradiance on the terrain below.
    const float groundSun = static_cast<float>(smooth(-2.0, 12.0, elevDeg) * std::max(0.25, std::sin(std::max(elevDeg, 0.0) * kDeg)));
    d.ground = (0.015f * civilTwilight + 0.045f * groundSun) * static_cast<float>(0.35 + 0.65 * rhoR);

    // Ambient night starlight/airglow floor (~0.048) rising to daytime multi-scatter fill (~0.120).
    d.ambient = (0.048f + 0.072f * civilTwilight) * static_cast<float>(0.45 + 0.55 * rhoR);
    d.ambientColour = mix(vsg::vec3(0.48f, 0.58f, 0.86f), mix(vsg::vec3(0.96f, 0.88f, 0.80f), vsg::vec3(1.0f, 1.0f, 1.0f), highSun),
                          civilTwilight);

    // Under a cloud deck: Beer-Lambert direct solar attenuation + CIE Standard Overcast diffuse sky transfer.
    const float o = static_cast<float>(std::clamp(overcast, 0.0, 1.0));
    if (o > 0.0f) {
        const float sunTrans = std::max(0.0f, 1.0f - o);
        d.sun *= sunTrans;
        d.sky *= 1.0f + 0.85f * o;
        d.ambient *= 1.0f + 0.55f * o;
        const vsg::vec3 overcastGrey = vsg::vec3(0.84f, 0.87f, 0.92f) * (0.88f + 0.12f * civilTwilight);
        d.skyColour = mix(d.skyColour, overcastGrey, o);
        d.ambientColour = mix(d.ambientColour, overcastGrey, o * 0.65f);
        d.ground *= 1.0f - 0.52f * o;
    }
    return d;
}

vsg::ref_ptr<vsg::Node> createSunLight(int dayOfYear, double utcHours) {
    auto group = vsg::Group::create();
    auto ambientLight = vsg::AmbientLight::create();
    ambientLight->name = "ambient";
    group->addChild(ambientLight);
    // Zero-luminance atmospheric telemetry carrier (`intensity = 1e-6f`, skipped by standard PBR/Phong
    // energy terms) packing live (betaM m^-1, overcast 0..1, eyeAltKm) into lightData.values[2] so
    // Earth terrain (`Scattering.cpp`) and aircraft (`AviationPbr.cpp`) share live weather & altitude.
    auto atmoCarrier = vsg::AmbientLight::create();
    atmoCarrier->name = "atmo";
    atmoCarrier->color.set(4.0e-6f, 0.0f, 0.0f);
    atmoCarrier->intensity = 1.0e-6f;
    group->addChild(atmoCarrier);
    // the sun first: the haze (world/Scattering) takes its light from the first directional light
    auto sun = vsg::DirectionalLight::create();
    sun->name = "sun";
    // 4-cascade soft PCF shadows (4 cm world penumbra) deliver razor-sharp yet alias-free
    // wing, tail, boom, and underwing-store self-shadows across full-size airframes & runways.
    sun->shadowSettings = vsg::SoftShadows::create(4, 0.04f);
    group->addChild(sun);
    auto sky = vsg::DirectionalLight::create();
    sky->name = "sky";
    group->addChild(sky);
    auto ground = vsg::DirectionalLight::create();
    ground->name = "ground";
    ground->color.set(0.70f, 0.66f, 0.58f);
    group->addChild(ground);
    const vsg::dvec3 toSun = sunDirectionEcef(dayOfYear, utcHours);
    setDaylight(group, toSun, toSun); // (lit as under the sun until a place is given)
    return group;
}

void utcOf(double unixSeconds, int& dayOfYear, double& utcHours) {
    const std::time_t t = static_cast<std::time_t>(unixSeconds);
    std::tm utc{};
#ifdef _WIN32
    gmtime_s(&utc, &t);
#else
    gmtime_r(&t, &utc);
#endif
    dayOfYear = utc.tm_yday + 1;
    utcHours = utc.tm_hour + utc.tm_min / 60.0 + utc.tm_sec / 3600.0;
}

void setDaylight(vsg::Node* sunLight, const vsg::dvec3& toSunEcef, const vsg::dvec3& upEcef, double overcast,
                 double visibilityM, double eyeAltM, const vsg::vec3& groundColour, float brightnessScale) {
    auto* group = dynamic_cast<vsg::Group*>(sunLight);
    if (!group) return;
    const Daylight d = daylightAt(toSunEcef, upEcef, overcast, -1.0, visibilityM);
    const vsg::dvec3 up = vsg::normalize(upEcef);
    double resolvedEyeAltM = eyeAltM;
    if (!std::isfinite(resolvedEyeAltM) || resolvedEyeAltM < 0.0) {
        const double upLen = vsg::length(upEcef);
        resolvedEyeAltM = (upLen > 1.0e6) ? std::max(0.0, upLen - 6371008.8) : 0.0;
    }
    const float betaM = static_cast<float>(koschmiederBetaM(visibilityM));
    const float ov = static_cast<float>(std::clamp(overcast, 0.0, 1.0));
    const float eyeAltKm = static_cast<float>(std::clamp(resolvedEyeAltM * 1.0e-3, 0.0, 500.0));
    const float dim = std::isfinite(brightnessScale) ? std::clamp(brightnessScale, 0.05f, 2.0f) : 1.0f;
    for (auto& child : group->children) {
        if (auto* light = dynamic_cast<vsg::DirectionalLight*>(child.get())) { // direction: the way the light travels
            if (light->name == "sun") {
                light->direction = -vsg::normalize(toSunEcef);
                light->color = d.sunColour;
                light->intensity = d.sun * dim;
            } else if (light->name == "sky") {
                light->direction = -up;
                light->color = d.skyColour;
                light->intensity = d.sky * dim;
            } else if (light->name == "ground") {
                light->direction = up;
                light->color = groundColour;
                light->intensity = d.ground * dim;
            }
        } else if (auto* ambient = dynamic_cast<vsg::AmbientLight*>(child.get())) {
            if (ambient->name == "atmo") {
                ambient->color.set(betaM, ov, eyeAltKm);
                ambient->intensity = 1.0e-6f;
            } else {
                ambient->color = d.ambientColour;
                ambient->intensity = d.ambient * dim;
            }
        }
    }
}

void currentUtc(int& dayOfYear, double& utcHours) {
    const std::time_t now = std::time(nullptr);
    std::tm utc{};
#ifdef _WIN32
    gmtime_s(&utc, &now);
#else
    gmtime_r(&now, &utc);
#endif
    dayOfYear = utc.tm_yday + 1;
    utcHours = utc.tm_hour + utc.tm_min / 60.0 + utc.tm_sec / 3600.0;
}

} // namespace fsim::world
