#pragma once

#include <vsg/all.h>

namespace fsim::world {

/// Sun direction in ECEF for a UTC time of year/day (design 8.2 "Sky / lighting").
/// Approximate solar position (declination from day of year, hour angle from
/// UTC, no equation of time): good to ~2 degrees, which is all lighting needs.
vsg::dvec3 sunDirectionEcef(int dayOfYear, double utcHours);

/// The light a place gets from the sun and the sky, as one function of the sun's elevation there, so that what it
/// lights - the aircraft, the terrain - and the haze (which scatters the same sun: world/Scattering) agree at every
/// hour. The sun fades through its rising and setting and is gone below the horizon (it used to shine up through the
/// Earth at night, lighting bellies from beneath); low, it is warm. The sky lights from above - a fill from the zenith
/// over a little ambient - and the ground bounces a little back from below, so in daylight upper surfaces are lit
/// more than the belly. Scaled so level ground under a high sun sees about 1: the imagery, sunlit already, keeps its
/// own brightness instead of being washed out.
struct Daylight {
    double sinElevation = 1.0;         ///< the sun's elevation there (sine)
    float sun = 0.0f;                  ///< the sun's intensity
    vsg::vec3 sunColour{1.0f, 1.0f, 1.0f};
    float sky = 0.0f;                  ///< the sky's light from the zenith
    vsg::vec3 skyColour{1.0f, 1.0f, 1.0f};
    float ground = 0.0f;               ///< the light the ground bounces up
    float ambient = 0.0f;              ///< from everywhere
    vsg::vec3 ambientColour{1.0f, 1.0f, 1.0f};
};
/// Physically-based solar/sky irradiance at a location on or above the WGS-84 globe:
/// Kasten & Young (1989) optical airmass scaled by barometric pressure exp(-h/H_R),
/// geometric horizon dip acos(R_E / (R_E + h)) + atmospheric refraction, Beer-Lambert
/// spectral transmittance across Rayleigh (beta_R), Ozone Chappuis band (beta_O3,
/// Bruneton 2017) and Koschmieder Mie aerosol (beta_M = 3.912 / V_vis - beta_R),
/// and stratospheric diffuse sky decay with altitude.
///
/// `upEcef` may be either a unit zenith vector (treated as sea level unless `altitudeM >= 0`)
/// or a full ECEF position (|upEcef| > 1e6 m, from which altitude MSL is inferred automatically).
/// `overcast` (0..1, world::Clouds::overcast) attenuates direct sunlight and diffuses sky fill.
Daylight daylightAt(const vsg::dvec3& toSunEcef, const vsg::dvec3& upEcef, double overcast = 0.0,
                    double altitudeM = -1.0, double visibilityM = 50000.0);

/// Koschmieder Mie aerosol extinction coefficient (m^-1) at sea level from meteorological visibility (m),
/// subtracting clean-air molecular Rayleigh extinction (550 nm, ~1.3558e-5 m^-1).
double koschmiederBetaM(double visibilityM) noexcept;

/// Exact analytical integral of exponential atmospheric density along a slant segment of length `distM`
/// between altitudes `h0M` and `h1M` (m MSL) for scale height `scaleHeightM` (m):
///   integral_0^d exp(-h(s) / H) ds
double exponentialOpticalPathM(double distM, double h0M, double h1M, double scaleHeightM) noexcept;

/// The sun (the first directional light: the haze takes its light from it), the sky's light from above, the ground's
/// from below and the ambient, positioned by sunDirectionEcef() and lit for the subsolar point until setDaylight()
/// says where the eye is. Replaces the headlight for scenes with terrain relief.
vsg::ref_ptr<vsg::Node> createSunLight(int dayOfYear, double utcHours);

/// Day of year (1-366) and UTC hour (0-24) of "now".
void currentUtc(int& dayOfYear, double& utcHours);

/// Day of year and UTC hour of a Unix time (seconds).
void utcOf(double unixSeconds, int& dayOfYear, double& utcHours);

/// Re-aim and re-light a group made by createSunLight() for a place (its up or ECEF position): every frame is cheap enough.
/// `eyeAltM` (< 0 infers from `upEcef` when |upEcef| > 1e6 m) and `visibilityM` / `overcast` are also published
/// into the zero-intensity `"atmo"` carrier ambient slot so terrain (`Scattering`) and aircraft (`AviationPbr`)
/// share one unified live Koschmieder/Rayleigh atmosphere. `groundColour` sets maritime ocean vs. land bounce tint.
/// `groundColour` sets maritime ocean vs. land bounce tint. `brightnessScale` scales the linear light
/// intensities uniformly (1.0 in Realistic mode; dimmed in Tacview mode so full-bright entities pop).
void setDaylight(vsg::Node* sunLight, const vsg::dvec3& toSunEcef, const vsg::dvec3& upEcef, double overcast = 0.0,
                 double visibilityM = 50000.0, double eyeAltM = -1.0,
                 const vsg::vec3& groundColour = vsg::vec3(0.70f, 0.66f, 0.58f),
                 float brightnessScale = 1.0f);

} // namespace fsim::world
