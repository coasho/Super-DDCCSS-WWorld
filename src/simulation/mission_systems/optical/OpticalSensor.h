#pragma once

// SIM-M06 (MS-10): Passive Optical (IRST / EOTS / FLIR / DAS / MAWS / ISR EO-IR)
// and Active Optical Laser Rangefinder / Designator payload models.
// Aligned with Hudson (Infrared System Engineering), Mahulikar et al. (2007),
// LOWTRAN/MODTRAN altitude-scaled Beer-Lambert transmission, Kruse visibility
// extinction, and the two-way Lambertian laser rangefinder link equation.

#include "simulation/mission_systems/Model.h"

namespace fsim::ms::optical {

/// Exact dimensionless Planck blackbody in-band radiation fraction over [lowUm, highUm]
/// at temperature `temperatureK` (SI constants, Simpson quadrature).
double planckBandFraction(double temperatureK, double lowUm, double highUm) noexcept;

/// ICAO / US Standard Atmosphere 1976 static air temperature (K) at altitude `altitudeM`
/// shifted by sea-level reference `seaLevelK`.
double isaTemperatureK(double altitudeM, double seaLevelK = 288.15) noexcept;

/// Aerodynamic kinetic-heating skin recovery temperature:
/// T_skin = T_amb * (1 + r * 0.2 * M^2), default turbulent recovery factor r = 0.85.
double kineticSkinTemperatureK(double ambientK, double mach, double recoveryFactor = 0.85) noexcept;

/// Supersonic aerodynamic IR window/dome thermal self-emission veil radiance (W / (m^2 sr))
/// over passband [lowUm, highUm] (Harris, Materials for Infrared Windows and Domes, SPIE 1999;
/// Klein 1993). Returns exact 0.0 for solar-blind UV (`highUm < 0.4`) or subsonic/cool domes
/// (`T_dome <= 310 K`).
double aeroDomeSelfRadianceWm2Sr(double mach, double altitudeMslM, double lowUm, double highUm,
                                 double ambientSeaLevelK = 288.15) noexcept;

/// Multiplicative BLIP shot-noise NEI factor (>= 1.0) caused by supersonic aerodynamic heating
/// of the sensor's sapphire/ZnS optical window/dome. Returns exact 1.0 for UV or cool domes
/// (`T_dome <= 310 K`), preserving all subsonic IRST/DAS baselines bit-for-bit.
double aeroDomeNoiseFactor(double mach, double altitudeMslM, double lowUm, double highUm,
                           double ambientSeaLevelK = 288.15) noexcept;

/// Altitude-stratified Beer-Lambert + Kruse visibility + cloud/precipitation optical
/// transmittance in [0, 1] over passband [lowUm, highUm] along slant path `rangeM`.
double atmosphericTransmittance(double rangeM, double hSensorM, double hTargetM,
                                double lowUm, double highUm,
                                const sim::EnvironmentState& env) noexcept;

/// Pure cloud-layer + precipitation optical/IR Beer-Lambert transmittance factor in [0, 1]
/// along slant path `rangeM` between altitudes `hSensorM` and `hTargetM` in passband [lowUm, highUm].
/// Accounts for wavelength-dependent Mie liquid-water cloud extinction (1.064 um NIR > 3-5 um MWIR > 8-12 um LWIR)
/// and nonlinear Marshall-Palmer rain extinction. Returns exact 1.0 when `env.cloudCover <= 0` and `env.precipitation <= 0`.
double weatherOpticalTransmittance(double rangeM, double hSensorM, double hTargetM,
                                   const sim::EnvironmentState& env,
                                   double lowUm = 3.0, double highUm = 5.0) noexcept;

/// Astronomical unit direction vector toward the Sun in ECEF from Unix UTC seconds,
/// matching the Viewer's sky ephemeris (Sky.cpp). Returns false when `utcEpochSeconds <= 0` or non-finite.
bool sunDirectionEcef(double utcEpochSeconds, double outDir[3]) noexcept;

/// Atmospheric + cloud-deck optical transmittance along the upward slant path from `sensorAltM`
/// toward the Sun at local elevation sine `sunSinElevation` in passband [lowUm, highUm].
double solarPathTransmittance(double sensorAltM, double sunSinElevation,
                              double lowUm, double highUm,
                              const sim::EnvironmentState& env) noexcept;

/// Multiplicative NEI background glare factor (>= 1.0) when an optical/IR sensor looks near the Sun.
/// Returns exact 1.0 when `env.epochUtcSeconds <= 0`, solar-blind UV (`highUm < 0.4`),
/// nighttime (`sunSinEl <= -0.02`), or angular separation from the Sun >= 18 deg.
double solarGlareNoiseFactor(const double losEcef[3], const double sensorUpEcef[3],
                             double sensorAltM, double lowUm, double highUm,
                             const sim::EnvironmentState& env, double simTimeS) noexcept;

/// Physical contrast radiant intensity (W/sr) of an entity in passband [lowUm, highUm]
/// toward `sensorPosEcef`, combining aerodynamic kinetic-heating skin contrast, aspect-
/// dependent turbine nozzle/plume emission, and burning solid-rocket plumes.
double targetRadiantIntensityWSr(const sim::VehicleState& target, Role role, bool weaponBurning,
                                 const double sensorPosEcef[3], double lowUm, double highUm,
                                 double extentRmsM, double ambientSeaLevelK = 288.15) noexcept;

/// Two-way Lambertian laser rangefinder optical return SNR:
/// P_r = (P_t * A_r * rho * eta_sys * tau_atm^2) / (pi * R^2), SNR = P_r / nepW.
double laserReturnSnr(double rangeM, double hSensorM, double hTargetM,
                      double peakPowerW, double apertureDiameterM, double wavelengthUm,
                      double reflectance, double nepW,
                      const sim::EnvironmentState& env) noexcept;

/// Construct a passive/active optical sensor model from its payload card.
std::unique_ptr<Model> makeOpticalSensor(const Card& card, std::uint16_t count);

} // namespace fsim::ms::optical
