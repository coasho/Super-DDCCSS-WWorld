#pragma once

// Native 6-DOF surface combatant (Arleigh Burke DDG-51 / Type 055 Renhai) and
// terrain-anchored ground SAM battery (S-400 Triumf / MIM-104 Patriot) model
// implementing sim::FlightModel so surface units participate natively in World
// sensing (real RadarModel), VLS weapon release, P.528 RF propagation, ESM/RWR,
// DMS/IADS networking, blast/fragmentation damage, fires, and sinking physics.

#include "simulation/flight/FlightModel.h"
#include "simulation/flight/GroundProvider.h"

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

namespace fsim::sim {

/// Authored physical dimensions, hydrodynamic/mobility limits, RCS, and hull
/// structural toughness of a surface warship or ground air-defense battery.
struct SurfaceUnitSpec {
    std::string id;
    bool isShip = false;
    double lengthM = 20.0;
    double beamM = 12.0;
    double heightM = 7.0;
    double cgAboveSurfaceM = 3.0; ///< CG height above terrain or calm sea level (m)
    double massKg = 65000.0;
    double fuelCapacityKg = 1200.0;
    double maxSpeedMs = 0.0;       ///< max steaming / relocation speed (m/s)
    double maxTurnRateRadS = 0.04; ///< helm / road turn rate (rad/s)
    double accelTimeConstS = 18.0; ///< propulsion shaft lag (s)
    double rcsBowM2 = 35.0;        ///< nose/bow radar cross-section (m^2)
    double rcsBroadsideM2 = 55.0;  ///< broadside radar cross-section (m^2)
    double hullTntKillKg = 45.0;   ///< equivalent direct-hit TNT mass for 100% hull kill (kg)
    double vlsClearanceM = 12.0;   ///< VLS/TELAR canister muzzle clearance above CG (m)
    double thermalSignatureWSr = 2500.0;

    /// Resolve a surface unit specification by unit name (e.g. "ddg_burke", "ddg_055",
    /// "sam_s400", "sam_patriot"). Returns false if unknown.
    static bool lookup(std::string_view unitName, SurfaceUnitSpec& out) noexcept;
};

/// Live structural / flooding / radar-survivability telemetry of a SurfaceUnitModel.
struct SurfaceDamageState {
    double hullIntegrity = 1.0; ///< 1.0 intact -> 0.0 destroyed / capsized
    double floodingRate = 0.0;  ///< progressive sink rate (m/s)
    double sinkDepthM = 0.0;    ///< vertical submergence below calm waterline (m)
    double listRad = 0.0;       ///< progressive heel/list roll angle (rad)
    double trimRad = 0.0;       ///< bow/stern damage trim pitch angle (rad)
    bool onFire = false;
    bool radarDisabled = false;
    bool launcherDisabled = false;
    bool sunk = false;
};

/// Native FlightModel implementation for surface warships and ground SAM sites.
class SurfaceUnitModel final : public FlightModel {
public:
    SurfaceUnitModel(double dt, std::shared_ptr<GroundProvider> ground);

    bool load(const AircraftSpec& aircraft, const InitialConditions& ic) override;
    bool reset(const InitialConditions& ic) override;
    void step(const ControlInputs& inputs) override;
    void state(VehicleState& out) const override;
    PropertyHandle property(std::string_view path) override;
    std::vector<std::pair<std::string, double>> properties(std::string_view prefix) const override;
    double dt() const noexcept override { return dt_; }
    bool loaded() const noexcept override { return loaded_; }

    void setWindNed(double north, double east, double down) override;
    void seed(std::uint64_t value) override { seed_ = value; }
    EnergyOnBoard energy() const override;
    bool seizeEngine(int engine) override;

    const SurfaceUnitSpec& spec() const noexcept { return spec_; }
    const SurfaceDamageState& damageState() const noexcept { return damage_; }

    /// Apply physical warhead blast + fragmentation structural damage in [0..1].
    /// Returns true if this hit newly caused catastrophic kill / sinking initiation.
    bool applyHullDamage(double deltaDamage01, bool disablesRadar, bool ignitesFire) noexcept;

    /// Aspect-dependent physical radar cross-section (m^2) for body-frame LOS unit vector.
    double aspectRcsM2(const double bodyDir[3]) const noexcept;

private:
    void rebuildState() noexcept;
    double sampleSurfaceHeightM(double latRad, double lonRad) const noexcept;

    double dt_ = 1.0 / 120.0;
    std::shared_ptr<GroundProvider> ground_;
    SurfaceUnitSpec spec_{};
    SurfaceDamageState damage_{};
    bool loaded_ = false;
    std::uint64_t seed_ = 1;
    double simTime_ = 0.0;

    // Kinematics (geodetic lat/lon, heading, speed, sea-state wave response)
    double latRad_ = 0.0;
    double lonRad_ = 0.0;
    double altMslM_ = 0.0;
    double headingRad_ = 0.0;
    double pitchRad_ = 0.0;
    double rollRad_ = 0.0;
    double speedMs_ = 0.0;
    double cmdSpeedMs_ = 0.0;
    double yawRateRadS_ = 0.0;
    double fuelKg_ = 0.0;
    double windSpeedMs_ = 5.0;
    double windDirRad_ = 0.0;
    double listSign_ = 1.0;
    bool engineSeized_ = false;
    VehicleState cached_{};
};

} // namespace fsim::sim
