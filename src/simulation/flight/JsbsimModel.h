#pragma once

#include "simulation/flight/FlightModel.h"
#include "simulation/flight/NativeStepObservationV1.h"
#include "simulation/flight/NativeThermalSourceV1.h"

#include <memory>
#include <array>
#include <string>
#include <vector>

namespace JSBSim {
class FGFDMExec;
class FGGroundCallback;
}

namespace fsim::sim {

class GroundProvider;
class PassiveRolleronV1;

/// JSBSim adapter: one FGFDMExec per vehicle, JSBSim used as-is (design 7,
/// ADR-3). Construct and load on one thread; step() may run on any thread as
/// long as no two threads touch the same instance concurrently.
class JsbsimModel final : public FlightModel, public ObservedStepSourceV1, public TerrainStrikeSourceV1, public TerrainContactSourceV1, public TerrainContactLoadSourceV1, public RigidMassSourceV1, public NativePositionSourceV1, public NativeThermalSourceV1, public PropulsionExtendedSourceV1 {
public:
    /// @param dt fixed step in seconds (design 6.4)
    /// @param ground terrain source for gear contact and AGL; shared by all vehicles
    JsbsimModel(double dt, std::shared_ptr<const GroundProvider> ground);
    ~JsbsimModel() override;

    JsbsimModel(const JsbsimModel&) = delete;
    JsbsimModel& operator=(const JsbsimModel&) = delete;

    bool load(const AircraftSpec& aircraft, const InitialConditions& ic) override;
    bool reset(const InitialConditions& ic) override;
    void step(const ControlInputs& inputs) override;
    void stepObservedV1(const ControlInputs& inputs, NativeStepObserverV1 observer) override;
    /// Supply the just-read pre-step VehicleState so stepObservedV1 reuses it for
    /// structuralIncoming_ instead of invoking a duplicate full state() extraction.
    void primePreStepStateV1(const VehicleState& s) noexcept {
        primedPreStepState_ = s;
        preStepStatePrimed_ = true;
    }
    void setEffectors(const EffectorInputs& effectors) override;
    void state(VehicleState& out) const override;
    struct NavigationReadV2 {
        double positionEcef[3];
        double velocityBodyMs[3];
        double rotationBodyToEcef[9];
        double angularRateBodyRadS[3];
        double accelerationBodyMs2[3];
    };
    bool readNavigationStateV2(NavigationReadV2& out) const noexcept;
    PropertyHandle property(std::string_view path) override;
    std::vector<std::pair<std::string, double>> properties(std::string_view prefix) const override;

    double dt() const noexcept override { return dt_; }
    bool loaded() const noexcept override { return loaded_; }

    void setWindNed(double north, double east, double down) override;
    void setTurbulence(double intensity, double windSpeed20ftMs) override;
    void setAtmosphere(double temperatureSeaLevelK, double pressureSeaLevelPa) override;
    void setExternalForceBody(const double forceN[3], const double momentNm[3]) override;
    void seed(std::uint64_t value) override;
    EnergyOnBoard energy() const override;
    bool seizeEngine(int engine) override;
    int failChannel(const std::string& channel) override;
    bool removeMass(double kg, const double structuralM[3]) override;
    bool cgFromOriginBodyM(double out[3]) const override;
    double engineFuelFlowKgS(int engine) const override;
    double refuel(double kg) override;
    bool beginMassChange() override;
    bool applyImpulse(const double linearBodyNs[3], const double angularBodyNms[3]) override;
    bool endMassChange(const double partInertia[6], const double impulseBodyNs[3]) override;
    bool terrainStrikeSnapshotV1(TerrainStrikeSnapshotV1& incoming) const noexcept override;
    bool terrainContactSnapshotV1(TerrainContactSnapshotV1& out) const noexcept override {
        if(!structuralObservedValid_)return false;
        out=structuralObserved_;return true;
    }
    bool terrainContactLoadV1(TerrainContactLoadV1& out) const noexcept override {
        out = contactLoad_;
        return contactLoad_.structuralContact || contactLoad_.gearOverload || contactLoad_.maxGearSinkMs > 0.0;
    }
    void arrestOnTerrainV1() noexcept override {
        if (loaded_ && !crashed_) stopOnTerrain(0.0);
    }
    bool rigidMassPropertiesV1(RigidMassPropertiesV1& out) const noexcept override;
    /// Native control-only airframe acceleration, excluding rotor reaction and
    /// propulsion moments. False for old products without the versioned split.
    bool ownRotorAirframeAccelerationV1(double acceleration[3],double lagS[3],double specificForceBody[3],bool& passiveIncluded);
    bool nativePositionV1(const double positionEcefM[3], NativePositionV1& out) const noexcept override;
    bool nativeThermalSnapshotV1(NativeThermalSnapshotV1& out) const noexcept override;
    bool propulsionExtendedV1(PropulsionExtendedV1& out) const noexcept override;

    /// Direct access for tests and tooling only.
    JSBSim::FGFDMExec& exec() noexcept { return *fdm_; }
    /// Its rigid body as JSBSim holds it now (for tests: no JSBSim types): its mass (kg), its CG's place and velocity
    /// (ECEF: m, m/s), its body axes in ECEF (row-major, columns the axes), its body rates (rad/s), its CG in its
    /// structural frame (m).
    struct Rigid {
        double massKg = 0.0;
        double cgEcef[3] = {0.0, 0.0, 0.0}, velocityEcef[3] = {0.0, 0.0, 0.0};
        double bodyToEcef[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        double ratesBody[3] = {0.0, 0.0, 0.0};
        double cgStructural[3] = {0.0, 0.0, 0.0};
    };
    Rigid rigid() const;
    /// Its body rates set (rad/s; for tests).
    void setBodyRates(const double ratesBody[3]);

private:
    void createNativeExecV1();
    void clearNativeBindingsV1();
    void silenceOutputs();
    void installExternalReaction();
    void startEngines();
    void applyInitialConditions(const InitialConditions& ic);
    void settleOnGround(const InitialConditions& ic);
    void cacheCommandNodes();
    void bindPassivePlantV1();
    bool advancePassivePlantV1();
    void saveInitialProperties();
    void restoreInitialProperties();
    bool checkDivergence(bool updateLastGood = true);
    void checkTerrainStrike();
    void checkSpawnInTerrain(const InitialConditions& ic);
    double stopOnTerrain(double liftM); ///< crashed_: crashState_ = its state lifted by liftM along the vertical, at rest; its speed was

    double dt_;
    std::shared_ptr<const GroundProvider> ground_;
    std::unique_ptr<JSBSim::FGFDMExec> fdm_;
    JSBSim::FGGroundCallback* groundCallback_ = nullptr; ///< the terrain's, which fdm_ owns
    bool loaded_ = false;
    bool diverged_ = false;
    bool crashed_ = false;     ///< struck the terrain: frozen where it struck, on the surface (VehicleState::crashed)
    VehicleState crashState_;  ///< its state as it was stopped there
    VehicleState structuralIncoming_{};
    VehicleState primedPreStepState_{};
    bool preStepStatePrimed_ = false;
    TerrainContactSnapshotV1 structuralObserved_{};
    bool structuralObservedValid_ = false;
    double structuralIncomingMassKg_ = std::numeric_limits<double>::quiet_NaN();
    bool structuralContact_ = false; ///< contiguous STRUCTURE contact, never gear-only landing contact
    TerrainContactLoadV1 contactLoad_{};
    std::uint32_t stepCount_ = 0;
    double prevLatRad_ = 0.0;
    double prevLonRad_ = 0.0;
    double prevAltMslM_ = 0.0;
    bool hasPrevPos_ = false;
    bool prevOnGround_ = false;
    struct LastGood {
        double latDeg = 0, lonDeg = 0, altM = 0, aglM = 0, speedMs = 0;
        bool onGround = false;
    } lastGood_;

    // Cached command nodes (design 12.2: no string lookups in step()).
    PropertyHandle aileronCmd_, elevatorCmd_, rudderCmd_, flapCmd_, gearCmd_, leftBrakeCmd_, rightBrakeCmd_;
    PropertyHandle speedbrakeCmd_, pitchTrimCmd_;
    std::vector<PropertyHandle> throttleCmd_;
    // External reaction injected at load (design 9.5): magnitude + unit direction properties.
    PropertyHandle extForceMag_, extForceX_, extForceY_, extForceZ_, extMomentMag_, extMomentL_, extMomentM_, extMomentN_;
    PropertyHandle extLocX_, extLocY_, extLocZ_, cgX_, cgY_, cgZ_;
    std::unique_ptr<PassiveRolleronV1> passiveRolleron_;
    std::vector<std::array<PropertyHandle,3>> passiveRolleronOutputs_;
    std::array<PropertyHandle,11> passiveReaction_;
    PropertyHandle lefPosDeg_; ///< leading-edge flaps, where the aircraft's FCS has them (fcs/lef-pos-deg)
    /// A battery, where the aircraft's FCS has one (fsim/battery/...: hangar's multirotors and electric wings,
    /// docs/rotorcraft.md, docs/hangar.md)
    PropertyHandle batteryCharge_, batteryCapacity_, batteryPower_;
    std::array<PropertyHandle,10> rotorAirframeReads_;
    std::array<PropertyHandle,4> rotorPassiveReads_;
    bool rotorAirframeBound_ = false;
    /// Per engine: the rotor's speed where its thruster has none of its own -
    /// a direct thruster whose rotor the flight control system spins (a
    /// multirotor's motors: propulsion/engine[i]/rotor-rpm, docs/rotorcraft.md)
    std::vector<PropertyHandle> rotorRpm_;
    /// The properties JSBSim's own reset leaves as the last vehicle left them, as loaded (saveInitialProperties)
    struct InitialProperty;
    std::vector<InitialProperty> initialProperties_;
    /// What damage changed (MS-7g), for a reset to undo: the stuck actuators' flags, the point masses it added
    /// (kept, at no weight, for the next one: JSBSim cannot take a point mass away)
    std::vector<std::string> failedActuators_;
    std::vector<int> damageMasses_;
    std::size_t damageMassesUsed_ = 0;
    /// Its mass balance run now, its inputs from the other models as a step feeds them.
    void runMassBalance();
    double baseCgIn_[3] = {0.0, 0.0, 0.0}; ///< its empty CG (structural frame, in): its model's origin
    double changeCgIn_[3] = {0.0, 0.0, 0.0}; ///< the CG as a mass change began
    bool changing_ = false;
    /// its own base inertia as loaded (slug ft^2, row by row) and as damage has left it; restored by a reset
    std::vector<double> loadedBaseJ_, baseJ_;

    // Weight-on-Wheels (WOW) low-speed Ground Direct-Link Mode surface stabilizer:
    // suppresses JSBSim's internal low-qbar aero alpha/rate feedback hunting while parked,
    // in catapult/STOBAR holdback, or stopped/arrested on carrier decks & runways (zero .xml edits).
    double groundRelSpeedMs() const noexcept;
    void updateGroundSurfaceFilter(double dt) noexcept;
    bool gndSurfInit_ = false;
    double gndMask_ = 0.0;
    double gndAileronRad_ = 0.0;
    double gndElevatorRad_ = 0.0;
    double gndRudderRad_ = 0.0;
    double gndLefRad_ = 0.0;
};

} // namespace fsim::sim
