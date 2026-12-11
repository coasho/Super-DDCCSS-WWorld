#pragma once

// Internal simulation header for dynamic 6-DOF sea-surface aircraft carriers
// (fsim.ship), CarrierGroundProvider, and CarrierDeckEffect (catapult launch,
// 4-wire Mk 7 Mod 3 hydraulic arresting gear, stern ramp burble, and moving-deck
// wheel coupling).

#include "fsim/Carrier.h"
#include "fsim/Effects.h"
#include "simulation/flight/MovingGroundProviderV1.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string_view>
#include <vector>

namespace fsim::effects {

/// Dynamic fleet of 6-DOF sea-surface aircraft carriers (fsim.ship).
/// Thread-safe for concurrent simulation worker queries (GroundProvider & EffectContext).
class FSIM_API CarrierFleet final : public ICarrierQuery {
public:
    CarrierFleet() = default;
    ~CarrierFleet() override = default;

    /// Spawn a carrier and return its unique CarrierId (1..N).
    CarrierId addCarrier(const CarrierSpec& spec);
    /// Remove a carrier by id.
    bool removeCarrier(CarrierId id);
    /// Remove all carriers.
    void clear();

    /// Advance all carriers deterministically by `dt` seconds (integrates steady steaming
    /// translation and evaluates exact analytic 6-DOF sea-state wave spectrum motion).
    void step(double dt);
    /// Jump / synchronize all carriers to exact simulation time `simTimeS` from t = 0.
    void advanceTo(double simTimeS);
    /// Reset all carriers to t = 0 initial spec pose.
    void reset();

    /// Set foul-deck state (forces LSO WAVE OFF on final approach).
    bool setFoulDeck(CarrierId id, bool foul);
    /// Order new steaming course (rad) and engine speed (0..16.5 m/s) for the ship's 6-DOF hydrodynamic helm/propulsion.
    bool setCourseAndSpeed(CarrierId id, double headingRad, double speedMs);
    /// Couple live World atmospheric wind & weather into every carrier's 6-DOF hydrodynamics, wind heel, sea state & WOD.
    void setEnvironment(double windDirectionDeg, double windSpeedMs, double windGustMs = 0.0,
                        double turbulence = 0.0, double precipitation = 0.0);

    // --- ICarrierQuery ---
    std::size_t carrierCount() const noexcept override;
    bool carrierState(CarrierId id, CarrierState& out) const noexcept override;
    bool primaryCarrierState(CarrierState& out) const noexcept override;
    /// Resolve the carrier whose deck footprint contains (latRad, lonRad), or else the nearest carrier in ECEF.
    bool nearestCarrierState(const double posEcef[3], double latRad, double lonRad,
                             CarrierState& out) const noexcept;
    bool sampleDeckContact(double latRad, double lonRad, double altMslM,
                           DeckContactSample& out) const noexcept override;
    bool sampleDeckContactEcef(const double posEcef[3], double latRad, double lonRad,
                               double altMslM, DeckContactSample& out) const noexcept override;
    void sampleBurbleWindNed(double latRad, double lonRad, double altMslM,
                             const double ambientWindNed[3],
                             double burbleOutNed[3]) const noexcept override;

    /// Fast height-only query for CarrierGroundProvider::heightAboveEllipsoidM.
    /// Returns true and writes exact 6-DOF deck elevation (m MSL) when (lat, lon) is over a carrier deck.
    bool deckElevationAt(double latRad, double lonRad, double& deckMslOut) const noexcept;

    /// Wind-Over-Deck (WOD) vector in NED (m/s) relative to carrier `id`: v_air_wrt_deck = v_wind - v_ship.
    /// Also returns axial headwind component (m/s, +down the bow) and crosswind (+from starboard).
    bool windOverDeck(CarrierId id, const double ambientWindNed[3], double wodNedOut[3],
                      double& headwindMs, double& crosswindMs) const noexcept;

    /// Snapshot all live carriers for visualization or diagnostics.
    std::vector<CarrierState> snapshot() const;

    /// Live visual overlay state (4 dynamically V-deflected wires, catapult steam, IFLOLS lights).
    CarrierVisualOverlayState visualOverlay(CarrierId id) const;
    void updateVisualWire(CarrierId id, int wire1To4, bool engaged,
                          const double hookShipLocal[3], double tensionN);
    void updateVisualCatapult(CarrierId id, int cat0To3, bool firing, double progress01);
    void updateVisualIflols(CarrierId id, double meatballNorm, bool waveOff, bool cutLights);

    /// Deterministic wave parameters for NATO/Douglas sea state 0..6.
    static void seaStateSpectrumParams(int seaState, double& significantWaveHeightM,
                                       double& peakPeriodS) noexcept;

private:
    struct WaveComponent {
        double omegaRadS = 0.8;
        double amplitudeM = 0.0;
        double phaseRad = 0.0;
        double runningPhaseRad = 0.0;
        double dirRad = 0.0;
    };
    struct Entry {
        CarrierSpec spec;
        CarrierState state;
        CarrierVisualOverlayState overlay;
        std::array<WaveComponent, 8> waves{};
        double baseLatRad = 0.0;
        double baseLonRad = 0.0;
        double elapsedS = 0.0;

        // 6-DOF hydrodynamic mean-motion & maneuvering state
        double meanLatRad = 0.0;
        double meanLonRad = 0.0;
        double meanHeadingRad = 0.0;
        double surgeVelMs = 0.0;
        double swayVelMs = 0.0;
        double yawRateRadS = 0.0;
        double rudderAngleRad = 0.0;
        double shaftPowerFrac = 0.0;
        double turnHeelRad = 0.0;
        double turnHeelRateRadS = 0.0;
        double cmdHeadingRad = 0.0;
        double cmdSpeedMs = 0.0;
        int effectiveSeaState = 0;
        double effectiveWaveDirRad = 0.0;
        // Smooth C2 quintic cross-fade across live sea-state / wave-direction changes so a
        // 100,000-tonne flight deck never teleports through parked aircraft at dt = 0.
        bool waveBlendActive = false;
        double waveBlendStartS = 0.0;
        double waveBlendDurationS = 3.5;
        double waveFromSurgeM = 0.0;
        double waveFromSwayM = 0.0;
        double waveFromHeaveDownM = 0.0;
        double waveFromRollRad = 0.0;
        double waveFromPitchRad = 0.0;
        double waveFromYawOffRad = 0.0;
    };

    struct EnvState {
        double windDirectionDeg = 0.0;
        double windSpeedMs = 0.0;
        double windGustMs = 0.0;
        double turbulence = 0.0;
        double precipitation = 0.0;
        bool configured = false;
    };

    static void initWaveComponents(Entry& e) noexcept;
    static void initEntryDynamics(Entry& e, const EnvState& env) noexcept;
    static void stepEntryHydrodynamics(Entry& e, double dt, const EnvState& env) noexcept;
    static void evaluateStateAt(Entry& e, double simTimeS, const EnvState& env) noexcept;

    mutable std::mutex mutex_;
    std::atomic<std::size_t> carrierCount_{0};
    std::vector<Entry> carriers_;
    CarrierId nextId_ = 1;
    EnvState env_{};
};

/// GroundProvider adapter that elevates the WGS-84 surface to the exact 6-DOF moving
/// carrier flight deck underneath any point on a carrier's deck planform, falling back
/// to `baseGround` everywhere else (e.g. calm sea level 0 m or TerrainTiles).
class FSIM_API CarrierGroundProvider final : public sim::GroundProvider, public sim::MovingGroundProviderV1 {
public:
    CarrierGroundProvider(std::shared_ptr<const CarrierFleet> fleet,
                          std::shared_ptr<const sim::GroundProvider> baseGround = nullptr);

    double heightAboveEllipsoidM(double latitudeRad, double longitudeRad) const override;
    std::optional<double> knownHeightAboveEllipsoidM(double latitudeRad, double longitudeRad) const override;
    void profile(double lat0, double lon0, double lat1, double lon1, int n, double spacingM, double* out) const override;
    double pointHeightAboveEllipsoidM(double latitudeRad, double longitudeRad) const override;
    double resolutionM() const noexcept override;

    // --- sim::MovingGroundProviderV1 ---
    bool sampleMovingGroundV1(double latitudeRad, double longitudeRad, double altMslM,
                              sim::MovingGroundSampleV1& out) const noexcept override;

    const sim::GroundProvider* baseGround() const noexcept { return base_.get(); }

private:
    std::shared_ptr<const CarrierFleet> fleet_;
    std::shared_ptr<const sim::GroundProvider> base_;
    const sim::MovingGroundProviderV1* baseMoving_ = nullptr;
};

/// Configuration of one aircraft's physical carrier-deck interaction (factual per-airframe tailhook geometry).
struct CarrierDeckEffectConfig {
    CarrierId carrierId = kNoCarrier;             ///< 0 = auto-select nearest/primary carrier
    double hookPivotBodyM[3] = {-4.65, 0.0, 0.56};///< tailhook hinge in JSBSim body frame (x fwd, y right, z down)
    double hookLengthM = 2.55;                    ///< tailhook shank length from hinge to forged shoe (m)
    double hookMaxDeployRad = 54.0 * (3.14159265358979323846 / 180.0); ///< deployed angle below aft fuselage
    double hookDeployRatePerS = 1.25;             ///< deploy/stow angular rate (0..1 per s)
    double targetCatapultEndAirspeedMs = 76.0;    ///< nominal end-of-stroke airspeed (m/s, mass-calibrated)
    double referenceMassKg = 16000.0;             ///< reference F/A-18C launch mass for speed scaling
    double targetWireRunoutM = 92.0;              ///< Mk 7 Mod 3 constant-runout target distance (m, ~300 ft)
    bool enableBurble = true;                     ///< enable stern ramp burble airwake downdraft
    bool enableMovingDeckCoupling = true;         ///< couple wheels cleanly to moving carrier deck velocity

    /// Factual per-airframe tailhook hinge, shank length, and launch reference mass (verified vs. Hangar .glb).
    static CarrierDeckEffectConfig forAircraft(std::string_view aircraftId) noexcept;
};

/// Vehicle simulation Effect implementing physical 6-DOF carrier deck interactions:
///  - Stern ramp burble downdraft airwake (ctx.addWindNed)
///  - Catapult launch bar holdback & mass-calibrated 94.5 m EMALS/steam stroke force
///  - Continuous swept tailhook vs. 4 Mk 7 Mod 3 hydraulic constant-runout arresting wires
///  - Moving-deck relative-velocity wheel coupling & Bolter detection
class FSIM_API CarrierDeckEffect final : public Effect {
public:
    explicit CarrierDeckEffect(std::shared_ptr<CarrierFleet> fleet,
                               const CarrierDeckEffectConfig& config = {});

    const char* id() const noexcept override { return "carrier_deck_physics"; }
    void apply(EffectContext& ctx) override;
    void onReset() override;

    // --- Runtime commands (thread-safe; callable from tests, World, or CarrierOps behaviors) ---
    /// Engage launch bar on catapult `catIndex` (0..3) or STOBAR hydraulic wheel chocks on spot (0..2).
    void armCatapult(int catIndex, double targetEndAirspeedMs = 0.0);
    /// Engage retractable hydraulic wheel-chock holdbacks on STOBAR takeoff spot (0=C1, 1=C2, 2=C3).
    void armStobarSpot(int spotIndex);
    /// Command catapult holdback release / stroke firing (or STOBAR hydraulic wheel-chock retraction).
    void fireCatapult();
    /// Retract STOBAR hydraulic wheel-chock holdbacks so aircraft launches under own engine thrust.
    void releaseWheelChocks();
    /// Abort catapult / STOBAR launch and return to Idle.
    void abortCatapult();

    /// Command tailhook deploy (true) or stow (false).
    void setHookCommand(bool deploy, bool immediate = false);
    /// Release trapped arresting wire and deck chocks after full stop.
    void releaseArrestment();

    /// Read live telemetry snapshot (thread-safe).
    CarrierDeckTelemetry telemetry() const;
    const CarrierDeckEffectConfig& config() const noexcept { return cfg_; }

private:
    std::shared_ptr<CarrierFleet> fleet_;
    CarrierDeckEffectConfig cfg_;

    mutable std::mutex mutex_;
    CarrierDeckTelemetry tel_{};

    // Internal step state
    bool hookCommanded_ = false;
    double hookCmdAngleRad_ = 0.0;       ///< Hydraulic actuator target angle (rad)
    double hookAngleRad_ = 0.0;          ///< Live 2nd-order dynamic tailhook arm angle (rad, 0 stowed .. maxDeploy)
    double hookAngleRateRadS_ = 0.0;     ///< Live tailhook arm angular velocity (rad/s)
    bool fireRequested_ = false;
    double tensionTimerS_ = 0.0;
    double holdbackChargeTimerS_ = 0.0;
    double holdbackReleaseLoadN_ = 0.0;
    double calibratedMeanShuttleForceN_ = 0.0;
    bool holdbackLoading_ = false;
    double strokeStartS_ = -1.0;
    double strokeStartSpeedMs_ = 0.0;
    double wireEngageSpeedMs_ = 0.0;
    double wireEngageAlongM_ = 0.0;
    double arrestRetractTimerS_ = 0.0;
    bool prevHookValid_ = false;
    double prevHookAlongM_ = 0.0;
    double prevHookCrossM_ = 0.0;
    double prevHookHeightM_ = 0.0;
    double prevSimTimeS_ = -1.0;
    bool weightCached_ = false;
    sim::PropertyHandle weightLbs_{};
};

} // namespace fsim::effects

// Convenience alias for internal simulation consumers (never exposed in include/fsim).
namespace fsim::env {
using fsim::effects::ArrestPhase;
using fsim::effects::CarrierClass;
using fsim::effects::CarrierDeckEffect;
using fsim::effects::CarrierDeckEffectConfig;
using fsim::effects::CarrierDeckTelemetry;
using fsim::effects::CarrierFleet;
using fsim::effects::CarrierGeometry;
using fsim::effects::CarrierGroundProvider;
using fsim::effects::CarrierId;
using fsim::effects::CarrierSpec;
using fsim::effects::CarrierState;
using fsim::effects::CarrierVisualOverlayState;
using fsim::effects::CatapultPhase;
using fsim::effects::DeckContactSample;
using fsim::effects::ICarrierQuery;
using fsim::effects::kNoCarrier;
using fsim::effects::LaunchSystemKind;
using fsim::effects::makeCarrierGeometry;
using fsim::effects::makeCarrierPreset;
using fsim::effects::tryResolveCarrierClass;
} // namespace fsim::env
