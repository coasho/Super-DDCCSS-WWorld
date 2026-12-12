#pragma once

// MIL-STD-704F emergency electrical power-bus load-shedding (IDG / RAT / Emergency Bus),
// Ram Air Turbine (RAT) hydraulic flight-control authority attenuation, and
// ESDU 81009 / Roskam Part VI / Raymer dead-engine windmilling & locked-rotor
// parasitic drag and asymmetric OEI yaw/pitch moment physics.

#include <cstddef>

namespace fsim::sim {

struct PowerBusState {
    bool mainBusPowered = true;      ///< Main IDG bus energized (false sheds high-kW radars/EA)
    bool ratDeployed = false;        ///< Ram Air Turbine deployed in flight after total engine loss
    double hydraulicAuthority = 1.0; ///< Flight-control hydraulic actuator authority [0.30, 1.0]
    int enginesTotal = 0;            ///< Installed propulsion engine count
    int enginesRunning = 0;          ///< Currently producing/capable engines
    int enginesSeized = 0;           ///< Mechanically seized/destroyed engines (locked rotor)
    int enginesWindmilling = 0;      ///< Unpowered free-spinning engines (flameout / fuel exhaustion)
};

/// Body-frame geometry & state of one inoperative engine for ESDU 81009 drag/moment evaluation.
struct DeadEngineGeometry {
    double centreBodyM[3] = {0.0, 0.0, 0.0}; ///< Engine centre from airframe origin (body axes: x fwd, y right, z down; m)
    double inletAreaM2 = 0.65;               ///< Effective fan/inlet capture frontal area (m^2)
    bool seized = false;                     ///< True: locked/seized rotor (battle damage); false: free-windmilling
};

/// Evaluate MIL-STD-704F electrical main-bus availability and RAT hydraulic flight-control authority.
/// Exact 1.0 / powered no-op whenever at least one engine is running or on-ground APU/GPU is available.
PowerBusState evaluatePowerBus(int enginesTotal, int enginesRunning, int enginesSeized,
                               bool onGround, double casMs) noexcept;

/// ESDU 81009 / Roskam Part VI / Raymer dead-engine drag coefficient C_D referenced to inlet frontal area.
/// Distinguishes free-windmilling (flameout/fuel-out) from locked/seized rotor (battle damage)
/// and low-bypass fighter turbofans from high-bypass podded transport turbofans.
double deadEngineDragCoeff(double mach, bool highBypass, bool seized) noexcept;

/// Accumulate dissipative windmilling / locked-rotor drag force (body axes, N) and
/// asymmetric yaw/pitch moment about current CG (body axes, N*m) for all dead engines.
/// Returns true if a non-zero aerodynamic force/moment was added to `forceBodyN`/`momentBodyNm`.
bool accumulateDeadEngineAero(const DeadEngineGeometry* engines, std::size_t count,
                              double dynamicPressurePa, double mach, bool highBypass,
                              const double airVelBodyMs[3], const double cgBodyM[3],
                              double forceBodyN[3], double momentBodyNm[3]) noexcept;

} // namespace fsim::sim
