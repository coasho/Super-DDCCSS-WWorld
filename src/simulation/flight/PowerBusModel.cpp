#include "simulation/flight/PowerBusModel.h"

#include <algorithm>
#include <cmath>

namespace fsim::sim {

PowerBusState evaluatePowerBus(int enginesTotal, int enginesRunning, int enginesSeized,
                               bool onGround, double casMs) noexcept {
    PowerBusState st{};
    if (enginesTotal <= 0) {
        return st;
    }
    st.enginesTotal = enginesTotal;
    st.enginesRunning = std::clamp(enginesRunning, 0, enginesTotal);
    const int dead = enginesTotal - st.enginesRunning;
    st.enginesSeized = std::clamp(enginesSeized, 0, dead);
    st.enginesWindmilling = dead - st.enginesSeized;

    if (st.enginesRunning > 0) {
        st.mainBusPowered = true;
        st.ratDeployed = false;
        st.hydraulicAuthority = 1.0;
        return st;
    }

    // Parked / ground-cold aircraft without total engine destruction retain APU / GPU ground power.
    if (onGround && st.enginesSeized < enginesTotal) {
        st.mainBusPowered = true;
        st.ratDeployed = false;
        st.hydraulicAuthority = 1.0;
        return st;
    }

    // MIL-STD-704F total IDG loss: shed Main Mission Bus (high-kW radars/EA), retain Essential Bus
    // on Emergency Battery + Ram Air Turbine (RAT) when airborne.
    st.mainBusPowered = false;
    st.ratDeployed = !onGround;
    if (onGround) {
        st.hydraulicAuthority = 0.30;
    } else {
        // RAT hydraulic pressure/flow maintains ~78% authority above ~126 KCAS (65 m/s)
        // and drops toward ~30% emergency accumulator floor near stall speed (~68 KCAS / 35 m/s).
        const double cas = (std::isfinite(casMs) && casMs > 0.0) ? casMs : 0.0;
        const double u = std::clamp((cas - 35.0) / (65.0 - 35.0), 0.0, 1.0);
        st.hydraulicAuthority = 0.30 + 0.48 * u;
    }
    return st;
}

double deadEngineDragCoeff(double mach, bool highBypass, bool seized) noexcept {
    const double m = (std::isfinite(mach) && mach > 0.0) ? mach : 0.0;
    // ESDU 81009 / Roskam Part VI / Raymer:
    //   Low-BPR ducted fighter turbofan windmilling C_D ~ 0.45 on fan/inlet area.
    //   High-BPR podded transport turbofan windmilling C_D ~ 1.15 on fan face area.
    const double baseWm = highBypass ? 1.15 : 0.45;
    const double compFactor = 1.0 + 0.15 * std::clamp(m * m, 0.0, 1.5);
    const double rotorFactor = seized ? 1.45 : 1.0;
    return std::min(1.80, baseWm * compFactor * rotorFactor);
}

bool accumulateDeadEngineAero(const DeadEngineGeometry* engines, std::size_t count,
                              double dynamicPressurePa, double mach, bool highBypass,
                              const double airVelBodyMs[3], const double cgBodyM[3],
                              double forceBodyN[3], double momentBodyNm[3]) noexcept {
    if (!engines || count == 0 || !std::isfinite(dynamicPressurePa) || !(dynamicPressurePa > 1.0) ||
        !airVelBodyMs || !cgBodyM || !forceBodyN || !momentBodyNm) {
        return false;
    }
    const double vx = airVelBodyMs[0];
    const double vy = airVelBodyMs[1];
    const double vz = airVelBodyMs[2];
    const double airspeed = std::sqrt(vx * vx + vy * vy + vz * vz);
    if (!std::isfinite(airspeed) || !(airspeed > 1.0)) {
        return false;
    }
    const double invV = 1.0 / airspeed;
    // Unit drag direction strictly opposite air-relative velocity (dissipative in all attitudes).
    const double dirX = -vx * invV;
    const double dirY = -vy * invV;
    const double dirZ = -vz * invV;

    bool any = false;
    for (std::size_t i = 0; i < count; ++i) {
        const double area = engines[i].inletAreaM2;
        if (!std::isfinite(area) || !(area > 1e-4)) continue;
        const double cd = deadEngineDragCoeff(mach, highBypass, engines[i].seized);
        const double dragN = cd * dynamicPressurePa * area;
        if (!std::isfinite(dragN) || !(dragN > 0.0)) continue;

        const double fx = dragN * dirX;
        const double fy = dragN * dirY;
        const double fz = dragN * dirZ;
        forceBodyN[0] += fx;
        forceBodyN[1] += fy;
        forceBodyN[2] += fz;

        const double rx = engines[i].centreBodyM[0] - cgBodyM[0];
        const double ry = engines[i].centreBodyM[1] - cgBodyM[1];
        const double rz = engines[i].centreBodyM[2] - cgBodyM[2];
        // M = r x F about current CG (body axes: x fwd, y right, z down -> +Mz yaws right).
        momentBodyNm[0] += ry * fz - rz * fy;
        momentBodyNm[1] += rz * fx - rx * fz;
        momentBodyNm[2] += rx * fy - ry * fx;
        any = true;
    }
    return any;
}

} // namespace fsim::sim
