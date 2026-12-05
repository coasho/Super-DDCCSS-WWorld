#pragma once

// Standalone JSBSim mass- and CG-conserving aerial refueling helpers for World.
//
// Kept separate from World.h / World.cpp so parallel worktrees do not collide on
// World class definitions. Functions are ODR-safe inline helpers usable immediately
// by WorldMissionSystems.cpp and verified by WorldRefuelRelay.cpp when linked into
// fsim_session.

#include "simulation/flight/FlightModel.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

namespace fsim::session::refuel_relay {

inline constexpr double kRefuelLbPerKg = 2.20462262185;
inline constexpr double kRefuelKgPerLb = 1.0 / kRefuelLbPerKg;

struct FuelTransferResult {
    double transferredKg = 0.0;
    double tankerFuelBeforeKg = std::numeric_limits<double>::quiet_NaN();
    double tankerFuelAfterKg = std::numeric_limits<double>::quiet_NaN();
    double receiverFuelBeforeKg = std::numeric_limits<double>::quiet_NaN();
    double receiverFuelAfterKg = std::numeric_limits<double>::quiet_NaN();
    bool tankerReserveHit = false;
    bool receiverFull = false;
};

/// Discover all JSBSim fuel tank contents-lbs property handles without logging warnings on missing indices.
inline std::vector<PropertyHandle> discoverFuelTankHandles(sim::FlightModel& model) {
    std::vector<int> indices;
    for (const auto& [name, val] : model.properties("propulsion")) {
        (void)val;
        if (name == "tank/contents-lbs") {
            indices.push_back(0);
        } else if (name.rfind("tank[", 0) == 0) {
            const std::size_t close = name.find(']');
            if (close != std::string::npos && close > 5 && name.compare(close, std::string::npos, "]/contents-lbs") == 0) {
                const int idx = std::atoi(name.substr(5, close - 5).c_str());
                if (idx >= 0) indices.push_back(idx);
            }
        }
    }
    std::sort(indices.begin(), indices.end());
    indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
    std::vector<PropertyHandle> handles;
    handles.reserve(indices.size());
    for (const int idx : indices) {
        PropertyHandle h = model.property("propulsion/tank[" + std::to_string(idx) + "]/contents-lbs");
        if (h.valid()) handles.push_back(std::move(h));
    }
    return handles;
}

/// Measure total fuel directly drainable from a FlightModel's JSBSim tank properties (kg).
inline double measureDrainableFuelKg(sim::FlightModel& model) {
    const auto tanks = discoverFuelTankHandles(model);
    double totalLbs = 0.0;
    for (const auto& h : tanks) {
        const double v = h.get();
        if (std::isfinite(v) && v > 0.0) totalLbs += v;
    }
    return totalLbs * kRefuelKgPerLb;
}

/// Measure total fuel currently stored in a FlightModel's tanks (kg).
inline double measureFlightModelFuelKg(sim::FlightModel& model) {
    const double energyFuel = model.energy().fuelKg;
    if (std::isfinite(energyFuel) && energyFuel >= 0.0) return energyFuel;
    return measureDrainableFuelKg(model);
}

/// Proportionally drain up to `requestedKg` from a tanker's JSBSim fuel tanks down to `reserveFloorKg`,
/// updating JSBSim mass balance and CG via beginMassChange()/endMassChange(). Returns exact kg drained.
inline double drainFlightModelFuelKg(sim::FlightModel& tanker, double requestedKg, double reserveFloorKg) {
    if (!std::isfinite(requestedKg) || !(requestedKg > 0.0)) return 0.0;
    const double floorKg = (std::isfinite(reserveFloorKg) && reserveFloorKg > 0.0) ? reserveFloorKg : 0.0;
    auto tanks = discoverFuelTankHandles(tanker);
    if (tanks.empty()) return 0.0;

    std::vector<double> contentsLbs(tanks.size(), 0.0);
    double totalLbs = 0.0;
    for (std::size_t i = 0; i < tanks.size(); ++i) {
        const double v = tanks[i].get();
        if (std::isfinite(v) && v > 0.0) {
            contentsLbs[i] = v;
            totalLbs += v;
        }
    }
    const double floorLbs = floorKg * kRefuelLbPerKg;
    const double availableLbs = std::max(0.0, totalLbs - floorLbs);
    const double drainLbs = std::min(requestedKg * kRefuelLbPerKg, availableLbs);
    if (!(drainLbs > 0.0) || !(totalLbs > 0.0)) return 0.0;

    tanker.beginMassChange();
    double afterLbs = 0.0;
    for (std::size_t i = 0; i < tanks.size(); ++i) {
        if (!(contentsLbs[i] > 0.0)) continue;
        const double share = drainLbs * (contentsLbs[i] / totalLbs);
        const double updated = std::max(0.0, contentsLbs[i] - share);
        tanks[i].set(updated);
        afterLbs += updated;
    }
    tanker.endMassChange(nullptr, nullptr);
    return std::max(0.0, (totalLbs - afterLbs) * kRefuelKgPerLb);
}

/// Execute one strict mass- and CG-conserving aerial fuel transfer step between tanker and receiver.
/// Drains the exact quantity accepted by `receiver.refuel()` from `tanker` down to `reserveFloorKg`,
/// updating real JSBSim mass balance and CG on both aircraft.
inline FuelTransferResult executeMassConservingFuelTransfer(sim::FlightModel& tanker,
                                                            sim::FlightModel& receiver,
                                                            double rateKgS,
                                                            double reserveFloorKg,
                                                            double dtS) {
    FuelTransferResult res;
    const double floorKg = (std::isfinite(reserveFloorKg) && reserveFloorKg > 0.0) ? reserveFloorKg : 0.0;
    res.tankerFuelBeforeKg = measureFlightModelFuelKg(tanker);
    res.receiverFuelBeforeKg = measureFlightModelFuelKg(receiver);
    res.tankerFuelAfterKg = res.tankerFuelBeforeKg;
    res.receiverFuelAfterKg = res.receiverFuelBeforeKg;

    if (!std::isfinite(rateKgS) || !(rateKgS > 0.0) || !std::isfinite(dtS) || !(dtS > 0.0)) {
        return res;
    }
    if (!std::isfinite(res.tankerFuelBeforeKg)) return res;

    // Enforce strict conservation: bound transferable fuel by BOTH energy().fuelKg and
    // actual drainable JSBSim tank contents so fuel can never be credited without being drained.
    const double drainableFuelKg = measureDrainableFuelKg(tanker);
    const double availableKg = std::max(0.0, std::min(res.tankerFuelBeforeKg, drainableFuelKg) - floorKg);
    if (availableKg <= 1e-6) {
        res.tankerReserveHit = true;
        return res;
    }

    const double desiredKg = rateKgS * dtS;
    const double requestedKg = std::min(desiredKg, availableKg);

    receiver.beginMassChange();
    const double acceptedKg = receiver.refuel(requestedKg);
    receiver.endMassChange(nullptr, nullptr);

    if (acceptedKg > 1e-9) {
        const double drainedKg = drainFlightModelFuelKg(tanker, acceptedKg, floorKg);
        res.transferredKg = drainedKg;
        // Guard against any tank-handle/propulsion discrepancy: never leave unbacked fuel in receiver.
        if (acceptedKg - drainedKg > 1e-4) {
            drainFlightModelFuelKg(receiver, acceptedKg - drainedKg, 0.0);
        }
    }

    res.tankerFuelAfterKg = measureFlightModelFuelKg(tanker);
    res.receiverFuelAfterKg = measureFlightModelFuelKg(receiver);
    res.receiverFull = (requestedKg > 1e-6) && (acceptedKg + 1e-4 < requestedKg);
    res.tankerReserveHit = (res.tankerFuelAfterKg <= floorKg + 1e-2) && (availableKg <= desiredKg + 1e-3);
    return res;
}

/// Compiled linkage entry point provided by WorldRefuelRelay.cpp for fsim_session integration.
FuelTransferResult stepPairFuelTransfer(sim::FlightModel& tanker,
                                        sim::FlightModel& receiver,
                                        double rateKgS,
                                        double reserveFloorKg,
                                        double dtS);

} // namespace fsim::session::refuel_relay
