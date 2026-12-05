#include "simulation/runtime/world/WorldRefuelRelay.h"

namespace fsim::session::refuel_relay {

FuelTransferResult stepPairFuelTransfer(sim::FlightModel& tanker,
                                        sim::FlightModel& receiver,
                                        double rateKgS,
                                        double reserveFloorKg,
                                        double dtS) {
    return executeMassConservingFuelTransfer(tanker, receiver, rateKgS, reserveFloorKg, dtS);
}

} // namespace fsim::session::refuel_relay
