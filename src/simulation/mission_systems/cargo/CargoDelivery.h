#pragma once

// Tactical cargo airdrop & ramp delivery model for C-130J and C-17A.
//
// Enforces aft cargo ramp state transitions (Closed -> Opening -> Dropping -> Complete)
// and safe airdrop altitude/airspeed envelopes, then emits real CargoDropRequest items
// executed through Host/World store release so JSBSim sheds exact pallet/CDS bundle mass
// and spawns physical falling cargo entities (jsbsim:cdsa22 / jsbsim:463lpallet).

#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/Model.h"

#include <cstdint>
#include <memory>

namespace fsim::ms::cargo {

/// Aft cargo ramp / airdrop state machine.
enum class CargoRampState : std::uint8_t {
    Closed = 0,
    Opening = 1,
    Dropping = 2,
    Complete = 3,
};

/// Construct a CargoDeliveryModel for a Family::CargoDelivery payload card (nullptr otherwise).
std::unique_ptr<Model> makeCargoDelivery(const Card& card, std::uint16_t count);

} // namespace fsim::ms::cargo
