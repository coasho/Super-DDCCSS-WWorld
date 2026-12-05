#pragma once

// Aerial refueling tanker payload model (KC-135R flying boom, KC-46A boom + centerline drogue).
//
// Implements the physical 3-D tanker-tail contact-box geometry, relative-velocity and heading
// checks, and the Stowed -> Deploying -> Ready -> Contact -> Breakaway state machine.
// Actual JSBSim mass- and CG-conserving fuel transfer is executed by WorldRefuelRelay using
// the tanker's RefuelTransferDemand and reported back via recordRefuelTransfer().

#include "fsim/RefuelV1.h"
#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/Model.h"

#include <memory>

namespace fsim::ms::refuel {

/// Extract physical aerial refueling envelope parameters from a Family::Refuel payload card.
RefuelEnvelopeV1 envelopeOf(const Card& card) noexcept;

/// Evaluate 3-D tanker-tail contact-box geometry, relative velocity, and heading alignment.
/// `receptacleFwdM` places the receiver receptacle/probe forward of the receiver CG along body +x.
RefuelGeometryEvalV1 evaluateRefuelContact(const RefuelEnvelopeV1& envelope,
                                           RefuelMethodV1 method,
                                           const sim::VehicleState& tanker,
                                           const sim::VehicleState& receiver,
                                           double receptacleFwdM = 2.0) noexcept;

/// Construct an AerialRefuelModel for a Family::Refuel payload card (nullptr if not Family::Refuel).
std::unique_ptr<Model> makeAerialRefuel(const Card& card, std::uint16_t count);

} // namespace fsim::ms::refuel
