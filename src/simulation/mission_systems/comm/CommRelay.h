#pragma once

// Airborne tactical data-link relay payload model (E-3G, E-7A, RQ-4B).
//
// Evaluates local in-band RF noise jamming (failing closed when jammed or disabled)
// and exposes CommRelayParams to DMS for physical 2-hop RF relay across Earth-horizon
// and terrain masking.

#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/Model.h"

#include <memory>

namespace fsim::ms::comm_payload {

/// Construct a CommRelayModel for a Family::CommRelay payload card (nullptr otherwise).
std::unique_ptr<Model> makeCommRelay(const Card& card, std::uint16_t count);

} // namespace fsim::ms::comm_payload
