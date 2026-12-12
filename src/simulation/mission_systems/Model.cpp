#include "simulation/mission_systems/Model.h"

#include "simulation/mission_systems/cargo/CargoDelivery.h"
#include "simulation/mission_systems/comm/CommRelay.h"
#include "simulation/mission_systems/comm/CommTerminal.h"
#include "simulation/mission_systems/ea/Dircm.h"
#include "simulation/mission_systems/ea/Jammer.h"
#include "simulation/mission_systems/esm/Receiver.h"
#include "simulation/mission_systems/ground_map/GroundMapRadar.h"
#include "simulation/mission_systems/gun/Gun.h"
#include "simulation/mission_systems/optical/OpticalSensor.h"
#include "simulation/mission_systems/pnt/PntReceiver.h"
#include "simulation/mission_systems/refuel/AerialRefuel.h"
#include "simulation/mission_systems/sar/SarRadar.h"
#include "simulation/mission_systems/smti/SmtiRadar.h"
#include "simulation/mission_systems/weather/WeatherRadar.h"

namespace fsim::ms {

double Emission::gainTowardsDbi(const double placeEcef[3]) const noexcept {
    if (!state) return sidelobeDbi;
    if (peakGainDbi == sidelobeDbi) return sidelobeDbi;
    if (allRound && mode != EmitterMode::Jammer &&
        elevationCentreRad - elevationHalfWidthRad <= -0.5 * geom::kPi &&
        elevationCentreRad + elevationHalfWidthRad >= 0.5 * geom::kPi) {
        const double dx = placeEcef[0] - state->positionEcef[0];
        const double dy = placeEcef[1] - state->positionEcef[1];
        const double dz = placeEcef[2] - state->positionEcef[2];
        return (dx * dx + dy * dy + dz * dz > 0.0) ? peakGainDbi : sidelobeDbi;
    }
    double los[3], body[3];
    if (!(geom::lineOfSight(*state, placeEcef, los) > 0.0)) return sidelobeDbi;
    geom::toBody(*state, los, body);
    const double elevation = std::atan2(-body[2], std::hypot(body[0], body[1]));
    if (std::fabs(elevation - elevationCentreRad) > elevationHalfWidthRad) return sidelobeDbi;
    if (allRound) {
        // Airborne omnidirectional ECM blade/dipole antenna zenith/nadir cone-of-silence roll-off
        // above |el| > 55 deg (fuselage/wing masking & dipole cos^2(theta) pattern; Adamy/Schleher).
        if (mode == EmitterMode::Jammer) {
            constexpr double kPoleStartRad = 55.0 * geom::kPi / 180.0;
            constexpr double kCosPoleStart = 0.57357643635104609611; // cos(55 deg)
            const double absEl = std::fabs(elevation);
            if (absEl > kPoleStartRad) {
                const double cosRatio = std::max(1e-4, std::cos(absEl) / kCosPoleStart);
                return std::max(sidelobeDbi, peakGainDbi + 20.0 * std::log10(cosRatio));
            }
        }
        return peakGainDbi;
    }
    const double azimuth = std::atan2(body[1], body[0]);
    return std::fabs(std::remainder(azimuth - azimuthCentreRad, 2.0 * geom::kPi)) <= azimuthHalfWidthRad ? peakGainDbi : sidelobeDbi;
}

std::unique_ptr<Model> makeModel(const Card& card, std::uint16_t count) {
    switch (card.family) {
    case Family::Esm: return esm::makeReceiver(card);
    case Family::ElectronicAttack:
        if (auto jammer = ea::makeJammer(card, count)) return jammer;
        return ea::makeDircm(card, count);
    case Family::PassiveOptical: return optical::makeOpticalSensor(card, count);
    case Family::WeatherRadar: return weather::makeWeatherRadar(card, count);
    case Family::Sar: return sar::makeSarRadar(card, count);
    case Family::Smti: return smti::makeSmtiRadar(card, count);
    case Family::Pnt: return pnt::makePntReceiver(card, count);
    case Family::CommTerminal: return comm_payload::makeCommTerminal(card, count);
    case Family::GroundMapRadar: return ground_map::makeGroundMapRadar(card, count);
    case Family::Gun: return gun::makeGun(card, count);
    case Family::Refuel: return refuel::makeAerialRefuel(card, count);
    case Family::CommRelay: return comm_payload::makeCommRelay(card, count);
    case Family::CargoDelivery: return cargo::makeCargoDelivery(card, count);
    default: return nullptr; // (store stations, air radars handled separately)
    }
}

} // namespace fsim::ms
