#pragma once

// RC-135W COMINT receiver model built on top of the passive ESM / interferometric DF receiver.
//
// Detects, classifies RF band and tactical network type, and produces DF bearings / moving-baseline
// geolocation for active comm_terminal and datalink RF emissions WITHOUT ever inspecting plaintext
// DMS message bytes or exposing referee entity identities.

#include "simulation/mission_systems/Cards.h"
#include "simulation/mission_systems/Model.h"

#include <cstdint>
#include <memory>

namespace fsim::ms::esm {

/// Observed RF band classification for intercepted communications / datalink carriers.
enum class ComintBand : std::uint8_t {
    Unknown = 0,
    Vhf = 1,    ///< 30 - 300 MHz (VHF tactical voice/SINCGARS)
    Uhf = 2,    ///< 300 - 960 MHz (UHF HAVEQUICK / SATCOM)
    LBand = 3,  ///< 960 - 2000 MHz (Link 16 / JTIDS / IFF L-band)
    SBand = 4,  ///< 2 - 4 GHz
    CBand = 5,  ///< 4 - 8 GHz (CDL / C-band wideband links)
    XBand = 6,  ///< 8 - 12 GHz (X-band wideband / directional links)
    KuBand = 7, ///< 12 - 18 GHz (Ku-band directional / MADL / SATCOM)
};

/// Observed tactical network classification derived solely from RF carrier metadata (never plaintext bytes).
enum class ComintNetworkClass : std::uint8_t {
    Unknown = 0,
    VhfVoice = 1,
    UhfTactical = 2,
    Link16Tdma = 3,
    WidebandCdl = 4,
    DirectionalLpi = 5,
};

ComintBand classifyComintBand(double frequencyHz) noexcept;
const char* comintBandName(ComintBand band) noexcept;

ComintNetworkClass classifyComintNetwork(double frequencyHz, double bandwidthHz, double powerW) noexcept;
const char* comintNetworkName(ComintNetworkClass netClass) noexcept;

/// Construct a COMINT-enabled receiver wrapping a base passive ESM receiver.
std::unique_ptr<Model> makeComintReceiver(const Card& card, std::unique_ptr<Model> baseEsm);

} // namespace fsim::ms::esm
