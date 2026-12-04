#pragma once

#include "simulation/mission_systems/components/Profile.h"
#include "simulation/mission_systems/components/interfaces/ThermalSeekerExecutionV1.h"
#include "simulation/mission_systems/components/interfaces/RadioSeekerExecutionV1.h"
#include "simulation/mission_systems/components/interfaces/ThermalDualBandSeekerExecutionV1.h"
#include "simulation/mission_systems/components/interfaces/ThermalReticleSeekerExecutionV1.h"

#include <optional>
#include <string>

namespace fsim::ms::components {

enum class PhysicalReceiverKind { Scalar = 0, Quadrant = 1, Image = 2, Radio = 3 };

struct ReceiverScenePolicy {
    double lowUm = 0, highUm = 0, extinctionPerM = 0;
    double skyTemperatureK = 0, groundTemperatureK = 0, bodyEmissivity = 0, skinRecoveryFactor = 0;
    double engineHeatFraction = 0, exhaustEmissivity = 0, exhaustAreaScale = 0;
    double flareTemperatureK = 0, flareEmissivity = 0, flareInitialRadiusM = 0, flareExpansionMs = 0, flareCoolingS = 0;
    double groundSigma0Land = 0, groundSigma0Sea = 0, groundGrazingExponent = 0, groundRangeM = 0;
    unsigned groundRangeBands = 0, groundAzimuthSamples = 0;
};

struct ReticleReceiverConfiguration {
    ThermalReticleConfigV1 policy;
    ReceiverScenePolicy scene;
};

/// Unified physical-receiver configuration parsed from a seeker descriptor.
/// A reticle receiver keeps kind == Scalar and populates `reticle`; a dual-band
/// thermal receiver sets kind == Image and populates `dual` + `secondBandScene`.
struct ReceiverConfiguration {
    PhysicalReceiverKind kind = PhysicalReceiverKind::Scalar;
    ThermalImageConfigV1 thermal;
    RadioReceiverConfigV1 radio;
    ReceiverScenePolicy scene;
    std::optional<ThermalDualBandConfigV1> dual;
    std::optional<ReceiverScenePolicy> secondBandScene;
    std::optional<ReticleReceiverConfiguration> reticle;

    bool hasPhysicalModel() const noexcept {
        return reticle.has_value() || dual.has_value() || kind != PhysicalReceiverKind::Scalar;
    }
    bool isThermal() const noexcept {
        return reticle.has_value() || kind == PhysicalReceiverKind::Image || kind == PhysicalReceiverKind::Quadrant;
    }
    bool isDualThermal() const noexcept {
        return dual.has_value() && secondBandScene.has_value();
    }
    bool isRadio() const noexcept {
        return kind == PhysicalReceiverKind::Radio;
    }
    const ReceiverScenePolicy& primaryScene() const noexcept {
        return reticle ? reticle->scene : scene;
    }
};

/// Atomic extension admission and exact legacy-descriptor normalization.
/// Absence of `receiver_model` leaves retained descriptor fields untouched.
/// Unknown roles/bindings remain for strict seeker admission to reject.
bool parseReceiverConfiguration(const DescriptorV1& descriptor, DescriptorV1& scalar,
                                ReceiverConfiguration& output, std::string& error);

} // namespace fsim::ms::components
