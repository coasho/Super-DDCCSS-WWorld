#pragma once
#include "simulation/mission_systems/components/interfaces/PropulsionProviderV1.h"
#include "simulation/mission_systems/components/support/NativePlantBindingV1.h"

namespace fsim::ms::components {
class JsbsimDuctedRocketPropulsion final : public NativePlantBindingV1<PropulsionProviderV1> {
public:
    explicit JsbsimDuctedRocketPropulsion(std::string model);
    bool acceptsEngineCount(unsigned count) const noexcept override;
    bool burning(double nativeThrustN) const noexcept override;
};
} // namespace fsim::ms::components
