#include "JsbsimDuctedRocketPropulsion.h"
#include <cmath>
#include <utility>

namespace fsim::ms::components {
JsbsimDuctedRocketPropulsion::JsbsimDuctedRocketPropulsion(std::string model)
    : NativePlantBindingV1(std::move(model)) {}
bool JsbsimDuctedRocketPropulsion::acceptsEngineCount(unsigned count) const noexcept { return count == 2; }
bool JsbsimDuctedRocketPropulsion::burning(double thrust) const noexcept { return std::isfinite(thrust) && thrust > .1; }
} // namespace fsim::ms::components
