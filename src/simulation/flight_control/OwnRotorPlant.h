#pragma once

#include <cstdint>

namespace fsim::control {
struct Performance;
class RotorPosition;
// Native implementation seam, deliberately absent from public SDK headers.
// A trusted control callback receives only its own same-epoch plant bias.
struct OwnRotorPlant {
    double angularAcceleration[3] = {};
    double specificForceBody[3] = {}; ///< shared airframe + declared passive rotor force / native mass, m/s^2
    bool passiveForceIncluded = false;
    bool available = false;
    const Performance* coursePerformance = nullptr;
    double courseBandwidthRadS = 0;
    const RotorPosition* positionController = nullptr;
};
class OwnRotorPlantView {
public:
    virtual ~OwnRotorPlantView() = default;
    virtual bool ownRotorPlantV1(std::uint32_t vehicle,OwnRotorPlant&) const noexcept = 0;
};
struct OwnRotorPlantContext {
    const void* owner = nullptr;
    std::uint32_t vehicle = 0;
    OwnRotorPlant snapshot;
};
inline thread_local OwnRotorPlantContext ownRotorPlantContextV1;
class OwnRotorPlantScope {
public:
    OwnRotorPlantScope(const void* owner,std::uint32_t vehicle,const OwnRotorPlant& snapshot)
        : previous_(ownRotorPlantContextV1) { ownRotorPlantContextV1={owner,vehicle,snapshot}; }
    ~OwnRotorPlantScope() { ownRotorPlantContextV1=previous_; }
    OwnRotorPlantScope(const OwnRotorPlantScope&)=delete;
    OwnRotorPlantScope& operator=(const OwnRotorPlantScope&)=delete;
private:
    OwnRotorPlantContext previous_;
};
}
