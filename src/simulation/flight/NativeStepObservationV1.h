#pragma once

// Private tooling seam. Observers read already evaluated native properties;
// they do not replace integration, forces, commands or the public-step result.
// Trusted synchronous tooling only: read-only use is a callback contract, not
// an access-control boundary. Cross-thread observation is not supported.
namespace fsim::sim {
struct ControlInputs;
class JsbsimModel;
struct NativeStepObserverV1 {
    const JsbsimModel* model = nullptr;
    void* context = nullptr;
    void (*observe)(void*, unsigned substep, unsigned substeps) noexcept = nullptr;
    bool allowLazyAeroPreFunctions = false;
};
inline thread_local NativeStepObserverV1 nativeStepObserverV1;

/// Optional direct observed-step seam, independent of FlightModel's primary vtable.
/// Avoids cross-DLL thread-local duplication when callers and JsbsimModel live in
/// different binaries (e.g. static fsim::env + shared fsim::sdk).
class ObservedStepSourceV1 {
public:
    virtual ~ObservedStepSourceV1() = default;
    virtual void stepObservedV1(const ControlInputs& inputs, NativeStepObserverV1 observer) = 0;
};

class ScopedNativeStepObserverV1 {
public:
    explicit ScopedNativeStepObserverV1(NativeStepObserverV1 observer) noexcept
        : previous_(nativeStepObserverV1) { nativeStepObserverV1=observer; }
    ~ScopedNativeStepObserverV1() { nativeStepObserverV1=previous_; }
    ScopedNativeStepObserverV1(const ScopedNativeStepObserverV1&)=delete;
    ScopedNativeStepObserverV1& operator=(const ScopedNativeStepObserverV1&)=delete;
private:
    NativeStepObserverV1 previous_;
};
} // namespace fsim::sim
