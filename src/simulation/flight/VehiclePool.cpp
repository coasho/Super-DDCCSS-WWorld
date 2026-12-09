#include "simulation/flight/VehiclePool.h"

#include "foundation/core/Log.h"
#include "foundation/platform/Threads.h"

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#if defined(__SSE2__) || defined(_M_X64) || defined(__x86_64__)
#include <immintrin.h>
#endif
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <condition_variable>
#include <mutex>
#endif

namespace fsim::sim {
namespace {
inline void cpuPause() noexcept {
#if defined(__SSE2__) || defined(_M_X64) || defined(__x86_64__)
    _mm_pause();
#endif
}

struct WaitChannel {
#ifdef _WIN32
    SRWLOCK srw;
    CONDITION_VARIABLE cv;

    WaitChannel() noexcept {
        InitializeSRWLock(&srw);
        InitializeConditionVariable(&cv);
    }
    void lock() noexcept { AcquireSRWLockExclusive(&srw); }
    void unlock() noexcept { ReleaseSRWLockExclusive(&srw); }
    void notifyOne() noexcept { WakeConditionVariable(&cv); }
    void wait() noexcept { SleepConditionVariableSRW(&cv, &srw, INFINITE, 0); }
#else
    std::mutex m;
    std::condition_variable cv;

    void lock() { m.lock(); }
    void unlock() { m.unlock(); }
    void notifyOne() { cv.notify_one(); }
    void wait() {
        std::unique_lock<std::mutex> lk(m, std::adopt_lock);
        cv.wait(lk);
        lk.release();
    }
#endif
};

struct alignas(64) HelperSlot {
    WaitChannel ch;
    std::atomic<std::uint64_t> workSeq{0};
    std::atomic<bool> sleeping{false};
};

void observedStep(FlightModel& model,ObservedStepSourceV1* direct,const ControlInputs& input,NativeStepObserverV1 observer) {
    const auto previous=nativeStepObserverV1;
    const bool hasPrimary=observer.model&&observer.observe;
    if(!hasPrimary) {
        if(direct&&previous.model&&previous.observe) {
            ScopedNativeStepObserverV1 suppress({});
            direct->stepObservedV1(input,previous);
            return;
        }
        model.step(input);
        return;
    }
    const bool hasPrevious=previous.model==observer.model&&previous.observe&&
                           (previous.context!=observer.context||previous.observe!=observer.observe);
    struct Fanout {
        NativeStepObserverV1 primary,previous;
        static void observe(void* context,unsigned step,unsigned steps) noexcept {
            const auto& self=*static_cast<Fanout*>(context);
            self.primary.observe(self.primary.context,step,steps);
            const auto& old=self.previous;
            if(old.model==self.primary.model&&old.observe&&
               (old.context!=self.primary.context||old.observe!=self.primary.observe))old.observe(old.context,step,steps);
        }
    } fanout{observer,previous};
    const NativeStepObserverV1 combined=hasPrevious
        ? NativeStepObserverV1{observer.model,&fanout,&Fanout::observe,
            observer.allowLazyAeroPreFunctions && previous.allowLazyAeroPreFunctions}
        : observer;
    if(direct) {
        ScopedNativeStepObserverV1 suppress({});
        direct->stepObservedV1(input,combined);
        return;
    }
    ScopedNativeStepObserverV1 scope(combined);
    model.step(input);
}
} // namespace

struct VehiclePool::Sync {
    std::unique_ptr<HelperSlot[]> helpers;
    std::size_t helperCount = 0;
    alignas(64) std::atomic<std::size_t> nextIndex{0};
    alignas(64) std::atomic<std::size_t> remainingHelpers{0};
    alignas(64) WaitChannel finish;
    std::atomic<bool> callerWaiting{false};
    std::atomic<bool> stopping{false};
    std::uint64_t dispatchSeq = 0;
    const Job* activeJob = nullptr;
    std::size_t activeTotal = 0;
};

VehiclePool::VehiclePool(unsigned workers, bool pinWorkers)
    : workerCount_(workers <= 1 ? 0u : workers), pinWorkers_(pinWorkers) {
    // Calling thread participates directly as worker 0; spawn workerCount_ - 1 helpers.
    const unsigned helperCount = workerCount_ >= 2u ? (workerCount_ - 1u) : 0u;
    if (helperCount > 0u) {
        sync_ = std::make_unique<Sync>();
        sync_->helperCount = helperCount;
        sync_->helpers = std::make_unique<HelperSlot[]>(helperCount);
        threads_.reserve(helperCount);
        for (unsigned i = 0; i < helperCount; ++i) threads_.emplace_back([this, i] { workerLoop(i); });
    }
    LOG_DEBUG("sim") << "vehicle pool: " << (workerCount_ ? workerCount_ : 1u) << " worker(s)";
}

VehiclePool::~VehiclePool() {
    if (sync_) {
        sync_->stopping.store(true, std::memory_order_seq_cst);
        for (std::size_t i = 0; i < sync_->helperCount; ++i) {
            HelperSlot& slot = sync_->helpers[i];
            slot.ch.lock();
            slot.ch.unlock();
            slot.ch.notifyOne();
        }
    }
    for (auto& t : threads_) t.join();
}

std::size_t VehiclePool::add(std::unique_ptr<FlightModel> model) {
    assert(model);
    observedSources_.push_back(dynamic_cast<ObservedStepSourceV1*>(model.get()));
    models_.push_back(std::move(model));
    states_.emplace_back();
    active_.push_back(1);
    return models_.size() - 1;
}

void VehiclePool::runItem(std::size_t i, const Job& job) {
    if (job.task) {
        (*job.task)(i);
        return;
    }
    FlightModel& m = *models_[i];
    ObservedStepSourceV1* direct = observedSources_[i];
    if (!job.refreshOnly && active_[i]) {
        if (preStep_) {
            ControlInputs in = job.inputs[i];
            for (int k = 0; k < job.frameSkip; ++k) {
                preStep_(i, k, m, in);
                observedStep(m,direct,in,nativeObserverFactoryV1_?nativeObserverFactoryV1_(i,k,m):NativeStepObserverV1{});
            }
        } else {
            const ControlInputs& in = job.inputs[i];
            for (int k = 0; k < job.frameSkip; ++k)
                observedStep(m,direct,in,nativeObserverFactoryV1_?nativeObserverFactoryV1_(i,k,m):NativeStepObserverV1{});
        }
    }
    m.state(states_[i]);
}

void VehiclePool::runRange(std::size_t begin, std::size_t end, const Job& job) {
    for (std::size_t i = begin; i < end; ++i) runItem(i, job);
}

void VehiclePool::claimAndRun(const Job& job, std::size_t total) {
    auto& next = sync_->nextIndex;
    for (;;) {
        const std::size_t k = next.fetch_add(1, std::memory_order_relaxed);
        if (k >= total) break;
        const std::size_t i = job.reverseOrder ? (total - 1u - k) : k;
        runItem(i, job);
    }
}

void VehiclePool::dispatch(const Job& job) {
    const std::size_t total = job.task ? job.count : models_.size();
    if (total == 0) return;
    if (!sync_ || total <= 1) {
        runRange(0, total, job);
        return;
    }
    const std::size_t activeHelpers = std::min<std::size_t>(total - 1, sync_->helperCount);
    sync_->activeJob = &job;
    sync_->activeTotal = total;
    sync_->nextIndex.store(0, std::memory_order_relaxed);
    sync_->remainingHelpers.store(activeHelpers, std::memory_order_relaxed);
    sync_->callerWaiting.store(false, std::memory_order_relaxed);
    const std::uint64_t seq = ++sync_->dispatchSeq;

    // Wake only the exact helpers needed for this batch; unused helpers stay parked.
    for (std::size_t i = 0; i < activeHelpers; ++i) {
        HelperSlot& slot = sync_->helpers[i];
        slot.workSeq.store(seq, std::memory_order_seq_cst);
        if (slot.sleeping.load(std::memory_order_seq_cst)) {
            slot.ch.lock();
            slot.ch.unlock();
            slot.ch.notifyOne();
        }
    }

    // Calling thread participates directly as worker 0 (zero wasted core).
    claimAndRun(job, total);

    if (sync_->remainingHelpers.load(std::memory_order_acquire) != 0) {
        for (int spin = 0; spin < 64; ++spin) {
            if (sync_->remainingHelpers.load(std::memory_order_acquire) == 0) break;
            cpuPause();
        }
        if (sync_->remainingHelpers.load(std::memory_order_acquire) != 0) {
            sync_->finish.lock();
            sync_->callerWaiting.store(true, std::memory_order_seq_cst);
            while (sync_->remainingHelpers.load(std::memory_order_seq_cst) != 0) {
                sync_->finish.wait();
            }
            sync_->callerWaiting.store(false, std::memory_order_relaxed);
            sync_->finish.unlock();
        }
    }
}

void VehiclePool::workerLoop(unsigned index) {
    platform::setCurrentThreadName("fsim-sim-" + std::to_string(index));
#ifdef _WIN32
    // Opt physics pool helper threads out of Windows 11 EcoQoS thread power throttling
    // so hybrid P+E schedulers never stall a lockstep barrier on a throttled E-core.
    {
        struct ThreadPowerThrottlingCompat {
            ULONG Version;
            ULONG ControlMask;
            ULONG StateMask;
        };
        using SetThreadInformationFn = BOOL(WINAPI*)(HANDLE, DWORD, LPVOID, DWORD);
        static const auto setThreadInfoFn = []() noexcept -> SetThreadInformationFn {
            if (HMODULE k32 = ::GetModuleHandleW(L"kernel32.dll")) {
                const FARPROC raw = ::GetProcAddress(k32, "SetThreadInformation");
                SetThreadInformationFn fn = nullptr;
                if (raw) {
                    static_assert(sizeof(fn) == sizeof(raw));
                    std::memcpy(&fn, &raw, sizeof(fn));
                }
                return fn;
            }
            return nullptr;
        }();
        if (setThreadInfoFn) {
            ThreadPowerThrottlingCompat st{1u, 0x1u, 0u}; // ThreadPowerThrottling = 1, EXECUTION_SPEED = 0x1
            (void)setThreadInfoFn(::GetCurrentThread(), 1u, &st, sizeof(st));
        }
    }
#endif
    // Prefer spreading workers onto distinct physical cores (P-cores prioritized first via
    // platform::logicalProcessorOfCore, leaving core 0 to the caller). On Windows use soft
    // ideal-processor preference rather than a hard affinity mask so a temporarily occupied
    // core (Viewer / OS / background task) never stalls the lockstep barrier.
    if (pinWorkers_) {
        const unsigned core = platform::logicalProcessorOfCore((1 + index) % platform::physicalCoreCount());
#ifdef _WIN32
        if (core < 64u) SetThreadIdealProcessor(GetCurrentThread(), static_cast<DWORD>(core));
#else
        platform::pinCurrentThreadToCore(core);
#endif
    }

    HelperSlot& slot = sync_->helpers[index];
    std::uint64_t seenSeq = 0;
    bool didWorkRecently = false;
    for (;;) {
        std::uint64_t seq = slot.workSeq.load(std::memory_order_acquire);
        if (seq == seenSeq) {
            if (didWorkRecently) {
                for (int spin = 0; spin < 64; ++spin) {
                    seq = slot.workSeq.load(std::memory_order_acquire);
                    if (seq != seenSeq || sync_->stopping.load(std::memory_order_acquire)) break;
                    cpuPause();
                }
            }
            if (!sync_->stopping.load(std::memory_order_acquire) && seq == seenSeq) {
                didWorkRecently = false;
                slot.ch.lock();
                slot.sleeping.store(true, std::memory_order_seq_cst);
                while (!sync_->stopping.load(std::memory_order_seq_cst) &&
                       slot.workSeq.load(std::memory_order_seq_cst) == seenSeq) {
                    slot.ch.wait();
                }
                slot.sleeping.store(false, std::memory_order_relaxed);
                slot.ch.unlock();
                seq = slot.workSeq.load(std::memory_order_acquire);
            }
        }
        if (sync_->stopping.load(std::memory_order_acquire)) return;
        if (seq == seenSeq) continue;
        seenSeq = seq;

        didWorkRecently = true;
        claimAndRun(*sync_->activeJob, sync_->activeTotal);

        if (sync_->remainingHelpers.fetch_sub(1, std::memory_order_seq_cst) == 1) {
            if (sync_->callerWaiting.load(std::memory_order_seq_cst)) {
                sync_->finish.lock();
                sync_->finish.unlock();
                sync_->finish.notifyOne();
            }
        }
    }
}

void VehiclePool::step(Span<const ControlInputs> inputs, int frameSkip) {
    assert(inputs.size() == models_.size());
    assert(frameSkip >= 1);
    ScopedTimer timer(stepTiming_);
    Job job;
    job.inputs = inputs;
    job.frameSkip = frameSkip;
    // Weapons (higher substep counts) sit at higher slot indices after aircraft;
    // dispatching descending starts heavy vehicles first on distinct workers.
    job.reverseOrder = true;
    dispatch(job);
}

void VehiclePool::forEach(std::size_t count, const std::function<void(std::size_t)>& task) {
    if (count == 0) return;
    Job job;
    job.task = &task;
    job.count = count;
    if (workerCount_ <= 1 || count == 1) { // (one: no handoff)
        runRange(0, count, job);
        return;
    }
    dispatch(job);
}

void VehiclePool::refreshStates() {
    Job job;
    job.refreshOnly = true;
    dispatch(job);
}

} // namespace fsim::sim
