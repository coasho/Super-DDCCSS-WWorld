#include "applications/viewer/DemoLink.h"

#include "foundation/core/Log.h"

#include <chrono>
#include <new>
#include <thread>

namespace fsim::app {

DemoLink::DemoLink() = default;

DemoLink::~DemoLink() { stop(); }

std::unique_ptr<DemoLink> DemoLink::launch(const std::filesystem::path& program, std::vector<std::string> arguments,
                                           double timeFactor, bool paused, double timeoutSeconds) {
    const std::uint64_t pid = platform::currentProcessId();
    const std::string world = "demo-" + std::to_string(pid);
    std::unique_ptr<DemoLink> link(new DemoLink());
    // the control block first: the publisher opens it as it starts
    if (!link->controlMemory_.create(ipc::demoControlName(world), sizeof(ipc::DemoControl))) {
        LOG_ERROR("demo") << "cannot create the demo control block '" << ipc::demoControlName(world) << "'";
        return nullptr;
    }
    link->control_ = new (link->controlMemory_.data()) ipc::DemoControl();
    link->control_->timeFactor.store(timeFactor);
    link->control_->paused.store(paused ? 1u : 0u);
    link->control_->version = ipc::kDemoControlVersion;
    link->control_->magic = ipc::kDemoControlMagic;

    arguments.insert(arguments.end(), {"--world", world, "--control", "--parent-pid", std::to_string(pid)});
    if (!std::filesystem::is_regular_file(program) || !link->process_.start(program, arguments)) {
        LOG_ERROR("demo") << "cannot start the demo publisher " << program.string();
        return nullptr;
    }
    LOG_INFO("demo") << "demo publisher started: world '" << world << "'";
    // its world, and its first snapshot (with each vehicle's CG offset in its flight status)
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeoutSeconds);
    while (std::chrono::steady_clock::now() < deadline) {
        int exitCode = 0;
        if (!link->process_.alive(exitCode)) {
            LOG_ERROR("demo") << "the demo publisher exited (code " << exitCode << ") before publishing its world";
            return nullptr;
        }
        if (link->mirror_.valid() || link->mirror_.open(world)) {
            link->mirror_.pollTable();
            if (link->mirror_.pollSnapshot(link->batch_)) {
                link->fresh_ = true;
                return link;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    LOG_ERROR("demo") << "the demo publisher did not publish world '" << world << "' within " << timeoutSeconds << " s";
    return nullptr;
}

std::size_t DemoLink::vehicles() const noexcept { return mirror_.capacity(); }

void DemoLink::cgFromOriginBodyM(std::size_t i, double* out) const {
    const auto& status = mirror_.status();
    for (std::size_t k = 0; k < 3; ++k) out[k] = i < status.size() ? status[i].derived[ipc::kDerivedCgFromOriginM + k] : 0.0;
}

// (release: a step requested after a pause is read with that pause - the publisher reads the count first, acquiring)
void DemoLink::setPaused(bool paused) noexcept { control_->paused.store(paused ? 1u : 0u, std::memory_order_release); }

void DemoLink::setTimeFactor(double factor) noexcept { control_->timeFactor.store(factor, std::memory_order_relaxed); }

void DemoLink::singleStep() noexcept { control_->stepRequests.fetch_add(1, std::memory_order_release); }

std::uint64_t DemoLink::stepsTaken() const noexcept { return control_->stepsTaken.load(std::memory_order_acquire); }

const sim::SnapshotBatch* DemoLink::acquire() noexcept {
    if (mirror_.pollSnapshot(batch_)) fresh_ = true;
    if (!fresh_) return nullptr;
    fresh_ = false;
    batch_.states.resize(vehicles()); // (the mirror's copy has its capacity's slots: the demo's vehicles)
    return &batch_;
}

double DemoLink::throughput() const noexcept { return control_->throughput.load(std::memory_order_relaxed); }

bool DemoLink::stop() noexcept {
    if (control_) control_->quit.store(1, std::memory_order_relaxed);
    const bool exited = process_.finish(5.0);
    if (!exited) {
        LOG_WARN("demo") << "the demo publisher did not stop; ending it";
    }
    return exited;
}

} // namespace fsim::app
