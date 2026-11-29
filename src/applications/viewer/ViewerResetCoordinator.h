#pragma once

// Observer / Mediator pattern: single authoritative reset entrypoint for every
// stateful viewer subsystem (visuals, airflow, vapour, trails, flow volumes,
// debris, GPU particles, tactical overlays, camera director, HUD builder, GUI).
//
// Any session boundary (replay seek, replay loop, live world attach, live world
// replacement, live world detach) triggers ViewerResetCoordinator::resetAll(),
// making it structurally impossible for one mode or transition path to forget
// resetting a subsystem and leak stale trails, labels, or camera state.

#include "applications/viewer/SessionSnapshot.h"

#include <cstddef>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace fsim::app {

class ViewerResetCoordinator {
public:
    using ResetFn = std::function<void(SessionResetReason)>;

    void registerParticipant(std::string name, ResetFn callback) {
        if (!callback) return;
        participants_.push_back(Participant{std::move(name), std::move(callback)});
    }

    void resetAll(SessionResetReason reason) {
        if (reason == SessionResetReason::None) return;
        lastReason_ = reason;
        ++resetCount_;
        for (const auto& p : participants_) {
            p.callback(reason);
        }
    }

    std::size_t participantCount() const noexcept { return participants_.size(); }
    std::size_t resetCount() const noexcept { return resetCount_; }
    SessionResetReason lastReason() const noexcept { return lastReason_; }

private:
    struct Participant {
        std::string name;
        ResetFn callback;
    };

    std::vector<Participant> participants_;
    std::size_t resetCount_ = 0;
    SessionResetReason lastReason_ = SessionResetReason::None;
};

} // namespace fsim::app
