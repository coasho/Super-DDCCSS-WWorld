#include "simulation/mission_systems/refuel/AerialRefuel.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace fsim::ms::refuel {

namespace {

constexpr double kDegToRad = geom::kPi / 180.0;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

bool methodSupported(const RefuelEnvelopeV1& env, RefuelMethodV1 method) noexcept {
    switch (method) {
    case RefuelMethodV1::FlyingBoom:
        return env.maxBoomRateKgS > 0.0 &&
               (env.method == RefuelMethodV1::FlyingBoom || env.method == RefuelMethodV1::BoomAndDrogue);
    case RefuelMethodV1::ProbeAndDrogue:
        return env.maxDrogueRateKgS > 0.0 &&
               (env.method == RefuelMethodV1::ProbeAndDrogue || env.method == RefuelMethodV1::BoomAndDrogue);
    case RefuelMethodV1::BoomAndDrogue:
    case RefuelMethodV1::Count:
        return false;
    }
    return false;
}

double maxRateForMethod(const RefuelEnvelopeV1& env, RefuelMethodV1 method) noexcept {
    if (method == RefuelMethodV1::ProbeAndDrogue) return env.maxDrogueRateKgS;
    return env.maxBoomRateKgS;
}

class AerialRefuelModel final : public Model {
public:
    explicit AerialRefuelModel(const Card& card)
        : env_(envelopeOf(card)),
          reserveFuelKg_(env_.reserveFuelKg) {
        activeMethod_ = methodSupported(env_, RefuelMethodV1::FlyingBoom)
                            ? RefuelMethodV1::FlyingBoom
                            : RefuelMethodV1::ProbeAndDrogue;
        commandedRateKgS_ = maxRateForMethod(env_, activeMethod_);
    }

    Reason begin(const PayloadTask& task, double now) override {
        if (task.kind != TaskKind::Refuel) return Reason::NotSupported;
        if (task.rounds < 0 || task.rounds > 2) return Reason::InvalidParameter;
        const auto action = static_cast<RefuelActionV1>(task.rounds);

        if (action == RefuelActionV1::Stow) {
            if (state_ == RefuelStateV1::Contact) {
                lastBreakaway_ = RefuelBreakawayReasonV1::Commanded;
            }
            disconnect();
            state_ = RefuelStateV1::Stowed;
            selfEnded_ = true;
            finished_ = Reason::GoalReached;
            return Reason::None;
        }

        if (action == RefuelActionV1::Breakaway) {
            disconnect();
            state_ = RefuelStateV1::Breakaway;
            lastBreakaway_ = RefuelBreakawayReasonV1::Commanded;
            breakawayUntil_ = now + env_.breakawayCooldownS;
            selfEnded_ = true;
            finished_ = Reason::GoalReached;
            return Reason::None;
        }

        // Action == Deploy
        if (task.chaff < 0 || task.chaff > 1) return Reason::InvalidParameter;
        const RefuelMethodV1 requestedMethod =
            (task.chaff == 1) ? RefuelMethodV1::ProbeAndDrogue : RefuelMethodV1::FlyingBoom;
        if (!methodSupported(env_, requestedMethod)) return Reason::NotSupported;

        if (std::isfinite(task.rangeScaleM)) {
            if (task.rangeScaleM < 0.0) return Reason::InvalidParameter;
            reserveFuelKg_ = task.rangeScaleM;
        } else {
            reserveFuelKg_ = env_.reserveFuelKg;
        }

        const double maxRate = maxRateForMethod(env_, requestedMethod);
        if (std::isfinite(task.resolutionM)) {
            if (!(task.resolutionM > 0.0)) return Reason::InvalidParameter;
            commandedRateKgS_ = std::min(maxRate, task.resolutionM);
        } else {
            commandedRateKgS_ = maxRate;
        }

        selfEnded_ = false;
        finished_ = Reason::None;
        if (requestedMethod != activeMethod_ && state_ == RefuelStateV1::Contact) {
            disconnect();
            state_ = RefuelStateV1::Deploying;
            deployReadyAt_ = now + env_.deployTimeS;
        }
        activeMethod_ = requestedMethod;
        if (state_ == RefuelStateV1::Stowed) {
            state_ = RefuelStateV1::Deploying;
            deployReadyAt_ = now + env_.deployTimeS;
            if (env_.deployTimeS <= 0.0) state_ = RefuelStateV1::Ready;
        } else if (state_ == RefuelStateV1::Breakaway && now + 1e-9 >= breakawayUntil_) {
            state_ = RefuelStateV1::Ready;
        }
        return Reason::None;
    }

    void stop(double now) override {
        (void)now;
        if (selfEnded_) {
            selfEnded_ = false;
            return;
        }
        if (state_ == RefuelStateV1::Contact) {
            lastBreakaway_ = RefuelBreakawayReasonV1::Commanded;
        }
        disconnect();
        state_ = RefuelStateV1::Stowed;
        finished_ = Reason::None;
    }

    void idle(double now) override {
        (void)now;
        if (state_ == RefuelStateV1::Contact) {
            lastBreakaway_ = RefuelBreakawayReasonV1::PayloadStopped;
        }
        disconnect();
        state_ = RefuelStateV1::Stowed;
        selfEnded_ = false;
        finished_ = Reason::None;
    }

    Reason finished() const override { return finished_; }

    double percent() const override {
        if (state_ == RefuelStateV1::Stowed) return 0.0;
        if (state_ == RefuelStateV1::Deploying) return deployProgressPct_;
        if (state_ == RefuelStateV1::Ready || state_ == RefuelStateV1::Contact) return 100.0;
        return kNan;
    }

    void step(double now, const sim::VehicleState& own, const Scene& scene, Rng& rng) override {
        (void)rng;
        demand_ = {};
        if (own.crashed || own.diverged) {
            if (state_ == RefuelStateV1::Contact) lastBreakaway_ = RefuelBreakawayReasonV1::PayloadStopped;
            disconnect();
            state_ = RefuelStateV1::Stowed;
            return;
        }

        if (state_ == RefuelStateV1::Deploying) {
            if (env_.deployTimeS > 0.0) {
                const double remaining = std::max(0.0, deployReadyAt_ - now);
                deployProgressPct_ = std::clamp(100.0 * (1.0 - remaining / env_.deployTimeS), 0.0, 100.0);
            } else {
                deployProgressPct_ = 100.0;
            }
            if (now + 1e-9 >= deployReadyAt_) {
                state_ = RefuelStateV1::Ready;
                deployProgressPct_ = 100.0;
            }
        } else if (state_ == RefuelStateV1::Breakaway) {
            if (now + 1e-9 >= breakawayUntil_) {
                state_ = RefuelStateV1::Ready;
            }
        }

        if (state_ != RefuelStateV1::Ready && state_ != RefuelStateV1::Contact) {
            lastEval_ = {};
            actualRateKgS_ = 0.0;
            return;
        }

        std::uint32_t ids[256];
        const sim::VehicleState* states[256];
        const std::size_t n = scene.targets(ids, states, 256);

        if (state_ == RefuelStateV1::Contact) {
            const sim::VehicleState* connectedState = nullptr;
            for (std::size_t i = 0; i < n; ++i) {
                if (ids[i] == connectedReceiver_) {
                    connectedState = states[i];
                    break;
                }
            }
            if (!connectedState || connectedState->crashed || connectedState->diverged ||
                scene.role(connectedReceiver_) != Role::Aircraft) {
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                return;
            }
            const RefuelGeometryEvalV1 eval = evaluateRefuelContact(env_, activeMethod_, own, *connectedState);
            lastEval_ = eval;
            if (!eval.inContactBox) {
                triggerBreakaway(RefuelBreakawayReasonV1::OutOfEnvelope, now);
                return;
            }
            if (!eval.velocityOk) {
                triggerBreakaway(RefuelBreakawayReasonV1::ExcessRelativeVelocity, now);
                return;
            }
            if (!eval.headingOk) {
                triggerBreakaway(RefuelBreakawayReasonV1::HeadingMismatch, now);
                return;
            }
            demand_.active = true;
            demand_.receiver = connectedReceiver_;
            demand_.rateKgS = commandedRateKgS_;
            demand_.reserveFuelKg = reserveFuelKg_;
            return;
        }

        // State == Ready: find closest valid receiver inside contact box with safe velocity & heading.
        std::uint32_t bestId = 0;
        RefuelGeometryEvalV1 bestEval{};
        double bestDistM = std::numeric_limits<double>::infinity();
        RefuelGeometryEvalV1 nearestEval{};
        double nearestDistM = 60.0;

        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t id = ids[i];
            const sim::VehicleState* st = states[i];
            if (!st || id >= kDecoyIds || st->crashed || st->diverged) continue;
            if (scene.role(id) != Role::Aircraft) continue;
            const RefuelGeometryEvalV1 eval = evaluateRefuelContact(env_, activeMethod_, own, *st);
            if (std::isfinite(eval.boomLengthM) && eval.boomLengthM < nearestDistM) {
                nearestDistM = eval.boomLengthM;
                nearestEval = eval;
            }
            if (eval.inContactBox && eval.velocityOk && eval.headingOk && std::isfinite(eval.boomLengthM)) {
                if (eval.boomLengthM < bestDistM || (eval.boomLengthM == bestDistM && id < bestId)) {
                    bestDistM = eval.boomLengthM;
                    bestId = id;
                    bestEval = eval;
                }
            }
        }

        if (bestId != 0) {
            state_ = RefuelStateV1::Contact;
            connectedReceiver_ = bestId;
            lastEval_ = bestEval;
            lastBreakaway_ = RefuelBreakawayReasonV1::None;
            demand_.active = true;
            demand_.receiver = connectedReceiver_;
            demand_.rateKgS = commandedRateKgS_;
            demand_.reserveFuelKg = reserveFuelKg_;
        } else {
            lastEval_ = nearestEval;
            actualRateKgS_ = 0.0;
        }
    }

    bool refuelTransferDemand(RefuelTransferDemand& out) const override {
        if (!demand_.active || state_ != RefuelStateV1::Contact) return false;
        out = demand_;
        return true;
    }

    void recordRefuelTransfer(const RefuelTransferOutcome& outcome, double now) override {
        if (std::isfinite(outcome.tankerFuelRemainingKg)) {
            tankerFuelKg_ = outcome.tankerFuelRemainingKg;
        }
        if (outcome.transferredKg > 0.0 && std::isfinite(outcome.transferredKg)) {
            totalTransferredKg_ += outcome.transferredKg;
            actualRateKgS_ = (outcome.dtS > 0.0) ? (outcome.transferredKg / outcome.dtS) : 0.0;
        } else {
            actualRateKgS_ = 0.0;
        }
        if (outcome.tankerReserveHit) {
            triggerBreakaway(RefuelBreakawayReasonV1::TankerReserveReached, now);
        } else if (outcome.receiverFull) {
            triggerBreakaway(RefuelBreakawayReasonV1::ReceiverFull, now);
        }
    }

    void report(std::vector<PayloadValue>& out) const override {
        // Strictly Agent-safe telemetry: zero referee entity IDs or external truth.
        out.push_back({"state", static_cast<double>(state_), "enum"});
        out.push_back({"method", static_cast<double>(activeMethod_), "enum"});
        out.push_back({"receiver_in_box", lastEval_.inContactBox ? 1.0 : 0.0, "1"});
        out.push_back({"commanded_rate_kg_s", commandedRateKgS_, "kg/s"});
        out.push_back({"actual_transfer_rate_kg_s", actualRateKgS_, "kg/s"});
        out.push_back({"total_transferred_kg", totalTransferredKg_, "kg"});
        out.push_back({"boom_length_m", lastEval_.boomLengthM, "m"});
        out.push_back({"boom_az_rad", lastEval_.boomAzRad, "rad"});
        out.push_back({"boom_el_rad", lastEval_.boomElRad, "rad"});
        out.push_back({"relative_speed_ms", lastEval_.relativeSpeedMs, "m/s"});
        out.push_back({"reserve_fuel_kg", reserveFuelKg_, "kg"});
        out.push_back({"tanker_fuel_kg", tankerFuelKg_, "kg"});
        out.push_back({"last_breakaway", static_cast<double>(lastBreakaway_), "enum"});
    }

private:
    void disconnect() noexcept {
        connectedReceiver_ = 0;
        demand_ = {};
        actualRateKgS_ = 0.0;
    }

    void triggerBreakaway(RefuelBreakawayReasonV1 reason, double now) noexcept {
        disconnect();
        state_ = RefuelStateV1::Breakaway;
        lastBreakaway_ = reason;
        breakawayUntil_ = now + env_.breakawayCooldownS;
    }

    RefuelEnvelopeV1 env_;
    RefuelStateV1 state_ = RefuelStateV1::Stowed;
    RefuelMethodV1 activeMethod_ = RefuelMethodV1::FlyingBoom;
    RefuelBreakawayReasonV1 lastBreakaway_ = RefuelBreakawayReasonV1::None;
    double reserveFuelKg_ = 12000.0;
    double commandedRateKgS_ = 50.0;
    double actualRateKgS_ = 0.0;
    double totalTransferredKg_ = 0.0;
    double tankerFuelKg_ = kNan;
    double deployReadyAt_ = 0.0;
    double deployProgressPct_ = 0.0;
    double breakawayUntil_ = 0.0;
    std::uint32_t connectedReceiver_ = 0;
    RefuelGeometryEvalV1 lastEval_{};
    RefuelTransferDemand demand_{};
    Reason finished_ = Reason::None;
    bool selfEnded_ = false;
};

} // namespace

RefuelEnvelopeV1 envelopeOf(const Card& card) noexcept {
    RefuelEnvelopeV1 e;
    const int methodInt = static_cast<int>(std::lround(card.value("method", 0.0)));
    if (methodInt == 1) e.method = RefuelMethodV1::ProbeAndDrogue;
    else if (methodInt == 2) e.method = RefuelMethodV1::BoomAndDrogue;
    else e.method = RefuelMethodV1::FlyingBoom;

    e.pivotBodyM[0] = card.value("boom_pivot_x_m", -18.5);
    e.pivotBodyM[1] = card.value("boom_pivot_y_m", 0.0);
    e.pivotBodyM[2] = card.value("boom_pivot_z_m", 1.6);
    e.boomMinLengthM = std::max(1.0, card.value("boom_min_length_m", 8.5));
    e.boomMaxLengthM = std::max(e.boomMinLengthM + 0.5, card.value("boom_max_length_m", 14.3));
    e.boomAzLimitRad = std::clamp(card.value("boom_azimuth_limit_deg", 30.0), 1.0, 89.0) * kDegToRad;
    e.boomElMinRad = std::clamp(card.value("boom_elevation_min_deg", -40.0), -85.0, 0.0) * kDegToRad;
    e.boomElMaxRad = std::clamp(card.value("boom_elevation_max_deg", -20.0), e.boomElMinRad / kDegToRad, 0.0) * kDegToRad;
    e.drogueHoseLengthM = std::max(3.0, card.value("drogue_hose_length_m", 15.2));
    e.drogueDropZBodyM = card.value("drogue_drop_z_m", 3.2);
    e.drogueBoxHalfM[0] = std::max(0.5, card.value("drogue_box_x_m", 2.5));
    e.drogueBoxHalfM[1] = std::max(0.5, card.value("drogue_box_y_m", 2.2));
    e.drogueBoxHalfM[2] = std::max(0.5, card.value("drogue_box_z_m", 2.0));
    e.maxRelativeSpeedMs = std::max(0.1, card.value("max_relative_speed_ms", 1.5));
    e.minHeadingCos = std::cos(std::clamp(card.value("max_heading_mismatch_deg", 20.0), 1.0, 85.0) * kDegToRad);
    e.maxBoomRateKgS = std::max(0.0, card.value("max_transfer_rate_kg_s", 50.0));
    e.maxDrogueRateKgS = std::max(0.0, card.value("drogue_transfer_rate_kg_s", 0.0));
    e.deployTimeS = std::max(0.0, card.value("deploy_time_s", 5.0));
    e.breakawayCooldownS = std::max(0.0, card.value("breakaway_cooldown_s", 4.0));
    e.reserveFuelKg = std::max(0.0, card.value("reserve_fuel_kg", 12000.0));
    return e;
}

RefuelGeometryEvalV1 evaluateRefuelContact(const RefuelEnvelopeV1& envelope,
                                           RefuelMethodV1 method,
                                           const sim::VehicleState& tanker,
                                           const sim::VehicleState& receiver,
                                           double receptacleFwdM) noexcept {
    RefuelGeometryEvalV1 out;

    double pivotEcefOffset[3]{};
    geom::toEcef(tanker, envelope.pivotBodyM, pivotEcefOffset);
    const double pivotEcef[3] = {
        tanker.positionEcef[0] + pivotEcefOffset[0],
        tanker.positionEcef[1] + pivotEcefOffset[1],
        tanker.positionEcef[2] + pivotEcefOffset[2]};

    const double recBody[3] = {receptacleFwdM, 0.0, 0.0};
    double recEcefOffset[3]{};
    geom::toEcef(receiver, recBody, recEcefOffset);
    const double recEcef[3] = {
        receiver.positionEcef[0] + recEcefOffset[0],
        receiver.positionEcef[1] + recEcefOffset[1],
        receiver.positionEcef[2] + recEcefOffset[2]};

    const double deltaEcef[3] = {
        recEcef[0] - pivotEcef[0],
        recEcef[1] - pivotEcef[1],
        recEcef[2] - pivotEcef[2]};
    double deltaBody[3]{};
    geom::toBody(tanker, deltaEcef, deltaBody);

    const double aft = -deltaBody[0];
    const double right = deltaBody[1];
    const double down = deltaBody[2];
    const double lengthM = std::sqrt(aft * aft + right * right + down * down);
    const double azRad = std::atan2(right, aft);
    const double elRad = std::atan2(-down, std::hypot(aft, right));

    out.boomLengthM = lengthM;
    out.boomAzRad = azRad;
    out.boomElRad = elRad;

    if (method == RefuelMethodV1::ProbeAndDrogue) {
        const double dx = deltaBody[0] - (-envelope.drogueHoseLengthM);
        const double dy = deltaBody[1];
        const double dz = deltaBody[2] - envelope.drogueDropZBodyM;
        out.inContactBox = (aft > 1.0) &&
                           std::fabs(dx) <= envelope.drogueBoxHalfM[0] &&
                           std::fabs(dy) <= envelope.drogueBoxHalfM[1] &&
                           std::fabs(dz) <= envelope.drogueBoxHalfM[2];
    } else {
        out.inContactBox = (aft > 0.0) &&
                           lengthM >= envelope.boomMinLengthM &&
                           lengthM <= envelope.boomMaxLengthM &&
                           std::fabs(azRad) <= envelope.boomAzLimitRad &&
                           elRad >= envelope.boomElMinRad &&
                           elRad <= envelope.boomElMaxRad;
    }

    double vTanker[3]{}, vReceiver[3]{};
    geom::velocityEcef(tanker, vTanker);
    geom::velocityEcef(receiver, vReceiver);
    const double dv[3] = {vReceiver[0] - vTanker[0], vReceiver[1] - vTanker[1], vReceiver[2] - vTanker[2]};
    out.relativeSpeedMs = geom::norm3(dv);
    out.velocityOk = std::isfinite(out.relativeSpeedMs) && out.relativeSpeedMs <= envelope.maxRelativeSpeedMs;

    const double fwdBody[3] = {1.0, 0.0, 0.0};
    double fwdTanker[3]{}, fwdReceiver[3]{};
    geom::toEcef(tanker, fwdBody, fwdTanker);
    geom::toEcef(receiver, fwdBody, fwdReceiver);
    out.headingCos = geom::dot3(fwdTanker, fwdReceiver);
    out.headingOk = std::isfinite(out.headingCos) && out.headingCos >= envelope.minHeadingCos;

    return out;
}

std::unique_ptr<Model> makeAerialRefuel(const Card& card, std::uint16_t count) {
    (void)count;
    if (card.family != Family::Refuel) return nullptr;
    return std::make_unique<AerialRefuelModel>(card);
}

} // namespace fsim::ms::refuel
