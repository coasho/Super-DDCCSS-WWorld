#include "visualization/render/GpuTimer.h"

#include <algorithm>
#include <cstdio>

namespace fsim::render {

struct GpuTimer::State : public vsg::Inherit<vsg::Object, GpuTimer::State> {
    std::array<vsg::ref_ptr<vsg::QueryPool>, kRing> pools;
    std::array<bool, kRing> used{};
    std::uint32_t count = 0;   ///< marks
    std::size_t current = 0;   ///< the pool this frame records into
    VkCommandBuffer resetCmd = VK_NULL_HANDLE; ///< command buffer that reset the active pool this frame
    std::uint64_t resetGen = 0;                ///< monotonic reset counter guarding single-write per query
    std::vector<std::uint64_t> writtenGen;     ///< last resetGen that wrote each query index
};

namespace {

class Reset : public vsg::Inherit<vsg::Command, Reset> {
public:
    explicit Reset(vsg::ref_ptr<GpuTimer::State> s) : state(std::move(s)) {}
    vsg::ref_ptr<GpuTimer::State> state;
    void compile(vsg::Context& context) override {
        for (auto& p : state->pools) {
            if (!p) {
                p = vsg::QueryPool::create();
                p->queryType = VK_QUERY_TYPE_TIMESTAMP;
                p->queryCount = std::max(state->count, 1u);
            }
            p->compile(context);
        }
    }
    void record(vsg::CommandBuffer& commandBuffer) const override {
        const auto& p = state->pools[state->current];
        if (p && p->vk()) vkCmdResetQueryPool(commandBuffer, p->vk(), 0, p->queryCount);
        state->used[state->current] = true;
        state->resetCmd = static_cast<VkCommandBuffer>(commandBuffer);
        ++state->resetGen;
        if (state->writtenGen.size() < state->count) state->writtenGen.resize(state->count, 0u);
    }
};

class Mark : public vsg::Inherit<vsg::Command, Mark> {
public:
    Mark(vsg::ref_ptr<GpuTimer::State> s, std::uint32_t i) : state(std::move(s)), index(i) {}
    vsg::ref_ptr<GpuTimer::State> state;
    std::uint32_t index;
    void record(vsg::CommandBuffer& commandBuffer) const override {
        const auto& p = state->pools[state->current];
        if (!p || !p->vk() || index >= p->queryCount) return;
        // Shadow preRenderCommandGraph traverses the same scene graph on a separate command buffer before Reset;
        // restrict timestamps to the command buffer that reset this pool and write each query at most once.
        if (static_cast<VkCommandBuffer>(commandBuffer) != state->resetCmd || state->resetGen == 0u) return;
        if (index < state->writtenGen.size() && state->writtenGen[index] == state->resetGen) return;
        vkCmdWriteTimestamp(commandBuffer, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, p->vk(), index);
        if (index < state->writtenGen.size()) state->writtenGen[index] = state->resetGen;
    }
};

} // namespace

GpuTimer::GpuTimer() = default;
GpuTimer::~GpuTimer() = default;

GpuTimer::State& GpuTimer::state() {
    if (!state_) state_ = State::create();
    return *state_;
}

vsg::ref_ptr<vsg::Command> GpuTimer::reset() {
    state();
    return Reset::create(state_);
}

vsg::ref_ptr<vsg::Command> GpuTimer::mark(const std::string& label) {
    state();
    labels_.push_back(label);
    if (marks_ > 0 && std::find(order_.begin(), order_.end(), label) == order_.end()) order_.push_back(label);
    state_->count = marks_ + 1;
    return Mark::create(state_, marks_++);
}

std::size_t GpuTimer::currentPool() const noexcept { return state_ ? state_->current : 0; }

void GpuTimer::frameDone(vsg::Device& device, float timestampPeriodNs) {
    (void)device;
    lastFrame_.valid = false;
    if (!state_) return;
    // the pool recorded kRing - 1 frames ago is the next one to record into: read it first
    const std::size_t next = (state_->current + 1) % kRing;
    const auto& p = state_->pools[next];
    if (p && p->vk() && state_->used[next] && marks_ > 1) {
        std::vector<std::uint64_t> stamps(marks_);
        if (p->getResults(stamps, 0, VK_QUERY_RESULT_64_BIT) == VK_SUCCESS)
            addFrame(stamps, static_cast<double>(timestampPeriodNs) * 1e-6);
        else
            addMissing();
    }
    state_->current = next;
}

void GpuTimer::addFrame(const std::vector<std::uint64_t>& stamps, double tickMs) {
    if (marks_ < 2 || stamps.size() != marks_) return addMissing();
    for (std::uint32_t i = 1; i < marks_; ++i)
        if (stamps[i] < stamps[i - 1] || static_cast<double>(stamps[i] - stamps[i - 1]) * tickMs >= 1000.0) return addMissing();
    std::map<std::string, double> frame;
    double total = 0.0;
    for (std::uint32_t i = 1; i < marks_; ++i) {
        const double ms = static_cast<double>(stamps[i] - stamps[i - 1]) * tickMs;
        sumMs_[labels_[i]] += ms, frame[labels_[i]] += ms, total += ms;
    }
    // (the frames come in the order they were recorded: a gap is measured from the frame read just before this one -
    // never across a frame not read, whose own passes would then count as a gap)
    double gap = -1.0;
    if (lastEnd_ != 0 && stamps[0] >= lastEnd_) {
        gap = static_cast<double>(stamps[0] - lastEnd_) * tickMs;
        if (gap >= 1000.0) gap = -1.0;
    }
    if (gap >= 0.0) maxGap_ = std::max(maxGap_, gap);
    lastEnd_ = stamps[marks_ - 1];
    lastFrame_.valid = true;
    lastFrame_.totalMs = total;
    lastFrame_.gapMs = gap;
    lastFrame_.passMs = frame;
    if (total > worstTotal_) worstTotal_ = total, worstMs_ = std::move(frame), worstGap_ = gap;
    ++frames_;
}

void GpuTimer::addMissing() {
    lastEnd_ = 0; // (the next frame's gap is not known)
    lastFrame_.valid = false;
    ++unread_;
}

std::string GpuTimer::report() {
    std::string s = "gpu";
    char buf[192];
    double total = 0.0;
    for (const auto& label : order_) {
        const double ms = frames_ ? sumMs_[label] / static_cast<double>(frames_) : 0.0;
        total += ms;
        std::snprintf(buf, sizeof buf, " | %s %.3f", label.c_str(), ms);
        s += buf;
    }
    std::snprintf(buf, sizeof buf, " | total %.3f ms (%llu frames)", total, static_cast<unsigned long long>(frames_));
    s += buf;
    if (worstTotal_ > 0.0 || unread_ > 0) {
        s += "\ngpu worst";
        for (const auto& label : order_) {
            std::snprintf(buf, sizeof buf, " | %s %.3f", label.c_str(), worstMs_[label]);
            s += buf;
        }
        const auto ms = [](double v) {
            char b[24];
            if (v < 0.0) return std::string("n/a");
            std::snprintf(b, sizeof b, "%.3f ms", v);
            return std::string(b);
        };
        std::snprintf(buf, sizeof buf, " | total %.3f ms | gap before it %s | largest gap %s | unread %llu", worstTotal_,
                      ms(worstGap_).c_str(), ms(maxGap_).c_str(), static_cast<unsigned long long>(unread_));
        s += buf;
    }
    sumMs_.clear();
    frames_ = 0;
    worstMs_.clear();
    worstTotal_ = 0.0;
    worstGap_ = maxGap_ = -1.0;
    unread_ = 0;
    return s;
}

} // namespace fsim::render
