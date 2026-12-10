#pragma once

// Per-frame paced VSG DatabasePager for smooth Earth tile streaming during rapid
// scroll-wheel zoom and camera motion.
//
// Stock vsg::DatabasePager::updateSceneGraph() drains the entire merge queue in a
// single frame (`take_all`), submitting bursts of dozens of tile textures and GPU
// mipmap blits to TransferTask at once, and evicts arbitrary numbers of inactive
// PagedLODs in one spike. PacedDatabasePager enforces deterministic per-frame
// merge, upload-byte, and eviction budgets while discarding intermediate LOD tiles
// that the camera has already zoomed past before any GPU upload occurs.

#include <vsg/io/DatabasePager.h>

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

namespace fsim::render {

struct TilePacingBudget {
    /// Maximum number of PagedLOD subgraphs (each up to 4 child tiles) merged per frame.
    std::uint32_t maxMergesPerFrame = 2u;
    /// Soft cap on TransferTask upload bytes per frame (at least 1 tile always merges for progress).
    std::uint64_t maxUploadBytesPerFrame = 3ull * 1024ull * 1024ull;
    /// Maximum inactive PagedLODs evicted per frame under normal load.
    std::uint32_t maxEvictionsPerFrame = 8u;
    /// Frames after last cull touch before an unmerged compiled tile is discarded as obsolete.
    std::uint64_t staleGraceFrames = 4u;
    /// Read-thread backpressure queue cap to prevent speculative over-allocation during fast zoom.
    std::size_t maxPendingReadyTiles = 16u;
};

/// Lightweight descriptor for unit-testable tile merge scheduling.
struct TileMergeCandidate {
    std::size_t index = 0;
    double priority = 0.0;
    std::uint64_t lastUsedFrame = 0;
    std::uint64_t uploadBytes = 0;
};

struct TileMergeDecision {
    std::vector<std::size_t> accepted;
    std::vector<std::size_t> stale;
    std::vector<std::size_t> deferred;
};

/// Pure deterministic scheduler: discards obsolete intermediate-LOD tiles, prioritizes
/// highest screen-space priority tiles, and enforces per-frame merge count & byte budgets.
TileMergeDecision selectTileMergeBatch(const std::vector<TileMergeCandidate>& candidates,
                                       std::uint64_t currentFrame,
                                       const TilePacingBudget& budget);

/// Compute the smoothed inactive PagedLOD eviction count for the current frame.
std::uint32_t computePagedEvictionCount(std::uint32_t activeAndInactiveTotal,
                                        std::uint32_t incomingMerges,
                                        std::uint32_t targetMaxPagedLods,
                                        std::uint32_t inactiveCount,
                                        const TilePacingBudget& budget) noexcept;

class PacedDatabasePager : public vsg::Inherit<vsg::DatabasePager, PacedDatabasePager> {
public:
    explicit PacedDatabasePager(TilePacingBudget budget = {});

    void start(std::uint32_t numReadThreads = 2u) override;
    void updateSceneGraph(vsg::ref_ptr<vsg::FrameStamp> frameStamp, vsg::CompileResult& cr) override;

    const TilePacingBudget& budget() const noexcept { return budget_; }
    std::uint64_t totalMergedTiles() const noexcept { return mergedTiles_.load(std::memory_order_relaxed); }
    std::uint64_t totalDiscardedStaleTiles() const noexcept { return discardedStaleTiles_.load(std::memory_order_relaxed); }
    std::size_t pendingReadyCount() const noexcept { return pendingReadyCount_.load(std::memory_order_relaxed); }

protected:
    ~PacedDatabasePager() override;

private:
    struct ReadyTile {
        vsg::ref_ptr<vsg::PagedLOD> plod;
        vsg::CompileResult compileResult;
        std::uint64_t uploadBytes = 0;
    };

    static std::uint64_t estimateUploadBytes(const vsg::CompileResult& cr) noexcept;

    TilePacingBudget budget_{};
    mutable std::mutex readyMutex_;
    std::condition_variable readyCv_;
    std::deque<ReadyTile> readyQueue_;
    std::atomic<std::uint64_t> mergedTiles_{0};
    std::atomic<std::uint64_t> discardedStaleTiles_{0};
    std::atomic<std::size_t> pendingReadyCount_{0};
};

} // namespace fsim::render
