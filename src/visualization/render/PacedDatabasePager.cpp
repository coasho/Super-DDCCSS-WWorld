#include "visualization/render/PacedDatabasePager.h"

#include <vsg/io/Logger.h>
#include <vsg/io/read.h>
#include <vsg/threading/atomics.h>
#include <vsg/ui/ApplicationEvent.h>
#include <vsg/utils/SharedObjects.h>

#include <algorithm>
#include <chrono>

namespace fsim::render {

TileMergeDecision selectTileMergeBatch(const std::vector<TileMergeCandidate>& candidates,
                                       std::uint64_t currentFrame,
                                       const TilePacingBudget& budget) {
    TileMergeDecision out;
    if (candidates.empty()) return out;

    const std::uint32_t maxMerges = std::max<std::uint32_t>(1u, budget.maxMergesPerFrame);
    const std::uint64_t maxBytes = std::max<std::uint64_t>(1u, budget.maxUploadBytesPerFrame);

    std::vector<const TileMergeCandidate*> live;
    live.reserve(candidates.size());
    for (const auto& c : candidates) {
        if (currentFrame > budget.staleGraceFrames &&
            c.lastUsedFrame + budget.staleGraceFrames < currentFrame) {
            out.stale.push_back(c.index);
        } else {
            live.push_back(&c);
        }
    }

    std::stable_sort(live.begin(), live.end(), [](const TileMergeCandidate* a, const TileMergeCandidate* b) noexcept {
        if (a->priority != b->priority) return a->priority > b->priority;
        return a->index < b->index;
    });

    std::uint64_t usedBytes = 0;
    for (const TileMergeCandidate* c : live) {
        const bool withinCount = out.accepted.size() < maxMerges;
        const bool withinBytes = out.accepted.empty() || (usedBytes + c->uploadBytes <= maxBytes);
        if (withinCount && withinBytes) {
            out.accepted.push_back(c->index);
            usedBytes += c->uploadBytes;
        } else {
            out.deferred.push_back(c->index);
        }
    }
    return out;
}

std::uint32_t computePagedEvictionCount(std::uint32_t activeAndInactiveTotal,
                                        std::uint32_t incomingMerges,
                                        std::uint32_t targetMaxPagedLods,
                                        std::uint32_t inactiveCount,
                                        const TilePacingBudget& budget) noexcept {
    const std::uint64_t projected = static_cast<std::uint64_t>(activeAndInactiveTotal) + incomingMerges;
    if (projected <= targetMaxPagedLods || inactiveCount == 0u) return 0u;
    const std::uint32_t excess = static_cast<std::uint32_t>(projected - targetMaxPagedLods);
    const std::uint32_t baseCap = std::max<std::uint32_t>(1u, budget.maxEvictionsPerFrame);
    const std::uint32_t frameCap = (excess > 64u) ? std::max<std::uint32_t>(baseCap * 3u, 24u) : baseCap;
    return std::min<std::uint32_t>({excess, inactiveCount, frameCap});
}

PacedDatabasePager::PacedDatabasePager(TilePacingBudget budget) : budget_(budget) {}

PacedDatabasePager::~PacedDatabasePager() {
    {
        std::scoped_lock<std::mutex> lock(readyMutex_);
        if (status) status->set(false);
    }
    readyCv_.notify_all();
    // MUST join all worker threads BEFORE PacedDatabasePager destroys readyQueue_ / readyCv_ / readyMutex_
    // (base ~DatabasePager() runs after derived members are already destroyed!).
    for (auto& thread : threads) {
        if (thread.joinable()) thread.join();
    }
    threads.clear();
    {
        std::scoped_lock<std::mutex> lock(readyMutex_);
        readyQueue_.clear();
        pendingReadyCount_.store(0u, std::memory_order_relaxed);
    }
}

std::uint64_t PacedDatabasePager::estimateUploadBytes(const vsg::CompileResult& cr) noexcept {
    std::uint64_t total = 0;
    for (const auto& bi : cr.dynamicData.bufferInfos) {
        if (bi) total += static_cast<std::uint64_t>(bi->range);
    }
    for (const auto& ii : cr.dynamicData.imageInfos) {
        if (ii && ii->imageView && ii->imageView->image && ii->imageView->image->data) {
            total += static_cast<std::uint64_t>(ii->imageView->image->data->dataSize());
        }
    }
    return total;
}

void PacedDatabasePager::start(std::uint32_t numReadThreads) {
    auto readThread = [](PacedDatabasePager& pager, const std::string& threadName) {
        auto localInstr = vsg::shareOrDuplicateForThreadSafety(pager.instrumentation);
        if (localInstr) localInstr->setThreadName(threadName);

        while (pager.status->active()) {
            // Backpressure: pause briefly if the merge queue is already saturated so rapid
            // wheel zooming does not speculatively compile dozens of obsolete intermediate tiles.
            {
                std::unique_lock<std::mutex> lock(pager.readyMutex_);
                if (pager.readyQueue_.size() >= pager.budget_.maxPendingReadyTiles) {
                    pager.readyCv_.wait_for(lock, std::chrono::milliseconds(16), [&]() {
                        return !pager.status->active() || pager.readyQueue_.size() < pager.budget_.maxPendingReadyTiles;
                    });
                    if (!pager.status->active()) break;
                    if (pager.readyQueue_.size() >= pager.budget_.maxPendingReadyTiles) continue;
                }
            }

            auto plod = pager._requestQueue->take_when_available(pager.frameCount.load());
            if (!plod) {
                std::this_thread::sleep_for(std::chrono::milliseconds(16));
                continue;
            }

            const std::uint64_t curFrame = pager.frameCount.load();
            const std::uint64_t lastUsed = plod->frameHighResLastUsed.load();
            const std::uint64_t frameDelta = (curFrame >= lastUsed) ? (curFrame - lastUsed) : 0u;
            if (frameDelta > 1u || !vsg::compare_exchange(plod->requestStatus, vsg::PagedLOD::ReadRequest, vsg::PagedLOD::Reading)) {
                pager.requestDiscarded(plod);
                continue;
            }

            ++plod->loadAttempts;
            vsg::ref_ptr<vsg::Node> subgraph;
            {
                std::scoped_lock<std::mutex> lock(pager.pendingPagedLODMutex);
                subgraph = plod->pending;
            }
            vsg::ref_ptr<vsg::Object> readObj;
            if (!subgraph) {
                readObj = vsg::read(plod->filename, plod->options);
                subgraph = readObj.cast<vsg::Node>();
            }

            if (subgraph && vsg::compare_exchange(plod->requestStatus, vsg::PagedLOD::Reading, vsg::PagedLOD::Compiling)) {
                {
                    std::scoped_lock<std::mutex> lock(pager.pendingPagedLODMutex);
                    plod->pending = subgraph;
                }
                auto discardFailedCompile = [&]() {
                    vsg::ref_ptr<vsg::Node> failedSubgraph;
                    {
                        std::scoped_lock<std::mutex> lock(pager.pendingPagedLODMutex);
                        failedSubgraph = std::move(plod->pending);
                        plod->pending = {};
                    }
                    if (failedSubgraph && pager.deleteQueue) {
                        std::list<vsg::ref_ptr<vsg::Object>> failedList;
                        failedList.push_back(std::move(failedSubgraph));
                        pager.deleteQueue->add(failedList);
                    }
                    pager.requestDiscarded(plod);
                };
                try {
                    if (auto result = pager.compileManager->compile(subgraph)) {
                        const std::uint64_t bytes = estimateUploadBytes(result);
                        plod->requestStatus.exchange(vsg::PagedLOD::MergeRequest);
                        {
                            std::scoped_lock<std::mutex> lock(pager.readyMutex_);
                            pager.readyQueue_.push_back(ReadyTile{plod, std::move(result), bytes});
                            pager.pendingReadyCount_.store(pager.readyQueue_.size(), std::memory_order_relaxed);
                        }
                    } else {
                        discardFailedCompile();
                    }
                } catch (...) {
                    discardFailedCompile();
                }
            } else {
                pager.requestDiscarded(plod);
            }
        }
    };

    auto deleteThread = [](PacedDatabasePager& pager, const std::string& threadName) {
        auto localInstr = vsg::shareOrDuplicateForThreadSafety(pager.instrumentation);
        if (localInstr) localInstr->setThreadName(threadName);

        while (pager.status->active()) {
            pager.deleteQueue->wait_then_clear();
        }
    };

    for (std::uint32_t i = 0; i < numReadThreads; ++i) {
        threads.emplace_back(readThread, std::ref(*this), "PacedDatabasePager read " + std::to_string(i));
    }
    threads.emplace_back(deleteThread, std::ref(*this), "PacedDatabasePager delete");
}

void PacedDatabasePager::updateSceneGraph(vsg::ref_ptr<vsg::FrameStamp> frameStamp, vsg::CompileResult& cr) {
    const std::uint64_t curFrame = frameStamp ? frameStamp->frameCount : 0u;
    frameCount.exchange(curFrame);
    deleteQueue->advance(frameStamp);

    numActiveRequests -= _requestQueue->prune(curFrame);

    std::vector<ReadyTile> pending;
    {
        std::scoped_lock<std::mutex> lock(readyMutex_);
        if (!readyQueue_.empty()) {
            pending.reserve(readyQueue_.size());
            while (!readyQueue_.empty()) {
                pending.push_back(std::move(readyQueue_.front()));
                readyQueue_.pop_front();
            }
        }
    }

    std::vector<TileMergeCandidate> candidates;
    candidates.reserve(pending.size());
    for (std::size_t i = 0; i < pending.size(); ++i) {
        const auto& plod = pending[i].plod;
        candidates.push_back(TileMergeCandidate{
            i,
            plod ? plod->priority.load() : 0.0,
            plod ? plod->frameHighResLastUsed.load() : 0u,
            pending[i].uploadBytes,
        });
    }

    const TileMergeDecision decision = selectTileMergeBatch(candidates, curFrame, budget_);

    std::list<vsg::ref_ptr<vsg::Object>> deleteList;
    std::list<vsg::ref_ptr<vsg::SharedObjects>> sharedObjectsToPrune;

    // 1) Discard obsolete intermediate-LOD tiles before submitting any GPU upload work.
    std::uint32_t discardedCount = 0;
    for (std::size_t idx : decision.stale) {
        auto& item = pending[idx];
        auto& plod = item.plod;
        if (!plod) continue;
        // Hold DeleteRequest until plod->pending and counters are cleared so no concurrent reader
        // can re-acquire this PagedLOD mid-cleanup.
        if (vsg::compare_exchange(plod->requestStatus, vsg::PagedLOD::MergeRequest, vsg::PagedLOD::DeleteRequest)) {
            vsg::ref_ptr<vsg::Node> oldPending;
            {
                std::scoped_lock<std::mutex> lock(pendingPagedLODMutex);
                oldPending = std::move(plod->pending);
                plod->pending = {};
            }
            plod->requestCount.exchange(0);
            plod->frameNextLoadAttempt = 0;
            plod->requestStatus.exchange(vsg::PagedLOD::NoRequest);
            if (oldPending) deleteList.push_back(oldPending);
            ++discardedCount;
        }
    }
    if (discardedCount > 0u) {
        numActiveRequests -= discardedCount;
        discardedStaleTiles_.fetch_add(discardedCount, std::memory_order_relaxed);
    }

    // 2) Re-queue deferred non-stale tiles for the next frame and wake backpressured read threads.
    {
        std::scoped_lock<std::mutex> lock(readyMutex_);
        for (std::size_t idx : decision.deferred) {
            readyQueue_.push_back(std::move(pending[idx]));
        }
        pendingReadyCount_.store(readyQueue_.size(), std::memory_order_relaxed);
    }
    if (decision.deferred.size() < budget_.maxPendingReadyTiles) {
        readyCv_.notify_all();
    }

    // 3) Update active/inactive PagedLOD residency lists and apply smoothed per-frame eviction.
    if (culledPagedLODs) {
        auto& elements = pagedLODContainer->elements;
        for (auto& plod : culledPagedLODs->highresCulled) {
            if ((plod->index != 0) && (elements[plod->index].list == &(pagedLODContainer->activeList)) && !plod->highResActive(curFrame)) {
                pagedLODContainer->inactive(plod);
            }
        }

        auto& activeList = pagedLODContainer->activeList;
        for (std::uint32_t index = activeList.head; index != 0;) {
            auto& element = elements[index];
            index = element.next;
            if (!element.plod->highResActive(curFrame)) {
                pagedLODContainer->inactive(element.plod.get());
            }
        }

        for (auto& plod : culledPagedLODs->newHighresRequired) {
            pagedLODContainer->active(plod);
        }
        culledPagedLODs->clear();

        const std::uint32_t total = pagedLODContainer->activeList.count + pagedLODContainer->inactiveList.count;
        const std::uint32_t toEvict = computePagedEvictionCount(
            total,
            static_cast<std::uint32_t>(decision.accepted.size()),
            targetMaxNumPagedLODWithHighResSubgraphs,
            pagedLODContainer->inactiveList.count,
            budget_);
        if (toEvict > 0u) {
            const std::uint32_t targetInactive = pagedLODContainer->inactiveList.count - toEvict;
            for (std::uint32_t index = pagedLODContainer->inactiveList.head;
                 (index != 0) && (pagedLODContainer->inactiveList.count > targetInactive);) {
                auto& element = elements[index];
                index = element.next;

                if (vsg::compare_exchange(element.plod->requestStatus, vsg::PagedLOD::NoRequest, vsg::PagedLOD::DeleteRequest)) {
                    vsg::ref_ptr<vsg::PagedLOD> plod = element.plod;
                    vsg::ref_ptr<vsg::Node> oldChild = std::move(plod->children[0].node);
                    plod->children[0].node = nullptr;
                    if (oldChild) deleteList.push_back(oldChild);

                    vsg::ref_ptr<vsg::Node> oldPending;
                    {
                        std::scoped_lock<std::mutex> lock(pendingPagedLODMutex);
                        oldPending = std::move(plod->pending);
                        plod->pending = {};
                    }
                    if (oldPending) deleteList.push_back(oldPending);

                    plod->requestCount.exchange(0);
                    plod->requestStatus.exchange(vsg::PagedLOD::NoRequest);

                    deleteList.push_back(plod);
                    pagedLODContainer->remove(plod);

                    if (plod->options && plod->options->sharedObjects) {
                        if (std::find(sharedObjectsToPrune.begin(), sharedObjectsToPrune.end(), plod->options->sharedObjects) == sharedObjectsToPrune.end()) {
                            sharedObjectsToPrune.push_back(plod->options->sharedObjects);
                        }
                    }
                }
            }
        }
    }

    // 4) Merge ONLY the budget-approved tiles into the scene graph & TransferTask CompileResult.
    std::uint32_t mergedCount = 0;
    for (std::size_t idx : decision.accepted) {
        auto& item = pending[idx];
        auto& plod = item.plod;
        if (!plod) continue;
        if (vsg::compare_exchange(plod->requestStatus, vsg::PagedLOD::MergeRequest, vsg::PagedLOD::Merging)) {
            {
                std::scoped_lock<std::mutex> lock(pendingPagedLODMutex);
                plod->children[0].node = plod->pending;
            }
            plod->requestStatus.exchange(vsg::PagedLOD::NoRequest);
            cr.add(item.compileResult);
            ++mergedCount;
        }
    }
    if (mergedCount > 0u) {
        numActiveRequests -= mergedCount;
        mergedTiles_.fetch_add(mergedCount, std::memory_order_relaxed);
    }

    if (!deleteList.empty() || !sharedObjectsToPrune.empty()) {
        deleteQueue->add_prune(deleteList, sharedObjectsToPrune);
    }
}

} // namespace fsim::render
