#include "foundation/transport/AvionicsShowcaseSegmentV1.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <new>

namespace fsim::ipc {

namespace {

std::string segmentName(const std::string& world) { return "fsim.m15.v1." + world; }

std::size_t align64(std::size_t n) noexcept { return (n + 63u) & ~static_cast<std::size_t>(63u); }

struct SlotOffsets {
    std::size_t opt = 0;
    std::size_t rctx = 0;
    std::size_t sms = 0;
    std::size_t swath = 0;
    std::size_t rcs = 0;
    std::size_t comp = 0;
    std::size_t kill = 0;
    std::size_t rd = 0;
    std::size_t stride = 0;
};

SlotOffsets offsetsFor(std::uint32_t optCap, std::uint32_t rctxCap, std::uint32_t smsCap,
                       std::uint32_t swathCap, std::uint32_t rcsCap, std::uint32_t compCap,
                       std::uint32_t killCap, std::uint32_t rdCap) noexcept {
    SlotOffsets o;
    o.opt = align64(sizeof(AvionicsShowcaseSlotV1));
    o.rctx = o.opt + align64(sizeof(AvionicsOpticalContactWireV1) * optCap);
    o.sms = o.rctx + align64(sizeof(AvionicsRadarContextWireV1) * rctxCap);
    o.swath = o.sms + align64(sizeof(AvionicsSmsCgWireV1) * smsCap);
    o.rcs = o.swath + align64(sizeof(AvionicsSwathDetailWireV1) * swathCap);
    o.comp = o.rcs + align64(sizeof(AvionicsRcsPolarWireV1) * rcsCap);
    o.kill = o.comp + align64(sizeof(AvionicsComponentStateWireV1) * compCap);
    o.rd = o.kill + align64(sizeof(AvionicsTerminalKillWireV1) * killCap);
    o.stride = o.rd + align64(sizeof(AvionicsRangeDopplerWireV1) * rdCap);
    return o;
}

std::size_t segmentBytes(std::uint32_t optCap, std::uint32_t rctxCap, std::uint32_t smsCap,
                         std::uint32_t swathCap, std::uint32_t rcsCap, std::uint32_t compCap,
                         std::uint32_t killCap, std::uint32_t rdCap) noexcept {
    return align64(sizeof(AvionicsShowcaseHeaderV1)) +
           3u * offsetsFor(optCap, rctxCap, smsCap, swathCap, rcsCap, compCap, killCap, rdCap).stride;
}

struct AvionicsFileHeadV1 {
    double simTime = 0.0;
    std::uint32_t optCount = 0;
    std::uint32_t rctxCount = 0;
    std::uint32_t smsCount = 0;
    std::uint32_t swathCount = 0;
    std::uint32_t rcsCount = 0;
    std::uint32_t compCount = 0;
    std::uint32_t killCount = 0;
    std::uint32_t rdCount = 0;
};
static_assert(sizeof(AvionicsFileHeadV1) == 40, "avionics file head size");

} // namespace

AvionicsShowcaseSegmentV1::~AvionicsShowcaseSegmentV1() { close(); }

void AvionicsShowcaseSegmentV1::close() noexcept {
    if (owner_ && header_) header_->alive.store(0, std::memory_order_release);
    header_ = nullptr;
    owner_ = false;
    optCap_ = rctxCap_ = smsCap_ = swathCap_ = rcsCap_ = compCap_ = killCap_ = rdCap_ = 0;
    memory_.close();
}

AvionicsShowcaseSlotV1* AvionicsShowcaseSegmentV1::slot(std::uint64_t sequence) const noexcept {
    const auto o = offsetsFor(optCap_, rctxCap_, smsCap_, swathCap_, rcsCap_, compCap_, killCap_, rdCap_);
    return reinterpret_cast<AvionicsShowcaseSlotV1*>(
        static_cast<unsigned char*>(const_cast<void*>(memory_.data())) +
        align64(sizeof(AvionicsShowcaseHeaderV1)) + (sequence % 3u) * o.stride);
}

bool AvionicsShowcaseSegmentV1::create(const std::string& world, std::uint64_t pid, std::uint32_t incarnation) {
    close();
    if (!pid || !incarnation) return false;
    const std::size_t bytes = segmentBytes(kMaxAvionicsOpticalV1, kMaxAvionicsRadarCtxV1, kMaxAvionicsSmsCgV1,
                                           kMaxAvionicsSwathDetailV1, kMaxAvionicsRcsPolarV1, kMaxAvionicsComponentsV1,
                                           kMaxAvionicsKillsV1, kMaxAvionicsRdMapsV1);
    if (!memory_.create(segmentName(world), bytes)) return false;
    header_ = static_cast<AvionicsShowcaseHeaderV1*>(memory_.data());
    header_->magic = 0;
    new (header_) AvionicsShowcaseHeaderV1{};
    header_->opticalCapacity = optCap_ = kMaxAvionicsOpticalV1;
    header_->radarCtxCapacity = rctxCap_ = kMaxAvionicsRadarCtxV1;
    header_->smsCgCapacity = smsCap_ = kMaxAvionicsSmsCgV1;
    header_->swathDetailCapacity = swathCap_ = kMaxAvionicsSwathDetailV1;
    header_->rcsPolarCapacity = rcsCap_ = kMaxAvionicsRcsPolarV1;
    header_->componentCapacity = compCap_ = kMaxAvionicsComponentsV1;
    header_->killCapacity = killCap_ = kMaxAvionicsKillsV1;
    header_->rdMapCapacity = rdCap_ = kMaxAvionicsRdMapsV1;
    header_->publisherPid = pid_ = pid;
    header_->incarnation = incarnation_ = incarnation;
    owner_ = true;
    for (std::uint64_t i = 0; i < 3; ++i) new (slot(i)) AvionicsShowcaseSlotV1{};
    header_->alive.store(1, std::memory_order_release);
    header_->magic = kAvionicsShowcaseMagicV1;
    return true;
}

bool AvionicsShowcaseSegmentV1::open(const std::string& world, std::uint64_t pid, std::uint32_t incarnation) {
    close();
    if (!memory_.open(segmentName(world), sizeof(AvionicsShowcaseHeaderV1))) return false;
    auto* h = static_cast<AvionicsShowcaseHeaderV1*>(memory_.data());
    if (h->magic != kAvionicsShowcaseMagicV1 || h->version != kAvionicsShowcaseVersionV1 ||
        h->publisherPid != pid || h->incarnation != incarnation ||
        h->opticalCapacity > kMaxAvionicsOpticalV1 || h->radarCtxCapacity > kMaxAvionicsRadarCtxV1 ||
        h->smsCgCapacity > kMaxAvionicsSmsCgV1 || h->swathDetailCapacity > kMaxAvionicsSwathDetailV1 ||
        h->rcsPolarCapacity > kMaxAvionicsRcsPolarV1 || h->componentCapacity > kMaxAvionicsComponentsV1 ||
        h->killCapacity > kMaxAvionicsKillsV1 || h->rdMapCapacity > kMaxAvionicsRdMapsV1) {
        close();
        return false;
    }
    const std::uint32_t oC = h->opticalCapacity, rC = h->radarCtxCapacity, sC = h->smsCgCapacity;
    const std::uint32_t wC = h->swathDetailCapacity, pC = h->rcsPolarCapacity, cC = h->componentCapacity;
    const std::uint32_t kC = h->killCapacity, dC = h->rdMapCapacity;
    const std::size_t bytes = segmentBytes(oC, rC, sC, wC, pC, cC, kC, dC);
    memory_.close();
    if (!memory_.open(segmentName(world), bytes)) return false;
    header_ = static_cast<AvionicsShowcaseHeaderV1*>(memory_.data());
    if (header_->magic != kAvionicsShowcaseMagicV1 || header_->version != kAvionicsShowcaseVersionV1 ||
        header_->publisherPid != pid || header_->incarnation != incarnation) {
        close();
        return false;
    }
    optCap_ = oC;
    rctxCap_ = rC;
    smsCap_ = sC;
    swathCap_ = wC;
    rcsCap_ = pC;
    compCap_ = cC;
    killCap_ = kC;
    rdCap_ = dC;
    pid_ = pid;
    incarnation_ = incarnation;
    owner_ = false;
    return true;
}

bool AvionicsShowcaseSegmentV1::publish(std::uint64_t sequence, const AvionicsShowcaseFrameV1& frame) noexcept {
    if (!owner_ || !header_) return false;
    auto* s = slot(sequence);
    const auto o = offsetsFor(optCap_, rctxCap_, smsCap_, swathCap_, rcsCap_, compCap_, killCap_, rdCap_);
    auto* base = reinterpret_cast<unsigned char*>(s);
    const std::uint32_t seq0 = s->seq.load(std::memory_order_relaxed);
    s->seq.store(seq0 + 1u, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_acq_rel);

    const auto copyArray = [&](auto* dst, const auto& src, std::uint32_t cap, auto validator) -> std::uint32_t {
        std::uint32_t n = 0;
        for (const auto& item : src) {
            if (n >= cap) break;
            if (validator(item)) dst[n++] = item;
        }
        return n;
    };
    s->opticalCount = copyArray(reinterpret_cast<AvionicsOpticalContactWireV1*>(base + o.opt), frame.opticalContacts, optCap_, validAvionicsOpticalV1);
    s->radarCtxCount = copyArray(reinterpret_cast<AvionicsRadarContextWireV1*>(base + o.rctx), frame.radarContexts, rctxCap_, validAvionicsRadarCtxV1);
    s->smsCgCount = copyArray(reinterpret_cast<AvionicsSmsCgWireV1*>(base + o.sms), frame.smsCg, smsCap_, validAvionicsSmsCgV1);
    s->swathDetailCount = copyArray(reinterpret_cast<AvionicsSwathDetailWireV1*>(base + o.swath), frame.swathDetails, swathCap_, validAvionicsSwathDetailV1);
    s->rcsPolarCount = copyArray(reinterpret_cast<AvionicsRcsPolarWireV1*>(base + o.rcs), frame.rcsPolars, rcsCap_, validAvionicsRcsPolarV1);
    s->componentCount = copyArray(reinterpret_cast<AvionicsComponentStateWireV1*>(base + o.comp), frame.components, compCap_, validAvionicsComponentV1);
    s->killCount = copyArray(reinterpret_cast<AvionicsTerminalKillWireV1*>(base + o.kill), frame.terminalKills, killCap_, validAvionicsTerminalKillV1);
    s->rdMapCount = copyArray(reinterpret_cast<AvionicsRangeDopplerWireV1*>(base + o.rd), frame.rdMaps, rdCap_, validAvionicsRangeDopplerV1);
    s->sequence = sequence;
    s->simTime = std::isfinite(frame.simTime) ? frame.simTime : 0.0;

    std::atomic_thread_fence(std::memory_order_release);
    s->seq.store(seq0 + 2u, std::memory_order_release);
    return true;
}

bool AvionicsShowcaseSegmentV1::read(std::uint64_t sequence, AvionicsShowcaseFrameV1& out) const {
    if (!header_) return false;
    if (header_->magic != kAvionicsShowcaseMagicV1 || header_->version != kAvionicsShowcaseVersionV1 ||
        header_->publisherPid != pid_ || header_->incarnation != incarnation_)
        return false;
    const auto* s = slot(sequence);
    const auto o = offsetsFor(optCap_, rctxCap_, smsCap_, swathCap_, rcsCap_, compCap_, killCap_, rdCap_);
    const auto* base = reinterpret_cast<const unsigned char*>(s);
    for (int attempt = 0; attempt < 8; ++attempt) {
        const std::uint32_t seq0 = s->seq.load(std::memory_order_acquire);
        if (seq0 & 1u) continue;
        if (s->sequence != sequence) return false;
        const std::uint32_t oN = std::min(s->opticalCount, optCap_);
        const std::uint32_t rN = std::min(s->radarCtxCount, rctxCap_);
        const std::uint32_t sN = std::min(s->smsCgCount, smsCap_);
        const std::uint32_t wN = std::min(s->swathDetailCount, swathCap_);
        const std::uint32_t pN = std::min(s->rcsPolarCount, rcsCap_);
        const std::uint32_t cN = std::min(s->componentCount, compCap_);
        const std::uint32_t kN = std::min(s->killCount, killCap_);
        const std::uint32_t dN = std::min(s->rdMapCount, rdCap_);
        AvionicsShowcaseFrameV1 tmp;
        tmp.simTime = s->simTime;
        const auto* oPtr = reinterpret_cast<const AvionicsOpticalContactWireV1*>(base + o.opt);
        const auto* rPtr = reinterpret_cast<const AvionicsRadarContextWireV1*>(base + o.rctx);
        const auto* sPtr = reinterpret_cast<const AvionicsSmsCgWireV1*>(base + o.sms);
        const auto* wPtr = reinterpret_cast<const AvionicsSwathDetailWireV1*>(base + o.swath);
        const auto* pPtr = reinterpret_cast<const AvionicsRcsPolarWireV1*>(base + o.rcs);
        const auto* cPtr = reinterpret_cast<const AvionicsComponentStateWireV1*>(base + o.comp);
        const auto* kPtr = reinterpret_cast<const AvionicsTerminalKillWireV1*>(base + o.kill);
        const auto* dPtr = reinterpret_cast<const AvionicsRangeDopplerWireV1*>(base + o.rd);
        tmp.opticalContacts.assign(oPtr, oPtr + oN);
        tmp.radarContexts.assign(rPtr, rPtr + rN);
        tmp.smsCg.assign(sPtr, sPtr + sN);
        tmp.swathDetails.assign(wPtr, wPtr + wN);
        tmp.rcsPolars.assign(pPtr, pPtr + pN);
        tmp.components.assign(cPtr, cPtr + cN);
        tmp.terminalKills.assign(kPtr, kPtr + kN);
        tmp.rdMaps.assign(dPtr, dPtr + dN);
        std::atomic_thread_fence(std::memory_order_acquire);
        if (s->seq.load(std::memory_order_acquire) != seq0) continue;
        out = std::move(tmp);
        return true;
    }
    return false;
}

// --- Companion .m15 recorder & reader ----------------------------------------

AvionicsShowcaseRecorderV1::~AvionicsShowcaseRecorderV1() { close(); }

bool AvionicsShowcaseRecorderV1::open(const std::filesystem::path& path) {
    close();
    file_ = std::fopen(path.string().c_str(), "wb");
    if (!file_) return false;
    const std::uint32_t version = kAvionicsShowcaseVersionV1;
    if (std::fwrite(kAvionicsShowcaseRecordMagicV1, 1, sizeof kAvionicsShowcaseRecordMagicV1, file_) != sizeof kAvionicsShowcaseRecordMagicV1 ||
        std::fwrite(&version, sizeof version, 1, file_) != 1) {
        close();
        return false;
    }
    return true;
}

bool AvionicsShowcaseRecorderV1::write(const AvionicsShowcaseFrameV1& frame) {
    if (!file_) return false;
    AvionicsFileHeadV1 head{};
    head.simTime = std::isfinite(frame.simTime) ? frame.simTime : 0.0;
    head.optCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.opticalContacts.size(), kMaxAvionicsOpticalV1));
    head.rctxCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.radarContexts.size(), kMaxAvionicsRadarCtxV1));
    head.smsCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.smsCg.size(), kMaxAvionicsSmsCgV1));
    head.swathCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.swathDetails.size(), kMaxAvionicsSwathDetailV1));
    head.rcsCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.rcsPolars.size(), kMaxAvionicsRcsPolarV1));
    head.compCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.components.size(), kMaxAvionicsComponentsV1));
    head.killCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.terminalKills.size(), kMaxAvionicsKillsV1));
    head.rdCount = static_cast<std::uint32_t>(std::min<std::size_t>(frame.rdMaps.size(), kMaxAvionicsRdMapsV1));
    const char tag = 'M';
    if (std::fwrite(&tag, 1, 1, file_) != 1 || std::fwrite(&head, sizeof head, 1, file_) != 1) return false;
    auto writeVec = [&](const auto& vec, std::uint32_t n) -> bool {
        return n == 0 || std::fwrite(vec.data(), sizeof(vec[0]), n, file_) == n;
    };
    return writeVec(frame.opticalContacts, head.optCount) &&
           writeVec(frame.radarContexts, head.rctxCount) &&
           writeVec(frame.smsCg, head.smsCount) &&
           writeVec(frame.swathDetails, head.swathCount) &&
           writeVec(frame.rcsPolars, head.rcsCount) &&
           writeVec(frame.components, head.compCount) &&
           writeVec(frame.terminalKills, head.killCount) &&
           writeVec(frame.rdMaps, head.rdCount);
}

void AvionicsShowcaseRecorderV1::close() {
    if (file_) {
        std::fclose(file_);
        file_ = nullptr;
    }
}

bool AvionicsShowcaseReplayV1::load(const std::filesystem::path& path, std::string* error) {
    frames_.clear();
    std::FILE* f = std::fopen(path.string().c_str(), "rb");
    if (!f) {
        if (error) *error = "unable to open avionics showcase replay sidecar";
        return false;
    }
    char magic[6] = {};
    std::uint32_t version = 0;
    if (std::fread(magic, 1, sizeof magic, f) != sizeof magic ||
        std::memcmp(magic, kAvionicsShowcaseRecordMagicV1, sizeof magic) != 0 ||
        std::fread(&version, sizeof version, 1, f) != 1 || version != kAvionicsShowcaseVersionV1) {
        std::fclose(f);
        if (error) *error = "invalid avionics showcase replay header";
        return false;
    }
    char tag = 0;
    while (std::fread(&tag, 1, 1, f) == 1) {
        if (tag != 'M') break;
        AvionicsFileHeadV1 head{};
        if (std::fread(&head, sizeof head, 1, f) != 1) break;
        if (!std::isfinite(head.simTime) ||
            head.optCount > kMaxAvionicsOpticalV1 || head.rctxCount > kMaxAvionicsRadarCtxV1 ||
            head.smsCount > kMaxAvionicsSmsCgV1 || head.swathCount > kMaxAvionicsSwathDetailV1 ||
            head.rcsCount > kMaxAvionicsRcsPolarV1 || head.compCount > kMaxAvionicsComponentsV1 ||
            head.killCount > kMaxAvionicsKillsV1 || head.rdCount > kMaxAvionicsRdMapsV1) {
            break;
        }
        AvionicsShowcaseFrameV1 frame;
        frame.simTime = head.simTime;
        auto readVec = [&](auto& vec, std::uint32_t n) -> bool {
            vec.resize(n);
            return n == 0 || std::fread(vec.data(), sizeof(vec[0]), n, f) == n;
        };
        if (!readVec(frame.opticalContacts, head.optCount) ||
            !readVec(frame.radarContexts, head.rctxCount) ||
            !readVec(frame.smsCg, head.smsCount) ||
            !readVec(frame.swathDetails, head.swathCount) ||
            !readVec(frame.rcsPolars, head.rcsCount) ||
            !readVec(frame.components, head.compCount) ||
            !readVec(frame.terminalKills, head.killCount) ||
            !readVec(frame.rdMaps, head.rdCount)) {
            break;
        }
        frames_.push_back(std::move(frame));
    }
    std::fclose(f);
    return true;
}

bool AvionicsShowcaseReplayV1::atTime(double simTimeS, AvionicsShowcaseFrameV1& out) const {
    if (frames_.empty()) return false;
    auto it = std::upper_bound(frames_.begin(), frames_.end(), simTimeS,
                               [](double t, const AvionicsShowcaseFrameV1& f) { return t < f.simTime; });
    if (it == frames_.begin()) out = frames_.front();
    else out = *std::prev(it);
    return true;
}

} // namespace fsim::ipc
